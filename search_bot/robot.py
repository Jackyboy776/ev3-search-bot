"""
robot.py - everything that moves the robot.

This class holds

  * the two large motors (outputs B and C),
  * the odometry position (x, y),
  * the mission-wide state that more than one behaviour shares
    (Current_Terrain, Terrain_Factor, Leg_Time, Turn_Direction, counters),
  * the non-blocking motion helpers used by the behaviours.

WHY THE HELPERS ARE NON-BLOCKING
--------------------------------
A behaviour may not call sleep() or on_for_seconds(), because that would
freeze the arbitrator and every sensor would be ignored for the duration.
So a movement is spread over many cycles: turn_to() and Move.update() are
called once per cycle and return True when the movement has finished.
"""

import math
import time

from ev3dev2.motor import OUTPUT_B, OUTPUT_C, LargeMotor

import config
from subsumption import Timer


class Move(object):
    """A straight move of a fixed distance, spread over many cycles.

    Each behaviour that reverses owns its own Move.  There is deliberately no
    single Move inside Robot: if a higher-priority behaviour starts its own
    reverse while a lower one is still running, a shared object would lose
    the first one's start position and distance, and that behaviour would
    finish its manoeuvre at the wrong place.
    """

    def __init__(self, robot):
        self.robot = robot
        self.active = False
        self.distance = 0.0
        self.speed = 0.0
        self.heading = 0.0
        self.start_left = 0
        self.start_right = 0
        self.timer = Timer()

    def start(self, distance_mm, speed=config.DISTANCE_SPEED):
        """Begin driving `distance_mm` straight ahead (negative = reverse)."""
        self.heading = self.robot.heading()
        self.start_left = self.robot.left.position
        self.start_right = self.robot.right.position
        self.distance = abs(distance_mm)
        self.speed = speed if distance_mm >= 0 else -speed
        self.active = True
        self.timer.restart()

    def update(self):
        """Drive on.  Returns True once the move is over."""
        if not self.active:
            return True

        robot = self.robot
        d_left = (robot.left.position - self.start_left) * config.MM_PER_DEGREE
        d_right = (robot.right.position - self.start_right) * config.MM_PER_DEGREE
        travelled = (d_left + d_right) / 2.0

        # Finished, or jammed against a wall / low block.  Without the timeout
        # one jammed reverse would hold up every other behaviour for ever.
        if (abs(travelled) >= self.distance
                or self.timer.elapsed() > config.MOVE_TIMEOUT):
            self.active = False
            robot.stop()
            return True

        robot.drive(self.speed, self.heading)
        return False


class Robot(object):
    """The drivetrain, the odometry and the shared mission state."""

    def __init__(self, sensors):
        self.sensors = sensors

        self.left = LargeMotor(OUTPUT_B)
        self.right = LargeMotor(OUTPUT_C)
        self.left.stop_action = 'brake'
        self.right.stop_action = 'brake'

        # ---- mission state (initialisation section of the brief) --------
        self.x = 0.0                       # cm, East positive
        self.y = 0.0                       # cm, North positive
        self.turn_direction = config.TURN_DIRECTION
        self.terrain = config.CURRENT_TERRAIN
        self.terrain_factor = config.TERRAIN_FACTOR
        self.leg_time = config.LEG_TIME
        self.hazards = 0                   # water patches met
        self.blocks = 0                    # low blocks hit

        # ---- internals ---------------------------------------------------
        self._last_left = self.left.position
        self._last_right = self.right.position
        self._last_command = None
        self._avoid_times = []
        self._mission_timer = Timer()

    # ==================================================================
    # Startup
    # ==================================================================
    def reset(self):
        """Put the robot at the Start position, facing North, and zero the
        odometry.  Called once, before the arbitrator is started."""
        self.stop()
        self.sensors.reset_gyro()
        self.x = 0.0
        self.y = 0.0
        self._last_left = self.left.position
        self._last_right = self.right.position
        self._avoid_times = []
        self._mission_timer.restart()

    def mission_time(self):
        """Seconds since the robot left the Start position."""
        return self._mission_timer.elapsed()

    # ==================================================================
    # Heading
    # ==================================================================
    def heading(self):
        return self.sensors.heading()

    @staticmethod
    def wrap_angle(angle):
        """Fold any angle into -180 .. +180 (shortest way round)."""
        return (angle + 180.0) % 360.0 - 180.0

    def heading_error(self, target):
        """How far the robot has to turn, signed, to face `target`."""
        return Robot.wrap_angle(target - self.heading())

    # ==================================================================
    # Odometry (Lecture 2 model)
    # ==================================================================
    def update_odometry(self):
        """Dead reckoning from the wheel encoders and the gyro heading.

        Lecture 2 model:
            ds     = (ds_right + ds_left) / 2          distance moved
            theta  = heading from the gyro               (the brief asks for
                                                        this rather than the
                                                        wheel difference)
            x     += ds * sin(theta)
            y     += ds * cos(theta)

        Called once per arbitrator cycle, so the position is updated no
        matter which behaviour is in control.
        """
        left = self.left.position
        right = self.right.position

        # Encoder degrees -> centimetres (x and y are in cm).
        d_left = (left - self._last_left) * config.CM_PER_DEGREE
        d_right = (right - self._last_right) * config.CM_PER_DEGREE
        self._last_left = left
        self._last_right = right

        # Average of the two wheels = how far the robot moved.
        distance = (d_left + d_right) / 2.0

        # Heading is measured clockwise from North, so North is +y and East
        # is +x.
        theta = math.radians(self.heading())
        self.x += distance * math.sin(theta)
        self.y += distance * math.cos(theta)

    # ==================================================================
    # Motor output
    # ==================================================================
    @staticmethod
    def clamp(value, limit):
        return max(-limit, min(limit, value))

    @staticmethod
    def with_min_speed(speed):
        """Never ask for a speed the motors are too weak to act on."""
        if 0 < speed < config.MIN_SPEED:
            return config.MIN_SPEED
        if -config.MIN_SPEED < speed < 0:
            return -config.MIN_SPEED
        return speed

    def _command(self, left, right):
        """Send a new left/right speed to the motors, if it is worth sending.

        Every on() call is three writes to the kernel, and the arbitrator runs
        at 100 Hz, so writing the same speed over and over would eat a lot of
        the brick's CPU for nothing.  A change of less than 1 % is ignored.
        """
        left = Robot.clamp(left, 100.0)
        right = Robot.clamp(right, 100.0)

        if self._last_command is not None:
            old_left, old_right = self._last_command
            if abs(left - old_left) < 1.0 and abs(right - old_right) < 1.0:
                return

        self.left.on(left)
        self.right.on(right)
        self._last_command = (left, right)

    def stop(self):
        self.left.stop()
        self.right.stop()
        self._last_command = None

    # ==================================================================
    # Driving
    # ==================================================================
    def drive(self, speed, target_heading):
        """Drive forward (or backwards) holding a heading with a P controller.

        steering = Kp * heading error, added to one wheel and taken from the
        other.  The same sign works in reverse: adding speed to the left
        wheel and taking it from the right always turns the robot towards a
        larger heading, whichever way the wheels are turning.  (Inverting
        the correction when reversing makes the robot steer away from the
        target, and the error then grows until the correction saturates.)
        """
        error = self.heading_error(target_heading)
        steer = Robot.clamp(config.STRAIGHT_KP * error, config.MAX_STEER)

        self._command(speed + steer, speed - steer)

    def turn_sign(self):
        """+1 for a turn to the right, -1 for a turn to the left."""
        return 1.0 if self.turn_direction == 'Right' else -1.0

    def turn_to(self, target_heading):
        """Spin on the spot towards `target_heading`.

        Returns True when the heading is within TURN_TOLERANCE degrees, so the
        caller can use it as a non-blocking "am I there yet?" test.
        """
        error = self.heading_error(target_heading)
        if abs(error) <= config.TURN_TOLERANCE:
            self.stop()
            return True

        turn = Robot.clamp(config.TURN_KP * error, config.MAX_TURN_SPEED)
        turn = Robot.with_min_speed(turn)
        self._command(turn, -turn)
        return False

    # ==================================================================
    # Shared mission state
    # ==================================================================
    def set_terrain(self, terrain):
        """Apply the Terrain_Factor and Leg_Time for this terrain."""
        self.terrain = terrain
        self.terrain_factor, self.leg_time = config.TERRAIN_SETTINGS[terrain]

    def reverse_turn_direction(self):
        self.turn_direction = 'Left' if self.turn_direction == 'Right' else 'Right'

    def register_avoidance(self):
        """Called by Behaviours 2, 3 and 4 when a manoeuvre finishes.

        Three manoeuvres inside AVOIDANCE_WINDOW seconds means the robot is
        boxed in between water, a wall and a brick, and repeating the same
        turn will just trap it again - so flip Turn_Direction.
        """
        now = time.monotonic()
        self._avoid_times = [t for t in self._avoid_times
                             if now - t <= config.AVOIDANCE_WINDOW]
        self._avoid_times.append(now)

        if len(self._avoid_times) >= config.AVOIDANCE_LIMIT:
            self.reverse_turn_direction()
            self._avoid_times = []
