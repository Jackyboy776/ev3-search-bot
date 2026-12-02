"""
b_ultrasound.py - Behaviour 4: Ultrasound (priority 4).

Trigger: the ultrasonic sensor sees something closer than Obstacle_Distance
         (20 cm) - a tall brick or a wall.
Action:  use a P controller to park the robot 15 cm from the object, then
         turn 90 degrees in Turn_Direction.

THE P CONTROLLER
----------------
    error  = distance - 15            (+ means too far away, - means too close)
    speed  = Kp * error               (clamped, because the motors only take
                                       -100 to +100 and we do not want to hit
                                       the brick at full speed)

Because `speed` can be negative, the same controller drives forwards when the
robot is too far away and backwards when it has stopped too close.

THE "OBJECT IS CLOSE" PROBLEM
-----------------------------
After parking at 15 cm the object is still closer than 20 cm, so the trigger
is still true.  That is handled by the state machine: while APPROACH or TURN
is running take_control() returns True regardless of the sensor, and once the
turn is finished the robot is normally facing away from the object.
"""

import config
from subsumption import Behavior


class Ultrasound(Behavior):

    PRIORITY = 4
    NAME = 'ULTRASOUND'

    STATE_IDLE = 0
    STATE_APPROACH = 1
    STATE_TURN = 2

    def __init__(self, arbitrator):
        Behavior.__init__(self, arbitrator)
        self.state = Ultrasound.STATE_IDLE
        self.heading = 0.0
        self.turn_target = 0.0

    def take_control(self):
        if self.state != Ultrasound.STATE_IDLE:
            return True
        return self.sensors.distance() < config.OBSTACLE_DISTANCE

    def action(self):
        if self.state == Ultrasound.STATE_IDLE:
            self.start_approach()
        elif self.state == Ultrasound.STATE_APPROACH:
            self.do_approach()
        else:
            if self.robot.turn_to(self.turn_target):
                self.robot.register_avoidance()
                self.state = Ultrasound.STATE_IDLE

    # ------------------------------------------------------------------
    def start_approach(self):
        distance = self.sensors.distance()
        self.heading = self.robot.heading()
        self.screen.message('ULTRASOUND', '%.0f cm - stopping' % distance, hold=1.5)
        self.state = Ultrasound.STATE_APPROACH

    def do_approach(self):
        distance = self.sensors.distance()

        # If the reading jumps away the obstacle was a ghost (a chair leg
        # that moved, a bad echo).  Do not chase it.
        if distance > config.OBSTACLE_DISTANCE + 10.0:
            self.robot.stop()
            self.state = Ultrasound.STATE_IDLE
            return

        error = distance - config.STOP_DISTANCE

        if abs(error) <= config.DISTANCE_TOLERANCE:
            self.begin_turn()
            return

        speed = self.robot.clamp(config.DISTANCE_KP * error,
                                 config.MAX_APPROACH_SPEED)
        self.robot.drive(self.robot.with_min_speed(speed), self.heading)

    def begin_turn(self):
        self.robot.stop()
        sign = self.robot.turn_sign()
        self.turn_target = (self.robot.heading() + sign * config.OBSTACLE_TURN) % 360.0
        self.screen.message('ULTRASOUND', 'Turning away', hold=1.0)
        self.state = Ultrasound.STATE_TURN
