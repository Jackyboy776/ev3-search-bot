"""
sim_world.py - a 2-D world that stands in for the EV3 hardware.

Only the test harness uses this file.  The robot program never imports it:
the fake ev3dev2 package (tests/fakes/ev3dev2) reads this world instead of
reading the brick:

    LargeMotor.on()                  -> set_motor()
    LightSensor.reflected_light      -> light_reading()
    UltrasonicSensor.distance_cm     -> distance_cm()
    TouchSensor.is_pressed           -> bumper_pressed()
    GyroSensor.angle                 -> the pose heading

The model is deliberately small: two wheels on a 12 cm track, wheel encoders
in degrees, a gyro that reports the true heading, and flat features that the
robot can see, bump into or drive over.

    kind 'wall'    tall  - the ultrasonic sensor sees it
    kind 'low'     short - only the bumper feels it
    kind 'rescue'  tall  - the rescue robot
    kind 'patch'   flat  - sets the light reading under the robot
"""

import math
import random
import threading
import time

import config

#: wheel geometry taken from the code under test, so the simulator and the
#: robot cannot drift apart when WHEEL_DIAMETER_MM is changed on the brick
MM_PER_DEGREE = config.MM_PER_DEGREE      # 0.489 mm per encoder degree
CM_PER_DEGREE = config.CM_PER_DEGREE      # 0.0489 cm per encoder degree


class Feature(object):
    """An oriented box: centre, half width (right), half depth (forward)."""

    def __init__(self, cx, cy, hw, hh, angle, kind, label, value=None):
        self.cx = cx
        self.cy = cy
        self.hw = hw
        self.hh = hh
        self.angle = angle
        self.kind = kind
        self.label = label
        self.value = value

    # -- geometry -------------------------------------------------------
    def to_local(self, x, y):
        """World point -> (right, forward) in this box's frame."""
        a = math.radians(self.angle)
        ca, sa = math.cos(a), math.sin(a)
        px, py = x - self.cx, y - self.cy
        return (px * ca - py * sa, px * sa + py * ca)

    def contains(self, x, y, margin=0.0):
        lx, ly = self.to_local(x, y)
        return abs(lx) <= self.hw + margin and abs(ly) <= self.hh + margin

    def ray_distance(self, x, y, heading):
        """Distance from (x, y) to this box along `heading`, or None."""
        a = math.radians(self.angle)
        ca, sa = math.cos(a), math.sin(a)
        h = math.radians(heading)
        dx, dy = math.sin(h), math.cos(h)

        lx, ly = self.to_local(x, y)
        ldx = dx * ca - dy * sa
        ldy = dx * sa + dy * ca

        tmin, tmax = 0.0, 1e9
        for origin, direction, half in ((lx, ldx, self.hw),
                                        (ly, ldy, self.hh)):
            if abs(direction) < 1e-9:
                if abs(origin) > half:
                    return None
            else:
                t1 = (-half - origin) / direction
                t2 = (half - origin) / direction
                if t1 > t2:
                    t1, t2 = t2, t1
                if t1 > tmin:
                    tmin = t1
                if t2 < tmax:
                    tmax = t2
                if tmin > tmax:
                    return None
        return tmin if tmin > 1e-6 else None


class World(object):
    """The robot, its sensors and everything it can meet."""

    def __init__(self):
        self.lock = threading.RLock()
        self.running = False
        self.thread = None
        self.dt = 0.004                 # physics step (250 Hz)

        # ---- pose ------------------------------------------------------
        self.x = 0.0                    # cm, East positive
        self.y = 0.0                    # cm, North positive
        self.heading = 0.0              # degrees clockwise from North

        # ---- wheels ----------------------------------------------------
        self.left_speed = 0.0           # % of full speed
        self.right_speed = 0.0
        self.left_position = 0.0        # encoder degrees
        self.right_position = 0.0
        self.max_speed_deg_s = 1000.0   # EV3 large motor, free running
        self.right_bias = 0.97          # right wheel runs 3 % slow
        self.track_cm = 12.0
        self.bumper_offset_cm = 8.0     # centre -> front bumper
        self.bumper_margin_cm = 3.0

        # ---- sensors ---------------------------------------------------
        self.light_override = None      # bypass the patches (unit tests)
        self.light_noise = 1.0          # +- % on every light reading
        self.left_button = False

        # ---- bookkeeping for the tests ---------------------------------
        self.features = []
        self.sound_log = []
        self.screen_rows = ['']
        self.on_calls = 0

    # ==================================================================
    # Simulated hardware API used by the fake ev3dev2 package
    # ==================================================================
    def set_motor(self, address, speed):
        speed = max(-100.0, min(100.0, float(speed)))
        with self.lock:
            self.on_calls += 1
            if address == 'outB':
                self.left_speed = speed
            else:
                self.right_speed = speed

    def motor_position(self, address):
        with self.lock:
            if address == 'outB':
                return self.left_position
            return self.right_position

    def light_reading(self):
        with self.lock:
            if self.light_override is not None:
                value = float(self.light_override)
            else:
                value = 80.0
                for feature in self.features:
                    if feature.kind == 'patch' and feature.contains(self.x,
                                                                   self.y):
                        value = float(feature.value)
            if self.light_noise:
                value += random.uniform(-self.light_noise, self.light_noise)
            return max(0, int(round(value)))

    def distance_cm(self):
        with self.lock:
            best = 255.0
            for feature in self.features:
                if feature.kind not in ('wall', 'rescue'):
                    continue
                distance = feature.ray_distance(self.x, self.y, self.heading)
                if distance is not None and distance < best:
                    best = distance
            return max(0, int(round(best)))

    def bumper_pressed(self):
        with self.lock:
            h = math.radians(self.heading)
            fx = self.x + math.sin(h) * self.bumper_offset_cm
            fy = self.y + math.cos(h) * self.bumper_offset_cm
            for feature in self.features:
                if feature.kind in ('low', 'wall') and \
                        feature.contains(fx, fy, self.bumper_margin_cm):
                    return True
            return False

    # ==================================================================
    # Placing features
    # ==================================================================
    def add_at(self, cx, cy, width, depth, angle, kind, label, value=None):
        with self.lock:
            feature = Feature(cx, cy, width / 2.0, depth / 2.0, angle,
                              kind, label, value)
            self.features.append(feature)
            return feature

    def add_ahead(self, distance, width, depth, kind, label, value=None):
        """Put a box in front of the robot: near face `distance` cm ahead."""
        with self.lock:
            h = math.radians(self.heading)
            centre = distance + depth / 2.0
            cx = self.x + math.sin(h) * centre
            cy = self.y + math.cos(h) * centre
            return self.add_at(cx, cy, width, depth, self.heading,
                               kind, label, value)

    def add_under(self, value, label='patch', size=16.0):
        """A floor patch centred on the robot."""
        with self.lock:
            return self.add_at(self.x, self.y, size, size, self.heading,
                               'patch', label, value)

    def remove(self, label):
        with self.lock:
            self.features = [f for f in self.features if f.label != label]

    def clear_features(self):
        with self.lock:
            self.features = []

    # ==================================================================
    # Recording what the program did
    # ==================================================================
    def record_screen(self, rows):
        with self.lock:
            self.screen_rows = list(rows)

    def record_sound(self, notes):
        with self.lock:
            self.sound_log.append(notes)

    # ==================================================================
    # Running the physics
    # ==================================================================
    def start(self):
        if self.running:
            return
        self.running = True
        self.thread = threading.Thread(target=self._loop, name='SimWorld')
        self.thread.daemon = True
        self.thread.start()

    def stop(self):
        self.running = False
        if self.thread is not None:
            self.thread.join(1.0)
            self.thread = None
        with self.lock:
            self.left_speed = 0.0
            self.right_speed = 0.0

    def _loop(self):
        last = time.monotonic()
        while self.running:
            time.sleep(self.dt)
            now = time.monotonic()
            dt = now - last
            last = now
            if dt > 0.05:               # a long pause in the test, not physics
                dt = 0.05
            self.step(dt)

    def step(self, dt):
        with self.lock:
            vl = self.left_speed / 100.0 * self.max_speed_deg_s * CM_PER_DEGREE
            vr = (self.right_speed / 100.0 * self.max_speed_deg_s
                  * CM_PER_DEGREE * self.right_bias)

            # left wheel faster than right -> clockwise -> heading increases
            self.heading = (self.heading
                            + (vl - vr) / self.track_cm * (180.0 / math.pi) * dt
                            ) % 360.0

            distance = (vl + vr) / 2.0 * dt
            h = math.radians(self.heading)
            self.x += distance * math.sin(h)
            self.y += distance * math.cos(h)

            self.left_position += self.left_speed / 100.0 * self.max_speed_deg_s * dt
            self.right_position += (self.right_speed / 100.0
                                    * self.max_speed_deg_s * self.right_bias * dt)

    # ==================================================================
    # Resetting between tests
    # ==================================================================
    def reset_pose(self):
        with self.lock:
            self.x = 0.0
            self.y = 0.0
            self.heading = 0.0
            self.left_position = 0.0
            self.right_position = 0.0
            self.left_speed = 0.0
            self.right_speed = 0.0

    def reset_all(self):
        """A completely fresh world - used at the start of every test."""
        with self.lock:
            self.features = []
            self.sound_log = []
            self.screen_rows = ['']
            self.on_calls = 0
            self.light_override = None
            self.light_noise = 1.0
            self.left_button = False
            self.right_bias = 0.97
            self.max_speed_deg_s = 1000.0
        self.reset_pose()


# ----------------------------------------------------------------------
# One shared world, because the fake hardware classes are global imports
# ----------------------------------------------------------------------
world = World()


def start():
    world.start()


def stop():
    world.stop()


def set_motor(address, speed):
    world.set_motor(address, speed)


def motor_position(address):
    return world.motor_position(address)


def light_reading():
    return world.light_reading()


def distance_cm():
    return world.distance_cm()


def bumper_pressed():
    return world.bumper_pressed()


def reset_heading():
    with world.lock:
        world.heading = 0.0


def record_screen(rows):
    world.record_screen(rows)


def record_sound(notes):
    world.record_sound(notes)
