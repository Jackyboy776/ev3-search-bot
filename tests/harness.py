"""
harness.py - puts the real robot program on top of the fake brick.

Every test in this folder starts with `import harness`, which

  1. adds tests/fakes to sys.path, so "import ev3dev2" finds the fake motors,
     screen and sensors instead of the real library,
  2. adds search_bot/ to sys.path, so "import config", "import robot", ...
     find the actual files that go on the brick,
  3. provides Session (the whole program wired up, exactly as main.py does)
     and Rig (just the hardware, for small unit checks).
"""

import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
PROJECT = os.path.join(ROOT, 'search_bot')


def install():
    for path in (PROJECT, os.path.join(HERE, 'fakes')):
        if path not in sys.path:
            sys.path.insert(0, path)


install()

import config                    # noqa: E402  (after install())
import sim_world                 # noqa: E402


class CheckFailed(Exception):
    """A test assertion failed."""


def require(condition, message):
    """Print [ok] and carry on, or stop the test with a clear message."""
    if not condition:
        raise CheckFailed(message)
    print('  [ok]   %s' % message)


def use_fast_timings():
    """Shrink the time-based constants so a mission test takes seconds.

    The brief's values (Leg_Time 4 s, sweep every 5 s) stay in config.py;
    only this test process overrides them, and every run prints the values
    it used so a result is never mistaken for a real-time one.
    """
    config.LEG_TIME = 2.5
    config.SHIFT_TIME = 0.4
    config.TERRAIN_SETTINGS = {
        'Open ground': (1.0, 2.5),
        'Grassland':   (0.6, 2.5),
        'Sand':        (0.4, 3.0),
    }
    config.ALERT_PERIOD = 0.35
    config.BEACON_SWEEP_PERIOD = 0.4
    config.MOVE_TIMEOUT = 3.0


class Rig(object):
    """Just the hardware objects - no threads, no behaviours."""

    def __init__(self):
        from outputs import Screen, Speaker
        from robot import Robot
        from sensors import SensorManager

        self.sensors = SensorManager()
        self.screen = Screen()
        self.speaker = Speaker()
        self.robot = Robot(self.sensors)


class StubArbiter(object):
    """Just the attributes Behavior.__init__ takes from an arbitrator."""

    def __init__(self, rig):
        self.sensors = rig.sensors
        self.robot = rig.robot
        self.screen = rig.screen
        self.speaker = rig.speaker
        self.current = None


def tick_until(behaviour, predicate, timeout):
    """Drive one behaviour by hand at 100 Hz until predicate() is true.

    This is what the arbitrator does, without the threads: it makes the
    state machines deterministic enough to test a single behaviour.  The
    arbitrator's other job - sensors.update() - is done here too, because
    the debounced shade is what many take_control() methods read.
    """
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        behaviour.arbitrator.sensors.update()
        behaviour.wants_control = behaviour.take_control()
        if behaviour.wants_control:
            behaviour.action()
        if predicate():
            return True
        time.sleep(config.LOOP_DELAY)
    return predicate()


def tick(behaviour, seconds):
    """Run one behaviour for `seconds`, whether it asks for control or not."""
    tick_until(behaviour, lambda: False, seconds)


class Session(object):
    """The whole program: all seven behaviours and a real arbitrator."""

    def __init__(self):
        from subsumption import Arbitrator
        from b_bumper import Bumper
        from b_button import ButtonStop
        from b_hazard import Hazard
        from b_search import Search
        from b_survivor import Survivor
        from b_terrain import Terrain
        from b_ultrasound import Ultrasound

        self.rig = Rig()
        self.arb = Arbitrator(self.rig.sensors, self.rig.robot,
                              self.rig.screen, self.rig.speaker)

        self.button = ButtonStop(self.arb)
        self.survivor = Survivor(self.arb)
        self.ultrasound = Ultrasound(self.arb)
        self.bumper = Bumper(self.arb)
        self.hazard = Hazard(self.arb)
        self.terrain = Terrain(self.arb)
        self.search = Search(self.arb)

        # highest priority first, exactly as main.py adds them
        self.behaviours = [self.button, self.survivor, self.ultrasound,
                           self.bumper, self.hazard, self.terrain,
                           self.search]
        for behaviour in self.behaviours:
            self.arb.add(behaviour)

        # Record every action() that actually runs, and the heading reached
        # at the end of every avoidance manoeuvre.
        self.trace = []
        self.avoid_headings = []
        self.t0 = time.monotonic()
        for behaviour in self.behaviours:
            behaviour.action = self._spy(behaviour, behaviour.action)
        self.rig.robot.register_avoidance = self._avoidance_spy(
            self.rig.robot.register_avoidance)
        self._watch = None

    # -- instrumentation ------------------------------------------------
    def _spy(self, behaviour, original):
        def wrapper():
            self.trace.append((time.monotonic() - self.t0, behaviour.NAME))
            original()
        return wrapper

    def _avoidance_spy(self, original):
        def wrapper():
            self.avoid_headings.append(self.rig.robot.heading())
            original()
        return wrapper

    # -- running --------------------------------------------------------
    def start(self):
        sim_world.world.start()
        sim_world.world.reset_pose()
        self.rig.robot.reset()
        self.search.begin_leg()
        self.t0 = time.monotonic()
        self.trace = []
        self.arb.start()

    def start_watch(self, stream=None):
        """Print each change of behaviour while the mission runs."""
        stream = stream or sys.stdout

        def loop():
            last = None
            while self.arb.running:
                name = self.current_name()
                if name != last:
                    stream.write('  %6.2f s   %s\n' % (time.monotonic() - self.t0,
                                                       name))
                    stream.flush()
                    last = name
                time.sleep(0.02)

        self._watch = threading.Thread(target=loop, name='Watcher')
        self._watch.daemon = True
        self._watch.start()

    def stop(self):
        self.arb.stop()
        self.arb.shutdown()
        sim_world.world.stop()

    # -- looking at what happened ---------------------------------------
    def current_name(self):
        if self.arb.current is None:
            return '-'
        return self.arb.current.NAME

    def sequence(self):
        """The behaviours in the order they first took control."""
        seen = []
        for _, name in self.trace:
            if not seen or seen[-1] != name:
                seen.append(name)
        return seen

    def wait_until(self, predicate, timeout, description):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return time.monotonic() - self.t0
            time.sleep(0.01)
        raise CheckFailed('%s (waited %.1f s)' % (description, timeout))

    def wait_for(self, name, timeout):
        return self.wait_until(lambda: self.current_name() == name,
                               timeout, '%s to take control' % name)
