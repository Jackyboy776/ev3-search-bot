#!/usr/bin/env python3
"""
run_checks.py - small, focused tests of the parts that are easy to get wrong.

    python3 tests/run_checks.py

No threads for most of them: each behaviour is ticked by hand at 100 Hz, so
a failure points at one piece of logic rather than at the whole mission.
"""

import sys
import math
import time

import harness
from harness import CheckFailed, Rig, StubArbiter, require, tick, tick_until
import config
import sim_world

W = sim_world.world


def run_move(move, timeout=4.0):
    """Poll a Move to completion, the way the arbitrator would."""
    end = time.monotonic() + timeout
    while not move.update() and time.monotonic() < end:
        time.sleep(0.005)
    return not move.active


# ----------------------------------------------------------------------
# 1. Angles
# ----------------------------------------------------------------------
def angle_maths():
    from robot import Robot

    require(round(Robot.wrap_angle(190.0), 6) == -170.0,
            'wrap_angle(190) = -170 (shortest way round)')
    require(round(Robot.wrap_angle(-190.0), 6) == 170.0,
            'wrap_angle(-190) = +170')
    require(abs(Robot.wrap_angle(360.0)) < 1e-9, 'wrap_angle(360) = 0')

    W.reset_all()
    rig = Rig()
    W.heading = 350.0
    require(round(rig.robot.heading_error(20.0), 6) == 30.0,
            'heading error 350 -> 20 is +30, not -330')

    rig.robot.stop()
    started = time.monotonic()
    arrived = False
    while time.monotonic() - started < 2.0:
        if rig.robot.turn_to(20.0):
            arrived = True
            break
        time.sleep(0.01)
    elapsed = time.monotonic() - started
    require(arrived, 'turn_to(20) from 350 finishes')
    require(abs(rig.robot.heading_error(20.0)) <= config.TURN_TOLERANCE,
            'stopped within %.0f deg of the target'
            % config.TURN_TOLERANCE)
    require(elapsed < 1.0,
            'took the short way round (%.2f s, not %.1f deg the long way)'
            % (elapsed, 330.0))


# ----------------------------------------------------------------------
# 2. Timer
# ----------------------------------------------------------------------
def timer():
    from subsumption import Timer

    t = Timer()
    require(t.elapsed() == 0.0, 'a new Timer reads 0 until started')
    t.start()
    time.sleep(0.08)
    require(0.06 <= t.elapsed() <= 0.25,
            'elapsed() measures real time (%.3f s)' % t.elapsed())
    t.reset()
    require(t.elapsed() == 0.0, 'reset() makes it read 0 again')


# ----------------------------------------------------------------------
# 3. Move
# ----------------------------------------------------------------------
def moves():
    from robot import Move

    W.reset_all()
    rig = Rig()

    # distance: reverse exactly 100 mm, without curving
    move = Move(rig.robot)
    move.start(-config.HAZARD_REVERSE_MM)
    start_left = W.left_position
    start_right = W.right_position
    require(run_move(move), 'the move finishes')

    # check the heading first: if the steering correction has the wrong sign
    # the robot curves, and the distance below would just look odd
    require(abs(rig.robot.heading_error(0.0)) <= 3.0,
            'the reverse held its heading (%.1f deg off)'
            % rig.robot.heading_error(0.0))

    travelled = abs(((W.left_position - start_left)
                     + (W.right_position - start_right)) / 2.0) \
        * sim_world.MM_PER_DEGREE
    require(90.0 <= travelled <= 104.0,
            '10 cm reverse measured by the encoders (%.1f mm)' % travelled)

    # and the 15 cm reverse used by the bumper
    W.reset_all()
    rig = Rig()
    move = Move(rig.robot)
    move.start(-config.BUMPER_REVERSE_MM)
    start_left = W.left_position
    start_right = W.right_position
    run_move(move)
    travelled = abs(((W.left_position - start_left)
                     + (W.right_position - start_right)) / 2.0) \
        * sim_world.MM_PER_DEGREE
    require(140.0 <= travelled <= 156.0,
            '15 cm reverse measured by the encoders (%.1f mm)' % travelled)

    # a jammed robot must not hold the arbitrator for ever
    W.reset_all()
    rig = Rig()
    saved_timeout = config.MOVE_TIMEOUT
    config.MOVE_TIMEOUT = 0.4
    W.max_speed_deg_s = 0.0
    move = Move(rig.robot)
    move.start(-100.0)
    started = time.monotonic()
    while not move.update() and time.monotonic() - started < 2.0:
        time.sleep(0.005)
    elapsed = time.monotonic() - started
    require(not move.active, 'a jammed reverse gives up instead of blocking')
    require(0.35 <= elapsed <= 1.0,
            'gave up after ~MOVE_TIMEOUT (%.2f s)' % elapsed)
    config.MOVE_TIMEOUT = saved_timeout
    W.max_speed_deg_s = 1000.0

    # two behaviours reversing at once must not share one Move
    W.reset_all()
    rig = Rig()
    first = Move(rig.robot)
    second = Move(rig.robot)
    first.start(-100.0)
    time.sleep(0.15)
    before = (first.distance, first.speed, first.start_left, first.start_right)
    second.start(-300.0)
    after = (first.distance, first.speed, first.start_left, first.start_right)
    require(before == after,
            "a second behaviour's Move does not overwrite the first's state")
    rig.robot.stop()


# ----------------------------------------------------------------------
# 4. Motor write cache
# ----------------------------------------------------------------------
def motor_cache():
    W.reset_all()
    rig = Rig()
    W.heading = 0.0
    rig.robot.stop()

    W.on_calls = 0
    for _ in range(20):
        rig.robot.drive(30.0, 0.0)
    require(W.on_calls == 2,
            '20 identical drive() calls write the motors twice, not 40 (%d)'
            % W.on_calls)

    rig.robot.stop()
    W.on_calls = 0
    rig.robot.drive(30.0, 0.0)
    require(W.on_calls == 2, 'after stop() the command is sent again')

    rig.robot.stop()
    W.on_calls = 0
    rig.robot.drive(30.0, 0.0)
    rig.robot.drive(60.0, 0.0)
    require(W.on_calls == 4, 'a real speed change is written immediately')
    rig.robot.stop()


# ----------------------------------------------------------------------
# 5. Odometry
# ----------------------------------------------------------------------
def odometry():
    W.reset_all()
    rig = Rig()
    rig.robot.reset()

    end = time.monotonic() + 1.5
    while time.monotonic() < end:
        rig.robot.drive(30.0, 0.0)
        rig.robot.update_odometry()
        time.sleep(0.01)
    rig.robot.stop()

    real = math.hypot(W.x, W.y)
    told = math.hypot(rig.robot.x, rig.robot.y)
    require(real > 10.0, 'drove %.1f cm' % real)
    require(abs(told - real) <= max(2.0, 0.05 * real),
            'odometry agrees with the world (%.1f cm reported, %.1f cm real)'
            % (told, real))


# ----------------------------------------------------------------------
# 6. Light sensor
# ----------------------------------------------------------------------
def classification():
    from sensors import SensorManager

    # The thresholds are recalibrated in the lab, so build the boundary cases
    # from config instead of hard-coding 70/50/30/13: the test has to follow
    # the student's numbers, not the placeholder ones.
    t = config.SHADE_THRESHOLDS
    require(all(t[i] > t[i + 1] for i in range(len(t) - 1)),
            'thresholds run highest to lowest (%s)'
            % ', '.join('%g' % value for value in t))

    cases = [(100, 'White'), (0, 'Black')]
    names = [('White', 'Light grey'), ('Light grey', 'Mid grey'),
             ('Mid grey', 'Dark grey'), ('Dark grey', 'Black')]
    for boundary, (above, below) in zip(t, names):
        cases.append((boundary, above))
        cases.append((boundary - 1, below))

    for value, shade in cases:
        require(SensorManager.classify(value) == shade,
                '%3g reads as %s' % (value, shade))


def debounce():
    from sensors import SensorManager

    W.reset_all()
    W.light_noise = 0.0
    W.light_override = 80.0
    sensors = SensorManager()
    time.sleep(0.25)
    sensors.update()
    require(sensors.shade == 'White', 'settles on White')

    # 0.15 s of black is a shadow or an edge, not a new shade
    W.light_override = 6.0
    end = time.monotonic() + 0.15
    while time.monotonic() < end:
        sensors.update()
        time.sleep(0.01)
    require(sensors.shade == 'White',
            '0.15 s of black is ignored (SHADE_SETTLE_TIME is %.1f s)'
            % config.SHADE_SETTLE_TIME)

    end = time.monotonic() + 0.25
    while time.monotonic() < end:
        sensors.update()
        time.sleep(0.01)
    require(sensors.shade == 'Black', 'black accepted once it has settled')

    # a one-tick glitch must not start a timer that later fires
    W.light_override = 80.0
    end = time.monotonic() + 0.3
    while time.monotonic() < end:
        sensors.update()
        time.sleep(0.01)
    require(sensors.shade == 'White', 'back to White')


# ----------------------------------------------------------------------
# 7. Arbitration
# ----------------------------------------------------------------------
def priority():
    from subsumption import Arbitrator
    from b_search import Search
    from b_terrain import Terrain
    from b_hazard import Hazard
    from b_bumper import Bumper
    from b_ultrasound import Ultrasound
    from b_survivor import Survivor
    from b_button import ButtonStop

    classes = [Search, Terrain, Hazard, Bumper, Ultrasound, Survivor, ButtonStop]
    priorities = [cls.PRIORITY for cls in classes]
    require(priorities == [0, 1, 2, 3, 4, 5, 6],
            'priorities are 0..6 in brief order')
    require(len(set(priorities)) == 7, 'no two behaviours share a priority')

    class Fake(object):
        def __init__(self, cls, wants):
            self.NAME = cls.NAME
            self.PRIORITY = cls.PRIORITY
            self.wants_control = wants

    def choose(wants):
        arbiter = Arbitrator.__new__(Arbitrator)
        arbiter.behaviours = [Fake(cls, flag)
                              for cls, flag in zip(classes, wants)]
        return arbiter.choose()

    require(choose([True] * 7) is not None
            and choose([True] * 7).NAME == 'BUTTON',
            'with all seven asking, Button wins')
    require(choose([True] * 6 + [False]).NAME == 'SURVIVOR',
            'without Button, Survivor wins')
    require(choose([True, False, False, False, False, False, False]).NAME
            == 'SEARCH', 'Search runs when it is the only one asking')
    require(choose([False] * 7) is None, 'nobody asking means no action()')
    require(choose([False, True, True, True, True, False, False]).NAME
            == 'ULTRASOUND', 'the highest flag wins, not the last one set')


# ----------------------------------------------------------------------
# 8. Survivor false-positive guard
# ----------------------------------------------------------------------
def survivor_guard():
    from b_survivor import Survivor

    W.reset_all()
    rig = Rig()
    arbiter = StubArbiter(rig)
    survivor = Survivor(arbiter)

    W.add_ahead(18, 30, 30, 'wall', 'wall')
    W.light_override = 6.0

    require(tick_until(survivor,
                       lambda: survivor.state == survivor.STATE_BEACON,
                       2.0),
            'black starts the beacon')

    tick(survivor, 1.0)
    require(survivor.state == survivor.STATE_BEACON,
            'a wall 18 cm away with no clear space is not a rescue')

    W.remove('wall')
    tick(survivor, 0.3)
    require(survivor.seen_clear, 'open space switches the guard off')

    # one bad echo from the NXT sensor
    W.add_ahead(18, 30, 30, 'wall', 'echo')
    tick(survivor, 0.08)
    W.remove('echo')
    tick(survivor, 0.4)
    require(survivor.state == survivor.STATE_BEACON,
            'a single bad echo is not a rescue')

    W.add_ahead(18, 30, 30, 'wall', 'real rescue')
    tick(survivor, 0.1)
    require(survivor.state == survivor.STATE_BEACON,
            'a close reading is not believed instantly')
    tick(survivor, 0.5)
    require(survivor.state == survivor.STATE_ARRIVED,
            'confirmed after RESCUE_CONFIRM_TIME (%.1f s)'
            % config.RESCUE_CONFIRM_TIME)


# ----------------------------------------------------------------------
# Runner
# ----------------------------------------------------------------------
SECTIONS = [
    ('angles across the 0/360 seam', angle_maths),
    ('Timer', timer),
    ('Move: distance, timeout, independence', moves),
    ('motor write cache', motor_cache),
    ('odometry in centimetres', odometry),
    ('light-sensor thresholds', classification),
    ('light-sensor debounce', debounce),
    ('priority arbitration', priority),
    ('survivor: no false rescue', survivor_guard),
]


def main():
    print('Search Bot - unit checks')
    print()

    failures = []
    sim_world.start()
    try:
        for name, function in SECTIONS:
            print(name)
            try:
                function()
            except CheckFailed as error:
                failures.append((name, str(error)))
                print('  [FAIL] %s' % error)
            except Exception as error:            # noqa: BLE001 - report it
                failures.append((name, '%s: %s' % (type(error).__name__, error)))
                print('  [FAIL] unexpected %s: %s'
                      % (type(error).__name__, error))
            print()
    finally:
        sim_world.stop()

    if failures:
        print('%d section(s) failed:' % len(failures))
        for name, message in failures:
            print('  - %s: %s' % (name, message))
        return 1

    print('All %d sections passed.' % len(SECTIONS))
    return 0


if __name__ == '__main__':
    sys.exit(main())
