#!/usr/bin/env python3
"""
brick_bench_test.py - the test that catches what a simulator cannot.

Run this ON THE EV3, on the floor, with about a metre of clear space in
front of the robot:

    scp brick_bench_test.py robot@ev3dev.local:~/search_bot/
    ssh robot@ev3dev.local
    cd ~/search_bot
    python3 brick_bench_test.py

It measures the four things that decide whether config.py is right:

    1. both motors drive the robot forward (not one backwards),
    2. "turn right" really does turn right - the gyro sign,
    3. how accurately turn_to() stops on 90 degrees,
    4. how far the robot drifts when driven straight open-loop.

Nothing is written to config.py: the script prints the numbers and you
decide.  It uses sleep() freely - it is a lab tool, not a behaviour.
"""

import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
for path in (HERE, os.path.dirname(HERE)):
    if path not in sys.path:
        sys.path.insert(0, path)

import config
from robot import Robot
from sensors import SensorManager

passed = []
failed = []


def report(name, ok, detail):
    print('%-30s %s   %s' % (name, 'PASS' if ok else 'FAIL', detail))
    if ok:
        passed.append(name)
    else:
        failed.append(name)


def wheel_travel(motor, seconds=0.8, speed=20):
    """Run one wheel and return the distance its encoder saw, in mm."""
    start = motor.position
    motor.on(speed)
    time.sleep(seconds)
    motor.stop()
    time.sleep(0.2)
    return (motor.position - start) * math.pi * config.WHEEL_DIAMETER_MM / 360.0


def main():
    print('Search Bot - bench test')
    print('The robot will drive forward and turn three times.')
    print('Keep 1 m clear in front of it.  Starting in 3 s...')
    for count in (3, 2, 1):
        print('  %d' % count)
        time.sleep(1.0)
    print()

    sensors = SensorManager()
    robot = Robot(sensors)
    robot.reset()
    time.sleep(0.5)

    # ---- 1. motors --------------------------------------------------
    left_mm = wheel_travel(robot.left)
    right_mm = wheel_travel(robot.right)
    report('left motor (port B)', left_mm > 5.0, '%.0f mm of forward travel' % left_mm)
    report('right motor (port C)', right_mm > 5.0, '%.0f mm of forward travel' % right_mm)
    if left_mm < 5.0 or right_mm < 5.0:
        print('    -> check the cable and the port letter; a motor that does')
        print('       not turn will make every manoeuvre fail.')

    # ---- 2. gyro sign ----------------------------------------------
    sensors.reset_gyro()
    time.sleep(0.5)
    before = sensors.heading()
    robot.left.on(20)
    robot.right.on(-20)          # left forward, right back = turn right
    time.sleep(0.7)
    robot.stop()
    time.sleep(0.3)
    change = robot.wrap_angle(sensors.heading() - before)
    sign_ok = change > 10.0
    report('turning right raises heading', sign_ok,
           '%+.1f deg with GYRO_SIGN = %d'
           % (change, config.GYRO_SIGN))
    if not sign_ok:
        print('    -> the robot turned one way and the gyro reported the')
        print('       other.  Either set GYRO_SIGN = %d in config.py, or swap'
              % (-config.GYRO_SIGN))
        print('       the two motor cables (which one is up to you).')

    # ---- 3. turn accuracy ------------------------------------------
    if sign_ok:
        errors = []
        worst_time = 0.0
        for _ in range(3):
            target = (robot.heading() + 90.0) % 360.0
            started = time.monotonic()
            while not robot.turn_to(target):
                time.sleep(0.01)
                if time.monotonic() - started > 8.0:
                    break
            elapsed = time.monotonic() - started
            worst_time = max(worst_time, elapsed)
            time.sleep(0.2)
            errors.append(robot.heading_error(target))
        worst = max(abs(error) for error in errors)
        report('turn_to 90 deg accuracy',
               worst <= config.TURN_TOLERANCE + 1.5,
               'errors %s deg, slowest %.1f s'
               % (', '.join('%+.1f' % error for error in errors), worst_time))
        if worst > config.TURN_TOLERANCE + 1.5:
            print('    -> if it stops short (undershoot), raise TURN_KP a little.')
            print('       if it overshoots and comes back, lower MAX_TURN_SPEED;')
            print('       either way, check the wheels are not slipping on the floor.')
    else:
        print('turn_to 90 deg accuracy        SKIP   (fix the gyro sign first)')

    # ---- 4. straight-line drift ------------------------------------
    sensors.reset_gyro()
    time.sleep(0.5)
    before = sensors.heading()
    robot.left.on(30)
    robot.right.on(30)
    time.sleep(2.0)
    robot.stop()
    time.sleep(0.3)
    drift = robot.wrap_angle(sensors.heading() - before)
    report('straight drift over 2 s', abs(drift) <= 15.0,
           '%+.1f deg open loop' % drift)
    print('    (this is the wheel mismatch the gyro controller has to correct;')
    print('     quote it in the report as the open-loop heading error)')

    # ---- 5. sensors ------------------------------------------------
    light = sensors.light.reflected_light_intensity
    distance = sensors.distance()
    report('light sensor', 0 <= light <= 100, 'reading %d (0-100)' % light)
    report('ultrasonic sensor', 0 <= distance <= 255,
           'reading %.0f cm' % distance)
    report('touch sensor at rest', not sensors.pressed(), 'not pressed')
    print('    -> run calibrate.py to measure all five shades and to check')
    print('       the ultrasonic reading against a ruler.')

    # ---- summary ---------------------------------------------------
    print()
    print('%d passed, %d failed' % (len(passed), len(failed)))
    if failed:
        print('Look at: %s' % ', '.join(failed))
        return 1

    print()
    print('config.py looks consistent with this brick:')
    print('  GYRO_SIGN       = %d' % config.GYRO_SIGN)
    print('  TURN_TOLERANCE  = %.1f deg' % config.TURN_TOLERANCE)
    return 0


if __name__ == '__main__':
    sys.exit(main())
