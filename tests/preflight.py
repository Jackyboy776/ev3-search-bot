#!/usr/bin/env python3
"""
preflight.py - check that the source obeys the brief before you run it.

    python3 tests/preflight.py

This needs neither the brick nor the simulator: it only reads the files in
search_bot/ and checks them against the rules in the project brief.

    * every file is valid Python 3.5 syntax
    * nothing in an action() blocks (no sleep, no on_for_seconds, no loops)
    * every behaviour is a stand-alone class with take_control() and action()
    * the seven priorities are 0..6, one each, in brief order
    * sensors are only read through the SensorManager
    * motors are only touched by Robot
    * main() registers all seven and stops the motors in a finally block
"""

import ast
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.join(os.path.dirname(HERE), 'search_bot')

BEHAVIOUR_FILES = ['b_search.py', 'b_terrain.py', 'b_hazard.py',
                   'b_bumper.py', 'b_ultrasound.py', 'b_survivor.py',
                   'b_button.py']
EXPECTED_PRIORITY = {
    'Search': 0,
    'Terrain': 1,
    'Hazard': 2,
    'Bumper': 3,
    'Ultrasound': 4,
    'Survivor': 5,
    'ButtonStop': 6,
}
BLOCKING_MOTOR_CALLS = ('on_for_seconds', 'on_for_degrees',
                        'on_for_rotations', 'wait_until_not_moving',
                        'run_forever', 'run_to_abs_pos', 'run_to_rel_pos')


class Failure(Exception):
    pass


def python_files():
    return sorted(name for name in os.listdir(PROJECT)
                  if name.endswith('.py'))


def read(name):
    with open(os.path.join(PROJECT, name)) as handle:
        return handle.read()


def parse(name):
    return ast.parse(read(name), filename=name)


def call_name(node):
    func = node.func
    if isinstance(func, ast.Name):
        return func.id
    if isinstance(func, ast.Attribute):
        return func.attr
    return ''


# ----------------------------------------------------------------------
# The checks
# ----------------------------------------------------------------------
def grammar():
    files = python_files()
    for name in files:
        try:
            tree = ast.parse(read(name), filename=name, feature_version=(3, 5))
        except SyntaxError as error:
            raise Failure('%s line %s: %s (Python 3.6+ syntax?)'
                          % (name, error.lineno, error.msg))
        # feature_version rejects most newer syntax, but not f-strings, so
        # check those by hand: the brick's Python is 3.5 and would die on
        # the first f-string at run time.
        for node in ast.walk(tree):
            if isinstance(node, ast.JoinedStr):
                raise Failure('%s line %s: f-string - that is Python 3.6+, '
                              'the brick runs 3.5' % (name, node.lineno))
    return 'all %d files are valid Python 3.5 (no f-strings)' % len(files)


def actions_do_not_block():
    checked = 0
    for name in python_files():
        tree = parse(name)
        for node in ast.walk(tree):
            if not isinstance(node, ast.FunctionDef):
                continue
            if node.name not in ('action', 'take_control'):
                continue
            checked += 1
            for child in ast.walk(node):
                if isinstance(child, ast.Call):
                    called = call_name(child)
                    if called == 'sleep':
                        raise Failure('%s: sleep() inside %s()'
                                      % (name, node.name))
                    if called in BLOCKING_MOTOR_CALLS:
                        raise Failure('%s: %s() inside %s() - it blocks'
                                      % (name, called, node.name))
                if isinstance(child, ast.While):
                    raise Failure('%s: while loop inside %s() - use a Timer'
                                  % (name, node.name))
    return '%d action()/take_control() methods never block' % checked


def behaviours_are_classes():
    seen = {}
    for name in BEHAVIOUR_FILES:
        tree = parse(name)
        classes = [n for n in tree.body if isinstance(n, ast.ClassDef)]
        if len(classes) != 1:
            raise Failure('%s should define exactly one class, found %d'
                          % (name, len(classes)))
        cls = classes[0]
        bases = [b.id for b in cls.bases if isinstance(b, ast.Name)]
        if 'Behavior' not in bases:
            raise Failure('%s: %s does not inherit from Behavior'
                          % (name, cls.name))
        methods = set(n.name for n in cls.body if isinstance(n, ast.FunctionDef))
        for required in ('take_control', 'action'):
            if required not in methods:
                raise Failure('%s: %s has no %s()'
                              % (name, cls.name, required))
        constants = {}
        for statement in cls.body:
            if isinstance(statement, ast.Assign) and \
                    len(statement.targets) == 1 and \
                    isinstance(statement.targets[0], ast.Name):
                constants[statement.targets[0].id] = statement.value
        for required in ('PRIORITY', 'NAME'):
            if required not in constants:
                raise Failure('%s: %s has no %s'
                              % (name, cls.name, required))
        seen[cls.name] = ast.literal_eval(constants['PRIORITY'])
    if set(seen) != set(EXPECTED_PRIORITY):
        raise Failure('behaviour classes are %s, expected %s'
                      % (sorted(seen), sorted(EXPECTED_PRIORITY)))
    for cls_name, priority in EXPECTED_PRIORITY.items():
        if seen[cls_name] != priority:
            raise Failure('%s must have PRIORITY %d, has %d'
                          % (cls_name, priority, seen[cls_name]))
    if len(set(seen.values())) != len(seen):
        raise Failure('two behaviours share a priority')
    return 'seven stand-alone behaviours, priorities 0-6'


def sensors_only_through_manager():
    for name in python_files():
        if name in ('sensors.py', 'calibrate.py'):
            continue
        if 'ev3dev2.sensor' in read(name):
            raise Failure('%s imports a sensor directly - use SensorManager'
                          % name)
    return 'only SensorManager touches ev3dev2.sensor'


def motors_only_in_robot():
    for name in python_files():
        if name == 'robot.py':
            continue
        if 'ev3dev2.motor' in read(name):
            raise Failure('%s imports a motor directly - only robot.py may'
                          % name)
    return 'only Robot touches ev3dev2.motor'


def no_sleep_outside_framework():
    allowed = ('main.py', 'calibrate.py', 'subsumption.py')
    for name in python_files():
        if name in allowed:
            continue
        for node in ast.walk(parse(name)):
            if isinstance(node, ast.Call) and call_name(node) == 'sleep':
                raise Failure('%s calls sleep() - use a Timer' % name)
    return 'no sleep() anywhere except main()/calibrate()/the thread loop'


def registered_in_main():
    source = read('main.py')
    for cls_name in EXPECTED_PRIORITY:
        if cls_name not in source:
            raise Failure('main.py never mentions %s' % cls_name)
    adds = [n for n in ast.walk(parse('main.py'))
            if isinstance(n, ast.Call) and call_name(n) == 'add']
    if len(adds) != 7:
        raise Failure('main.py calls arbitrator.add() %d times, expected 7'
                      % len(adds))
    return 'main.py registers all seven behaviours'


def shutdown_is_safe():
    for node in ast.walk(parse('main.py')):
        if isinstance(node, ast.Try) and node.finalbody:
            calls = []
            for statement in node.finalbody:
                calls.extend(ast.walk(statement))
            names = [call_name(c) for c in calls if isinstance(c, ast.Call)]
            if 'shutdown' in names:
                return 'main() stops the motors and threads in a finally block'
    raise Failure('main.py has no finally: arbitrator.shutdown()')


def config_has_no_duplicates():
    seen = set()
    for node in parse('config.py').body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name):
                    if target.id in seen:
                        raise Failure('config.py defines %s twice' % target.id)
                    seen.add(target.id)
    return '%d config constants, none defined twice' % len(seen)


CHECKS = [
    ('Python 3.5 grammar', grammar),
    ('action() never blocks', actions_do_not_block),
    ('behaviours are stand-alone classes', behaviours_are_classes),
    ('sensors through SensorManager', sensors_only_through_manager),
    ('motors only in Robot', motors_only_in_robot),
    ('no sleep() in the robot logic', no_sleep_outside_framework),
    ('all seven registered', registered_in_main),
    ('shutdown in finally', shutdown_is_safe),
    ('config has no duplicates', config_has_no_duplicates),
]


def main():
    print('Search Bot - preflight')
    print('  reading %s' % PROJECT)
    print()

    failures = 0
    for index, (name, check) in enumerate(CHECKS, start=1):
        try:
            detail = check()
        except Failure as error:
            failures += 1
            print('  [FAIL] %d. %s\n         %s' % (index, name, error))
        except Exception as error:                # noqa: BLE001 - report it
            failures += 1
            print('  [FAIL] %d. %s\n         unexpected %s: %s'
                  % (index, name, type(error).__name__, error))
        else:
            print('  [ok]   %d. %-34s %s' % (index, name, detail))

    print()
    if failures:
        print('%d of %d checks failed.' % (failures, len(CHECKS)))
        return 1
    print('All %d checks passed.' % len(CHECKS))
    return 0


if __name__ == '__main__':
    sys.exit(main())
