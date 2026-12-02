#!/usr/bin/env python3
"""
run_mission.py - fly the whole program through a simulated arena.

    python3 tests/run_mission.py                  all seven behaviours
    python3 tests/run_mission.py --only hazard    just one of them

The robot program is the real one: same classes, same threads, same
arbitrator.  Only the hardware underneath is simulated (tests/fakes).
Every behaviour has to trigger from the sensors, finish its state machine
and hand control back, exactly as it would on the brick.
"""

import math
import sys
import time

import harness
from harness import CheckFailed, require, use_fast_timings
import config
import sim_world

W = sim_world.world


# ----------------------------------------------------------------------
# Helpers
# ----------------------------------------------------------------------
def banner():
    print('Search Bot - simulated mission')
    print('  program     search_bot/  (the files that go on the brick)')
    print('  fake brick  tests/fakes/ev3dev2')
    print('  world       tests/sim_world.py  (250 Hz, 12 cm track, 3 % wheel bias)')
    print('  timings     Leg_Time %.1f s, sweep every %.1f s, alert every %.2f s'
          % (config.LEG_TIME, config.BEACON_SWEEP_PERIOD, config.ALERT_PERIOD))
    print('              (shortened for testing; config.py keeps the brief values)')
    print()
    print('Live behaviour changes:')
    print()


def settle(session, timeout=20.0):
    """Wait until Search is driving a straight leg on its intended heading."""
    def ready():
        return (session.current_name() == 'SEARCH'
                and session.search.state == session.search.STATE_LEG
                and abs(session.rig.robot.heading_error(
                    session.search.leg_heading)) < 3.0)
    session.wait_until(ready, timeout, 'Search to settle onto a straight leg')


def prepare(session, timeout=25.0):
    """Settle, then start a fresh leg so the whole disturbance fits in it.

    Without the fresh leg a step can place its patch just before the leg
    timer runs out, and the robot turns away before it ever gets there.
    """
    settle(session, timeout)
    session.search.begin_leg()


def back_to_search(session, timeout=20.0):
    session.wait_until(lambda: session.current_name() == 'SEARCH',
                       timeout, 'control to return to Search')


def distance_since(x, y):
    return math.hypot(W.x - x, W.y - y)


def sound_is(notes):
    return notes in W.sound_log


# ----------------------------------------------------------------------
# One step per behaviour
# ----------------------------------------------------------------------
def step_search(session):
    print('\n[0] SEARCH - priority 0, always asking for control')
    session.wait_for('SEARCH', 3.0)
    require(abs(session.rig.robot.heading_error(0.0)) < 5.0,
            'starts facing North (heading 0)')
    time.sleep(0.6)
    moved = math.hypot(W.x, W.y)
    require(moved > 3.0, 'drives forward (%.1f cm in 0.6 s)' % moved)
    require(W.screen_rows[0] == 'SEARCH', 'draws the SEARCH status screen')
    require(session.search.state in (session.search.STATE_LEG,
                                     session.search.STATE_TURN_1),
            'is running its lawnmower state machine')


def step_terrain(session):
    print('\n[1] TERRAIN - light grey: Terrain_Factor 0.6, shorter Leg_Time')
    prepare(session)

    W.add_ahead(0, 70, 70, 'patch', 'grass', value=60)
    session.wait_until(lambda: session.rig.robot.terrain == 'Grassland', 5.0,
                       'light grey to be recognised as Grassland')
    W.remove('grass')
    require(abs(session.rig.robot.terrain_factor - 0.6) < 1e-9,
            'Terrain_Factor becomes 0.6 (was 1.0)')
    require(abs(session.rig.robot.leg_time
                - config.TERRAIN_SETTINGS['Grassland'][1]) < 1e-9,
            'Leg_Time follows the table (%.1f s)' % session.rig.robot.leg_time)
    require(sound_is([(1000, 100, 0)]), 'plays one short beep')
    require(W.screen_rows[0] == 'TERRAIN', "shows 'TERRAIN' on the screen")

    W.add_ahead(0, 70, 70, 'patch', 'white', value=80)
    session.wait_until(lambda: session.rig.robot.terrain == 'Open ground', 5.0,
                       'white to be recognised as Open ground')
    W.remove('white')
    require(abs(session.rig.robot.terrain_factor - 1.0) < 1e-9,
            'Terrain_Factor back to 1.0 on white')


def step_hazard(session):
    print('\n[2] HAZARD - water: reverse 10 cm, turn 135 deg against Turn_Direction')
    prepare(session)

    W.add_ahead(12, 70, 55, 'patch', 'water', value=20)
    session.wait_until(lambda: session.rig.robot.hazards == 1, 10.0,
                       'water to be counted')
    x0, y0 = W.x, W.y
    heading0 = session.rig.robot.heading()
    turn_sign = session.rig.robot.turn_sign()
    W.remove('water')
    require(session.current_name() == 'HAZARD', 'takes control from Search')

    back_to_search(session)
    require(session.rig.robot.hazards == 1, 'counts exactly one hazard')

    reversed_cm = distance_since(x0, y0)
    require(7.5 <= reversed_cm <= 12.5,
            'reversed %.1f cm (target %.0f)' % (reversed_cm,
                                                config.HAZARD_REVERSE_MM / 10.0))

    # avoid_headings[0] is the heading when the manoeuvre ended (the same
    # cycle in which control went back to Search).
    turned = session.rig.robot.wrap_angle(session.avoid_headings[0] - heading0)
    expected = -turn_sign * config.HAZARD_TURN
    require(abs(turned - expected) <= 5.0,
            'turned %.0f deg against Turn_Direction (target %.0f)'
            % (turned, expected))


def step_ultrasound(session):
    print('\n[4] ULTRASOUND - tall brick: park at 15 cm, turn 90 deg with Turn_Direction')
    prepare(session)

    parks = []
    headings = []
    signs = []
    original = session.ultrasound.begin_turn

    def spy():
        parks.append(session.rig.sensors.distance())
        headings.append(session.rig.robot.heading())
        signs.append(session.rig.robot.turn_sign())
        original()

    session.ultrasound.begin_turn = spy

    W.add_ahead(30, 16, 16, 'wall', 'brick')
    session.wait_until(lambda: session.current_name() == 'ULTRASOUND', 10.0,
                       'the brick to be detected at %.0f cm'
                       % config.OBSTACLE_DISTANCE)
    session.wait_until(lambda: len(parks) > 0, 12.0, 'the approach to finish')
    session.ultrasound.begin_turn = original
    W.remove('brick')

    parked = parks[0]
    require(abs(parked - config.STOP_DISTANCE) <= 2.0,
            'P controller parked at %.0f cm (target %.0f)'
            % (parked, config.STOP_DISTANCE))

    session.wait_until(lambda: session.ultrasound.state
                       == session.ultrasound.STATE_IDLE, 8.0,
                       'the 90 degree turn to finish')
    turned = session.rig.robot.wrap_angle(session.avoid_headings[-1] - headings[0])
    expected = signs[0] * config.OBSTACLE_TURN
    require(abs(turned - expected) <= 5.0,
            'turned %.0f deg with Turn_Direction (target %.0f)'
            % (turned, expected))


def step_bumper(session):
    print('\n[3] BUMPER - low block: reverse 15 cm, turn 90 deg against Turn_Direction')
    prepare(session)

    W.add_ahead(22, 20, 20, 'low', 'block')
    session.wait_until(lambda: session.rig.robot.blocks == 1, 10.0,
                       'the low block to be hit')
    x0, y0 = W.x, W.y
    heading0 = session.rig.robot.heading()
    turn_sign = session.rig.robot.turn_sign()
    W.remove('block')
    require(session.current_name() == 'BUMPER', 'takes control from Search')

    back_to_search(session)
    require(session.rig.robot.blocks == 1, 'counts exactly one block')

    reversed_cm = distance_since(x0, y0)
    require(12.5 <= reversed_cm <= 17.5,
            'reversed %.1f cm (target %.0f)' % (reversed_cm,
                                                config.BUMPER_REVERSE_MM / 10.0))

    turned = session.rig.robot.wrap_angle(session.avoid_headings[-1] - heading0)
    expected = -turn_sign * config.BUMPER_TURN
    require(abs(turned - expected) <= 5.0,
            'turned %.0f deg against Turn_Direction (target %.0f)'
            % (turned, expected))


def step_survivor(session):
    print('\n[5] SURVIVOR - black patch: beacon, sweep, rescue robot')
    prepare(session)
    W.clear_features()

    W.add_ahead(0, 60, 60, 'patch', 'survivor', value=6)
    session.wait_until(lambda: session.survivor.state
                       == session.survivor.STATE_BEACON, 6.0,
                       'the black patch to start the beacon')
    W.remove('survivor')

    require(W.screen_rows[0] == 'SURVIVOR FOUND', "shows 'SURVIVOR FOUND'")
    require(session.survivor.search_time > 0.0, 'records the search time')

    beacon_heading = session.rig.robot.heading()
    time.sleep(0.8)
    beacon_tones = [n for n in W.sound_log
                    if n == [(config.ALERT_FREQUENCY, config.ALERT_TONE_MS,
                              config.ALERT_SILENCE_MS)]]
    require(len(beacon_tones) >= 2,
            'beeps once per ALERT_PERIOD (%d beeps in 0.8 s)' % len(beacon_tones))

    # The rescue robot appears 20 cm away, 70 degrees to the right.  The
    # sensor has to be swept round to it: 30 degrees per sweep, so two sweeps.
    angle = math.radians(session.rig.robot.heading() + 70.0)
    W.add_at(W.x + math.sin(angle) * 20.0, W.y + math.cos(angle) * 20.0,
             24, 20, 0.0, 'rescue', 'rescue')
    session.wait_until(lambda: session.survivor.state
                       == session.survivor.STATE_ARRIVED, 20.0,
                       'the sweep to find the rescue robot')

    require(W.screen_rows[0] == 'RESCUE ARRIVED', "shows 'RESCUE ARRIVED'")
    require(sound_is([(config.ARRIVAL_FREQUENCY, config.ARRIVAL_TONE_MS, 0)]),
            'plays the 2 s arrival tone')
    swept = session.rig.robot.wrap_angle(session.rig.robot.heading()
                                        - beacon_heading)
    require(abs(swept) >= config.BEACON_SWEEP_ANGLE - 3.0,
            'swept the sensor round before finding it (%+.0f deg)' % swept)


def step_button(session):
    print('\n[6] BUTTON - the Left button ends the run with a tune')
    W.left_button = True
    session.wait_until(lambda: not session.arb.running, 5.0,
                       'the Left button to stop the program')
    require(W.screen_rows[0] == 'BUTTON', "shows 'BUTTON / Victory!'")
    require(any(isinstance(n, list) and len(n) == 4 for n in W.sound_log),
            'plays the four-note victory tune')
    require(W.left_speed == 0.0 and W.right_speed == 0.0, 'both motors stopped')


STEPS = [
    ('search', step_search),
    ('terrain', step_terrain),
    ('hazard', step_hazard),
    ('ultrasound', step_ultrasound),
    ('bumper', step_bumper),
    ('survivor', step_survivor),
    ('button', step_button),
]


# ----------------------------------------------------------------------
# Running it
# ----------------------------------------------------------------------
def main(argv):
    only = None
    if '--only' in argv:
        index = argv.index('--only')
        if index + 1 >= len(argv):
            print('usage: run_mission.py [--only %s]'
                  % '|'.join(name for name, _ in STEPS))
            return 2
        only = argv[index + 1]
        if only not in dict(STEPS):
            print('unknown behaviour %r; choose from %s'
                  % (only, ', '.join(name for name, _ in STEPS)))
            return 2

    use_fast_timings()
    banner()

    session = harness.Session()
    started = time.monotonic()
    failed = None

    try:
        session.start()
        session.start_watch()
        if only:
            dict(STEPS)[only](session)
        else:
            for _, step in STEPS:
                step(session)
            for name in ('SEARCH', 'TERRAIN', 'HAZARD', 'ULTRASOUND',
                         'BUMPER', 'SURVIVOR', 'BUTTON'):
                require(name in session.sequence(),
                        '%s took control at some point' % name)
    except CheckFailed as error:
        failed = str(error)
    except KeyboardInterrupt:
        failed = 'interrupted'
    finally:
        session.stop()

    print('\n' + '-' * 68)
    print('Mission summary')
    print('  behaviour order  %s' % ' -> '.join(session.sequence()))
    print('  mission time     %.1f s   (test timings, not real time)'
          % session.rig.robot.mission_time())
    print('  estimated pose   %.1f, %.1f cm' % (session.rig.robot.x,
                                                session.rig.robot.y))
    print('  hazards / blocks %d / %d' % (session.rig.robot.hazards,
                                          session.rig.robot.blocks))
    print('  terrain          %s (factor %.1f)'
          % (session.rig.robot.terrain, session.rig.robot.terrain_factor))
    print('  turn direction   %s' % session.rig.robot.turn_direction)
    print('  sound events     %d' % len(W.sound_log))
    print('  wall clock       %.1f s' % (time.monotonic() - started))

    if failed is None:
        try:
            require(not session.arb.is_alive(), 'arbitrator thread stopped')
            require(not any(b.is_alive() for b in session.behaviours),
                    'all seven behaviour threads stopped')
            require(W.left_speed == 0.0 and W.right_speed == 0.0,
                    'motors stopped after shutdown')
        except CheckFailed as error:
            failed = str(error)

    print()
    if failed is not None:
        print('RESULT: FAILED - %s' % failed)
        return 1
    print('RESULT: every check passed')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
