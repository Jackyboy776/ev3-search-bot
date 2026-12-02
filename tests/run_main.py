#!/usr/bin/env python3
"""
run_main.py - run search_bot/main.py itself, end to end.

    python3 tests/run_main.py

The other laptop tests build the program themselves (harness.Session).  This
one starts the real entry point - the one second gyro settle, robot.reset(),
the arbitrator, the main loop and the finally block that stops the motors and
joins the threads - and presses the brick's Left button to end the run.

It is the guard against main.py and the tests drifting apart: if a behaviour
stops being registered, or the shutdown moves out of the finally, this fails
even though the simulated mission still passes.
"""

import sys
import threading
import time

import harness
from harness import CheckFailed, require
import sim_world

W = sim_world.world


def main():
    print('Search Bot - the real entry point (search_bot/main.py)')
    print()

    import main as entry

    W.reset_all()
    W.left_button = False
    sim_world.start()

    seen = {}

    def press_button():
        # Wait for the mission to actually start (main() sleeps for a second
        # to settle the gyro first), then press.  Polling instead of a fixed
        # sleep keeps this test reliable on a loaded machine.
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            if W.screen_rows[0] == 'SEARCH':
                seen['screen'] = list(W.screen_rows)
                break
            time.sleep(0.02)
        W.left_button = True

    presser = threading.Thread(target=press_button, name='PressButton')
    presser.daemon = True
    presser.start()

    outcome = {}

    def run():
        try:
            entry.main()
        except BaseException as error:            # noqa: BLE001 - report it
            outcome['error'] = error

    started = time.monotonic()
    worker = threading.Thread(target=run, name='Main')
    worker.daemon = True
    worker.start()
    worker.join(15.0)
    elapsed = time.monotonic() - started

    sim_world.stop()

    if 'error' in outcome:
        print('  [FAIL] main() raised %s: %s'
              % (type(outcome['error']).__name__, outcome['error']))
        return 1

    try:
        require(not worker.is_alive(),
                'main() returned after the button press (%.1f s)' % elapsed)
        require(seen.get('screen', [''])[0] == 'SEARCH',
                'the mission was running before the button press')
        require(W.screen_rows[0] == 'BUTTON',
                'the screen ends on the BUTTON message')
        require(W.left_speed == 0.0 and W.right_speed == 0.0,
                'both motors stopped in the finally block')
        require(any(isinstance(n, list) and len(n) == 4 for n in W.sound_log),
                'the victory tune was played')
    except CheckFailed as error:
        print('  [FAIL] %s' % error)
        return 1

    print()
    print('RESULT: main.py started, ran and shut down cleanly')
    return 0


if __name__ == '__main__':
    sys.exit(main())
