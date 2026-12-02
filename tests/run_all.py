#!/usr/bin/env python3
"""
run_all.py - run every laptop-side test and print one summary.

    python3 tests/run_all.py

Takes under a minute: preflight is instant, the unit checks take a few
seconds, the simulated mission about twenty and the bench script about
fifteen.
"""

import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))

SCRIPTS = [
    ('preflight', 'preflight.py'),
    ('unit checks', 'run_checks.py'),
    ('simulated mission', 'run_mission.py'),
    ('real entry point', 'run_main.py'),
    ('bench script', 'run_bench_sim.py'),
]


def main():
    results = []
    for name, script in SCRIPTS:
        print('=' * 70)
        print('%s   (%s)' % (name, script))
        print('=' * 70)
        started = time.monotonic()
        status = subprocess.call([sys.executable, os.path.join(HERE, script)])
        results.append((name, status, time.monotonic() - started))
        print()

    print('=' * 70)
    print('Summary')
    print('=' * 70)
    for name, status, seconds in results:
        print('  %-20s %-4s %5.1f s'
              % (name, 'PASS' if status == 0 else 'FAIL', seconds))

    failed = [name for name, status, _ in results if status != 0]
    if failed:
        print('\nFAILED: %s' % ', '.join(failed))
        return 1
    print('\nEverything passed.  Next: the bench test on the brick (TESTING.md).')
    return 0


if __name__ == '__main__':
    sys.exit(main())
