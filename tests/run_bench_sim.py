#!/usr/bin/env python3
"""
run_bench_sim.py - run brick_bench_test.py against the fake brick.

    python3 tests/run_bench_sim.py

`brick_bench_test.py` is the script you depend on in the lab, and it cannot
run on the laptop by itself (it imports ev3dev2 and expects motors).  This
runs it, unchanged, through runpy with the fake hardware and the simulated
world, so its measurements, its PASS/FAIL logic and its exit code are checked
before you trust it on the brick.

It should report 8 passed, 0 failed.  A failure here means the bench script
itself is wrong, not the robot.
"""

import os
import runpy
import sys

import harness
import sim_world

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    print('Search Bot - brick_bench_test.py against the fake brick')
    print()

    sim_world.world.reset_all()
    sim_world.start()
    status = 0
    try:
        try:
            runpy.run_path(os.path.join(HERE, 'brick_bench_test.py'),
                           run_name='__main__')
        except SystemExit as exit:
            status = exit.code if isinstance(exit.code, int) else 1
    finally:
        sim_world.stop()

    print()
    if status:
        print('RESULT: the bench script reported a failure (exit %s)' % status)
        return 1
    print('RESULT: the bench script ran and passed against the fake brick')
    return 0


if __name__ == '__main__':
    sys.exit(main())
