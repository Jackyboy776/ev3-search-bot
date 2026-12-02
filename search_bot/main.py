#!/usr/bin/env python3
"""
main.py - Search Bot (Project A) entry point.

On the EV3:

    cd /home/robot/search_bot
    python3 main.py

Put the robot on the Start mark facing North, leave it perfectly still, then
run.  Ctrl-C also stops it, and the Left button ends the run with a tune.
"""

import time

from b_bumper import Bumper
from b_button import ButtonStop
from b_hazard import Hazard
from b_search import Search
from b_survivor import Survivor
from b_terrain import Terrain
from b_ultrasound import Ultrasound
from outputs import Screen, Speaker
from robot import Robot
from sensors import SensorManager
from subsumption import Arbitrator


def main():
    # ---- hardware ----------------------------------------------------
    sensors = SensorManager()
    screen = Screen()
    speaker = Speaker()
    robot = Robot(sensors)

    # ---- framework ---------------------------------------------------
    arbitrator = Arbitrator(sensors, robot, screen, speaker)
    search = Search(arbitrator)

    # Add them in any order: the arbitrator sorts by PRIORITY.  Highest
    # priority first just makes the structure easier to read.
    arbitrator.add(ButtonStop(arbitrator))   # 6
    arbitrator.add(Survivor(arbitrator))     # 5
    arbitrator.add(Ultrasound(arbitrator))   # 4
    arbitrator.add(Bumper(arbitrator))       # 3
    arbitrator.add(Hazard(arbitrator))       # 2
    arbitrator.add(Terrain(arbitrator))      # 1
    arbitrator.add(search)                   # 0

    # ---- start the mission -------------------------------------------
    # message(), not pin(): a pinned screen would stop Behaviour 0 from ever
    # drawing its terrain and position again.
    screen.message('SEARCH BOT', 'Resetting gyro...', hold=1.0)
    time.sleep(1.0)          # the only sleep in the program: it runs before
                             # the arbitrator starts, so nothing is blocked.
                             # It also gives the gyro time to settle.
    robot.reset()
    search.begin_leg()

    arbitrator.start()

    try:
        while arbitrator.running:
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        arbitrator.shutdown()    # stops the motors straight away, even on Ctrl-C
        time.sleep(1.5)          # then let a victory tune finish


if __name__ == '__main__':
    main()
