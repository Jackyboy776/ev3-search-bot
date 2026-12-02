"""
b_survivor.py - Behaviour 5: Survivor (priority 5, latched).

Trigger: the light sensor sees Black.  Once triggered this behaviour never
gives control back, because the mission is over for the search robot.

State machine (this is the diagram the report asks for):

    WAITING --black--> BEACON --rescue confirmed--> ARRIVED
                        |  ^
            every 5 s   |  | 30 degree sweep done
                        v  |
                      SWEEP

BEACON does three jobs at once, every cycle:

  1. keep the alert beacon going - one 0.3 s beep with 0.7 s of silence,
     started once a second with PLAY_NO_WAIT_FOR_COMPLETE so nothing blocks;
  2. every 5 s, rotate 30 degrees on the spot with the gyro, so the
     ultrasonic sweeps the area round the survivor;
  3. watch for the rescue robot.

WHY THE `seen_clear` FLAG IS NEEDED
-----------------------------------
The survivor is usually next to a brick or a wall.  If the ultrasonic simply
reported "something within 25 cm", the wall would be mistaken for a rescue
robot the moment the beacon started.  So the behaviour ignores every object
until the sensor has first seen clear space (30 cm or more).

The flag is cleared again at the start of every sweep: otherwise one glimpse
of clear space early on would leave the guard switched off for the rest of
the mission, and the next sweep onto a nearby wall would "confirm" a rescue.

A close reading also has to survive RESCUE_CONFIRM_TIME before it counts.
Arriving is the one decision that cannot be taken back - it ends the mission
and stops the beacon - and the NXT ultrasonic does produce the occasional
bad echo.  A single 0 cm reading must not be enough.
"""

import config
from subsumption import Behavior, Timer


class Survivor(Behavior):

    PRIORITY = 5
    NAME = 'SURVIVOR'

    STATE_WAITING = 0
    STATE_BEACON = 1
    STATE_ARRIVED = 2

    def __init__(self, arbitrator):
        Behavior.__init__(self, arbitrator)
        self.state = Survivor.STATE_WAITING
        self.beacon_timer = Timer()
        self.sweep_timer = Timer()
        self.close_timer = Timer()
        self.turning = False
        self.turn_target = 0.0
        self.seen_clear = False
        self.found_x = 0.0
        self.found_y = 0.0
        self.search_time = 0.0

    # ------------------------------------------------------------------
    # Control
    # ------------------------------------------------------------------
    def take_control(self):
        if self.state == Survivor.STATE_WAITING:
            return self.sensors.shade == config.SURVIVOR_SHADE
        # Latched: once the survivor is found this behaviour always wins.
        return True

    def action(self):
        if self.state == Survivor.STATE_WAITING:
            self.found()
        elif self.state == Survivor.STATE_BEACON:
            self.beacon()
        # ARRIVED: nothing left to do.  The robot was stopped and braked on
        # the way into the state, so there is no point re-issuing stop() a
        # hundred times a second.

    # ------------------------------------------------------------------
    # FOUND
    # ------------------------------------------------------------------
    def found(self):
        """First cycle after the black patch: record the result and start."""
        self.robot.stop()

        self.found_x = self.robot.x
        self.found_y = self.robot.y
        self.search_time = self.robot.mission_time()

        self.seen_clear = False
        self.turning = False
        self.close_timer.reset()
        self.beacon_timer.restart()
        self.sweep_timer.restart()
        self.speaker.alert()

        self.screen.pin([
            'SURVIVOR FOUND',
            'time: %.1f s' % self.search_time,
            'x = %.1f cm' % self.found_x,
            'y = %.1f cm' % self.found_y,
            'beacon on',
        ])
        self.state = Survivor.STATE_BEACON

    # ------------------------------------------------------------------
    # BEACON
    # ------------------------------------------------------------------
    def beacon(self):
        # 1. has a rescue robot arrived?
        if self.rescue_visible():
            self.rescue_arrived()
            return

        # 2. keep beeping, one beep per second
        if self.beacon_timer.elapsed() >= config.ALERT_PERIOD:
            self.speaker.alert()
            self.beacon_timer.restart()

        # 3. sweep the ultrasonic round every 5 s
        if self.turning:
            if self.robot.turn_to(self.turn_target):
                self.turning = False
                self.sweep_timer.restart()
        elif self.sweep_timer.elapsed() >= config.BEACON_SWEEP_PERIOD:
            self.turning = True
            self.turn_target = (self.robot.heading()
                                + config.BEACON_SWEEP_ANGLE) % 360.0
            self.seen_clear = False     # a new sweep needs fresh evidence
            self.close_timer.reset()
            self.robot.turn_to(self.turn_target)

    def rescue_visible(self):
        """True once a rescue robot has been confirmed close by."""
        distance = self.sensors.distance()

        if distance >= config.CLEAR_DISTANCE:
            # Clear space first.  Only now can a close object be trusted.
            self.seen_clear = True
            self.close_timer.reset()
            return False

        if not self.seen_clear or distance >= config.RESCUE_DISTANCE:
            self.close_timer.reset()
            return False

        # Something closer than 25 cm, and we know there was clear space
        # behind it.  Make it persist for a moment before believing it.
        if not self.close_timer.started:
            self.close_timer.start()
        return self.close_timer.elapsed() >= config.RESCUE_CONFIRM_TIME

    # ------------------------------------------------------------------
    # ARRIVED
    # ------------------------------------------------------------------
    def rescue_arrived(self):
        self.robot.stop()
        self.turning = False

        # stop the beacon (we simply stop calling speaker.alert()) and play
        # the single 2 s arrival signal instead
        self.speaker.arrival()

        self.screen.pin([
            'RESCUE ARRIVED',
            'search time: %.1f s' % self.search_time,
            'x = %.1f cm' % self.found_x,
            'y = %.1f cm' % self.found_y,
            'stopped',
        ])
        self.state = Survivor.STATE_ARRIVED
