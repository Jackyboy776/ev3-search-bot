"""
b_hazard.py - Behaviour 2: Hazard (priority 2).

Trigger: the light sensor sees Dark grey (water).
Action:  stop, reverse 10 cm measured with the encoders, then rotate 135
         degrees against Turn_Direction, and count the hazard.

The three steps are a state machine so that the arbitrator is never blocked:

    IDLE --water--> STOP + start 10 cm reverse --> REVERSE --done-->
                                                   TURN 135 --> IDLE
"""

import config
from robot import Move
from subsumption import Behavior


class Hazard(Behavior):

    PRIORITY = 2
    NAME = 'HAZARD'

    STATE_IDLE = 0
    STATE_REVERSE = 1
    STATE_TURN = 2

    def __init__(self, arbitrator):
        Behavior.__init__(self, arbitrator)
        self.state = Hazard.STATE_IDLE
        self.move = Move(self.robot)
        self.turn_target = 0.0

    def take_control(self):
        # A manoeuvre in progress always keeps control, otherwise the water
        # would trigger the behaviour again half way through the reversal.
        if self.state != Hazard.STATE_IDLE:
            return True
        return self.sensors.shade == config.WATER_SHADE

    def action(self):
        if self.state == Hazard.STATE_IDLE:
            self.start_manoeuvre()
        elif self.state == Hazard.STATE_REVERSE:
            if self.move.update():
                self.begin_turn()
        else:
            if self.robot.turn_to(self.turn_target):
                self.robot.register_avoidance()
                self.state = Hazard.STATE_IDLE

    def start_manoeuvre(self):
        self.robot.stop()
        self.robot.hazards += 1
        self.screen.message('HAZARD', 'Water - reversing', hold=1.5)
        self.move.start(-config.HAZARD_REVERSE_MM)
        self.state = Hazard.STATE_REVERSE

    def begin_turn(self):
        # Opposite to Turn_Direction: turn right normally means turn left now.
        sign = -self.robot.turn_sign()
        self.turn_target = (self.robot.heading() + sign * config.HAZARD_TURN) % 360.0
        self.state = Hazard.STATE_TURN
