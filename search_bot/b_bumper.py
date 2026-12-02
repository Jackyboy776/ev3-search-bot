"""
b_bumper.py - Behaviour 3: Bumper (priority 3).

Low blocks are only about 5 cm tall, which is below the ultrasonic beam, so
the front bumper is the only way to find them.

Trigger: the touch sensor is pressed.
Action:  stop, reverse 15 cm measured with the encoders, rotate 90 degrees
         against Turn_Direction, and count the block.

Same three-state shape as Behaviour 2, because it is the same kind of job.
"""

import config
from robot import Move
from subsumption import Behavior


class Bumper(Behavior):

    PRIORITY = 3
    NAME = 'BUMPER'

    STATE_IDLE = 0
    STATE_REVERSE = 1
    STATE_TURN = 2

    def __init__(self, arbitrator):
        Behavior.__init__(self, arbitrator)
        self.state = Bumper.STATE_IDLE
        self.move = Move(self.robot)
        self.turn_target = 0.0

    def take_control(self):
        if self.state != Bumper.STATE_IDLE:
            return True
        return self.sensors.pressed()

    def action(self):
        if self.state == Bumper.STATE_IDLE:
            self.start_manoeuvre()
        elif self.state == Bumper.STATE_REVERSE:
            if self.move.update():
                self.begin_turn()
        else:
            if self.robot.turn_to(self.turn_target):
                self.robot.register_avoidance()
                self.state = Bumper.STATE_IDLE

    def start_manoeuvre(self):
        self.robot.stop()
        self.robot.blocks += 1
        self.screen.message('BUMPER', 'Low block - reversing', hold=1.5)
        self.move.start(-config.BUMPER_REVERSE_MM)
        self.state = Bumper.STATE_REVERSE

    def begin_turn(self):
        sign = -self.robot.turn_sign()
        self.turn_target = (self.robot.heading() + sign * config.BUMPER_TURN) % 360.0
        self.state = Bumper.STATE_TURN
