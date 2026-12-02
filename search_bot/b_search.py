"""
b_search.py - Behaviour 0: Search (priority 0, always active).

The lawnmower pattern is the only behaviour that is always running, so it is
the "cruise" behaviour of the subsumption stack: everything else suppresses
it when it needs to.

One full cycle of the pattern is

    LEG      drive straight for Leg_Time seconds, holding a heading
    TURN_1   turn 90 degrees in Turn_Direction
    SHIFT    drive forward for 1 second (the "step across")
    TURN_2   turn another 90 degrees in Turn_Direction
    then reverse Turn_Direction and start the next leg

The whole thing is a state machine refreshed once per arbitrator cycle.  It
never sleeps: the leg length is measured with a Timer, so the arbitrator is
free to hand control to a higher-priority behaviour at any moment.

             +----------------------------------------+
             |                                        |
             v                                        |
          [ LEG ] --Leg_Time--> [ TURN_1 ] --> [ SHIFT ] --1 s--> [ TURN_2 ]
                                                                |
                                        flip Turn_Direction <---+
"""

import config
from subsumption import Behavior, Timer


class Search(Behavior):

    PRIORITY = 0
    NAME = 'SEARCH'

    STATE_LEG = 0
    STATE_TURN_1 = 1
    STATE_SHIFT = 2
    STATE_TURN_2 = 3

    def __init__(self, arbitrator):
        Behavior.__init__(self, arbitrator)
        self.state = Search.STATE_LEG
        self.leg_timer = Timer()
        self.shift_timer = Timer()
        self.leg_heading = 0.0
        self.shift_heading = 0.0
        self.turn_target = 0.0

    # ------------------------------------------------------------------
    # Control
    # ------------------------------------------------------------------
    def take_control(self):
        # Behaviour 0 is constantly active; the arbitrator only picks it when
        # nothing with a higher priority is asking for control.
        return True

    def action(self):
        if self.state == Search.STATE_LEG:
            self.do_leg()
        elif self.state == Search.STATE_TURN_1:
            self.do_turn(Search.STATE_SHIFT)
        elif self.state == Search.STATE_SHIFT:
            self.do_shift()
        else:
            self.do_turn(Search.STATE_LEG)

        self.show()

    # ------------------------------------------------------------------
    # The four states
    # ------------------------------------------------------------------
    def do_leg(self):
        """Drive straight at Search_Speed x Terrain_Factor."""
        self.robot.drive(self.speed(), self.leg_heading)

        if self.leg_timer.elapsed() >= self.robot.leg_time:
            self.begin_turn(config.SEARCH_TURN, Search.STATE_TURN_1)

    def do_shift(self):
        """The 1 second step forward between the two 90 degree turns."""
        self.robot.drive(self.speed(), self.shift_heading)

        if self.shift_timer.elapsed() >= config.SHIFT_TIME:
            self.begin_turn(config.SEARCH_TURN, Search.STATE_TURN_2)

    def speed(self):
        """Search speed slowed down by the terrain we are on."""
        return config.SEARCH_SPEED * self.robot.terrain_factor

    def do_turn(self, next_state):
        """Turn in place, then move on to the next state."""
        if not self.robot.turn_to(self.turn_target):
            return

        if next_state == Search.STATE_SHIFT:
            # after the first turn: remember the new heading for the step
            self.shift_heading = self.robot.heading()
            self.shift_timer.restart()
            self.state = Search.STATE_SHIFT
        else:
            # the second turn ends the leg: next leg goes the other way
            self.robot.reverse_turn_direction()
            self.begin_leg()

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    def begin_leg(self):
        """Start a new straight leg from the heading the robot has now."""
        self.leg_heading = self.robot.heading()
        self.leg_timer.restart()
        self.state = Search.STATE_LEG

    def begin_turn(self, amount, next_state):
        """Work out the absolute heading to turn to, then let do_turn drive."""
        sign = self.robot.turn_sign()
        self.turn_target = (self.robot.heading() + sign * amount) % 360.0
        self.state = next_state

    # ------------------------------------------------------------------
    # Display
    # ------------------------------------------------------------------
    def show(self):
        self.screen.update([
            'SEARCH',
            'Terrain: %s' % self.robot.terrain,
            'x = %6.1f cm' % self.robot.x,
            'y = %6.1f cm' % self.robot.y,
            'Hdg %03d  Haz %d  Blk %d' % (int(self.robot.heading()),
                                          self.robot.hazards,
                                          self.robot.blocks),
        ])
