"""
b_terrain.py - Behaviour 1: Terrain (priority 1).

Trigger: the debounced light reading is a passable shade (White, Light grey
or Mid grey) whose terrain is not the current one.

Action: stop, one short beep, apply the new Terrain_Factor and Leg_Time,
update Current_Terrain and leave.

WHY IT ONLY FIRES ONCE PER CHANGE
---------------------------------
take_control() compares the terrain the sensor is on with robot.terrain, and
the action immediately sets robot.terrain to the new value.  On the next
cycle the two agree again, so the behaviour stops asking for control until
the robot really does move onto a different shade.

The short in-between readings seen while crossing several shades are handled
one level down, in SensorManager.update(): a shade is only accepted after it
has been stable for 0.2 s, so a flicker through Mid grey on the way from
White to Black never reaches this behaviour at all.
"""

import config
from subsumption import Behavior


class Terrain(Behavior):

    PRIORITY = 1
    NAME = 'TERRAIN'

    def take_control(self):
        terrain = config.PASSABLE_TERRAIN.get(self.sensors.shade)
        return terrain is not None and terrain != self.robot.terrain

    def action(self):
        terrain = config.PASSABLE_TERRAIN[self.sensors.shade]

        self.robot.stop()
        self.robot.set_terrain(terrain)
        self.speaker.beep()
        self.screen.message('TERRAIN', terrain, hold=1.5)
