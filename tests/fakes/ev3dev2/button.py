"""Fake ev3dev2.button - the brick's Left button."""

import sim_world


class Button(object):
    def __init__(self, *args, **kwargs):
        pass

    @property
    def left(self):
        return sim_world.world.left_button
