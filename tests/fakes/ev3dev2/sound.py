"""Fake ev3dev2.sound - logs every tune instead of playing it."""

import sim_world


class Sound(object):
    PLAY_WAIT_FOR_COMPLETE = 0
    PLAY_NO_WAIT_FOR_COMPLETE = 1
    PLAY_LOOP = 2

    def tone(self, notes, play_type=0, **kwargs):
        sim_world.record_sound(notes)

    def beep(self, *args, **kwargs):
        sim_world.record_sound('beep')

    def speak(self, *args, **kwargs):
        pass
