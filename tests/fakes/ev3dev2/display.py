"""Fake ev3dev2.display - records what the program draws."""

import sim_world

ROW_HEIGHT = 20
ROWS = 6


class Display(object):
    def __init__(self, *args, **kwargs):
        self.lines = []

    def clear(self):
        self.lines = []

    def update(self):
        rows = [''] * ROWS
        for y, text in self.lines:
            index = int(y) // ROW_HEIGHT
            if 0 <= index < ROWS:
                rows[index] = text
        sim_world.record_screen(rows)

    def text_pixels(self, text, clear_screen=True, x=0, y=0, **kwargs):
        if clear_screen:
            self.lines = []
        self.lines.append((y, text))
