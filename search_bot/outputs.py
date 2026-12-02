"""
outputs.py - the two output devices: the EV3 screen and the speaker.

Both are wrapped so that the behaviours never have to think about the
ev3dev2 details, and so that the "no blocking" rule is easy to keep:

  * Screen redraws only when the text actually changes, otherwise the display
    flickers badly at 100 cycles per second.
  * Screen.message() holds a behaviour message on the screen for a moment.
    Without that, Behaviour 0 (which redraws every cycle) would wipe the
    "TERRAIN: Sand" message before anybody could read it.
  * every sound is started with PLAY_NO_WAIT_FOR_COMPLETE, so playing a tone
    returns immediately.

WHY THERE IS NO LOCK ON THE SCREEN
----------------------------------
action() is only ever called by the arbitrator thread, and take_control()
(which runs in the behaviour threads) never touches the display - it only
reads sensors.  So every call into Screen really does come from one thread,
and a lock would protect nothing.
"""

import time

from ev3dev2.display import Display
from ev3dev2.sound import Sound

import config


class Screen(object):
    """Text output on the 178 x 128 pixel EV3 screen."""

    ROWS = 6
    ROW_HEIGHT = 20
    MAX_CHARS = 26

    def __init__(self):
        self.display = Display()
        self.hold_until = 0.0
        self.last_rows = None
        self.clear()

    def clear(self):
        self.hold_until = 0.0
        self.last_rows = None
        self.display.clear()
        self.display.update()

    def update(self, rows):
        """Draw these rows, unless a message() is still being held."""
        if time.monotonic() < self.hold_until:
            return
        self._draw(rows)

    def message(self, title, detail='', hold=1.5):
        """Show a behaviour message, overriding Behaviour 0 for `hold` s."""
        self.hold_until = time.monotonic() + hold
        self._draw([title, detail])

    def pin(self, rows):
        """Show these rows until something else replaces them."""
        self.hold_until = float('inf')
        self._draw(rows)

    def _draw(self, rows):
        rows = list(rows)[:self.ROWS]
        while len(rows) < self.ROWS:
            rows.append('')

        # Only redraw when the text changes: writing to the screen 100 times
        # a second makes it flicker and wastes CPU.
        if rows == self.last_rows:
            return

        self.display.clear()
        for index, text in enumerate(rows):
            if text:
                self.display.text_pixels(text[:self.MAX_CHARS],
                                         clear_screen=False,
                                         x=2,
                                         y=index * self.ROW_HEIGHT)
        self.display.update()
        self.last_rows = rows


class Speaker(object):
    """The EV3 brick's speaker.  Every call returns immediately."""

    NO_WAIT = Sound.PLAY_NO_WAIT_FOR_COMPLETE

    def __init__(self):
        self.sound = Sound()

    def beep(self):
        """One short beep - used by Behaviour 1."""
        self.sound.tone([(1000, 100, 0)], play_type=self.NO_WAIT)

    def alert(self):
        """One cycle of the alert beacon: 0.3 s beep then 0.7 s silence.

        Because the silence is part of the tone sequence, calling this once a
        second gives exactly the "one beep per second" the brief asks for
        without ever blocking the arbitrator.
        """
        self.sound.tone([(config.ALERT_FREQUENCY,
                          config.ALERT_TONE_MS,
                          config.ALERT_SILENCE_MS)],
                        play_type=self.NO_WAIT)

    def arrival(self):
        """The 2 s arrival signal, played once."""
        self.sound.tone([(config.ARRIVAL_FREQUENCY, config.ARRIVAL_TONE_MS, 0)],
                        play_type=self.NO_WAIT)

    def victory(self):
        """Behaviour 6: a short fanfare."""
        self.sound.tone([(523, 150, 0), (659, 150, 0),
                         (784, 150, 0), (1047, 400, 0)],
                        play_type=self.NO_WAIT)
