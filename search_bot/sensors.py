"""
sensors.py - the one object that owns every sensor.

The brief requires every sensor to be read through a SensorManager, and there
is a good reason for it:

  * the port numbers are written down in one place,
  * the 0.2 s light-sensor debounce lives in one place,
  * the gyro sign correction lives in one place.

Search robot wiring (brief, "Robot configuration"):

    port 1  NXT touch sensor       (front bumper)
    port 2  NXT light sensor       (pointing down)
    port 3  NXT ultrasonic sensor  (forward)
    port 4  EV3 gyro
"""

from ev3dev2.button import Button
from ev3dev2.sensor import INPUT_1, INPUT_2, INPUT_3, INPUT_4
from ev3dev2.sensor.lego import (GyroSensor, LightSensor, TouchSensor,
                                 UltrasonicSensor)

import config
from subsumption import Timer


class SensorManager(object):
    """All of the robot's inputs in one place."""

    def __init__(self):
        self.touch = TouchSensor(INPUT_1)
        self.light = LightSensor(INPUT_2)
        self.ultrasonic = UltrasonicSensor(INPUT_3)
        self.gyro = GyroSensor(INPUT_4)
        self.buttons = Button()

        self.light.mode = 'REFLECT'
        self.gyro.mode = 'GYRO-ANG'

        # The debounced shade.  It only changes once a reading has been seen
        # continuously for SHADE_SETTLE_TIME, so a quick crossing of several
        # shades is never reported as a change of terrain.
        self.shade = 'White'
        self._candidate = 'White'
        self._candidate_timer = Timer()
        self._candidate_timer.start()

    # ------------------------------------------------------------------
    # Light sensor
    # ------------------------------------------------------------------
    def update(self):
        """Called once per arbitrator cycle: does the shade debounce."""
        raw = self.classify(self.light.reflected_light_intensity)

        if raw != self._candidate:
            # A different shade has appeared: start timing it.  If it is only
            # a one-tick glitch the reading goes back and this restarts, so
            # the glitch never becomes self.shade.
            self._candidate = raw
            self._candidate_timer.restart()
        elif self._candidate_timer.elapsed() >= config.SHADE_SETTLE_TIME:
            self.shade = raw

    @staticmethod
    def classify(value):
        """Turn a 0-100 reflected-light reading into a shade name."""
        t = config.SHADE_THRESHOLDS
        if value >= t[0]:
            return 'White'
        if value >= t[1]:
            return 'Light grey'
        if value >= t[2]:
            return 'Mid grey'
        if value >= t[3]:
            return 'Dark grey'
        return 'Black'

    # ------------------------------------------------------------------
    # Gyro
    # ------------------------------------------------------------------
    def heading(self):
        """Heading in degrees, measured clockwise from North (0 = North).

        East = 90, South = 180, West = 270, which is the convention the brief
        uses.  GYRO_SIGN fixes a gyro that is mounted the other way up.
        """
        return (config.GYRO_SIGN * self.gyro.angle) % 360.0

    def reset_gyro(self):
        """Make the direction the robot is facing now equal to 0 degrees.

        Switching the mode twice clears the EV3 gyro's accumulated angle.
        Put the robot down, leave it still for a second, then call this.
        """
        self.gyro.mode = 'GYRO-RATE'
        self.gyro.mode = 'GYRO-ANG'

    # ------------------------------------------------------------------
    # Ultrasonic
    # ------------------------------------------------------------------
    def distance(self):
        """Distance to the nearest object in cm (255 = nothing in range)."""
        value = self.ultrasonic.distance_centimeters
        if value is None:
            return 255.0
        return float(value)

    # ------------------------------------------------------------------
    # Touch sensor and brick buttons
    # ------------------------------------------------------------------
    def pressed(self):
        """True while the front bumper is pushed in."""
        return self.touch.is_pressed

    def left_button(self):
        """True while the Left button on the EV3 brick is held down."""
        return self.buttons.left
