"""Fake ev3dev2.sensor.lego - the four sensors the robot uses."""

import sim_world


class TouchSensor(object):
    def __init__(self, address=None, *args, **kwargs):
        self.address = address

    @property
    def is_pressed(self):
        return sim_world.bumper_pressed()


class LightSensor(object):
    def __init__(self, address=None, *args, **kwargs):
        self.address = address
        self._mode = 'REFLECT'

    @property
    def mode(self):
        return self._mode

    @mode.setter
    def mode(self, value):
        self._mode = value

    @property
    def reflected_light_intensity(self):
        return sim_world.light_reading()


class UltrasonicSensor(object):
    def __init__(self, address=None, *args, **kwargs):
        self.address = address
        self.mode = 'US-DIST-CM'

    @property
    def distance_centimeters(self):
        return sim_world.distance_cm()


class GyroSensor(object):
    def __init__(self, address=None, *args, **kwargs):
        self.address = address
        self._mode = 'GYRO-ANG'

    @property
    def mode(self):
        return self._mode

    @mode.setter
    def mode(self, value):
        self._mode = value
        if value == 'GYRO-RATE':
            # This is how main.py / robot.reset() zeroes the gyro on the real
            # brick: switching through GYRO-RATE clears the accumulated angle.
            sim_world.reset_heading()

    @property
    def angle(self):
        return sim_world.world.heading
