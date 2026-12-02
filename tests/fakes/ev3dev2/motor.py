"""Fake ev3dev2.motor - LargeMotor.on() sets a wheel speed in sim_world."""

import sim_world

OUTPUT_A = 'outA'
OUTPUT_B = 'outB'
OUTPUT_C = 'outC'
OUTPUT_D = 'outD'


class LargeMotor(object):
    def __init__(self, address=None, *args, **kwargs):
        self.address = address
        self.stop_action = 'coast'

    def on(self, speed_sp=100, **kwargs):
        sim_world.set_motor(self.address, speed_sp)

    def stop(self, **kwargs):
        sim_world.set_motor(self.address, 0.0)

    def off(self, **kwargs):
        sim_world.set_motor(self.address, 0.0)

    @property
    def position(self):
        """Encoder position in degrees."""
        return sim_world.motor_position(self.address)
