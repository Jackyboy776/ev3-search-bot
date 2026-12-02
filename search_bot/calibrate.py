#!/usr/bin/env python3
"""
calibrate.py - measure the light sensor and check the gyro before a run.

Run this in the lab at the start of every session:

    python3 calibrate.py

1. Put the robot on each of the five shades in turn and write down the
   'light' value after it settles (2-3 seconds).  Put those five numbers in
   config.SHADE_READINGS and recompute SHADE_THRESHOLDS.
2. Put the robot on white and slowly turn it 90 degrees to the RIGHT by hand.
   If 'heading' goes up towards 090 the gyro sign is right; if it goes to 270
   set GYRO_SIGN = -1 in config.py.
3. Check the ultrasonic reading against a ruler at 10, 20 and 30 cm, and
   check the bumper goes 'True' when pushed.
"""

from time import sleep

from ev3dev2.sensor import INPUT_1, INPUT_2, INPUT_3, INPUT_4
from ev3dev2.sensor.lego import (GyroSensor, LightSensor, TouchSensor,
                                 UltrasonicSensor)

touch = TouchSensor(INPUT_1)
light = LightSensor(INPUT_2)
ultrasonic = UltrasonicSensor(INPUT_3)
gyro = GyroSensor(INPUT_4)

light.mode = 'REFLECT'
gyro.mode = 'GYRO-ANG'

print('Ctrl-C to stop')
print('light  ultra  heading  bumper')

try:
    while True:
        print('%5d  %5.1f  %7.1f  %s' % (light.reflected_light_intensity,
                                         ultrasonic.distance_centimeters,
                                         gyro.angle,
                                         touch.is_pressed))
        sleep(0.25)
except KeyboardInterrupt:
    print('done')
