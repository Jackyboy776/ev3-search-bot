"""
config.py - every tunable number for the Search Bot (Project A).

The values the brief asks you to "set" (Search_Speed, Leg_Time,
Turn_Direction, Obstacle_Distance, Shade_Thresholds, Terrain_Factor,
Current_Terrain) are all defined here so the report only has to quote one
file when it lists the initialisation.

THE SHADE_READINGS BELOW ARE PLACE-HOLDERS.  Measure your own in the lab
(section 4 of README.md) and paste them in.
"""

import math

# ===========================================================================
# Behaviour 0 - Search
# ===========================================================================
SEARCH_SPEED = 30.0        # % of full motor speed
LEG_TIME = 4.0             # seconds of straight driving per leg
TURN_DIRECTION = 'Right'   # 'Right' or 'Left' - direction of the lawnmower turns
SHIFT_TIME = 1.0           # seconds of the short "step across" drive
SEARCH_TURN = 90.0         # degrees turned at each end of a leg

# ===========================================================================
# Behaviour 1 - Terrain
# ===========================================================================
TERRAIN_FACTOR = 1.0
CURRENT_TERRAIN = 'Open ground'

# terrain name: (Terrain_Factor, Leg_Time)
TERRAIN_SETTINGS = {
    'Open ground': (1.0, 4.0),
    'Grassland':   (0.6, 4.0),
    'Sand':        (0.4, 8.0),
}

# ===========================================================================
# Light sensor calibration
# ===========================================================================
# Reflected-light reading (0-100) for each shade, sensor about 1 cm above the
# floor.  These drift with room lighting and battery level, so re-measure at
# the start of every lab session.
SHADE_READINGS = {
    'White':       80,
    'Light grey':  60,
    'Mid grey':    40,
    'Dark grey':   20,
    'Black':        6,
}

# Each threshold sits halfway between two neighbouring readings:
#   (80+60)/2 = 70, (60+40)/2 = 50, (40+20)/2 = 30, (20+6)/2 = 13
SHADE_THRESHOLDS = (70.0, 50.0, 30.0, 13.0)

# A shade only counts once it has been seen continuously for this long.  This
# is what stops the short in-between reading (white -> black passes through
# light grey, mid grey and dark grey) from being mistaken for real terrain.
SHADE_SETTLE_TIME = 0.2

# shade name -> terrain name used by the rest of the program
PASSABLE_TERRAIN = {
    'White':      'Open ground',
    'Light grey': 'Grassland',
    'Mid grey':   'Sand',
}
WATER_SHADE = 'Dark grey'
SURVIVOR_SHADE = 'Black'

# ===========================================================================
# Behaviours 2, 3, 4 - avoidance manoeuvres
# ===========================================================================
OBSTACLE_DISTANCE = 20.0     # cm - ultrasound trigger distance
STOP_DISTANCE = 15.0         # cm - where the P controller parks the robot
DISTANCE_KP = 3.0            # % motor speed per cm of distance error
MAX_APPROACH_SPEED = 25.0    # % - clamp so the robot creeps up to the wall
DISTANCE_TOLERANCE = 1.5     # cm - "close enough" to 15 cm
MIN_SPEED = 5.0              # % - below this the motors stall instead of turning

HAZARD_REVERSE_MM = 100.0    # 10 cm
BUMPER_REVERSE_MM = 150.0    # 15 cm
HAZARD_TURN = 135.0          # degrees, against Turn_Direction
BUMPER_TURN = 90.0           # degrees, against Turn_Direction
OBSTACLE_TURN = 90.0         # degrees, with Turn_Direction

AVOIDANCE_WINDOW = 15.0      # s
AVOIDANCE_LIMIT = 3          # this many manoeuvres in the window flips Turn_Direction

# ===========================================================================
# Behaviour 5 - Survivor
# ===========================================================================
ALERT_FREQUENCY = 500        # Hz
ALERT_TONE_MS = 300          # 0.3 s beep
ALERT_SILENCE_MS = 700       # 0.7 s silence, so one beep per second
ALERT_PERIOD = 1.0           # s between beeps
ARRIVAL_FREQUENCY = 700      # Hz
ARRIVAL_TONE_MS = 2000       # one continuous 2 s tone
BEACON_SWEEP_PERIOD = 5.0    # s between 30 degree sweeps
BEACON_SWEEP_ANGLE = 30.0    # degrees
RESCUE_DISTANCE = 25.0       # cm - "a rescue robot is this close"
CLEAR_DISTANCE = 30.0        # cm - the sensor must see this first
RESCUE_CONFIRM_TIME = 0.3    # s - a close reading must persist this long

# ===========================================================================
# Robot geometry - CHECK THESE ON YOUR ROBOT
# ===========================================================================
WHEEL_DIAMETER_MM = 56.0     # standard EV3 large wheel
DEGREES_PER_REVOLUTION = 360.0
# One encoder degree = the distance the wheel rolls through one degree of arc.
# (The axle track is not needed here: the brief says to take the heading from
# the gyro, so the (ds_right - ds_left) / track part of the Lecture 2 model is
# replaced by the gyro reading.  Show the full model in the report.)
MM_PER_DEGREE = math.pi * WHEEL_DIAMETER_MM / DEGREES_PER_REVOLUTION
# The same distance in centimetres, for the (x, y) position, which is in cm.
CM_PER_DEGREE = MM_PER_DEGREE / 10.0

# ===========================================================================
# Motion tuning
# ===========================================================================
DISTANCE_SPEED = 25.0        # % used when reversing a fixed distance
STRAIGHT_KP = 2.5            # % steering per degree of heading error
MAX_STEER = 25.0             # % maximum steering correction
TURN_KP = 1.5                # % turn rate per degree of heading error
MAX_TURN_SPEED = 25.0        # % maximum turn rate
TURN_TOLERANCE = 2.0         # degrees - "arrived at the requested heading"
MOVE_TIMEOUT = 6.0           # s - give up on a reverse that is jammed

# ===========================================================================
# Framework
# ===========================================================================
LOOP_DELAY = 0.01            # s - how often each thread runs (100 Hz)

# The EV3 gyro can be mounted either way up.  If "turn right" makes the robot
# turn left, change this to -1 (or swap GYRO_SIGN in one place only - that is
# the point of having it here).
GYRO_SIGN = 1
