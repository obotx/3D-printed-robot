"""Robot geometry, motor table and limits. Lengths in mm, angles in degrees unless a name says rad."""
import math

# ------------------------------------------------------------------ geometry (same numbers as cad/params.py)
PINION_R = 12.0            # pitch radius of the 16-tooth pinion
DX = 120.0                 # distance between the two masts
TCP_OFF = 85.0             # arm end to finger centre
ARM_L = 527.79             # length of the arm beam
Z_STOP = 294.0             # pivot height when a carriage rests on its lower bumper
S_STOP = 56.0              # arm extension when the gripper touches the front carriage
TRIM = {'z1': 0.0, 'z2': 0.0}   # mm; correct these if the arm is not level after homing
YAW_RATIO = 4.0            # motor turns per column turn
GRIP_R = 10.5              # pitch radius of the gripper pinion
GRIP_OPEN = 30.0           # travel of each finger
WHEEL_R = 40.0
TRACK = 266.0              # distance between the drive wheels
AXLE_X = -140.0            # drive axle, measured from the column axis

# ------------------------------------------------------------------ working range
Z_MIN, Z_MAX = 305.0, 910.0          # both pivots
S_MIN, S_MAX = 62.0, 345.0           # arm extension, measured from the front pivot to the arm end
TILT_MAX = 45.0
H_MIN, H_MAX = 155.0, 1135.0          # finger height that a tilted arm can reach (range of the slider on the page)
YAW_MAX = 160.0
REACH_MIN = 207.0                    # column axis to finger centre, level arm pulled in all the way
REACH_MAX = 490.0                    # column axis to finger centre, allowed with the full load of 500 g
PARK_REACH = 330.0                   # arm in balance between the masts, empty or with up to 500 g

# ------------------------------------------------------------------ motors
# sign: +1 or -1, so that a positive axis command moves the axis in the direction named below.
# Check every sign with tools/jog.py BEFORE the first homing.
MOTORS = {
    #  name       id  sign  meaning of +        torque limit (N m)
    'yaw':     dict(id=1, sign=+1, torque=1.2),   # column turns left (seen from above)
    'wheel_l': dict(id=2, sign=+1, torque=2.5),   # robot drives forward
    'wheel_r': dict(id=3, sign=-1, torque=2.5),   # robot drives forward
    'z1':      dict(id=4, sign=-1, torque=1.6),   # rear carriage goes up
    'z2':      dict(id=5, sign=-1, torque=1.6),   # front carriage goes up
    'x':       dict(id=6, sign=-1, torque=0.9),   # arm extends (motor on the rear arm carriage)
    'grip':    dict(id=7, sign=+1, torque=0.45),  # gripper opens
}
HOST_ID = 0xFD
CAN_CHANNEL = 'can0'

# motor radians per mm (or per degree for yaw)
SCALE = {
    'yaw': math.radians(1.0) * YAW_RATIO,
    'z1': 1.0 / PINION_R, 'z2': 1.0 / PINION_R, 'x': 1.0 / PINION_R,
    'grip': 1.0 / GRIP_R,
    'wheel_l': 1.0 / WHEEL_R, 'wheel_r': 1.0 / WHEEL_R,
}

# ------------------------------------------------------------------ speeds of the virtual axes: (max speed, acceleration)
SPEED = {
    'height': (120.0, 300.0),        # mm/s, mm/s2
    'reach':  (200.0, 500.0),
    'tilt':   (12.0, 40.0),          # deg/s
    'yaw':    (40.0, 60.0),
    'grip':   (60.0, 300.0),         # mm/s per finger
}
DRIVE_MAX, DRIVE_ACC = 300.0, 400.0  # mm/s, mm/s2
TURN_MAX, TURN_ACC = 45.0, 90.0      # deg/s, deg/s2

LOOP_HZ = 50
TEMP_WARN, TEMP_STOP = 60.0, 75.0    # motor temperature; PETG brackets soften at about 80 C
FOLLOW_ERR = {'z1': 8.0, 'z2': 8.0, 'x': 8.0, 'yaw': 4.0}   # larger lag than this means the axis is blocked
