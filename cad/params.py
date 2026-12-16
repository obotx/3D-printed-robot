"""All dimensions of the robot in millimetres. Change values here, then run build.py.

Two coordinate frames are used:
  robot frame   x forward (arm direction), y left, z up from the floor, origin on the column axis
  module frame  (one linear axis = beam + carriage):
                n = normal of the rack face, w = pinion axis direction, u = along the beam
"""
import math

# ---------------------------------------------------------------- rack and pinion
M = 1.5                      # gear module (same tooth size for every gear in the robot)
PA = 20.0                    # pressure angle, degrees
PITCH = math.pi * M
BACKLASH = 0.08              # tooth thinning, total per gear (0.04 per flank)
Z_PINION = 16                # linear axes
RP = M * Z_PINION / 2        # 12 mm pitch radius -> 75.4 mm travel per motor turn

# ---------------------------------------------------------------- beam (mast and arm use the same part)
SEG_T = 40                   # rack teeth per printed segment
SEG_L = SEG_T * PITCH        # 188.5 mm
N_SEG = 4                    # segments per mast
MAST_L = N_SEG * SEG_L       # 754 mm
ARM_SEG_T = (40, 40, 32)     # teeth of the arm segments, from the gripper to the tail; the last one is the short beam
ARM_T = sum(ARM_SEG_T)       # 112 teeth
ARM_L = ARM_T * PITCH        # 527.8 mm
BN, BW = 50.0, 40.0          # beam section: n x w
RACK_W = 20.0                # width of the toothed strip
RACK_ROOT = 23.5             # root line of the teeth, measured from the beam centre
RACK_PITCHLINE = RACK_ROOT + 1.25 * M
ROD_N, ROD_W = 16.0, 13.0    # M5 threaded rods inside the beam
ROD_D = 5.5
KEY_W, KEY_N, KEY_U = 18.0, 22.0, 16.0   # alignment key between segments
GROOVE_W, GROOVE_D = 14.0, 7.0           # cable groove on the smooth face

# ---------------------------------------------------------------- bearings
B625 = (5.0, 16.0, 5.0)      # id, od, width
B608 = (8.0, 22.0, 7.0)
B626 = (6.0, 19.0, 6.0)
B6808 = (40.0, 52.0, 7.0)
B6814 = (70.0, 90.0, 10.0)
FIT = 0.10                   # added to bearing seat diameters

# ---------------------------------------------------------------- carriage
PL_T = 8.0                   # side plate thickness
PL_IN = BW / 2 + 2.0         # inner face of the side plates (22)
PL_OUT = PL_IN + PL_T        # outer face (30)
AX_U = 38.0                  # roller axles along the beam
AX_N = BN / 2 + B625[1] / 2  # 33
ROLL_W = 15.1                # roller position across the beam (spacers are multiples of a 0.2 mm layer)
PIN_N = RACK_PITCHLINE + RP + 0.08       # pinion axis (37.46)
SIDE_U = 44.0                # side roller position along the beam
SIDE_W = BW / 2 + B625[1] / 2            # 28
CAR_H = 56.0                 # half length of the carriage along the beam

# motor: RobStride EduLite 05
MOT_D, MOT_L = 46.0, 44.0
MOT_BC_FRONT = 41.5          # 8 x M3
MOT_BC_OUT = 24.0            # 6 x M4 in the turning disc
MOT_BC_PIN = 17.7            # 3 x 4 mm pins, 3 mm proud

# ---------------------------------------------------------------- column layout
DX = 120.0                   # distance between the masts along x
DY = 72.6                    # mast centre to arm centre along y
# pivot between a mast carriage and the arm carriage (two 6808 bearings)
PV_LIP = 3.0                 # spacing between the two bearings
PV_OUT = 41.6                # housing end face, measured from the mast centre

# ---------------------------------------------------------------- heights in the robot frame
H_TOTAL = 1000.0
Z_GEAR0, GEAR_T = 52.0, 12.0
Z_FLANGE0, Z_FLANGE1 = 66.0, 76.0
Z_WALL1 = 188.0              # top of the base walls
Z_DECK = 198.0               # top of the lids and of the core
Z_TT0, Z_TT1 = 201.0, 224.0  # turntable plate
Z_MAST1 = Z_TT1 + MAST_L     # 978
BRIDGE_T = H_TOTAL - Z_MAST1 # 22

# ---------------------------------------------------------------- base
BASE_L, BASE_W = 380.0, 300.0
CORE_A = 54.0                # half width of the square core (turned 45 degrees)
Z_YAWP, Z_YAWG = 26, 104     # column rotation gears, 4:1
YAW_C = M * (Z_YAWP + Z_YAWG) / 2 + 0.05  # 97.55
WHEEL_D, WHEEL_W = 80.0, 22.0
WHEEL_X, WHEEL_Z = -140.0, 40.0
DRV_Y = 99.0                 # face of the drive motors
DRV_T = 19.0                 # thickness of the drive bracket plate
WHEEL_Y = 133.0              # wheel centre plane
CASTER_X, CASTER_Y = 140.0, 100.0
CASTER_D, CASTER_TRAIL = 56.0, 20.0

# ---------------------------------------------------------------- travel limits used by CAD checks and software
BUMPER_T = 14.0
Z_C_MIN = Z_TT1 + BUMPER_T + CAR_H       # 294, lower stop
Z_C_MAX = Z_MAST1 - 4.0 - CAR_H          # 918, upper limit
TCP_OFF = 85.0               # arm end to finger centre
