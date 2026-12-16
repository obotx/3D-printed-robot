"""Geometry of the two masts and the tilting arm.

The arm hangs in two pivots, one per mast, DX apart. Different pivot heights tilt the arm:
    tan(tilt) = (z2 - z1) / DX
z1 = rear pivot height, z2 = front pivot height, s = arm length from the front pivot to the arm end.
The arm motor sits on the rear carriage. Its axis x counts from there and equals s when the arm is level;
when the arm tilts, the pivots move apart along the arm, so that x = s + DX / cos(tilt) - DX.
"""
import math
from dataclasses import dataclass
from .config import *


@dataclass
class Pose:
    """Where the finger centre is. height and reach in mm, tilt and yaw in degrees, grip = opening per finger in mm."""
    height: float = 600.0
    reach: float = 350.0
    tilt: float = 0.0
    yaw: float = 0.0
    grip: float = 0.0


def extension(p: Pose):
    """Arm length s from the front pivot to the arm end."""
    return (p.reach - DX / 2) / math.cos(math.radians(p.tilt)) - TCP_OFF


def to_joints(p: Pose):
    """Pose -> pivot heights, arm axis, yaw, gripper."""
    t = math.radians(p.tilt)
    s = extension(p)
    z2 = p.height - (s + TCP_OFF) * math.sin(t)
    return dict(z1=z2 - DX * math.tan(t), z2=z2, x=s + DX / math.cos(t) - DX, yaw=p.yaw, grip=p.grip)


def to_pose(j):
    t = math.atan2(j['z2'] - j['z1'], DX)
    along = j['x'] + DX - DX / math.cos(t) + TCP_OFF   # front pivot to finger centre, along the arm
    return Pose(height=j['z2'] + along * math.sin(t), reach=DX / 2 + along * math.cos(t), tilt=math.degrees(t), yaw=j['yaw'], grip=j['grip'])


# points along the arm: distance from the arm end (negative = towards the tail), space needed below and above the arm axis
# finger tips, finger roots, gripper body with the camera on top, beam, arm tail with the gripper motor
_ARM = [(99.0, 16.0, 16.0), (40.0, 25.0, 25.0), (0.0, 29.0, 53.0)] + \
       [(-k * 50.0, 30.0, 28.0) for k in range(1, 11)] + [(-ARM_L, 30.0, 28.0), (-ARM_L - 34.0, 28.0, 28.0), (-ARM_L - 80.0, 28.0, 42.0)]
_DECK, _TABLE, _BRIDGE = 236.0, 224.0, 978.0            # top of the stop button, turntable, underside of the top bridge


def problem(p: Pose):
    """Returns None when the pose is allowed, otherwise the reason in plain words."""
    j, ext = to_joints(p), extension(p)
    t = math.radians(p.tilt)
    if abs(p.tilt) > TILT_MAX + 1e-6:
        return 'tilt limit'
    if abs(p.yaw) > YAW_MAX + 1e-6:
        return 'rotation limit'
    if not -1e-6 <= p.grip <= GRIP_OPEN + 1e-6:
        return 'gripper limit'
    if min(j['z1'], j['z2']) < Z_MIN - 1e-6:
        return 'a carriage would hit its lower stop'
    if max(j['z1'], j['z2']) > Z_MAX + 1e-6:
        return 'a carriage would hit its upper stop'
    if not REACH_MIN - 1e-6 <= p.reach <= REACH_MAX + 1e-6:
        return 'reach limit'
    s_max = min(S_MAX, ARM_L - DX / math.cos(t) - 62.0)
    if not S_MIN - 1e-6 <= ext <= s_max + 1e-6:
        return 'arm travel limit'
    c, s = math.cos(t), math.sin(t)
    # the carriage plates need room above the turntable when they are tilted
    low = 64.0 * c + 46.0 * abs(s)
    if min(j['z1'], j['z2']) - low < _TABLE + 4:
        return 'too low for this tilt'
    for a, below, above in _ARM:
        d = ext + a                                      # from the front pivot
        r = DX / 2 + d * c
        z = j['z2'] + d * s
        lo, hi = z - below / c, z + above / c
        if lo < 12.0:
            return 'the arm would touch the floor'
        if abs(r) < 250.0 and lo < _DECK + 6.0:          # base corners reach 242 mm from the axis
            return 'the arm would touch the base'
        if abs(r) < 160.0 and hi > _BRIDGE - 4.0:
            return 'the arm would touch the top bridge'
    return None
