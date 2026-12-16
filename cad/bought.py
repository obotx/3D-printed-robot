"""Simple stand-ins for bought parts (motors, bearings, screws). Only used in the assembly and for collision checks."""
from params import *
from kit import *


def motor():
    """RobStride EduLite 05, simplified from the maker's drawing. Mounting face at z = 0, body towards +z,
    shaft side towards -z; the cable plug points to +x."""
    b = cyl(MOT_D, (0, 0, 0), MOT_L)
    plug = box(MOT_D / 2 - 2, MOT_D / 2 + 14, -8, 8, 31.5, 40.5)
    return b.fuse(plug).clean()


def motor_disc():
    d = cyl(29.4, (0, 0, -0.0), 1.0)
    for k in range(3):
        x, y = polar(MOT_BC_PIN / 2, 30 + 120 * k)
        d = d.fuse(cyl(4.0, (x, y, -3.0), 4))
    return d.clean()


def bearing(spec):
    i, o, w = spec
    return ring(o, i, (0, 0, 0), w)


def bolt(d, length, head_d, head_h, csk_head=False):
    """Head below z = 0, shank towards +z."""
    b = cyl(d, (0, 0, 0), length)
    return b.fuse(cyl(head_d, (0, 0, -head_h), head_h)).clean()


def hexbolt(d, length, af, head_h):
    return cyl(d, (0, 0, 0), length).fuse(hexa(af, (0, 0, 0), -head_h)).clean()


def nut(af, h, d):
    return cut(hexa(af, (0, 0, 0), h), cyl(d, (0, 0, -1), h + 2))


def rod(d, length):
    return cyl(d, (0, 0, 0), length)


def battery():
    """12.8 V 7 Ah LiFePO4 in the common 151 x 65 x 95 mm case."""
    b = box(-75.5, 75.5, -32.5, 32.5, 0, 95)
    return b.fuse(box(62, 70, 18, 28, 95, 100), box(62, 70, -28, -18, 95, 100)).clean()


def pi_board():
    """Raspberry Pi 4/5 with a CAN HAT. x = 0: card end, y = 0: edge with the USB-C socket, header at y = 52, parts towards +z."""
    b = box(0, 85, 0, 56, 0, 1.5).fuse(box(64, 87, 2, 54, 1.4, 16), box(7, 58, 50, 55, 1.4, 12.1), box(0, 65, 26, 56, 12, 13.6), box(4, 61, 28, 54, 13.5, 22), box(8, 56, -1.5, 7, 1.4, 5))
    return b.clean()


def estop():
    b = cyl(22.0, (0, 0, -45), 59).fuse(cyl(40.0, (0, 0, 24), 14), cyl(26.0, (0, 0, 14), 11), box(-15, 15, -20, 20, -58, -22))
    return b.clean()


def camera():
    return box(-18, 18, -18, 18, 0, 9).fuse(cyl(16, (0, 0, 9), 9)).clean()
