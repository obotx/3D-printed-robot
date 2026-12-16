"""Rough estimates used in the guide: arm and mast flex, sinking speed without power, tooth stress, rod preload."""
import math
E_P, E_S = 1900.0, 200000.0                       # printed PETG, steel (MPa)
def box_I(b, h, t, inf=.2):
    o = b * h**3 / 12; i = (b - 2*t) * (h - 2*t)**3 / 12; return (o - i) + i * inf**1.5
In, Iw = box_I(40, 50, 1.8), box_I(50, 40, 1.8)
A_rod = 14.2
P, a = .5 * 9.81, 345 + 85 - 38                   # payload, cantilever from the front roller to the fingers
EI_arm = E_P * In + .4 * E_S * 2 * A_rod * 16**2
print('arm: sag at the fingers from 500 g: %.2f mm' % (P * a**3 / (3 * EI_arm)))
M = 32 * 72.6                                     # extra pivot load from the payload, offset to the mast, N mm
dF = .5 * 9.81 * (490 + 60) / 120                 # change of the front pivot force by the payload
for z in (300, 600):
    EI = E_P * Iw + (z / 754) * E_S * 4 * A_rod * 13**2
    print('mast: sideways movement at carriage height %d mm above the turntable from 500 g: %.2f mm' % (z, dF * 72.6 * z**2 / (2 * EI)))
for d in (.1, .25):
    print('a pivot that gives way %.2f mm moves the fingers %.1f mm' % (d, d / 120 * 430))
# sinking speed with the brake resistor: torque 0.61 N m at the front mast motor
for Rll in (.8, 1.5, 2.5):
    I = .61 / .94 / .816; V = I * (2.2 + Rll) + 1.4; rpm = V / 1.35 / 7.4 * 1000 / 9; print('phase resistance %.1f ohm: sinks about %.0f mm/s' % (Rll, rpm / 60 * 75.4))
F = 65; print('tooth root stress at 65 N: %.1f MPa' % (F / (18 * 1.5 * .295)))
print('no-load speed at 25.6 V: %.0f rpm = %.0f mm/s' % (430 * 25.6 / 48, 430 * 25.6 / 48 / 60 * 75.4))
k = 1 / (1 / (E_S * A_rod / 796) + 1 / (E_P * 650 / 754 / 4)); print('one turn of an M5 mast nut: %.0f N per rod' % (.8 * k))
k = 1 / (1 / (E_S * A_rod / 556) + 1 / (E_P * 650 / 528 / 2)); print('one turn of an M5 arm nut: %.0f N per rod' % (.8 * k))
