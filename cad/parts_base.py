"""Printed parts of the rotating column foot and of the driving base.

Functions return the part where it sits in the robot frame (z = 0 is the floor, column at yaw 0).
PRINT gives the rotation that puts each part on the print bed; build.py applies it.
"""
import math
import cadquery as cq
from params import *
from kit import *
from gears import gear_outline

R2 = math.sqrt(2.0)
FL_R = 96.0                                   # core flange radius
YAW_A = 45.0                                  # direction of the rotation motor (front left)
ROD_R = 30.0                                  # 4 rods that clamp the spindle
STOP_R = 58.0


def arc_band(r0, r1, a0, a1, z0, h, n=48):
    pts = [polar(r1, a0 + (a1 - a0) * i / n) for i in range(n + 1)] + [polar(r0, a1 - (a1 - a0) * i / n) for i in range(n + 1)]
    return poly(pts, z0, h)


# =====================================================================================  rotating column foot
def mast_pads():
    """(centre x, centre y, sign) of both masts; the rear one is the front one turned by 180 degrees."""
    return [(DX / 2, DY, 1), (-DX / 2, -DY, -1)]


CHANNEL = [(-11.0, -15.0), (-25.0, -DY)]


def turntable():
    """Plate under both masts with the hollow spindle in one piece. Print it upside down."""
    hexagon = [(93, 100.5), (27, 100.5), (-93, -44.5), (-93, -100.5), (-27, -100.5), (93, 44.5)]
    t = rpoly(hexagon, 6, Z_TT0, Z_TT1 - Z_TT0).fuse(cyl(140, (0, 0, Z_TT0), Z_TT1 - Z_TT0))
    t = t.fuse(cyl(78.0, (0, 0, Z_DECK), 10), cyl(B6814[0] - 0.05, (0, 0, Z_FLANGE0 + 0.4), Z_TT0 - Z_FLANGE0))
    cuts = [cyl(50.0, (0, 0, 0), Z_TT0 + 8), cyl(44.0, (0, 0, 0), 400)]
    for k in range(4):                                                   # spindle rods, nuts sunk in the top
        x, y = polar(ROD_R, 90 * k)
        cuts += [cyl(5.5, (x, y, 0), 400), cyl(12.4, (x, y, Z_TT1 - 6.5), 20)]
    for s in (0, 180):                                                   # dog slots for the gear
        cuts.append(box(20, 40, -4.1, 4.1, 0, Z_FLANGE0 + 0.4 + 5.2).rotate(V(0, 0, 0), V(0, 0, 1), 45 + s))
    for cx, cy, s in mast_pads():
        for sn in (-1, 1):
            for sw in (-1, 1):
                x, y = cx + sn * ROD_N, cy + sw * ROD_W
                cuts += [cyl(ROD_D, (x, y, 100), 300), cyl(16.0, (x, y, Z_TT0 - 1), 1 + 7)]
        kp = KEY_U / 2 + .3
        cuts.append(box(cx - KEY_N / 2 - .1, cx + KEY_N / 2 + .1, cy - KEY_W / 2 - .1, cy + KEY_W / 2 + .1, Z_TT1 - kp, Z_TT1 + 1))
    # channel for the main cable: from the spindle bore under the rear mast into the groove on its back
    (x0, y0), (x1, y1) = CHANNEL
    h = 4.9 / math.hypot(x1 - x0, y1 - y0); ex, ey = -(y1 - y0) * h, (x1 - x0) * h
    cuts += [poly([(x0 + ex, y0 + ey), (x0 - ex, y0 - ey), (x1 - ex, y1 - ey), (x1 + ex, y1 + ey)], 211, 20),
             cyl(9.8, (x1, -DY, 208.2), 20), box(-88, x1, -DY - 4.9, -DY + 4.9, 208.2, Z_TT1 + 1)]
    # groove for the end stop of the rotation: leaves +-167 degrees
    cuts.append(arc_band(STOP_R - 4, STOP_R + 4, -172, 172, Z_TT0 - 1, 9.5))
    return one(cut(t, *cuts).clean())


def yaw_gear():
    """104 teeth, clamps the lower bearing and turns the spindle."""
    g = poly(gear_outline(Z_YAWG, BACKLASH, 0.02), Z_GEAR0, GEAR_T)
    g = g.fuse(cyl(77.0, (0, 0, Z_GEAR0), Z_FLANGE0 - Z_GEAR0))
    for s in (0, 180):
        key = box(25.6, 34.4, -3.9, 3.9, Z_GEAR0, Z_FLANGE0 + 5.0).rotate(V(0, 0, 0), V(0, 0, 1), 45 + s)
        g = g.fuse(key)
    cuts = [cyl(46.0, (0, 0, 0), 200)]
    for k in range(4):
        x, y = polar(ROD_R, 90 * k)
        cuts += [cyl(5.5, (x, y, 0), 200), cyl(12.4, (x, y, Z_GEAR0 - 1), 1 + 6.5)]
    for k in range(8):
        x, y = polar(58.0, 22.5 + 45 * k)
        cuts.append(cyl(26.0, (x, y, 0), 100))
    return one(cut(g, *cuts).clean())


def spindle_spacer():
    """Tube between the inner rings of the two spindle bearings."""
    return ring(77.0, B6814[0] + 0.5, (0, 0, Z_FLANGE1), Z_WALL1 - Z_FLANGE1)


def yaw_pinion():
    """26 teeth, screwed straight onto the motor disc (motor face at z = 76, shaft down). Prints teeth down."""
    z_m = Z_FLANGE1
    g = poly(gear_outline(Z_YAWP, BACKLASH, 0.015), Z_GEAR0 + 0.5, GEAR_T - 1.0)
    g = g.fuse(cyl(30.0, (0, 0, Z_GEAR0 + 0.5), z_m - Z_GEAR0 - 0.5))
    cuts = [cyl(8.0, (0, 0, 0), 200)]
    for k in range(6):
        x, y = polar(MOT_BC_OUT / 2, 60 * k)
        cuts += [cyl(4.4, (x, y, 0), 200), cyl(8.1, (x, y, 0), z_m - 5.2)]
    for k in range(3):
        x, y = polar(MOT_BC_PIN / 2, 30 + 120 * k)
        cuts.append(cyl(4.2, (x, y, z_m - 3.4), 10))
    return one(cut(g, *cuts).clean())


def _core_face_bolts():
    """(normal angle, lateral, z) of the bolts between the core and the four base modules."""
    r = []
    for q, a in enumerate((45, 135, 225, 315)):
        zs = (98.0, 168.0) if q % 2 == 0 else (112.0, 154.0)
        for t in (-37, 37):
            for z in zs:
                r.append((a, t, z))
    return r


def core():
    """Bearing housing in the middle of the base, with the seat for the rotation motor. Prints flange down."""
    a = CORE_A
    sq = [polar(a * R2, 90 * k) for k in range(4)]
    c = rpoly(sq, 4.0, Z_FLANGE0, Z_DECK - Z_FLANGE0)
    mx, my = polar(YAW_C, YAW_A)
    fl = cyl(2 * FL_R, (0, 0, Z_FLANGE0), Z_FLANGE1 - Z_FLANGE0).fuse(
        cyl(52.0, (mx, my, Z_FLANGE0), Z_FLANGE1 - Z_FLANGE0))
    c = c.fuse(fl)
    stop = arc_band(STOP_R - 3, STOP_R + 3, -5, 5, Z_DECK - 1, 1 + 9.0, n=6)
    c = c.fuse(stop)
    od = B6814[1] + FIT
    cuts = [cyl(84.0, (0, 0, 0), 400), cyl(od, (0, 0, 0), Z_FLANGE1), cone(od, 84.0, (0, 0, Z_FLANGE1), 3.0),
            cyl(od, (0, 0, Z_WALL1), 40)]
    cuts.append(cyl(33.0, (mx, my, 0), 100))                               # motor opening
    for k in range(8):
        x, y = polar(MOT_BC_FRONT / 2, 22.5 + 45 * k)
        cuts += [cyl(3.4, (mx + x, my + y, 0), 100), cyl(6.1, (mx + x, my + y, 0), Z_FLANGE1 - 5.4)]
    for q in range(4):                                                     # flange to module floors: M5 x 16, nuts below
        for d in (-24, 24):
            x, y = polar(86.0, 45 + 90 * q + d)
            cuts += [cyl(5.5, (x, y, 0), 100), hexa(8.3, (x, y, 0), Z_FLANGE0 + 5.0)]
    for q in range(4):                                                     # belly cover, M3 nuts on top of the flange
        x2, y2 = polar(90.0, 90 * q)
        cuts += [cyl(3.4, (x2, y2, 0), 100), hexa(5.8, (x2, y2, Z_FLANGE1 - 3.0), 10)]
    for ang, t, z in _core_face_bolts():                                   # M5 x 25 from the modules
        ca, sa = polar(1.0, ang)
        base = V(ca * (a + 1) - sa * t, sa * (a + 1) + ca * t, z)
        cuts.append(cq.Solid.makeCylinder(2.75, 27.0, base, V(-ca, -sa, 0)))
        # slot for the nut, open to the neighbouring face
        sgn = 1 if t > 0 else -1
        s = box(a - 18.2, a - 13.8, min(sgn * 32.0, sgn * 70.0), max(sgn * 32.0, sgn * 70.0), z - 4.15, z + 4.15)
        cuts.append(s.rotate(V(0, 0, 0), V(0, 0, 1), ang))
    return one(cut(c, *cuts).clean())


# =====================================================================================  base modules
WT, ST, DT = 3.2, 4.0, 5.0                    # outer wall, seam wall, wall at the core
FLOOR1 = Z_FLANGE1 + 5.0                      # 81
POSTS = [(181.0, 141.0), (11.0, 141.0), (181.0, 26.0), (11.0, 96.0)]
SEAM_X_BOLTS = [(118.0, 98.0), (118.0, 170.0)]          # (y, z) bolts through the seam x = 0
SEAM_Y_BOLTS = [(110.0, 98.0), (110.0, 170.0)]          # (x, z) bolts through the seam y = 0
PI_X0, PI_Z0, PI_GAP = 30.0, 86.0, 8.0         # Raspberry Pi upright on the right side wall: card end, lower edge, distance from the wall
PI_POSTS = [(PI_X0 + a, PI_Z0 + b) for a in (3.5, 61.5) for b in (3.5, 52.5)]      # (x, z), header down, USB ports to the front
CABLE_X, CABLE_Y = 95.0, -44.0                # main cable through the floor of the front right box, just outside the core flange
SWITCH, SOCKET = (125.0, 150.0), (155.0, 150.0)          # (x, z) in the left side wall


def base_module(sx, sy):
    """One quarter of the base. sx = +1 front, -1 rear; sy = +1 left, -1 right. Prints floor down."""
    L, W = BASE_L / 2, BASE_W / 2
    z0, z1 = Z_FLANGE1, Z_WALL1
    c0 = CORE_A * R2 + 0.35
    e = 0.15
    outer = [(c0 - e, e), (L, e), (L, W), (e, W), (e, c0 - e)]
    c1 = c0 + DT * R2
    i0 = e + ST
    inner = [(c1 - i0, i0), (L - WT, i0), (L - WT, W - WT), (i0, W - WT), (i0, c1 - i0)]
    mir = lambda p: [(sx * x, sy * y) for x, y in p]
    b = poly(mir(outer), z0, z1 - z0)
    b = cut(b, poly(mir(inner), FLOOR1, z1))
    add, cuts = [], []
    for px, py in POSTS:                                                   # lid posts with M4 nut slots
        add.append(box(*sorted((sx * (px - 8), sx * (px + 8))), *sorted((sy * (py - 8), sy * (py + 8))), z0, z1))
    room = poly(mir([(c0 - e, e), (L, e), (L, W), (e, W), (e, c0 - e)]), z0, z1 - z0)
    if sx > 0:                                                             # caster bearing boss
        add.append(cyl(37.0, (CASTER_X, sy * CASTER_Y, z0), 30.0))
    else:                                                                  # wheel arch
        add.append(cyl(2 * 47.0, (WHEEL_X, sy * 116.8, WHEEL_Z), sy * (W - 116.8), 'y'))
    if (sx, sy) == (1, -1):                                                # Raspberry Pi posts
        yw = W - WT
        add += [poly([(-yw - .5, z - 4 - PI_GAP - .5), (-yw - .5, z + 4), (-yw + PI_GAP, z + 4), (-yw + PI_GAP, z - 4)], x - 4, 8, 'YZ') for x, z in PI_POSTS]
    b = b.fuse(*[a.intersect(room) for a in add])
    for px, py in POSTS:
        x, y = sx * px, sy * py
        cuts.append(cyl(4.4, (x, y, z1 + 1), -27))
        dx = -1 if px > 100 else 1                                         # nut slot opens to the inside
        cuts.append(box(*sorted((x - sx * dx * 3.7, x + sx * dx * 9)), y - 3.65, y + 3.65, z1 - 15.5, z1 - 12.0))
    if sx > 0:
        x, y = CASTER_X, sy * CASTER_Y
        cuts += [cyl(B608[1] + FIT, (x, y, z0 - 1), 1 + B608[2]), cone(B608[1] + FIT, 14.0, (x, y, z0 + B608[2]), 4.0),
                 cyl(14.0, (x, y, z0 - 1), 60), cyl(B608[1] + FIT, (x, y, z0 + 30 - B608[2]), 60)]
    else:
        cuts.append(cyl(2 * 44.0, (WHEEL_X, sy * 119.2, WHEEL_Z), sy * (W - WT - 119.2), 'y'))
        for dx in (-22, 22):                                               # drive bracket, M5 x 25 countersunk
            for y in BRK_Y:
                cuts.append(csk(5.5, 10.6, (WHEEL_X + dx, sy * y, FLOOR1), 10))
        for y in (47.0, 121.5):                                            # battery strap
            cuts.append(box(-97, -75, *sorted((sy * (y - 2), sy * (y + 2))), z0 - 1, FLOOR1 + 1))
        cuts.append(cyl(16.0, (WHEEL_X + 34, sy * 35.0, z0 - 1), 10))       # cable of the drive motor
    for y, z in SEAM_X_BOLTS:
        cuts.append(cyl(5.5, (sx * -1, sy * y, z), sx * 12, 'x'))
    for x, z in SEAM_Y_BOLTS:
        cuts.append(cyl(5.5, (sx * x, sy * -1, z), sy * 12, 'y'))
    cuts.append(cyl(32.0, (sx * -1, sy * 118.0, 134.0), sx * 12, 'x'))     # cable windows between the modules
    cuts.append(cyl(32.0, (sx * 110.0, sy * -1, 134.0), sy * 12, 'y'))
    ang = math.degrees(math.atan2(sy, sx)) % 360
    for a, t, z in _core_face_bolts():
        if abs(a - ang) < 1:
            ca, sa = polar(1.0, a)
            p = V(ca * 50 - sa * t, sa * 50 + ca * t, z)
            cuts.append(cq.Solid.makeCylinder(2.75, 30.0, p, V(ca, sa, 0)))
    for d in (-24, 24):
        x, y = polar(86.0, ang + d)
        cuts.append(cyl(5.5, (x, y, 0), 100))
    if (sx, sy) == (1, 1):                                                 # opening around the rotation motor
        cuts.append(cyl(50.0, (*polar(YAW_C, YAW_A), 0), FLOOR1 + 1))
    if (sx, sy) == (1, -1):                                                # main cable to the belly, Raspberry Pi, cable tie slots
        cuts.append(cyl(18.0, (CABLE_X, CABLE_Y, 0), FLOOR1 + 1))
        cuts += [cyl(2.2, (x, -(W - WT) + PI_GAP + .5, z), -8.0, 'y') for x, z in PI_POSTS]
        cuts += [box(x - 2, x + 2, y - 5, y + 5, z0 - 1, FLOOR1 + 1) for x in (62.0, 100.0) for y in (-85.0, -107.0)]
    if (sx, sy) == (1, 1):                                                 # front camera looks out through the wall
        cuts.append(cyl(17.0, (L - 10, 56.0, 150.0), 20, 'x'))
        cuts += [cyl(2.3, (L - 10, 56.0 + dy, 150.0 + dz), 20, 'x') for dy in (-14, 14) for dz in (-14, 14)]
    if (sx, sy) == (1, 1):                                                 # cable tie slots for converter, relay, fuse
        for x in (120.0, 160.0):
            for y in (20.0, 50.0):
                cuts.append(box(x - 2, x + 2, y - 5, y + 5, z0 - 1, FLOOR1 + 1))
        # main switch (20 mm, wall thinned to 2 mm) and charging socket (16 mm) in the side wall
        cuts += [cyl(20.3, (SWITCH[0], W + 1, SWITCH[1]), -10, 'y'), cyl(27.0, (SWITCH[0], W - 2.0, SWITCH[1]), -8, 'y'), cyl(16.2, (SOCKET[0], W + 1, SOCKET[1]), -10, 'y')]
    for k in {(1, 1): (0, 1, 2, 3), (1, -1): (1, 2, 4, 5, 6)}.get((sx, sy), range(7)):      # vents in the long side
        x = sx * (36 + 18.0 * k)
        cuts.append(box(x - 2.2, x + 2.2, *sorted((sy * (W - 10), sy * (W + 1))), 104, 160))
    b = cut(b, *cuts).clean()
    return one(b)


def base_lid(sx, sy):
    """Lid of one module. Prints top face down."""
    L, W = BASE_L / 2, BASE_W / 2
    c0 = CORE_A * R2 + 0.6
    e = 0.15
    pts = [(c0 - e, e), (L, e), (L, W), (e, W), (e, c0 - e)]
    b = poly([(sx * x, sy * y) for x, y in pts], Z_WALL1, Z_DECK - Z_WALL1)
    sel = cq.Workplane(obj=b)
    b = sel.edges(cq.selectors.BoxSelector((sx * (L - 1), -200, Z_DECK - 1), (sx * (L + 1), 200, Z_DECK + 1))).chamfer(2).val()
    b = cq.Workplane(obj=b).edges(cq.selectors.BoxSelector((-200, sy * (W - 1), Z_DECK - 1), (200, sy * (W + 1), Z_DECK + 1))).chamfer(2).val()
    cuts = []
    for px, py in POSTS:
        cuts += [cyl(4.5, (sx * px, sy * py, 0), 400), cyl(8.4, (sx * px, sy * py, Z_DECK - 4.4), 10)]
    if (sx, sy) == (1, -1):                                                # emergency stop button, 22 mm
        cuts.append(cyl(22.4, (ESTOP[0], ESTOP[1], 0), 400))
    return one(cut(b, *cuts).clean())


ESTOP = (150.0, -98.0)


def estop_collar():
    """Yellow collar under the emergency stop button."""
    b = box(-24, 24, -24, 24, 0, 14)
    b = cq.Workplane(obj=b).edges('|Z').fillet(6).faces('>Z').edges().chamfer(1.5).val()
    return one(cut(b, cyl(22.4, (0, 0, -1), 20))).translate(V(ESTOP[0], ESTOP[1], Z_DECK))


def belly_cover():
    """Cover under the rotation gears; holds the cable at the centre. Prints flat."""
    z0, z1 = 37.0, 40.0
    mx, my = polar(YAW_C, YAW_A)
    b = cyl(2 * FL_R, (0, 0, z0), z1 - z0).fuse(cyl(50.0, (mx, my, z0), z1 - z0))
    posts = []
    for q in range(4):
        x, y = polar(90.0, 90 * q)
        posts.append(cyl(11.0, (x, y, z0), Z_FLANGE0 - z0))
    b = b.fuse(*posts)
    cuts = []
    for q in range(4):
        x, y = polar(90.0, 90 * q)
        cuts += [cyl(3.4, (x, y, 0), 100), cyl(6.2, (x, y, z0 - 1), 1 + 4.0)]
    for dx in (-9, 9):                                                     # cable tie at the centre
        cuts.append(box(dx - 1.5, dx + 1.5, -4, 4, 0, 100))
    a = math.degrees(math.atan2(CABLE_Y, CABLE_X))
    for r in (45.0,):
        for d in (-9, 9):
            cuts.append(box(r - 4, r + 4, d - 1.5, d + 1.5, 0, 100).rotate(V(0, 0, 0), V(0, 0, 1), a))
    cuts.append(cyl(24.0, (CABLE_X, CABLE_Y, 0), 100))
    return one(cut(b, *cuts).clean())


# =====================================================================================  wheels
def drive_bracket(sy):
    """Carries a drive motor and the wheel bearing (6808). Prints with the bearing side down."""
    x0 = WHEEL_X
    y0, y1 = DRV_Y, DRV_Y + DRV_T
    yb = y1 - B6808[2]                                                     # inner end of the bearing seat
    yi = y0 - 46.0
    disc = cyl(64.0, (x0, y0, WHEEL_Z), DRV_T, 'y').fuse(box(x0 - 32, x0 + 32, y0, y1, WHEEL_Z, Z_FLANGE1))
    disc = disc.intersect(box(x0 - 60, x0 + 60, 0, 200, 10, Z_FLANGE1))
    top = box(x0 - 35, x0 + 35, yi, y1, Z_FLANGE0, Z_FLANGE1)
    gus = []
    for s in (-1, 1):
        x = x0 - 35 if s < 0 else x0 + 30
        gus.append(poly([(y0 + 1, 36.0), (y0 + 1, Z_FLANGE0 + 1), (yi, Z_FLANGE0 + 1), (yi, Z_FLANGE0 - 2)], x, 5, 'YZ'))
        gus.append(box(*sorted((x0 + s * 28, x0 + s * 35)), y0, y1, 36.0, Z_FLANGE1))
    b = top.fuse(disc, *gus)
    od = B6808[1] + FIT
    cone_h = (od - 33.0) / 2                                               # 45 degree roof, prints without support
    cuts = [cyl(33.0, (x0, 0, WHEEL_Z), 200, 'y'), cyl(od, (x0, yb, WHEEL_Z), 50, 'y'),
            cone(33.0, od, (x0, yb - cone_h, WHEEL_Z), cone_h, 'y')]
    for k in range(8):                                                     # M3 x 8, 3.6 mm under the head
        dx, dz = polar(MOT_BC_FRONT / 2, 22.5 + 45 * k)
        cuts += [cyl(3.4, (x0 + dx, y0 - 1, WHEEL_Z + dz), 30, 'y'), cyl(6.1, (x0 + dx, y0 + 3.6, WHEEL_Z + dz), 30, 'y')]
    for dx in (-22, 22):
        for y in BRK_Y:
            cuts.append(cyl(5.5, (x0 + dx, y, 0), 200))
    b = one(cut(b, *cuts).clean())
    return b if sy > 0 else b.mirror('XZ')


BRK_Y = (63.0, 91.0)


def wheel(sy=1):
    """Wheel with the bearing journal, screwed to the motor disc with 6 x M4 x 16 through the hub.
    Prints with the outer face down."""
    x0, zc, ym = WHEEL_X, WHEEL_Z, DRV_Y
    y_in, y_out = WHEEL_Y - WHEEL_W / 2, WHEEL_Y + WHEEL_W / 2
    y_b1 = ym + DRV_T                                                      # outer face of the bearing
    c = lambda d, y0, y1: cyl(d, (x0, y0, zc), y1 - y0, 'y')
    b = c(30.0, ym, y_b1).fuse(c(B6808[0] - 0.05, y_b1 - 7.3, y_b1 + 1), c(45.0, y_b1 + 0.3, y_out), c(72.0, y_in, y_out))
    cavity = ring(61.0, 45.0, (x0, y_in - 1, zc), WHEEL_W - 5.0 + 1, 'y')
    cuts = [cavity, cyl(9.0, (x0, 0, zc), 300, 'y')]
    for k in range(6):
        dx, dz = polar(MOT_BC_OUT / 2, 60 * k)
        cuts += [cyl(4.4, (x0 + dx, 0, zc + dz), 300, 'y'), cyl(8.2, (x0 + dx, ym + 13.2, zc + dz), 60, 'y')]
    for k in range(3):
        dx, dz = polar(MOT_BC_PIN / 2, 30 + 120 * k)
        cuts.append(cyl(4.2, (x0 + dx, ym - 1, zc + dz), 1 + 3.4, 'y'))
    cuts.append(ring(80.0, 69.0, (x0, y_in + 2, zc), WHEEL_W - 4, 'y'))    # shallow groove holds the tyre
    b = one(cut(b, *cuts).clean())
    return b if sy > 0 else b.mirror('XZ')


def tyre(sy=1):
    """Soft tyre (TPU)."""
    x0, zc = WHEEL_X, WHEEL_Z
    y_in = WHEEL_Y - WHEEL_W / 2
    t = ring(WHEEL_D, 71.4, (x0, y_in, zc), WHEEL_W, 'y').fuse(ring(74.0, 68.6, (x0, y_in + 2.3, zc), WHEEL_W - 4.6, 'y'))
    cuts = []
    for k in range(36):
        dx, dz = polar(WHEEL_D / 2, 10 * k)
        cuts.append(cyl(2.4, (x0 + dx, y_in - 1, zc + dz), WHEEL_W + 2, 'y'))
    t = one(cut(t, *cuts).clean())
    return t if sy > 0 else t.mirror('XZ')


CST_GAP = 9.1


def caster_fork():
    """Swivel fork, king pin M8 at the origin, wheel trailing to -x. Print it upside down."""
    zt = Z_FLANGE1 - 2.0                                                   # 74: room for an M8 washer
    zw = CASTER_D / 2
    prof = [(16, zt), (16, zt - 12), (-CASTER_TRAIL + 9, zw - 4), (-CASTER_TRAIL, zw - 9), (-CASTER_TRAIL - 9, zw - 4), (-CASTER_TRAIL - 10, zt - 12), (-16, zt)]
    arms = [poly(prof, s * CST_GAP if s > 0 else -CST_GAP - 7, 7, 'XZ') for s in (-1, 1)]
    top = cyl(32.2, (0, 0, zt - 12), 12).fuse(box(-CASTER_TRAIL + 2, 10, -CST_GAP - 7, CST_GAP + 7, zt - 12, zt))
    b = top.fuse(*arms)
    cuts = [cyl(8.4, (0, 0, 0), 100), hexa(13.3, (0, 0, zt - 13), 1 + 5.8), cyl(5.3, (-CASTER_TRAIL, -50, zw), 100, 'y'),
            hexa(8.2, (-CASTER_TRAIL, CST_GAP + 7 - 4.2, zw), 10, 'y')]
    return one(cut(b, *cuts).clean())


def caster_spacer():
    """Between the king pin bearings (2 pieces)."""
    return ring(12.5, 8.4, (0, 0, 0), 30.0 - 2 * B608[2])


def caster_wheel():
    """Wheel for two 625 bearings; frame: centre at the origin, axis y."""
    w = 16.0
    b = cyl(48.0, (0, -w / 2, 0), w, 'y')
    cuts = [cyl(B625[1] + FIT, (0, -w / 2 - 1, 0), 1 + B625[2], 'y'), cyl(B625[1] + FIT, (0, w / 2 - B625[2], 0), 10, 'y'),
            cyl(12.0, (0, -20, 0), 40, 'y'), ring(60, 45.0, (0, -w / 2 + 2, 0), w - 4, 'y')]
    return one(cut(b, *cuts).clean())


def caster_tyre():
    w = 16.0
    t = ring(CASTER_D, 47.4, (0, -w / 2, 0), w, 'y').fuse(ring(50, 44.6, (0, -w / 2 + 2.3, 0), w - 4.6, 'y'))
    return one(t.clean())


def caster_axle_spacer():
    """Between the inner rings of the caster wheel bearings (2 pieces)."""
    return ring(8.0, 5.3, (0, 0, 0), 16.0 - 2 * B625[2])


# =====================================================================================  top
def top_bridge():
    """Ties both masts together at 100 cm height. Prints top face down."""
    hexagon = [(93, 100.5), (27, 100.5), (-93, -44.5), (-93, -100.5), (-27, -100.5), (93, 44.5)]
    z0, z1 = Z_MAST1, H_TOTAL
    t = rpoly(hexagon, 8, z0, z1 - z0)
    t = cq.Workplane(obj=t).faces('>Z').edges().chamfer(2.0).val()
    cuts = []
    for cx, cy, s in mast_pads():
        for sn in (-1, 1):
            for sw in (-1, 1):
                x, y = cx + sn * ROD_N, cy + sw * ROD_W
                cuts += [cyl(ROD_D, (x, y, 0), 2000), cyl(16.0, (x, y, z1 - 7.0), 20)]
        kp = KEY_U / 2 + .3
        cuts.append(box(cx - KEY_N / 2 - .1, cx + KEY_N / 2 + .1, cy - KEY_W / 2 - .1, cy + KEY_W / 2 + .1, z0 - 1, z0 + kp))
    cuts.append(cyl(26.0, (0, 0, 0), 2000))                                # cable opening
    cuts.append(box(-86.0, -77.5, -DY - 5.5, -DY + 5.5, z0 - 1, z1 + 1))   # main cable comes up out of the groove of the rear mast
    for x, y in [(-66, -96), (-54, -96), (54, 96), (66, 96), (-43.6, -18.1), (-34.4, -25.9), (20.4, 57.9), (29.6, 50.1)]:
        cuts.append(cyl(4.0, (x, y, 0), 2000))                             # pairs of holes for cable ties
    for s in (-1, 1):                                                      # camera bracket
        cuts += [cyl(3.4, (34.0, s * 6.0 + 20, 0), 2000), hexa(5.8, (34.0, s * 6.0 + 20, z0 - 1), 1 + 8)]
    return one(cut(t, *cuts).clean())


def bumper():
    """Soft end stop around the foot of a mast (TPU, 2 pieces), centred on the mast axis."""
    b = rpoly([(-32, -27.5), (32, -27.5), (32, 27.5), (-32, 27.5)], 4, 0, BUMPER_T)
    return one(cut(b, box(-27.5, 27.5, -20.4, 20.4, -1, 20), box(-30, -27, -6, 6, -1, 20)))      # with room for the cable at the groove


# =====================================================================================  test piece
def fit_test():
    """Print this first: bearing seat for a 625, pocket for an M5 nut, rod hole and the pinion hexagon."""
    b = rpoly([(0, 0), (66, 0), (66, 24), (0, 24)], 3, 0, 8.0)
    b = b.fuse(hexa(12.0, (54, 12, 0), 18.0))
    b = cut(b, cyl(B625[1] + FIT, (12, 12, 3.0), 20), cyl(11.0, (12, 12, -1), 20),
            hexa(8.2, (30, 12, 3.8), 20), cyl(5.5, (30, 12, -1), 20), cyl(5.3, (54, 12, -1), 40))
    return one(b.clean())


def fit_test_ring():
    """Slides on the hexagon of fit_test like the pinion does."""
    return one(cut(cyl(22.0, (0, 0, 0), 8), hexa(12.2, (0, 0, -1), 20)))
