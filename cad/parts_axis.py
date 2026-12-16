"""Printed parts of the linear axis. The same beam, plates and pinion are used for Z1, Z2 and X.

Every function returns the part in its print orientation (flat side on z = 0, no supports needed),
except where the docstring says otherwise. place_* helpers for the assembly live in assembly.py.
"""
import math
from params import *
from kit import *
from gears import gear_outline, rack_outline


# =====================================================================================  beam
def beam_segment(teeth=SEG_T):
    """Rack beam segment. Frame: x = n (rack side +), y = w, z = u. Print it lying on a w side.
    The rack fits either way round, the cable groove does not: turn all segments of a beam the same way."""
    hn, hw, c = BN / 2, BW / 2, 1.0
    L = teeth * PITCH
    prof = [(-hn, -hw + c), (-hn + c, -hw), (hn - c, -hw), (hn, -hw + c),
            (hn, hw - c), (hn - c, hw), (-hn + c, hw), (-hn, hw - c)]
    b = poly(prof, 0, L)
    # strip recess and teeth
    b = cut(b, box(RACK_ROOT, hn + 1, -RACK_W / 2, RACK_W / 2, -1, L + 1))
    teeth = poly(rack_outline(teeth, RACK_ROOT, BACKLASH), -RACK_W / 2, RACK_W, 'XZ')
    b = b.fuse(teeth)
    cuts = []
    for sn in (-1, 1):
        for sw in (-1, 1):
            cuts.append(cyl(ROD_D, (sn * ROD_N, sw * ROD_W, -1), L + 2))
    cuts.append(cyl(14.0, (0, 0, -1), L + 2))                       # shaft / weight channel
    kp = KEY_U / 2 + 0.3
    for z0 in (-1, L - kp):                                         # key pockets at both ends
        cuts.append(box(-KEY_N / 2 - .1, KEY_N / 2 + .1, -KEY_W / 2 - .1, KEY_W / 2 + .1, z0, z0 + kp + 1))
    # cable groove: pocket behind a lip that grows from below, open at the top, with a 45 degree roof: prints without support
    g0, r = -hn, GROOVE_W / 2
    cuts.append(poly([(g0 + GROOVE_D, -r), (g0 + GROOVE_D, 0), (g0 - 1, GROOVE_D + 1), (g0 - 1, .5), (g0 + 1.6, .5), (g0 + 1.6, -r)], -1, L + 2))
    b = cut(b, *cuts)
    # 0.5 mm chamfer on the outer end edges: keeps a squashed first layer away from the joint
    e = 0.5
    for s in (0, 1):
        z = 0 if s == 0 else L
        d = 1 if s == 0 else -1
        for sw in (-1, 1):
            y = sw * hw
            b = cut(b, poly([(y, z), (y - sw * e, z), (y, z + d * e)], -hn - 1, BN + 2, 'YZ'))
        b = cut(b, poly([(-hn, z), (-hn + e, z), (-hn, z + d * e)], -hw - 1, BW + 2, 'XZ'))
    return one(b.clean())


def beam_segment_short():
    """The short last segment of the arm."""
    return beam_segment(ARM_SEG_T[-1])


def joint_key():
    """Alignment key between two segments; its bore also guides the gripper shaft in the arm."""
    k = box(-KEY_N / 2 + .1, KEY_N / 2 - .1, -KEY_W / 2 + .1, KEY_W / 2 - .1, 0, KEY_U)
    import cadquery as cq
    k = cq.Workplane(obj=k).edges('|Z').chamfer(1.0).faces('<Z or >Z').edges().chamfer(0.6).val()
    return one(cut(k, cyl(6.6, (0, 0, -1), KEY_U + 2)))


# =====================================================================================  carriage plates
def _outline(motor_side=True):
    """Plate outline in (n, u)."""
    h = CAR_H
    top = PIN_N + (26.0 if motor_side else 13.0)
    if motor_side:
        pts = [(-46.5, -h + 6), (-40.5, -h), (30, -h), (top, -20), (top, 20), (30, h), (-40.5, h), (-46.5, h - 6)]
    else:
        pts = [(-46.5, -h + 6), (-40.5, -h), (36, -h), (top, -36), (top, 36), (36, h), (-40.5, h), (-46.5, h - 6)]
    return pts


def _plate_common(outer, motor_side):
    """Holes shared by all plates. Frame: x = n, y = +-u, z = height above the inner face."""
    body, cuts = [], []
    # side rollers: bearing axis along n, bedded in a groove that opens towards the beam
    zr = SIDE_W - PL_IN                                   # roller centre above the inner face (6)
    for s in (-1, 1):
        y = s * SIDE_U
        body.append(box(-15, 15, y - 8.0, y + 8.0, 0, zr + 6.6))
        cuts.append(box(-3.1, 3.1, y - 8.9, y + 8.9, -1, zr + 9))                 # window for the bearing
        cuts.append(cyl(5.2, (-11, y, zr), 22, 'x'))                              # axle bed, M5 x 20
        cuts.append(box(-11, 11, y - 2.5, y + 2.5, -1, zr))                       # way in for the axle
    # roller axles: fixed on the rack side, adjustable slots on the smooth side
    for s in (-1, 1):
        y = s * AX_U
        cuts.append(cyl(5.2, (AX_N, y, -1), PL_T + 2))
        cuts.append(cyl(5.2, (-AX_N - 1.5, y, -1), PL_T + 2))
        cuts.append(cyl(5.2, (-AX_N + 1.5, y, -1), PL_T + 2))
        cuts.append(box(-AX_N - 1.5, -AX_N + 1.5, y - 2.6, y + 2.6, -1, PL_T + 1))
        # M3 push screw from the edge, with a trapped nut
        cuts.append(cyl(3.4, (-60, y, PL_T / 2), 60 - AX_N, 'x'))
        cuts.append(box(-43.0, -40.2, y - 2.85, y + 2.85, PL_T / 2 - 3.1, PL_T + 1))
    return body, cuts


def plate_a():
    """Motor side plate (4 pieces: Z1, Z2, X front; the rear arm carriage uses the same part without a motor)."""
    import cadquery as cq
    p = rpoly(_outline(True), 5.0, 0, PL_T)
    body, cuts = _plate_common(p, True)
    cuts.append(cyl(33.0, (PIN_N, 0, -1), PL_T + 2))                              # opening for the motor hub
    for k in range(8):                                                            # 8 x M3 x 10 into the motor
        x, y = polar(MOT_BC_FRONT / 2, 22.5 + 45 * k)
        cuts.append(cyl(3.4, (PIN_N + x, y, -1), PL_T + 2))
        cuts.append(cyl(6.1, (PIN_N + x, y, -1), 1 + 2.6))
    for s in (-1, 1):                                                             # bolt heads, 2 mm deep
        y = s * AX_U
        cuts.append(cyl(10.8, (AX_N, y, PL_T - 2), 3))
        cuts += [cyl(10.8, (-AX_N + d, y, PL_T - 2), 3) for d in (-1.5, 1.5)]
        cuts.append(box(-AX_N - 1.5, -AX_N + 1.5, y - 5.4, y + 5.4, PL_T - 2, PL_T + 1))
    cuts.append(rpoly([(-27, -24), (8, -24), (8, 24), (-27, 24)], 6, -1, PL_T + 2))   # weight opening
    return one(cut(p.fuse(*body), *cuts).clean())


def _plate_b_base(extra_body, extra_cuts):
    p = rpoly(_outline(False), 5.0, 0, PL_T)
    body, cuts = _plate_common(p, False)
    for s in (-1, 1):                                                             # captive M5 nuts, 4.2 deep
        y = s * AX_U
        cuts.append(hexa(8.2, (AX_N, y, PL_T - 4.2), 5.2, rot=0))
        for d in (-1.5, 1.5):
            cuts.append(hexa(8.2, (-AX_N + d, y, PL_T - 4.2), 5.2, rot=0))
        cuts.append(box(-AX_N - 1.5, -AX_N + 1.5, y - 4.1, y + 4.1, PL_T - 4.2, PL_T + 1))
    cuts.append(cyl(B625[1] + FIT, (PIN_N, 0, -1), 1 + B625[2]))                  # outboard pinion bearing
    cuts.append(cyl(11.0, (PIN_N, 0, -1), PL_T + 2))
    return one(cut(p.fuse(*(body + extra_body)), *(cuts + extra_cuts)).clean())


def plate_b_z():
    """Arm side plate of a mast carriage with the housing for two 6808 pivot bearings (2 pieces)."""
    z1 = PV_OUT - PL_IN                                  # housing end (19.5)
    od = B6808[1]
    b_hi = z1 - B6808[2]                                 # seat of the outer bearing
    b_lo = b_hi - PV_LIP                                 # end of the inner bearing
    body = [cyl(62.0, (0, 0, 0), z1)]
    cuts = [cyl(od + FIT, (0, 0, -1), 1 + b_lo),
            cone(od + FIT, od - 4 + FIT, (0, 0, b_lo), 2.0),
            cyl(od - 4 + FIT, (0, 0, b_lo), PV_LIP + .5),
            cyl(od + FIT, (0, 0, b_hi), 20)]
    return _plate_b_base(body, cuts)


def plate_b_x():
    """Mast side plate of an arm carriage with the pivot journal (2 pieces)."""
    z_sh = (DY - PV_OUT) - PL_IN                         # shoulder (9)
    z_j = z_sh + 2 * B6808[2] + PV_LIP - 0.4             # journal end (25.6)
    body = [cyl(45.0, (0, 0, 0), z_sh), cyl(B6808[0] - 0.05, (0, 0, 0), z_j)]
    cuts = [cyl(20.0, (0, 0, -1), 40)]                   # cable passage
    for k in range(4):                                   # 4 x M3 x 25 countersunk through the journal
        x, y = polar(15.0, 45 + 90 * k)
        cuts.append(cyl(3.4, (x, y, -1), 40))
        cuts.append(hexa(5.7, (x, y, -1), 1 + 5.5, rot=45 + 90 * k))
    return _plate_b_base(body, cuts)


def pivot_cap():
    """Clamps the inner rings of the pivot bearings (2 pieces)."""
    c = cyl(45.0, (0, 0, 0), 2.2)
    cuts = [cyl(20.0, (0, 0, -1), 5)]
    for k in range(4):
        x, y = polar(15.0, 45 + 90 * k)
        cuts.append(csk(3.4, 6.6, (x, y, 2.2), 4))
    return one(cut(c, *cuts))


def pivot_spacer():
    """Spacer between the inner rings; 0.2 mm thinner than the lip, so tightening removes the play (2 pieces)."""
    return ring(45.0, B6808[0] + 0.3, (0, 0, 0), PV_LIP - 0.2)


# =====================================================================================  rollers
AX_RING = round(PL_IN - (ROLL_W + B625[2] / 2), 3)       # 4.4
AX_TUBE = round(2 * (ROLL_W - B625[2] / 2), 3)           # 25.2


def roller_ring(extra=0.0):
    """Between plate and roller. A thicker or thinner ring on the motor side sets the play of the side rollers."""
    return ring(7.8, 5.3, (0, 0, 0), AX_RING + extra)


def roller_tube():
    return ring(8.0, 5.3, (0, 0, 0), AX_TUBE)


# =====================================================================================  pinion on the motor
HUB_SH = PL_OUT - 9.0                                    # motor face to pinion shoulder (21)
PIN_W = 18.0


def _motor_flange_cuts(z_head, depth=60):
    """Holes that match the turning disc of the motor; motor face at z = 0."""
    cuts = []
    for k in range(6):
        x, y = polar(MOT_BC_OUT / 2, 60 * k)
        cuts.append(cyl(4.4, (x, y, -1), z_head + 2))
        cuts.append(cyl(8.2, (x, y, z_head), depth))
    for k in range(3):
        x, y = polar(MOT_BC_PIN / 2, 30 + 120 * k)
        cuts.append(cyl(4.2, (x, y, -1), 1 + 3.4))
    return cuts


def pinion_hub():
    """Screws onto the motor disc with 6 x M4 x 8, carries the pinion on a hexagon (3 pieces)."""
    h = cyl(30.0, (0, 0, 0), 5.2).fuse(cyl(16.0, (0, 0, 0), HUB_SH), hexa(12.0, (0, 0, 0), HUB_SH + PIN_W - 0.6))
    cuts = []
    for k in range(6):
        x, y = polar(MOT_BC_OUT / 2, 60 * k)
        cuts.append(cyl(4.4, (x, y, -1), 8))
    for k in range(3):
        x, y = polar(MOT_BC_PIN / 2, 30 + 120 * k)
        cuts.append(cyl(4.2, (x, y, -1), 1 + 3.4))
    cuts += [cyl(5.3, (0, 0, -1), 60), hexa(8.15, (0, 0, -1), 1 + 11.5, rot=30)]
    return one(cut(h.clean(), *cuts).clean())


def pinion():
    """16 teeth, module 1.5, 18 mm wide (3 pieces)."""
    g = poly(gear_outline(Z_PINION, BACKLASH, 0.012), 0, PIN_W)
    return one(cut(g, hexa(12.2, (0, 0, -1), PIN_W + 2)))


def pinion_spacer():
    return ring(9.5, 5.3, (0, 0, 0), PL_IN - 9.0)


# =====================================================================================  arm ends and gripper
TAIL_H = 34.0                                            # arm end to motor face
TAIL_B = 12.0                                            # thickness of its base


def _rod_holes(h, d=ROD_D, z0=-1):
    """Four holes on the rod pattern: x = n, y = w."""
    return [cyl(d, (sn * ROD_N, sw * ROD_W, z0), h) for sn in (-1, 1) for sw in (-1, 1)]


def arm_tail():
    """Closes the rear end of the arm and carries the gripper motor. z = 0 is the arm end, motor on top.
    Frame: x = n, y = w. The M5 nuts drop into hexagon pockets from the motor side, the motor is held by
    4 x M3 x 35 from the arm side."""
    b = rpoly([(-25, -25), (25, -25), (25, 25), (-25, 25)], 4, 0, TAIL_H)
    kp = KEY_U / 2 + 0.3
    cuts = _rod_holes(TAIL_B + 2)
    for sn in (-1, 1):
        for sw in (-1, 1):
            cuts.append(hexa(8.2, (sn * ROD_N, sw * ROD_W, TAIL_B - 4.5), 60, rot=30))
            x, y = sn * MOT_BC_FRONT / 2 * math.cos(math.radians(67.5)), sw * MOT_BC_FRONT / 2 * math.sin(math.radians(67.5))
            cuts += [cyl(3.4, (x, y, -1), 60), cyl(6.2, (x, y, -1), 1 + 3.5)]
    cuts += [cyl(8.0, (0, 0, -1), 30), cyl(33.0, (0, 0, TAIL_B), 60),
             box(-KEY_N / 2 - .1, KEY_N / 2 + .1, -KEY_W / 2 - .1, KEY_W / 2 + .1, -1, kp),
             box(-60, 60, -8, 8, TAIL_B, TAIL_H - 10)]                   # side slots: spanner for the shaft lock nut
    return one(cut(b, *cuts).clean())


def shaft_hub():
    """Motor disc to M6 gripper shaft: one M6 nut in the pocket, a second nut locks it from outside."""
    h = cyl(30.0, (0, 0, 0), 5.2).fuse(cyl(16.5, (0, 0, 0), 14.0))
    cuts = []
    for k in range(6):
        x, y = polar(MOT_BC_OUT / 2, 60 * k)
        cuts.append(cyl(4.4, (x, y, -1), 8))
    for k in range(3):
        x, y = polar(MOT_BC_PIN / 2, 30 + 120 * k)
        cuts.append(cyl(4.2, (x, y, -1), 1 + 3.4))
    cuts += [cyl(6.4, (0, 0, -1), 60), hexa(10.2, (0, 0, -1), 1 + 5.6, rot=0)]
    return one(cut(h.clean(), *cuts).clean())


# gripper: one pinion between two toothed bars, both fingers move the same distance and close from the left and the right.
# Frame of the gripper parts: x = up, y = sideways (opening direction, to the right), z = forward from the arm end.
GZ = 14
G_RP = M * GZ / 2                                        # 10.5
G_OPEN = 30.0                                            # travel of each finger
G_HH, G_HW = 26.0, 31.0                                  # half height, half width of the body
GX_BASE, GX_BAR, GX_COV = 10.0, 17.0, 32.0               # base plate | nut space | bars | cover
COV_T = 7.0
BAR_T = GX_COV - GX_BAR                                  # 15
GP_W = 9.4                                               # width of the gripper pinion
BAR_Y0 = G_RP + 0.08 + 1.25 * M                          # root line of the bar teeth
BAR_TIP = BAR_Y0 - 2.25 * M
BAR_Y1 = 21.5
BAR_ZTOP = 20.0                                          # outer end of a bar when closed
BAR_LEN = 64.0
BOSS_X = 17.0
BOSS_H = 7.4
KEY_G = 3.0                                              # key depth in the gripper base
FINGER_X0 = GX_COV + COV_T + 0.4                         # rear face of the finger plate
FINGER_L = 62.0


def gripper_body():
    """Holds the toothed bars; the arm ends at z = 0. The camera bracket goes on the upper side (+x)."""
    b = rpoly([(-G_HH, -G_HW), (G_HH, -G_HW), (G_HH, G_HW), (-G_HH, G_HW)], 4, 0, GX_COV)
    cuts = [box(-KEY_N / 2 - .1, KEY_N / 2 + .1, -KEY_W / 2 - .1, KEY_W / 2 + .1, -1, KEY_G + .3),
            cyl(12.0, (0, 0, -1), 60),
            cyl(B626[1] + FIT, (0, 0, GX_BASE - B626[2]), 60)]           # rear shaft bearing
    cuts += _rod_holes(60) + _rod_holes(60, 12.5, GX_BASE)
    for s in (-1, 1):                                                    # channels for the bars
        a, c = BAR_TIP - 0.25, BAR_Y1 + 0.25
        x0, x1 = (a, c) if s > 0 else (-c, -a)
        cuts.append(box(x0, x1, -G_HW - 1, G_HW + 1, GX_BAR - 0.2, GX_COV + 1))
    cuts.append(cyl(2 * (G_RP + M) + 1.5, (0, 0, GX_BASE + 1), 60))      # pinion space
    for s in (-1, 1):                                                    # cover screws M3 x 35, nuts from the arm side
        cuts.append(cyl(3.3, (0, s * 27.0, -1), 60))
        cuts.append(hexa(5.75, (0, s * 27.0, -1), 1 + 6.4, rot=0))
    for s in (-1, 1):                                                    # camera bracket, M3 x 10 self tapping
        cuts.append(cyl(2.7, (G_HH + 1, s * 6.0, GX_BASE / 2), -11, 'x'))
    return one(cut(b, *cuts).clean())


def gripper_cover():
    """Front cover with the second shaft bearing; the slots let the finger bosses through."""
    b = rpoly([(-G_HH, -G_HW), (G_HH, -G_HW), (G_HH, G_HW), (-G_HH, G_HW)], 4, 0, COV_T)
    cuts = [cyl(B626[1] + FIT, (0, 0, -1), 1 + B626[2]), cyl(9.0, (0, 0, -1), 10)]
    for s in (-1, 1):
        lo, hi = BAR_ZTOP - 18.5, G_HW + 5
        y0, y1 = (lo, hi) if s > 0 else (-hi, -lo)
        cuts.append(box(s * BOSS_X - 4.25, s * BOSS_X + 4.25, y0, y1, -1, COV_T + 1))
        cuts.append(csk(3.4, 6.6, (0, s * 27.0, COV_T), 10))
    return one(cut(b, *cuts).clean())


def gripper_bar():
    """Toothed bar that carries a finger (2 identical pieces); the second one is turned half a turn."""
    o = rack_outline(16, 0.0, BACKLASH)
    z1, z0 = BAR_ZTOP, BAR_ZTOP - BAR_LEN
    b = box(BAR_Y0, BAR_Y1, z0, z1, 0.2, BAR_T - 0.2)
    start = -math.ceil(-z0 / PITCH + 1) * PITCH                          # a tooth space sits at height 0 when closed
    t = poly([(BAR_Y0 - n, start + u) for n, u in o], 0.2, BAR_T - 0.4)
    t = t.intersect(box(0, 40, z0, z1, 0, BAR_T))
    boss = box(BOSS_X - 4, BOSS_X + 4, z1 - 18, z1, BAR_T - 1, BAR_T + BOSS_H)
    b = b.fuse(t, boss)
    cuts = []
    for dy in (-4.5, -13.5):                                             # 2 x M3 x 25 from behind
        cuts.append(cyl(3.3, (BOSS_X, z1 + dy, -1), 40))
        cuts.append(cyl(6.2, (BOSS_X, z1 + dy, -1), 1 + 3.4))
    return one(cut(b, *cuts).clean())


def finger():
    """Finger (2 identical pieces); z = 0 is its rear face."""
    import cadquery as cq
    z1 = BAR_ZTOP
    base = rpoly([(-12, 0.6), (21.5, 0.6), (21.5, z1 + 2), (-12, z1 + 2)], 2.0, 0, 6.0)
    jaw = cq.Workplane(obj=box(-12, 12, 2.2, 10.0, 0, FINGER_L)).faces('>Z').edges('|X').chamfer(2.5).val()
    ribs = [poly([(9.9, 5.9), (z1 + 1, 5.9), (9.9, 36)], x, 4, 'YZ') for x in (-12, 4)]
    f = base.fuse(jaw, *ribs)
    cuts = []
    for dy in (-4.5, -13.5):
        cuts.append(cyl(3.4, (BOSS_X, z1 + dy, -1), 12))
        cuts.append(hexa(5.8, (BOSS_X, z1 + dy, 3.4), 60, rot=30))
    return one(cut(f, *cuts).clean())


def finger_pad():
    """Soft pad, printed in TPU and glued to the finger (2 pieces). The weight pulls the object down along the pad,
    so the grooves run in both directions."""
    b = box(-12, 12, 0.2, 2.2, 20.0, FINGER_L)
    cuts = [poly([(0.19, z - 0.9), (0.19, z + 0.9), (1.1, z)], -13, 26, 'YZ') for z in range(23, int(FINGER_L) - 1, 4)]
    cuts += [poly([(x - 0.9, 0.19), (x + 0.9, 0.19), (x, 1.1)], 19, FINGER_L - 18) for x in range(-8, 9, 4)]
    return one(cut(b, *cuts).clean())


def gripper_pinion():
    """14 teeth. Two M6 nuts clamp it on the shaft: one sits in the pocket (arm side), the other in front.
    Prints pocket up; the pocket faces the arm."""
    g = poly(gear_outline(GZ, BACKLASH, 0.012), 0, GP_W)
    return one(cut(g, cyl(6.3, (0, 0, -1), 30), hexa(10.15, (0, 0, GP_W - 5.2), 10)))


def joint_key_short():
    """Key between the arm and the gripper (11 mm long)."""
    k = box(-KEY_N / 2 + .1, KEY_N / 2 - .1, -KEY_W / 2 + .1, KEY_W / 2 - .1, 0, KEY_U / 2 + KEY_G)
    import cadquery as cq
    k = cq.Workplane(obj=k).edges('|Z').chamfer(1.0).val()
    return one(cut(k, cyl(6.6, (0, 0, -1), KEY_U + 2)))


def camera_bracket():
    """Holder for a 32 x 32 mm USB camera board (hole spacing 28 mm); used three times. Print it on its back."""
    foot = box(-11, 11, 0, 4, 0, 15)
    back = box(-18, 18, 0, 52, 0, 4)
    g = poly([(3.9, 3.9), (15, 3.9), (3.9, 15)], -11, 3, 'YZ').fuse(poly([(3.9, 3.9), (15, 3.9), (3.9, 15)], 8, 3, 'YZ'))
    b = foot.fuse(back, g)
    cuts = [cyl(3.4, (s * 6.0, -1, 10.0), 8, 'y') for s in (-1, 1)]
    cuts += [cyl(6.4, (s * 6.0, 4.0, 10.0), 8, 'y') for s in (-1, 1)]
    cuts += [cyl(2.3, (sx * 14.0, CAM_H + sy * 14.0, -1), 8) for sx in (-1, 1) for sy in (-1, 1)]
    cuts.append(cyl(17.0, (0, CAM_H, -1), 8))
    return one(cut(b, *cuts).clean())


CAM_H = 34.0
