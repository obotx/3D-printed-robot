"""Places every part of the robot for a given pose. Run it to write the complete robot as one STEP file:

  python assembly.py ["../step/robot_assembly.step"]
"""
import math
import numpy as np
from params import *
import parts_axis as A
import parts_base as B
import bought as Q
from kit import polar

BLUE, STEEL, DARK, RED, YEL, ORG, GRN, WHT, LIT = (.16,.30,.50), (.72,.75,.78), (.17,.18,.20), (.80,.16,.14), (.96,.78,.10), (.93,.53,.16), (.30,.55,.36), (.90,.92,.94), (.64,.74,.86)


def T(o=(0, 0, 0), x=(1, 0, 0), z=(0, 0, 1)):
    x, z = np.array(x, float), np.array(z, float)
    m = np.eye(4); m[:3, 0] = x; m[:3, 1] = np.cross(z, x); m[:3, 2] = z; m[:3, 3] = o
    return m


def R(axis, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg)); m = np.eye(4)
    i, j = {'x': (1, 2), 'y': (2, 0), 'z': (0, 1)}[axis]
    m[i, i] = c; m[j, j] = c; m[i, j] = -s; m[j, i] = s
    return m


# part key -> (constructor, colour, printed?)
PARTS = {
 'beam_segment': (A.beam_segment, LIT, 1), 'beam_segment_short': (A.beam_segment_short, LIT, 1), 'joint_key': (A.joint_key, GRN, 1), 'joint_key_short': (A.joint_key_short, GRN, 1),
 'plate_a': (A.plate_a, BLUE, 1), 'plate_b_mast': (A.plate_b_z, BLUE, 1), 'plate_b_arm': (A.plate_b_x, ORG, 1),
 'pivot_cap': (A.pivot_cap, GRN, 1), 'pivot_spacer': (A.pivot_spacer, GRN, 1),
 'roller_ring': (A.roller_ring, GRN, 1), 'roller_tube': (A.roller_tube, GRN, 1),
 'pinion_hub': (A.pinion_hub, GRN, 1), 'pinion': (A.pinion, RED, 1), 'pinion_spacer': (A.pinion_spacer, GRN, 1),
 'arm_tail': (A.arm_tail, ORG, 1), 'shaft_hub': (A.shaft_hub, GRN, 1),
 'gripper_body': (A.gripper_body, ORG, 1), 'gripper_cover': (A.gripper_cover, BLUE, 1), 'gripper_bar': (A.gripper_bar, RED, 1),
 'finger': (A.finger, BLUE, 1), 'finger_pad': (A.finger_pad, DARK, 1), 'gripper_pinion': (A.gripper_pinion, GRN, 1),
 'camera_bracket': (A.camera_bracket, BLUE, 1),
 'turntable': (B.turntable, ORG, 1), 'yaw_gear': (B.yaw_gear, RED, 1), 'spindle_spacer': (B.spindle_spacer, GRN, 1),
 'yaw_pinion': (B.yaw_pinion, GRN, 1), 'core': (B.core, BLUE, 1),
 'base_front_left': (lambda: B.base_module(1, 1), LIT, 1), 'base_front_right': (lambda: B.base_module(1, -1), LIT, 1),
 'base_rear_left': (lambda: B.base_module(-1, 1), LIT, 1), 'base_rear_right': (lambda: B.base_module(-1, -1), LIT, 1),
 'lid_front_left': (lambda: B.base_lid(1, 1), BLUE, 1), 'lid_front_right': (lambda: B.base_lid(1, -1), BLUE, 1),
 'lid_rear_left': (lambda: B.base_lid(-1, 1), BLUE, 1), 'lid_rear_right': (lambda: B.base_lid(-1, -1), BLUE, 1),
 'belly_cover': (B.belly_cover, BLUE, 1), 'estop_collar': (B.estop_collar, YEL, 1),
 'drive_bracket_left': (lambda: B.drive_bracket(1), BLUE, 1), 'drive_bracket_right': (lambda: B.drive_bracket(-1), BLUE, 1),
 'wheel': (B.wheel, WHT, 1), 'tyre': (B.tyre, DARK, 1),
 'caster_fork': (B.caster_fork, BLUE, 1), 'caster_spacer': (B.caster_spacer, GRN, 1), 'caster_wheel': (B.caster_wheel, WHT, 1),
 'caster_tyre': (B.caster_tyre, DARK, 1), 'caster_axle_spacer': (B.caster_axle_spacer, GRN, 1),
 'top_bridge': (B.top_bridge, BLUE, 1), 'bumper': (B.bumper, DARK, 1),
 # bought
 'motor': (Q.motor, DARK, 0), 'motor_disc': (Q.motor_disc, STEEL, 0),
 'b625': (lambda: Q.bearing(B625), STEEL, 0), 'b626': (lambda: Q.bearing(B626), STEEL, 0), 'b608': (lambda: Q.bearing(B608), STEEL, 0),
 'b6808': (lambda: Q.bearing(B6808), STEEL, 0), 'b6814': (lambda: Q.bearing(B6814), STEEL, 0),
 'm5x60': (lambda: Q.bolt(5, 60, 8.5, 5), STEEL, 0), 'm5x20': (lambda: Q.rod(5, 20), STEEL, 0), 'm5x50': (lambda: Q.bolt(5, 50, 9.5, 2.75), STEEL, 0),
 'm8x50': (lambda: Q.hexbolt(8, 50, 13, 5.3), STEEL, 0), 'm5x35': (lambda: Q.bolt(5, 35, 8.5, 5), STEEL, 0),
 'm5nut': (lambda: Q.nut(8, 4, 5), STEEL, 0), 'm6nut': (lambda: Q.nut(10, 5, 6), STEEL, 0), 'm8nut': (lambda: Q.nut(13, 6.5, 8), STEEL, 0),
 'rod_mast': (lambda: Q.rod(5, ROD_MAST), STEEL, 0), 'rod_arm': (lambda: Q.rod(5, ROD_ARM), STEEL, 0), 'rod_spindle': (lambda: Q.rod(5, ROD_SPINDLE), STEEL, 0),
 'shaft_m6': (lambda: Q.rod(6, SHAFT_L), STEEL, 0),
 'battery': (Q.battery, (.25,.27,.30), 0), 'pi': (Q.pi_board, (.10,.45,.22), 0), 'estop': (Q.estop, RED, 0), 'camera': (Q.camera, DARK, 0),
}
ROD_MAST = 796.0             # 754 + turntable 16 + bridge 15, plus washers and nuts
ROD_ARM = 556.0              # 528 + gripper base 10 + tail 12, plus nuts
ROD_SPINDLE = 170.0
SHAFT_L = 598.0

_cache = {}


def shape(key):
    if key not in _cache:
        _cache[key] = PARTS[key][0]()
    return _cache[key]


def pose(yaw=0.0, z1=500.0, z2=500.0, s=300.0, grip=0.0, caster=(0.0, 0.0), hardware=True):
    """List of (name, part key, 4x4 matrix, group).
    yaw degrees, z1/z2 pivot heights, s = arm length from the front pivot to the arm end, grip 0..1."""
    out = []
    add = lambda n, k, m, g: out.append((n, k, m, g))
    I = np.eye(4)
    # ---------------------------------------------------------------- static base
    for k in ('core', 'base_front_left', 'base_front_right', 'base_rear_left', 'base_rear_right', 'lid_front_left', 'lid_front_right',
              'lid_rear_left', 'lid_rear_right', 'belly_cover', 'estop_collar', 'drive_bracket_left', 'drive_bracket_right'):
        add(k, k, I, 'base')
    mx, my = polar(YAW_C, 45.0)
    add('motor yaw', 'motor', T((mx, my, Z_FLANGE1), (math.cos(math.radians(45)), math.sin(math.radians(45)), 0), (0, 0, 1)), 'base')
    for sy in (1, -1):
        add(f'motor wheel {"left" if sy>0 else "right"}', 'motor', T((WHEEL_X, sy * DRV_Y, WHEEL_Z), (1, 0, 0), (0, -sy, 0)), 'base')
        m = I if sy > 0 else R('z', 180) @ T((-2 * WHEEL_X, 0, 0))
        m = I if sy > 0 else T((WHEEL_X, 0, 0)) @ R('z', 180) @ T((-WHEEL_X, 0, 0))
        add('wheel', 'wheel', m, 'base'); add('tyre', 'tyre', m, 'base')
        add('b6808 wheel', 'b6808', T((WHEEL_X, sy * (DRV_Y + DRV_T - 7), WHEEL_Z), (1, 0, 0), (0, sy, 0)), 'base')
        add('battery', 'battery', T((-108.3, sy * 84.0, B.FLOOR1)), 'base')
        cst = T((CASTER_X, sy * CASTER_Y, 0)) @ R('z', caster[0 if sy > 0 else 1])
        add('caster_fork', 'caster_fork', cst, 'base')
        w = cst @ T((-CASTER_TRAIL, 0, CASTER_D / 2))
        add('caster_wheel', 'caster_wheel', w, 'base'); add('caster_tyre', 'caster_tyre', w, 'base')
        if hardware:
            add('m8x50', 'm8x50', cst @ T((0, 0, 67.8)), 'base')
            for z in (Z_FLANGE1, Z_FLANGE1 + 23):
                add('b608', 'b608', T((CASTER_X, sy * CASTER_Y, z)), 'base')
            add('caster_spacer', 'caster_spacer', T((CASTER_X, sy * CASTER_Y, Z_FLANGE1 + 7)), 'base')
            add('m8nut', 'm8nut', T((CASTER_X, sy * CASTER_Y, Z_FLANGE1 + 31.6)), 'base')
            for yy in (-8.0, 3.0):
                add('b625', 'b625', w @ T((0, yy, 0), (1, 0, 0), (0, 1, 0)), 'base')
            add('caster_axle_spacer', 'caster_axle_spacer', w @ T((0, -3, 0), (1, 0, 0), (0, 1, 0)), 'base')
            add('m5x35', 'm5x35', w @ T((0, -16.1, 0), (1, 0, 0), (0, 1, 0)), 'base')
    add('pi', 'pi', T((B.PI_X0, -(BASE_W / 2 - B.WT) + B.PI_GAP, B.PI_Z0 + 56.0), (1, 0, 0), (0, 1, 0)), 'base')
    add('estop', 'estop', T((*B.ESTOP, Z_DECK)), 'base')
    add('camera front', 'camera', T((BASE_L / 2 - B.WT - 9.2, 56.0, 150.0), (0, 1, 0), (1, 0, 0)), 'base')
    add('b6814 low', 'b6814', T((0, 0, Z_FLANGE0)), 'base'); add('b6814 up', 'b6814', T((0, 0, Z_WALL1)), 'base')
    # ---------------------------------------------------------------- rotating column
    Y = R('z', yaw)
    yp = 360.0 / Z_YAWP
    ph = 225.0 + yp / 2 - 4 * yaw
    add('yaw_pinion', 'yaw_pinion', T((mx, my, 0)) @ R('z', ph), 'yawpinion')
    add('turntable', 'turntable', Y, 'yaw'); add('yaw_gear', 'yaw_gear', Y, 'yaw'); add('spindle_spacer', 'spindle_spacer', Y, 'yaw')
    add('top_bridge', 'top_bridge', Y, 'yaw')
    cb = Y @ T((27.0, 20.0, H_TOTAL), (0, 1, 0), (1, 0, 0))
    add('camera_bracket top', 'camera_bracket', cb, 'yaw'); add('camera top', 'camera', cb @ T((0, A.CAM_H, 4)), 'yaw')
    if hardware:
        for k in range(4):
            x, y = polar(30.0, 90 * k)
            add('rod_spindle', 'rod_spindle', Y @ T((x, y, 52.5)), 'yaw')
            add('m5nut', 'm5nut', Y @ T((x, y, 54.0)), 'yaw'); add('m5nut', 'm5nut', Y @ T((x, y, Z_TT1 - 5.5)), 'yaw')
    masts = {}
    for name, H in (('2', I), ('1', R('z', 180))):                     # front mast, rear mast
        base = Y @ H @ T((DX / 2, DY, 0), (-1, 0, 0), (0, 0, -1))      # module frame: n -> -x, w -> +y, u -> down
        masts[name] = base
        top = base @ T((0, 0, -Z_MAST1))
        for k in range(N_SEG):
            add(f'beam_segment mast {name}', 'beam_segment', top @ T((0, 0, k * SEG_L)), 'yaw')
        for k in range(N_SEG + 1):
            add('joint_key', 'joint_key', top @ T((0, 0, k * SEG_L - KEY_U / 2)), 'yaw')
        add('bumper', 'bumper', base @ T((0, 0, -Z_TT1), (1, 0, 0), (0, 0, -1)), 'yaw')
        if hardware:
            for sn in (-1, 1):
                for sw in (-1, 1):
                    add('rod_mast', 'rod_mast', base @ T((sn * ROD_N, sw * ROD_W, -(Z_TT0 + 1 + ROD_MAST))), 'yaw')
                    add('m5nut', 'm5nut', base @ T((sn * ROD_N, sw * ROD_W, -(Z_TT0 + 7))), 'yaw')
                    add('m5nut', 'm5nut', base @ T((sn * ROD_N, sw * ROD_W, -(H_TOTAL - 2))), 'yaw')

    def carriage(g, f, uc, kind, driven=True):
        """f: module frame placed at the carriage centre, uc: position along the beam (for the gear phase)."""
        pa = T((0, PL_IN, 0), (1, 0, 0), (0, 1, 0)); pb = T((0, -PL_IN, 0), (1, 0, 0), (0, -1, 0))
        add(f'plate_a {g}', 'plate_a', f @ pa, g)
        add(f'plate_b {g}', 'plate_b_mast' if kind == 'mast' else 'plate_b_arm', f @ pb, g)
        for su in (-1, 1):
            for sn in (-1, 1):
                for sw in (-1, 1):
                    add('b625', 'b625', f @ T((sn * AX_N, sw * ROLL_W - 2.5, su * AX_U), (1, 0, 0), (0, 1, 0)), g)
                    y0 = ROLL_W + 2.5 if sw > 0 else -PL_IN
                    add('roller_ring', 'roller_ring', f @ T((sn * AX_N, y0, su * AX_U), (1, 0, 0), (0, 1, 0)), g)
                add('roller_tube', 'roller_tube', f @ T((sn * AX_N, -A.AX_TUBE / 2, su * AX_U), (1, 0, 0), (0, 1, 0)), g)
                if hardware:
                    add('m5x60', 'm5x60', f @ T((sn * AX_N, PL_OUT - 1.0, su * AX_U), (1, 0, 0), (0, -1, 0)), g)
                    add('m5nut', 'm5nut', f @ T((sn * AX_N, -PL_OUT + 4.1, su * AX_U), (1, 0, 0), (0, -1, 0)), g)
            for sw in (-1, 1):
                add('b625', 'b625', f @ T((-2.5, sw * SIDE_W, su * SIDE_U), (0, 1, 0), (1, 0, 0)), g)
                if hardware:
                    add('m5x20', 'm5x20', f @ T((-10, sw * SIDE_W, su * SIDE_U), (0, 1, 0), (1, 0, 0)), g)
        if driven:
            d = (-uc) % PITCH
            ph = -math.degrees(d / RP)
            hub = f @ T((PIN_N, PL_OUT, 0), (1, 0, 0), (0, -1, 0)) @ R('z', ph)
            add('pinion_hub', 'pinion_hub', hub, g); add(f'pinion {g}', 'pinion', hub @ T((0, 0, A.HUB_SH)), g)
            add('pinion_spacer', 'pinion_spacer', hub @ T((0, 0, A.HUB_SH + A.PIN_W)), g)
            add(f'motor {g}', 'motor', f @ T((PIN_N, PL_OUT, 0), (1 if kind == 'mast' else -1, 0, 0), (0, 1, 0)), g)      # plugs: outwards at the masts, up at the arm
            add('motor_disc', 'motor_disc', hub @ T((0, 0, -0.01), (1, 0, 0), (0, 0, -1)) @ R('z', 60), g)
            add('b625', 'b625', f @ T((PIN_N, -PL_IN, 0), (1, 0, 0), (0, -1, 0)), g)
            if hardware:
                add('m5x50', 'm5x50', f @ T((PIN_N, -PL_IN - 5, 0), (1, 0, 0), (0, 1, 0)), g)

    c2, c1 = masts['2'] @ T((0, 0, -z2)), masts['1'] @ T((0, 0, -z1))
    carriage('Z2', c2, Z_MAST1 - z2, 'mast'); carriage('Z1', c1, Z_MAST1 - z1, 'mast')
    for f, g in ((c2, 'Z2'), (c1, 'Z1')):
        for w in (PV_OUT - 17.0, PV_OUT - 7.0):
            add('b6808 pivot', 'b6808', f @ T((0, -w, 0), (1, 0, 0), (0, -1, 0)), g)
    # ---------------------------------------------------------------- arm
    th = math.degrees(math.atan2(z2 - z1, DX))
    tilt = R('y', -th)
    a2 = Y @ T((DX / 2, 0, z2)) @ tilt; a1 = Y @ T((-DX / 2, 0, z1)) @ tilt
    mf = T((0, 0, 0), (0, 0, -1), (-1, 0, 0)); mr = T((0, 0, 0), (0, 0, -1), (1, 0, 0))
    # the arm motor sits on the rear arm carriage: its cable then stays on the left side, next to the front mast motor and the arm tail
    carriage('Xf', a2 @ mf, 0, 'arm', driven=False); carriage('Xr', a1 @ mr, ARM_L - s - DX / math.cos(math.radians(th)), 'arm')
    for f, g in ((a2 @ mf, 'Xf'), (a1 @ mr, 'Xr')):
        add('pivot_cap', 'pivot_cap', f @ T((0, -(DY - PV_OUT + 17.0), 0), (1, 0, 0), (0, -1, 0)), g)
        add('pivot_spacer', 'pivot_spacer', f @ T((0, -(DY - PV_OUT + 7.1), 0), (1, 0, 0), (0, -1, 0)), g)
    arm = a2 @ T((s, 0, 0))                                            # arm end
    bm = arm @ mf
    u = 0.0
    for teeth in ARM_SEG_T:
        add('beam_segment arm', 'beam_segment' if teeth == SEG_T else 'beam_segment_short', bm @ T((0, 0, u)), 'arm')
        u += teeth * PITCH
        add('joint_key', 'joint_key', bm @ T((0, 0, u - KEY_U / 2)), 'arm')
    tail = bm @ T((0, 0, ARM_L))
    add('arm_tail', 'arm_tail', tail, 'arm')
    add('motor gripper', 'motor', tail @ T((0, 0, A.TAIL_H)) @ R('z', 180), 'arm')
    add('motor_disc', 'motor_disc', tail @ T((0, 0, A.TAIL_H + .01)) @ R('z', 60), 'arm')
    add('shaft_hub', 'shaft_hub', tail @ T((0, 0, A.TAIL_H), (1, 0, 0), (0, 0, -1)), 'arm')
    gr = arm @ T((0, 0, 0), (0, 0, 1), (1, 0, 0))                      # gripper frame: x up, y to the right, z forward
    if hardware:
        add('shaft_m6', 'shaft_m6', gr @ T((0, 0, GX_END - SHAFT_L)), 'arm')
        for sn, sw in ((1, 1), (-1, -1)):
            add('rod_arm', 'rod_arm', bm @ T((sn * ROD_N, sw * ROD_W, -A.GX_BASE - 5.5)), 'arm')
            add('m5nut', 'm5nut', bm @ T((sn * ROD_N, sw * ROD_W, -A.GX_BASE - 5)), 'arm')
            add('m5nut', 'm5nut', bm @ T((sn * ROD_N, sw * ROD_W, ARM_L + A.TAIL_B - 4.4)) @ R('z', 30), 'arm')
        add('m6nut', 'm6nut', gr @ T((0, 0, A.GX_BAR + 0.45)), 'arm'); add('m6nut', 'm6nut', gr @ T((0, 0, A.GX_BAR + 0.4 + A.GP_W + .02)), 'arm')
        add('m6nut', 'm6nut', tail @ T((0, 0, A.TAIL_H - 5.6)), 'arm'); add('m6nut', 'm6nut', tail @ T((0, 0, A.TAIL_H - 14 - 5.2)), 'arm')
    add('joint_key_short', 'joint_key_short', gr @ T((0, 0, -KEY_U / 2)), 'arm')
    add('gripper_body', 'gripper_body', gr, 'arm')
    add('gripper_cover', 'gripper_cover', gr @ T((0, 0, A.GX_COV)), 'arm')
    add('b626', 'b626', gr @ T((0, 0, A.GX_BASE - 6)), 'arm'); add('b626', 'b626', gr @ T((0, 0, A.GX_COV)), 'arm')
    op = grip * A.G_OPEN
    add('gripper_pinion', 'gripper_pinion', gr @ T((0, 0, A.GX_BAR + 0.4 + A.GP_W)) @ R('z', math.degrees(op / A.G_RP)) @ R('x', 180), 'arm')
    for h, g in ((0, 'fingerR'), (180, 'fingerL')):                     # right and left finger
        f = gr @ R('z', h) @ T((0, op, 0))
        add('gripper_bar', 'gripper_bar', f @ T((0, 0, A.GX_BAR)), g)
        add('finger', 'finger', f @ T((0, 0, A.FINGER_X0)), g); add('finger_pad', 'finger_pad', f @ T((0, 0, A.FINGER_X0)), g)
    cb = gr @ T((A.G_HH, 0, -5.0), (0, -1, 0), (0, 0, 1))
    add('camera_bracket grip', 'camera_bracket', cb, 'arm'); add('camera grip', 'camera', cb @ T((0, A.CAM_H, 4)), 'arm')
    return out


GX_END = 36.5


def save_step(path, **kw):
    """Writes the whole robot, printed and bought parts, as one coloured STEP assembly."""
    import cadquery as cq
    from OCP.gp import gp_Trsf
    a = cq.Assembly(name='Rack robot')
    for i, (name, key, m, group) in enumerate(pose(**kw)):
        t = gp_Trsf(); t.SetValues(*[float(m[r, c]) for r in range(3) for c in range(4)])
        a.add(shape(key), name=f'{key} {i}', loc=cq.Location(t), color=cq.Color(*PARTS[key][1]))
    a.export(path)


if __name__ == '__main__':
    import os, sys
    save_step(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'step', 'robot_assembly.step'), z1=600, z2=600, s=300, grip=0.5)
