"""Builds every printed part, puts it on the print bed and writes the folders stl and step and the print list.

  python build.py [output folder]      (without a folder: the folder above this one)"""
import sys, os, csv, math
import numpy as np
import cadquery as cq
from params import *
from kit import V
import assembly as AS
import parts_base as B

FLIP = lambda s: s.rotate(V(0, 0, 0), V(1, 0, 0), 180)
YUP = lambda s: s.rotate(V(0, 0, 0), V(1, 0, 0), 90)       # +y -> +z
YDN = lambda s: s.rotate(V(0, 0, 0), V(1, 0, 0), -90)      # +y -> -z (the +y face lies on the bed)
PRINT = {'beam_segment': YUP, 'beam_segment_short': YUP, 'gripper_cover': FLIP, 'finger_pad': YDN, 'turntable': FLIP, 'lid_front_left': FLIP, 'lid_front_right': FLIP,
         'lid_rear_left': FLIP, 'lid_rear_right': FLIP, 'drive_bracket_left': YDN, 'drive_bracket_right': YUP, 'wheel': YDN, 'tyre': YDN,
         'caster_fork': FLIP, 'caster_wheel': YDN, 'caster_tyre': YDN, 'top_bridge': FLIP}
TPU = {'tyre', 'caster_tyre', 'finger_pad', 'bumper'}
# walls, infill %: structural parts get more
STRONG = {'beam_segment': (4, 20), 'beam_segment_short': (3, 12), 'plate_a': (5, 40), 'plate_b_mast': (5, 40), 'plate_b_arm': (5, 40), 'pinion': (6, 100), 'pinion_hub': (6, 100),
          'shaft_hub': (6, 100), 'gripper_pinion': (6, 100), 'gripper_bar': (5, 100), 'turntable': (5, 30), 'yaw_gear': (5, 40), 'yaw_pinion': (5, 100),
          'core': (4, 20), 'top_bridge': (4, 20), 'drive_bracket_left': (5, 40), 'drive_bracket_right': (5, 40), 'wheel': (5, 40), 'caster_fork': (5, 50),
          'arm_tail': (5, 40), 'gripper_body': (4, 40), 'finger': (5, 60), 'joint_key': (4, 60), 'spindle_spacer': (4, 100), 'bumper': (2, 15), 'tyre': (3, 20), 'caster_tyre': (3, 20)}
for k in AS.PARTS:
    if k.startswith('base_') : STRONG[k] = (4, 20)
    if k.startswith('lid_'): STRONG[k] = (3, 12)
DEFAULT = (4, 30)
LINE, RHO = 0.45, {'PETG': 1.27e-3, 'TPU': 1.21e-3}


def on_bed(key, s=None):
    s = s if s is not None else AS.shape(key)
    s = PRINT.get(key, lambda q: q)(s)
    bb = s.BoundingBox()
    return s.translate(V(-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))


def mass(key, s):
    """Printed mass from surface, wall thickness and infill (top and bottom skins count as 1.2 mm)."""
    w, inf = STRONG.get(key, DEFAULT)
    t = max(w * LINE, 1.2)
    vol, area = s.Volume(), s.Area()
    shell = min(vol, area * t * 0.92)
    return (shell + (vol - shell) * inf / 100) * RHO['TPU' if key in TPU else 'PETG']


def counts():
    c = {}
    for n, k, m, g in AS.pose():
        if AS.PARTS[k][2]: c[k] = c.get(k, 0) + 1
    return c


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
    os.makedirs(out + '/stl', exist_ok=True); os.makedirs(out + '/step', exist_ok=True)
    rows, c = [], counts()
    extra = {'fit_test': (B.fit_test, 1), 'fit_test_ring': (B.fit_test_ring, 1),
             'roller_ring_thin': (lambda: AS.A.roller_ring(-.2), 8), 'roller_ring_thick': (lambda: AS.A.roller_ring(.2), 8)}
    for k in list(c) + list(extra):
        s = on_bed(k) if k in c else on_bed(k, extra[k][0]())
        n = c.get(k) or extra[k][1]
        assert s.isValid() and len(s.Solids()) == 1, k
        cq.exporters.export(cq.Workplane(obj=s), f'{out}/stl/{k}.stl', tolerance=0.03, angularTolerance=0.12)
        cq.exporters.export(cq.Workplane(obj=s), f'{out}/step/{k}.step')
        bb = s.BoundingBox()
        w, inf = STRONG.get(k, DEFAULT)
        rows.append(dict(part=k, qty=n, x=round(bb.xlen, 1), y=round(bb.ylen, 1), z=round(bb.zlen, 1), vol_cm3=round(s.Volume() / 1000, 1),
                         area_cm2=round(s.Area() / 100, 1), mass_g=round(mass(k, s), 1), walls=w, infill=inf, material='TPU' if k in TPU else 'PETG'))
    with open(out + '/print-list.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f); w.writerow(['File', 'Pieces', 'Material', 'Length mm', 'Width mm', 'Height mm', 'Walls', 'Infill %', 'Weight each g'])
        for r in rows: w.writerow([r['part'] + '.stl', r['qty'], r['material'], r['x'], r['y'], r['z'], r['walls'], r['infill'], r['mass_g']])
    tot = sum(r['mass_g'] * r['qty'] for r in rows)
    for r in rows: print('%-20s x%-3d %5.0f x%4.0f x%4.0f mm  %7.1f g  %s' % (r['part'], r['qty'], r['x'], r['y'], r['z'], r['mass_g'], r['material']))
    print('pieces', sum(r['qty'] for r in rows), 'different', len(rows), 'total kg', round(tot / 1000, 2))
