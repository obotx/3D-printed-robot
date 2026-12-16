"""Involute gear and rack outlines (ISO 53 proportions: addendum 1.0 m, dedendum 1.25 m, 20 degrees).

The gear outline is generated the way a gear is hobbed: a rack-shaped cutter is rolled around the blank
and removed. That gives exact meshing flanks, the correct root fillet and the small undercut of a
16-tooth pinion without any special cases.
"""
import math
import functools
import numpy as np
from shapely.geometry import Polygon, Point
from shapely.ops import unary_union
from shapely import affinity
from params import M, PA, PITCH


def _cutter(half_teeth, backlash):
    """Rack cutter (material that is removed), pitch line on y = 0, gear centre on the -y side."""
    ta = math.tan(math.radians(PA))
    add_c, ded_c = 1.25 * M, 1.6 * M          # cutter reaches 1.25 m into the gear
    half = PITCH / 4 + backlash / 2           # half width of the cutter tooth on the pitch line
    polys = []
    for k in range(-half_teeth, half_teeth + 1):
        c = k * PITCH
        tip, base = half - add_c * ta, half + ded_c * ta
        t = Polygon([(c - base, ded_c), (c - tip, -add_c), (c + tip, -add_c), (c + base, ded_c)])
        polys.append(t.buffer(-0.25, join_style=1).buffer(0.25, join_style=1))   # rounded cutter tip
    return unary_union(polys)


@functools.lru_cache(maxsize=None)
def gear_outline(z, backlash=0.08, tol=0.006):
    """Outline of an external gear as a list of (x, y); a tooth is centred on the +x axis."""
    rp = M * z / 2
    ra = rp + M
    cutter = _cutter(3, backlash)
    # one tooth space is enough: cut the space between two teeth, then repeat it z times
    span = math.acos(min(1.0, (rp - 1.25 * M) / ra)) + 2.2 * math.pi / z
    cuts = []
    n = 160
    for i in range(n + 1):
        a = -span + 2 * span * i / n          # roll angle
        # the cutter space centre sits on the x axis at a = 0
        c = affinity.translate(cutter, xoff=rp * a, yoff=rp)
        c = affinity.rotate(c, math.degrees(a) - 90.0, origin=(0, 0))
        cuts.append(c)
    space = unary_union(cuts)
    wedge = Polygon([(0, 0)] + [(1.4 * ra * math.cos(t), 1.4 * ra * math.sin(t))
                                for t in np.linspace(-math.pi / z, math.pi / z, 9)])
    space = space.intersection(wedge)
    blank = Point(0, 0).buffer(ra, quad_segs=max(48, 8 * z // 4))
    spaces = [affinity.rotate(space, 360.0 * (k + 0.5) / z, origin=(0, 0)) for k in range(z)]
    g = blank.difference(unary_union(spaces).buffer(1e-6))
    if g.geom_type != 'Polygon':
        g = max(g.geoms, key=lambda p: p.area)
    g = g.simplify(tol)
    return [tuple(p) for p in list(g.exterior.coords)[:-1]]


def rack_outline(teeth, root, backlash=0.08, tip_round=True):
    """Toothed strip as (n, u) points: n is the height, u runs along the rack from 0 to teeth * PITCH.
    The strip starts and ends in the middle of a tooth space, so segments join without a step."""
    ta = math.tan(math.radians(PA))
    ded, add = 1.25 * M, 1.0 * M
    half = PITCH / 4 - backlash / 2
    pts = [(root - 1.0, 0.0), (root, 0.0)]
    for k in range(teeth):
        c = (k + 0.5) * PITCH
        b, t = half + ded * ta, half - add * ta
        tip = root + ded + add
        pts += [(root, c - b)]
        if tip_round:
            r = 0.2
            pts += [(tip - r, c - t - r * ta), (tip, c - t + r * 0.7), (tip, c + t - r * 0.7), (tip - r, c + t + r * ta)]
        else:
            pts += [(tip, c - t), (tip, c + t)]
        pts += [(root, c + b)]
    pts += [(root, teeth * PITCH), (root - 1.0, teeth * PITCH)]
    return pts
