"""Checks every STL: closed mesh, fits the bed, no area that starts in mid-air, and lists the widest bridges and overhangs."""
import sys, glob, os, json, numpy as np, trimesh
from shapely.ops import unary_union
from shapely.geometry import Polygon
import shapely
d = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'stl')
LH = 0.4
def polys(m, z):
    s = m.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
    if s is None: return Polygon()
    p, T = s.to_2D(to_2D=np.array([[1,0,0,0],[0,1,0,0],[0,0,1,-z],[0,0,0,1.]]))
    return unary_union([q.buffer(0) for q in p.polygons_full]) if len(p.polygons_full) else Polygon()
bad = 0
for f in sorted(glob.glob(d + '/*.stl')):
    m = trimesh.load(f); n = os.path.basename(f)[:-4]
    ext = m.extents; ok = m.is_watertight and m.is_winding_consistent and m.volume > 0
    fit = min(ext[0], ext[1]) <= 210 and max(ext[0], ext[1]) <= 210 and ext[2] <= 210
    zs = np.arange(0.05, ext[2], LH); prev = None; worst = []; first = None; air = 0
    for z in zs:
        p = polys(m, z)
        if prev is None: first = p.area
        else:
            air += sum(not g.intersects(prev.buffer(0.05)) for g in getattr(p, 'geoms', [p]) if not g.is_empty)
            u = p.difference(prev.buffer(0.62))
            for g in getattr(u, 'geoms', [u]):
                if g.is_empty or g.area < 4: continue
                # span = twice the largest distance from the supporting material inside this area
                r = shapely.maximum_inscribed_circle(g, tolerance=0.2).length
                touch = g.buffer(0.3).intersection(prev.buffer(0.62)).area
                hang = g.hausdorff_distance(prev.intersection(g.buffer(60))) if not prev.is_empty else 99
                kind = 'bridge' if len(getattr(g.buffer(.4).intersection(prev.buffer(.62)), 'geoms', [1])) > 1 or r * 2 < 12 else 'check'
                worst.append((round(2 * r + 1.2, 1), round(float(z), 1), round(g.area, 0), kind, round(g.centroid.x, 0), round(g.centroid.y, 0)))
        prev = p
    worst.sort(reverse=True)
    flag = '' if ok and fit and not air else '  <<<<<'
    bad += bool(flag)
    print('%-20s closed=%s fits210=%s starts in mid-air=%d bed area %5.0f mm2  widest open spans: %s%s' % (n, ok, fit, air, first or 0, [(w[0], w[1], int(w[2]), w[3]) for w in worst[:4] if w[0] > 4], flag))
print('problems:', bad)
