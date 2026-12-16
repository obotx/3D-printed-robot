"""Collision check: exact boolean overlap volume between all neighbouring parts."""
import sys, time, math, itertools
import numpy as np, manifold3d as m3
from assembly import *
_M, _BB = {}, {}
def man(key, tol=0.02, ang=0.12):
    if key not in _M:
        v, t = shape(key).tessellate(tol, ang)
        V = np.array([p.toTuple() for p in v], np.float64); F = np.array(t, np.uint64)
        # weld vertices so the mesh is closed
        q, inv = np.unique(np.round(V, 5), axis=0, return_inverse=True); F = inv.reshape(-1)[F.astype(np.int64)]
        F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
        me = m3.Mesh64(q, F.astype(np.uint64)); me.merge(); M_ = m3.Manifold(me)
        if M_.status() != m3.Error.NoError or M_.volume() < 1: raise RuntimeError((key, M_.status(), M_.volume()))
        vol = shape(key).Volume()
        if abs(M_.volume() - vol) / vol > 0.01: print('  volume differs', key, M_.volume(), vol)
        _M[key] = M_; _BB[key] = (q.min(0), q.max(0))
    return _M[key]
def placed(inst):
    r = []
    for n, k, T4, g in inst:
        M_ = man(k).transform(T4[:3, :4]); bb = M_.bounding_box(); r.append((n, k, g, M_, np.array(bb[:3]), np.array(bb[3:])))
    return r
def check(inst, thr=1.0, only_groups=None, skip=frozenset()):
    P = placed(inst); lo = np.array([p[4] for p in P]); hi = np.array([p[5] for p in P]); res = []
    for i in range(len(P)):
        j = np.nonzero(np.all((lo[i] < hi[i + 1:]) & (lo[i + 1:] < hi[i]), axis=1))[0] + i + 1
        for b in j:
            if only_groups and P[i][2] == P[b][2]: continue
            if (P[i][1], P[b][1]) in skip or (P[b][1], P[i][1]) in skip: continue
            o = P[i][3] ^ P[b][3]
            if o.is_empty(): continue
            vol = o.volume()
            if vol > thr: bb = o.bounding_box(); res.append((vol, P[i][0], P[b][0], P[i][2], P[b][2], [round((bb[a] + bb[a + 3]) / 2, 1) for a in range(3)], [round(bb[a + 3] - bb[a], 2) for a in range(3)]))
    return sorted(res, key=lambda r: -r[0])
if __name__ == '__main__':
    t = time.time(); r = check(pose(0, 500, 500, 300, 0.4), 0.5)
    print(len(r), 'overlaps', round(time.time() - t, 1), 's')
    for x in r: print('%8.1f  %-28s %-28s %s %s at %s size %s' % x)
