"""Writes the 3D model for the web pages: one record per part (compact triangle mesh) plus the placed parts.

  python export_model.py      reads ../print-list.csv, writes ../web/model.json; then run ../web/build.py"""
import base64
import csv
import json
import os
import sys
import numpy as np
from assembly import *
import build as BU

TOL = {'beam_segment': (.12, .5), 'beam_segment_short': (.12, .5), 'yaw_gear': (.2, .6), 'pinion': (.1, .5), 'gripper_pinion': (.1, .5), 'yaw_pinion': (.15, .5), 'tyre': (.2, .5)}


def mesh(key):
    v, t = shape(key).tessellate(*TOL.get(key, (.15, .35)))
    V_ = np.array([p.toTuple() for p in v]); F = np.array(t)
    q, inv = np.unique(np.round(V_, 3), axis=0, return_inverse=True); F = inv.reshape(-1)[F]
    F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
    lo, hi = q.min(0), q.max(0); s = float((hi - lo).max()) / 65535
    Q = np.round((q - lo) / s).astype('<u2'); I = F.astype('<u2' if len(q) < 65536 else '<u4')
    return dict(o=[round(float(x), 4) for x in lo], s=s, v=base64.b64encode(Q.tobytes()).decode(), i=base64.b64encode(I.tobytes()).decode(), w=2 if I.dtype == '<u2' else 4, n=len(F))


if __name__ == '__main__':
    top = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(top, 'web', 'model.json')
    rows = {r['File'][:-4]: r for r in csv.DictReader(open(os.path.join(top, 'print-list.csv'), encoding='utf-8'))}
    rec, total = [], 0
    H = dict(z=[600, 600], s=300)
    inst = pose(0, 600, 600, 300, 0)
    used = []
    for _, k, _, _ in inst:
        if k not in used: used.append(k)
    for k in used:
        m = mesh(k); total += m['n']
        d = dict(k=k, c=[round(c, 3) for c in PARTS[k][1]], p=PARTS[k][2], **m)
        if k in rows:
            r = rows[k]; d.update(q=int(r['Pieces']), x=float(r['Length mm']), y=float(r['Width mm']), z=float(r['Height mm']), g=float(r['Weight each g']), wl=int(r['Walls']), inf=int(r['Infill %']), mat=r['Material'])
        rec.append(d)
    # matrices are stored relative to the moving group they belong to, at the reference pose
    placed = [dict(k=k, g=g, m=[round(float(x), 5) for x in T4[:3, :4].reshape(-1)]) for _, k, T4, g in inst]
    with open(out, 'w') as f:
        f.write('[\n' + ',\n'.join(json.dumps(r, separators=(',', ':')) for r in rec + [dict(placed=placed, ref=dict(z1=600, z2=600, s=300, DX=DX, DY=DY, RP=RP, PIN_N=PIN_N))]) + '\n]\n')
    print(len(rec), 'parts', total, 'triangles', len(placed), 'placed')
