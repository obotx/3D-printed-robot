"""Weights, tipping margin, motor holding torque and flex, using the CAD geometry."""
import sys, os, math, json, itertools
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'cad'))
import numpy as np
from params import *
import assembly as AS, build as BU
G = 9.81
BOUGHT = {'motor': .242, 'motor_disc': 0, 'b625': .005, 'b626': .008, 'b608': .012, 'b6808': .033, 'b6814': .14, 'm5x60': .012, 'm5x20': .003, 'm5x50': .010,
          'm8x50': .030, 'm5x35': .008, 'm5nut': .0022, 'm6nut': .0025, 'm8nut': .0055, 'rod_mast': .796 * .124, 'rod_arm': .556 * .124, 'rod_spindle': .17 * .124,
          'shaft_m6': .598 * .177, 'battery': .94, 'pi': .085, 'estop': .06, 'camera': .02}
EXTRA = {'base': (.45, (60, 60, 110)), 'yaw': (.15, (0, 0, 500)), 'arm': (.04, None)}          # converter, relay, fuse, wiring
_m = {}
def mc(k):
    if k not in _m:
        s = AS.shape(k); c = s.Center().toTuple()
        _m[k] = (BU.mass(k, s) / 1000 if AS.PARTS[k][2] else BOUGHT[k], np.array([*c, 1.0]))
    return _m[k]
def bodies(**kw):
    g = {}
    for n, k, T, grp in AS.pose(**kw):
        m, c = mc(k); p = (T @ c)[:3]; M, S = g.get(grp, (0., np.zeros(3))); g[grp] = (M + m, S + m * p)
    for grp, (m, p) in EXTRA.items():
        if p is not None: M, S = g[grp]; g[grp] = (M + m, S + m * np.array(p, float))
        else: M, S = g[grp]; g[grp] = (M + m, S + m * S / M)
    return {k: (M, S / M) for k, (M, S) in g.items()}
def tcp(yaw, z1, z2, s):
    th = math.atan2(z2 - z1, DX); L = s + TCP_OFF; r = DX / 2 + L * math.cos(th); z = z2 + L * math.sin(th)
    return np.array([r * math.cos(math.radians(yaw)), r * math.sin(math.radians(yaw)), z]), r
def support(ca, cb):
    c = lambda sy, a: (CASTER_X - CASTER_TRAIL * math.cos(math.radians(a)), sy * CASTER_Y - CASTER_TRAIL * math.sin(math.radians(a)))
    return [(WHEEL_X, WHEEL_Y), (WHEEL_X, -WHEEL_Y), c(-1, cb), c(1, ca)]
def margin(poly, p):
    """Smallest distance from p to the edges (positive inside)."""
    d = []
    for i in range(4):
        a, b = np.array(poly[i]), np.array(poly[(i + 1) % 4]); e = b - a; n = np.array([-e[1], e[0]]) / np.hypot(*e); d.append(float(np.dot(p - a, n)))
    return min(d), int(np.argmin(d))
def tip(yaw, z, s, payload):
    """Worst safety factor against tipping over every caster position: restoring moment / overturning moment."""
    B = bodies(yaw=yaw, z1=z, z2=z, s=s, grip=.3); t, r = tcp(yaw, z, z, s)
    items = [(M, c[:2]) for M, c in B.values()] + [(payload, t[:2])]
    best = 99
    for ca in range(0, 360, 30):
        for cb in range(0, 360, 30):
            P = support(ca, cb)
            for i in range(4):
                a, b = np.array(P[i]), np.array(P[(i + 1) % 4]); e = b - a; n = np.array([-e[1], e[0]]) / np.hypot(*e)
                v = [(m, float(np.dot(p - a, n))) for m, p in items]
                pos = sum(m * x for m, x in v if x > 0); neg = -sum(m * x for m, x in v if x < 0)
                if neg > 1: best = min(best, pos / neg)
    return best
def arm_forces(z1, z2, s, payload):
    """Vertical force each mast pinion has to hold (N) and the arm pinion force."""
    B = bodies(yaw=0, z1=z1, z2=z2, s=s, grip=.3); t, r = tcp(0, z1, z2, s); th = math.atan2(z2 - z1, DX)
    it = [B['arm'], B['fingerR'], B['fingerL'], (payload, t)]
    W = sum(m for m, _ in it) * G; M = sum(m * G * (c[0] - DX / 2) for m, c in it)        # about the front pivot
    N1 = -M / (DX / math.cos(th)); Fx = W * math.sin(th); N2 = W * math.cos(th) - N1
    V1, V2 = N1 * math.cos(th) + Fx * math.sin(th), N2 * math.cos(th)                    # the arm motor on the rear carriage takes the force along the arm
    F1 = V1 + (B['Z1'][0] + B['Xr'][0]) * G; F2 = V2 + (B['Z2'][0] + B['Xf'][0]) * G
    return dict(F1=F1, F2=F2, T1=F1 * RP / 1e3, T2=F2 * RP / 1e3, Tx=Fx * RP / 1e3, V1=V1, V2=V2, W=W, armkg=W / G - payload)
if __name__ == '__main__':
    B = bodies(); tot = sum(M for M, _ in B.values())
    print('mass kg', {k: round(v[0], 2) for k, v in B.items()}, 'total', round(tot, 2))
    sm = lambda R: R - DX / 2 - TCP_OFF
    print('\nholding torque, level arm (rated standing still 1.1 N m with heat sink)')
    for pl, RR in ((0, (207, 270, 330, 400, 490)), (.2, (207, 330, 490)), (.5, (207, 270, 330, 400, 490))):
        for R in RR:
            f = arm_forces(600, 600, sm(R), pl); print(f'  payload {pl:.1f} kg reach {R}: Z1 {f["F1"]:6.1f} N {f["T1"]:5.2f} N m | Z2 {f["F2"]:6.1f} N {f["T2"]:5.2f} N m')
    for th in (-45, -30, 30, 45):
        d = DX * math.tan(math.radians(th)) / 2; s = 250; f = arm_forces(600 - d, 600 + d, s, .5); print(f'  tilt {th}: Z1 {f["T1"]:.2f} Z2 {f["T2"]:.2f} X {f["Tx"]:.2f} N m, reach {tcp(0,600-d,600+d,s)[1]:.0f}')
    print('\ntipping safety factor, level ground, worst caster position')
    for pl, R in ((0, 207), (.5, 490)):
        print(f'  payload {pl:.1f} kg reach {R}, by column angle:', {y: round(float(tip(y, 600, sm(R), pl)), 2) for y in (0, 45, 90, 135, 160)})
    c = sum(M * c for M, c in B.values()) / tot; print('centre of mass', c.round(0))
