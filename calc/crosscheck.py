"""Random poses that the control software allows are checked against the CAD model: there must be no contact,
except floor, which is checked by height. Poses near the limits are sampled on purpose."""
import sys, os, random, time
H = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(H, '..', 'cad'), os.path.join(H, '..', 'software')]
from collide import *
from rackbot import kinematics as K, config as C
random.seed(int(sys.argv[2]) if len(sys.argv) > 2 else 7)
N, budget = int(sys.argv[1]) if len(sys.argv) > 1 else 200, 1500
t0, n, bad, lowest = time.time(), 0, 0, 1e9
def edge():
    """Push a random pose towards a random limit until the software refuses, keep the last allowed pose."""
    while True:
        p = K.Pose(random.uniform(140, 1150), random.uniform(160, 490), random.uniform(-45, 45), random.uniform(-160, 160), random.choice([0, 30, random.uniform(0, 30)]))
        if K.problem(p) is None: break
    if random.random() < .75:
        k = random.choice(['height', 'height', 'reach', 'tilt']); d = random.choice([-1, 1]) * {'height': 2., 'reach': 2., 'tilt': .5}[k]
        for _ in range(600):
            q = K.Pose(**{**vars(p), k: getattr(p, k) + d})
            if K.problem(q): break
            p = q
    return p
while n < N and time.time() - t0 < budget:
    p = edge(); j = K.to_joints(p); n += 1
    inst = pose(yaw=p.yaw, z1=j['z1'], z2=j['z2'], s=K.extension(p), grip=p.grip / 30, hardware=False)
    r = [x for x in check(inst, 1.0, only_groups=True) if not (x[3] in ('yaw', 'yawpinion') and x[4] in ('base', 'yaw', 'yawpinion')) and not (x[4] in ('yaw', 'yawpinion') and x[3] in ('base', 'yawpinion'))]
    P = [(g, k) for _, k, _, g in inst]; lo = min(man(k).transform(T4[:3, :4]).bounding_box()[2] for _, k, T4, g in inst if g not in ('base', 'yaw', 'yawpinion')); lowest = min(lowest, lo)
    if r or lo < 0: bad += 1; print({k: round(v, 1) for k, v in vars(p).items()}, {k: round(v) for k, v in j.items()}, [(round(x[0], 1), x[1], x[2], x[5]) for x in r[:3]], 'lowest', round(lo, 1), flush=True)
print(f'{n} allowed poses checked, {bad} with contact, lowest moving part {lowest:.0f} mm above the floor, {time.time() - t0:.0f} s')
