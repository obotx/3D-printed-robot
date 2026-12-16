"""Simulated robot. It answers the same CAN frames as the real motors, so the whole program can be tried without hardware."""
import math
import struct
import time
from . import robstride as rs
from .config import *

G = 9.81
# masses from the CAD model (kg) and their distance from the arm end towards the tail (mm)
M_ARM, C_ARM = 1.25, 308.0
M_FING, C_FING = 0.07, -50.0
M_REAR, M_FRONT = 1.21, 0.94          # carriages riding on the rear (with the arm motor) and on the front mast


class RealClock:
    sleep = staticmethod(time.sleep)
    time = staticmethod(time.monotonic)


class FakeClock:
    """Runs as fast as the computer allows; used by the tests."""
    def __init__(self):
        self.t = 0.0

    def time(self):
        return self.t

    def sleep(self, dt):
        self.t += max(0.0, dt)


class _Motor:
    def __init__(self, name):
        self.name, self.pos, self.vel, self.tq = name, 0.0, 0.0, 0.0
        self.zero = 0.0
        self.on, self.mode = False, 0
        self.p = {'run_mode': 0, 'spd_ref': 0.0, 'limit_torque': 6.0, 'loc_ref': 0.0, 'limit_spd': 10.0, 'limit_cur': 11.0,
                  'can_timeout': 0, 'vbus': 25.9, 'acc_rad': 20.0}
        self.last = 0.0
        self.temp = 27.0


class SimBus:
    """payload: mass held by the gripper in kg. Axis start positions are where the robot rests without power."""
    DT = 0.001

    def __init__(self, clock=None, payload=0.0, z1=Z_STOP, z2=Z_STOP, x=180.0, yaw=0.0, grip=12.0):
        self.clock = clock or RealClock()
        self.payload, self.power = payload, True
        self.m = {cfg['id']: _Motor(n) for n, cfg in MOTORS.items()}
        self.by = {m.name: m for m in self.m.values()}
        start = dict(z1=z1, z2=z2, x=x, yaw=yaw, grip=grip, wheel_l=0.0, wheel_r=0.0)
        # motor angle = sign * scale * axis position + a random mounting offset
        self.off = dict(z1=1.3, z2=-0.7, x=0.4, yaw=0.0, grip=2.2, wheel_l=0.0, wheel_r=0.0)
        for n, m in self.by.items():
            m.pos = MOTORS[n]['sign'] * SCALE[n] * start[n] + self.off[n]
            if n not in ('wheel_l', 'wheel_r'):              # after power-up the motor only knows the angle within one turn
                m.zero = 2 * math.pi * math.floor(m.pos / (2 * math.pi))
        self.q = []
        self.t = self.clock.time()
        self.heading, self.px, self.py = 0.0, 0.0, 0.0
        self.silent = set()

    # ---------------------------------------------------------------- physical axis positions
    def axis(self, n):
        return (self.by[n].pos - self.off[n]) / (MOTORS[n]['sign'] * SCALE[n])

    def _loads(self):
        """Force against a positive axis movement, in N (N mm/deg for yaw)."""
        z1, z2 = self.axis('z1'), self.axis('z2')
        t = math.atan2(z2 - z1, DX); c = math.cos(t)
        s = self.axis('x') + DX - DX / c                     # arm end from the front pivot
        items = [(M_ARM, s - C_ARM), (M_FING, s - C_FING), (self.payload, s + TCP_OFF)]
        w = sum(m for m, _ in items) * G
        mom = sum(m * G * a * c for m, a in items)
        n1 = -mom / (DX / c); fx = w * math.sin(t); n2 = w * c - n1
        return dict(z1=n1 * c + fx * math.sin(t) + M_REAR * G, z2=n2 * c + M_FRONT * G, x=fx)

    STOPS = {'z1': (Z_STOP, 918.0), 'z2': (Z_STOP, 918.0), 'x': (S_STOP, 351.0), 'yaw': (-167.0, 167.0), 'grip': (0.0, 30.5)}

    def _step(self, dt):
        loads = self._loads()
        for i, m in self.m.items():
            n, sg, sc = m.name, MOTORS[m.name]['sign'], SCALE[m.name]
            tload = sg * loads.get(n, 0.0) / (sc * 1000.0)                      # N m at the motor, against +motor
            fric = 0.05
            tm = 0.0
            if self.power and m.on:
                if m.p['can_timeout'] and self.t - m.last > m.p['can_timeout'] / 20000.0:
                    m.on = False
                if m.p['run_mode'] == rs.MODE_POSITION:
                    vd = max(-m.p['limit_spd'], min(m.p['limit_spd'], 40.0 * (m.p['loc_ref'] + m.zero - m.pos)))
                elif m.p['run_mode'] == rs.MODE_VELOCITY:
                    vd = m.p['spd_ref']
                else:
                    vd = 0.0
                lim = min(m.p['limit_torque'], rs.TQ_RANGE)
                tm = max(-lim, min(lim, 1.5 * (vd - m.vel)))
            else:
                tm = -0.12 * m.vel                                             # brake resistor on the motor supply
            ext = -tload
            if n in self.STOPS:
                lo, hi = self.STOPS[n]
                a = self.axis(n)
                if n == 'x':                                               # the stops act on the arm end, seen from the front carriage
                    a += DX - DX / math.cos(math.atan2(self.axis('z2') - self.axis('z1'), DX))
                over = a - lo if a < lo else a - hi if a > hi else 0.0
                if over:
                    ext += -sg * over * 5.0 - 0.3 * m.vel                      # bumper
            tot = tm + ext
            if abs(m.vel) < 0.02 and abs(tot) < fric:
                m.vel = 0.0
            else:
                tot -= math.copysign(min(fric, abs(tot) if abs(m.vel) < 0.02 else fric), m.vel if abs(m.vel) >= 0.02 else tot)
                m.vel += tot / 0.004 * dt
            m.pos += m.vel * dt
            m.tq = tm
        vl, vr = (self.by['wheel_l'].vel * WHEEL_R, -self.by['wheel_r'].vel * WHEEL_R)
        v, w = (vl + vr) / 2, (vr - vl) / TRACK
        ch, sh = math.cos(self.heading), math.sin(self.heading)            # px, py: place of the column axis; the robot turns about the drive axle behind it
        self.px += (v * ch + w * AXLE_X * sh) * dt; self.py += (v * sh - w * AXLE_X * ch) * dt; self.heading += w * dt

    def _advance(self):
        now = self.clock.time()
        if now - self.t > 1.0:
            self.t = now - 1.0
        while self.t < now - 1e-9:
            self._step(self.DT); self.t += self.DT

    # ---------------------------------------------------------------- CAN side
    def _feedback(self, i, host):
        m = self.m[i]
        p = m.pos - m.zero
        wrapped = (p + rs.P_RANGE) % (2 * rs.P_RANGE) - rs.P_RANGE
        arb = rs.frame_id(rs.T_FEEDBACK, i | (2 if m.on else 0) << 14, host)
        self.q.append((arb, struct.pack('>HHHH', rs.to_u16(wrapped, rs.P_RANGE), rs.to_u16(m.vel, rs.V_RANGE), rs.to_u16(m.tq, rs.TQ_RANGE), int(m.temp * 10))))

    def send(self, arb, data):
        self._advance()
        kind, d16, i = rs.split_id(arb)
        host = d16 & 0xFF
        m = self.m.get(i)
        if m is None or not self.power or i in self.silent:
            return
        m.last = self.t
        if kind == rs.T_ENABLE:
            if not m.on:
                m.p['loc_ref'] = m.pos - m.zero
            m.on = True
        elif kind == rs.T_STOP:
            m.on = False
        elif kind == rs.T_SET_ZERO:
            m.zero = m.pos
        elif kind == rs.T_WRITE:
            index, _ = struct.unpack('<HH', data[:4]); name, fmt = rs.INDEX_NAME[index]
            m.p[name], = struct.unpack('<' + fmt, data[4:4 + struct.calcsize(fmt)])
        elif kind == rs.T_READ:
            index, _ = struct.unpack('<HH', data[:4]); name, fmt = rs.INDEX_NAME[index]
            val = {'mech_pos': m.pos - m.zero, 'mech_vel': m.vel}.get(name, m.p.get(name, 0))
            self.q.append((rs.frame_id(rs.T_READ, i, host), struct.pack('<HH', index, 0) + struct.pack('<' + fmt, val).ljust(4, b'\0')))
            return
        elif kind == rs.T_GET_ID:
            self.q.append((rs.frame_id(rs.T_GET_ID, i, 0xFE), bytes([i] * 8)))
            return
        self._feedback(i, host)

    def recv(self, timeout):
        self._advance()
        if not self.q and timeout:
            self.clock.sleep(timeout); self._advance()
        return self.q.pop(0) if self.q else None

    def set_power(self, on):
        """Emergency stop: the supply is cut, motors forget their turn count and their settings."""
        self._advance()
        self.power = on
        if on:
            for m in self.m.values():
                m.on = False; m.p.update(run_mode=0, limit_torque=6.0, can_timeout=0)
                if not m.name.startswith('wheel'):
                    m.zero = 2 * math.pi * math.floor(m.pos / (2 * math.pi))

    def close(self):
        pass
