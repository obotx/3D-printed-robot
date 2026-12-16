"""Robot control: start-up, homing, smooth coordinated motion, driving, supervision."""
import json
import math
import os
import threading
import time
from . import robstride as rs
from .config import *
from .kinematics import Pose, problem, to_joints, to_pose

AXES = ('z1', 'z2', 'x', 'yaw', 'grip')
WHEELS = ('wheel_l', 'wheel_r')
VIRTUAL = ('height', 'reach', 'tilt', 'yaw', 'grip')
JOINT_MAX = {'z1': 170.0, 'z2': 170.0, 'x': 220.0, 'yaw': 60.0, 'grip': 80.0}    # mm/s, deg/s


class RobotError(RuntimeError):
    pass


class _Clock:
    sleep = staticmethod(time.sleep)
    time = staticmethod(time.monotonic)


def ramp(x, v, target, vmax, acc, dt):
    """One step of a speed-limited, acceleration-limited move. Returns new position and speed."""
    d = target - x
    want = math.copysign(min(vmax, math.sqrt(2 * acc * abs(d)) * 0.95, abs(d) / dt), d)
    v += max(-acc * dt, min(acc * dt, want - v))
    if abs(d) < 1e-3 and abs(v) < acc * dt * 1.5:
        return target, 0.0
    nx = x + v * dt
    if (target - nx) * d < 0:
        return target, 0.0
    return nx, v


class Robot:
    def __init__(self, bus, clock=None, memory='~/.rackbot_yaw.json', log=print):
        self.clock = clock or _Clock
        self.can = bus
        self.ids = {n: c['id'] for n, c in MOTORS.items()}
        self.m = rs.MotorBus(bus, self.ids.values(), HOST_ID, self.clock.time)
        self.off = {n: None for n in AXES}        # motor angle at axis position 0
        self.state, self.message = 'off', 'not started'
        self.cur, self.target = Pose(), Pose()
        self.vel = dict.fromkeys(VIRTUAL, 0.0)
        self.drive_cmd, self.drive_now, self.drive_until = (0.0, 0.0), [0.0, 0.0], 0.0
        self.memory = os.path.expanduser(memory) if memory else None
        self.lock = threading.RLock()
        self._thread = None
        self._late = dict.fromkeys(AXES, 0.0)
        self._blocked = None
        self._hold = {}                           # last target sent to each arm motor (rad)
        self.abort = False                        # set by stop() while homing
        self._turn = 0
        self.log = log

    # ================================================================= small helpers
    def st(self, n):
        return self.m.state[self.ids[n]]

    def axis(self, n):
        """Measured axis position in mm or degrees."""
        return (self.st(n).pos - self.off[n]) / (MOTORS[n]['sign'] * SCALE[n])

    def motor_ref(self, n, value):
        return self.off[n] + MOTORS[n]['sign'] * SCALE[n] * value

    def _send(self, n, ref):
        self._hold[n] = ref
        self.m.write(self.ids[n], 'loc_ref', ref)

    def _others(self, names):
        """Keeps the motors that are not being moved informed, so that their answers stay fresh."""
        for n, ref in self._hold.items():
            if n not in names:
                self.m.write(self.ids[n], 'loc_ref', ref)
        for n in WHEELS:
            self.m.write(self.ids[n], 'spd_ref', 0.0)

    def say(self, text):
        self.message = text
        self.log(text)

    def _fail(self, text):
        """Stop the wheels, hold the arm where it is."""
        if self.state != 'fault':
            self.state = 'fault'
            self.say('STOPPED: ' + text)
        self.drive_cmd = (0.0, 0.0); self.drive_now = [0.0, 0.0]
        self.target = Pose(**vars(self.cur)); self.vel = dict.fromkeys(VIRTUAL, 0.0)

    # ================================================================= start-up
    def connect(self):
        """Checks every motor, sets limits and modes, switches the motors on in place."""
        with self.lock:
            missing = []
            for n, i in self.ids.items():
                self.m.state[i].synced = False
                if self.m.read(i, 'mech_pos', self.clock.sleep) is None:
                    missing.append(n)
            if missing:
                self.state = 'off'
                raise RobotError('no answer from: ' + ', '.join(missing) + '. Is the stop button released and the CAN cable plugged in?')
            volts = self.m.read(self.ids['z2'], 'vbus', self.clock.sleep)
            if volts is not None and volts < 21.0:
                raise RobotError(f'battery too low: {volts:.1f} V')
            for n, i in self.ids.items():
                self.m.stop(i, clear_fault=True)
                self.m.write(i, 'run_mode', rs.MODE_VELOCITY if n in WHEELS else rs.MODE_POSITION)
                self.m.write(i, 'limit_torque', MOTORS[n]['torque'])
                if n in WHEELS:
                    self.m.write(i, 'can_timeout', 6000)              # wheels stop after 0.3 s without commands
                    self.m.write(i, 'acc_rad', 20.0)
                    self.m.write(i, 'spd_ref', 0.0)
                else:
                    self.m.write(i, 'can_timeout', 0)                 # arm motors keep holding if the Pi stops
                    self.m.write(i, 'limit_spd', 0.5)                 # slow until we know that they stay in place
                    self._send(n, self.st(n).pos)
                self.clock.sleep(0.005); self.m.poll()
            before = {n: self.st(n).pos for n in AXES}
            for n, i in self.ids.items():
                self.m.enable(i)
                if n in AXES:
                    self._send(n, before[n])
                self.clock.sleep(0.005); self.m.poll()
            for _ in range(10):
                self._others(())
                self.clock.sleep(0.02); self.m.poll()
            for n in AXES:
                if abs(self.st(n).pos - before[n]) > 0.2:
                    for i in self.ids.values():
                        self.m.stop(i)
                    raise RobotError(f'motor {n} moved while it was switched on; check its wiring and mode')
                self.m.write(self.ids[n], 'limit_spd', 22.0)
            self.abort = False
            self.off = dict.fromkeys(AXES)
            self.state = 'connected'
            self.say('motors on, not homed yet')

    def _creep(self, names, step_per_s, torque, max_travel, what):
        """Moves axes slowly until each one stands still against its stop. Returns the distance moved."""
        dt = 1.0 / LOOP_HZ
        ref = {n: self.st(n).pos for n in names}
        start = dict(ref)
        for n in names:
            self.m.write(self.ids[n], 'limit_torque', torque)
        still = dict.fromkeys(names, 0.0)
        done = {}
        while len(done) < len(names):
            self._check_abort()
            for n in names:
                sg = MOTORS[n]['sign'] * math.copysign(1, step_per_s)
                if n not in done:
                    ref[n] += sg * abs(step_per_s) * SCALE[n] * dt
                self._send(n, ref[n])
            self._others(names)
            self.clock.sleep(dt); self.m.poll()
            for n in names:
                if n in done:
                    continue
                s = self.st(n)
                lag = abs(ref[n] - s.pos) / SCALE[n]
                still[n] = still[n] + dt if lag > 2.5 and abs(s.vel) < 0.15 else 0.0
                if still[n] > 0.25:
                    done[n] = s.pos
                    ref[n] = s.pos
                elif abs(s.pos - start[n]) / SCALE[n] > max_travel:
                    self._send(n, s.pos)
                    raise RobotError(what)
                if self.clock.time() - s.stamp > 0.5:
                    raise RobotError(f'motor {n} does not answer')
        for n in names:
            self.m.write(self.ids[n], 'limit_torque', MOTORS[n]['torque'])
        return done

    def _joint_move(self, goals, speed):
        """Straight move of single axes during homing."""
        dt = 1.0 / LOOP_HZ
        x = {n: self.axis(n) for n in goals}; v = dict.fromkeys(goals, 0.0)
        while any(abs(x[n] - g) > 1e-6 for n, g in goals.items()):
            self._check_abort()
            for n, g in goals.items():
                x[n], v[n] = ramp(x[n], v[n], g, speed, speed * 3, dt)
                self._send(n, self.motor_ref(n, x[n]))
            self._others(goals)
            self.clock.sleep(dt); self.m.poll()
            for n in goals:
                if abs(self.axis(n) - x[n]) > 15:
                    raise RobotError(f'axis {n} is blocked')

    def _check_abort(self):
        if self.abort:
            self.abort = False
            for n in AXES:
                self._send(n, self.st(n).pos)
            raise RobotError('stopped by the user')

    def home(self, yaw_is_forward=True):
        """Finds the zero points. Before: gripper empty, both carriages pushed down onto their bumpers,
        50 cm of free space behind the column, arm pointing straight forward (over the swivel wheels)."""
        with self.lock:
            if self.state not in ('connected', 'ready', 'fault'):
                raise RobotError('connect first')
            self.state, self.abort = 'homing', False
            try:
                self.say('homing: gripper')
                p = self._creep(['grip'], -15.0, 0.15, 45.0, 'the gripper does not find its closed position')
                self.off['grip'] = p['grip']
                self.say('homing: lowering both carriages')
                p = self._creep(['z1', 'z2'], -20.0, 0.9, 80.0, 'a carriage moved too far: push both carriages down by hand and start again')
                for n in ('z1', 'z2'):
                    self.off[n] = p[n] - MOTORS[n]['sign'] * SCALE[n] * (Z_STOP + TRIM[n])
                self._joint_move({'z1': 335.0, 'z2': 335.0}, 40.0)
                self.say('homing: pulling the arm in')
                p = self._creep(['x'], -40.0, 0.5, 340.0, 'the arm does not find its inner stop')
                self.off['x'] = p['x'] - MOTORS['x']['sign'] * SCALE['x'] * S_STOP
                self._joint_move({'x': PARK_REACH - DX / 2 - TCP_OFF, 'grip': 5.0}, 80.0)      # ends with the arm in balance
                self._home_yaw(yaw_is_forward)
            except RobotError as e:
                self.state = 'connected'
                self.say(f'homing failed: {e}')
                raise
            self.cur = to_pose({n: self.axis(n) for n in AXES})
            self.cur.tilt = 0.0 if abs(self.cur.tilt) < 0.5 else self.cur.tilt
            self.target = Pose(**vars(self.cur))
            self.vel = dict.fromkeys(VIRTUAL, 0.0)
            why = problem(self.cur)
            if why:
                self.state = 'connected'
                raise RobotError('unexpected position after homing: ' + why)
            self.state = 'ready'
            self.say('ready')

    def _home_yaw(self, forward):
        """The motor knows its angle within one turn (90 degrees of the column). The last angle is kept in a file."""
        now = self.st('yaw').pos
        yaw = 0.0
        try:
            if not forward and self.memory:
                with open(self.memory) as f:
                    mem = json.load(f)
                d = (now - mem['motor'] + math.pi) % (2 * math.pi) - math.pi
                yaw = mem['yaw'] + d / (MOTORS['yaw']['sign'] * SCALE['yaw'])
        except (OSError, ValueError, KeyError):
            raise RobotError('no stored rotation: turn the column by hand until the arm points straight forward, then home again')
        self.off['yaw'] = now - MOTORS['yaw']['sign'] * SCALE['yaw'] * yaw

    def _remember_yaw(self):
        if self.memory and self.off['yaw'] is not None:
            try:
                with open(self.memory, 'w') as f:
                    json.dump({'yaw': self.axis('yaw'), 'motor': self.st('yaw').pos % (2 * math.pi)}, f)
            except OSError:
                pass

    # ================================================================= commands
    def goto(self, **change):
        """Sets a new target, for example goto(height=700, reach=450). Returns None or the reason for refusing."""
        if self.state != 'ready':
            return 'robot is not ready: ' + self.message
        with self.lock:
            t = Pose(**{**vars(self.target), **{k: float(v) for k, v in change.items()}})
            why = problem(t)
            if why:
                return why
            self.target = t
            return None

    def drive(self, v, w, hold=0.4):
        """v mm/s forward, w deg/s to the left. The command expires after `hold` seconds."""
        if self.state != 'ready':
            return 'robot is not ready'
        with self.lock:
            self.drive_cmd = (max(-DRIVE_MAX, min(DRIVE_MAX, v)), max(-TURN_MAX, min(TURN_MAX, w)))
            self.drive_until = self.clock.time() + hold

    def stop(self):
        """Soft stop: everything brakes and holds. Also interrupts homing."""
        self.abort = self.state == 'homing'
        if self.abort:
            return
        with self.lock:
            self.drive_cmd = (0.0, 0.0)
            if self.state == 'ready':
                for k in VIRTUAL:                       # shortest distance in which the axis can still brake
                    v = self.vel[k]
                    setattr(self.target, k, getattr(self.cur, k) + v * abs(v) / (2 * SPEED[k][1]) * 1.15)
                if problem(self.target):
                    self.target = Pose(**vars(self.cur))
                self.say('stopped')

    def clear(self):
        """Leaves the fault state after the cause has been removed. The arm starts again from where it really is."""
        with self.lock:
            if self.state != 'fault':
                return None
            if any(v is None for v in self.off.values()):
                self.state = 'connected'
                return None
            for n, i in self.ids.items():
                p = self.m.read(i, 'run_mode', self.clock.sleep)
                if p is None:
                    return f'motor {n} does not answer'
                if p == 0:                              # the motor has been without power, so its turn count is lost
                    self.state = 'off'
                    self.say('motor supply was cut: connect and home again')
                    return self.message
            self.cur = to_pose({n: self.axis(n) for n in AXES})
            self.target = Pose(**vars(self.cur)); self.vel = dict.fromkeys(VIRTUAL, 0.0)
            self._late = dict.fromkeys(AXES, 0.0)
            self.state = 'ready'
            self.say('ready')

    def busy(self):
        return any(abs(getattr(self.cur, k) - getattr(self.target, k)) > 1e-3 or abs(self.vel[k]) > 1e-6 for k in VIRTUAL)

    def wait(self, timeout=60.0):
        """Blocks until the target is reached (only together with start())."""
        end = self.clock.time() + timeout
        while self.state == 'ready' and self.busy() and self.clock.time() < end:
            self.clock.sleep(0.02)
            if self._thread is None:
                self.tick(0.02)
        return self.state == 'ready' and not self.busy()

    # ================================================================= control loop
    def _plan(self, dt):
        """Moves the planned pose one step towards the target without ever leaving the allowed range."""
        old = to_joints(self.cur)
        scale = 1.0
        for attempt in range(2):
            new, vel, hit = Pose(**vars(self.cur)), dict(self.vel), None
            for k in VIRTUAL:
                x, v = ramp(getattr(new, k), vel[k], getattr(self.target, k), *SPEED[k], dt * scale)
                trial = Pose(**{**vars(new), k: x})
                why = problem(trial)
                if why and not problem(new):
                    vel[k], hit = 0.0, why               # this axis waits, the others may clear the way
                else:
                    new, vel[k] = trial, v
            j = to_joints(new)
            fast = max(abs(j[n] - old[n]) / (JOINT_MAX[n] * dt) for n in AXES)
            if fast <= 1.0 or attempt:
                break
            scale = 0.97 / fast
        self.cur, self.vel, self._blocked = new, vel, hit
        return j

    def tick(self, dt):
        """One control cycle."""
        with self.lock:
            self.m.poll()
            if self.state not in ('ready', 'fault'):
                return
            now = self.clock.time()
            if self.state == 'ready':
                self._supervise(now, dt)
            if self.state == 'ready':
                j = self._plan(dt)
            else:
                j = to_joints(self.cur)
            for n in AXES:
                self._send(n, self.motor_ref(n, j[n]))
            if now > self.drive_until:
                self.drive_cmd = (0.0, 0.0)
            for k, acc in ((0, DRIVE_ACC), (1, TURN_ACC)):
                d = self.drive_cmd[k] - self.drive_now[k]
                self.drive_now[k] += max(-acc * dt, min(acc * dt, d))
            n = AXES[self._turn % len(AXES)]                 # re-read the full turn count of one motor per cycle
            self._turn += 1
            self.m.request(self.ids[n], 'mech_pos')
            v, w = self.drive_now[0], math.radians(self.drive_now[1])
            for n, s in (('wheel_l', v - w * TRACK / 2), ('wheel_r', v + w * TRACK / 2)):
                if self.state == 'ready' and not self.st(n).running:     # it switched itself off after a pause in the commands
                    self.m.enable(self.ids[n])
                self.m.write(self.ids[n], 'spd_ref', MOTORS[n]['sign'] * s * SCALE[n])

    def _supervise(self, now, dt):
        for n, i in self.ids.items():
            s = self.m.state[i]
            if now - s.stamp > 0.4:
                return self._fail(f'motor {n} does not answer (stop button pressed or cable loose)')
            if s.faults:
                return self._fail(f'motor {n}: ' + ', '.join(s.faults))
            if s.temp > TEMP_STOP:
                return self._fail(f'motor {n} is too hot ({s.temp:.0f} C)')
            if n in AXES and not s.running:
                return self._fail(f'motor {n} switched itself off')
        j = to_joints(self.cur)
        for n, lim in FOLLOW_ERR.items():
            self._late[n] = self._late[n] + dt if abs(self.axis(n) - j[n]) > lim else 0.0
            if self._late[n] > 0.3:
                self.cur = to_pose({a: self.axis(a) for a in AXES})
                return self._fail(f'axis {n} is blocked')

    def start(self):
        """Runs the control loop in the background."""
        def loop():
            dt, nxt, k = 1.0 / LOOP_HZ, self.clock.time(), 0
            while self._thread is not None:
                try:
                    self.tick(dt)
                except Exception as e:                       # for example CAN cable pulled out
                    self._fail(f'{type(e).__name__}: {e}')
                k += 1
                if k % (5 * LOOP_HZ) == 0 and self.state == 'ready':
                    self._remember_yaw()
                nxt = max(nxt + dt, self.clock.time() - 0.1)
                self.clock.sleep(max(0.0, nxt - self.clock.time()))
        if self._thread is None:
            self._thread = threading.Thread(target=loop, daemon=True)
            self._thread.start()

    def run(self, seconds):
        """Runs the control loop in the foreground (tests, simple scripts)."""
        end = self.clock.time() + seconds
        while self.clock.time() < end - 1e-9:
            self.tick(1.0 / LOOP_HZ)
            self.clock.sleep(1.0 / LOOP_HZ)

    def park(self):
        """Lowest level position with the arm in balance: without power both carriages rest on their bumpers.
        With the arm pulled in further its rear end would sink, further out its gripper would. Do this before switching off."""
        return self.goto(tilt=0.0, yaw=0.0, height=Z_MIN + 1.0, reach=PARK_REACH)

    def shutdown(self):
        """Motors off. The arm sinks onto the bumpers, so park first."""
        t, self._thread = self._thread, None
        if t:
            t.join(1.0)
        with self.lock:
            self._remember_yaw()
            for i in self.ids.values():
                try:
                    self.m.stop(i)
                except Exception:
                    pass
            self.state = 'off'
            self.say('motors off')

    def shutdown_keep_running(self):
        """Motors off, but the control page stays available for the next start."""
        had = self._thread is not None
        self.shutdown()
        if had:
            self.start()

    def info(self):
        """Everything the control page shows. Does not wait for the lock, so it also answers during homing."""
        homed = all(v is not None for v in self.off.values())
        return dict(state=self.state, message=self.message, busy=self.busy(), waiting=self._blocked if self.busy() else None,
                    target=vars(self.target), planned=vars(self.cur),
                    measured=vars(to_pose({n: self.axis(n) for n in AXES})) if homed else None,
                    torque={n: round(self.st(n).torque, 2) for n in self.ids},
                    temp={n: round(self.st(n).temp, 1) for n in self.ids})
