'use strict';
/* Rack robot simulation, part 1: control logic and motor physics (no graphics).

   This is the browser version of the Python program in software/rackbot. It uses the same numbers and rules:
     config.py      geometry, limits, speeds, torque limits
     kinematics.py  toJoints, toPose, problem
     robot.py       planner, homing, parking, supervision (class Robot)
     sim.py         motors, gravity, brake resistor, end stops (class Plant)
   Lengths are in mm, angles in degrees unless a name says rad, torque in N m. */

const RackRobot = (() => {
  const C = {
    PINION_R: 12, DX: 120, TCP_OFF: 85, ARM_L: 527.79, Z_STOP: 294, S_STOP: 56, YAW_RATIO: 4,
    GRIP_R: 10.5, GRIP_OPEN: 30, WHEEL_R: 40, TRACK: 266, AXLE_X: -140,
    Z_MIN: 305, Z_MAX: 910, S_MIN: 62, S_MAX: 345, TILT_MAX: 45, YAW_MAX: 160,
    REACH_MIN: 207, REACH_MAX: 490, PARK_REACH: 330, H_MIN: 155, H_MAX: 1135,
    DRIVE_MAX: 300, DRIVE_ACC: 400, TURN_MAX: 45, TURN_ACC: 90, LOOP_HZ: 50,
  };
  const RAD = Math.PI / 180;
  const AXES = ['z1', 'z2', 'x', 'yaw', 'grip'];
  const WHEELS = ['wheel_l', 'wheel_r'];
  const VIRTUAL = ['height', 'reach', 'tilt', 'yaw', 'grip'];
  const TORQUE = { yaw: 1.2, wheel_l: 2.5, wheel_r: 2.5, z1: 1.6, z2: 1.6, x: 0.9, grip: 0.45 }; // limits set in the motors
  const SCALE = { // motor radians per mm, per degree for the column
    yaw: RAD * C.YAW_RATIO, z1: 1 / C.PINION_R, z2: 1 / C.PINION_R, x: 1 / C.PINION_R, grip: 1 / C.GRIP_R,
    wheel_l: 1 / C.WHEEL_R, wheel_r: 1 / C.WHEEL_R,
  };
  const SPEED = { height: [120, 300], reach: [200, 500], tilt: [12, 40], yaw: [40, 60], grip: [60, 300] }; // speed, acceleration
  const JOINT_MAX = { z1: 170, z2: 170, x: 220, yaw: 60, grip: 80 };
  const FOLLOW_ERR = { z1: 8, z2: 8, x: 8, yaw: 4 }; // a larger lag than this means the axis is blocked
  const AXIS_NAME = { z1: 'Z1 (rear mast)', z2: 'Z2 (front mast)', x: 'X (arm)', yaw: 'column rotation', grip: 'gripper' };
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

  // ------------------------------------------------------------------------------------------------ kinematics
  // A pose says where the finger centre is: {height, reach, tilt, yaw, grip}.
  // The arm hangs in two pivots, one per mast. Different pivot heights tilt it: tan(tilt) = (z2 - z1) / DX.

  /** Arm length from the front pivot to the arm end. */
  const extension = (p) => (p.reach - C.DX / 2) / Math.cos(p.tilt * RAD) - C.TCP_OFF;

  function toJoints(p) {
    const t = p.tilt * RAD, s = extension(p), z2 = p.height - (s + C.TCP_OFF) * Math.sin(t);
    return { z1: z2 - C.DX * Math.tan(t), z2, x: s + C.DX / Math.cos(t) - C.DX, yaw: p.yaw, grip: p.grip };
  }

  function toPose(j) {
    const t = Math.atan2(j.z2 - j.z1, C.DX), along = j.x + C.DX - C.DX / Math.cos(t) + C.TCP_OFF;
    return { height: j.z2 + along * Math.sin(t), reach: C.DX / 2 + along * Math.cos(t), tilt: t / RAD, yaw: j.yaw, grip: j.grip };
  }

  // Points along the arm: distance from the arm end, space needed below and above the arm axis
  // (finger tips, finger roots, gripper body with the camera on top, beam, arm tail with the gripper motor).
  const ARM = [[99, 16, 16], [40, 25, 25], [0, 29, 53]];
  for (let k = 1; k < 11; k++) ARM.push([-k * 50, 30, 28]);
  ARM.push([-C.ARM_L, 30, 28], [-C.ARM_L - 34, 28, 28], [-C.ARM_L - 80, 28, 42]);
  const DECK = 236, TABLE = 224, BRIDGE = 978;

  /** Returns null when the pose is allowed, otherwise the reason in plain words. */
  function problem(p) {
    const j = toJoints(p), ext = extension(p), t = p.tilt * RAD, e = 1e-6;
    if (Math.abs(p.tilt) > C.TILT_MAX + e) return 'tilt limit';
    if (Math.abs(p.yaw) > C.YAW_MAX + e) return 'rotation limit';
    if (!(p.grip >= -e && p.grip <= C.GRIP_OPEN + e)) return 'gripper limit';
    if (Math.min(j.z1, j.z2) < C.Z_MIN - e) return 'a carriage would hit its lower stop';
    if (Math.max(j.z1, j.z2) > C.Z_MAX + e) return 'a carriage would hit its upper stop';
    if (!(p.reach >= C.REACH_MIN - e && p.reach <= C.REACH_MAX + e)) return 'reach limit';
    const c = Math.cos(t), s = Math.sin(t), sMax = Math.min(C.S_MAX, C.ARM_L - C.DX / c - 62);
    if (!(ext >= C.S_MIN - e && ext <= sMax + e)) return 'arm travel limit';
    if (Math.min(j.z1, j.z2) - (64 * c + 46 * Math.abs(s)) < TABLE + 4) return 'too low for this tilt';
    for (const [a, below, above] of ARM) {
      const d = ext + a, r = C.DX / 2 + d * c, z = j.z2 + d * s, lo = z - below / c, hi = z + above / c;
      if (lo < 12) return 'the arm would touch the floor';
      if (Math.abs(r) < 250 && lo < DECK + 6) return 'the arm would touch the base';
      if (Math.abs(r) < 160 && hi > BRIDGE - 4) return 'the arm would touch the top bridge';
    }
    return null;
  }

  // ------------------------------------------------------------------------------------------------ physics
  const G = 9.81;
  const M_ARM = 1.25, C_ARM = 308, M_FING = 0.07, C_FING = -50; // masses from the CAD model (kg) and where they sit on the arm
  const M_REAR = 1.21, M_FRONT = 0.94; // carriages on the rear mast (with the arm motor) and on the front mast

  /** Seven motors with gearbox, gravity on the arm, friction, end stops and the brake resistor. Runs in steps of 1 ms. */
  class Plant {
    constructor({ z1 = C.Z_STOP, z2 = C.Z_STOP, x = 180, yaw = 0, grip = 12, payload = 0 } = {}) {
      this.m = {};
      for (const n of [...AXES, ...WHEELS]) this.m[n] = { pos: 0, vel: 0, tq: 0, shown: 0, on: false, velocityMode: WHEELS.includes(n), ref: 0, spd: 0, limit: TORQUE[n], limitSpd: 22 };
      this.set({ z1, z2, x, yaw, grip });
      this.payload = payload;
      this.power = true;
      this.t = 0;
      this.gripStop = 0; // an object between the fingers stops them here
      this.base = { x: 0, y: 0, heading: 0 };
      this.casters = [1, -1].map((side) => ({ side, angle: 0, roll: 0 })); // left and right swivel wheel
    }
    set(axes) {
      for (const n in axes) { this.m[n].pos = axes[n] * SCALE[n]; this.m[n].vel = 0; }
    }
    /** True position of an axis in mm or degrees. */
    axis(n) { return this.m[n].pos / SCALE[n]; }
    joints() { return { z1: this.axis('z1'), z2: this.axis('z2'), x: this.axis('x'), yaw: this.axis('yaw'), grip: this.axis('grip') }; }

    /** Force against a positive axis movement in N. */
    loads() {
      const z1 = this.axis('z1'), z2 = this.axis('z2'), t = Math.atan2(z2 - z1, C.DX), c = Math.cos(t);
      const s = this.axis('x') + C.DX - C.DX / c;
      const items = [[M_ARM, s - C_ARM], [M_FING, s - C_FING], [this.payload, s + C.TCP_OFF]];
      let w = 0, mom = 0;
      for (const [m, a] of items) { w += m * G; mom += m * G * a * c; }
      const n1 = -mom / (C.DX / c), fx = w * Math.sin(t), n2 = w * c - n1;
      return { z1: n1 * c + fx * Math.sin(t) + M_REAR * G, z2: n2 * c + M_FRONT * G, x: fx };
    }

    /** Without power the arm can come to rest on the base or on the floor. Adds these supporting forces to the loads (N). */
    supports(f) {
      const z1 = this.axis('z1'), z2 = this.axis('z2'), slope = (z2 - z1) / C.DX, c = 1 / Math.hypot(1, slope), st = slope * c;
      const s = this.axis('x') + C.DX - C.DX / c, v1 = this.m.z1.vel / SCALE.z1, v2 = this.m.z2.vel / SCALE.z2;
      const a = this.axis('yaw') * RAD, ca = Math.abs(Math.cos(a)), sa = Math.abs(Math.sin(a)), edge = Math.min(190 / (ca || 1e-9), 150 / (sa || 1e-9));
      const touch = (along, below, floor, r0) => { // a point on the underside of the arm: distance from the front pivot, offset
        const h = r0 === undefined ? along * c + below * st : r0 - C.DX / 2, z = r0 === undefined ? z2 + along * st - below * c : z2 + h * slope - below / c;
        if (z >= floor) return;
        const k1 = -h / C.DX, k2 = 1 + h / C.DX, force = Math.max(0, 15 * (floor - z) - 0.6 * (k1 * v1 + k2 * v2));
        f.z1 -= force * k1; f.z2 -= force * k2; f.x -= force * st;
      };
      touch(s + C.TCP_OFF + 14, 12, 0); // finger tips on the floor
      touch(s + 39, 26, 0); // gripper body
      touch(s - C.ARM_L - 80, 28, 0); // gripper motor at the rear end
      touch(0, 27, 200, edge); touch(0, 27, 200, -edge); // front and rear edge of the base
      return f;
    }

    stops(n) {
      if (n === 'z1' || n === 'z2') return [C.Z_STOP, 918];
      if (n === 'x') { // the stops act on the arm end, seen from the front carriage
        const d = C.DX - C.DX / Math.cos(Math.atan2(this.axis('z2') - this.axis('z1'), C.DX));
        return [C.S_STOP - d, 351 - d];
      }
      if (n === 'yaw') return [-167, 167];
      if (n === 'grip') return [this.gripStop, 30.5];
      return null;
    }

    step(dt) {
      const loads = this.loads();
      if (!this.power) this.supports(loads);
      for (const n in this.m) {
        const m = this.m[n], sc = SCALE[n];
        let tm;
        if (this.power && m.on) {
          const vd = m.velocityMode ? m.spd : clamp(40 * (m.ref - m.pos), -m.limitSpd, m.limitSpd);
          tm = clamp(1.5 * (vd - m.vel), -m.limit, m.limit);
        } else tm = -0.12 * m.vel; // the brake resistor on the motor supply
        let ext = -(loads[n] || 0) / (sc * 1000);
        const st = this.stops(n);
        if (st) {
          const a = this.axis(n), over = a < st[0] ? a - st[0] : a > st[1] ? a - st[1] : 0;
          if (over) ext += -over * 5 - 0.3 * m.vel; // rubber bumper
        }
        let tot = tm + ext;
        const fric = 0.05;
        if (Math.abs(m.vel) < 0.02 && Math.abs(tot) < fric) m.vel = 0;
        else {
          const slow = Math.abs(m.vel) < 0.02;
          tot -= Math.sign(slow ? tot : m.vel) * (slow ? Math.min(fric, Math.abs(tot)) : fric);
          m.vel += (tot / 0.004) * dt;
        }
        m.pos += m.vel * dt;
        m.tq = tm;
        m.shown += ((tm - m.shown) * dt) / 0.08; // smoothed for the display
      }
      const vl = this.m.wheel_l.vel * C.WHEEL_R, vr = this.m.wheel_r.vel * C.WHEEL_R, v = (vl + vr) / 2, w = (vr - vl) / C.TRACK, b = this.base;
      const ch = Math.cos(b.heading), sh = Math.sin(b.heading); // b is the place of the column axis; the robot turns about the middle of the drive axle behind it
      b.x += (v * ch + w * C.AXLE_X * sh) * dt; b.y += (v * sh - w * C.AXLE_X * ch) * dt; b.heading += w * dt;
      this.t += dt;
    }

    /** The swivel wheels follow the king pin like a trailer (20 mm trail). Only for the picture, they carry no load here. */
    swivel(dt) {
      const vl = this.m.wheel_l.vel * C.WHEEL_R, vr = this.m.wheel_r.vel * C.WHEEL_R, w = (vr - vl) / C.TRACK;
      for (const c of this.casters) {
        const vx = (vl + vr) / 2 - w * c.side * 100, vy = w * (140 - C.AXLE_X), sn = Math.sin(c.angle), cs = Math.cos(c.angle);
        if (Math.abs(sn) < 0.02 && vx * cs < -5) c.angle += 0.02 * c.side; // when reversing, the wheel swings round
        c.angle += ((vy * cs - vx * sn) / 20 - w) * dt;
        c.roll += ((vx * cs + vy * sn) / 28) * dt;
      }
    }

    /** Stop button: without supply the motors forget their turn count and switch themselves off. */
    setPower(on) {
      this.power = on;
      if (on) for (const n in this.m) this.m[n].on = false;
    }
  }

  // ------------------------------------------------------------------------------------------------ control program
  /** One step of a move with limited speed and acceleration. Returns the new position and speed. */
  function ramp(x, v, target, vmax, acc, dt) {
    const d = target - x;
    const want = Math.sign(d || 1) * Math.min(vmax, Math.sqrt(2 * acc * Math.abs(d)) * 0.95, Math.abs(d) / dt);
    v += clamp(want - v, -acc * dt, acc * dt);
    if (Math.abs(d) < 1e-3 && Math.abs(v) < acc * dt * 1.5) return [target, 0];
    const nx = x + v * dt;
    return (target - nx) * d < 0 ? [target, 0] : [nx, v];
  }

  class RobotError extends Error {}

  /** The control program. tick() runs 50 times per second; home() and other sequences are generators that yield once per cycle. */
  class Robot {
    constructor(plant) {
      this.plant = plant;
      this.off = {}; // motor angle at axis position 0, found by homing
      this.state = 'off';
      this.message = 'not started';
      this.cur = { height: 0, reach: 0, tilt: 0, yaw: 0, grip: 0 };
      this.target = { ...this.cur };
      this.reset();
    }
    reset() {
      this.vel = { height: 0, reach: 0, tilt: 0, yaw: 0, grip: 0 };
      this.late = { z1: 0, z2: 0, x: 0, yaw: 0 };
      this.silent = 0;
      this.blocked = null;
      this.abort = false; // set by stop() while homing
      this.driveCmd = [0, 0]; this.driveNow = [0, 0]; this.driveUntil = 0;
    }
    say(text) { this.message = text; }

    /** Axis position as the program knows it. */
    axis(n) { return (this.plant.m[n].pos - this.off[n]) / SCALE[n]; }
    joints() { const j = {}; for (const n of AXES) j[n] = this.axis(n); return j; }
    measured() { return AXES.every((n) => n in this.off) ? toPose(this.joints()) : null; }
    send(n, ref) { this.plant.m[n].ref = ref; }

    fail(text) {
      this.state = 'fault';
      this.say(text);
      this.driveCmd = [0, 0]; this.driveNow = [0, 0];
      this.target = { ...this.cur };
      for (const k of VIRTUAL) this.vel[k] = 0;
    }

    // ---------------------------------------------------------------- start-up and homing
    connect() {
      if (!this.plant.power) throw new RobotError('no answer from the motors: the stop button is pressed');
      for (const n of [...AXES, ...WHEELS]) {
        const m = this.plant.m[n];
        m.limit = TORQUE[n]; m.ref = m.pos; m.spd = 0; m.on = true;
      }
      this.off = {};
      this.reset();
      this.state = 'connected';
      this.say('motors on, not homed yet');
    }

    checkAbort() {
      if (!this.plant.power) throw new RobotError('the stop button was pressed');
      if (this.abort) {
        this.abort = false;
        for (const n of AXES) this.send(n, this.plant.m[n].pos);
        throw new RobotError('stopped by the user');
      }
    }

    /** Moves axes slowly until each one stands still against its stop. */
    *creep(names, perSecond, torque, maxTravel, what) {
      const dt = 1 / C.LOOP_HZ, ref = {}, start = {}, still = {}, done = {};
      for (const n of names) { ref[n] = start[n] = this.plant.m[n].pos; still[n] = 0; this.plant.m[n].limit = torque; }
      while (Object.keys(done).length < names.length) {
        for (const n of names) {
          if (!(n in done)) ref[n] += perSecond * SCALE[n] * dt;
          this.send(n, ref[n]);
        }
        yield;
        this.checkAbort();
        for (const n of names) {
          if (n in done) continue;
          const m = this.plant.m[n], lag = Math.abs(ref[n] - m.pos) / SCALE[n];
          still[n] = lag > 2.5 && Math.abs(m.vel) < 0.15 ? still[n] + dt : 0;
          if (still[n] > 0.25) { done[n] = m.pos; ref[n] = m.pos; }
          else if (Math.abs(m.pos - start[n]) / SCALE[n] > maxTravel) { this.send(n, m.pos); throw new RobotError(what); }
        }
      }
      for (const n of names) this.plant.m[n].limit = TORQUE[n];
      return done;
    }

    /** Straight move of single axes during homing. */
    *jointMove(goals, speed) {
      const dt = 1 / C.LOOP_HZ, x = {}, v = {};
      for (const n in goals) { x[n] = this.axis(n); v[n] = 0; }
      while (Object.keys(goals).some((n) => Math.abs(x[n] - goals[n]) > 1e-6)) {
        for (const n in goals) {
          [x[n], v[n]] = ramp(x[n], v[n], goals[n], speed, speed * 3, dt);
          this.send(n, this.off[n] + SCALE[n] * x[n]);
        }
        yield;
        this.checkAbort();
        for (const n in goals) if (Math.abs(this.axis(n) - x[n]) > 15) throw new RobotError(`axis ${AXIS_NAME[n]} is blocked`);
      }
    }

    /** Finds the zero points. Before: gripper empty, both carriages down on their bumpers, arm pointing straight forward. */
    *home() {
      this.state = 'homing';
      try {
        this.say('Homing: closing the gripper');
        let p = yield* this.creep(['grip'], -15, 0.15, 45, 'the gripper does not find its closed position');
        this.off.grip = p.grip;
        this.say('Homing: lowering both carriages onto the bumpers');
        p = yield* this.creep(['z1', 'z2'], -20, 0.9, 80, 'a carriage moved too far: push both carriages down by hand first');
        for (const n of ['z1', 'z2']) this.off[n] = p[n] - SCALE[n] * C.Z_STOP;
        yield* this.jointMove({ z1: 335, z2: 335 }, 40);
        this.say('Homing: pulling the arm in');
        p = yield* this.creep(['x'], -40, 0.5, 340, 'the arm does not find its inner stop');
        this.off.x = p.x - SCALE.x * C.S_STOP;
        yield* this.jointMove({ x: C.PARK_REACH - C.DX / 2 - C.TCP_OFF, grip: 5 }, 80);
        this.off.yaw = this.plant.m.yaw.pos;
      } catch (e) {
        if (!(e instanceof RobotError)) throw e;
        this.state = 'connected';
        this.say('Homing failed: ' + e.message);
        return false;
      }
      this.cur = toPose(this.joints());
      if (Math.abs(this.cur.tilt) < 0.5) this.cur.tilt = 0;
      this.target = { ...this.cur };
      this.reset();
      this.state = 'ready';
      this.say('Ready');
      return true;
    }

    /** Starts in a known pose without the homing run (only possible in the simulation). */
    startAt(pose) {
      const j = toJoints(pose);
      this.plant.set(j);
      this.connect();
      for (const n of AXES) this.off[n] = 0;
      this.cur = { ...pose }; this.target = { ...pose };
      this.state = 'ready';
      this.say('Ready');
    }

    // ---------------------------------------------------------------- commands
    /** Sets a new target, for example goto({height: 700, reach: 450}). Returns null or the reason for refusing. */
    goto(change) {
      if (this.state !== 'ready') return 'the robot is not ready';
      const t = { ...this.target, ...change }, why = problem(t);
      if (!why) this.target = t;
      return why;
    }
    /** v in mm/s forward, w in degrees/s to the left. The command expires after a short time. */
    drive(v, w, hold = 0.4) {
      if (this.state !== 'ready') return 'the robot is not ready';
      this.driveCmd = [clamp(v, -C.DRIVE_MAX, C.DRIVE_MAX), clamp(w, -C.TURN_MAX, C.TURN_MAX)];
      this.driveUntil = this.plant.t + hold;
      return null;
    }
    /** Soft stop: everything brakes and holds. Also interrupts homing. */
    stop() {
      this.driveCmd = [0, 0];
      if (this.state === 'homing') this.abort = true;
      if (this.state !== 'ready') return;
      for (const k of VIRTUAL) {
        const v = this.vel[k];
        this.target[k] = this.cur[k] + ((v * Math.abs(v)) / (2 * SPEED[k][1])) * 1.15;
      }
      if (problem(this.target)) this.target = { ...this.cur };
    }
    /** Lowest level position with the arm in balance: without power both carriages rest on their bumpers. */
    park() { return this.goto({ tilt: 0, yaw: 0, height: C.Z_MIN + 1, reach: C.PARK_REACH }); }
    busy() { return VIRTUAL.some((k) => Math.abs(this.cur[k] - this.target[k]) > 1e-3 || Math.abs(this.vel[k]) > 1e-6); }

    // ---------------------------------------------------------------- control loop
    /** Moves the planned pose one step towards the target without ever leaving the allowed range. */
    plan(dt) {
      const old = toJoints(this.cur);
      let scale = 1, cur, vel, hit, j;
      for (let attempt = 0; attempt < 2; attempt++) {
        cur = { ...this.cur }; vel = { ...this.vel }; hit = null;
        for (const k of VIRTUAL) {
          const [x, v] = ramp(cur[k], vel[k], this.target[k], ...SPEED[k], dt * scale);
          const trial = { ...cur, [k]: x }, why = problem(trial);
          if (why && !problem(cur)) { vel[k] = 0; hit = why; } // this axis waits, the others may clear the way
          else { cur = trial; vel[k] = v; }
        }
        j = toJoints(cur);
        const fast = Math.max(...AXES.map((n) => Math.abs(j[n] - old[n]) / (JOINT_MAX[n] * dt)));
        if (fast <= 1) break;
        scale = 0.97 / fast;
      }
      this.cur = cur; this.vel = vel; this.blocked = hit;
      return j;
    }

    supervise(dt) {
      this.silent = this.plant.power ? 0 : this.silent + dt;
      if (this.silent > 0.4) return this.fail('The motors do not answer: the stop button is pressed');
      const j = toJoints(this.cur);
      for (const n in FOLLOW_ERR) {
        this.late[n] = Math.abs(this.axis(n) - j[n]) > FOLLOW_ERR[n] ? this.late[n] + dt : 0;
        if (this.late[n] > 0.3) { this.cur = toPose(this.joints()); return this.fail(`Axis ${AXIS_NAME[n]} is blocked`); }
      }
    }

    tick(dt) {
      if (this.state !== 'ready' && this.state !== 'fault') return;
      if (this.state === 'ready') this.supervise(dt);
      const j = this.state === 'ready' ? this.plan(dt) : toJoints(this.cur);
      for (const n of AXES) this.send(n, this.off[n] + SCALE[n] * j[n]);
      if (this.plant.t > this.driveUntil) this.driveCmd = [0, 0];
      [C.DRIVE_ACC, C.TURN_ACC].forEach((acc, k) => { this.driveNow[k] += clamp(this.driveCmd[k] - this.driveNow[k], -acc * dt, acc * dt); });
      const [v, wDeg] = this.driveNow, w = wDeg * RAD;
      this.plant.m.wheel_l.spd = (v - (w * C.TRACK) / 2) * SCALE.wheel_l;
      this.plant.m.wheel_r.spd = (v + (w * C.TRACK) / 2) * SCALE.wheel_r;
    }
  }

  // ------------------------------------------------------------------------------------------------ surroundings
  const CAN = { r: 25, length: 70, mass: 0.5 };
  // Two stands with a flat top for the standing can. x, y = place on the floor, z = height of the can centre,
  // yaw = direction from which the arm comes, tilt = arm tilt there, base = where the robot stands (x) to reach it.
  // The tilt is the same at both stands, so the can stays upright while the arm carries it.
  const STANDS = [[0, 400, -45, 215, -25], [480, 420, -60, 600, -25]].map(([base, r, yaw, z, tilt]) =>
    ({ base, yaw, z, tilt, x: base + r * Math.cos(yaw * RAD), y: r * Math.sin(yaw * RAD) }));
  const FOOT_R = 60, TOP_R = 40, TOP_T = 8, POST_R = 12;

  /** The can, the stands and the floor. The fingers can grip the can from both sides, carry it and drop it. */
  class World {
    constructor(plant) {
      this.plant = plant;
      this.weight = 0; // kg, a test weight that is fixed in the gripper
      this.putOn(0);
    }
    putOn(k) {
      const s = STANDS[k];
      this.can = { x: s.x, y: s.y, z: s.z, yaw: s.yaw, lean: 0, vz: 0, held: false, on: k };
    }
    /** Finger centre and the directions along the arm (e), to the left (w) and up from the arm (n) in floor coordinates. */
    tcp() {
      const p = this.plant, j = p.joints(), t = Math.atan2(j.z2 - j.z1, C.DX), s = j.x + C.DX - C.DX / Math.cos(t);
      const a = p.base.heading + j.yaw * RAD, ca = Math.cos(a), sa = Math.sin(a), ct = Math.cos(t), st = Math.sin(t);
      const r = C.DX / 2 + (s + C.TCP_OFF) * ct;
      return { x: p.base.x + r * ca, y: p.base.y + r * sa, z: j.z2 + (s + C.TCP_OFF) * st, yaw: a / RAD, tilt: t / RAD,
        e: [ct * ca, ct * sa, st], w: [-sa, ca, 0], n: [-st * ca, -st * sa, ct] };
    }
    update(dt) {
      const c = this.can, p = this.plant, g = this.tcp(), grip = p.axis('grip');
      const d = [c.x - g.x, c.y - g.y, c.z - g.z], dot = (u) => d[0] * u[0] + d[1] * u[1] + d[2] * u[2];
      p.gripStop = 0;
      if (c.held) {
        [c.x, c.y, c.z] = [0, 1, 2].map((i) => [g.x, g.y, g.z][i] + c.de * g.e[i] + c.dn * g.n[i]);
        c.yaw = g.yaw; c.lean = g.tilt - c.tilt0;
        c.slip = p.power ? 0 : (c.slip || 0) + dt; // the fingers hold by friction: without motor power the can slips out
        if (grip > CAN.r + 0.8 || c.slip > 0.3) { c.held = false; c.slip = 0; c.vz = 0; } else p.gripStop = CAN.r;
      } else {
        const de = dot(g.e), dw = dot(g.w), dn = dot(g.n);
        const between = p.power && !this.weight && Math.abs(c.lean) < 20 && Math.abs(de) < 18 && Math.abs(dw) < 8 && Math.abs(dn) < 28;
        if (between && grip > CAN.r - 2) p.gripStop = CAN.r;
        if (between && grip < CAN.r + 0.3 && p.m.grip.tq < -0.01) { c.held = true; c.on = null; c.de = de; c.dn = dn; c.tilt0 = g.tilt - c.lean; } // the fingers centre it sideways
        else { // stands on a stand or on the floor, otherwise it falls; a can that leans too much ends up lying on the floor
          const lies = Math.abs(c.lean) > 20;
          let rest = lies ? CAN.r : CAN.length / 2, on = 'floor';
          STANDS.forEach((s, k) => { if (!lies && Math.hypot(c.x - s.x, c.y - s.y) < TOP_R - 4 && c.z > s.z - 6) { rest = s.z; on = k; } });
          if (c.z > rest + 0.01) { c.vz += G * 1000 * dt; c.z = Math.max(rest, c.z - c.vz * dt); c.on = null; }
          else { c.z = rest; c.vz = 0; c.on = on; c.lean = lies ? 90 * Math.sign(c.lean) : 0; }
        }
      }
      if (this.weight && grip > weightSize(this.weight) / 2 + 1) this.weight = 0; // gripper opened: the weight is gone
      if (this.weight) p.gripStop = weightSize(this.weight) / 2;
      p.payload = c.held ? CAN.mass : this.weight;
    }
    /** What the robot touches: number of the stand, 'can' or null. A touch is only reported, it does not stop the robot. */
    contact() {
      const p = this.plant, g = this.tcp(), b = p.base, grip = p.axis('grip');
      const at = (a, w, n) => [0, 1, 2].map((i) => [g.x, g.y, g.z][i] + (a - C.TCP_OFF) * g.e[i] + w * g.w[i] + n * g.n[i]);
      const balls = []; // the arm as a row of balls: [centre, radius]
      for (let a = -C.ARM_L - 60; a <= 0; a += 30) balls.push([at(a, 0, 0), 26]);
      for (const a of [12, 28]) for (const w of [-14, 14]) balls.push([at(a, w, 0), 18]);
      for (const n of [45, 63]) balls.push([at(12, 0, n), 16]); // camera
      for (const q of [-1, 1]) {
        for (const n of [-6, 6]) for (let a = 44; a <= 94; a += 10) balls.push([at(a, q * (grip + 6), n), 6]);
        for (const n of [-12, 12]) balls.push([at(42, q * (grip + 14), n), 8]);
      }
      /** Distance of a ball from an upright cylinder at (cx, cy) between the heights z0 and z1 is smaller than its radius. */
      const near = (cx, cy, radius, z0, z1) => balls.some(([[x, y, z], r]) =>
        Math.hypot(Math.max(0, Math.hypot(x - cx, y - cy) - radius), z - clamp(z, z0, z1)) < r);
      const hit = STANDS.findIndex((s) => {
        const cb = Math.cos(b.heading), sb = Math.sin(b.heading), dx = s.x - b.x, dy = s.y - b.y, lx = dx * cb + dy * sb, ly = dy * cb - dx * sb;
        if (Math.hypot(Math.max(0, Math.abs(lx) - 190), Math.max(0, Math.abs(ly) - 150)) < FOOT_R) return true;
        const top = s.z - CAN.length / 2;
        return near(s.x, s.y, TOP_R, top - TOP_T, top) || near(s.x, s.y, POST_R, 10, top - TOP_T);
      });
      if (hit >= 0) return hit;
      const c = this.can;
      return !c.held && Math.abs(c.lean) < 20 && near(c.x, c.y, CAN.r - 1.5, c.z - CAN.length / 2, c.z + CAN.length / 2) ? 'can' : null;
    }
  }
  /** Edge length of a steel cube of this mass. */
  const weightSize = (kg) => (kg ? Math.cbrt(kg / 7.85e-6) : 0);

  // ------------------------------------------------------------------------------------------------ everything together
  /** Runs physics, control program and sequences in step. */
  class Simulation {
    constructor() {
      this.plant = new Plant();
      this.robot = new Robot(this.plant);
      this.world = new World(this.plant);
      this.job = null; // running sequence (generator)
      this.jobName = '';
      this.byHand = false; // somebody moves the arm by hand
      this.rest = 0;
      this.robot.startAt(START);
    }
    start(name, job) { this.job = job; this.jobName = name; }
    cancel() { this.job = null; this.jobName = ''; }
    /** One control cycle of 20 ms. */
    cycle() {
      const dt = 1 / C.LOOP_HZ, r = this.robot;
      if (this.job && this.job.next().done) this.cancel();
      r.tick(dt);
      if (this.byHand) this.plant.t += dt;
      else for (let k = 0; k < 20; k++) this.plant.step(0.001);
      this.plant.swivel(dt);
      this.world.update(dt);
    }
    /** Runs as many cycles as fit into this time. */
    advance(seconds, after) {
      this.rest = Math.min(this.rest + seconds, 0.4);
      for (; this.rest >= 1 / C.LOOP_HZ; this.rest -= 1 / C.LOOP_HZ) { this.cycle(); if (after) after(); }
    }

    // ---------------------------------------------------------------- what the buttons do
    demo() { this.start('demo', this.demoSteps()); }
    home() { this.start('home', this.homeSteps()); }
    park() { this.cancel(); return this.robot.park(); }
    stop() {
      if (this.jobName !== 'home' || this.robot.state !== 'homing') this.cancel(); // homing ends itself and reports it
      this.robot.stop();
      if (this.robot.state === 'ready') this.robot.say('Stopped');
    }
    /** The red button on the robot: cuts the motor supply. */
    cutPower() { this.cancel(); this.byHand = false; this.plant.setPower(false); if (this.robot.state !== 'ready') this.robot.fail('The stop button is pressed'); }
    release() { this.start('restart', this.restartSteps()); }

    // ---------------------------------------------------------------- sequences
    *wait(seconds) { for (let k = 0; k < seconds * C.LOOP_HZ; k++) yield; }
    check() { if (this.robot.state !== 'ready') throw new RobotError(this.robot.message); }
    /** Moves to a target and waits until it is reached. */
    *go(change) {
      const why = this.robot.goto(change);
      if (why) throw new RobotError(why);
      yield;
      while (this.robot.busy()) { this.check(); yield; }
    }
    /** Moves the finger centre along a straight line. */
    *line(change, speed) {
      const a = { ...this.robot.target }, d = Math.hypot(change.height - a.height, change.reach - a.reach), n = Math.max(1, Math.ceil((d / speed) * C.LOOP_HZ));
      for (let k = 1; k <= n; k++) {
        const t = {};
        for (const q in change) t[q] = a[q] + ((change[q] - a[q]) * k) / n;
        const why = this.robot.goto(t);
        if (why) throw new RobotError(why);
        this.check();
        yield;
      }
      while (this.robot.busy()) { this.check(); yield; }
    }
    /** Drives straight to x and keeps the heading at 0. */
    *driveTo(x) {
      const b = this.plant.base;
      for (;;) {
        const d = x - b.x;
        if (Math.abs(d) < 0.5 && Math.abs(this.robot.driveNow[0]) < 5) break;
        this.check();
        this.robot.drive(Math.sign(d) * Math.min(260, 4 * Math.abs(d), Math.sqrt(2 * 250 * Math.abs(d))), clamp((-b.heading / RAD) * 3, -20, 20));
        yield;
      }
      this.robot.drive(0, 0);
      yield* this.wait(0.3);
    }
    /** Arm target with the finger centre d mm before the can, measured along the arm, and `up` mm higher. */
    near(s, d, up = 0) {
      const b = this.plant.base;
      return { height: s.z + up - d * Math.sin(s.tilt * RAD), reach: Math.hypot(s.x - b.x, s.y - b.y) - d * Math.cos(s.tilt * RAD) };
    }
    /** Pick and place: carries the can to the other stand and drives there with it. */
    *demoSteps() {
      const { robot: r, world: w, plant: p } = this, back = 95, tilt = STANDS[0].tilt, travel = { height: 560, reach: 300 };
      try {
        this.check();
        w.weight = 0;
        if (w.can.on !== 0 && w.can.on !== 1) { if (w.can.held) yield* this.go({ grip: C.GRIP_OPEN }); w.putOn(0); }
        const from = w.can.on;
        if (Math.hypot(p.base.x - STANDS[from].base, p.base.y) > 5 || Math.abs(p.base.heading) > 0.02) { // start from the right place
          r.drive(0, 0);
          while (Math.hypot(...r.driveNow) > 0.5) yield;
          yield* this.go({ reach: 300, tilt: 0 });
          p.base.x = STANDS[from].base; p.base.y = 0; p.base.heading = 0;
        }
        r.say('Demo: tilting the arm');
        yield* this.go({ ...travel, tilt: 0, grip: C.GRIP_OPEN });
        yield* this.go({ tilt });
        for (const take of [true, false]) {
          const s = STANDS[take ? from : 1 - from], up = take ? 0 : 14;
          if (!take) {
            r.say('Demo: driving to the other stand');
            yield* this.go({ yaw: 0 });
            yield* this.driveTo(s.base);
          }
          r.say(take ? 'Demo: turning to the can' : 'Demo: turning to the stand');
          yield* this.go({ yaw: (Math.atan2(s.y - p.base.y, s.x - p.base.x) - p.base.heading) / RAD });
          yield* this.go(this.near(s, back, up));
          r.say(take ? 'Demo: gripping the can from both sides' : 'Demo: putting the can down');
          yield* this.line(this.near(s, 0, up), 110);
          if (take) {
            yield* this.go({ grip: CAN.r - 3 });
            yield* this.wait(0.3);
            if (!w.can.held) throw new RobotError('the can was not gripped');
            yield* this.line(this.near(s, 0, 40), 80);
          } else {
            yield* this.line(this.near(s, 0), 40);
            yield* this.wait(0.2);
            yield* this.go({ grip: C.GRIP_OPEN });
          }
          yield* this.line(this.near(s, back, take ? 40 : 0), 140);
          yield* this.go(travel);
        }
        r.say('Demo: levelling the arm');
        yield* this.go({ tilt: 0, yaw: 0, height: START.height, reach: START.reach, grip: START.grip });
        r.say('Ready');
      } catch (e) {
        if (!(e instanceof RobotError)) throw e;
        if (r.state === 'ready') { r.stop(); r.say('Demo stopped: ' + e.message); }
      }
    }
    /** Parks first, because homing expects both carriages close to their lower stops. */
    *homeSteps() {
      const r = this.robot;
      if (r.state === 'ready') {
        this.world.weight = 0;
        if (this.world.can.held) this.world.putOn(0);
        r.say('Parking before homing');
        r.park();
        yield;
        while (r.busy()) { if (r.state !== 'ready') return; yield; }
      }
      yield* r.home();
    }
    /** After the stop button: what a person does by hand, then motors on and homing. */
    *restartSteps() {
      const p = this.plant, r = this.robot, dt = 1 / C.LOOP_HZ;
      p.setPower(true);
      this.world.weight = 0;
      if (this.world.can.held) this.world.putOn(0);
      r.state = 'connected';
      r.say('By hand: gripper emptied, both carriages pushed down, arm turned forward');
      this.byHand = true;
      const goal = { z1: C.Z_STOP, z2: C.Z_STOP, x: 185, yaw: 0 }, speed = { z1: 260, z2: 260, x: 260, yaw: 70 };
      for (let moving = true; moving;) {
        moving = false;
        for (const n in goal) {
          const a = p.axis(n), d = clamp(goal[n] - a, -speed[n] * dt, speed[n] * dt);
          if (Math.abs(d) > 1e-6) { p.set({ [n]: a + d }); moving = true; }
        }
        yield;
      }
      this.byHand = false;
      yield* this.wait(0.4);
      r.connect();
      yield* r.home();
    }
  }
  const START = { height: 600, reach: 400, tilt: 0, yaw: 0, grip: 10 };

  return { C, RAD, AXES, VIRTUAL, SCALE, TORQUE, SPEED, CAN, STANDS, FOOT_R, TOP_R, TOP_T, POST_R, START, AXIS_NAME, weightSize, extension, toJoints, toPose, problem, ramp, Plant, Robot, World, Simulation, RobotError };
})();

if (typeof module !== 'undefined') module.exports = RackRobot;
