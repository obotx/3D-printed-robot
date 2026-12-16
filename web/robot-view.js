'use strict';
/* Rack robot simulation, part 2: draws the robot from the shapes of the CAD model (with three.js). */

const RobotView = (() => {
  const T = THREE, M4 = T.Matrix4, RAD = Math.PI / 180;
  const REST = { z1: 600, z2: 600, s: 300 }; // position in which the model data was saved
  const DX = 120, PINION_R = 12, YAW_PINION = 97.55 / Math.SQRT2;

  const bytes = (b64) => {
    const s = atob(b64), a = new Uint8Array(s.length);
    for (let i = 0; i < s.length; i++) a[i] = s.charCodeAt(i);
    return a.buffer;
  };
  const move = (x, y, z) => new M4().makeTranslation(x, y, z);
  const turn = { x: (a) => new M4().makeRotationX(a), y: (a) => new M4().makeRotationY(a), z: (a) => new M4().makeRotationZ(a) };
  /** Turns by `angle` about the line through p with direction d. */
  const turnAbout = (p, d, angle) => move(p.x, p.y, p.z).multiply(new M4().makeRotationAxis(d, angle)).multiply(move(-p.x, -p.y, -p.z));

  const WITH_PINION = new Set(['pinion', 'pinion_hub', 'pinion_spacer', 'motor_disc', 'm5x50']);
  const WITH_SHAFT = new Set(['gripper_pinion', 'shaft_m6', 'shaft_hub', 'm6nut', 'motor_disc']);
  const CASTER = new Set(['caster_fork', 'caster_wheel', 'caster_tyre', 'caster_axle_spacer', 'b625', 'm5x35']);

  /** Name of the group in which a part moves. */
  function groupOf({ k, g, m }) {
    if (WITH_PINION.has(k) && ['Z1', 'Z2', 'Xr'].includes(g)) return g + ' pinion';
    if (g === 'arm' && WITH_SHAFT.has(k)) return 'gripper shaft';
    if (g === 'base' && (k === 'wheel' || k === 'tyre')) return m[3] === 0 ? 'wheel left' : 'wheel right';
    if (g === 'base' && CASTER.has(k)) return (k === 'caster_wheel' || k === 'caster_tyre' ? 'caster wheel ' : 'caster ') + (m[7] > 0 ? 'left' : 'right');
    return g;
  }

  class RobotView {
    constructor(data) {
      const last = data[data.length - 1], shapes = {};
      for (const p of data.slice(0, -1)) {
        const q = new Uint16Array(bytes(p.v)), v = new Float32Array(q.length);
        for (let i = 0; i < q.length; i++) v[i] = p.o[i % 3] + q[i] * p.s;
        const geo = new T.BufferGeometry();
        geo.setAttribute('position', new T.BufferAttribute(v, 3));
        geo.setIndex(new T.BufferAttribute(p.w === 2 ? new Uint16Array(bytes(p.i)) : new Uint32Array(bytes(p.i)), 1));
        shapes[p.k] = { v, index: geo.index.array, edges: new T.EdgesGeometry(geo, 32).attributes.position.array, color: p.c };
      }
      // all parts that move together become one mesh, which keeps the drawing fast
      const lists = {};
      for (const it of last.placed) (lists[groupOf(it)] ??= []).push(it);
      this.root = new T.Group();
      this.groups = {};
      this.solid = new T.MeshLambertMaterial({ vertexColors: true });
      this.lines = new T.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.7 });
      for (const name in lists) {
        const g = (this.groups[name] = new T.Group());
        g.matrixAutoUpdate = false;
        g.add(this.mesh(lists[name], shapes), this.outline(lists[name], shapes));
        this.root.add(g);
      }
      this.axis = {}; // turning axis of every pinion and of the gripper shaft
      for (const it of last.placed) {
        if (it.k === 'pinion' || it.k === 'gripper_pinion') {
          this.axis[it.g] = { p: new T.Vector3(it.m[3], it.m[7], it.m[11]), d: new T.Vector3(it.m[2], it.m[6], it.m[10]).normalize() };
        }
      }
    }

    mesh(items, shapes) {
      let n = 0;
      for (const it of items) n += shapes[it.k].index.length;
      const pos = new Float32Array(n * 3), nor = new Float32Array(n * 3), col = new Uint8Array(n * 3), w = new Float32Array(9);
      let o = 0;
      for (const { k, m } of items) {
        const { v, index, color } = shapes[k];
        for (let i = 0; i < index.length; i += 3) {
          for (let c = 0; c < 3; c++) {
            const a = index[i + c] * 3, x = v[a], y = v[a + 1], z = v[a + 2];
            for (let r = 0; r < 3; r++) w[c * 3 + r] = m[r * 4] * x + m[r * 4 + 1] * y + m[r * 4 + 2] * z + m[r * 4 + 3];
          }
          const ax = w[3] - w[0], ay = w[4] - w[1], az = w[5] - w[2], bx = w[6] - w[0], by = w[7] - w[1], bz = w[8] - w[2];
          let nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
          const len = Math.hypot(nx, ny, nz) || 1;
          nx /= len; ny /= len; nz /= len;
          for (let c = 0; c < 3; c++, o += 3) {
            pos.set(w.subarray(c * 3, c * 3 + 3), o);
            nor[o] = nx; nor[o + 1] = ny; nor[o + 2] = nz;
            for (let r = 0; r < 3; r++) col[o + r] = color[r] * 255;
          }
        }
      }
      const g = new T.BufferGeometry();
      g.setAttribute('position', new T.BufferAttribute(pos, 3));
      g.setAttribute('normal', new T.BufferAttribute(nor, 3));
      g.setAttribute('color', new T.BufferAttribute(col, 3, true));
      const mesh = new T.Mesh(g, this.solid);
      mesh.castShadow = mesh.receiveShadow = true;
      return mesh;
    }

    outline(items, shapes) {
      let n = 0;
      for (const it of items) n += shapes[it.k].edges.length;
      const pos = new Float32Array(n), col = new Uint8Array(n);
      let o = 0;
      for (const { k, m } of items) {
        const { edges: e, color } = shapes[k];
        for (let i = 0; i < e.length; i += 3, o += 3) {
          for (let r = 0; r < 3; r++) {
            pos[o + r] = m[r * 4] * e[i] + m[r * 4 + 1] * e[i + 1] + m[r * 4 + 2] * e[i + 2] + m[r * 4 + 3];
            col[o + r] = color[r] * 255 * 0.45;
          }
        }
      }
      const g = new T.BufferGeometry();
      g.setAttribute('position', new T.BufferAttribute(pos, 3));
      g.setAttribute('color', new T.BufferAttribute(col, 3, true));
      return new T.LineSegments(g, this.lines);
    }

    put(name, matrix) {
      this.groups[name].matrix.copy(matrix);
      this.groups[name].matrixWorldNeedsUpdate = true;
    }

    /** Shows a position. j: {z1, z2, x, yaw, grip} as in the robot software; the rest describes the base. */
    pose(j, base, wheelLeft, wheelRight, casters) {
      const t = Math.atan2(j.z2 - j.z1, DX), s = j.x + DX - DX / Math.cos(t);
      this.root.position.set(base.x, base.y, 0);
      this.root.rotation.z = base.heading;

      const yaw = turn.z(j.yaw * RAD), tilt = turn.y(-t), at = (...m) => m.reduce((a, b) => a.multiply(b), yaw.clone());
      const pinion = (g, m, angle) => { this.put(g, m); this.put(g + ' pinion', m.clone().multiply(turnAbout(this.axis[g].p, this.axis[g].d, angle))); };
      this.put('yaw', yaw);
      this.put('yawpinion', turnAbout(new T.Vector3(YAW_PINION, YAW_PINION, 0), new T.Vector3(0, 0, 1), -4 * j.yaw * RAD));
      pinion('Z1', at(move(0, 0, j.z1 - REST.z1)), -(j.z1 - REST.z1) / PINION_R);
      pinion('Z2', at(move(0, 0, j.z2 - REST.z2)), -(j.z2 - REST.z2) / PINION_R);
      pinion('Xr', at(move(-DX / 2, 0, j.z1), tilt, move(DX / 2, 0, -REST.z1)), -(j.x - REST.s) / PINION_R);
      this.put('Xf', at(move(DX / 2, 0, j.z2), tilt, move(-DX / 2, 0, -REST.z2)));
      const arm = at(move(DX / 2, 0, j.z2), tilt, move(s - REST.s - DX / 2, 0, -REST.z2));
      this.put('arm', arm);
      this.put('gripper shaft', arm.clone().multiply(turnAbout(this.axis.arm.p, this.axis.arm.d, -j.grip / 10.5)));
      this.put('fingerR', arm.clone().multiply(move(0, -j.grip, 0)));
      this.put('fingerL', arm.clone().multiply(move(0, j.grip, 0)));

      const wheelAxis = (y) => new T.Vector3(-140, y, 40), side = new T.Vector3(0, 1, 0);
      this.put('wheel left', turnAbout(wheelAxis(133), side, wheelLeft));
      this.put('wheel right', turnAbout(wheelAxis(-133), side, wheelRight));
      casters.forEach((c, k) => {
        const name = k ? 'right' : 'left', y = k ? -100 : 100;
        const fork = turnAbout(new T.Vector3(140, y, 0), new T.Vector3(0, 0, 1), c.angle);
        this.put('caster ' + name, fork);
        this.put('caster wheel ' + name, fork.clone().multiply(turnAbout(new T.Vector3(120, y, 28), side, c.roll)));
      });
    }
  }
  return RobotView;
})();
