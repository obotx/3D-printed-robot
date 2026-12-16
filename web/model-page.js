'use strict';
/* Rack robot 3D model: lengths in mm, angles in degrees. Every part is a group that moves with its axis. */
{
  const $ = (s) => document.querySelector(s),
    D = Math.PI / 180,
    RED = matchMedia('(prefers-reduced-motion:reduce)').matches;
  const NAMES = {
    beam_segment: 'Rack beam, used for both masts and the arm',
    beam_segment_short: 'Short rack beam, rear end of the arm',
    joint_key: 'Key between two beams',
    joint_key_short: 'Key between arm and gripper',
    plate_a: 'Carriage plate, motor side',
    plate_b_mast: 'Mast carriage plate with pivot housing',
    plate_b_arm: 'Arm carriage plate with pivot journal',
    pivot_cap: 'Pivot cap',
    pivot_spacer: 'Pivot spacer ring',
    roller_ring: 'Roller spacer ring',
    roller_tube: 'Roller spacer tube',
    pinion_hub: 'Pinion hub on the motor',
    pinion: 'Rack pinion, 16 teeth',
    pinion_spacer: 'Pinion spacer',
    arm_tail: 'Arm tail with motor seat',
    shaft_hub: 'Gripper shaft hub',
    gripper_body: 'Gripper body',
    gripper_cover: 'Gripper cover',
    gripper_bar: 'Toothed finger bar',
    finger: 'Finger',
    finger_pad: 'Soft finger pad',
    gripper_pinion: 'Gripper pinion, 14 teeth',
    camera_bracket: 'Camera bracket',
    turntable: 'Turntable with spindle',
    yaw_gear: 'Rotation gear, 104 teeth',
    spindle_spacer: 'Spindle spacer tube',
    yaw_pinion: 'Rotation pinion, 26 teeth',
    core: 'Base core with bearing seats',
    base_front_left: 'Base box, front left',
    base_front_right: 'Base box, front right',
    base_rear_left: 'Base box, rear left',
    base_rear_right: 'Base box, rear right',
    lid_front_left: 'Lid, front left',
    lid_front_right: 'Lid, front right',
    lid_rear_left: 'Lid, rear left',
    lid_rear_right: 'Lid, rear right',
    belly_cover: 'Cover under the rotation gear',
    estop_collar: 'Stop button collar',
    drive_bracket_left: 'Drive bracket, left',
    drive_bracket_right: 'Drive bracket, right',
    wheel: 'Drive wheel',
    tyre: 'Drive wheel tyre',
    caster_fork: 'Swivel wheel fork',
    caster_spacer: 'King pin spacer',
    caster_wheel: 'Swivel wheel',
    caster_tyre: 'Swivel wheel tyre',
    caster_axle_spacer: 'Swivel wheel axle spacer',
    top_bridge: 'Top bridge',
    bumper: 'Lower end stop',
    motor: 'Brushless motor, RobStride EduLite 05',
    motor_disc: 'Motor output disc',
    b625: 'Ball bearing 625, 5 × 16 × 5 mm',
    b626: 'Ball bearing 626, 6 × 19 × 6 mm',
    b608: 'Ball bearing 608, 8 × 22 × 7 mm',
    b6808: 'Ball bearing 6808, 40 × 52 × 7 mm',
    b6814: 'Ball bearing 6814, 70 × 90 × 10 mm',
    m5x60: 'Screw M5 × 60',
    m5x20: 'M5 pin, 20 mm',
    m5x50: 'Screw M5 × 50',
    m5x35: 'Screw M5 × 35',
    m8x50: 'Screw M8 × 50',
    m5nut: 'Nut M5',
    m6nut: 'Nut M6',
    m8nut: 'Nut M8',
    rod_mast: 'Threaded rod M5, 796 mm',
    rod_arm: 'Threaded rod M5, 556 mm',
    rod_spindle: 'Threaded rod M5, 170 mm',
    shaft_m6: 'Threaded rod M6, 598 mm',
    battery: 'Battery 12.8 V 7 Ah',
    pi: 'Raspberry Pi with CAN HAT',
    estop: 'Stop button, 22 mm',
    camera: 'USB camera board',
  };
  const AX = [
    ['z1', 'Z1, rear carriage', 305, 910, 'mm'],
    ['z2', 'Z2, front carriage', 305, 910, 'mm'],
    ['s', 'X, arm extension', 62, 345, 'mm'],
    ['yaw', 'Column rotation', -160, 160, '°'],
    ['grip', 'Gripper opening', 0, 60, 'mm'],
  ];
  const PRE = [
    ['Level arm', { z1: 560, z2: 560, s: 300, yaw: 0, grip: 50 }],
    ['Tilted arm', { z1: 480, z2: 595, s: 290, yaw: 0, grip: 50 }],
    ['Column turned', { z1: 720, z2: 780, s: 240, yaw: -140, grip: 20 }],
    ['Reaching down', { z1: 452, z2: 380, s: 323, yaw: 0, grip: 60 }],
    ['Parked', { z1: 306, z2: 306, s: 185, yaw: 0, grip: 0 }],
  ];
  const P = { ...PRE[0][1] };
  let goal = { ...P },
    ref,
    groups = {},
    byKey = {},
    sel = null,
    scene,
    cam,
    ren,
    ctl,
    dirty = 1, // the picture has to be drawn again
    moved = 1, // the parts have to be put in new places
    info = {};
  for (const [k, t, a, b, u] of AX) {
    const d = document.createElement('div');
    d.innerHTML = `<label for="r_${k}">${t}<output id="v_${k}"></output></label><input type="range" id="r_${k}" min="${a}" max="${b}" step="1">`;
    $('#sl').append(d);
    $('#r_' + k).oninput = (e) => {
      setAxis(k, +e.target.value);
    };
  }
  PRE.forEach(([t, p], i) => {
    const b = document.createElement('button');
    b.textContent = t;
    b.id = 'p_' + i;
    b.onclick = () => {
      goal = { ...p };
      if (RED) Object.assign(P, p); // no animation
      mark();
      moved = 1;
    };
    $('#pre').append(b);
  });
  /** Marks the preset button that fits the current target. */
  const mark = () =>
    PRE.forEach(([t, p], i) =>
      $('#p_' + i).setAttribute(
        'aria-pressed',
        Object.keys(p).every((k) => Math.abs(goal[k] - p[k]) < 0.5),
      ),
    );
  /** Moves one axis. The carriages may differ by at most 120 mm (45 degrees), and the arm must stay in both of them. */
  function setAxis(k, v) {
    goal = { ...goal, [k]: v };
    if (k == 'z1' || k == 'z2') {
      const o = k == 'z1' ? 'z2' : 'z1',
        d = goal[o] - v;
      if (Math.abs(d) > 120) goal[o] = v + Math.sign(d) * 120;
    }
    const t = Math.atan2(goal.z2 - goal.z1, 120),
      m = 527.79 - 120 / Math.cos(t) - 62;
    if (goal.s > m) goal.s = m;
    Object.assign(P, goal); // the robot follows the slider directly
    mark();
    moved = 1;
  }
  const ARM = [
    [99, 16, 16],
    [40, 25, 25],
    [0, 29, 53],
    ...Array.from({ length: 10 }, (_, i) => [-50 * (i + 1), 30, 28]),
    [-527.79, 30, 28],
    [-562, 28, 28],
    [-608, 28, 42],
  ];
  /** The same checks as in the robot software: returns the reason why a position is not allowed, or ''. */
  function blocked() {
    const t = Math.atan2(P.z2 - P.z1, 120),
      c = Math.cos(t),
      n = Math.sin(t),
      lo = Math.min(P.z1, P.z2);
    if (lo - 64 * c - 46 * Math.abs(n) < 228) return 'the carriage is too low for this tilt';
    for (const [a, b, u] of ARM) {
      const d = P.s + a,
        r = 60 + d * c,
        z = P.z2 + d * n,
        l = z - b / c,
        h = z + u / c;
      if (l < 12) return 'the arm would touch the floor';
      if (Math.abs(r) < 250 && l < 242) return 'the arm would touch the base';
      if (Math.abs(r) < 160 && h > 974) return 'the arm would touch the top bridge';
    }
    return '';
  }
  /** Writes the axis values and the gripper position into the panel. */
  function show() {
    const w = blocked();
    $('#why').textContent = w ? `The control software does not allow this position: ${w}.` : '';
    for (const [k, , , , u] of AX) {
      const r = $('#r_' + k);
      if (document.activeElement !== r || r.value != Math.round(P[k])) r.value = P[k];
      $('#v_' + k).textContent = Math.round(P[k]) + ' ' + u;
    }
    const t = Math.atan2(P.z2 - P.z1, 120),
      L = P.s + 85;
    $('#o_h').textContent = Math.round(P.z2 + L * Math.sin(t)) + ' mm';
    $('#o_r').textContent = Math.round(60 + L * Math.cos(t)) + ' mm';
    $('#o_t').textContent = (t / D).toFixed(0).replace('-0', '0') + '°';
  }
  /** The model data stands in this file, in the script block with id "model". */
  async function load() {
    await Promise.race([document.fonts.ready, new Promise((r) => setTimeout(r, 800))]);
    await new Promise((r) => setTimeout(r, 30)); // first show the page, then prepare the model
    return JSON.parse($('#model').textContent);
  }
  const bytes = (b) => {
    const s = atob(b),
      a = new Uint8Array(s.length);
    for (let i = 0; i < s.length; i++) a[i] = s.charCodeAt(i);
    return a.buffer;
  };
  /** Builds the 3D scene from the part shapes and their places. */
  function build(data) {
    const T = THREE;
    scene = new T.Scene();
    cam = new T.PerspectiveCamera(30, 1, 50, 9000);
    cam.up.set(0, 0, 1);
    ren = new T.WebGLRenderer({ antialias: true, alpha: true });
    ren.setPixelRatio(Math.min(devicePixelRatio, 2));
    $('#view').prepend(ren.domElement);
    ren.domElement.tabIndex = 0;
    ren.domElement.setAttribute('aria-label', '3D view of the robot');
    scene.add(new T.HemisphereLight(0xffffff, 0x8fa0b5, 0.85));
    const l = new T.DirectionalLight(0xffffff, 0.62);
    l.position.set(900, -1400, 1900);
    scene.add(l);
    const l2 = new T.DirectionalLight(0xffffff, 0.22);
    l2.position.set(-900, 900, 600);
    scene.add(l2);
    const g = new T.Mesh(
      new T.CircleGeometry(620, 72),
      new T.MeshBasicMaterial({ color: 0x7f93ad, transparent: true, opacity: 0.16, depthWrite: false }),
    );
    scene.add(g);
    const last = data.pop(),
      geo = {};
    ref = last.ref;
    for (const p of data) {
      const q = new Uint16Array(bytes(p.v)),
        v = new Float32Array(q.length);
      for (let i = 0; i < q.length; i++) v[i] = p.o[i % 3] + q[i] * p.s;
      const ix = p.w == 2 ? new Uint16Array(bytes(p.i)) : new Uint32Array(bytes(p.i));
      let G = new T.BufferGeometry();
      G.setAttribute('position', new T.BufferAttribute(v, 3));
      G.setIndex(new T.BufferAttribute(ix, 1));
      const E = new T.EdgesGeometry(G, 32);
      G = G.toNonIndexed();
      G.computeVertexNormals();
      geo[p.k] = {
        G,
        E,
        mat: new T.MeshLambertMaterial({ color: new T.Color(...p.c).convertSRGBToLinear ? new T.Color(...p.c) : 0x888888 }),
        line: new T.LineBasicMaterial({ color: new T.Color(...p.c.map((c) => c * 0.45)), transparent: true, opacity: 0.75 }),
      };
      info[p.k] = p;
    }
    const spin = { pinion: 1, pinion_hub: 1, pinion_spacer: 1, motor_disc: -1, m5x50: -1 };
    for (const it of last.placed) {
      const a = geo[it.k],
        m = new T.Matrix4().set(...it.m, 0, 0, 0, 1),
        o = new T.Group();
      o.matrixAutoUpdate = false;
      o.matrix.copy(m);
      o.add(new T.Mesh(a.G, a.mat), new T.LineSegments(a.E, a.line));
      o.userData = { k: it.k, m0: m, mat: a.mat, spin: 'Z1 Z2 Xr'.includes(it.g) ? spin[it.k] || 0 : 0, g: it.g };
      (groups[it.g] ??= (() => {
        const x = new T.Group();
        x.matrixAutoUpdate = false;
        scene.add(x);
        return x;
      })()).add(o);
      (byKey[it.k] ??= []).push(o);
    }
    ctl = new T.OrbitControls(cam, ren.domElement);
    ctl.enablePan = true;
    ctl.minDistance = 250;
    ctl.maxDistance = 5200;
    ctl.maxPolarAngle = 1.72;
    ctl.enableDamping = !RED;
    ctl.addEventListener('change', () => (dirty = 1));
    view();
    const el = ren.domElement,
      ray = new T.Raycaster();
    let dn;
    el.addEventListener('pointerdown', (e) => (dn = [e.clientX, e.clientY]));
    el.addEventListener('pointerup', (e) => {
      if (!dn || Math.hypot(e.clientX - dn[0], e.clientY - dn[1]) > 5) return;
      const b = el.getBoundingClientRect();
      ray.setFromCamera(new T.Vector2(((e.clientX - b.left) / b.width) * 2 - 1, 1 - ((e.clientY - b.top) / b.height) * 2), cam);
      const h = ray.intersectObjects(scene.children, true).find((x) => x.object.isMesh && x.object.parent.userData.k && vis(x.object));
      pick(h ? h.object.parent.userData.k : null);
    });
    const ro = new ResizeObserver(size);
    ro.observe($('#view'));
    size();
    for (const k of Object.keys(info)
      .filter((k) => info[k].p)
      .sort((a, b) => NAMES[a].localeCompare(NAMES[b]))) {
      const li = document.createElement('li'),
        b = document.createElement('button'),
        s = document.createElement('span'),
        c = document.createElement('span');
      s.textContent = NAMES[k];
      c.textContent = info[k].q + ' ×';
      b.append(s, c);
      b.dataset.k = k;
      b.onclick = () => pick(sel == k ? null : k);
      li.append(b);
      $('#list').append(li);
    }
  }
  const vis = (o) => {
    for (let x = o; x; x = x.parent) if (!x.visible) return false;
    return true;
  };
  /** Standard view. */
  function view() {
    const w = $('#view').clientWidth,
      h = $('#view').clientHeight,
      n = w / h < 0.9;
    const z = n ? 1.02 : 1.05;
    cam.position.set(1250 * z, -2350 * z, 1080 * z);
    ctl.target.set(n ? 110 : 70, 0, n ? 500 : 552);
    ctl.update();
  }
  function size() {
    const w = $('#view').clientWidth,
      h = $('#view').clientHeight;
    if (!w || !h) return;
    ren.setSize(w, h);
    cam.aspect = w / h;
    cam.fov = w / h < 1 ? (30 / Math.max(0.55, w / h)) * 0.92 : 30;
    cam.updateProjectionMatrix();
    dirty = 1;
  }
  /** Highlights a part and shows its print data. */
  function pick(k) {
    sel = k;
    for (const q in byKey)
      for (const o of byKey[q]) {
        const on = q == k;
        if (on && !o.userData.hi) {
          o.userData.hi = new THREE.MeshLambertMaterial({ color: 0xffc233, emissive: 0x6b3d00 });
        }
        o.children[0].material = on ? o.userData.hi : o.userData.mat;
      }
    document.querySelectorAll('#list button').forEach((b) => b.setAttribute('aria-pressed', b.dataset.k == k));
    const i = $('#info');
    i.hidden = !k;
    if (k) {
      const p = info[k];
      i.textContent = '';
      const b = document.createElement('b');
      b.textContent = NAMES[k] || k;
      i.append(b);
      const add = (t) => {
        const s = document.createElement('span');
        s.textContent = t;
        i.append(s);
      };
      if (p.p) {
        add(`File ${k}.stl, print ${p.q} ×`);
        add(`${p.mat}, ${p.wl} walls, ${p.inf} % infill, about ${p.g < 10 ? p.g.toFixed(1) : Math.round(p.g)} g each`);
        add(`On the bed: ${Math.round(p.x)} × ${Math.round(p.y)} mm, ${Math.round(p.z)} mm high, no supports`);
      } else add('Bought part');
    }
    dirty = 1;
  }
  /** Puts all moving groups in the place that belongs to the axis values in P. */
  function place() {
    const T = THREE,
      M = T.Matrix4,
      r = ref,
      t = Math.atan2(P.z2 - P.z1, r.DX),
      op = P.grip / 2,
      Y = new M().makeRotationZ(P.yaw * D),
      tr = (x, y, z) => new M().makeTranslation(x, y, z),
      ry = new M().makeRotationY(-t),
      set = (g, m) => {
        if (groups[g]) {
          groups[g].matrix.copy(m);
          groups[g].matrixWorldNeedsUpdate = true;
        }
      };
    set('yaw', Y);
    set('Z1', Y.clone().multiply(tr(0, 0, P.z1 - r.z1)));
    set('Z2', Y.clone().multiply(tr(0, 0, P.z2 - r.z2)));
    const a = 97.55 / Math.SQRT2;
    set(
      'yawpinion',
      tr(a, a, 0)
        .multiply(new M().makeRotationZ(-4 * P.yaw * D))
        .multiply(tr(-a, -a, 0)),
    );
    const f = Y.clone()
      .multiply(tr(r.DX / 2, 0, P.z2))
      .multiply(ry);
    set('Xf', f.clone().multiply(tr(-r.DX / 2, 0, -r.z2)));
    set(
      'Xr',
      Y.clone()
        .multiply(tr(-r.DX / 2, 0, P.z1))
        .multiply(ry)
        .multiply(tr(r.DX / 2, 0, -r.z1)),
    );
    const arm = f.clone().multiply(tr(P.s - r.s - r.DX / 2, 0, -r.z2));
    set('arm', arm);
    set('fingerR', arm.clone().multiply(tr(0, -op, 0)));
    set('fingerL', arm.clone().multiply(tr(0, op, 0)));
    const ph = { Z1: -(P.z1 - r.z1) / r.RP, Z2: -(P.z2 - r.z2) / r.RP, Xr: -(P.s + r.DX / Math.cos(t) - r.DX - r.s) / r.RP };
    for (const k of ['pinion', 'pinion_hub', 'pinion_spacer', 'motor_disc', 'm5x50'])
      for (const o of byKey[k] || [])
        if (o.userData.spin) {
          o.matrix.copy(o.userData.m0).multiply(new M().makeRotationZ(o.userData.spin * ph[o.userData.g]));
          o.matrixWorldNeedsUpdate = true;
        }
    for (const o of byKey.gripper_pinion || []) {
      o.matrix.copy(o.userData.m0).multiply(new M().makeRotationZ(-op / 10.5));
      o.matrixWorldNeedsUpdate = true;
    }
    show();
  }
  /** Draws one frame and moves the axes smoothly towards their targets. */
  function tick() {
    requestAnimationFrame(tick);
    let mv = 0;
    for (const k in P) {
      const d = goal[k] - P[k];
      if (Math.abs(d) > 0.02) {
        P[k] += d * 0.12;
        mv = 1;
      } else if (d) {
        P[k] = goal[k];
        mv = 1;
      }
    }
    if (mv || moved) {
      moved = 0;
      place();
      dirty = 1;
    }
    ctl.update();
    if (dirty) {
      dirty = 0;
      ren.render(scene, cam);
    }
  }
  const flip = (id, f) =>
    ($(id).onclick = (e) => {
      const on = e.currentTarget.getAttribute('aria-pressed') != 'true';
      e.currentTarget.setAttribute('aria-pressed', on);
      f(on);
      dirty = 1;
    });
  let open = 0,
    only = 0;
  const upd = () => {
    for (const k in byKey) {
      const h = (open && /^lid_|estop/.test(k)) || (only && !info[k].p);
      byKey[k].forEach((o) => (o.visible = !h));
    }
    for (const g in groups) groups[g].visible = !open || g == 'base' || g == 'yawpinion';
  };
  flip('#t_lid', (on) => {
    open = on;
    upd();
    if (on) {
      const n = $('#view').clientWidth / $('#view').clientHeight < 0.9 ? 1.15 : 1;
      cam.position.set(-560 * n, -860 * n, 1250 * n);
      ctl.target.set(0, 0, 110);
      ctl.update();
    } else view();
  });
  flip('#t_buy', (on) => {
    only = on;
    upd();
  });
  mark();
  show();
  load()
    .then((d) => {
      build(d);
      $('#wait').remove();
      place();
      tick();
      window.ready = 1;
    })
    .catch((e) => {
      $('#wait').textContent = e.message || 'This browser cannot show the 3D model (WebGL is off).';
    });
}
