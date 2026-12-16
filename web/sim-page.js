'use strict';
/* Rack robot simulation, part 3: scene, buttons and torque chart. */
{
  const $ = (s) => document.querySelector(s);
  const { C, RAD, STANDS, CAN, FOOT_R, TOP_R, TOP_T, POST_R, weightSize, toPose } = RackRobot;
  const T = THREE, DARK = matchMedia('(prefers-color-scheme: dark)').matches;
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const whole = (v) => String(Math.round(v)).replace('-0', '0');

  let sim = new RackRobot.Simulation(), speed = 1, paused = false;

  // ------------------------------------------------------------------------------------------------ 3D scene
  let scene, camera, renderer, controls, sun, robot, can, cube, stands;
  const standRed = new T.Color(0xd0362e), standGrey = new T.Color(0xb9c5d3);

  function withEdges(geometry, material, dark) {
    const m = new T.Mesh(geometry, material);
    m.castShadow = m.receiveShadow = true;
    m.add(new T.LineSegments(new T.EdgesGeometry(geometry, 30), new T.LineBasicMaterial({ color: dark })));
    return m;
  }

  /** Grid with 10 cm squares that fades out towards the edge. */
  function floorGrid() {
    const pos = [], col = [], R = 2600, c = DARK ? [0.55, 0.65, 0.8] : [0.45, 0.55, 0.68];
    const point = (x, y, strong) => { pos.push(x, y, 0); col.push(...c, Math.max(0, 1 - Math.hypot(x, y) / R) * (strong ? 0.6 : 0.26)); };
    for (let a = -R; a <= R; a += 100) {
      for (let b = -R; b < R; b += 200) {
        const strong = a % 500 === 0;
        point(a, b, strong); point(a, b + 200, strong); point(b, a, strong); point(b + 200, a, strong);
      }
    }
    const g = new T.BufferGeometry();
    g.setAttribute('position', new T.Float32BufferAttribute(pos, 3));
    g.setAttribute('color', new T.Float32BufferAttribute(col, 4));
    return new T.LineSegments(g, new T.LineBasicMaterial({ vertexColors: true, transparent: true, depthWrite: false }));
  }

  /** A stand: a round top for the can, a post and a round foot. */
  function buildStand({ x, y, z }) {
    const g = new T.Group(), material = new T.MeshLambertMaterial({ color: standGrey }), top = z - CAN.length / 2;
    const disc = (r, z0, z1) => { const m = withEdges(new T.CylinderGeometry(r, r, z1 - z0, 48), material, 0x5f7188); m.rotation.x = Math.PI / 2; m.position.z = (z0 + z1) / 2; g.add(m); };
    disc(FOOT_R, 0, 10);
    disc(POST_R, 10, top - TOP_T);
    disc(TOP_R, top - TOP_T, top);
    g.position.set(x, y, 0);
    g.userData.material = material;
    return g;
  }

  /** The can stands upright: its axis is the z axis of the group. */
  function buildCan() {
    const label = document.createElement('canvas');
    label.width = 1024; label.height = 448;
    const d = label.getContext('2d');
    d.fillStyle = '#f3b71d'; d.fillRect(0, 0, 1024, 448);
    d.fillStyle = '#14263f'; d.font = '600 125px Barlow, "Segoe UI", sans-serif'; d.textAlign = 'center'; d.textBaseline = 'middle';
    for (const x of [171, 512, 853]) d.fillText('500 g', x, 224);
    d.fillRect(0, 0, 1024, 34); d.fillRect(0, 414, 1024, 34);
    const side = new T.MeshLambertMaterial({ map: new T.CanvasTexture(label) }), end = new T.MeshLambertMaterial({ color: 0xd9dfe6 });
    side.map.anisotropy = 4;
    const m = new T.Mesh(new T.CylinderGeometry(CAN.r, CAN.r, CAN.length, 48), [side, end, end]);
    m.castShadow = m.receiveShadow = true;
    m.rotation.x = Math.PI / 2;
    const g = new T.Group();
    g.add(m);
    return g;
  }

  function buildScene(data) {
    scene = new T.Scene();
    camera = new T.PerspectiveCamera(30, 1, 50, 12000);
    camera.up.set(0, 0, 1);
    renderer = new T.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = T.PCFSoftShadowMap;
    const el = renderer.domElement;
    el.tabIndex = 0;
    el.setAttribute('role', 'img');
    el.setAttribute('aria-label', '3D view of the simulated robot');
    $('#view').prepend(el);

    scene.add(new T.HemisphereLight(0xffffff, 0x8fa0b5, 0.82));
    sun = new T.DirectionalLight(0xffffff, 0.62);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -1150, right: 1150, top: 1150, bottom: -1150, near: 400, far: 4600 });
    sun.shadow.bias = -0.0006;
    sun.shadow.normalBias = 1.5;
    const fill = new T.DirectionalLight(0xffffff, 0.2);
    fill.position.set(-900, 900, 600);
    scene.add(sun, sun.target, fill);

    const shade = new T.Mesh(new T.PlaneGeometry(9000, 9000), new T.ShadowMaterial({ opacity: DARK ? 0.5 : 0.17 }));
    shade.receiveShadow = true;
    shade.position.z = -0.5;
    scene.add(shade, floorGrid());

    robot = new RobotView(data);
    stands = STANDS.map(buildStand);
    can = buildCan();
    cube = withEdges(new T.BoxGeometry(1, 1, 1), new T.MeshLambertMaterial({ color: 0xaab4c0 }), 0x4d5866);
    scene.add(robot.root, ...stands, can, cube);

    controls = new T.OrbitControls(camera, el);
    controls.enableDamping = true;
    controls.minDistance = 350;
    controls.maxDistance = 6500;
    controls.maxPolarAngle = 1.56;
    controls.addEventListener('change', () => { redraw = true; });
    resize();
    resetView();
    new ResizeObserver(resize).observe($('#view'));
  }

  const follow = { x: 0, y: 0 }; // the camera moves along with the robot
  function resetView() {
    const b = sim.plant.base, x = b.x + 170, y = b.y - 60, z = 538;
    follow.x = b.x; follow.y = b.y;
    controls.target.set(x, y, z);
    camera.position.set(x - 1000, y - 3150, z + 900);
    controls.update();
    redraw = true;
  }
  function resize() {
    const w = $('#view').clientWidth, h = $('#view').clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h);
    camera.aspect = w / h;
    camera.fov = 24 * Math.max(1, Math.min(2.2, 1.35 / camera.aspect)); // narrow windows get a wider view
    camera.updateProjectionMatrix();
    redraw = true;
  }

  let redraw = true, lastKey = '';
  /** Copies the simulated state into the scene. Returns true when something has moved. */
  function showState(dt) {
    const p = sim.plant, w = sim.world, c = w.can, j = p.joints(), g = w.tcp();
    const key = [j.z1, j.z2, j.x, j.yaw, j.grip, p.base.x, p.base.y, p.base.heading, p.m.wheel_l.pos, c.x, c.y, c.z, w.weight, p.casters[0].angle].map((v) => v.toFixed(2)).join();
    const touched = w.contact();
    $('#touch').hidden = touched === null;
    if (touched !== null) setText($('#touch'), touched === 'can' ? 'The robot touches the can' : 'The robot touches a stand');
    stands.forEach((s, k) => s.userData.material.color.copy(k === touched ? standRed : standGrey));
    const dx = p.base.x - follow.x, dy = p.base.y - follow.y;
    if (Math.hypot(dx, dy) > 0.05) {
      const f = Math.min(1, dt * 4), mx = dx * f, my = dy * f;
      follow.x += mx; follow.y += my;
      controls.target.x += mx; controls.target.y += my; camera.position.x += mx; camera.position.y += my;
      redraw = true;
    }
    if (key === lastKey) return;
    lastKey = key;
    redraw = true;
    robot.pose(j, p.base, p.m.wheel_l.pos, p.m.wheel_r.pos, p.casters);
    can.position.set(c.x, c.y, c.z);
    can.rotation.set(0, -c.lean * RAD, c.yaw * RAD, 'ZYX');
    const size = weightSize(w.weight);
    cube.visible = size > 0;
    if (size) {
      cube.position.set(g.x, g.y, g.z);
      cube.rotation.set(0, -g.tilt * RAD, g.yaw * RAD, 'ZYX');
      cube.scale.setScalar(size);
    }
    sun.position.set(p.base.x + 900, p.base.y - 1400, 1900);
    sun.target.position.set(p.base.x + 150, p.base.y, 300);
  }

  /** Puts the axis names next to the moving parts. */
  function placeTags() {
    const el = $('#tags');
    if (el.hidden) return;
    const p = sim.plant, j = p.joints(), g = sim.world.tcp(), a = p.base.heading + j.yaw * RAD, w = $('#view').clientWidth, h = $('#view').clientHeight;
    const at = (x, y, z) => [p.base.x + x * Math.cos(a) - y * Math.sin(a), p.base.y + x * Math.sin(a) + y * Math.cos(a), z];
    const along = -160; // the X label sits 160 mm behind the finger centre, below the arm
    const spots = { Z1: at(-140, -72, j.z1 + 95), Z2: at(140, 72, j.z2 + 95), X: [0, 1, 2].map((i) => [g.x, g.y, g.z][i] + along * g.e[i] - 62 * g.n[i]), TCP: [g.x, g.y, g.z] };
    const px = {};
    for (const name in spots) {
      const v = new T.Vector3(...spots[name]).project(camera);
      px[name] = { x: ((v.x + 1) / 2) * w, y: ((1 - v.y) / 2) * h, z: v.z };
    }
    const gap = px.Z2.x - px.Z1.x; // keep Z1 and Z2 apart when one mast hides the other
    if (Math.abs(gap) < 56) { const add = (56 - Math.abs(gap)) / 2, s = gap < 0 ? -1 : 1; px.Z1.x -= s * add; px.Z2.x += s * add; }
    for (const tag of el.children) {
      const name = tag.dataset.t, { x, y, z } = px[name];
      tag.style.transform = `translate(${x.toFixed(1)}px,${y.toFixed(1)}px)` + (name === 'TCP' ? '' : ' translate(-50%,-50%)');
      tag.style.visibility = z < 1 && x > 8 && x < w - 8 && y > 8 && y < h - 8 ? 'visible' : 'hidden';
    }
  }

  // ------------------------------------------------------------------------------------------------ panel
  const SLIDERS = { // name, unit, smallest and largest value, step, display factor
    height: ['Height of the gripper', 'mm', C.H_MIN, C.H_MAX, 5, 1],
    reach: ['Reach from the column', 'mm', C.REACH_MIN + 3, C.REACH_MAX, 5, 1],
    tilt: ['Arm tilt', '°', -45, 45, 1, 1],
    yaw: ['Column rotation', '°', -160, 160, 1, 1],
    grip: ['Gripper opening', 'mm', 0, 60, 1, 2],
  };
  const PRESETS = [
    ['Level', { height: 560, reach: 440, tilt: 0 }],
    ['Tilted up', { height: 900, reach: 330, tilt: 43 }],
    ['Tilted down', { height: 170, reach: 410, tilt: -31 }],
  ];
  const HINTS = {
    'a carriage would hit its lower stop': 'a carriage would hit its lower stop. Raise the gripper or reduce the tilt first.',
    'a carriage would hit its upper stop': 'a carriage would hit its upper stop. Lower the gripper or reduce the tilt first.',
    'reach limit': `the reach ends at ${C.REACH_MAX} mm.`,
    'arm travel limit': 'the arm cannot move that far in or out.',
    'too low for this tilt': 'the carriages are too low for this tilt. Raise the gripper first.',
    'the arm would touch the base': 'the arm would touch the base. Raise the gripper or reduce the tilt first.',
    'the arm would touch the floor': 'the arm would touch the floor. Raise the gripper or reduce the tilt first.',
    'the arm would touch the top bridge': 'the arm would touch the top bridge. Lower the gripper or reduce the tilt first.',
  };
  let refusedUntil = 0;
  function refuse(why) {
    $('#why').textContent = why ? `Not possible: ${HINTS[why] || why + '.'}` : '';
    refusedUntil = why ? performance.now() + 6000 : 0;
  }
  /** New target from a slider or a preset. A running demo is stopped first. */
  function command(change) {
    if (sim.robot.state !== 'ready') return refuse('press Home first');
    if (sim.job) { sim.cancel(); sim.robot.stop(); sim.robot.say('Ready'); }
    refuse(sim.robot.goto(change));
  }

  for (const [key, [name, unit, min, max, step, factor]] of Object.entries(SLIDERS)) {
    const div = document.createElement('div');
    div.innerHTML = `<label for="r_${key}">${name}<output id="v_${key}"></output></label><input type="range" id="r_${key}" min="${min}" max="${max}" step="${step}">`;
    $('#sliders').append(div);
    const r = $('#r_' + key);
    r.oninput = () => { r.dataset.drag = '1'; r.dataset.v = ''; command({ [key]: r.value / factor }); };
    r.onchange = r.onblur = () => { delete r.dataset.drag; };
  }
  PRESETS.forEach(([name, pose]) => {
    const b = document.createElement('button');
    b.textContent = name;
    b.onclick = () => command(pose);
    $('#presets').append(b);
  });

  $('#demo').onclick = () => { refuse(null); sim.demo(); };
  $('#stop').onclick = () => { held = null; sim.stop(); };
  $('#home').onclick = () => { refuse(null); sim.home(); };
  $('#park').onclick = () => { refuse(sim.park()); };
  $('#reset').onclick = () => { sim = new RackRobot.Simulation(); samples.length = 0; refuse(null); resetView(); };
  $('#cut').onclick = () => { if (sim.plant.power) sim.cutPower(); else sim.release(); };
  $('#look').onclick = resetView;
  const toggle = (id, f) => { $(id).onclick = (e) => { const on = e.currentTarget.getAttribute('aria-pressed') !== 'true'; e.currentTarget.setAttribute('aria-pressed', on); f(on); redraw = true; }; };
  toggle('#fast', (on) => { speed = on ? 3 : 1; });
  toggle('#names', (on) => { $('#tags').hidden = !on; });
  for (const b of $('#weights').children) {
    b.onclick = () => {
      const kg = +b.dataset.kg, r = sim.robot;
      if (sim.world.can.held) return refuse('the gripper already holds the can');
      sim.world.weight = kg;
      if (kg) { sim.plant.set({ grip: weightSize(kg) / 2 }); if (r.state === 'ready') { r.cur.grip = r.target.grip = weightSize(kg) / 2; } }
      refuse(null);
    };
  }

  // driving: hold a button or a key
  let held = null;
  const keys = { w: [1, 0], s: [-1, 0], a: [0, 1], d: [0, -1] };
  const padOf = ([v, w]) => [...document.querySelectorAll('#pad button')].find((b) => +b.dataset.v === v && +b.dataset.w === w);
  function hold(dir) {
    if (sim.job && sim.robot.state === 'ready') { sim.cancel(); sim.robot.stop(); sim.robot.say('Ready'); }
    if (sim.robot.state !== 'ready') return refuse('press Home first');
    held = dir;
  }
  for (const b of document.querySelectorAll('#pad button')) {
    const dir = [+b.dataset.v, +b.dataset.w];
    b.onpointerdown = (e) => { b.setPointerCapture(e.pointerId); hold(dir); };
    b.onpointerup = b.onpointercancel = () => { held = null; };
    b.onblur = () => { if (held === dir) held = null; }; // pressing the next button takes the focus away from this one
    b.onkeydown = (e) => { if ((e.key === ' ' || e.key === 'Enter') && !e.repeat) { e.preventDefault(); hold(dir); } };
    b.onkeyup = () => { held = null; };
    b.oncontextmenu = (e) => e.preventDefault();
  }
  addEventListener('keydown', (e) => { const d = keys[e.key.toLowerCase()]; if (d && !e.repeat && !e.ctrlKey && !e.metaKey && !e.altKey) hold(d); });
  addEventListener('keyup', (e) => { if (keys[e.key.toLowerCase()]) held = null; });
  addEventListener('blur', () => { held = null; });

  const setText = (el, text) => { if (el.textContent !== text) el.textContent = text; };
  function showPanel(now) {
    const r = sim.robot, p = sim.plant, ready = r.state === 'ready', pose = toPose(p.joints()), cut = !p.power;
    if (!ready) held = null; // a button that was held down during a stop must not start the drive later
    let text = r.message;
    if (cut) text = 'Motor power is off: the arm sinks';
    else if (r.state === 'connected' && !sim.job) text += '. Press Home to continue';
    else if (ready && !sim.job && (r.busy() || Math.hypot(...r.driveNow) > 1)) text = r.blocked && r.busy() ? 'Waiting: ' + r.blocked : 'Moving';
    else if (ready && !sim.job && r.message !== 'Stopped' && !r.message.startsWith('Demo stopped')) text = 'Ready';
    setText($('#state'), text);
    $('#state').dataset.s = cut || r.state === 'fault' || /failed|stopped:/.test(text) ? 'fault' : ready && !sim.job && text !== 'Moving' ? 'ready' : 'work';
    if (refusedUntil && now > refusedUntil) refuse(null);

    for (const [key, [, unit, , , , factor]] of Object.entries(SLIDERS)) {
      const s = $('#r_' + key);
      s.disabled = !ready;
      if (!s.dataset.drag) { const v = String(r.target[key] * factor); if (s.dataset.v !== v) { s.value = v; s.dataset.v = v; } }
      setText($('#v_' + key), whole(pose[key] * factor) + (unit === '°' ? '°' : ' ' + unit));
    }
    const homing = r.state === 'homing' || sim.jobName === 'restart';
    $('#demo').disabled = !ready || sim.jobName === 'demo';
    $('#home').disabled = cut || homing || sim.jobName === 'home';
    $('#park').disabled = !ready;
    $('#stop').disabled = cut || sim.jobName === 'restart';
    $('#cut').disabled = sim.jobName === 'restart';
    setText($('#cut'), cut ? 'Release it and restart' : 'Press: motor power off');
    for (const b of $('#presets').children) b.disabled = !ready;
    for (const b of $('#weights').children) { b.disabled = !ready || !!sim.job; b.setAttribute('aria-pressed', !sim.world.can.held && +b.dataset.kg === sim.world.weight); }
    const lit = held && padOf(held);
    for (const b of document.querySelectorAll('#pad button')) { b.disabled = !ready; b.classList.toggle('held', b === lit); }
  }

  // ------------------------------------------------------------------------------------------------ torque chart
  const SHOWN = 20, MOTORS = [['z1', 'Z1', 'rear mast', '--s1'], ['z2', 'Z2', 'front mast', '--s2'], ['x', 'X', 'arm', '--s3']], TOP = 1.6, LIMIT = 1.1;
  const samples = []; // [time, z1, z2, x]
  let cycles = 0, hover = null, chartDirty = true;
  function sample() {
    if (cycles++ % 5) return;
    const m = sim.plant.m;
    samples.push([sim.plant.t, ...MOTORS.map(([n]) => Math.abs(m[n].shown))]);
    while (samples.length && samples[0][0] < sim.plant.t - SHOWN - 0.2) samples.shift();
    chartDirty = true;
  }
  const svg = (tag, attrs, parent) => { const e = document.createElementNS('http://www.w3.org/2000/svg', tag); for (const k in attrs) e.setAttribute(k, attrs[k]); parent.append(e); return e; };
  const plot = { root: svg('svg', {}, $('#plot')), lines: {}, names: {}, leads: {}, cells: {} };
  const L = 34, R = 34, TOP_PAD = 10, BOTTOM = 22;

  function buildChart() {
    const { root } = plot;
    root.textContent = '';
    const W = (plot.w = $('#plot').clientWidth), H = (plot.h = $('#plot').clientHeight);
    plot.x = (age) => W - R - (age / SHOWN) * (W - L - R);
    plot.y = (v) => TOP_PAD + (1 - Math.min(v, TOP) / TOP) * (H - TOP_PAD - BOTTOM);
    for (const v of [0, 0.5, 1, 1.5]) {
      svg('line', { x1: L, x2: W - R, y1: plot.y(v), y2: plot.y(v), stroke: 'var(--hair)' }, root);
      svg('text', { x: L - 8, y: plot.y(v) + 4, 'text-anchor': 'end' }, root).textContent = v.toFixed(1);
    }
    [[20, 'start', '20 s ago'], [10, 'middle', '10 s ago'], [0, 'end', 'now']].forEach(([a, anchor, t]) => { svg('text', { x: plot.x(a), y: H - 4, 'text-anchor': anchor }, root).textContent = t; });
    svg('line', { x1: L, x2: W - R, y1: plot.y(LIMIT), y2: plot.y(LIMIT), stroke: 'var(--mute)', 'stroke-width': 1.5, 'stroke-dasharray': '6 4' }, root);
    svg('text', { x: L + 6, y: plot.y(LIMIT) - 6 }, root).textContent = 'Limit for long holding 1.1';
    plot.cross = svg('line', { y1: TOP_PAD, y2: H - BOTTOM, stroke: 'var(--mute)', visibility: 'hidden' }, root);
    for (const [n, name, , color] of MOTORS) {
      plot.lines[n] = svg('path', { fill: 'none', stroke: `var(${color})`, 'stroke-width': 2, 'stroke-linejoin': 'round', 'stroke-linecap': 'round' }, root);
      plot.leads[n] = svg('path', { fill: 'none', stroke: 'var(--mute)', 'stroke-width': 1 }, root);
      plot.names[n] = svg('text', { x: W - R + 13, class: 'name' }, root);
      plot.names[n].textContent = name;
    }
    chartDirty = true;
  }
  for (const [n, name, place, color] of MOTORS) {
    const tr = document.createElement('tr');
    tr.innerHTML = `<th scope="row"><span class="key" style="background:var(${color})"></span> ${name}, ${place}</th><td></td><td></td>`;
    $('#rows').append(tr);
    plot.cells[n] = tr.children;
  }
  const tip = document.createElement('div');
  tip.id = 'tip';
  tip.hidden = true;
  $('#plot').append(tip);

  function drawChart() {
    chartDirty = false;
    const now = sim.plant.t, last = samples[samples.length - 1];
    if (!last) { for (const [n] of MOTORS) { plot.lines[n].setAttribute('d', ''); plot.names[n].textContent = ''; plot.leads[n].setAttribute('d', ''); } return; }
    MOTORS.forEach(([n, name], k) => {
      plot.lines[n].setAttribute('d', 'M' + samples.filter((s) => s[0] >= now - SHOWN).map((s) => plot.x(now - s[0]).toFixed(1) + ' ' + plot.y(s[k + 1]).toFixed(1)).join('L'));
      plot.names[n].textContent = name;
      setText(plot.cells[n][1], last[k + 1].toFixed(2));
      setText(plot.cells[n][2], Math.max(...samples.map((s) => s[k + 1])).toFixed(2));
    });
    // names at the line ends, kept apart and joined to their lines
    const ends = MOTORS.map(([n], k) => ({ n, y: plot.y(last[k + 1]) })).sort((a, b) => a.y - b.y);
    ends.forEach((e, i) => { e.at = i ? Math.max(e.y, ends[i - 1].at + 14) : e.y; });
    const over = Math.max(0, ends[2].at - plot.y(0));
    for (let i = 2, limit = plot.y(0); i >= 0 && over; i--, limit -= 14) ends[i].at = Math.min(ends[i].at, limit);
    for (const e of ends) {
      plot.names[e.n].setAttribute('y', e.at + 4);
      plot.leads[e.n].setAttribute('d', `M${plot.x(0) + 2} ${e.y}L${plot.x(0) + 10} ${e.at}`);
    }
    showTip();
  }
  function showTip() {
    const now = sim.plant.t, s = hover === null ? null : samples.reduce((a, b) => (Math.abs(now - b[0] - hover) < Math.abs(now - a[0] - hover) ? b : a), samples[0]);
    tip.hidden = !s;
    plot.cross.setAttribute('visibility', s ? 'visible' : 'hidden');
    if (!s) return;
    const x = plot.x(now - s[0]);
    plot.cross.setAttribute('x1', x); plot.cross.setAttribute('x2', x);
    tip.textContent = '';
    const head = document.createElement('div');
    head.textContent = `${(now - s[0]).toFixed(1)} s ago`;
    tip.append(head);
    MOTORS.forEach(([, name, , color], k) => {
      const row = document.createElement('div'), key = document.createElement('span'), val = document.createElement('b'), label = document.createElement('span');
      key.className = 'key'; key.style.background = `var(${color})`;
      val.textContent = s[k + 1].toFixed(2); label.textContent = name;
      row.append(key, val, label);
      tip.append(row);
    });
    const w = tip.offsetWidth;
    tip.style.left = clamp(x + 12 + w > plot.w ? x - 12 - w : x + 12, 0, plot.w - w) + 'px';
  }
  $('#plot').onpointermove = (e) => { const b = $('#plot').getBoundingClientRect(); hover = clamp(((b.right - R - e.clientX) / (b.width - L - R)) * SHOWN, 0, SHOWN); if (samples.length) showTip(); };
  $('#plot').onpointerleave = $('#plot').onblur = () => { hover = null; if (samples.length) showTip(); };
  $('#plot').onkeydown = (e) => {
    const d = { ArrowLeft: 0.5, ArrowRight: -0.5 }[e.key];
    if (!d) return;
    e.preventDefault();
    hover = clamp((hover ?? 0) + d, 0, SHOWN);
    if (samples.length) showTip();
  };

  // ------------------------------------------------------------------------------------------------ main loop
  function step(dt) {
    sim.advance(dt * speed, () => {
      if (held && sim.robot.state === 'ready') sim.robot.drive(held[0] * 220, held[1] * 40);
      sample();
    });
  }
  function draw(dt, now) {
    showState(dt);
    showPanel(now);
    if (chartDirty) drawChart();
    controls.update();
    if (redraw) { redraw = false; renderer.render(scene, camera); placeTags(); }
  }
  let last = performance.now(), slow = 0;
  function frame(now) {
    requestAnimationFrame(frame);
    const dt = Math.min(0.2, (now - last) / 1000);
    last = now;
    if (paused) return;
    // a slow graphics card gets a simpler picture
    if (renderer.shadowMap.enabled && dt > 0.07 && dt < 0.2 && ++slow > 25) { renderer.shadowMap.enabled = false; renderer.setPixelRatio(1); resize(); scene.traverse((o) => { if (o.material) [].concat(o.material).forEach((m) => { m.needsUpdate = true; }); }); }
    step(dt);
    draw(dt, now);
  }

  function start() {
    try {
      buildScene(JSON.parse($('#model').textContent));
    } catch (e) {
      $('#wait').textContent = 'This browser cannot show the 3D picture (WebGL is off or not supported).';
      console.error(e);
      return;
    }
    $('#wait').remove();
    buildChart();
    new ResizeObserver(buildChart).observe($('#plot'));
    window.simulation = { get sim() { return sim; }, step, draw, camera, controls, set paused(v) { paused = v; } }; // for tests in the console
    frame(last = performance.now());
  }
  const fonts = document.fonts ? Promise.race([document.fonts.load('600 20px Barlow'), new Promise((r) => setTimeout(r, 800))]) : Promise.resolve();
  fonts.catch(() => {}).then(() => setTimeout(start, 30)); // first show the page, then prepare the model
}
