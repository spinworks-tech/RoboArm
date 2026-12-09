// RoboArm playground: forward and inverse kinematics of the Spinworks arm, plus a
// motor and power simulation, using the official MuJoCo WebAssembly bindings and three.js.

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { TransformControls } from 'three/addons/controls/TransformControls.js';

const MUJOCO_VERSION = '4.1.0';
const MUJOCO_BASE = `https://cdn.jsdelivr.net/npm/@mujoco/mujoco@${MUJOCO_VERSION}/`;
const params = new URLSearchParams(location.search);
const MODEL_BASE = params.get('model') || 'model/';
const MODEL_FILE = 'braccio_hd1910_light.xml';

const ARM_JOINTS = ['J1', 'J2', 'J3'];
const GRIPPER_JOINT = 'J4';
const ALL_JOINTS = [...ARM_JOINTS, GRIPPER_JOINT];
const FINGERS = [['dito_dx', 0.005], ['dito_sx', -0.005]]; // finger travel = coef * J4 (rack and pinion)
const TCP_SITE = 'tcp';
const PAYLOAD_BODY = 'carico';
const DEG = Math.PI / 180;
const TICKS_PER_RAD = 4096 / (2 * Math.PI); // HD1910: 4096 steps per turn
// Collision shape sets, each in its own geom group of the model (see braccio_hd1910_light.py):
//   manual    boxes drawn by hand in Blender (*_collision objects)
//   outlines  the convex hull of every part's mesh, computed by MuJoCo
const SHAPE_SETS = { manual: 3, outlines: 4 };
// What the collision switches apply to. Collisions only count on the inverse kinematics tab:
// on the forward kinematics tab they are all off (no checks, no colours, and the motor
// simulation passes through the table).
const coll = { set: 'manual', table: true, self: true };
const TABLE_HIT = 0xf08c1a; // orange: touching the table
const PART_HIT = 0xd81b1b;  // red: touching another part

// Feetech HD1910 motor model: the same starting values as HD1910 in
// software/simulation/mujoco/braccio_hd1910_light.py (not measured yet).
//   u = clamp(Kp (q_ref - q) - Kd w, -V, V)     voltage from the servo's position loop
//   i = clamp((u - kt w) / R, -Imax, Imax)       motor current
//   tau = kt i                                   output torque
const MOTOR = { kt: 0.65, R: 3.3, Imax: 2.0, Kp: 30.0, Kd: 0.5 };

const $ = (id) => document.getElementById(id);
const status = (msg, bad = false) => {
  const el = $('load-status');
  el.textContent = msg;
  el.style.color = bad ? 'var(--bad)' : '';
};

// ---------------------------------------------------------------- MuJoCo

let mujoco, model, data, dataK; // data: what is shown and simulated; dataK: scratch for IK
const joint = {}; // name -> { id, adr, dof, lo, hi, act }
let tcpSite = -1;
let payloadBody = -1;
let geo = null; // arm geometry for the closed-form solver
let jacp, jacr;
const shapeGeoms = { manual: [], outlines: [] }; // geom ids of each collision shape set
const BODY_LABELS = { world: 'base', spalla: 'shoulder', braccio: 'upper arm', avambraccio: 'forearm', pignone: 'gripper', dito_dx: 'gripper', dito_sx: 'gripper' };
let timestep = 0.001;

async function loadModel() {
  const { default: loadMujoco } = await import(MUJOCO_BASE + 'mujoco.js');
  mujoco = await loadMujoco({ locateFile: (p) => MUJOCO_BASE + p });

  status('Loading the arm model…');
  const xmlText = await fetchText(MODEL_BASE + MODEL_FILE);
  const doc = new DOMParser().parseFromString(xmlText, 'application/xml');
  const meshdir = doc.querySelector('compiler')?.getAttribute('meshdir') || '';
  // each file once: the collision outlines load the same STL files as the visible parts
  const files = [...new Set([...doc.querySelectorAll('asset > mesh')].map((m) => m.getAttribute('file')).filter(Boolean))];

  const buffers = await Promise.all(files.map(async (f) => {
    const url = MODEL_BASE + (meshdir ? meshdir + '/' : '') + f;
    const res = await fetch(url);
    if (!res.ok) throw new Error(`Could not load ${url} (${res.status})`);
    return [f, new Uint8Array(await res.arrayBuffer())];
  }));

  const vfs = new mujoco.MjVFS();
  for (const [f, bytes] of buffers) vfs.addBuffer((meshdir ? meshdir + '/' : '') + f, bytes);
  model = mujoco.MjModel.from_xml_string(xmlText, vfs);
  data = new mujoco.MjData(model);
  dataK = new mujoco.MjData(model);
  timestep = model.opt.timestep;

  const JOINT = mujoco.mjtObj.mjOBJ_JOINT.value;
  const ACT = mujoco.mjtObj.mjOBJ_ACTUATOR.value;
  for (const name of [...ALL_JOINTS, ...FINGERS.map((f) => f[0])]) {
    const id = mujoco.mj_name2id(model, JOINT, name);
    if (id < 0) throw new Error(`Joint "${name}" not found in the model`);
    const r = model.jnt_range;
    joint[name] = {
      id, adr: model.jnt_qposadr[id], dof: model.jnt_dofadr[id], lo: r[2 * id], hi: r[2 * id + 1],
      act: mujoco.mj_name2id(model, ACT, 'm_' + name),
    };
  }
  for (const name of ALL_JOINTS) {
    if (joint[name].act < 0) throw new Error(`Actuator "m_${name}" not found in the model`);
  }
  tcpSite = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE.value, TCP_SITE);
  if (tcpSite < 0) throw new Error(`Site "${TCP_SITE}" not found in the model`);
  payloadBody = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY.value, PAYLOAD_BODY);

  geo = armGeometry();
  for (let g = 0; g < model.ngeom; g++) {
    for (const [set, group] of Object.entries(SHAPE_SETS)) {
      if (model.geom_group[g] === group) shapeGeoms[set].push(g);
    }
  }
  jacp = new mujoco.DoubleBuffer(3 * model.nv);
  jacr = new mujoco.DoubleBuffer(3 * model.nv);
}

async function fetchText(url) {
  const res = await fetch(url);
  if (!res.ok) throw new Error(`Could not load ${url} (${res.status})`);
  return res.text();
}

// Link lengths and offsets for the closed-form solver, read from the model so
// they follow any change to the XML. Assumes the upright chain of the current
// design: J1 about z, then J2 and J3 about y, with the gripper along the forearm.
function armGeometry() {
  const BODY = mujoco.mjtObj.mjOBJ_BODY.value;
  const pos = (name) => {
    const id = mujoco.mj_name2id(model, BODY, name);
    const p = model.body_pos;
    return [p[3 * id], p[3 * id + 1], p[3 * id + 2]];
  };
  const shoulder = pos('spalla');
  const upper = pos('braccio');
  const fore = pos('avambraccio');
  const tcpBody = model.site_bodyid[tcpSite];
  const tp = model.body_pos;
  const sp = model.site_pos;
  const tcp = [tp[3 * tcpBody] + sp[3 * tcpSite], tp[3 * tcpBody + 1] + sp[3 * tcpSite + 1], tp[3 * tcpBody + 2] + sp[3 * tcpSite + 2]];
  return {
    h: shoulder[2] + upper[2],             // height of the J2 axis
    L2: fore[2],                          // J2 -> J3
    L3: tcp[2],                           // J3 -> gripper tip
    off: upper[1] + fore[1] + tcp[1],     // sideways offset of the arm plane
  };
}

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const clampPose = (q) => ALL_JOINTS.map((n, i) => clamp(q[i], joint[n].lo, joint[n].hi));

// Set q = [J1, J2, J3, J4] (radians) directly, with the fingers following J4.
function setPose(d, q) {
  const qpos = d.qpos;
  const c = clampPose(q);
  ALL_JOINTS.forEach((n, i) => { qpos[joint[n].adr] = c[i]; });
  for (const [name, coef] of FINGERS) qpos[joint[name].adr] = clamp(coef * c[3], joint[name].lo, joint[name].hi);
  d.qvel.fill(0);
  mujoco.mj_forward(model, d);
}

function readPose(d) {
  const qpos = d.qpos;
  return ALL_JOINTS.map((n) => qpos[joint[n].adr]);
}

function tcpPos(d) {
  const p = d.site_xpos;
  return [p[3 * tcpSite], p[3 * tcpSite + 1], p[3 * tcpSite + 2]];
}

// ---------------------------------------------------------------- collisions
// Choosing a shape set or flipping a switch only changes contype / conaffinity, so the
// model is never reloaded. The floor has contype 1, conaffinity 0. The active set has
// contype 2 and conaffinity 1 (table) | 2 (other parts); the other sets 0 / 0. Two geoms
// touch when (contype1 & conaffinity2) or (contype2 & conaffinity1) is not zero.
// MuJoCo already skips each link against its parent, and the model excludes the
// shoulder against the base and the two fingers against each other.
const collisionsOn = () => mode === 'ik';

function applyCollisions() {
  const on = collisionsOn();
  const ca = (coll.table ? 1 : 0) | (coll.self ? 2 : 0);
  for (const [set, geoms] of Object.entries(shapeGeoms)) {
    const active = on && set === coll.set;
    for (const g of geoms) {
      model.geom_contype[g] = active ? 2 : 0;
      model.geom_conaffinity[g] = active ? ca : 0;
    }
  }
  updateShapeVisibility();
  workspaceCache.clear();
}

// What the last mj_forward / mj_step on d found: how deep the arm is in the table (m),
// the pairs of parts that touch, and for each body whether it touches the table or a part.
const PLANE = 0;
function collisionReport(d) {
  const rep = { depth: 0, pairs: [], bodies: new Map() };
  const pairs = new Set();
  const contacts = d.contact;
  const BODY = mujoco.mjtObj.mjOBJ_BODY.value;
  const label = (g) => BODY_LABELS[mujoco.mj_id2name(model, BODY, model.geom_bodyid[g])] || 'arm';
  for (let i = 0; i < d.ncon; i++) {
    const c = contacts.get(i);
    const g1 = c.geom1, g2 = c.geom2, dist = c.dist;
    c.delete?.();
    if (dist >= 0) continue;
    const plane = model.geom_type[g1] === PLANE || model.geom_type[g2] === PLANE;
    for (const g of [g1, g2]) {
      if (model.geom_type[g] === PLANE) continue;
      const b = model.geom_bodyid[g];
      if (!plane || !rep.bodies.has(b)) rep.bodies.set(b, plane ? 'table' : 'part');
    }
    if (plane) rep.depth = Math.max(rep.depth, -dist);
    else pairs.add([label(g1), label(g2)].sort().join(' and '));
  }
  rep.pairs = [...pairs];
  return rep;
}

// Why pose q is not allowed ('' if it is): into the table, or parts hitting each other.
// Leaves the pose in dataK, so the caller can draw it.
function poseProblem(q) {
  setPose(dataK, q);
  if (!collisionsOn()) return '';
  const rep = collisionReport(dataK);
  if (rep.depth > 0) return 'the arm would go into the table';
  return rep.pairs.length ? `the ${rep.pairs[0]} would collide` : '';
}

function tipOf(q) {
  setPose(dataK, q);
  return tcpPos(dataK);
}

// ---------------------------------------------------------------- commands
// In kinematic mode a command moves the arm instantly. In motor mode it starts a
// smooth (minimum-jerk) move of the servo references, and the physics follows.

const phys = {
  on: false,
  V: 6.0,
  moveTime: 1.5,
  ref: [0, 0, 0, 0],      // servo position references (rad)
  move: null,             // { q0, q1, t0, T }
  queue: [],              // test cycle steps
  cycle: null,            // test cycle statistics
  out: ALL_JOINTS.map(() => ({ u: 0, i: 0, tau: 0 })),
  supplyI: 0,
  supplyP: 0,
  peakI: 0,
  last: null,             // statistics of the last move
  history: [],            // [t, I, P] for the chart
};

let command = [0, 0, 0, 0]; // last commanded pose

function commandPose(q, T = phys.moveTime) {
  command = clampPose(q);
  if (phys.on) {
    startMove(command, T);
  } else {
    setPose(data, command);
    updateStatic();
  }
  syncSliders();
  updateReadouts();
}

const minJerk = (s) => 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5;

function refAt(t) {
  const m = phys.move;
  if (!m) return phys.ref;
  const s = clamp((t - m.t0) / m.T, 0, 1);
  return m.q0.map((a, k) => a + (m.q1[k] - a) * minJerk(s));
}

function startMove(q1, T) {
  phys.move = { q0: refAt(data.time).slice(), q1: q1.slice(), t0: data.time, T: Math.max(T, 0.05) };
  phys.last = { t0: data.time, peakI: 0, energy: 0, done: false, T: phys.move.T };
}

function setPhysics(on) {
  phys.on = on;
  if (on) {
    const q = readPose(data);
    setPose(data, q);
    phys.ref = q.slice();
    phys.move = null;
    phys.history = [];
  } else {
    phys.queue = [];
    phys.cycle = null;
    command = readPose(data);
    setPose(data, command);
    updateStatic();
  }
  $('power-live').hidden = !on;
  $('power-static').hidden = on;
  syncSliders();
  updateReadouts();
}

// One physics step with the HD1910 model on every joint.
function physicsStep(views) {
  const { qpos, qvel, ctrl } = views;
  const ref = refAt(data.time);
  phys.ref = ref;
  let p = 0;
  ALL_JOINTS.forEach((n, k) => {
    const j = joint[n];
    const q = qpos[j.adr];
    const w = qvel[j.dof];
    const u = clamp(MOTOR.Kp * (ref[k] - q) - MOTOR.Kd * w, -phys.V, phys.V);
    const i = clamp((u - MOTOR.kt * w) / MOTOR.R, -MOTOR.Imax, MOTOR.Imax);
    const tau = MOTOR.kt * i;
    ctrl[j.act] = tau;
    const o = phys.out[k];
    o.u = u; o.i = i; o.tau = tau;
    p += Math.max(u * i, 0); // power drawn from the supply; braking energy is not returned
  });
  mujoco.mj_step(model, data);
  phys.supplyP = p;
  phys.supplyI = p / phys.V;
  phys.peakI = Math.max(phys.peakI, phys.supplyI);
  for (const stats of [phys.last, phys.cycle]) {
    if (!stats || stats.done) continue;
    stats.peakI = Math.max(stats.peakI, phys.supplyI);
    stats.energy += p * timestep;
    stats.charge = (stats.charge || 0) + phys.supplyI * timestep;
  }
}

function advancePhysics(frameDt) {
  const steps = Math.min(Math.round(frameDt / timestep), 50);
  const views = { qpos: data.qpos, qvel: data.qvel, ctrl: data.ctrl };
  for (let s = 0; s < steps; s++) {
    physicsStep(views);
    const m = phys.move;
    if (m && data.time >= m.t0 + m.T) {
      phys.ref = m.q1.slice();
      phys.move = null;
      if (phys.last && !phys.last.done) {
        phys.last.done = true;
        phys.last.duration = data.time - phys.last.t0;
        showMoveStats();
      }
      nextCycleStep();
    }
  }
  phys.history.push([data.time, phys.supplyI, phys.supplyP]);
  while (phys.history.length && data.time - phys.history[0][0] > 8) phys.history.shift();
}

// Holding current at a static pose: gravity torque from MuJoCo -> current -> power.
function updateStatic() {
  setPose(data, command);
  const bias = data.qfrc_bias;
  let p = 0;
  const rows = ALL_JOINTS.map((n, k) => {
    const tau = bias[joint[n].dof];
    const i = tau / MOTOR.kt;
    p += i * i * MOTOR.R;
    phys.out[k] = { u: i * MOTOR.R, i, tau };
    return { tau, i };
  });
  phys.supplyP = p;
  phys.supplyI = p / phys.V;
  return rows;
}

// Test cycle, like the Python simulation: home -> horizontal -> close the
// gripper -> hold -> open -> home.
function startCycle() {
  if (!phys.on) { $('phys').checked = true; setPhysics(true); }
  const closed = joint[GRIPPER_JOINT].hi;
  phys.queue = [
    { q: [0, 0, 0, 0], T: 1.0 },
    { q: [0, -90 * DEG, 0, 0], T: 2.0 },
    { q: [0, -90 * DEG, 0, closed], T: 1.0 },
    { hold: 1.5 },
    { q: [0, -90 * DEG, 0, 0], T: 1.0 },
    { q: [0, 0, 0, 0], T: 2.0 },
  ];
  phys.cycle = { t0: data.time, peakI: 0, energy: 0, charge: 0, done: false };
  $('cycle-stats').textContent = 'Test cycle running…';
  nextCycleStep();
}

function nextCycleStep() {
  if (!phys.queue.length) {
    if (phys.cycle && !phys.cycle.done) {
      const c = phys.cycle;
      c.done = true;
      const dur = data.time - c.t0;
      $('cycle-stats').innerHTML =
        `Test cycle (${dur.toFixed(1)} s): peak <b>${c.peakI.toFixed(2)} A</b>, ` +
        `average ${(c.charge / dur).toFixed(2)} A, energy ${c.energy.toFixed(1)} J (${(c.energy / 3.6).toFixed(2)} mWh)`;
    }
    return;
  }
  const step = phys.queue.shift();
  if (step.hold) {
    phys.move = { q0: phys.ref.slice(), q1: phys.ref.slice(), t0: data.time, T: step.hold };
  } else {
    command = step.q;
    startMove(step.q, step.T);
    syncSliders();
  }
}

// ---------------------------------------------------------------- IK

// Closed form: J1 points the arm plane at the target, then J2/J3 solve a
// two-link arm in that plane.
function solveAnalytic(target, elbowUp) {
  const [x, y, z] = target;
  const { h, L2, L3, off } = geo;
  const r2 = x * x + y * y;
  if (r2 < off * off) return { ok: false, reason: 'Too close to the base axis' };
  const rho = Math.sqrt(r2 - off * off);
  const q1 = wrap(Math.atan2(y, x) - Math.atan2(off, rho));
  const zp = z - h;
  let D = (rho * rho + zp * zp - L2 * L2 - L3 * L3) / (2 * L2 * L3);
  let reach = true;
  if (D > 1 || D < -1) { reach = false; D = clamp(D, -1, 1); }
  const b = (elbowUp ? 1 : -1) * Math.acos(D);
  const a = Math.atan2(rho, zp) - Math.atan2(L3 * Math.sin(b), L2 + L3 * Math.cos(b));
  const q = [q1, wrap(-a), b];
  const limits = ARM_JOINTS.every((n, i) => q[i] >= joint[n].lo - 1e-9 && q[i] <= joint[n].hi + 1e-9);
  if (!reach) return { ok: false, q, reason: 'Out of reach' };
  if (!limits) return { ok: false, q, reason: 'Outside the joint limits' };
  return { ok: true, q };
}

// Numerical: damped least squares on the MuJoCo site Jacobian (J1..J3).
function solveDLS(target, elbowUp, gripper) {
  let q = command.slice();
  if ((q[2] >= 0) !== elbowUp || Math.abs(q[2]) < 0.05) q[2] = elbowUp ? 0.8 : -0.8;
  const lambda2 = 0.01 * 0.01;
  let err = Infinity;
  const cols = ARM_JOINTS.map((n) => joint[n].dof);
  for (let it = 0; it < 200; it++) {
    setPose(dataK, [q[0], q[1], q[2], gripper]);
    const p = tcpPos(dataK);
    const e = [target[0] - p[0], target[1] - p[1], target[2] - p[2]];
    err = Math.hypot(...e);
    if (err < 1e-4) break;
    mujoco.mj_jacSite(model, dataK, jacp, jacr, tcpSite);
    const Jfull = jacp.GetView();
    const nv = model.nv;
    const J = [0, 1, 2].map((r) => cols.map((c) => Jfull[r * nv + c]));
    // A = J J^T + lambda^2 I ; dq = J^T A^-1 e
    const A = [0, 1, 2].map((i) => [0, 1, 2].map((j) => J[i].reduce((s, _, k) => s + J[i][k] * J[j][k], 0) + (i === j ? lambda2 : 0)));
    const w = solve3(A, e);
    let dq = [0, 1, 2].map((k) => J[0][k] * w[0] + J[1][k] * w[1] + J[2][k] * w[2]);
    const n = Math.hypot(...dq);
    if (n > 0.2) dq = dq.map((v) => (v * 0.2) / n);
    q = ARM_JOINTS.map((nm, i) => clamp(q[i] + dq[i], joint[nm].lo, joint[nm].hi)).concat([gripper]);
  }
  const ok = err < 1e-3;
  return { ok, q, err, reason: ok ? '' : `Out of reach: closest point is ${(err * 1000).toFixed(1)} mm away` };
}

function solve3(A, b) {
  const [[a, b1, c], [d, e, f], [g, h, i]] = A;
  const det = a * (e * i - f * h) - b1 * (d * i - f * g) + c * (d * h - e * g);
  const inv = [
    [(e * i - f * h), -(b1 * i - c * h), (b1 * f - c * e)],
    [-(d * i - f * g), (a * i - c * g), -(a * f - c * d)],
    [(d * h - e * g), -(a * h - b1 * g), (a * e - b1 * d)],
  ];
  return inv.map((row) => (row[0] * b[0] + row[1] * b[1] + row[2] * b[2]) / det);
}

// ---------------------------------------------------------------- rendering

let renderer, scene, camera, orbit, gizmo, target, tcpMarker, workspace;
const geomObjects = [];
const collisionMeshes = []; // [set, geom id, three.js mesh] for every collision shape
const ghostObjects = [];    // [geom id, mesh]: see-through copy of the arm for a refused pose
const shapeIds = new Set(); // geom ids of all collision shapes

function initScene() {
  const host = $('viewport');
  renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(window.devicePixelRatio);
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  host.appendChild(renderer.domElement);

  scene = new THREE.Scene();
  scene.background = new THREE.Color(0xeef0f2);

  camera = new THREE.PerspectiveCamera(40, 1, 0.005, 10);
  camera.up.set(0, 0, 1); // MuJoCo is z-up
  camera.position.set(0.42, -0.48, 0.36);

  orbit = new OrbitControls(camera, renderer.domElement);
  orbit.target.set(0.04, 0, 0.12);
  orbit.update();

  scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8a80, 1.2));
  const sun = new THREE.DirectionalLight(0xffffff, 2.0);
  sun.position.set(0.4, -0.3, 0.9);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -0.4, right: 0.4, top: 0.4, bottom: -0.4, near: 0.1, far: 2 });
  scene.add(sun);

  const floor = new THREE.Mesh(new THREE.PlaneGeometry(1.2, 1.2), new THREE.MeshStandardMaterial({ color: 0xdedfdc, roughness: 1 }));
  floor.receiveShadow = true;
  floor.position.z = -0.0005;
  scene.add(floor);
  const grid = new THREE.GridHelper(1.2, 48, 0xb8bab5, 0xc9cbc6);
  grid.rotation.x = Math.PI / 2;
  scene.add(grid);

  tcpMarker = new THREE.Mesh(new THREE.SphereGeometry(0.0035, 16, 12), new THREE.MeshBasicMaterial({ color: 0x1565c0 }));
  scene.add(tcpMarker);

  target = new THREE.Mesh(new THREE.SphereGeometry(0.007, 24, 16), new THREE.MeshStandardMaterial({ color: 0xd32f2f, transparent: true, opacity: 0.85 }));
  target.visible = false;
  scene.add(target);

  gizmo = new TransformControls(camera, renderer.domElement);
  gizmo.setSize(0.8);
  gizmo.attach(target);
  gizmo.addEventListener('dragging-changed', (e) => { orbit.enabled = !e.value; });
  gizmo.addEventListener('objectChange', () => { onTargetMoved(); });
  scene.add(gizmo.getHelper());
  setGizmoVisible(false);

  workspace = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0xc8781e, size: 0.0025, transparent: true, opacity: 0.35 }));
  scene.add(workspace);

  const resize = () => {
    const { clientWidth: w, clientHeight: h } = host;
    renderer.setSize(w, h);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  };
  new ResizeObserver(resize).observe(host);
  resize();
}

function setGizmoVisible(v) {
  gizmo.enabled = v;
  gizmo.getHelper().visible = v;
  target.visible = v;
}

// Triangles of a mesh, or of its convex hull when the model has one (the outlines):
// MuJoCo's mesh_graph is [nvert, nface, edgeadr(nvert), globalid(nvert),
// edge_localid(nvert + 3 nface), face_globalid(3 nface)], with face_globalid indexing the mesh's vertices.
function meshGeometry(g, hull) {
  const m = model.geom_dataid[g];
  const va = model.mesh_vertadr[m], vn = model.mesh_vertnum[m];
  const verts = new Float32Array(model.mesh_vert.slice(3 * va, 3 * (va + vn)));
  let faces;
  const ga = model.mesh_graphadr[m];
  if (hull && ga >= 0) {
    const graph = model.mesh_graph;
    const nv = graph[ga], nf = graph[ga + 1];
    const f0 = ga + 2 + 3 * nv + 3 * nf;
    faces = new Uint32Array(graph.slice(f0, f0 + 3 * nf));
  } else {
    const fa = model.mesh_faceadr[m], fn = model.mesh_facenum[m];
    faces = new Uint32Array(model.mesh_face.slice(3 * fa, 3 * (fa + fn)));
  }
  let geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(verts, 3));
  geometry.setIndex(new THREE.BufferAttribute(faces, 1));
  geometry = geometry.toNonIndexed();
  geometry.computeVertexNormals();
  return geometry;
}

function buildGeoms() {
  const MESH = 7, BOX = 6, SPHERE = 2;
  const type = model.geom_type, rgba = model.geom_rgba, size = model.geom_size;
  const setOf = (g) => Object.keys(SHAPE_SETS).find((k) => SHAPE_SETS[k] === model.geom_group[g]);
  const ghostMaterial = new THREE.MeshStandardMaterial({ color: 0x9aa3ad, transparent: true, opacity: 0.28, depthWrite: false });
  for (let g = 0; g < model.ngeom; g++) {
    const set = setOf(g);
    let geometry = null;
    if (type[g] === MESH) {
      geometry = meshGeometry(g, Boolean(set));
    } else if (type[g] === BOX) {
      geometry = new THREE.BoxGeometry(2 * size[3 * g], 2 * size[3 * g + 1], 2 * size[3 * g + 2]);
    } else if (type[g] === SPHERE) {
      geometry = new THREE.SphereGeometry(size[3 * g], 16, 12);
    } else {
      continue; // the floor plane is drawn by three.js
    }
    const [r, gr, b, a] = [rgba[4 * g], rgba[4 * g + 1], rgba[4 * g + 2], rgba[4 * g + 3]];
    const material = new THREE.MeshStandardMaterial({
      color: new THREE.Color(r, gr, b), roughness: 0.55, metalness: r < 0.3 ? 0.2 : 0.0,
      transparent: a < 1, opacity: a,
    });
    material.userData.color = material.color.clone();
    const mesh = new THREE.Mesh(geometry, material);
    mesh.castShadow = a >= 1 && !set;
    mesh.receiveShadow = !set;
    mesh.matrixAutoUpdate = false;
    if (set) {
      material.depthWrite = false;
      mesh.visible = false;
      collisionMeshes.push([set, g, mesh]);
      shapeIds.add(g);
    } else if (type[g] === MESH) {
      const ghost = new THREE.Mesh(geometry, ghostMaterial.clone());
      ghost.matrixAutoUpdate = false;
      ghost.visible = false;
      scene.add(ghost);
      ghostObjects.push([g, ghost]);
    }
    scene.add(mesh);
    geomObjects.push([g, mesh]);
  }
}

function updateShapeVisibility() {
  const show = collisionsOn() && $('show-collision').checked;
  for (const [set, , mesh] of collisionMeshes) mesh.visible = show && set === coll.set;
}

const setMatrix = (mesh, d, g) => {
  const xp = d.geom_xpos, xm = d.geom_xmat, m = 9 * g, p = 3 * g;
  mesh.matrix.set(
    xm[m], xm[m + 1], xm[m + 2], xp[p],
    xm[m + 3], xm[m + 4], xm[m + 5], xp[p + 1],
    xm[m + 6], xm[m + 7], xm[m + 8], xp[p + 2],
    0, 0, 0, 1,
  );
};

// Orange for the parts touching the table, red for the parts touching another part:
// the collision shapes and the visible parts of the same body.
function colourByContact(rep) {
  for (const [g, mesh] of geomObjects) {
    const hit = rep.bodies.get(model.geom_bodyid[g]);
    const mat = mesh.material;
    const base = mat.userData.color;
    if (!hit) { mat.color.copy(base); continue; }
    const col = new THREE.Color(hit === 'table' ? TABLE_HIT : PART_HIT);
    // shapes take the colour, parts mostly: enough of their own colour left to tell them apart
    if (shapeIds.has(g)) mat.color.copy(col);
    else mat.color.lerpColors(base, col, 0.75);
  }
}

// The refused pose, left in dataK by poseProblem(), as a see-through arm with the
// colliding parts coloured. null hides it.
function showGhost(rep) {
  for (const [g, ghost] of ghostObjects) {
    ghost.visible = Boolean(rep);
    if (!rep) continue;
    setMatrix(ghost, dataK, g);
    const hit = rep.bodies.get(model.geom_bodyid[g]);
    ghost.material.color.set(hit ? (hit === 'table' ? TABLE_HIT : PART_HIT) : 0x9aa3ad);
    ghost.material.opacity = hit ? 0.55 : 0.28;
  }
}

function syncGeoms() {
  for (const [g, mesh] of geomObjects) setMatrix(mesh, data, g);
  const t = tcpPos(data);
  tcpMarker.position.set(t[0], t[1], t[2]);
}

// Reachable area of the tip in the arm's current plane. On the inverse kinematics
// tab it keeps only the poses the collision switches allow. The base is square,
// so the allowed (J2, J3) pairs depend on J1: they are worked out once J1 has
// stopped moving for a moment, and cached per degree of J1.
let workspaceJ1 = null;
const workspaceCache = new Map(); // J1 in whole degrees -> [rho, z] of the tip for every allowed (J2, J3)
let workspaceTimer = null;
function workspacePlane(q1) {
  const key = Math.round(q1 / DEG);
  if (workspaceCache.has(key)) return workspaceCache.get(key);
  const { h, L2, L3 } = geo;
  const j2 = joint.J2, j3 = joint.J3;
  const pts = [];
  for (let q2 = j2.lo; q2 <= j2.hi; q2 += 2.5 * DEG) {
    for (let q3 = j3.lo; q3 <= j3.hi; q3 += 2.5 * DEG) {
      if (poseProblem([key * DEG, q2, q3, command[3]])) continue;
      const a = -q2;
      pts.push(L2 * Math.sin(a) + L3 * Math.sin(a + q3), h + L2 * Math.cos(a) + L3 * Math.cos(a + q3));
    }
  }
  if (workspaceCache.size > 64) workspaceCache.clear();
  workspaceCache.set(key, pts);
  return pts;
}

function updateWorkspace(force = false) {
  const q1 = readPose(data)[0];
  if (!force && workspaceJ1 !== null && Math.abs(q1 - workspaceJ1) < 1e-3) return;
  workspaceJ1 = q1;
  if (!force && !workspaceCache.has(Math.round(q1 / DEG))) {
    // J1 is moving: draw the cloud again once it stops
    clearTimeout(workspaceTimer);
    workspaceTimer = setTimeout(() => updateWorkspace(true), 150);
    workspace.visible = false;
    return;
  }
  workspace.visible = $('show-workspace').checked;
  const plane = workspacePlane(q1);
  const { off } = geo;
  const pts = [];
  const c = Math.cos(q1), s = Math.sin(q1);
  for (let k = 0; k < plane.length; k += 2) {
    const rho = plane[k], z = plane[k + 1];
    pts.push(rho * c - off * s, rho * s + off * c, z);
  }
  workspace.geometry.dispose();
  workspace.geometry = new THREE.BufferGeometry();
  workspace.geometry.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
}

// ---------------------------------------------------------------- power chart

function drawChart() {
  const canvas = $('chart');
  const w = canvas.clientWidth, h = canvas.clientHeight;
  const dpr = window.devicePixelRatio || 1;
  if (canvas.width !== w * dpr || canvas.height !== h * dpr) { canvas.width = w * dpr; canvas.height = h * dpr; }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  const hist = phys.history;
  if (hist.length < 2) return;
  const t1 = hist[hist.length - 1][0], t0 = t1 - 8;
  const maxI = Math.max(0.5, ...hist.map((r) => r[1])) * 1.15;
  const maxP = maxI * phys.V;
  const pad = { l: 34, r: 38, t: 6, b: 16 };
  const X = (t) => pad.l + ((t - t0) / 8) * (w - pad.l - pad.r);
  const Y = (v, max) => h - pad.b - (v / max) * (h - pad.t - pad.b);

  ctx.strokeStyle = '#e2e2df';
  ctx.lineWidth = 1;
  ctx.font = '10px system-ui, sans-serif';
  ctx.fillStyle = '#6b6b6b';
  for (let k = 0; k <= 2; k++) {
    const y = Y((maxI * k) / 2, maxI);
    ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(w - pad.r, y); ctx.stroke();
    ctx.textAlign = 'right'; ctx.fillText(`${((maxI * k) / 2).toFixed(1)} A`, pad.l - 4, y + 3);
    ctx.textAlign = 'left'; ctx.fillText(`${((maxP * k) / 2).toFixed(1)} W`, w - pad.r + 4, y + 3);
  }
  ctx.textAlign = 'center';
  ctx.fillText('last 8 s', (pad.l + w - pad.r) / 2, h - 3);

  const line = (idx, max, color) => {
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    hist.forEach((r, k) => { const x = X(r[0]), y = Y(r[idx], max); if (k) ctx.lineTo(x, y); else ctx.moveTo(x, y); });
    ctx.stroke();
  };
  line(1, maxI, '#c8781e'); // current, left axis
}

// ---------------------------------------------------------------- UI

let mode = 'fk';
const sliders = {};

const JOINT_LABELS = {
  J1: 'J1 base (yaw)',
  J2: 'J2 shoulder',
  J3: 'J3 elbow',
  J4: 'J4 gripper',
};

function buildUI() {
  const host = $('joint-sliders');
  for (const name of ALL_JOINTS) {
    const j = joint[name];
    const wrapEl = document.createElement('div');
    wrapEl.className = 'slider';
    wrapEl.innerHTML = `<div class="top"><span>${JOINT_LABELS[name]}</span><span id="v-${name}"></span></div>
      <input type="range" id="s-${name}" min="${(j.lo / DEG).toFixed(1)}" max="${(j.hi / DEG).toFixed(1)}" step="0.5">`;
    host.appendChild(wrapEl);
    const input = wrapEl.querySelector('input');
    input.addEventListener('input', () => {
      const q = command.slice();
      q[ALL_JOINTS.indexOf(name)] = Number(input.value) * DEG;
      commandPose(q, 0.3);
    });
    sliders[name] = input;
  }

  $('joint-readout').innerHTML = '<tr><th></th><th>angle</th><th>servo position</th></tr>' +
    ALL_JOINTS.map((n) => `<tr><th>${n}</th><td id="a-${n}"></td><td id="t-${n}"></td></tr>`).join('');

  $('power-table').innerHTML = '<tr><th></th><th>torque</th><th>current</th><th>of stall</th></tr>' +
    ALL_JOINTS.map((n) => `<tr><th>${n}</th><td id="pt-${n}"></td><td id="pi-${n}"></td><td id="ps-${n}"></td></tr>`).join('');

  document.querySelectorAll('.tab').forEach((tab) => tab.addEventListener('click', () => setMode(tab.dataset.mode)));

  for (const id of ['tx', 'ty', 'tz']) {
    $(id).addEventListener('change', () => {
      target.position.set(Number($('tx').value) / 1000, Number($('ty').value) / 1000, Number($('tz').value) / 1000);
      onTargetMoved();
    });
  }
  $('solver').addEventListener('change', onTargetMoved);
  $('elbow').addEventListener('change', onTargetMoved);
  $('ik-gripper').addEventListener('input', () => {
    const q = command.slice();
    q[3] = gripperFromFraction(Number($('ik-gripper').value));
    commandPose(q, 0.5);
  });
  $('show-workspace').addEventListener('change', (e) => { workspace.visible = e.target.checked; });
  $('show-collision').addEventListener('change', updateShapeVisibility);
  // collision switches (inverse kinematics tab only)
  if (!shapeGeoms.outlines.length) $('coll-set').querySelector('[value=outlines]').disabled = true;
  $('coll-set').value = coll.set;
  $('coll-table').checked = coll.table;
  $('coll-self').checked = coll.self;
  const onSwitch = () => {
    coll.set = $('coll-set').value;
    coll.table = $('coll-table').checked;
    coll.self = $('coll-self').checked;
    applyCollisions();
    setPose(data, readPose(data));
    showGhost(null);
    setIkStatus('', true);
    updateReadouts();
    updateWorkspace(true);
  };
  for (const id of ['coll-set', 'coll-table', 'coll-self']) $(id).addEventListener('change', onSwitch);

  // Power controls
  $('phys').addEventListener('change', (e) => setPhysics(e.target.checked));
  $('volt').addEventListener('input', () => { phys.V = Number($('volt').value); updateMotorNote(); if (!phys.on) updateStatic(); updateReadouts(); });
  $('payload').addEventListener('input', () => { setPayload(Number($('payload').value)); });
  $('movetime').addEventListener('input', () => { phys.moveTime = Number($('movetime').value); $('movetime-v').textContent = `${phys.moveTime.toFixed(1)} s`; });
  $('cycle').addEventListener('click', startCycle);
  $('reset-peak').addEventListener('click', () => { phys.peakI = 0; updateReadouts(); });
  updateMotorNote();
  setPayload(Number($('payload').value));

  const presets = [
    ['Home', { q: [0, 0, 0, 0] }],
    ['Ready', { q: [0, -30, 90, 0] }],
    ['Reach forward', { q: [0, -90, 0, 0] }],
    ['Pick from the table', { target: [170, 16.7, 15] }],
    ['Look left', { q: [90, -40, 110, 0] }],
  ];
  const ph = $('presets');
  for (const [label, p] of presets) {
    const b = document.createElement('button');
    b.textContent = label;
    b.addEventListener('click', () => {
      if (p.q) {
        commandPose(p.q.map((v) => v * DEG));
        if (mode === 'ik') placeTargetAtTip();
      } else {
        setMode('ik');
        target.position.set(p.target[0] / 1000, p.target[1] / 1000, p.target[2] / 1000);
        onTargetMoved();
      }
    });
    ph.appendChild(b);
  }

  $('share').addEventListener('click', async () => {
    const url = location.href.split('#')[0] + '#q=' + command.map((v) => (v / DEG).toFixed(1)).join(',') +
      `&shapes=${coll.set}&table=${coll.table ? 1 : 0}&self=${coll.self ? 1 : 0}` + (mode === 'ik' ? '&tab=ik' : '');
    history.replaceState(null, '', url);
    try { await navigator.clipboard.writeText(url); $('share').textContent = 'Link copied'; }
    catch { $('share').textContent = 'Link in the address bar'; }
    setTimeout(() => { $('share').textContent = 'Copy link to this pose'; }, 1800);
  });
}

function setPayload(grams) {
  $('payload-v').textContent = `${grams.toFixed(0)} g`;
  if (payloadBody >= 0) model.body_mass[payloadBody] = Math.max(grams / 1000, 1e-6);
  if (!phys.on) { updateStatic(); updateReadouts(); }
}

function stallTorque() { return (MOTOR.kt * Math.min(phys.V, MOTOR.Imax * MOTOR.R)) / MOTOR.R; }

function updateMotorNote() {
  $('volt-v').textContent = `${phys.V.toFixed(1)} V`;
  const stall = stallTorque();
  const speed = phys.V / MOTOR.kt;
  const limitedBy = phys.V > MOTOR.Imax * MOTOR.R ? `the ${MOTOR.Imax} A current limit` : 'the supply voltage';
  $('motor-note').textContent =
    `At ${phys.V.toFixed(1)} V each HD1910 gives up to ${stall.toFixed(2)} N·m (${(stall / 0.0981).toFixed(1)} kg·cm, ` +
    `set by ${limitedBy}) and turns at most ${(speed / DEG).toFixed(0)}°/s with no load.`;
}

function gripperFromFraction(f) {
  const j = joint[GRIPPER_JOINT];
  return j.lo + f * (j.hi - j.lo);
}

function setMode(m) {
  mode = m;
  document.querySelectorAll('.tab').forEach((t) => t.classList.toggle('active', t.dataset.mode === m));
  $('fk-section').hidden = m !== 'fk';
  $('ik-section').hidden = m !== 'ik';
  setGizmoVisible(m === 'ik');
  applyCollisions(); // collisions only count on the inverse kinematics tab
  setPose(data, readPose(data));
  showGhost(null);
  updateReadouts();
  updateWorkspace(true);
  if (m === 'ik') {
    placeTargetAtTip();
    const j = joint[GRIPPER_JOINT];
    $('ik-gripper').value = String((command[3] - j.lo) / (j.hi - j.lo));
    $('elbow').value = command[2] >= 0 ? 'up' : 'down';
    setIkStatus('', true);
  }
}

function placeTargetAtTip() {
  const t = tipOf(command);
  target.position.set(t[0], t[1], t[2]);
  updateTargetInputs();
}

function updateTargetInputs() {
  $('tx').value = (target.position.x * 1000).toFixed(1);
  $('ty').value = (target.position.y * 1000).toFixed(1);
  $('tz').value = (target.position.z * 1000).toFixed(1);
}

function setIkStatus(msg, ok) {
  const el = $('ik-status');
  el.textContent = msg;
  el.className = 'status ' + (ok ? 'ok' : 'bad');
}

function onTargetMoved() {
  if (mode !== 'ik') return;
  updateTargetInputs();
  const t = [target.position.x, target.position.y, target.position.z];
  const elbowUp = $('elbow').value === 'up';
  const gripper = command[3];
  const res = $('solver').value === 'dls' ? solveDLS(t, elbowUp, gripper) : solveAnalytic(t, elbowUp);
  const problem = res.q ? poseProblem([res.q[0], res.q[1], res.q[2], gripper]) : '';
  if (problem) {
    setIkStatus(`Refused: ${problem} in that pose (shown see-through)`, false);
    showGhost(collisionReport(dataK));
    return;
  }
  showGhost(null);
  if (res.q) commandPose([res.q[0], res.q[1], res.q[2], gripper], 0.4);
  if (res.ok) {
    const e = Math.hypot(...tipOf(command).map((v, i) => v - t[i])) * 1000;
    setIkStatus(`Reached (error ${e.toFixed(2)} mm)`, true);
  } else {
    setIkStatus(res.reason, false);
  }
}

function syncSliders() {
  ALL_JOINTS.forEach((n, i) => {
    if (document.activeElement !== sliders[n]) sliders[n].value = (command[i] / DEG).toFixed(1);
    $('v-' + n).textContent = `${(command[i] / DEG).toFixed(1)}°`;
  });
}

function updateReadouts() {
  const now = readPose(data);
  ALL_JOINTS.forEach((n, i) => {
    $('a-' + n).textContent = `${(now[i] / DEG).toFixed(1)}°`;
    $('t-' + n).textContent = String(Math.round(2048 + now[i] * TICKS_PER_RAD));
  });
  const p = tcpPos(data);
  $('px').textContent = `${(p[0] * 1000).toFixed(1)} mm`;
  $('py').textContent = `${(p[1] * 1000).toFixed(1)} mm`;
  $('pz').textContent = `${(p[2] * 1000).toFixed(1)} mm`;
  // collisions of the arm as shown (in motor mode a move can hit something on the way)
  const rep = collisionReport(data);
  colourByContact(rep);
  const warn = [];
  if (rep.depth > 0) warn.push(`The arm is ${(rep.depth * 1000).toFixed(1)} mm into the table`);
  if (rep.pairs.length) warn.push(`The ${rep.pairs.join(', the ')} collide`);
  $('table-warn').hidden = warn.length === 0;
  $('table-warn').textContent = warn.join('. ');

  const stall = stallTorque();
  ALL_JOINTS.forEach((n, k) => {
    const o = phys.out[k];
    const atLimit = Math.abs(o.i) >= MOTOR.Imax - 1e-6 || Math.abs(o.tau) > stall;
    $('pt-' + n).textContent = `${o.tau.toFixed(3)} N·m`;
    $('pi-' + n).textContent = `${Math.abs(o.i).toFixed(2)} A`;
    const ps = $('ps-' + n);
    ps.textContent = `${((100 * Math.abs(o.tau)) / stall).toFixed(0)}%`;
    ps.className = atLimit ? 'warn' : '';
  });
  $('isup').textContent = phys.supplyI.toFixed(2);
  $('psup').textContent = phys.supplyP.toFixed(2);
  if (phys.on) {
    $('peak').textContent = `${phys.peakI.toFixed(2)} A`;
    $('psu').textContent = `${Math.max(1, Math.ceil(phys.peakI * 1.5 * 2) / 2).toFixed(1)} A`;
  }
  updateWorkspace();
}

function showMoveStats() {
  const s = phys.last;
  $('move-stats').innerHTML = `Last move (${s.duration.toFixed(1)} s): peak <b>${s.peakI.toFixed(2)} A</b>, energy ${s.energy.toFixed(2)} J`;
}

// Collision settings from the share link: #...&shapes=outlines&table=1&self=0
function collisionsFromHash() {
  const h = new URLSearchParams(location.hash.slice(1));
  if (h.has('shapes') && h.get('shapes') in SHAPE_SETS && shapeGeoms[h.get('shapes')].length) coll.set = h.get('shapes');
  if (h.has('table')) coll.table = h.get('table') !== '0';
  if (h.has('self')) coll.self = h.get('self') !== '0';
  return h.get('tab') === 'ik';
}

function poseFromHash() {
  const m = location.hash.match(/q=([-\d.,]+)/);
  if (!m) return null;
  const v = m[1].split(',').map(Number);
  if (v.length < 3 || v.some(Number.isNaN)) return null;
  return [v[0], v[1], v[2], v[3] || 0].map((x) => x * DEG);
}

let lastFrame = performance.now();
let lastReadout = 0;
function animate(now) {
  requestAnimationFrame(animate);
  const dt = Math.min((now - lastFrame) / 1000, 0.05);
  lastFrame = now;
  if (phys.on) {
    advancePhysics(dt);
    if (now - lastReadout > 100) { lastReadout = now; updateReadouts(); drawChart(); }
  }
  syncGeoms();
  renderer.render(scene, camera);
}

// ---------------------------------------------------------------- start

try {
  initScene();
  await loadModel();
  buildGeoms();
  const ikTab = collisionsFromHash();
  buildUI();
  applyCollisions();
  commandPose(poseFromHash() || [0, -30 * DEG, 90 * DEG, 0]);
  if (ikTab) setMode('ik');
  updateWorkspace(true);
  status(`MuJoCo ${MUJOCO_VERSION} (WebAssembly) · model ${MODEL_FILE}`);
  requestAnimationFrame(animate);
} catch (err) {
  console.error(err);
  status('Could not start: ' + err.message, true);
}
