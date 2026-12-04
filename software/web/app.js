// RoboArm playground: forward and inverse kinematics of the Spinworks arm,
// using the official MuJoCo WebAssembly bindings and three.js.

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
const FINGERS = [['dito_dx', 0.005], ['dito_sx', -0.005]]; // finger travel = coef * J4 (rack and pinion)
const TCP_SITE = 'tcp';
const DEG = Math.PI / 180;
const TICKS_PER_RAD = 4096 / (2 * Math.PI); // HD1910: 4096 steps per turn

const $ = (id) => document.getElementById(id);
const status = (msg, bad = false) => {
  const el = $('load-status');
  el.textContent = msg;
  el.style.color = bad ? 'var(--bad)' : '';
};

// ---------------------------------------------------------------- MuJoCo

let mujoco, model, data;
const joint = {}; // name -> { id, adr, lo, hi }
let tcpSite = -1;
let geo = null;  // arm geometry for the closed-form solver
let jacp, jacr;

async function loadModel() {
  const { default: loadMujoco } = await import(MUJOCO_BASE + 'mujoco.js');
  mujoco = await loadMujoco({ locateFile: (p) => MUJOCO_BASE + p });

  status('Loading the arm model…');
  const xmlText = await fetchText(MODEL_BASE + MODEL_FILE);
  const doc = new DOMParser().parseFromString(xmlText, 'application/xml');
  const meshdir = doc.querySelector('compiler')?.getAttribute('meshdir') || '';
  const files = [...doc.querySelectorAll('asset > mesh')].map((m) => m.getAttribute('file')).filter(Boolean);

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

  const JOINT = mujoco.mjtObj.mjOBJ_JOINT.value;
  for (const name of [...ARM_JOINTS, GRIPPER_JOINT, ...FINGERS.map((f) => f[0])]) {
    const id = mujoco.mj_name2id(model, JOINT, name);
    if (id < 0) throw new Error(`Joint "${name}" not found in the model`);
    const r = model.jnt_range;
    joint[name] = { id, adr: model.jnt_qposadr[id], lo: r[2 * id], hi: r[2 * id + 1] };
  }
  tcpSite = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE.value, TCP_SITE);
  if (tcpSite < 0) throw new Error(`Site "${TCP_SITE}" not found in the model`);

  geo = armGeometry();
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

// q = [J1, J2, J3, J4] in radians
function setPose(q) {
  const qpos = data.qpos;
  ARM_JOINTS.forEach((n, i) => { qpos[joint[n].adr] = clamp(q[i], joint[n].lo, joint[n].hi); });
  const g = clamp(q[3], joint[GRIPPER_JOINT].lo, joint[GRIPPER_JOINT].hi);
  qpos[joint[GRIPPER_JOINT].adr] = g;
  for (const [name, coef] of FINGERS) qpos[joint[name].adr] = clamp(coef * g, joint[name].lo, joint[name].hi);
  mujoco.mj_forward(model, data);
}

function getPose() {
  const qpos = data.qpos;
  return [...ARM_JOINTS, GRIPPER_JOINT].map((n) => qpos[joint[n].adr]);
}

function tcpPos() {
  const p = data.site_xpos;
  return [p[3 * tcpSite], p[3 * tcpSite + 1], p[3 * tcpSite + 2]];
}

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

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
  let q = getPose();
  if ((q[2] >= 0) !== elbowUp || Math.abs(q[2]) < 0.05) q[2] = elbowUp ? 0.8 : -0.8;
  const lambda2 = 0.01 * 0.01;
  let err = Infinity;
  for (let it = 0; it < 200; it++) {
    setPose([q[0], q[1], q[2], gripper]);
    const p = tcpPos();
    const e = [target[0] - p[0], target[1] - p[1], target[2] - p[2]];
    err = Math.hypot(...e);
    if (err < 1e-4) break;
    mujoco.mj_jacSite(model, data, jacp, jacr, tcpSite);
    const Jfull = jacp.GetView();
    const nv = model.nv;
    const cols = ARM_JOINTS.map((n) => joint[n].adr); // hinge joints: dof index = qpos index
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

function buildGeoms() {
  const MESH = 7, BOX = 6, SPHERE = 2;
  const type = model.geom_type, rgba = model.geom_rgba, size = model.geom_size;
  for (let g = 0; g < model.ngeom; g++) {
    let geometry = null;
    if (type[g] === MESH) {
      const m = model.geom_dataid[g];
      const va = model.mesh_vertadr[m], vn = model.mesh_vertnum[m];
      const fa = model.mesh_faceadr[m], fn = model.mesh_facenum[m];
      const verts = new Float32Array(model.mesh_vert.slice(3 * va, 3 * (va + vn)));
      const faces = new Uint32Array(model.mesh_face.slice(3 * fa, 3 * (fa + fn)));
      geometry = new THREE.BufferGeometry();
      geometry.setAttribute('position', new THREE.BufferAttribute(verts, 3));
      geometry.setIndex(new THREE.BufferAttribute(faces, 1));
      geometry = geometry.toNonIndexed();
      geometry.computeVertexNormals();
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
    const mesh = new THREE.Mesh(geometry, material);
    mesh.castShadow = a >= 1;
    mesh.receiveShadow = true;
    mesh.matrixAutoUpdate = false;
    scene.add(mesh);
    geomObjects.push([g, mesh]);
  }
}

function syncGeoms() {
  const xp = data.geom_xpos, xm = data.geom_xmat;
  for (const [g, mesh] of geomObjects) {
    const m = 9 * g, p = 3 * g;
    mesh.matrix.set(
      xm[m], xm[m + 1], xm[m + 2], xp[p],
      xm[m + 3], xm[m + 4], xm[m + 5], xp[p + 1],
      xm[m + 6], xm[m + 7], xm[m + 8], xp[p + 2],
      0, 0, 0, 1,
    );
  }
  const t = tcpPos();
  tcpMarker.position.set(t[0], t[1], t[2]);
}

// Reachable area of the tip in the arm's current plane, above the table.
let workspaceJ1 = null;
function updateWorkspace(force = false) {
  const q1 = getPose()[0];
  if (!force && workspaceJ1 !== null && Math.abs(q1 - workspaceJ1) < 1e-6) return;
  workspaceJ1 = q1;
  const { h, L2, L3, off } = geo;
  const j2 = joint.J2, j3 = joint.J3;
  const pts = [];
  const c = Math.cos(q1), s = Math.sin(q1);
  for (let q2 = j2.lo; q2 <= j2.hi; q2 += 2.5 * DEG) {
    for (let q3 = j3.lo; q3 <= j3.hi; q3 += 2.5 * DEG) {
      const a = -q2;
      const rho = L2 * Math.sin(a) + L3 * Math.sin(a + q3);
      const z = h + L2 * Math.cos(a) + L3 * Math.cos(a + q3);
      if (z < 0) continue;
      pts.push(rho * c - off * s, rho * s + off * c, z);
    }
  }
  workspace.geometry.dispose();
  workspace.geometry = new THREE.BufferGeometry();
  workspace.geometry.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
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
  for (const name of [...ARM_JOINTS, GRIPPER_JOINT]) {
    const j = joint[name];
    const wrapEl = document.createElement('div');
    wrapEl.className = 'slider';
    wrapEl.innerHTML = `<div class="top"><span>${JOINT_LABELS[name]}</span><span id="v-${name}"></span></div>
      <input type="range" id="s-${name}" min="${(j.lo / DEG).toFixed(1)}" max="${(j.hi / DEG).toFixed(1)}" step="0.5">`;
    host.appendChild(wrapEl);
    const input = wrapEl.querySelector('input');
    input.addEventListener('input', () => {
      const q = getPose();
      q[[...ARM_JOINTS, GRIPPER_JOINT].indexOf(name)] = Number(input.value) * DEG;
      applyPose(q);
    });
    sliders[name] = input;
  }

  const readout = $('joint-readout');
  readout.innerHTML = '<tr><th></th><th>angle</th><th>servo position</th></tr>' +
    [...ARM_JOINTS, GRIPPER_JOINT].map((n) => `<tr><th>${n}</th><td id="a-${n}"></td><td id="t-${n}"></td></tr>`).join('');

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
    const q = getPose();
    q[3] = gripperFromFraction(Number($('ik-gripper').value));
    applyPose(q);
  });
  $('show-workspace').addEventListener('change', (e) => { workspace.visible = e.target.checked; });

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
        applyPose(p.q.map((v) => v * DEG));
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
    const url = location.href.split('#')[0] + '#q=' + getPose().map((v) => (v / DEG).toFixed(1)).join(',');
    history.replaceState(null, '', url);
    try { await navigator.clipboard.writeText(url); $('share').textContent = 'Link copied'; }
    catch { $('share').textContent = 'Link in the address bar'; }
    setTimeout(() => { $('share').textContent = 'Copy link to this pose'; }, 1800);
  });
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
  if (m === 'ik') {
    placeTargetAtTip();
    const j = joint[GRIPPER_JOINT];
    $('ik-gripper').value = String((getPose()[3] - j.lo) / (j.hi - j.lo));
    $('elbow').value = getPose()[2] >= 0 ? 'up' : 'down';
    setIkStatus('', true);
  }
}

function placeTargetAtTip() {
  const t = tcpPos();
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
  const gripper = getPose()[3];
  const res = $('solver').value === 'dls' ? solveDLS(t, elbowUp, gripper) : solveAnalytic(t, elbowUp);
  if (res.q) applyPose([res.q[0], res.q[1], res.q[2], gripper]);
  if (res.ok) {
    const e = Math.hypot(...tcpPos().map((v, i) => v - t[i])) * 1000;
    setIkStatus(`Reached (error ${e.toFixed(2)} mm)`, true);
  } else {
    setIkStatus(res.reason, false);
  }
}

function applyPose(q) {
  setPose(q);
  const now = getPose();
  [...ARM_JOINTS, GRIPPER_JOINT].forEach((n, i) => {
    sliders[n].value = (now[i] / DEG).toFixed(1);
    $('v-' + n).textContent = `${(now[i] / DEG).toFixed(1)}°`;
    $('a-' + n).textContent = `${(now[i] / DEG).toFixed(1)}°`;
    $('t-' + n).textContent = String(Math.round(2048 + now[i] * TICKS_PER_RAD));
  });
  const p = tcpPos();
  $('px').textContent = `${(p[0] * 1000).toFixed(1)} mm`;
  $('py').textContent = `${(p[1] * 1000).toFixed(1)} mm`;
  $('pz').textContent = `${(p[2] * 1000).toFixed(1)} mm`;
  updateWorkspace();
}

function poseFromHash() {
  const m = location.hash.match(/q=([-\d.,]+)/);
  if (!m) return null;
  const v = m[1].split(',').map(Number);
  if (v.length < 3 || v.some(Number.isNaN)) return null;
  return [v[0], v[1], v[2], v[3] || 0].map((x) => x * DEG);
}

function animate() {
  requestAnimationFrame(animate);
  syncGeoms();
  renderer.render(scene, camera);
}

// ---------------------------------------------------------------- start

try {
  initScene();
  await loadModel();
  buildGeoms();
  buildUI();
  applyPose(poseFromHash() || [0, -30, 90, 0]);
  updateWorkspace(true);
  status(`MuJoCo ${MUJOCO_VERSION} (WebAssembly) · model ${MODEL_FILE}`);
  animate();
} catch (err) {
  console.error(err);
  status('Could not start: ' + err.message, true);
}
