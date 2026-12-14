// The simulated arm for the Camera tab: the MuJoCo model (official WebAssembly build) posed with the
// real arm's joint angles, drawn with three.js. Loaded only when the Camera tab is first opened.
//
// The 3D camera can be turned by hand (mouse), or placed from the marker sheet (camera-pose.js).
// It is drawn either on its own background (side by side with the webcam), or see-through over the
// webcam picture.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

import { SHEET, cameraToView, pageToWorld, worldToPage } from './camera-pose.js';
import { MODEL_BASES, MODEL_FILE, MUJOCO_BASE } from './vendor.js';

const DEG = Math.PI / 180;
const JOINT_NAMES = ['J1', 'J2', 'J3', 'J4'];
const FINGERS = [['dito_dx', 0.005], ['dito_sx', -0.005]];   // finger travel = coef * J4 (rack and pinion)
const COLLISION_GROUPS = new Set([3, 4]);                      // hand-made boxes and part outlines: not drawn
const MESH = 7, BOX = 6, SPHERE = 2;
const BRIGHT = new THREE.Color(0x00d0ff);
export const DEFAULT_VIEW = { position: [0.42, -0.48, 0.36], target: [0.04, 0, 0.12], fov: 40, roll: 0 };

async function fetchOk(url) {
  const res = await fetch(url);
  if (!res.ok) throw new Error(`${url}: ${res.status}`);
  return res;
}

/** Loads MuJoCo and the arm model. Tries each folder in MODEL_BASES (or ?model=...). */
async function loadModel(status) {
  status('Loading MuJoCo…');
  const { default: loadMujoco } = await import(/* @vite-ignore */ MUJOCO_BASE + 'mujoco.js');
  const mujoco = await loadMujoco({ locateFile: (p) => MUJOCO_BASE + p });
  status('Loading the arm model…');
  const custom = new URLSearchParams(location.search).get('model');
  let xml = null, base = null;
  for (const b of custom ? [custom] : MODEL_BASES) {
    try {
      xml = await (await fetchOk(b + MODEL_FILE)).text();
      base = b;
      break;
    } catch { /* try the next folder */ }
  }
  if (!xml) throw new Error(`Could not find the arm model (${MODEL_FILE}). Serve the software/ folder, or build the Space (see the README).`);
  const doc = new DOMParser().parseFromString(xml, 'application/xml');
  const meshdir = doc.querySelector('compiler')?.getAttribute('meshdir') || '';
  const prefix = meshdir ? meshdir + '/' : '';
  const files = [...new Set([...doc.querySelectorAll('asset > mesh')].map((m) => m.getAttribute('file')).filter(Boolean))];
  const vfs = new mujoco.MjVFS();
  await Promise.all(files.map(async (f) => {
    const bytes = new Uint8Array(await (await fetchOk(base + prefix + f)).arrayBuffer());
    vfs.addBuffer(prefix + f, bytes);
  }));
  const model = mujoco.MjModel.from_xml_string(xml, vfs);
  const data = new mujoco.MjData(model);
  const JOINT = mujoco.mjtObj.mjOBJ_JOINT.value;
  const joint = {};
  for (const name of [...JOINT_NAMES, ...FINGERS.map((f) => f[0])]) {
    const id = mujoco.mj_name2id(model, JOINT, name);
    if (id < 0) throw new Error(`Joint "${name}" not found in the model`);
    joint[name] = { adr: model.jnt_qposadr[id], lo: model.jnt_range[2 * id], hi: model.jnt_range[2 * id + 1] };
  }
  return { mujoco, model, data, joint };
}

/** Triangles of a mesh geom. */
function meshGeometry(model, g) {
  const m = model.geom_dataid[g];
  const va = model.mesh_vertadr[m], vn = model.mesh_vertnum[m];
  const fa = model.mesh_faceadr[m], fn = model.mesh_facenum[m];
  let geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(model.mesh_vert.slice(3 * va, 3 * (va + vn))), 3));
  geometry.setIndex(new THREE.BufferAttribute(new Uint32Array(model.mesh_face.slice(3 * fa, 3 * (fa + fn))), 1));
  geometry = geometry.toNonIndexed();
  geometry.computeVertexNormals();
  return geometry;
}

/** The sheet as a picture on the table (side by side), and as outlines (over the webcam). */
function sheetObjects(svg) {
  const [x0, y0] = pageToWorld(0, 0), [x1, y1] = pageToWorld(SHEET.width, SHEET.height);
  const w = Math.abs(y1 - y0), h = Math.abs(x1 - x0);
  const cxw = (x0 + x1) / 2, cyw = (y0 + y1) / 2;

  const paper = new THREE.Group();
  if (svg) {
    const tex = new THREE.Texture();
    const img = new Image();
    img.onload = () => {
      const c = document.createElement('canvas');
      c.width = 2048; c.height = Math.round((2048 * SHEET.height) / SHEET.width);
      c.getContext('2d').drawImage(img, 0, 0, c.width, c.height);
      tex.image = c;
      tex.colorSpace = THREE.SRGBColorSpace;
      tex.anisotropy = 8;
      tex.needsUpdate = true;
    };
    img.src = 'data:image/svg+xml;charset=utf-8,' + encodeURIComponent(svg);
    // the picture's right (page x) must run along world -y and its top (page -y) along world +x:
    // a quarter turn clockwise seen from above
    const plane = new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshStandardMaterial({ map: tex, roughness: 1 }));
    plane.rotation.z = -Math.PI / 2;
    plane.position.set(cxw, cyw, 0.0003);
    plane.receiveShadow = true;
    paper.add(plane);
  }

  const lines = new THREE.Group();
  const mat = new THREE.LineBasicMaterial({ color: 0xffd400, depthTest: false, transparent: true, opacity: 0.9 });
  const loop = (pts) => {
    const g = new THREE.BufferGeometry().setFromPoints(pts.map(([px, py]) => new THREE.Vector3(...pageToWorld(px, py))));
    const l = new THREE.LineLoop(g, mat);
    l.renderOrder = 10;
    lines.add(l);
  };
  loop([[0, 0], [SHEET.width, 0], [SHEET.width, SHEET.height], [0, SHEET.height]]);
  for (const m of SHEET.markers) {
    const s = SHEET.marker;
    loop([[m.x, m.y], [m.x + s, m.y], [m.x + s, m.y + s], [m.x, m.y + s]]);
  }
  const b = SHEET.base;
  const [bx0, by0] = worldToPage(b.x1 / 1000, b.y1 / 1000), [bx1, by1] = worldToPage(b.x0 / 1000, b.y0 / 1000);
  loop([[bx0, by0], [bx1, by0], [bx1, by1], [bx0, by1]]);
  return { paper, lines };
}

/**
 * Creates the view. Options: status(text) while loading, onUserMove() when the camera is turned by hand,
 * sheetSvg: the printed sheet's SVG, to show it on the table.
 */
export async function createSimView({ status = () => {}, onUserMove = () => {}, sheetSvg = null } = {}) {
  const { mujoco, model, data, joint } = await loadModel(status);

  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(window.devicePixelRatio);
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  const canvas = renderer.domElement;
  canvas.className = 'sim-canvas';

  const scene = new THREE.Scene();
  const background = new THREE.Color(0xeef0f2);
  const camera = new THREE.PerspectiveCamera(DEFAULT_VIEW.fov, 4 / 3, 0.005, 20);
  camera.up.set(0, 0, 1);                                      // MuJoCo is z-up

  scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8a80, 1.2));
  const sun = new THREE.DirectionalLight(0xffffff, 2.0);
  sun.position.set(0.4, -0.3, 0.9);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -0.4, right: 0.4, top: 0.4, bottom: -0.4, near: 0.1, far: 2 });
  scene.add(sun);

  const table = new THREE.Group();                              // drawn only side by side
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(1.2, 1.2), new THREE.MeshStandardMaterial({ color: 0xdedfdc, roughness: 1 }));
  floor.receiveShadow = true;
  floor.position.z = -0.0005;
  const grid = new THREE.GridHelper(1.2, 48, 0xb8bab5, 0xc9cbc6);
  grid.rotation.x = Math.PI / 2;
  table.add(floor, grid);
  scene.add(table);
  const sheet = sheetObjects(sheetSvg);
  scene.add(sheet.paper, sheet.lines);

  // the arm: every visible part of the model, posed from MuJoCo's geom positions
  const arm = new THREE.Group();
  scene.add(arm);
  const parts = [];
  for (let g = 0; g < model.ngeom; g++) {
    if (COLLISION_GROUPS.has(model.geom_group[g])) continue;
    const type = model.geom_type[g], size = model.geom_size;
    let geometry;
    if (type === MESH) geometry = meshGeometry(model, g);
    else if (type === BOX) geometry = new THREE.BoxGeometry(2 * size[3 * g], 2 * size[3 * g + 1], 2 * size[3 * g + 2]);
    else if (type === SPHERE) geometry = new THREE.SphereGeometry(size[3 * g], 16, 12);
    else continue;                                               // the floor plane: drawn by three.js
    const rgba = model.geom_rgba;
    if (rgba[4 * g + 3] < 0.05) continue;
    const material = new THREE.MeshStandardMaterial({
      color: new THREE.Color(rgba[4 * g], rgba[4 * g + 1], rgba[4 * g + 2]), roughness: 0.55, transparent: true,
    });
    material.userData.color = material.color.clone();
    const mesh = new THREE.Mesh(geometry, material);
    mesh.matrixAutoUpdate = false;
    mesh.castShadow = mesh.receiveShadow = true;
    arm.add(mesh);
    parts.push([g, mesh]);
  }

  // marks drawn in the arm's frame (mm / 1000), over everything: the Point tab's spot and path
  const marks = new THREE.Group();
  marks.renderOrder = 20;
  arm.add(marks);
  function clearMarks() {
    for (const o of [...marks.children]) {
      marks.remove(o);
      o.geometry?.dispose();
      o.material?.dispose();
    }
  }
  const markMat = (color, opacity = 1) => new THREE.LineBasicMaterial({ color, depthTest: false, transparent: true, opacity });
  const markLine = (pts, mat, loop = false) => {
    const g = new THREE.BufferGeometry().setFromPoints(pts.map((p) => new THREE.Vector3(p.x / 1000, p.y / 1000, p.z / 1000)));
    const l = loop ? new THREE.LineLoop(g, mat) : new THREE.Line(g, mat);
    l.renderOrder = 20;
    marks.add(l);
  };

  const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
  function pose(deg) {
    const q = data.qpos;
    JOINT_NAMES.forEach((n, i) => { q[joint[n].adr] = clamp((deg[i] || 0) * DEG, joint[n].lo, joint[n].hi); });
    const grip = q[joint.J4.adr];
    for (const [name, coef] of FINGERS) q[joint[name].adr] = clamp(coef * grip, joint[name].lo, joint[name].hi);
    mujoco.mj_kinematics(model, data);
    const xp = data.geom_xpos, xm = data.geom_xmat;
    for (const [g, mesh] of parts) {
      const m = 9 * g, p = 3 * g;
      mesh.matrix.set(xm[m], xm[m + 1], xm[m + 2], xp[p], xm[m + 3], xm[m + 4], xm[m + 5], xp[p + 1],
        xm[m + 6], xm[m + 7], xm[m + 8], xp[p + 2], 0, 0, 0, 1);
    }
  }

  // camera: OrbitControls keeps the horizon level, so the camera's tilt (roll) is put back after it
  const controls = new OrbitControls(camera, canvas);
  let roll = 0;
  let userMoving = false;
  controls.addEventListener('start', () => { userMoving = true; tween = null; });
  controls.addEventListener('end', () => { userMoving = false; onUserMove(); });
  controls.addEventListener('change', () => { if (userMoving) onUserMove(); });

  // flyTo(): a short smooth move of the camera (the view cube's buttons)
  let tween = null;
  const hooks = new Set();
  const ease = (t) => (t < 0.5 ? 2 * t * t : 1 - 2 * (1 - t) * (1 - t));
  function stepTween(now) {
    if (!tween) return;
    const k = ease(Math.min(1, (now - tween.t0) / tween.ms));
    const target = tween.target0.clone().lerp(tween.target1, k);
    // turn the direction and change the distance separately, so the arm stays in the middle of the move
    const d0 = tween.off0.length(), d1 = tween.off1.length();
    const dir = tween.off0.clone().normalize().lerp(tween.off1.clone().normalize(), k);
    if (dir.lengthSq() < 1e-6) dir.set(0, 0, 1);              // exactly opposite: go over the top
    camera.position.copy(target).addScaledVector(dir.normalize(), d0 + (d1 - d0) * k);
    controls.target.copy(target);
    if (k >= 1) tween = null;
  }

  const state = { mode: 'side', opacity: 1, bright: false, showSheet: true, running: false, raf: 0, width: 0, height: 0 };

  function applyLook() {
    const solid = state.mode === 'side' ? 1 : state.opacity;
    for (const [, mesh] of parts) {
      const mat = mesh.material;
      mat.color.copy(state.bright ? BRIGHT : mat.userData.color);
      mat.emissive.copy(state.bright ? BRIGHT : new THREE.Color(0)).multiplyScalar(state.bright ? 0.35 : 0);
      mat.opacity = solid;
      mat.depthWrite = solid > 0.98;
      mesh.castShadow = state.mode === 'side';
    }
    scene.background = state.mode === 'side' ? background : null;
    table.visible = state.mode === 'side';
    sheet.paper.visible = state.mode === 'side' && state.showSheet;
    sheet.lines.visible = state.mode === 'overlay' && state.showSheet;
  }

  function frame() {
    if (!state.running) return;
    state.raf = requestAnimationFrame(frame);
    stepTween(performance.now());
    controls.update();
    camera.rotateZ(roll);
    renderer.render(scene, camera);
    for (const fn of hooks) fn(camera);
  }

  const view = {
    canvas,
    camera,
    /** Joint angles in degrees from upright, J1..J4, as the console reports them. */
    setAngles: pose,
    setSize(w, h) {
      if (w < 2 || h < 2 || (w === state.width && h === state.height)) return;
      state.width = w; state.height = h;
      renderer.setSize(w, h, false);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
    },
    /** 'side': own background, table and shadows. 'overlay': see-through, for drawing over the webcam. */
    setMode(mode) { state.mode = mode; applyLook(); },
    setOpacity(a) { state.opacity = a; applyLook(); },
    setBright(on) { state.bright = on; applyLook(); },
    setShowSheet(on) { state.showSheet = on; applyLook(); },
    /** How high the arm's base stands above the sheet, in mm (e.g. on the lower plate). */
    setBaseRaise(mm) { arm.position.z = mm / 1000; },
    /** Where the base stands on the sheet, if not on its outline (camera-pose.js baseFromStickers):
     *  { x, y, yaw } in mm, mm, degrees; null = on the outline. */
    setBasePose(b) {
      arm.position.x = (b?.x ?? 0) / 1000;
      arm.position.y = (b?.y ?? 0) / 1000;
      arm.rotation.z = ((b?.yaw ?? 0) * Math.PI) / 180;
    },
    setFov(deg) { camera.fov = deg; camera.updateProjectionMatrix(); },
    setRoll(deg) { roll = deg * DEG; },
    /** Where the camera is (or, during a flyTo, where it is going). */
    getView() {
      const target = tween ? tween.target1 : controls.target;
      const position = tween ? tween.target1.clone().add(tween.off1) : camera.position;
      return { position: position.toArray(), target: target.toArray(), fov: camera.fov, roll: roll / DEG };
    },
    setView(v) {
      tween = null;
      camera.position.fromArray(v.position);
      controls.target.fromArray(v.target);
      roll = (v.roll || 0) * DEG;
      view.setFov(v.fov);
      controls.update();
    },
    /** The table point under a click at clientX / clientY on the canvas, in the arm's frame (metres: [x, y];
     *  the same as the world's unless setBasePose moved the base), or null if the click looks above the
     *  horizon. The table is z = 0, the sheet's plane (the arm's base stands on it, or setBaseRaise above it). */
    pickTable(clientX, clientY) {
      const rect = canvas.getBoundingClientRect();
      if (!rect.width || !rect.height) return null;
      const ndc = new THREE.Vector2((clientX - rect.left) / rect.width * 2 - 1, -((clientY - rect.top) / rect.height) * 2 + 1);
      camera.updateMatrixWorld();
      const ray = new THREE.Raycaster();
      ray.setFromCamera(ndc, camera);
      const { origin: o, direction: d } = ray.ray;
      if (d.z > -1e-6) return null;
      const t = -o.z / d.z;
      arm.updateMatrixWorld();
      const p = arm.worldToLocal(new THREE.Vector3(o.x + t * d.x, o.y + t * d.y, 0));
      return [p.x, p.y];
    },
    /** Draws a spot on the table and the path to it, in the arm's frame (mm; z from the base's level).
     *  marks = { spot: {x, y, z}, goal: {x, y, z}, path: [{x, y, z}], ok } or null to clear. */
    setMarks(m) {
      clearMarks();
      if (!m) return;
      const color = m.ok ? 0x2ecc40 : 0xff4136;
      if (m.spot) {
        const ring = (r) => Array.from({ length: 40 }, (_, i) => {
          const a = i / 40 * 2 * Math.PI;
          return { x: m.spot.x + r * Math.cos(a), y: m.spot.y + r * Math.sin(a), z: m.spot.z };
        });
        markLine(ring(6), markMat(color), true);
        markLine(ring(12), markMat(color, 0.6), true);
        markLine([{ ...m.spot, x: m.spot.x - 18 }, { ...m.spot, x: m.spot.x + 18 }], markMat(color));
        markLine([{ ...m.spot, y: m.spot.y - 18 }, { ...m.spot, y: m.spot.y + 18 }], markMat(color));
      }
      if (m.spot && m.goal) markLine([m.spot, m.goal], markMat(color, 0.7));
      if (m.path?.length > 1) markLine(m.path, markMat(0xffdc00, 0.95));
    },
    /** Dragging and the mouse wheel turn the view (on), or do nothing (off: the view is lined up with the camera). */
    setControls(on) { controls.enabled = on; },
    /** Moves the camera smoothly to v ({position, target}, and fov / roll if given), in ms. */
    flyTo(v, ms = 350) {
      if (v.fov) view.setFov(v.fov);
      if (v.roll !== undefined) roll = v.roll * DEG;
      if (!state.running || ms <= 0) { view.setView({ ...view.getView(), ...v }); return; }
      tween = {
        t0: performance.now(), ms,
        target0: controls.target.clone(), target1: new THREE.Vector3().fromArray(v.target),
        off0: camera.position.clone().sub(controls.target),
        off1: new THREE.Vector3().fromArray(v.position).sub(new THREE.Vector3().fromArray(v.target)),
      };
    },
    /** fn(camera) after every picture drawn; returns a function that removes it. */
    onFrame(fn) { hooks.add(fn); return () => hooks.delete(fn); },
    /** Places the 3D camera where the marker sheet says the webcam is. cam: see camera-pose.js. */
    setFromCamera(cam, imageHeight) {
      const v = cameraToView(cam, imageHeight);
      const pos = new THREE.Vector3(...v.position);
      const fwd = new THREE.Vector3(...v.back).negate();
      // turn around a point in front of the camera, as far as the arm
      const dist = Math.max(0.05, new THREE.Vector3(0, 0, 0.1).sub(pos).dot(fwd));
      camera.position.copy(pos);
      controls.target.copy(pos.clone().addScaledVector(fwd, dist));
      camera.lookAt(controls.target);                          // level (z up), as OrbitControls keeps it
      const level = camera.quaternion.clone();
      const exact = new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().makeBasis(
        new THREE.Vector3(...v.right), new THREE.Vector3(...v.up), new THREE.Vector3(...v.back)));
      const r = level.invert().multiply(exact);                // what is left: a turn about the view axis
      roll = 2 * Math.atan2(r.z, r.w);
      if (roll > Math.PI) roll -= 2 * Math.PI;
      if (roll < -Math.PI) roll += 2 * Math.PI;
      view.setFov(v.fov);
      controls.update();
    },
    start() {
      if (state.running) return;
      state.running = true;
      frame();
    },
    stop() {
      state.running = false;
      cancelAnimationFrame(state.raf);
    },
    /** For the page tests: pixel of a world point on the canvas (CSS px). */
    toScreen(X) {
      const p = new THREE.Vector3(...X).project(camera);
      return [(p.x + 1) / 2 * state.width, (1 - p.y) / 2 * state.height];
    },
    renderNow() {
      controls.update(); camera.rotateZ(roll); renderer.render(scene, camera);
      for (const fn of hooks) fn(camera);
    },
  };

  view.setView(DEFAULT_VIEW);
  pose([0, 0, 0, 0]);
  applyLook();
  status('');
  return view;
}
