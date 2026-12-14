// Camera from the marker sheet: synthetic cameras look at the sheet, and the solver must find them again.
import assert from 'node:assert/strict';
import { test } from 'node:test';

import {
  BASE_STICKERS, SHEET, baseFromStickers, cameraFromMarkers, stickerCorners, cameraToView, focalFromFov, homography, markerCorners, pageToWorld, project,
  rodrigues, worldToPage,
} from '../js/camera-pose.js';

const W = 1280, H = 720;

/** A camera at `eye` (world m) looking at `at`, z up, rolled by `roll` rad, with focal length f (px). */
function lookAt(eye, at, f, roll = 0) {
  const sub = (a, b) => a.map((v, i) => v - b[i]);
  const nrm = (a) => { const n = Math.hypot(...a); return a.map((v) => v / n); };
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const z = nrm(sub(at, eye));                 // forward
  let x = nrm(cross(z, [0, 0, 1]));            // right
  let y = cross(z, x);                         // down
  const c = Math.cos(roll), s = Math.sin(roll);
  [x, y] = [x.map((v, i) => c * v + s * y[i]), y.map((v, i) => -s * x[i] + c * v)];
  const R = [x, y, z];
  const t = R.map((r) => -(r[0] * eye[0] + r[1] * eye[1] + r[2] * eye[2]));
  return { R, t, f, cx: W / 2, cy: H / 2 };
}

/** What the detector would report for this camera; noise in pixels, some markers hidden. */
function see(cam, { noise = 0, hide = [], seed = 1 } = {}) {
  let s = seed;
  const rnd = () => { s = (s * 16807) % 2147483647; return s / 2147483647 - 0.5; };
  return SHEET.markers.filter((m) => !hide.includes(m.id)).map((m) => ({
    id: m.id,
    corners: markerCorners(m.id).map((X) => {
      const [u, v] = project(cam, X);
      return { x: u + noise * 2 * rnd(), y: v + noise * 2 * rnd() };
    }),
  }));
}

const dist = (a, b) => Math.hypot(...a.map((v, i) => v - b[i]));
const camPos = (cam) => cameraToView(cam, H).position;

test('page and world agree', () => {
  assert.deepEqual(pageToWorld(SHEET.origin.x, SHEET.origin.y), [0, 0, 0]);
  // the top of the page is the arm's front (+x), the left of the page its left (+y)
  const [x, y] = pageToWorld(SHEET.origin.x - 10, SHEET.origin.y - 20);
  assert.ok(Math.abs(x - 0.02) < 1e-12 && Math.abs(y - 0.01) < 1e-12);
  const [px, py] = worldToPage(x, y);
  assert.ok(Math.abs(px - (SHEET.origin.x - 10)) < 1e-9 && Math.abs(py - (SHEET.origin.y - 20)) < 1e-9);
});

test('markers fit on the page and stay clear of the base', () => {
  const b = SHEET.base;
  const [bx0, by0] = worldToPage(b.x1 / 1000, b.y1 / 1000);
  const [bx1, by1] = worldToPage(b.x0 / 1000, b.y0 / 1000);
  for (const m of SHEET.markers) {
    assert.ok(m.x >= 5 && m.y >= 5 && m.x + SHEET.marker <= SHEET.width - 5 && m.y + SHEET.marker <= SHEET.height - 5, `marker ${m.id} off the page`);
    const overlap = m.x < bx1 && m.x + SHEET.marker > bx0 && m.y < by1 && m.y + SHEET.marker > by0;
    assert.ok(!overlap, `marker ${m.id} under the base`);
  }
  assert.equal(new Set(SHEET.markers.map((m) => m.id)).size, SHEET.markers.length);
  assert.equal(markerCorners(99), null);
});

test('homography maps the plane to the picture', () => {
  const cam = lookAt([0.35, -0.3, 0.3], [0, 0, 0.03], 900);
  const plane = [], image = [];
  for (const m of SHEET.markers) for (const X of markerCorners(m.id)) { plane.push([X[0], X[1]]); image.push(project(cam, X)); }
  const Hm = homography(plane, image);
  for (let i = 0; i < plane.length; i++) {
    const [X, Y] = plane[i];
    const w = Hm[2][0] * X + Hm[2][1] * Y + Hm[2][2];
    const u = (Hm[0][0] * X + Hm[0][1] * Y + Hm[0][2]) / w;
    const v = (Hm[1][0] * X + Hm[1][1] * Y + Hm[1][2]) / w;
    assert.ok(dist([u, v], image[i]) < 1e-6);
  }
});

const VIEWS = [
  ['front right, above', [0.35, -0.3, 0.3], [0, 0, 0.03], 900, 0],
  ['left side, low', [0.05, 0.45, 0.15], [0, 0, 0.05], 1100, 0],
  ['behind, tilted camera', [-0.4, -0.1, 0.35], [0.02, 0, 0], 700, 0.12],
  ['far away, narrow lens', [0.9, -0.7, 0.6], [0, 0, 0], 2400, -0.05],
];

for (const [name, eye, at, f, roll] of VIEWS) {
  test(`finds the camera exactly: ${name}`, () => {
    const cam = lookAt(eye, at, f, roll);
    const res = cameraFromMarkers(see(cam), W, H, 1000);
    assert.ok(res.ok, res.reason);
    assert.ok(res.focalMeasured);
    assert.ok(res.error < 1e-3, `error ${res.error}`);
    assert.ok(Math.abs(res.cam.f - f) / f < 1e-4, `f ${res.cam.f} vs ${f}`);
    assert.ok(dist(camPos(res.cam), eye) < 1e-5);
    assert.deepEqual(res.markers, [0, 1, 2, 3, 4, 5]);
  });

  test(`finds the camera with 1 px noise and markers hidden by the arm: ${name}`, () => {
    const cam = lookAt(eye, at, f, roll);
    const res = cameraFromMarkers(see(cam, { noise: 1, hide: [2, 3] }), W, H, 1000);
    assert.ok(res.ok, res.reason);
    assert.ok(res.error < 1.5, `error ${res.error}`);
    assert.ok(Math.abs(res.cam.f - f) / f < 0.08, `f ${res.cam.f} vs ${f}`);
    // what matters: the arm's area (around the origin, up to 30 cm high) lands where it should
    for (const X of [[0, 0, 0], [0, 0, 0.25], [0.15, 0.05, 0.1], [-0.05, -0.1, 0.2]]) {
      const a = project(cam, X), b = project(res.cam, X);
      assert.ok(dist(a, b) < 6, `${X} is ${dist(a, b).toFixed(1)} px off`);
    }
  });
}

test('one marker is enough when the lens is known', () => {
  const f = 900;
  const cam = lookAt([0.35, -0.3, 0.3], [0, 0, 0.03], f);
  const res = cameraFromMarkers(see(cam, { hide: [1, 2, 3, 4, 5] }), W, H, f);
  assert.ok(res.ok);
  assert.equal(res.focalMeasured, false);
  assert.ok(dist(camPos(res.cam), camPos(cam)) < 1e-4);
});

test('a sheet seen from straight above keeps the lens setting', () => {
  // square-on, the sheet can't tell the lens from the distance: keep the guess, still find the camera
  const cam = { R: [[0, -1, 0], [-1, 0, 0], [0, 0, -1]], t: [0, 0, 0.5], f: 800, cx: W / 2, cy: H / 2 };
  const res = cameraFromMarkers(see(cam), W, H, 800);
  assert.ok(res.ok);
  assert.equal(res.focalMeasured, false);
  assert.ok(res.error < 1e-3);
  assert.ok(Math.abs(res.cam.f - 800) < 1e-9);
});

test('markers from other sheets are ignored', () => {
  const res = cameraFromMarkers([{ id: 42, corners: [{ x: 1, y: 1 }, { x: 2, y: 1 }, { x: 2, y: 2 }, { x: 1, y: 2 }] }], W, H, 900);
  assert.equal(res.ok, false);
  assert.match(res.reason, /none of the sheet/);
});

test('three.js view: position, axes and field of view', () => {
  const eye = [0.35, -0.3, 0.3];
  const cam = lookAt(eye, [0, 0, 0.03], 900);
  const v = cameraToView(cam, H);
  assert.ok(dist(v.position, eye) < 1e-12);
  const fwd = v.back.map((x) => -x);
  const want = [0 - eye[0], 0 - eye[1], 0.03 - eye[2]];
  const n = Math.hypot(...want);
  assert.ok(dist(fwd, want.map((x) => x / n)) < 1e-12);
  assert.ok(v.up[2] > 0, 'up points up');
  assert.ok(Math.abs(focalFromFov(v.fov, H) - 900) < 1e-9);
  assert.ok(dist(rodrigues([0, 0, 0])[0], [1, 0, 0]) === 0);
});

/** The base stickers as this camera sees them, with the base shifted (mm) and turned (deg) on the sheet. */
function seeStickers(cam, { x = 0, y = 0, yaw = 0, raise = 0, noise = 0, hide = [] } = {}) {
  const c = Math.cos(yaw * Math.PI / 180), s = Math.sin(yaw * Math.PI / 180);
  let r = 7;
  const rnd = () => { r = (r * 16807) % 2147483647; return r / 2147483647 - 0.5; };
  return BASE_STICKERS.markers.filter((m) => !hide.includes(m.id)).map((m) => ({
    id: m.id,
    corners: stickerCorners(m.id).map(([bx, by]) => {
      const X = [(c * bx - s * by + x) / 1000, (s * bx + c * by + y) / 1000, (raise + BASE_STICKERS.topZ) / 1000];
      const [u, v] = project(cam, X);
      return { x: u + noise * 2 * rnd(), y: v + noise * 2 * rnd() };
    }),
  }));
}

test('base stickers: the base\'s shift and turn on the sheet, from two stickers or one', () => {
  const cam = lookAt([0.45, -0.35, 0.4], [0, 0, 0.02], 900);
  for (const pose of [{ x: 0, y: 0, yaw: 0 }, { x: 12, y: -7, yaw: 5 }, { x: -20, y: 15, yaw: -12, raise: 17 }]) {
    const b = baseFromStickers(seeStickers(cam, pose), cam, pose.raise ?? 0);
    assert.ok(b.ok, b.reason);
    assert.ok(Math.abs(b.x - pose.x) < 0.1 && Math.abs(b.y - pose.y) < 0.1 && Math.abs(b.yaw - pose.yaw) < 0.05, JSON.stringify(b));
    assert.deepEqual(b.markers, [6, 7]);
  }
  const one = baseFromStickers(seeStickers(cam, { x: 8, y: 4, yaw: 3, hide: [7] }), cam);
  assert.ok(one.ok && Math.abs(one.x - 8) < 0.1 && Math.abs(one.yaw - 3) < 0.05, JSON.stringify(one));
  const noisy = baseFromStickers(seeStickers(cam, { x: 8, y: 4, yaw: 3, noise: 0.5 }), cam);
  assert.ok(noisy.ok && Math.abs(noisy.x - 8) < 1.5 && Math.abs(noisy.y - 4) < 1.5 && Math.abs(noisy.yaw - 3) < 1.5, JSON.stringify(noisy));
});

test('base stickers: none in the picture, or a base far off the outline, is not taken', () => {
  const cam = lookAt([0.45, -0.35, 0.4], [0, 0, 0.02], 900);
  assert.equal(baseFromStickers([], cam).ok, false);
  const far = baseFromStickers(seeStickers(cam, { x: 90, y: 0 }), cam);
  assert.ok(!far.ok && far.reason.includes('too far'), far.reason);
  // the sheet's markers are not stickers
  assert.equal(baseFromStickers(see(cam), cam).ok, false);
  // stickers fit on the top plate, beside the base joint's servo, and their ids are not the sheet's
  for (const m of BASE_STICKERS.markers) {
    assert.ok(!SHEET.markers.some((k) => k.id === m.id));
    const h = BASE_STICKERS.marker / 2 + BASE_STICKERS.border;     // the cut sticker
    assert.ok(Math.abs(m.x) + h <= SHEET.base.x1 + 1e-9 && m.y - h >= SHEET.base.y0 - 1e-9 && m.y + h <= -9.5, JSON.stringify(m));
  }
});
