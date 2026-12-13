// The view cube's maths (js/view-cube.js): which faces the camera sees, and the arrow / zoom steps.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { FACES, NAV, angles, dirFrom, faceMatrix, faceOffset, orbitStep, rotationOf, zoomOffset } from '../js/view-cube.js';

const sub = (a, b) => a.map((x, i) => x - b[i]);
const norm = (a) => { const l = Math.hypot(...a); return a.map((x) => x / l); };
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const close = (a, b, eps = 1e-6) => assert.ok(a.every((x, i) => Math.abs(x - b[i]) < eps), `${a} ≠ ${b}`);

/** World → camera rotation, rows right / up / back, for a z-up camera at pos looking at target (as three.js). */
function lookRotation(pos, target) {
  const back = norm(sub(pos, target));
  const right = norm(cross([0, 0, 1], back));
  const up = cross(back, right);
  return [...right, ...up, ...back];
}

/** Faces turned towards the camera (their normal points out of the screen). */
const seen = (R) => Object.keys(FACES).filter((f) => faceMatrix(R, f, 1)[10] > 0.01);

test('every face reads the right way round (no mirrored labels)', () => {
  for (const [k, { u, v, n }] of Object.entries(FACES)) {
    close(cross(u, v), n.map((x) => -x), 1e-12);             // CSS: x right, y down, z out
    assert.equal(dot(u, n), 0, k);
  }
});

test('the usual view sees the front, the right side and the top', () => {
  const R = lookRotation([0.42, -0.48, 0.36], [0.04, 0, 0.12]);
  assert.deepEqual(seen(R).sort(), ['front', 'right', 'top']);
});

test('looking at a face shows it straight on, label upright', () => {
  for (const f of Object.keys(FACES)) {
    const R = lookRotation(faceOffset(f, 0.5), [0, 0, 0]);
    assert.deepEqual(seen(R), [f]);
    const m = faceMatrix(R, f, 10);
    close([m[0], m[1], m[4], m[5]], [1, 0, 0, 1], 0.01);     // u → right, v → down
    close([m[12], m[13]], [0, 0], 0.05);          // (above / below: tilted 0.1°)
  }
});

test('a three.js matrixWorldInverse (column-major) gives the rows back', () => {
  const R = [1, 2, 3, 4, 5, 6, 7, 8, 9];
  const e = [1, 4, 7, 0, 2, 5, 8, 0, 3, 6, 9, 0, 0, 0, 0, 1];
  assert.deepEqual(rotationOf(e), R);
});

test('arrows walk round in 45° steps and stop straight above / below', () => {
  let o = faceOffset('front', 0.5);
  o = orbitStep(o, 'right');
  assert.ok(Math.abs(angles(o).az - 45) < 1e-6);
  o = orbitStep(o, 'left'); o = orbitStep(o, 'left');
  assert.ok(Math.abs(angles(o).az + 45) < 1e-6);
  // from the usual view (about 30° up) the first up goes to 45°, then straight above, and no further
  o = sub([0.42, -0.48, 0.36], [0.04, 0, 0.12]);
  const az0 = angles(o).az;
  o = orbitStep(o, 'up');
  assert.ok(Math.abs(angles(o).el - 45) < 1e-6);
  o = orbitStep(o, 'up');
  assert.ok(angles(o).el > 89.8);
  const top = orbitStep(o, 'up');
  close(top, o, 1e-9);
  assert.ok(Math.abs(angles(o).az - az0) < 1e-6, 'the way round is kept straight above');
  for (let i = 0; i < 6; i++) o = orbitStep(o, 'down');
  assert.ok(angles(o).el < -89.8);
  assert.ok(Math.abs(Math.hypot(...o) - Math.hypot(0.38, 0.48, 0.24)) < 1e-9, 'distance kept');
});

test('left / right straight above turns the picture', () => {
  const o = orbitStep(faceOffset('top', 0.4), 'right');
  assert.ok(angles(o).el > 89.8);
  assert.ok(Math.abs(angles(o).az - 45) < 1e-6);
});

test('zoom keeps the direction, within the limits', () => {
  const o = dirFrom(30, 20).map((x) => x * 0.5);
  const z = zoomOffset(o, 0.8);
  assert.ok(Math.abs(Math.hypot(...z) - 0.4) < 1e-9);
  close(norm(z), norm(o));
  assert.ok(Math.abs(Math.hypot(...zoomOffset(o, 0.01)) - NAV.minDist) < 1e-9);
  assert.ok(Math.abs(Math.hypot(...zoomOffset(o, 100)) - NAV.maxDist) < 1e-9);
});
