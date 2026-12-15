// Gamepad tab recording: format choice and file names (the recording itself needs a browser).
import test from 'node:test';
import assert from 'node:assert/strict';
import { VIDEO_TYPES, clock, fileName, pickType, size } from '../js/recorder.js';
import { REGION, checkRegion, dragRegion, regionPixels } from '../js/record-region.js';

test('recorder: MP4 first, WebM when the browser cannot make MP4, none when it cannot record', () => {
  assert.deepEqual(pickType(() => true), { type: VIDEO_TYPES[0], ext: 'mp4' });
  assert.deepEqual(pickType((t) => t === 'video/mp4'), { type: 'video/mp4', ext: 'mp4' });
  assert.deepEqual(pickType((t) => t.startsWith('video/webm')), { type: 'video/webm;codecs=vp9', ext: 'webm' });
  assert.equal(pickType(() => false), null);
});

test('recorder: file name, clock and size in plain words', () => {
  assert.equal(fileName(new Date(2026, 11, 14, 9, 5, 7), 'overlay', 'mp4'), 'roboarm-2026-12-14-090507-overlay.mp4');
  assert.equal(clock(0), '0:00');
  assert.equal(clock(83.9), '1:23');
  assert.equal(size(4200), '4 kB');
  assert.equal(size(4_200_000), '4.2 MB');
});

const near = (a, b) => { for (const k of ['x', 'y', 'w', 'h']) assert.ok(Math.abs(a[k] - b[k]) < 1e-9, `${k}: ${a[k]} / ${b[k]}`); };

test('record region: the box moves and resizes, stays inside the picture and keeps a least size', () => {
  const r = { x: 0.2, y: 0.2, w: 0.5, h: 0.5 };
  near(dragRegion(r, 'move', 0.1, -0.1), { x: 0.3, y: 0.1, w: 0.5, h: 0.5 });
  near(dragRegion(r, 'move', 5, -5), { x: 0.5, y: 0, w: 0.5, h: 0.5 });
  near(dragRegion(r, 'se', 0.1, 0.2), { x: 0.2, y: 0.2, w: 0.6, h: 0.7 });
  near(dragRegion(r, 'nw', -5, -5), { x: 0, y: 0, w: 0.7, h: 0.7 });
  near(dragRegion(r, 'ne', -5, 5), { x: 0.2, y: 0.7 - REGION.min, w: REGION.min, h: REGION.min });
  for (const h of ['move', 'nw', 'ne', 'sw', 'se']) {
    for (const d of [-3, -0.33, 0.33, 3]) assert.ok(checkRegion(dragRegion(r, h, d, -d)), `${h} ${d}`);
  }
});

test('record region: the pixels never reach outside the box, with even sizes for MP4', () => {
  assert.deepEqual(regionPixels({ x: 0.25, y: 0.25, w: 0.5, h: 0.5 }, 1280, 720), { x: 320, y: 180, w: 640, h: 360 });
  for (const [W, H] of [[1280, 720], [641, 479]]) {
    for (let i = 0; i < 50; i++) {
      const r = { x: i * 0.011, y: i * 0.007, w: 0.1 + i * 0.006, h: 0.1 + i * 0.009 };
      const p = regionPixels(r, W, H);
      assert.ok(p.x >= r.x * W - 1e-3 && p.y >= r.y * H - 1e-3);
      assert.ok(p.x + p.w <= (r.x + r.w) * W + 1e-3 && p.y + p.h <= (r.y + r.h) * H + 1e-3);
      assert.ok(p.w % 2 === 0 && p.h % 2 === 0 && p.w > 0 && p.h > 0);
    }
  }
});

test('record region: a broken saved box is refused', () => {
  assert.ok(checkRegion(REGION.start));
  for (const bad of [null, {}, { x: 0, y: 0, w: 0, h: 1 }, { x: 0.8, y: 0, w: 0.5, h: 0.5 }, { x: 'a', y: 0, w: 1, h: 1 }]) assert.equal(checkRegion(bad), null);
});
