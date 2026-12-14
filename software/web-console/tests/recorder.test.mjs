// Gamepad tab recording: format choice and file names (the recording itself needs a browser).
import test from 'node:test';
import assert from 'node:assert/strict';
import { VIDEO_TYPES, clock, fileName, pickType, size } from '../js/recorder.js';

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
