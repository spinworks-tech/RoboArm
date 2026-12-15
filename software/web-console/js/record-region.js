// Recording only part of the camera picture (Gamepad tab), for privacy: a live preview with a box to drag and
// resize. Only what is inside the box goes into the video; the rest never reaches the file. Web only.
// A region is in fractions of the camera picture, { x, y, w, h } from its top left corner, so it fits any size.

export const REGION = { min: 0.1, start: { x: 0.25, y: 0.2, w: 0.5, h: 0.6 } };

const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

/** A saved region, if it is usable -> a clean copy, or null. */
export function checkRegion(r) {
  if (!r || ![r.x, r.y, r.w, r.h].every(Number.isFinite)) return null;
  const e = 1e-6;
  if (r.w < REGION.min - e || r.h < REGION.min - e || r.x < -e || r.y < -e || r.x + r.w > 1 + e || r.y + r.h > 1 + e) return null;
  return { x: r.x, y: r.y, w: r.w, h: r.h };
}

/** Moves the box (handle 'move') or one of its corners ('nw', 'ne', 'sw', 'se') by dx, dy; it stays inside
 *  the picture and never gets smaller than REGION.min. */
export function dragRegion(r, handle, dx, dy) {
  if (handle === 'move') return { ...r, x: clamp(r.x + dx, 0, 1 - r.w), y: clamp(r.y + dy, 0, 1 - r.h) };
  let x0 = r.x, y0 = r.y, x1 = r.x + r.w, y1 = r.y + r.h;
  if (handle.includes('w')) x0 = clamp(x0 + dx, 0, x1 - REGION.min); else x1 = clamp(x1 + dx, x0 + REGION.min, 1);
  if (handle.includes('n')) y0 = clamp(y0 + dy, 0, y1 - REGION.min); else y1 = clamp(y1 + dy, y0 + REGION.min, 1);
  return { x: x0, y: y0, w: x1 - x0, h: y1 - y0 };
}

/** The region in pixels of a width x height picture: rounded inwards (nothing outside the box gets in), with
 *  an even width and height, which MP4 needs. */
export function regionPixels(r, width, height) {
  const e = 1e-6;
  const x = Math.ceil(r.x * width - e), y = Math.ceil(r.y * height - e);
  const even = (n) => Math.max(2, n - (n % 2));
  return { x, y, w: even(Math.floor((r.x + r.w) * width + e) - x), h: even(Math.floor((r.y + r.h) * height + e) - y) };
}

/** The preview with the box. onChange(region) after each drag. */
export function createRegionPicker(host, region, onChange) {
  let r = checkRegion(region) ?? { ...REGION.start };
  let locked = false, drag = null;
  host.innerHTML = `
    <div class="rec-pick">
      <video playsinline muted></video>
      <div class="rec-box" data-h="move" tabindex="0" role="group"
        aria-label="The part of the picture that is recorded. Arrow keys move it, Shift and arrow keys resize it.">
        <i data-h="nw"></i><i data-h="ne"></i><i data-h="sw"></i><i data-h="se"></i>
      </div>
    </div>`;
  const pick = host.querySelector('.rec-pick'), video = host.querySelector('video'), box = host.querySelector('.rec-box');

  function draw() {
    const pc = (v) => `${v * 100}%`;
    Object.assign(box.style, { left: pc(r.x), top: pc(r.y), width: pc(r.w), height: pc(r.h) });
  }
  const set = (next) => { r = next; draw(); };
  draw();

  box.addEventListener('pointerdown', (e) => {
    if (locked || drag || e.button !== 0) return;
    drag = { id: e.pointerId, h: e.target.dataset.h, x: e.clientX, y: e.clientY, from: r };
    box.setPointerCapture(e.pointerId);
  });
  box.addEventListener('pointermove', (e) => {
    if (e.pointerId !== drag?.id || locked) return;
    set(dragRegion(drag.from, drag.h, (e.clientX - drag.x) / pick.clientWidth, (e.clientY - drag.y) / pick.clientHeight));
  });
  const end = (e) => { if (e.pointerId === drag?.id) { drag = null; onChange({ ...r }); } };
  box.addEventListener('pointerup', end);
  box.addEventListener('pointercancel', end);
  box.addEventListener('keydown', (e) => {
    const d = { ArrowLeft: [-0.01, 0], ArrowRight: [0.01, 0], ArrowUp: [0, -0.01], ArrowDown: [0, 0.01] }[e.key];
    if (!d || locked) return;
    e.preventDefault();
    e.stopPropagation();
    set(dragRegion(r, e.shiftKey ? 'se' : 'move', ...d));
    onChange({ ...r });
  });

  return {
    video,
    get region() { return { ...r }; },
    /** The camera's stream, or null while it is off. */
    setStream(stream) {
      if (video.srcObject === stream) return;
      video.srcObject = stream;
      if (stream) video.play().catch(() => {});
    },
    /** The live picture is on screen, so the user has seen what the box holds. */
    get live() { return Boolean(video.srcObject) && video.readyState >= 2 && video.videoWidth > 0; },
    /** While recording the box stays where it is. */
    lock(on) { locked = on; if (on) drag = null; pick.classList.toggle('locked', on); },
  };
}
