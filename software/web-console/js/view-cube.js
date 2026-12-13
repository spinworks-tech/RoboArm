// The view cube and zoom buttons over a 3D view (sim-view.js): click a side of the cube to look at the arm
// from that side, the arrows around it to walk round by 45°, + / − to come closer or step back, ⌂ for the
// usual view. The cube turns with the view, so it always shows which side you are looking from.
//
// World frame (MuJoCo): x = the arm's front, y = the arm's left, z = up. The maths is plain JS (tested in Node);
// createViewNav() adds the buttons to the page.

const DEG = Math.PI / 180;
export const NAV = {
  step: 45,            // degrees per arrow press
  zoom: 1.25,          // distance factor per + / − press
  minDist: 0.08,       // m, from the point the view turns around
  maxDist: 2.5,
  poleDeg: 89.9,       // straight from above / below, kept just short of 90° so the view knows which way is up
};

/** The cube's sides: n = outward normal; u, v = the label's right and down, as seen from outside. */
export const FACES = {
  front:  { label: 'Front',  title: 'Look at the arm from the front',        n: [1, 0, 0],  u: [0, 1, 0],  v: [0, 0, -1] },
  back:   { label: 'Back',   title: 'Look at the arm from behind',           n: [-1, 0, 0], u: [0, -1, 0], v: [0, 0, -1] },
  left:   { label: 'Left',   title: "Look from the arm's own left side",     n: [0, 1, 0],  u: [-1, 0, 0], v: [0, 0, -1] },
  right:  { label: 'Right',  title: "Look from the arm's own right side",    n: [0, -1, 0], u: [1, 0, 0],  v: [0, 0, -1] },
  top:    { label: 'Top',    title: 'Look straight down from above',         n: [0, 0, 1],  u: [0, 1, 0],  v: [1, 0, 0] },
  bottom: { label: 'Bottom', title: 'Look straight up from under the table', n: [0, 0, -1], u: [0, 1, 0],  v: [-1, 0, 0] },
};

const len = (a) => Math.hypot(a[0], a[1], a[2]);
const scale = (a, k) => a.map((x) => x * k);

/** Direction (unit) from the turning point to the camera for an azimuth and elevation in degrees. */
export function dirFrom(azDeg, elDeg) {
  const el = Math.max(-NAV.poleDeg, Math.min(NAV.poleDeg, elDeg)) * DEG, az = azDeg * DEG;
  return [Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)];
}

/** Azimuth (0 = from the front, 90 = from the arm's left) and elevation of an offset, in degrees. */
export function angles(offset) {
  const [x, y, z] = offset;
  return { az: Math.atan2(y, x) / DEG, el: Math.atan2(z, Math.hypot(x, y)) / DEG };
}

/** Offset (camera minus turning point) that looks at the given face, keeping the distance. Above and below,
 *  the arm's front is at the bottom / top of the picture (as the cube's labels read). */
export function faceOffset(face, dist) {
  const d = face === 'top' ? dirFrom(0, 90) : face === 'bottom' ? dirFrom(0, -90) : FACES[face].n;
  return scale(d, dist);
}

/** The next multiple of step after x (dir = +1) or before it (dir = −1); a value already within 1° of one counts as there. */
function snapNext(x, dir, step) {
  const k = dir > 0 ? Math.floor((x + 1) / step) + 1 : Math.ceil((x - 1) / step) - 1;
  return k * step;
}

/** One arrow press: 'left' / 'right' walk round the arm, 'up' / 'down' look from higher / lower (to straight
 *  above or below at most). Lands on multiples of NAV.step. Returns the new offset, same distance. */
export function orbitStep(offset, arrow) {
  const dist = len(offset);
  let { az, el } = angles(offset);
  if (Math.abs(el) >= NAV.poleDeg - 0.5) {
    // straight above or below: the azimuth is what the screen's up is, keep it
    el = Math.sign(el) * 90;
  }
  if (arrow === 'right') az = snapNext(az, 1, NAV.step);
  else if (arrow === 'left') az = snapNext(az, -1, NAV.step);
  else if (arrow === 'up') el = Math.min(90, snapNext(el, 1, NAV.step));
  else if (arrow === 'down') el = Math.max(-90, snapNext(el, -1, NAV.step));
  return scale(dirFrom(az, el), dist);
}

/** + / −: the same direction, closer (factor < 1) or further, within NAV.minDist..maxDist. */
export function zoomOffset(offset, factor) {
  const d = len(offset);
  const to = Math.max(NAV.minDist, Math.min(NAV.maxDist, d * factor));
  return scale(offset, to / d);
}

/**
 * CSS matrix3d (16 numbers, column-major) that draws a face of a cube of half-size h px as the camera sees it.
 * R: the camera's rotation, world → camera, as 9 numbers row by row (camera x right, y up, z towards the viewer).
 */
export function faceMatrix(R, face, h) {
  const { u, v, n } = FACES[face];
  const toCss = (w) => {
    const c = [0, 1, 2].map((i) => R[3 * i] * w[0] + R[3 * i + 1] * w[1] + R[3 * i + 2] * w[2]);
    return [c[0], -c[1], c[2]];                                // CSS: y down
  };
  const a = toCss(u), b = toCss(v), c = toCss(n);
  return [...a, 0, ...b, 0, ...c, 0, c[0] * h, c[1] * h, c[2] * h, 1];
}

/** Rotation (world → camera, 9 numbers row by row) from a three.js camera.matrixWorldInverse.elements. */
export function rotationOf(e) {
  return [e[0], e[4], e[8], e[1], e[5], e[9], e[2], e[6], e[10]];
}

/**
 * Adds the cube (top left) and the zoom buttons (right) to box, over the 3D view.
 * view: sim-view.js. onUse() runs before every button does its move (e.g. to leave the camera line-up);
 * onCamera(), if given, shows a 📷 button that goes back to the camera picture.
 */
export function createViewNav(box, view, { onUse = () => {}, onCamera = null, defaultView } = {}) {
  const el = document.createElement('div');
  el.className = 'view-nav';
  const H = 21;                                                // half the cube, px
  el.innerHTML = `
    <div class="vc" title="Click a side to look from there">
      <button class="vc-arrow up" data-arrow="up" title="Look from higher up" aria-label="Look from higher up">▲</button>
      <button class="vc-arrow left" data-arrow="left" title="Walk round to the left" aria-label="Walk round to the left">◀</button>
      <div class="vc-box"><div class="vc-cube">${Object.entries(FACES).map(([k, f]) =>
        `<button class="vc-face" data-face="${k}" title="${f.title}" aria-label="${f.title}">${f.label}</button>`).join('')}</div></div>
      <button class="vc-arrow right" data-arrow="right" title="Walk round to the right" aria-label="Walk round to the right">▶</button>
      <button class="vc-arrow down" data-arrow="down" title="Look from lower down" aria-label="Look from lower down">▼</button>
    </div>
    <div class="vz">
      <button data-zoom="in" title="Come closer" aria-label="Zoom in">+</button>
      <button data-zoom="out" title="Step back" aria-label="Zoom out">−</button>
      <button data-home title="Back to the usual view" aria-label="Usual view">⌂</button>
      <button data-camera title="Back to the camera picture (as lined up on tab 6 · Camera)" aria-label="Camera picture" hidden>📷</button>
    </div>`;
  const faces = [...el.querySelectorAll('.vc-face')];

  function draw(camera) {
    const R = rotationOf(camera.matrixWorldInverse.elements);
    for (const f of faces) f.style.transform = `matrix3d(${faceMatrix(R, f.dataset.face, H).map((x) => x.toFixed(5)).join(',')})`;
  }
  const off = view.onFrame(draw);

  el.addEventListener('click', (e) => {
    const b = e.target.closest('button');
    if (!b) return;
    e.preventDefault();
    if (b.dataset.camera !== undefined) { onCamera?.(); return; }
    onUse();
    const { position, target } = view.getView();
    const offset = position.map((p, i) => p - target[i]);
    let next;
    if (b.dataset.face) next = faceOffset(b.dataset.face, len(offset));
    else if (b.dataset.arrow) next = orbitStep(offset, b.dataset.arrow);
    else if (b.dataset.zoom) next = zoomOffset(offset, b.dataset.zoom === 'in' ? 1 / NAV.zoom : NAV.zoom);
    else if (b.dataset.home !== undefined) { view.flyTo(defaultView); return; }
    if (next) view.flyTo({ position: next.map((x, i) => x + target[i]), target, roll: 0 }, b.dataset.zoom ? 150 : 350);
  });

  box.append(el);
  return {
    el,
    /** Show the 📷 button (the camera picture can be shown instead). */
    setCamera(on) { el.querySelector('[data-camera]').hidden = !on; },
    remove() { off(); el.remove(); },
  };
}
