// Where is the webcam? Works out the camera's position, direction and lens from the printed
// marker sheet, so the 3D view can be lined up with the camera picture.
//
// Plain maths, no DOM and no libraries, so it runs in Node for the tests (tests/camera-pose.test.mjs).
//
// Frames
//   world   MuJoCo's: metres, origin on the base joint's axis at table level, x = the arm's front
//           (where it leans when the shoulder goes below 0°), y = its left, z = up.
//   page    the printed sheet: millimetres from the top-left corner, x to the right, y down.
//           The arm's front points to the top of the page.
//   camera  OpenCV's: x right, y down, z forward; pixels with (0, 0) at the top-left.

// ---- the marker sheet ----------------------------------------------------------------------------
export const SHEET = {
  width: 297,                      // A4 landscape, mm
  height: 210,
  origin: { x: 148.5, y: 105 },    // page point under the base joint's axis
  marker: 50,                      // side of each marker's black square, mm
  dictionary: 'ARUCO_MIP_36h12',   // js-aruco2's default dictionary: 6 x 6 bits, very few false finds
  // top-left corner of each marker on the page (mm); the id is the marker's number in the dictionary
  markers: [
    { id: 0, x: 12, y: 12 },
    { id: 1, x: 235, y: 12 },
    { id: 2, x: 12, y: 80 },
    { id: 3, x: 235, y: 80 },
    { id: 4, x: 12, y: 148 },
    { id: 5, x: 235, y: 148 },
  ],
  // the base plate's footprint in world mm: braccio_hd1910_light.xml, base_piastra_collision
  base: { x0: -45, x1: 45, y0: -40, y1: 50 },
};

/** Page mm -> world metres (on the table, z = 0). */
export function pageToWorld(px, py) {
  return [(SHEET.origin.y - py) / 1000, (SHEET.origin.x - px) / 1000, 0];
}

/** World metres -> page mm. */
export function worldToPage(x, y) {
  return [SHEET.origin.x - y * 1000, SHEET.origin.y - x * 1000];
}

/**
 * World corners of a marker, in the order the detector gives them: the printed marker's
 * top-left, top-right, bottom-right, bottom-left. null if the id is not on the sheet.
 */
export function markerCorners(id) {
  const m = SHEET.markers.find((k) => k.id === id);
  if (!m) return null;
  const s = SHEET.marker;
  return [[m.x, m.y], [m.x + s, m.y], [m.x + s, m.y + s], [m.x, m.y + s]].map(([x, y]) => pageToWorld(x, y));
}

// ---- small linear algebra --------------------------------------------------------------------------
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm = (a) => Math.hypot(a[0], a[1], a[2]);
const scale = (a, s) => a.map((v) => v * s);
const col = (M, j) => [M[0][j], M[1][j], M[2][j]];
const transpose = (M) => M[0].map((_, j) => M.map((r) => r[j]));
const matVec = (M, v) => M.map((r) => dot(r, v));
const matMul = (A, B) => A.map((r) => B[0].map((_, j) => r.reduce((s, v, k) => s + v * B[k][j], 0)));

/** Solves A x = b (A square) by Gaussian elimination with partial pivoting. null if singular. */
export function solveLinear(A, b) {
  const n = b.length;
  const M = A.map((r, i) => [...r, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    if (Math.abs(M[p][c]) < 1e-14) return null;
    [M[c], M[p]] = [M[p], M[c]];
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / M[c][c];
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
    }
  }
  const x = new Array(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let s = M[r][n];
    for (let k = r + 1; k < n; k++) s -= M[r][k] * x[k];
    x[r] = s / M[r][r];
  }
  return x;
}

function inverse3(M) {
  const [[a, b, c], [d, e, f], [g, h, i]] = M;
  const det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
  const inv = [
    [e * i - f * h, c * h - b * i, b * f - c * e],
    [f * g - d * i, a * i - c * g, c * d - a * f],
    [d * h - e * g, b * g - a * h, a * e - b * d],
  ];
  return inv.map((r) => r.map((v) => v / det));
}

/** Nearest rotation to a nearly orthonormal matrix (polar decomposition by iteration). */
function orthonormalize(M) {
  let R = M;
  for (let k = 0; k < 20; k++) {
    const Rit = transpose(inverse3(R));
    R = R.map((r, i) => r.map((v, j) => (v + Rit[i][j]) / 2));
  }
  return R;
}

/** Rotation matrix from a rotation vector (axis * angle). */
export function rodrigues(w) {
  const th = norm(w);
  if (th < 1e-12) return [[1, -w[2], w[1]], [w[2], 1, -w[0]], [-w[1], w[0], 1]];
  const [x, y, z] = scale(w, 1 / th);
  const c = Math.cos(th), s = Math.sin(th), C = 1 - c;
  return [
    [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
    [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
    [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
  ];
}

// ---- camera model ------------------------------------------------------------------------------------
/** Pixel of world point X seen by camera { R, t, f, cx, cy }; null if behind the camera. */
export function project(cam, X) {
  const p = matVec(cam.R, X).map((v, i) => v + cam.t[i]);
  if (p[2] <= 1e-9) return null;
  return [cam.f * (p[0] / p[2]) + cam.cx, cam.f * (p[1] / p[2]) + cam.cy];
}

/** Root-mean-square distance in pixels between where the points are seen and where the camera puts them. */
export function reprojectionError(cam, world, image) {
  let s = 0;
  for (let i = 0; i < world.length; i++) {
    const p = project(cam, world[i]);
    if (!p) return Infinity;
    s += (p[0] - image[i][0]) ** 2 + (p[1] - image[i][1]) ** 2;
  }
  return Math.sqrt(s / world.length);
}

// ---- from the sheet to the camera --------------------------------------------------------------------
/** Moves points so their mean is 0 and mean distance sqrt(2): keeps the homography well conditioned. */
function normalizer(pts) {
  const n = pts.length;
  const mx = pts.reduce((s, p) => s + p[0], 0) / n;
  const my = pts.reduce((s, p) => s + p[1], 0) / n;
  const d = pts.reduce((s, p) => s + Math.hypot(p[0] - mx, p[1] - my), 0) / n || 1;
  const k = Math.SQRT2 / d;
  return [[k, 0, -k * mx], [0, k, -k * my], [0, 0, 1]];
}

const apply = (T, p) => [T[0][0] * p[0] + T[0][2], T[1][1] * p[1] + T[1][2]];

/** Homography H (3 x 3, H[2][2] = 1) with image ~ H [X, Y, 1] for points on a plane. Needs 4+ points. */
export function homography(plane, image) {
  if (plane.length < 4) return null;
  const Tp = normalizer(plane), Ti = normalizer(image);
  const A = [], b = [];
  for (let i = 0; i < plane.length; i++) {
    const [X, Y] = apply(Tp, plane[i]);
    const [u, v] = apply(Ti, image[i]);
    A.push([X, Y, 1, 0, 0, 0, -u * X, -u * Y]); b.push(u);
    A.push([0, 0, 0, X, Y, 1, -v * X, -v * Y]); b.push(v);
  }
  const At = transpose(A);
  const h = solveLinear(matMul(At, A), matVec2(At, b));
  if (!h) return null;
  const Hn = [[h[0], h[1], h[2]], [h[3], h[4], h[5]], [h[6], h[7], 1]];
  // undo the normalisation: H = Ti^-1 Hn Tp
  const H = matMul(matMul(inverse3(Ti), Hn), Tp);
  return H.map((r) => r.map((v) => v / H[2][2]));
}

const matVec2 = (M, v) => M.map((r) => r.reduce((s, x, k) => s + x * v[k], 0));

/**
 * Focal length in pixels from a homography of image points measured from the picture's centre,
 * assuming square pixels and the lens centred on the picture. null when the view is too square-on
 * to tell (the sheet seen from straight above) or the answer makes no sense.
 */
export function focalFromHomography(H) {
  const [h11, h12] = H[0], [h21, h22] = H[1], [h31, h32] = H[2];
  // K^-1 h1 and K^-1 h2 must be orthogonal and the same length; K = diag(f, f, 1), x = 1 / f^2
  const eq = [
    [h11 * h12 + h21 * h22, h31 * h32],
    [h11 * h11 + h21 * h21 - h12 * h12 - h22 * h22, h31 * h31 - h32 * h32],
  ];
  const num = eq.reduce((s, [a, b]) => s + a * b, 0);
  const den = eq.reduce((s, [a]) => s + a * a, 0);
  if (den === 0) return null;
  const x = -num / den;
  if (!(x > 0)) return null;
  return 1 / Math.sqrt(x);
}

/** Camera rotation R and position t (world -> camera) from a centred homography and focal length. */
export function poseFromHomography(H, f) {
  const Kinv = [[1 / f, 0, 0], [0, 1 / f, 0], [0, 0, 1]];
  const M = matMul(Kinv, H);
  const m1 = col(M, 0), m2 = col(M, 1), m3 = col(M, 2);
  let lam = 2 / (norm(m1) + norm(m2));
  if (m3[2] * lam < 0) lam = -lam; // the sheet is in front of the camera
  const r1 = scale(m1, lam), r2 = scale(m2, lam), r3 = cross(r1, r2);
  const R = orthonormalize(transpose([r1, r2, r3]));
  return { R, t: scale(m3, lam) };
}

/**
 * Least-squares polish (Levenberg-Marquardt) of the camera so the sheet's points land where they
 * were seen. Moves the rotation, the position and, if fitFocal, the focal length.
 */
export function refineCamera(cam, world, image, { fitFocal = true, iterations = 60 } = {}) {
  const n = fitFocal ? 7 : 6;
  const residual = (c) => {
    const r = [];
    for (let i = 0; i < world.length; i++) {
      const q = project(c, world[i]);
      if (!q) return null;
      r.push(q[0] - image[i][0], q[1] - image[i][1]);
    }
    return r;
  };
  const cost = (r) => r.reduce((s, v) => s + v * v, 0);
  let best = cam;
  let r = residual(best);
  if (!r) return cam;
  let c0 = cost(r);
  let mu = 1e-3;
  for (let it = 0; it < iterations; it++) {
    // numerical Jacobian around the current camera
    const J = [];
    const h = 1e-6;
    for (let k = 0; k < n; k++) {
      const p = new Array(n).fill(0);
      p[k] = h;
      const rp = residual(makeFrom(best, p, fitFocal));
      p[k] = -h;
      const rm = residual(makeFrom(best, p, fitFocal));
      if (!rp || !rm) return best;
      J.push(rp.map((v, i) => (v - rm[i]) / (2 * h)));
    }
    const JtJ = J.map((a) => J.map((b2) => a.reduce((s, v, i) => s + v * b2[i], 0)));
    const Jtr = J.map((a) => a.reduce((s, v, i) => s + v * r[i], 0));
    let improved = false;
    for (let tries = 0; tries < 10; tries++) {
      const A = JtJ.map((row, i) => row.map((v, j) => (i === j ? v * (1 + mu) + 1e-12 : v)));
      const d = solveLinear(A, Jtr.map((v) => -v));
      if (!d) break;
      const cand = makeFrom(best, d, fitFocal);
      const rc = residual(cand);
      if (rc && cost(rc) < c0) {
        best = cand; r = rc;
        const gain = c0 - cost(rc);
        c0 = cost(rc);
        mu = Math.max(mu / 3, 1e-9);
        improved = gain > 1e-12 * (1 + c0);
        break;
      }
      mu *= 4;
    }
    if (!improved) break;
  }
  return best;
}

function makeFrom(cam, p, fitFocal) {
  return {
    ...cam,
    R: matMul(rodrigues([p[0], p[1], p[2]]), cam.R),
    t: [cam.t[0] + p[3], cam.t[1] + p[4], cam.t[2] + p[5]],
    f: fitFocal && p.length > 6 ? cam.f * Math.exp(p[6]) : cam.f,
  };
}

/**
 * The camera from markers found in the picture.
 *   found   [{ id, corners: [{x, y} x 4] }] as js-aruco2 gives them (pixels); may hold several
 *           pictures' worth of markers when the camera kept still
 *   width, height   picture size in pixels
 *   focalGuess      focal length (pixels) to use if the sheet alone can't tell it
 * Returns { ok, cam, error, markers, focalMeasured, reason }.
 */
export function cameraFromMarkers(found, width, height, focalGuess) {
  const world = [], image = [];
  const ids = new Set();
  for (const m of found) {
    const wc = markerCorners(m.id);
    if (!wc) continue;
    ids.add(m.id);
    for (let k = 0; k < 4; k++) {
      world.push(wc[k]);
      image.push([m.corners[k].x, m.corners[k].y]);
    }
  }
  if (!ids.size) return { ok: false, reason: 'none of the sheet\'s markers is in the picture' };
  const cx = width / 2, cy = height / 2;
  const centred = image.map(([u, v]) => [u - cx, v - cy]);
  const H = homography(world.map((p) => [p[0], p[1]]), centred);
  if (!H) return { ok: false, reason: 'the markers could not be measured' };

  let f = focalFromHomography(H);
  const plausible = (x) => Number.isFinite(x) && x > 0.25 * width && x < 8 * width;
  const focalMeasured = ids.size >= 2 && plausible(f);
  if (!focalMeasured) f = focalGuess;
  let cam = { ...poseFromHomography(H, f), f, cx, cy };
  cam = refineCamera(cam, world, image, { fitFocal: false });
  if (focalMeasured) {
    const fitted = refineCamera(cam, world, image, { fitFocal: true });
    if (plausible(fitted.f)) cam = fitted;
  }
  const error = reprojectionError(cam, world, image);
  return { ok: Number.isFinite(error), cam, error, markers: [...ids].sort((a, b) => a - b), focalMeasured, reason: '' };
}

// ---- to three.js --------------------------------------------------------------------------------------
/**
 * The camera as three.js wants it: position, the directions of its right, up and backward axes
 * in the world (three.js cameras look down their -z), and the vertical field of view in degrees.
 */
export function cameraToView(cam, height) {
  const Rt = transpose(cam.R);
  const position = scale(matVec(Rt, cam.t), -1);
  const right = cam.R[0];
  const up = scale(cam.R[1], -1);
  const back = scale(cam.R[2], -1);
  const fov = (2 * Math.atan(height / 2 / cam.f) * 180) / Math.PI;
  return { position, right, up, back, fov };
}

/** Focal length in pixels for a vertical field of view in degrees. */
export const focalFromFov = (fovDeg, height) => height / 2 / Math.tan((fovDeg * Math.PI) / 360);
