// The arm's kinematics for the Gamepad tab: where the gripper tip is for given joint angles (fk), and the
// joint angles that put it at a point (ik, closed form, as solveAnalytic in software/web/app.js).
// Angles in degrees, in the MuJoCo model's direction (st.angle: 0 = upright); positions in mm, in the model's
// world frame: x = the arm's front, y = its left, z = up, origin on the table under the base axis.
// The arm has no wrist: three joints place the tip, and the fingers always point along the forearm.

// From braccio_hd1910_light.xml (a test reads the file to check them)
export const GEO = {
  h: 78.9052,      // height of the shoulder (J2) axis: spalla z + braccio z
  L2: 104.0,       // shoulder to elbow: avambraccio z
  L3: 122.402,     // elbow to the tip (site tcp): carico z
  off: 16.7,       // sideways offset of the arm's plane from the base axis: braccio y + avambraccio y + carico y
};

// Where the tip and the elbow may go, so the arm keeps off the table and the base
export const WORK = {
  tipZ: 15,        // tip at least this high above the table
  elbowZ: 20,      // elbow too
  baseR: 75,       // within this distance of the base axis...
  baseZ: 70,       // ...the tip stays at least this high (over the base and the J1 servo)
  minR: 40,        // never closer than this to the base axis (the base would have to spin)
};

const RAD = Math.PI / 180;
const wrapDeg = (a) => ((a + 540) % 360) - 180;

/** Tip and elbow positions for q = { J1, J2, J3 } (degrees). */
export function fk(q) {
  const { h, L2, L3, off } = GEO;
  const a = -q.J2 * RAD, b = q.J3 * RAD, c1 = Math.cos(q.J1 * RAD), s1 = Math.sin(q.J1 * RAD);
  const place = (rho, z) => ({ x: rho * c1 - off * s1, y: rho * s1 + off * c1, z });
  return {
    tip: place(L2 * Math.sin(a) + L3 * Math.sin(a + b), h + L2 * Math.cos(a) + L3 * Math.cos(a + b)),
    elbow: place(L2 * Math.sin(a), h + L2 * Math.cos(a)),
  };
}

/** Joint angles that put the tip at p = { x, y, z }. elbowUp picks the branch with J3 >= 0.
 *  -> { reach, q }: reach false when p is out of reach (q is then the nearest stretched pose). */
export function ik(p, elbowUp = true) {
  const { h, L2, L3, off } = GEO;
  const r2 = p.x * p.x + p.y * p.y;
  if (r2 < off * off) return { reach: false, q: null };
  const rho = Math.sqrt(r2 - off * off);
  const q1 = Math.atan2(p.y, p.x) - Math.atan2(off, rho);
  const zp = p.z - h;
  let D = (rho * rho + zp * zp - L2 * L2 - L3 * L3) / (2 * L2 * L3);
  const reach = D >= -1 && D <= 1;
  D = Math.min(1, Math.max(-1, D));
  const b = (elbowUp ? 1 : -1) * Math.acos(D);
  const a = Math.atan2(rho, zp) - Math.atan2(L3 * Math.sin(b), L2 + L3 * Math.cos(b));
  return { reach, q: { J1: wrapDeg(q1 / RAD), J2: wrapDeg(-a / RAD), J3: b / RAD } };
}

/** How far the pose q breaks the rules: joints past their ranges ({ key: [lo, hi] }, degrees), the tip or
 *  the elbow too low, the tip over the base or too near its axis (mm). 0 = allowed. */
export function violation(q, ranges = {}) {
  let v = 0;
  for (const k of ['J1', 'J2', 'J3']) {
    const r = ranges[k];
    if (r) v += Math.max(0, r[0] - q[k]) + Math.max(0, q[k] - r[1]);
  }
  const { tip, elbow } = fk(q);
  const r = Math.hypot(tip.x, tip.y);
  v += Math.max(0, WORK.tipZ - tip.z) + Math.max(0, WORK.elbowZ - elbow.z) + Math.max(0, WORK.minR - r);
  if (r < WORK.baseR) v += Math.max(0, WORK.baseZ - tip.z);
  return v;
}
