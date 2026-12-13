// The Point tab's logic (experimental; tab 10), without the page: a spot clicked on the table (found from the
// lined-up camera, see sim-view.js pickTable) becomes a safe path for the gripper tip, which point-panel.js
// streams to the arm through the gamepad's jog (Arm.startJog / setJogTarget). Tested in Node.
//
// The path: if the arm is (nearly) straight or outside the rules, first a slow joint move to a ready pose;
// then the tip goes straight up (or down) to a travel height, round the base at that height, and straight
// down to a hover height above the spot. Every point on it is checked with the inverse kinematics and the
// same rules as the gamepad (arm-ik.js violation): in reach, joints inside their ranges, tip and elbow off the
// table, not low over the base. Positions in mm in the model's frame (x = the arm's front, y = its left,
// z = up from the level the base stands on); angles in degrees, the model's direction.
import { GEO, WORK, fk, ik, violation } from './arm-ik.js';
import { PAD, READY, nearlyStraight } from './gamepad.js';

export const POINT = {
  hoverMm: 50,         // the tip stops this high above the spot
  minHover: 20,
  maxHover: 150,
  speedMm: 30,         // tip speed along the path, mm/s
  minSpeed: 10,
  maxSpeed: 60,
  travelMm: 100,       // height of the move round the base (lower if the arm can't reach that high there)
  reachShare: 0.95,    // never stretch the arm past this share of its full length (near straight it turns fast)
  sampleMm: 2,         // the path is checked every this many mm
  maxJumpDeg: 10,      // two neighbouring points this far apart in a joint = the path crosses a joint's end
  glideDps: 30,        // the slow joint move to the ready pose
};

const lerp = (a, b, t) => a + (b - a) * t;
const reachMax = () => POINT.reachShare * (GEO.L2 + GEO.L3);

/** Highest tip (mm) the arm reaches at a distance r from the base axis, within POINT.reachShare. */
export function maxZAt(r) {
  const rho2 = Math.max(0, r * r - GEO.off * GEO.off), R = reachMax();
  return rho2 >= R * R ? -Infinity : GEO.h + Math.sqrt(R * R - rho2);
}

/** Why the arm can't put its tip at p, in plain words, or '' if it can. */
export function whyNot(p, ranges = {}, elbowUp = true) {
  const r = Math.hypot(p.x, p.y);
  if (r < WORK.minR || (r < WORK.baseR && p.z < WORK.baseZ)) return 'is too close to the base';
  const res = ik(p, elbowUp);
  const far = Math.hypot(Math.sqrt(Math.max(0, r * r - GEO.off * GEO.off)), p.z - GEO.h) > reachMax();
  if (!res.reach || far) return 'is out of reach, too far from the base';
  if (p.z < WORK.tipZ || fk(res.q).elbow.z < WORK.elbowZ) return 'is too low: the arm would touch the table';
  for (const k of ['J1', 'J2', 'J3']) {
    const rg = ranges[k];
    if (rg && (res.q[k] < rg[0] - 1e-6 || res.q[k] > rg[1] + 1e-6)) return `needs the ${{ J1: 'base', J2: 'shoulder', J3: 'elbow' }[k]} to go past the end of its range`;
  }
  return violation(res.q, ranges) > 1e-6 ? 'is outside the safe area' : '';
}

/** Points every POINT.sampleMm along a straight line from a to b (b included, a not). */
function line(a, b) {
  const n = Math.max(1, Math.ceil(Math.hypot(b.x - a.x, b.y - a.y, b.z - a.z) / POINT.sampleMm));
  return Array.from({ length: n }, (_, i) => {
    const t = (i + 1) / n;
    return { x: lerp(a.x, b.x, t), y: lerp(a.y, b.y, t), z: lerp(a.z, b.z, t) };
  });
}

/** Points round the base axis at height z, from a to b, turning by dTurn radians (sign = way round). */
function arc(a, b, z, dTurn) {
  const ra = Math.hypot(a.x, a.y), rb = Math.hypot(b.x, b.y), t0 = Math.atan2(a.y, a.x);
  const length = Math.abs(dTurn) * Math.max(ra, rb) + Math.abs(rb - ra);
  const n = Math.max(1, Math.ceil(length / POINT.sampleMm));
  return Array.from({ length: n }, (_, i) => {
    const t = (i + 1) / n, r = lerp(ra, rb, t), th = t0 + dTurn * t;
    return { x: r * Math.cos(th), y: r * Math.sin(th), z };
  });
}

/** Checks every point: -> [q per point] or a string (why not). */
function check(pts, q0, ranges, elbowUp) {
  const qs = [];
  let prev = q0;
  for (const p of pts) {
    const why = whyNot(p, ranges, elbowUp);
    if (why) return `on the way, the tip ${why}`;
    const { q } = ik(p, elbowUp);
    if (['J1', 'J2', 'J3'].some((k) => Math.abs(q[k] - prev[k]) > POINT.maxJumpDeg)) return 'on the way, the base would have to turn past the end of its range';
    qs.push(q);
    prev = q;
  }
  return qs;
}

/**
 * Plans the move from the joints' present angles q0 ({ J1, J2, J3 }) to POINT.hoverMm (or hover) above a spot
 * on the table ({ x, y } mm). raise = how high the base stands above the table (mm), so the table is at
 * z = −raise. -> { ok: true, glide, glideS, goal, pts, qs, length } (glide = joint angles to go to first, or null)
 * or { ok: false, why } (plain words).
 */
export function planPoint(q0, spot, { hover = POINT.hoverMm, raise = 0, ranges = {} } = {}) {
  const goal = { x: spot.x, y: spot.y, z: hover - raise };
  const reach = Math.hypot(goal.x, goal.y);
  const goalWhy = whyNot(goal, ranges, true);
  if (goalWhy) return { ok: false, why: `That spot ${goalWhy} (${reach.toFixed(0)} mm from the base axis, ${hover.toFixed(0)} mm above the table).` };

  let start = { J1: q0.J1, J2: q0.J2, J3: q0.J3 };
  let glide = null;
  if (nearlyStraight(start) || violation(start, ranges) > 1e-6) {
    glide = { J1: start.J1, J2: READY.J2, J3: READY.J3 };
    if (violation(glide, ranges) > 1e-6) return { ok: false, why: "The arm can't get to its ready pose from here. Move it by hand (Move tab) so the elbow is bent, then try again." };
    start = glide;
  }
  const elbowUp = start.J3 >= 0;
  const tip0 = fk(start).tip;
  if (whyNot(goal, ranges, elbowUp)) return { ok: false, why: 'The elbow is bent the other way round. Use the gamepad (Y) or the Move tab to bend it forwards first.' };

  const r0 = Math.hypot(tip0.x, tip0.y);
  const top = Math.min(maxZAt(r0), maxZAt(reach)) - 5;
  let zt = Math.max(goal.z, Math.min(Math.max(tip0.z, POINT.travelMm), top));
  if (Math.min(r0, reach) < WORK.baseR) zt = Math.max(zt, WORK.baseZ + 5);

  const up = { x: tip0.x, y: tip0.y, z: zt };
  const over = { x: goal.x, y: goal.y, z: zt };
  let turn = Math.atan2(goal.y, goal.x) - Math.atan2(tip0.y, tip0.x);
  turn = ((turn + 3 * Math.PI) % (2 * Math.PI)) - Math.PI;              // the short way round first
  let best = null;
  for (const d of [turn, turn - Math.sign(turn || 1) * 2 * Math.PI]) {
    const pts = [...line(tip0, up), ...arc(up, over, zt, d), ...line(over, goal)];
    const qs = check(pts, start, ranges, elbowUp);
    if (typeof qs !== 'string') { best = { pts, qs }; break; }
    best = best ?? qs;                                                  // keep the short way's reason
  }
  if (typeof best === 'string') return { ok: false, why: `Can't go there: ${best}.` };
  let length = 0;
  [tip0, ...best.pts].forEach((p, i, a) => { if (i) length += Math.hypot(p.x - a[i - 1].x, p.y - a[i - 1].y, p.z - a[i - 1].z); });
  const glideS = glide ? glideTime(q0, glide) : 0;
  return { ok: true, glide, glideS, goal, start: tip0, pts: [tip0, ...best.pts], qs: [start, ...best.qs], length, elbowUp };
}

/** Seconds the slow joint move from q to the ready pose g takes. */
function glideTime(q, g) {
  return Math.max(0.5, Math.max(...['J1', 'J2', 'J3'].map((k) => Math.abs(g[k] - q[k]))) / POINT.glideDps);
}

/**
 * Follows a plan in time: step(dt) -> { q, done } with the joint angles to send now. First the glide (a smooth
 * joint move at POINT.glideDps), then the tip along the path at speedMm, slower where a joint would turn faster
 * than PAD.maxJointDps.
 */
export function follower(plan, q0, speedMm = POINT.speedMm) {
  const cum = [0];
  for (let i = 1; i < plan.pts.length; i++) {
    const a = plan.pts[i - 1], b = plan.pts[i];
    cum.push(cum[i - 1] + Math.hypot(b.x - a.x, b.y - a.y, b.z - a.z));
  }
  const total = cum[cum.length - 1];
  const at = (s) => {
    let i = 1;
    while (i < cum.length - 1 && cum[i] < s) i++;
    const a = plan.pts[i - 1], b = plan.pts[i], seg = cum[i] - cum[i - 1];
    const t = seg > 0 ? Math.min(1, Math.max(0, (s - cum[i - 1]) / seg)) : 1;
    return { x: lerp(a.x, b.x, t), y: lerp(a.y, b.y, t), z: lerp(a.z, b.z, t) };
  };
  const from = { J1: q0.J1, J2: q0.J2, J3: q0.J3 };
  const g = plan.glide;
  const glideT = g ? glideTime(from, g) : 0;
  let tg = 0, s = 0, q = { ...from };
  return {
    get progress() { return total ? s / total : 1; },
    step(dt) {
      if (g && tg < glideT) {
        tg = Math.min(glideT, tg + dt);
        const u = tg / glideT, e = u * u * (3 - 2 * u);
        q = Object.fromEntries(['J1', 'J2', 'J3'].map((k) => [k, lerp(from[k], g[k], e)]));
        return { q, done: false };
      }
      const maxDeg = PAD.maxJointDps * Math.max(dt, 1e-3);
      let ds = speedMm * dt, next = null;
      for (let i = 0; i < 6; i++) {
        const cand = ik(at(Math.min(total, s + ds)), plan.elbowUp).q;
        const turn = Math.max(...['J1', 'J2', 'J3'].map((k) => Math.abs(cand[k] - q[k])));
        if (turn <= maxDeg || ds < 0.01) { next = cand; break; }
        ds *= 0.9 * maxDeg / turn;
      }
      if (next) { s = Math.min(total, s + ds); q = next; }
      return { q, done: s >= total - 1e-9 };
    },
  };
}

/** How far (mm) the tip at joint angles q is from p. */
export function tipError(q, p) {
  const t = fk(q).tip;
  return Math.hypot(t.x - p.x, t.y - p.y, t.z - p.z);
}

