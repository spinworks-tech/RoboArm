// The Point tab's planner (js/point.js): safe paths from the arm's pose to above a spot on the table.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { POINT, follower, maxZAt, planPoint, tipError, whyNot } from '../js/point.js';
import { WORK, fk, violation } from '../js/arm-ik.js';
import { PAD, READY } from '../js/gamepad.js';
import { JOINTS } from '../js/arm.js';

const RANGES = Object.fromEntries(JOINTS.map((j) => [j.key, [j.minDeg, j.maxDeg]]));
const UPRIGHT = { J1: 0, J2: 0, J3: 0 };
const BENT = { J1: 20, J2: -25, J3: 80 };

/** Every point of a plan keeps the rules, and neighbouring joint angles are close. */
function assertSafe(plan, ranges = RANGES) {
  plan.qs.forEach((q, i) => {
    if (i) {
      assert.ok(violation(q, ranges) < 1e-6, `point ${i} breaks the rules: ${JSON.stringify(q)}`);
      for (const k of ['J1', 'J2', 'J3']) assert.ok(Math.abs(q[k] - plan.qs[i - 1][k]) <= POINT.maxJumpDeg);
    }
    const t = fk(q).tip, p = plan.pts[i];
    assert.ok(Math.hypot(t.x - p.x, t.y - p.y, t.z - p.z) < 1e-6, 'the angles put the tip on the path');
  });
}

test('a spot in front: up, round, and down to the hover height', () => {
  const plan = planPoint(BENT, { x: 150, y: 0 }, { ranges: RANGES });
  assert.ok(plan.ok, plan.why);
  assert.equal(plan.glide, null);
  assert.deepEqual(plan.goal, { x: 150, y: 0, z: POINT.hoverMm });
  const last = plan.pts.at(-1);
  assert.ok(Math.abs(last.x - 150) < 1e-9 && Math.abs(last.z - POINT.hoverMm) < 1e-9);
  assertSafe(plan);
  // the tip never goes lower than where it ends
  assert.ok(plan.pts.every((p) => p.z >= POINT.hoverMm - 1e-9));
});

test('from upright, it first goes to the ready pose (a bent elbow)', () => {
  const plan = planPoint(UPRIGHT, { x: 120, y: 80 }, { ranges: RANGES });
  assert.ok(plan.ok, plan.why);
  assert.deepEqual(plan.glide, { J1: 0, J2: READY.J2, J3: READY.J3 });
  assertSafe(plan);
});

test('a spot behind the arm goes round the base, not over it', () => {
  const plan = planPoint(BENT, { x: -140, y: 30 }, { ranges: RANGES });
  assert.ok(plan.ok, plan.why);
  assertSafe(plan);
  for (const p of plan.pts) {
    const r = Math.hypot(p.x, p.y);
    if (r < WORK.baseR) assert.ok(p.z >= WORK.baseZ);
  }
});

test('the base range decides the way round', () => {
  const ranges = { ...RANGES, J1: [-170, 170] };
  // from +120° to about −150°: the short way crosses ±180°, past the base's ends; the long way (through 0°) is fine
  const from = { ...BENT, J1: 120 };
  const plan = planPoint(from, { x: -121, y: -89 }, { ranges });
  assert.ok(plan.ok, plan.why);
  assertSafe(plan, ranges);
  assert.ok(plan.qs.some((q) => Math.abs(q.J1) < 5), 'goes round through the front');
  // a spot the base can't turn to at all
  const no = planPoint(BENT, { x: -150, y: 0 }, { ranges });
  assert.ok(!no.ok && /base/.test(no.why), no.why);
});

test('refuses spots too far, too close to the base, and hover heights out of reach', () => {
  const far = planPoint(BENT, { x: 260, y: 0 }, { ranges: RANGES });
  assert.ok(!far.ok && /out of reach/.test(far.why), far.why);
  const near = planPoint(BENT, { x: 30, y: 10 }, { ranges: RANGES });
  assert.ok(!near.ok && /close to the base/.test(near.why), near.why);
  const overBase = planPoint(BENT, { x: 60, y: 0 }, { hover: 40, ranges: RANGES });
  assert.ok(!overBase.ok && /close to the base/.test(overBase.why), overBase.why);
  const ok = planPoint(BENT, { x: 70, y: 0 }, { hover: 90, ranges: RANGES });
  assert.ok(ok.ok, ok.why);
});

test('a raised base: the hover height counts from the table below it', () => {
  const plan = planPoint(BENT, { x: 150, y: 0 }, { hover: 60, raise: 20, ranges: RANGES });
  assert.ok(plan.ok, plan.why);
  assert.equal(plan.goal.z, 40);
});

test('whyNot: the rules in plain words', () => {
  assert.equal(whyNot({ x: 150, y: 0, z: 50 }, RANGES), '');
  assert.match(whyNot({ x: 150, y: 0, z: 5 }, RANGES), /too low/);
  assert.match(whyNot({ x: 150, y: 0, z: 50 }, { ...RANGES, J2: [-10, 10] }), /shoulder/);
  assert.ok(maxZAt(400) === -Infinity && maxZAt(100) > 200);
});

test('the follower glides, then follows the path, never turning a joint too fast', () => {
  const plan = planPoint(UPRIGHT, { x: 160, y: -60 }, { ranges: RANGES });
  assert.ok(plan.ok, plan.why);
  const f = follower(plan, UPRIGHT, 40);
  const dt = 1 / 60;
  let prev = UPRIGHT, q, done = false, t = 0;
  while (!done && t < 60) {
    ({ q, done } = f.step(dt));
    for (const k of ['J1', 'J2', 'J3']) assert.ok(Math.abs(q[k] - prev[k]) <= PAD.maxJointDps * dt + 1e-6, `${k} at ${t.toFixed(2)} s`);
    prev = q;
    t += dt;
  }
  assert.ok(done, 'arrives');
  assert.ok(tipError(q, plan.goal) < 0.5, `${tipError(q, plan.goal)} mm off`);
  // about as long as the path at 40 mm/s, plus the glide
  assert.ok(t > plan.length / 40 && t < plan.length / 40 + 6, `${t.toFixed(1)} s for ${plan.length.toFixed(0)} mm`);
});
