// The Gamepad tab's maths: the arm's kinematics (arm-ik.js) and the pad logic (gamepad.js).
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { test } from 'node:test';

import { GEO, WORK, fk, ik, violation } from '../js/arm-ik.js';
import { PAD, PadButtons, READY, jogStart, jogStep, nearlyStraight, readPad, shape, stickCmd, triggerMa } from '../js/gamepad.js';

const near = (a, b, tol, what) => assert.ok(Math.abs(a - b) <= tol, `${what}: ${a} vs ${b}`);

test('ik: the sizes are the MuJoCo model\'s', () => {
  const xml = readFileSync(new URL('../../simulation/mujoco/braccio_hd1910_light.xml', import.meta.url), 'utf8');
  const p = (name) => new RegExp(`<body name="${name}" pos="([^"]+)"`).exec(xml)[1].split(/\s+/).map(Number);
  const [spalla, braccio, avamb, carico] = ['spalla', 'braccio', 'avambraccio', 'carico'].map(p);
  near(GEO.h, (spalla[2] + braccio[2]) * 1000, 1e-3, 'h');
  near(GEO.L2, avamb[2] * 1000, 1e-3, 'L2');
  near(GEO.L3, carico[2] * 1000, 1e-3, 'L3');
  near(GEO.off, (braccio[1] + avamb[1] + carico[1]) * 1000, 1e-3, 'off');
  assert.ok(/<body name="carico"[^>]*>\s*(<[^>]*>\s*)*?<site name="tcp"/.test(xml), 'the tip is site tcp in body carico');
});

test('ik: directions as the model (x front, y left, z up)', () => {
  const up = fk({ J1: 0, J2: 0, J3: 0 }).tip;
  near(up.x, 0, 1e-9, 'x'); near(up.y, GEO.off, 1e-9, 'y'); near(up.z, GEO.h + GEO.L2 + GEO.L3, 1e-9, 'z');
  assert.ok(fk({ J1: 0, J2: -30, J3: 0 }).tip.x > 0, 'shoulder below 0° leans to +x');
  assert.ok(fk({ J1: 90, J2: -30, J3: 0 }).tip.y > 100, 'base +90°: the arm points to +y');
  assert.ok(fk({ J1: 0, J2: 0, J3: 40 }).tip.x > 0, 'elbow + bends the forearm forward');
});

test('ik: fk(ik(p)) = p, on both elbow branches', () => {
  let seed = 7;
  const rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
  for (let n = 0; n < 300; n++) {
    const q = { J1: -170 + 340 * rnd(), J2: -110 + 220 * rnd(), J3: (rnd() < 0.5 ? -1 : 1) * (5 + 140 * rnd()) };
    const p = fk(q).tip;
    const res = ik(p, q.J3 >= 0);
    assert.ok(res.reach);
    const back = fk(res.q).tip;
    near(back.x, p.x, 1e-6, 'x'); near(back.y, p.y, 1e-6, 'y'); near(back.z, p.z, 1e-6, 'z');
    near(res.q.J3, q.J3, 1e-6, 'J3');
  }
  assert.equal(ik({ x: 500, y: 0, z: 80 }).reach, false);
  assert.equal(ik({ x: 0, y: 0, z: 200 }).q, null);       // on the base axis
});

test('ik: the rules keep the tip off the table and the base', () => {
  assert.equal(violation(READY), 0);
  const low = ik({ x: 150, y: 0, z: 5 }).q;
  assert.ok(violation(low) > 0, 'tip under 15 mm');
  const overBase = ik({ x: 50, y: 0, z: 40 }).q;
  assert.ok(violation(overBase) > 0, 'tip low over the base');
  assert.ok(violation(READY, { J1: [10, 90] }) >= 10, 'a joint past its range');
  assert.ok(WORK.baseZ > WORK.tipZ);
});

test('pad: reading the standard mapping, dead zone and curve', () => {
  const buttons = Array.from({ length: 17 }, () => ({ pressed: false, value: 0 }));
  buttons[1] = { pressed: true, value: 1 };
  buttons[7] = { pressed: true, value: 0.5 };
  const s = readPad({ axes: [0.5, -1, 0, 0.3], buttons });
  assert.ok(s.btn.b && !s.btn.a && s.rt === 0.5 && s.ly === 1 && s.ry === -0.3);
  assert.equal(shape(0.1), 0);
  assert.equal(shape(1), 1);
  assert.equal(shape(-1), -1);
  assert.ok(shape(0.5) > 0 && shape(0.5) < 0.5);
  assert.equal(triggerMa(0, 200, 1000), 200);
  assert.equal(triggerMa(1, 200, 1000), 1000);
  assert.equal(triggerMa(0.51, 200, 1000) % PAD.strengthStep, 0);
});

test('pad: short and long presses', () => {
  const pb = new PadButtons();
  const st = (btn) => ({ btn: { a: false, b: false, x: false, y: false, lb: false, rb: false, view: false, menu: false, up: false, down: false, left: false, right: false, ...btn } });
  assert.deepEqual(pb.update(st({ menu: true }), 0), []);
  assert.deepEqual(pb.update(st({}), 300), ['toggle']);                 // short: start / stop control
  pb.update(st({ menu: true }), 1000);
  assert.deepEqual(pb.update(st({ menu: true }), 2100), ['play']);      // held one second: play
  assert.deepEqual(pb.update(st({}), 2300), []);                        // and nothing more when let go
  pb.update(st({ rb: true }), 3000);
  assert.deepEqual(pb.update(st({}), 3100), ['save']);
  pb.update(st({ rb: true }), 4000);
  assert.deepEqual(pb.update(st({ rb: true }), 5000), ['removeLast']);
  assert.deepEqual(pb.update(st({ b: true, a: true }), 6000), ['stop', 'grab']);   // STOP first
  assert.deepEqual(pb.update(st({ b: true, a: true }), 6100), []);                 // once per press
});

test('jog: crane and table directions', () => {
  const s0 = jogStart(READY);
  const r = (p) => Math.hypot(p.x, p.y);
  let s = jogStep(s0, { lx: 0, ly: 1, ry: 0 }, 0.1);
  assert.ok(r(s.tip) > r(s0.tip) + 7 && !s.edge, 'crane: stick up reaches out');
  s = jogStep(s0, { lx: 0, ly: 0, ry: 1 }, 0.1);
  assert.ok(s.tip.z > s0.tip.z + 7, 'right stick up raises');
  s = jogStep(s0, { lx: 1, ly: 0, ry: 0 }, 0.1);
  near(s.q.J1 - s0.q.J1, 4.5, 1e-6, 'crane: stick right swings anticlockwise');
  near(r(s.tip), r(s0.tip), 1e-6, 'swinging keeps the reach');
  s = jogStep(s0, { lx: 0, ly: 1, ry: 0 }, 0.1, { mode: 'table' });
  assert.ok(s.tip.x < s0.tip.x - 7, 'table: stick up = away from you (-x)');
  s = jogStep(s0, { lx: 1, ly: 0, ry: 0 }, 0.1, { mode: 'table' });
  assert.ok(s.tip.y > s0.tip.y + 7, 'table: stick right = your right (+y)');
  s = jogStep(s0, { lx: 0, ly: 1, ry: 0 }, 0.1, { mul: PAD.precision });
  assert.ok(r(s.tip) - r(s0.tip) < 2, 'LB: precision');
});

test('jog: stops at the edges, and slides along them', () => {
  let s = jogStart(READY);
  for (let i = 0; i < 100; i++) s = jogStep(s, { lx: 0, ly: 0, ry: -1 }, 0.05);
  assert.ok(s.edge, 'down to the table: refused there');
  near(fk(s.q).tip.z, WORK.tipZ, 5, 'stops just above the table');
  const before = s;
  s = jogStep(s, { lx: 0, ly: 1, ry: -1 }, 0.05);
  assert.ok(s.edge && Math.hypot(s.tip.x, s.tip.y) > Math.hypot(before.tip.x, before.tip.y), 'still reaches out along the table');
  for (let i = 0; i < 200; i++) s = jogStep(s, { lx: 0, ly: 1, ry: 0 }, 0.05);
  assert.ok(s.edge && ik(s.tip).reach, 'stops at the end of its reach');
  s = jogStep(jogStart(READY), { lx: 1, ly: 0, ry: 0 }, 0.1, { ranges: { J1: [-1, 2] } });
  assert.ok(s.edge && s.q.J1 === 0, 'a joint\'s range');
  // a pose that starts outside the rules may move back in, not further out
  const low = jogStart(ik({ x: 150, y: 0, z: 5 }).q);
  assert.ok(!jogStep(low, { lx: 0, ly: 0, ry: 1 }, 0.1).edge);
  assert.ok(jogStep(low, { lx: 0, ly: 0, ry: -1 }, 0.1).edge);
});

test('jog: near a straight arm the tip slows down instead of stopping', () => {
  const ranges = { J1: [-180, 180], J2: [-120, 120], J3: [-149, 149] };
  for (const q0 of [{ J1: 0, J2: -10, J3: 20 }, { J1: 0, J2: 30, J3: 60 }]) {
    for (const ry of [1, -1]) {
      let s = jogStart(q0), moved = 0;
      for (let i = 0; i < 10; i++) {
        const n = jogStep(s, { lx: 0, ly: 0, ry }, 0.016, { ranges });
        if (n.q !== s.q) moved++;
        for (const k of ['J1', 'J2', 'J3']) assert.ok(Math.abs(n.q[k] - s.q[k]) <= PAD.maxJointDps * 0.016 + 1e-6, `${k} too fast`);
        s = n;
      }
      assert.ok(moved >= 3, `from ${JSON.stringify(q0)} the right stick ${ry > 0 ? 'up' : 'down'} moved ${moved}/10 steps`);
    }
  }
});

test('jog: a pose over the base axis can move, but not further in', () => {
  const ranges = { J1: [-180, 180], J2: [-120, 120], J3: [-149, 149] };
  const s = jogStart({ J1: 0, J2: 30, J3: 60 });                 // tip near the base's axis: breaks the rule
  const down = jogStep(s, { lx: 0, ly: 0, ry: -1 }, 0.016, { ranges });
  assert.ok(down.q !== s.q, 'down is allowed: it keeps the same distance from the axis');
  assert.ok(nearlyStraight({ J1: 0, J2: 0, J3: 0 }) && !nearlyStraight(READY));
});

test('pad: the left stick left / right is flipped by default, and can be put back', () => {
  const s = { lx: 1, ly: 1, rx: 0, ry: -1 };
  assert.deepEqual(stickCmd(s), { lx: -1, ly: 1, ry: -1 });
  assert.deepEqual(stickCmd(s, { flipLx: false }), { lx: 1, ly: 1, ry: -1 });
  assert.ok(Object.is(stickCmd({ lx: 0.05, ly: 0, ry: 0 }).lx, 0));
});
