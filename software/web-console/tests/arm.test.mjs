// The cases of software/console/tests/test_arm.py, against the simulated arm.
// Each case runs twice: straight on SimTransport, and through the packet code over a simulated cable.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { describe, test } from 'node:test';

import {
  Arm, BRACKET_JOINTS, DOCK_POSE, FREE_MOVE, PROFILE_FORMAT, checkProfile, defaultProfile, GRIPPER_CLOSED_DEG, GRIPPER_OPEN_MARGIN_DEG, JOINTS, addSimGravity, degFromPos, freeMoveCurrents, gravityTorques, posFromDeg,
} from '../js/arm.js';
import { PacketLink, PacketTransport, SimWire } from '../js/feetech.js';
import {
  ADDR_KP_LIVE, ADDR_LOCK, ADDR_MAX_ANGLE, ADDR_MIN_ANGLE, ADDR_OFFSET, Bus, CENTER, Feedback, MODE_CURRENT, MODE_POSITION, MODE_SPEED,
  SimServo, SimTransport, decSm, encSm, le16, now, sleep,
} from '../js/hd1910.js';

const STACKS = {
  sim: (servos) => new SimTransport(servos),
  wire: (servos) => {
    const sim = new SimTransport(servos);          // default arm when servos is null
    const wire = new SimWire(sim.servos);
    const link = new PacketLink((b) => wire.send(b), { timeoutMs: 20 });
    wire.attach(link);
    const t = new PacketTransport(link, 'simulated cable');
    t.servos = sim.servos;
    return t;
  },
};

/** The servo's position for a joint angle in the model's direction (the shoulder and elbow count the
 *  other way: joint.sign). */
const raw = (key, deg) => posFromDeg(JOINTS.find((j) => j.key === key).sign * deg);

async function settle(arm, secs) {
  const events = [];
  const end = now() + secs;
  while (now() < end) {
    events.push(...(await arm.poll()));
    await sleep(10);
  }
  return events;
}

test('sign-magnitude', () => {
  assert.equal(encSm(-1), 0x8001);
  assert.equal(decSm(0x8001), -1);
  assert.equal(encSm(-5, 10), 0x405);
  assert.equal(decSm(0x405, 10), -5);
  assert.equal(decSm(encSm(1234)), 1234);
});

test('feedback parse', () => {
  const d = new Uint8Array(15);
  d.set(le16(encSm(-10)), 0);
  d.set(le16(encSm(-250, 10)), 4);
  d[6] = 61; d[7] = 33; d[9] = 0b100; d[10] = 1;
  d.set(le16(encSm(20)), 13);
  const f = Feedback.parse(d);
  assert.deepEqual([f.pos, f.load, f.volt, f.temp, f.current], [-10, -25, 6.1, 33, 130]);
});

test('angles', () => {
  assert.equal(degFromPos(CENTER), 0);
  assert.equal(degFromPos(0), -180);
  assert.equal(Math.round(degFromPos(CENTER + 1024)), 90);
  assert.equal(posFromDeg(-500), 0);
  assert.equal(posFromDeg(500), 4095);
});

// poses and torques from MuJoCo (software/simulation/mujoco/gravity_table.py); pytest checks the same file
const GRAVITY_CASES = JSON.parse(readFileSync(new URL('../../simulation/mujoco/gravity_cases.json', import.meta.url))).cases;

test('gravity torques match MuJoCo', () => {
  assert.ok(GRAVITY_CASES.length > 100);
  for (const { deg, torque_Nm: ref } of GRAVITY_CASES) {
    const mine = gravityTorques(deg);
    for (const j of [0, 1, 2, 3]) {
      assert.ok(Math.abs(mine[j] - ref[j]) <= Math.max(1e-4, 0.01 * Math.abs(ref[j])), `${deg}: ${mine} vs ${ref}`);
    }
  }
});

test('free-move currents: gravity share, soft wall, flip, cap', () => {
  const still = [0, 0, 0, 0];
  const out = freeMoveCurrents([0, -90, 0, 0], still);
  assert.ok(Math.abs(out.J2.ma - 190) < 5 && !out.J2.wall);             // issue #15: ~190 mA straight out
  assert.equal(freeMoveCurrents([0, -90, 0, 0], still, { strength: 0.5 }).J2.ma, Math.trunc(out.J2.ma / 2 / 6.5) * 6.5);
  assert.equal(freeMoveCurrents([0, -90, 0, 0], still, { flip: { J2: true } }).J2.ma, -out.J2.ma);
  // past the wall's start the joint is pushed back into its range, harder when moving outwards
  const low = freeMoveCurrents([0, -115, 0, 0], still, { strength: 0 });
  assert.ok(low.J2.wall && low.J2.ma > 200);
  const high = freeMoveCurrents([0, 0, 145, 0], still, { strength: 0 });
  assert.ok(high.J3.wall && high.J3.ma < 0);
  const moving = freeMoveCurrents([0, -112, 0, 0], [0, -40, 0, 0], { strength: 0 });
  assert.ok(moving.J2.ma > freeMoveCurrents([0, -112, 0, 0], still, { strength: 0 }).J2.ma);
  assert.ok(freeMoveCurrents([0, -119, 0, 0], [0, -200, 0, 0], { strength: 3 }).J2.ma <= FREE_MOVE.capMa);
});

const r1 = (x) => Math.round(x * 10) / 10;

test('profile defaults and checks', () => {
  const p = defaultProfile();
  assert.deepEqual(checkProfile(p)[0], p);
  assert.ok(JOINTS.every((j) => p.joints[j.key].sign === j.sign));
  assert.deepEqual(p.dock_pose, DOCK_POSE);
  assert.equal(checkProfile({ format: 'something else' })[0], null);
  assert.ok(checkProfile({ ...p, version: 99 })[1].includes('newer'));
  assert.equal(checkProfile({ ...p, joints: { J2: { sign: 2 } } })[0], null);
  assert.equal(checkProfile({ ...p, dock_pose: { J2: 500 } })[0], null);
  const [partial] = checkProfile({ format: PROFILE_FORMAT, version: 1, joints: { J1: { sign: 1 } } });
  assert.ok(partial.joints.J1.sign === 1 && partial.joints.J2.sign === JOINTS[1].sign);
});

test('the profile format is the same as the terminal console\'s', () => {
  // arm.py writes the same keys: a file saved by one console loads in the other
  const src = readFileSync(new URL('../../console/arm.py', import.meta.url), 'utf8');
  assert.ok(src.includes(`PROFILE_FORMAT = "${PROFILE_FORMAT}"`));
  assert.ok(src.includes('"joints": {j.key: {"sign": j.sign}') && src.includes('"dock_pose": dict(DOCK_POSE)'));
});

for (const [stackName, makeTransport] of Object.entries(STACKS)) {
  describe(`arm over ${stackName}`, () => {
    async function makeArm(servos = null) {
      const t = makeTransport(servos);
      const arm = new Arm(new Bus(t));
      await arm.connect();
      return { arm, t };
    }

    test('connect finds all joints', async () => {
      const { arm } = await makeArm();
      assert.ok(arm.states.every((s) => s.online));
      assert.equal(arm.state('J1').origMode, 4);
    });

    for (const [bit, sense] of [[15, 1], [15, -1], [11, 1], [11, -1]]) {
      for (const start of [2400, 1700, CENTER + 1, 100]) {
        test(`centre here, offset bit ${bit} sense ${sense}, start ${start}`, async () => {
          const { arm, t } = await makeArm([new SimServo(1, { startPos: start, ofsBit: bit, ofsSense: sense })]);
          const [ok, msg] = await arm.centerHere(arm.state('J1'));
          assert.ok(ok, msg);
          assert.ok(Math.abs((await arm.bus.feedback(1)).pos - CENTER) <= 1);
          assert.equal(t.servos[0].mem[ADDR_LOCK], 1);        // EEPROM locked again
        });
      }
    }

    test('centre here twice is stable', async () => {
      const { arm } = await makeArm([new SimServo(1, { startPos: 2500 })]);
      const st = arm.state('J1');
      assert.ok((await arm.centerHere(st))[0]);
      assert.ok((await arm.centerHere(st))[0]);
      assert.ok(Math.abs((await arm.bus.feedback(1)).pos - CENTER) <= 1);
    });

    test('centre puts the offset back when the servo ignores it', async () => {
      const s = new SimServo(1, { startPos: 2500 });
      s.offset = () => 0;                                   // firmware that ignores the offset register
      s.mem.set(le16(77), ADDR_OFFSET);
      const { arm } = await makeArm([s]);
      const [ok, msg] = await arm.centerHere(arm.state('J1'));
      assert.ok(!ok && msg.includes('put back'));
      assert.equal(s.r2(ADDR_OFFSET), 77);
    });

    test('centre here to a target angle', async () => {
      const { arm } = await makeArm([new SimServo(4, { startPos: 1000 })]);
      const [ok, msg] = await arm.centerHere(arm.state('J4'), 71.4);
      assert.ok(ok, msg);
      assert.ok(Math.abs(-degFromPos((await arm.bus.feedback(4)).pos) - 71.4) <= 0.2);   // the gripper counts the other way
    });

    test('centre ALL with the bracket', async () => {
      const starts = { 1: 2300, 2: 1800, 3: 2600, 4: 3000 };
      const { arm, t } = await makeArm(Object.entries(starts).map(([i, p]) => new SimServo(Number(i), { startPos: p })));
      await arm.hold(arm.state('J2'), true);
      const [ok, msg] = await arm.centerAllHere();
      assert.ok(ok, msg);
      for (const k of BRACKET_JOINTS) {
        const st = arm.state(k);
        assert.ok(Math.abs((await arm.bus.feedback(st.id)).pos - CENTER) <= 1);
        assert.ok(!st.torque);
      }
      assert.equal(t.servos[3].r2(ADDR_OFFSET), 0);              // the gripper is not changed
      assert.equal((await arm.bus.feedback(4)).pos, 3000);
    });

    test('centre ALL in the dock', async () => {
      const starts = { 1: 2300, 2: 1800, 3: 2600, 4: 3000 };
      const { arm, t } = await makeArm(Object.entries(starts).map(([i, p]) => new SimServo(Number(i), { startPos: p })));
      await arm.hold(arm.state('J3'), true);
      let [ok, msg] = await arm.centerAllHere(true);
      assert.ok(ok, msg);
      for (const [k, deg] of Object.entries(DOCK_POSE)) {
        const st = arm.state(k);
        assert.ok(Math.abs(st.joint.sign * degFromPos((await arm.bus.feedback(st.id)).pos) - deg) <= 0.2, k);
        assert.ok(!st.torque);
      }
      assert.equal(t.servos[3].r2(ADDR_OFFSET), 0);              // the gripper is not changed
      assert.equal((await arm.bus.feedback(4)).pos, 3000);
      [ok, msg] = await arm.centerAllHere(true);                  // pressed again in the same place
      assert.ok(ok, msg);
      assert.ok(Math.abs(-degFromPos((await arm.bus.feedback(3)).pos) - DOCK_POSE.J3) <= 0.2);   // the elbow counts the other way
    });

    test('the dock pose is inside the safe ranges', () => {
      for (const [k, deg] of Object.entries(DOCK_POSE)) {
        const j = JOINTS.find((x) => x.key === k);
        assert.ok(j.minDeg < deg && deg < j.maxDeg, k);
      }
    });

    test('centre ALL saves nothing if a joint is missing', async () => {
      const { arm, t } = await makeArm([new SimServo(1, { startPos: 2300 }), new SimServo(3, { startPos: 2600 })]);
      const [ok, msg] = await arm.centerAllHere();
      assert.ok(!ok && msg.includes('Nothing saved') && msg.includes('Shoulder'), msg);
      assert.ok(t.servos.every((s) => s.r2(ADDR_OFFSET) === 0));
    });

    test('centre ALL stops at a STOP', async () => {
      const { arm, t } = await makeArm();
      const p = arm.centerAllHere();
      await arm.stopAll();
      const [ok, msg] = await p;
      assert.ok(!ok && msg.includes('STOP'), msg);
      assert.ok(arm.states.every((s) => !s.torque));
    });

    test('gripper: closed, then open', async () => {
      const { arm, t } = await makeArm([new SimServo(4, { startPos: 900 })]);
      const g = t.servos[0];
      let [ok, msg] = await arm.gripperClosedHere();
      assert.ok(ok, msg);
      assert.ok(Math.abs(-degFromPos((await arm.bus.feedback(4)).pos) - GRIPPER_CLOSED_DEG) <= 0.2);  // counts the other way
      assert.equal(g.r2(ADDR_MIN_ANGLE), posFromDeg(-GRIPPER_CLOSED_DEG));   // so closed is the servo's lowest angle
      [ok, msg] = await arm.gripperOpenHere();                   // not opened yet
      assert.ok(!ok && msg.includes('Open it fully'), msg);
      g.raw += (123 / 360) * 4096;                               // opened by hand, about 123° away (the servo counts up)
      [ok, msg] = await arm.gripperOpenHere();
      assert.ok(ok, msg);
      const openDeg = -degFromPos((await arm.bus.feedback(4)).pos);
      assert.ok(Math.abs(openDeg - (GRIPPER_CLOSED_DEG - 123)) <= 0.2);
      assert.equal(g.r2(ADDR_MAX_ANGLE), posFromDeg(-Math.round((openDeg + GRIPPER_OPEN_MARGIN_DEG) * 10) / 10));
      assert.equal(g.mem[ADDR_LOCK], 1);
      assert.ok(!arm.state('J4').torque);
    });

    test('centre here keeps holding if it was holding', async () => {
      const { arm } = await makeArm([new SimServo(2, { startPos: 2300 })]);
      const st = arm.state('J2');
      await arm.hold(st, true);
      assert.ok((await arm.centerHere(st))[0]);
      assert.ok(st.torque);
      await settle(arm, 0.3);
      assert.ok(Math.abs(st.angle) < 0.5);
    });

    test('move to centre, then go to', async () => {
      const { arm } = await makeArm([new SimServo(2, { startPos: 2300 })]);
      const st = arm.state('J2');
      await arm.moveToCenter(st, 90);
      await settle(arm, 0.8);
      assert.ok(Math.abs(st.angle) < 0.5 && st.torque && st.mode === MODE_POSITION, `angle ${st.angle}`);
      await arm.goTo(st, 10);
      await settle(arm, 0.6);
      assert.ok(Math.abs(st.angle - 10) < 0.5, `angle ${st.angle}`);
    });

    test('go to is kept inside the safe range', async () => {
      const { arm } = await makeArm([new SimServo(2)]);
      const st = arm.state('J2');
      await arm.hold(st, true);
      const msg = await arm.goTo(st, 170);
      assert.equal(st.goalDeg, JOINTS[1].maxDeg);
      assert.ok(msg.includes('safe range'));
    });

    test('hold does not jump', async () => {
      const { arm } = await makeArm([new SimServo(3, { startPos: 2600 })]);
      const st = arm.state('J3');
      const before = st.angle;
      await arm.hold(st, true);
      await settle(arm, 0.3);
      assert.ok(Math.abs(st.angle - before) < 0.5);
    });

    test('speed mode stops at the limit', async () => {
      const { arm } = await makeArm([new SimServo(2, { startPos: raw('J2', 100) })]);
      const st = arm.state('J2');
      await arm.setMode(st, MODE_SPEED);
      await arm.hold(st, true);
      await arm.setSpeed(st, 60);
      const events = await settle(arm, 1.5);
      assert.ok(events.some((e) => e.includes('safe limit')), events.join('; '));
      assert.equal(st.speedDps, 0);
      assert.ok(st.angle <= JOINTS[1].maxDeg + 1);
    });

    test('force mode: + pushes towards + angles, and stops before the end of the range', async () => {
      // the simulated servo, like the HD1910M, turns the opposite way to the current's sign
      const { arm } = await makeArm([new SimServo(2, { startPos: raw('J2', 100) })]);
      const st = arm.state('J2');
      await arm.setMode(st, MODE_CURRENT);
      await arm.hold(st, true);
      await arm.setForce(st, 400);
      const events = await settle(arm, 1.5);
      assert.ok(events.some((e) => e.includes('safe limit (+120')), events.join('; '));
      assert.ok(st.angle > 100 && st.angle <= JOINTS[1].maxDeg + 1, `angle ${st.angle}`);
      assert.equal(st.forceMa, 0);
    });

    test('force mode is capped', async () => {
      const { arm } = await makeArm([new SimServo(4)]);
      const st = arm.state('J4');
      await arm.setMode(st, MODE_CURRENT);
      await arm.hold(st, true);
      await arm.setForce(st, 99999);
      assert.ok(st.forceMa <= Math.min(1500, st.protMa));
    });

    test('change ID', async () => {
      const { arm, t } = await makeArm([new SimServo(1)]);
      const [ok, msg] = await arm.changeId(1, 3);
      assert.ok(ok, msg);
      assert.equal(t.servos[0].sid, 3);
      assert.equal(t.servos[0].mem[ADDR_LOCK], 1);
      assert.ok(arm.state('J3').online && !arm.state('J1').online);
    });

    test('change ID refuses a taken ID', async () => {
      const { arm } = await makeArm([new SimServo(1), new SimServo(2)]);
      const [ok, msg] = await arm.changeId(1, 2);
      assert.ok(!ok && msg.includes('already uses'));
    });

    test('duplicate IDs are invisible', async () => {
      const { arm } = await makeArm([new SimServo(1), new SimServo(1)]);
      assert.deepEqual(await arm.scan(5), []);
    });

    test('settings round trip', async () => {
      const { arm, t } = await makeArm([new SimServo(9)]);   // not an arm joint: angles as the servo counts them
      let s = await arm.readSettings(9);
      assert.ok(s.kp === 32 && s.min_angle === -180 && s.max_angle >= 179.9);
      const [ok] = await arm.writeSettings(9, { kp: 40, max_angle: 90, prot_current: 1300 });
      assert.ok(ok);
      s = await arm.readSettings(9);
      assert.ok(s.kp === 40 && s.max_angle === 90 && s.prot_current === 1300, JSON.stringify(s));
      assert.equal(t.servos[0].mem[ADDR_KP_LIVE], 40);      // applied at once, not only after power-off
    });

    test('angle limits of a reversed joint', async () => {
      const { arm, t } = await makeArm([new SimServo(2)]);
      let [ok, msg] = await arm.writeSettings(2, { min_angle: -100, max_angle: 60 });
      assert.ok(ok, msg);
      const s = await arm.readSettings(2);
      assert.ok(s.min_angle === -100 && s.max_angle === 60, JSON.stringify(s));
      assert.equal(t.servos[0].r2(ADDR_MIN_ANGLE), posFromDeg(-60));
      assert.equal(t.servos[0].r2(ADDR_MAX_ANGLE), posFromDeg(100));
      [ok, msg] = await arm.writeSettings(2, { max_angle: -110 });
      assert.ok(!ok && msg.includes('below'), msg);
    });

    async function calibratedGripper(start = 900, travel = 123) {
      const { arm, t } = await makeArm([new SimServo(4, { startPos: start })]);
      assert.ok((await arm.gripperClosedHere())[0]);
      t.servos[0].raw += (travel / 360) * 4096;             // opened by hand (the servo counts up)
      const [ok, msg] = await arm.gripperOpenHere();
      assert.ok(ok, msg);
      return { arm, t };
    }

    test('the gripper range comes from its calibration', async () => {
      let { arm, t } = await makeArm([new SimServo(4)]);
      let st = arm.state('J4');
      assert.deepEqual([st.minDeg, st.maxDeg], [JOINTS[3].minDeg, JOINTS[3].maxDeg]);
      ({ arm, t } = await calibratedGripper());
      st = arm.state('J4');
      assert.ok(st.maxDeg === GRIPPER_CLOSED_DEG && Math.abs(st.minDeg - (GRIPPER_CLOSED_DEG - 123 + 2)) < 0.2, String(st.range));
      await arm.hold(st, true);
      const msg = await arm.goTo(st, -170);
      assert.ok(msg.includes('limited') && st.goalDeg === r1(st.minDeg), msg);
      const arm2 = new Arm(new Bus(t));
      await arm2.connect();
      assert.deepEqual(arm2.state('J4').range, st.range);
    });

    test('save closed clears an old open limit', async () => {
      const { arm, t } = await makeArm([new SimServo(4, { startPos: 900 })]);
      t.servos[0].mem.set(le16(posFromDeg(100)), ADDR_MAX_ANGLE);   // left over, in the way
      assert.ok((await arm.gripperClosedHere())[0]);
      const st = arm.state('J4');
      assert.ok(st.maxDeg === GRIPPER_CLOSED_DEG && st.minDeg === JOINTS[3].minDeg, String(st.range));
    });

    test('angle limits narrow a joint for the console too', async () => {
      const { arm, t } = await makeArm([new SimServo(2, { startPos: raw('J2', 0) })]);
      const st = arm.state('J2');
      let [ok, msg] = await arm.writeSettings(2, { min_angle: -60, max_angle: 30 });
      assert.ok(ok, msg);
      assert.deepEqual([st.minDeg, st.maxDeg], [-60, 30]);
      await arm.hold(st, true);
      assert.ok((await arm.goTo(st, 80)).includes('limited') && st.goalDeg === 30);
      await arm.setMode(st, MODE_SPEED);
      await arm.hold(st, true);
      await arm.setSpeed(st, -60);
      const events = await settle(arm, 1.5);
      assert.ok(events.some((e) => e.includes('safe limit (−60')), JSON.stringify(events));
      assert.ok(st.angle > -62);
      const wall = freeMoveCurrents([0, -55, 0, 0], [0, 0, 0, 0], { strength: 0, ranges: { J2: [-60, 30] } }).J2;
      assert.ok(wall.wall && wall.ma > 0);
      const arm2 = new Arm(new Bus(t));
      await arm2.connect();
      assert.deepEqual(arm2.state('J2').range, [-60, 30]);
      [ok] = await arm.writeSettings(2, { min_angle: -180, max_angle: 179.9 });
      assert.ok(ok && st.range === null && st.minDeg === -120 && st.maxDeg === 120);
    });

    test('set limits from the move tab', async () => {
      const { arm } = await makeArm([new SimServo(2, { startPos: raw('J2', 10) }), new SimServo(4)]);
      const st = arm.state('J2');
      let [ok, msg] = await arm.setLimits(st, -60, 30);
      assert.ok(ok && msg.includes('−60.0..+30.0'), msg);
      assert.deepEqual(st.range, [-60, 30]);
      [ok, msg] = await arm.setLimits(st, 20, 40);           // the shoulder is at +10: outside
      assert.ok(!ok && msg.includes('Move it inside'), msg);
      assert.deepEqual(st.range, [-60, 30]);
      assert.ok(!(await arm.setLimits(st, 30, -60))[0]);
      [ok, msg] = await arm.setLimits(st, -999, 999);        // beyond the safe range: no limits
      assert.ok(ok && msg.includes('no limits') && st.range === null, msg);
      const s = await arm.readSettings(2);
      assert.ok(s.min_angle <= -179.9 && s.max_angle >= 179.9, JSON.stringify(s));
      assert.ok(!(await arm.setLimits(arm.state('J4'), -40, 60))[0]);
    });

    test('apply profile flips a joint and switches it off', async () => {
      const { arm } = await makeArm([new SimServo(1, { startPos: posFromDeg(30) }), new SimServo(2)]);
      const base = arm.state('J1');
      await arm.hold(base, true);
      const a = base.angle;
      const p = defaultProfile();
      p.joints.J1.sign = -base.joint.sign;
      p.dock_pose.J2 = -45;
      const [ok, msg] = await arm.applyProfile(p);
      assert.ok(ok && msg.includes('Base') && msg.includes('Dock angle of the shoulder'), msg);
      assert.ok(Math.abs(base.angle + a) < 0.1 && !base.torque);
      assert.equal(arm.dockPose.J2, -45);
      assert.deepEqual(await arm.applyProfile(p), [true, 'Profile in use: nothing changed.']);
    });

    test('calibrate in the dock uses the profile', async () => {
      const { arm } = await makeArm([1, 2, 3].map((i) => new SimServo(i, { startPos: 2000 + 50 * i })));
      const p = defaultProfile();
      p.dock_pose = { J1: 80, J2: -40, J3: 120 };
      assert.ok((await arm.applyProfile(p))[0]);
      const [ok, msg] = await arm.centerAllHere(true);
      assert.ok(ok && msg.includes('shoulder −40°'), msg);
      for (const [k, deg] of Object.entries(p.dock_pose)) assert.ok(Math.abs(arm.state(k).angle - deg) <= 0.2, k);
    });

    test('profile file round trip puts back the calibration', async () => {
      const { arm, t } = await calibratedGripper();
      const j4 = t.servos[0];
      const goodOff = j4.r2(ADDR_OFFSET), goodRange = arm.state('J4').range;
      const [p, why] = checkProfile(JSON.parse(JSON.stringify(await arm.exportProfile())));
      assert.ok(p && p.servos.J4.offset === goodOff, why);
      assert.ok((await arm.writeSettings(4, { min_angle: -180, max_angle: 179.9, kp: 50 }))[0]);
      j4.mem.set(le16(0), ADDR_OFFSET);
      const changes = await arm.servoChanges(p);
      assert.ok(changes.some((c) => c.includes('Lowest angle')) && changes.some((c) => c.includes('Highest angle')), JSON.stringify(changes));
      assert.ok(!changes.some((c) => c.includes('centre')));
      let [ok, msg] = await arm.restoreServos(p);
      assert.ok(ok, msg);
      assert.deepEqual(arm.state('J4').range, goodRange);
      assert.equal(j4.r2(ADDR_OFFSET), 0);
      assert.equal((await arm.readSettings(4)).kp, 32);
      assert.ok((await arm.servoChanges(p, true)).at(-1).includes('centre'));
      [ok, msg] = await arm.restoreServos(p, true);
      assert.ok(ok && j4.r2(ADDR_OFFSET) === goodOff && j4.mem[ADDR_LOCK] === 1, msg);
      assert.deepEqual(await arm.restoreServos(p, true), [true, 'The servos already hold the values in the file: nothing to write.']);
    });

    test('the shoulder and elbow count the other way', async () => {
      // measured in the dock (2026-12-13): the servos read shoulder +46, elbow -133 where the model has about -50, +130
      const { arm, t } = await makeArm([new SimServo(2, { startPos: posFromDeg(46.1) }), new SimServo(3, { startPos: posFromDeg(-133.3) })]);
      const j2 = arm.state('J2'), j3 = arm.state('J3');
      assert.ok(Math.abs(j2.angle + 46.1) < 0.1 && Math.abs(j3.angle - 133.3) < 0.1);
      await arm.hold(j2, true);
      await arm.goTo(j2, -30);
      await settle(arm, 1.0);
      assert.ok(Math.abs(t.servos[0].present() - posFromDeg(30)) <= 2 && Math.abs(j2.angle + 30) < 0.3, String(j2.angle));
    });

    test('settings validation', async () => {
      const { arm } = await makeArm([new SimServo(2)]);
      assert.ok(!(await arm.writeSettings(2, { kp: 999 }))[0]);
      assert.ok(!(await arm.writeSettings(2, { min_angle: 50, max_angle: 10 }))[0]);
    });

    test('stop all', async () => {
      const { arm } = await makeArm();
      for (const st of arm.states) await arm.hold(st, true);
      await arm.stopAll();
      await arm.poll();
      assert.ok(!arm.states.some((st) => st.torque));
    });

    test('STOP during a slow task: no motor switches on afterwards', async () => {
      const { arm, t } = await makeArm();
      const pending = arm.centerAll();             // queued behind nothing, but STOP comes first
      await arm.stopAll();
      await pending;
      await arm.poll();
      assert.ok(!arm.states.some((st) => st.torque));
      assert.ok(t.servos.every((s) => s.mem[40] === 0));
    });

    test('shutdown restores the factory mode', async () => {
      const { arm, t } = await makeArm([new SimServo(1)]);
      await arm.setMode(arm.state('J1'), MODE_SPEED);
      await arm.shutdown(true);
      assert.equal(t.servos[0].mem[33], 4);
    });

    // free move: J2 straight out in front, J3 straight
    async function freeArm({ scale = 1 } = {}) {
      const servos = [new SimServo(1, { startPos: raw('J1', 20) }), new SimServo(2, { startPos: raw('J2', -90) }),
        new SimServo(3, { startPos: raw('J3', 0) }), new SimServo(4)];
      const x = await makeArm(servos);
      addSimGravity(x.t.servos, { scale });
      return x;
    }

    test('free move carries the arm: it stays where it is', async () => {
      const { arm } = await freeArm();
      const base = arm.state('J1');
      await arm.hold(base, true);
      const msg = await arm.startFreeMove({ strength: 1 });
      assert.ok(arm.freeMoveOn, msg);
      const j2 = arm.state('J2'), j3 = arm.state('J3');
      assert.ok(j2.mode === MODE_CURRENT && j2.torque && j3.mode === MODE_CURRENT && j3.torque);
      assert.ok(!base.torque);                            // the base turns freely
      assert.ok(Math.abs(j2.forceMa - 190) < 10, `J2 ${j2.forceMa} mA`);
      await settle(arm, 0.5);
      assert.ok(Math.abs(j2.angle + 90) < 1 && Math.abs(j3.angle) < 1, `${j2.angle} ${j3.angle}`);
    });

    test('free move: moved by hand, it stays at the new pose', async () => {
      const { arm, t } = await freeArm();
      await arm.startFreeMove();
      t.servos[1].raw = raw('J2', -40);                   // the hand moves the shoulder
      t.servos[2].raw = raw('J3', -70);                   // and the elbow
      await settle(arm, 0.5);
      assert.ok(Math.abs(arm.state('J2').angle + 40) < 1 && Math.abs(arm.state('J3').angle + 70) < 1);
      assert.ok(arm.freeMoveOn);
    });

    test('free move: an arm heavier than the model is caught by the soft wall', async () => {
      const { arm } = await freeArm({ scale: 3 });
      await arm.startFreeMove();
      const events = await settle(arm, 1.5);
      const a = arm.state('J2').angle;
      assert.ok(a < -100 && a > JOINTS[1].minDeg, `J2 ${a}`);
      assert.ok(events.some((e) => e.includes('end of its safe range')), events.join('; '));
    });

    test('free move off: the joints hold where they are', async () => {
      const { arm } = await freeArm();
      await arm.startFreeMove();
      await settle(arm, 0.2);
      await arm.stopFreeMove();
      const j2 = arm.state('J2');
      assert.ok(!arm.freeMoveOn && j2.mode === MODE_POSITION && j2.torque);
      await settle(arm, 0.3);
      assert.ok(Math.abs(j2.angle + 90) < 1);
    });

    test('STOP ends free move and nothing switches back on', async () => {
      const { arm, t } = await freeArm();
      await arm.startFreeMove();
      await arm.stopAll();
      await settle(arm, 0.2);
      assert.ok(!arm.freeMoveOn);
      assert.ok(t.servos.every((s) => s.mem[40] === 0));
    });

    test('STOP while free move is starting: no motor switches on', async () => {
      const { arm, t } = await freeArm();
      const pending = arm.startFreeMove();
      await arm.stopAll();
      await pending;
      await arm.poll();
      assert.ok(!arm.freeMoveOn && t.servos.every((s) => s.mem[40] === 0));
    });

    test('changing a joint in the Move tab ends free move; the other joint holds', async () => {
      const { arm } = await freeArm();
      await arm.startFreeMove();
      await arm.setMode(arm.state('J2'), MODE_SPEED);
      const events = await settle(arm, 0.1);
      assert.ok(!arm.freeMoveOn && events.some((e) => e.startsWith('Free move ended')), events.join('; '));
      const j3 = arm.state('J3');
      assert.ok(j3.mode === MODE_POSITION && j3.torque);
    });

    test('free move needs the shoulder and elbow', async () => {
      const { arm } = await makeArm([new SimServo(2)]);
      const msg = await arm.startFreeMove();
      assert.ok(!arm.freeMoveOn && msg.includes('J3 Elbow'), msg);
    });

    test('recording', async () => {
      const { arm } = await makeArm();
      arm.startRecording();
      await arm.poll();
      await arm.poll();
      const { csv } = arm.stopRecording();
      const lines = csv.trim().split('\n');
      assert.ok(lines[0].startsWith('time_s'));
      assert.equal(lines.length, 1 + 2 * 4);
    });
  });
}
