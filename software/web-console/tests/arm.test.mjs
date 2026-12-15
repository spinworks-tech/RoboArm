// The cases of software/console/tests/test_arm.py, against the simulated arm.
// Each case runs twice: straight on SimTransport, and through the packet code over a simulated cable.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { describe, test } from 'node:test';

import {
  GRIP, GRIP_CLOSE_MA_RANGE, GRIP_MEASURE, GRIPPER_ACTIONS, JOG_DPS, gripPastDeg, TEACH, TEACH_FORMAT, TEACH_VERSION, TeachSequence, checkSequence, moveTime, smoothStep, waypointProblems,
  Arm, DOCK_JOINTS, DOCK_POSE, FREE_MOVE, PROFILE_FORMAT, checkProfile, defaultProfile, profileChanges, GRIPPER_CLOSED_DEG, GRIPPER_OPEN_MARGIN_DEG, JOINTS, addSimGravity, degFromPos, freeMoveCurrents, gravityTorques, posFromDeg,
} from '../js/arm.js';
import { PacketLink, PacketTransport, SimWire } from '../js/feetech.js';
import {
  ADDR_GOAL_CURRENT, MA_PER_UNIT, ADDR_KP_LIVE, ADDR_LOCK, ADDR_MAX_ANGLE, ADDR_MIN_ANGLE, ADDR_OFFSET, Bus, CENTER, Feedback, MODE_CURRENT, MODE_POSITION, MODE_SPEED,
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

test('teach: the smooth curve and the time a move takes', () => {
  assert.deepEqual(smoothStep(0), [0, 0]);
  assert.deepEqual(smoothStep(1), [1, 0]);
  assert.deepEqual(smoothStep(0.5), [0.5, 1.875]);
  assert.deepEqual(smoothStep(-1), [0, 0]);
  assert.equal(moveTime({ J1: 0, J2: 0 }, { J1: 60, J2: -10 }, 30), 3.75);   // the fastest joint peaks at 30°/s
  assert.equal(moveTime({ J1: 0 }, { J1: 2 }, 30), TEACH.minMoveS);
  assert.equal(moveTime({ J1: 5 }, { J1: 5 }, 30), 0);
});

const POSE = { J1: 10, J2: -20, J3: 30, J4: 0 };

test('teach: editing a sequence', () => {
  const s = new TeachSequence();
  s.add(POSE);
  s.add({ ...POSE, J1: 20.04 });
  assert.equal(s.add({ ...POSE, J1: 15 }, 0), 1);               // after the first
  assert.deepEqual(s.waypoints.map((w) => w.deg.J1), [10, 15, 20]);
  assert.equal(s.move(2, -1), 1);
  assert.deepEqual(s.waypoints.map((w) => w.deg.J1), [10, 20, 15]);
  assert.equal(s.move(0, -1), 0);                                // the first can't go up
  s.setPause(1, 2.345);
  s.setGripper(1, 'close');
  s.replace(1, { ...POSE, J1: -5 });
  assert.deepEqual(s.waypoints[1], { deg: { ...POSE, J1: -5 }, pause_s: 2.3, gripper: 'close', grab_ma: TEACH.grabMa });
  s.setPause(0, 999);
  assert.equal(s.waypoints[0].pause_s, TEACH.maxPauseS);
  assert.throws(() => s.setGripper(0, 'squeeze'));
  assert.ok(s.usesGripperActions);
  s.remove(1);
  assert.ok(!s.usesGripperActions && s.length === 2);
});

test('teach: sequence file round trip and checks', () => {
  const s = new TeachSequence([], 45);
  s.add(POSE);
  s.add({ ...POSE, J2: 50 });
  s.setGripper(1, 'open');
  s.setPause(0, 1.5);
  const file = JSON.parse(JSON.stringify(s.toFile()));
  const [back, why] = checkSequence(file);
  assert.ok(back, why);
  assert.deepEqual(back.waypoints, s.waypoints);
  assert.equal(back.speedDps, 45);
  assert.equal(checkSequence({ format: 'roboarm-profile' })[0], null);
  assert.ok(checkSequence({ ...file, version: 9 })[1].includes('newer'));
  const bad = (w) => checkSequence({ ...file, waypoints: [w] })[1];
  assert.ok(bad({ deg: { ...POSE, J2: 130 } }).includes('shoulder'));
  assert.ok(bad({ deg: { ...POSE, J3: 'x' } }).includes('elbow'));
  assert.ok(bad({ deg: POSE, pause_s: -1 }).includes('pause'));
  assert.ok(bad({ deg: POSE, gripper: 'squeeze' }).includes('gripper'));
  assert.ok(checkSequence({ ...file, waypoints: undefined })[1].includes('list'));
  const [d] = checkSequence({ format: TEACH_FORMAT, version: 1, waypoints: [{ deg: POSE }], speed_dps: 1000 });
  assert.deepEqual(d.waypoints[0], { deg: POSE, pause_s: 0, gripper: null, grab_ma: TEACH.grabMa });
  assert.equal(d.speedDps, TEACH.maxDps);
});

test('teach: waypoints outside a joint\'s range', () => {
  const wps = [{ deg: POSE }, { deg: { ...POSE, J2: -40 } }];
  assert.deepEqual(waypointProblems(wps, {}), []);
  const probs = waypointProblems(wps, { J2: [-30, 30] });
  assert.equal(probs.length, 1);
  assert.ok(probs[0].startsWith('Waypoint 2: the shoulder'), probs[0]);
});

test('teach: older files still load; each waypoint keeps its grab strength', () => {
  let [s, err] = checkSequence({ format: TEACH_FORMAT, version: 1, waypoints: [{ deg: POSE, gripper: 'close' }] });
  assert.ok(s && !err && s.waypoints[0].grab_ma === TEACH.grabMa, err);
  [s] = checkSequence({ format: TEACH_FORMAT, version: 2, grab_ma: 300, waypoints: [{ deg: POSE, gripper: 'grab' }, { deg: POSE }] });
  assert.deepEqual(s.waypoints.map((w) => w.grab_ma), [300, 300]);
  s.setGrabMa(1, 5000);
  assert.equal(s.waypoints[1].grab_ma, TEACH.grabMaxMa);
  const f = s.toFile();
  assert.ok(f.version === 3 && !('grab_ma' in f) && f.waypoints[1].grab_ma === TEACH.grabMaxMa);
  assert.equal(checkSequence({ ...f, waypoints: [{ deg: POSE, grab_ma: 10 }] })[0].waypoints[0].grab_ma, TEACH.grabMinMa);
  let [bad, why] = checkSequence({ ...f, waypoints: [{ deg: POSE, gripper: 'squeeze' }] });
  assert.ok(bad === null && why.includes('grab'), why);
  [bad, why] = checkSequence({ ...f, waypoints: [{ deg: POSE, grab_ma: 'hard' }] });
  assert.ok(bad === null && why.includes('grab strength'), why);
  const s3 = new TeachSequence();
  s3.add(POSE);
  s3.replace(0, { ...POSE, J1: 5 });
  assert.equal(s3.waypoints[0].grab_ma, TEACH.grabMa);
  s.setOpening(0, -500);                                     // kept inside the model's range
  assert.equal(s.waypoints[0].deg.J4, JOINTS[3].minDeg);
});

test('teach: same numbers and file format as the terminal console', () => {
  const src = readFileSync(new URL('../../console/arm.py', import.meta.url), 'utf8');
  assert.ok(src.includes(`TEACH_FORMAT = "${TEACH_FORMAT}"`));
  for (const [k, v] of Object.entries(TEACH)) {
    const name = `TEACH_${k.replace(/[A-Z]/g, (c) => `_${c}`).toUpperCase()}`;
    const m = new RegExp(`^${name} = ([0-9.]+)`, 'm').exec(src);
    assert.ok(m, `${name} is missing in arm.py`);
    assert.equal(Number(m[1]), v, name);
  }
  assert.ok(src.includes('"speed_dps": self.speed_dps, "waypoints"'));
  assert.ok(src.includes('"gripper": None,\n            "grab_ma": TEACH_GRAB_MA}'));
  const levels = /^GRIP_MEASURE_LEVELS_MA = \(([^)]*)\)/m.exec(src);    // measuring the gripper, as arm.py's
  assert.deepEqual(levels[1].split(',').map(Number).filter((x) => x), GRIP_MEASURE.levelsMa);
  for (const [k, v] of Object.entries(GRIP_MEASURE)) {
    if (k === 'levelsMa') continue;
    const name = `GRIP_MEASURE_${k.replace(/[A-Z0-9]+/g, (c) => `_${c}`).toUpperCase()}`;
    const m = new RegExp(`^${name} = ([0-9.]+)`, 'm').exec(src);
    assert.ok(m, `${name} is missing in arm.py`);
    assert.equal(Number(m[1]), v, name);
  }
  const range = /^GRIP_CLOSE_MA_RANGE = \(([0-9.]+), ([0-9.]+)\)/m.exec(src);
  assert.deepEqual([Number(range[1]), Number(range[2])], GRIP_CLOSE_MA_RANGE);
  for (const [k, v] of Object.entries(GRIP)) {             // the squeeze's touch, as arm.py's GRIP_*
    const name = `GRIP_${k.replace(/[A-Z0-9]+/g, (c) => `_${c}`).toUpperCase()}`;
    const m = new RegExp(`^${name} = ([0-9.]+)`, 'm').exec(src);
    assert.ok(m, `${name} is missing in arm.py`);
    assert.equal(Number(m[1]), v, name);
  }
  assert.ok(src.includes(`TEACH_VERSION = ${TEACH_VERSION} `));
  assert.ok(src.includes(`JOG_DPS = ${JOG_DPS.toFixed(1)} `));
  assert.ok(src.includes(`GRIPPER_ACTIONS = (None, ${GRIPPER_ACTIONS.slice(1).map((a) => `"${a}"`).join(', ')})`));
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

    test('centre ALL in the dock', async () => {
      const starts = { 1: 2300, 2: 1800, 3: 2600, 4: 3000 };
      const { arm, t } = await makeArm(Object.entries(starts).map(([i, p]) => new SimServo(Number(i), { startPos: p })));
      await arm.hold(arm.state('J3'), true);
      let [ok, msg] = await arm.centerAllHere();
      assert.ok(ok, msg);
      for (const [k, deg] of Object.entries(DOCK_POSE)) {
        const st = arm.state(k);
        assert.ok(Math.abs(st.joint.sign * degFromPos((await arm.bus.feedback(st.id)).pos) - deg) <= 0.2, k);
        assert.ok(!st.torque);
      }
      assert.equal(t.servos[3].r2(ADDR_OFFSET), 0);              // the gripper is not changed
      assert.equal((await arm.bus.feedback(4)).pos, 3000);
      [ok, msg] = await arm.centerAllHere();                  // pressed again in the same place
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
      const [ok, msg] = await arm.centerAllHere();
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

    // ---- teach and replay ----
    /** Poll until the replay ends (or secs pass). -> events; calls each(arm) after every reading. */
    async function playOut(arm, secs, each = () => {}) {
      const events = [];
      const end = now() + secs;
      while (arm.playOn && now() < end) {
        events.push(...(await arm.poll()));
        each(arm);
        await sleep(10);
      }
      return events;
    }

    const here = (arm) => arm.poseNow()[0];
    const shift = (pose, d) => Object.fromEntries(Object.entries(pose).map(([k, v]) => [k, v + (d[k] ?? 0)]));

    test('teach: add the present pose; refused outside a joint\'s range', async () => {
      const { arm, t } = await makeArm();
      const [pose, why] = arm.poseNow();
      assert.ok(pose, why);
      assert.deepEqual(Object.keys(pose), ['J1', 'J2', 'J3', 'J4']);
      assert.ok((await arm.setLimits(arm.state('J2'), -30, 30))[0]);
      t.servos[1].raw = raw('J2', 40);                             // moved by hand, past the limit
      await arm.poll();
      const [none, msg] = arm.poseNow();
      assert.ok(none === null && msg.includes('shoulder') && msg.includes('outside'), msg);
      t.servos[1].raw = raw('J2', 30.3);                           // just past the end: taken as the end
      await arm.poll();
      assert.equal(arm.poseNow()[0].J2, 30);
    });

    test('teach: play: all joints start and arrive together, then hold', async () => {
      const { arm } = await makeArm();
      const start = here(arm);
      const seq = new TeachSequence();
      seq.add(shift(start, { J1: 3 }));
      seq.add(shift(start, { J1: 40, J2: -25, J3: 30, J4: -20 }));
      const [ok, msg] = await arm.startPlay(seq.waypoints, { speedDps: 60 });
      assert.ok(ok && msg.startsWith('Going slowly to waypoint 1'), msg);
      assert.ok(arm.states.every((st) => st.torque && st.mode === MODE_POSITION));
      let spread = 0, samples = 0;
      const events = await playOut(arm, 8, (a) => {
        const p = a.play;
        if (p?.phase !== 'move') return;
        const done = p.seg.keys.map((k) => (a.state(k).angle - p.seg.a[k]) / (p.seg.b[k] - p.seg.a[k]));
        if (done.some((x) => x > 0.1 && x < 0.9)) { spread = Math.max(spread, Math.max(...done) - Math.min(...done)); samples += 1; }
      });
      assert.ok(events.some((e) => e.startsWith('Replay finished')), events.join('; '));
      assert.ok(samples > 5 && spread < 0.12, `spread ${spread} over ${samples} readings`);
      const end = seq.waypoints[1].deg;
      for (const st of arm.states) {
        assert.ok(Math.abs(st.angle - end[st.joint.key]) < 1, `${st.label} ${st.angle}`);
        assert.ok(st.torque, st.label);                             // the joints hold
      }
    });

    test('teach: refused when a waypoint is outside a joint\'s range; nothing switches on', async () => {
      const { arm } = await makeArm();
      assert.ok((await arm.setLimits(arm.state('J2'), -30, 30))[0]);
      const [ok, msg] = await arm.startPlay([{ deg: { ...here(arm), J2: 50 }, pause_s: 0, gripper: null }]);
      assert.ok(!ok && msg.includes('Waypoint 1: the shoulder'), msg);
      assert.ok(!arm.playOn && !arm.states.some((st) => st.torque));
    });

    test('teach: refused without all four joints', async () => {
      const { arm } = await makeArm([new SimServo(1), new SimServo(2), new SimServo(3)]);
      const [ok, msg] = await arm.startPlay([{ deg: POSE, pause_s: 0, gripper: null }]);
      assert.ok(!ok && msg.includes('J4 Gripper'), msg);
    });

    test('teach: STOP during a replay: every motor off, and none switches back on', async () => {
      const { arm, t } = await makeArm();
      await arm.startPlay([{ deg: shift(here(arm), { J1: 30 }), pause_s: 0, gripper: null }]);
      await settle(arm, 0.3);
      await arm.stopAll();
      await settle(arm, 0.3);
      assert.ok(!arm.playOn);
      assert.ok(t.servos.every((s) => s.mem[40] === 0));
    });

    test('teach: STOP while a replay is starting: no motor switches on', async () => {
      const { arm, t } = await makeArm();
      const pending = arm.startPlay([{ deg: here(arm), pause_s: 0, gripper: null }]);
      await arm.stopAll();
      const [ok, msg] = await pending;
      await settle(arm, 0.1);
      assert.ok(!ok && msg.includes('STOP'), msg);
      assert.ok(!arm.playOn && t.servos.every((s) => s.mem[40] === 0));
    });

    test('teach: Stop: the joints hold where they are', async () => {
      const { arm } = await makeArm();
      await arm.startPlay([{ deg: shift(here(arm), { J1: 30 }), pause_s: 0, gripper: null }]);
      await settle(arm, 0.6);
      const [ok] = await arm.stopPlay();
      const at = arm.state('J1').angle;
      await settle(arm, 0.4);
      assert.ok(ok && !arm.playOn);
      assert.ok(arm.states.every((st) => st.torque && st.mode === MODE_POSITION));
      assert.ok(Math.abs(arm.state('J1').angle - at) < 1, `${at} -> ${arm.state('J1').angle}`);
    });

    test('teach: a motor switching itself off ends the replay; the others hold', async () => {
      const { arm, t } = await makeArm();
      await arm.startPlay([{ deg: shift(here(arm), { J1: 30 }), pause_s: 0, gripper: null }]);
      await settle(arm, 0.2);
      t.servos[2].mem[40] = 0;                                     // the elbow cuts out
      const events = await settle(arm, 0.2);
      assert.ok(!arm.playOn);
      assert.ok(events.some((e) => e.startsWith('Replay ended: J3 Elbow switched its motor off')), events.join('; '));
      assert.ok(['J1', 'J2', 'J4'].every((k) => arm.state(k).torque));
    });

    test('teach: a lost joint ends the replay; the others hold', async () => {
      const { arm, t } = await makeArm();
      await arm.startPlay([{ deg: shift(here(arm), { J1: 30 }), pause_s: 0, gripper: null }]);
      await settle(arm, 0.2);
      t.servos.splice(3, 1);                                       // the gripper's cable comes off
      const events = await settle(arm, 0.6);
      assert.ok(!arm.playOn);
      assert.ok(events.some((e) => e.startsWith('Replay ended: J4 Gripper lost contact')), events.join('; '));
      assert.ok(['J1', 'J2', 'J3'].every((k) => arm.state(k).torque));
    });

    test('teach: loop goes round again until Stop', async () => {
      const { arm } = await makeArm();
      const start = here(arm);
      const wps = [{ deg: start, pause_s: 0, gripper: null }, { deg: shift(start, { J1: 10 }), pause_s: 0, gripper: null }];
      await arm.startPlay(wps, { speedDps: 60, loop: true });
      const end = now() + 6;
      while (now() < end && !(arm.play?.lap === 2 && arm.play.i === 1)) { await arm.poll(); await sleep(10); }
      assert.ok(arm.playOn && arm.play.lap === 2, arm.playStatus());
      assert.ok(arm.playStatus().includes('round 2'), arm.playStatus());
      await arm.stopPlay();
      assert.ok(!arm.playOn);
    });

    test('teach: gripper actions: it closes at its waypoint and moves only there', async () => {
      const { arm } = await makeArm();
      const start = here(arm);
      const g0 = start.J4;
      const wps = [{ deg: start, pause_s: 0, gripper: null },
        { deg: shift(start, { J1: 20, J4: -40 }), pause_s: 0.2, gripper: 'close' }];
      await arm.startPlay(wps, { speedDps: 60 });
      let moved = 0;
      const events = await playOut(arm, 10, (a) => {
        if (a.play?.phase === 'move') moved = Math.max(moved, Math.abs(a.state('J4').angle - g0));
      });
      assert.ok(events.some((e) => e.startsWith('Replay finished')), events.join('; '));
      assert.ok(moved < 1, `the gripper moved ${moved}° with the arm`);
      assert.ok(Math.abs(arm.state('J4').angle - arm.state('J4').maxDeg) < 2.5, `${arm.state('J4').angle}`);
    });

    const wallAt = (arm, t, deg) => {             // the gripper's simulated servo can't close past deg
      const g = arm.state('J4');
      const at = g.posFor(deg), closed = g.posFor(g.maxDeg);
      t.servos[3].wall = closed < at ? [at, 4095] : [0, at];
    };

    test('teach: a grab holds something, with its waypoint\'s strength', async () => {
      const { arm, t } = await makeArm();
      wallAt(arm, t, 20);
      const start = here(arm);
      await arm.startPlay([{ deg: start, pause_s: 0, gripper: null }, { deg: start, pause_s: 0.3, gripper: 'grab', grab_ma: 400 }], { speedDps: 60 });
      const events = await playOut(arm, 10);
      assert.ok(events.some((e) => e.startsWith('Replay finished')), events.join('; '));
      assert.ok(events.some((e) => e.includes('Waypoint 2: the gripper holds something')), events.join('; '));
      assert.ok(!events.some((e) => e.includes("can't reach")), events.join('; '));
      assert.ok(Math.abs(t.servos[3].r2(ADDR_GOAL_CURRENT) * MA_PER_UNIT - 400) < MA_PER_UNIT);   // it squeezes with the grab current
      assert.ok(Math.abs(arm.state('J4').angle - 20) < 2, `${arm.state('J4').angle}`);
      assert.equal(arm.squeezing, 400);                         // still squeezing at the end
    });

    test('a squeeze stops a little past where it touches a soft object', async () => {
      const { arm, t } = await makeArm();
      wallAt(arm, t, 20);
      t.servos[3].soft = 2;                        // a gummy bear: each step further into it takes 2 mA more
      const [ok, msg] = await arm.squeeze(600);
      assert.ok(ok && msg.includes('touches'), msg);
      const events = await settle(arm, 4);
      const g = arm.state('J4');
      // without the touch, 600 mA pushes it in until 600 mA balances it: (600 - 120) / 2 steps, about 21°
      assert.ok(arm.sq.touch !== null && arm.sq.touch - 20 >= 0 && arm.sq.touch - 20 < 2.5, JSON.stringify(arm.sq));
      assert.ok(g.angle - 20 > 0 && g.angle - 20 <= gripPastDeg(600) + 2.5, `${g.angle}`);
      assert.ok(events.some((e) => e.includes('holds something')), events.join('; '));
      assert.ok(Math.abs(t.servos[3].r2(ADDR_GOAL_CURRENT) * MA_PER_UNIT - 600) < MA_PER_UNIT);
      await arm.setSqueeze(100);                   // gentler: the same touch, less far, less current
      assert.equal(arm.sq.goal, Math.round((arm.sq.touch + gripPastDeg(100)) * 10) / 10);
    });

    const snagAt = (arm, t, loDeg, hiDeg, ma = 60) => {   // the gripper closes stiffly here (a catching rail)
      const g = arm.state('J4');
      const [a, b] = [g.posFor(loDeg), g.posFor(hiDeg)].sort((x, y) => x - y);
      t.servos[3].snag = [a, b, ma];
    };

    test('an empty gripper that catches on the way is not said to hold something', async () => {
      // 2026-12-15, gamepad: it took a moment's catch for a touch and said twice that it held something
      const { arm, t } = await makeArm();
      const g = arm.state('J4');
      await arm.releaseGrip();
      await settle(arm, 3);
      snagAt(arm, t, g.angle + 10, g.angle + 13);   // 150 mA can't pass it, the press's 1000 mA can
      const [ok] = await arm.squeeze(1000);
      assert.ok(ok);
      const events = await settle(arm, 8);
      assert.ok(!events.some((e) => e.includes('holds something')), events.join('; '));
      assert.ok(events.some((e) => e.includes('nothing between the fingers')), events.join('; '));
      assert.ok(Math.abs(g.angle - g.maxDeg) < 2.5, `${g.angle}`);
    });

    test('a squeeze on an object already between the fingers finds it', async () => {
      const { arm, t } = await makeArm();
      wallAt(arm, t, arm.state('J4').angle);        // it can't close at all
      await arm.squeeze(300);
      const events = await settle(arm, 4);
      assert.ok(events.some((e) => e.includes('holds something')), events.join('; '));
    });

    const measureOut = async (arm, secs = 60) => {   // poll until measuring the gripper's closing ends
      const events = [], end = now() + secs;
      while (arm.gmeasOn && now() < end) {
        events.push(...(await arm.poll()));
        await sleep(10);
      }
      return [...events, ...(await settle(arm, 0.3))];
    };
    const stiffRails = (t, ma) => { t.servos[3].snag = [0, 4095, ma]; };   // more to slide, all along

    test('measuring the gripper finds the current that closes it smoothly', async () => {
      const { arm, t } = await makeArm();
      stiffRails(t, 100);                         // friction 220 mA: 150 and 200 get stuck, 250 slides
      const [ok, msg] = await arm.measureGripClose();
      assert.ok(ok && arm.gmeasOn, msg);
      let events = await measureOut(arm);
      assert.ok(events.some((e) => e.includes('gets stuck with 150 mA')), events.join('; '));
      assert.ok(events.some((e) => e.includes('Gripper measured: it closes smoothly with 250 mA')), events.join('; '));
      assert.ok(arm.profile.gripper_close_ma === 250 && arm.profileChanged);
      await settle(arm, 3);
      const g = arm.state('J4');
      assert.ok(g.torque && Math.abs(g.angle - (g.minDeg + GRIP_MEASURE.endDeg)) < 2.5, `${g.angle}`);   // ends open, holding
      assert.equal(arm.touchMa(100), 250);           // a squeeze now closes with it
      t.servos[3].snag = [0, 4095, 60];              // 180 mA: the old gentle 150 would stall
      const [ok2, msg2] = await arm.squeeze(400);
      assert.ok(ok2 && !msg2.includes('Tip'));
      events = await settle(arm, 8);
      assert.ok(events.some((e) => e.includes('nothing between the fingers')), events.join('; '));
      assert.ok(!events.some((e) => e.includes('holds something')), events.join('; '));
    });

    test('measuring the gripper: rails too stiff, and STOP', async () => {
      const levels = GRIP_MEASURE.levelsMa;
      GRIP_MEASURE.levelsMa = [150, 200];
      try {
        const { arm, t } = await makeArm();
        stiffRails(t, 500);
        assert.ok((await arm.measureGripClose())[0]);
        const events = await measureOut(arm);
        assert.ok(events.some((e) => e.includes('too stiff')), events.join('; '));
        assert.ok(arm.profile.gripper_close_ma === null && !arm.profileChanged);
        assert.ok((await arm.measureGripClose())[0]);   // STOP ends it: every motor off, nothing switches back on
        await settle(arm, 0.5);
        await arm.stopAll();
        await settle(arm, 2);
        assert.ok(!arm.gmeasOn && !arm.states.some((s) => s.torque));
      } finally {
        GRIP_MEASURE.levelsMa = levels;
      }
    });

    test('the profile keeps the gripper\'s closing current', async () => {
      const p = defaultProfile();
      assert.equal(p.gripper_close_ma, null);
      const [clean, why] = checkProfile({ ...p, gripper_close_ma: 300 });
      assert.equal(clean?.gripper_close_ma, 300, why);
      assert.ok(profileChanges(p, clean).join('; ').includes('closing current: not measured -> 300 mA'));
      assert.equal(checkProfile({ ...p, gripper_close_ma: 5000 })[0], null);
      assert.equal(checkProfile({ ...p, gripper_close_ma: '300' })[0], null);
      const { gripper_close_ma: _, ...old } = p;    // a profile from before: not measured
      assert.equal(checkProfile(old)[0].gripper_close_ma, null);
      const { arm } = await makeArm();
      assert.ok((await arm.squeeze(300))[1].includes('Tip'));
    });

    test('teach a squeeze live, then let go', async () => {
      const { arm, t } = await makeArm();
      wallAt(arm, t, 25);
      const [ok, msg] = await arm.squeeze(300);
      assert.ok(ok, msg);
      assert.ok(arm.state('J4').torque && arm.squeezeOn);
      const events = await settle(arm, 1.5);
      assert.ok(events.some((e) => e.includes('holds something at +25°')), events.join('; '));
      assert.ok(arm.gripStatus().includes('Holding something'));
      const ma = () => t.servos[3].r2(ADDR_GOAL_CURRENT) * MA_PER_UNIT;
      await arm.setSqueeze(650);                                 // stronger, at once
      assert.ok(Math.abs(ma() - 650) < MA_PER_UNIT);
      await arm.setSqueeze(5000);                                // kept inside the grab range
      assert.ok(Math.abs(ma() - TEACH.grabMaxMa) < MA_PER_UNIT);
      assert.ok((await arm.releaseGrip())[0]);
      assert.ok(!arm.squeezeOn && arm.squeezing === null);
      t.servos[3].wall = null;
      await settle(arm, 3);
      const g = arm.state('J4');
      assert.ok(Math.abs(g.angle - g.minDeg) < 2.5, `${g.angle}`);
    });

    test('a squeeze is refused during a replay, ended by STOP, and not started after one', async () => {
      const { arm } = await makeArm();
      await arm.startPlay([{ deg: shift(here(arm), { J1: 20 }), pause_s: 0, gripper: null }]);
      const [ok, msg] = await arm.squeeze(300);
      assert.ok(!ok && msg.includes('Stop the replay'), msg);
      await arm.stopPlay();
      await arm.hold(arm.state('J4'), false);
      const p = arm.squeeze(300);                                // started, then STOP before it runs
      await arm.stopAll();
      const [ok2] = await p;
      assert.ok(!ok2 && !arm.state('J4').torque && !arm.squeezeOn);
      assert.ok((await arm.squeeze(300))[0]);
      await arm.stopAll();
      assert.ok(!arm.squeezeOn && arm.squeezing === null && !arm.state('J4').torque);
    });

    test('stopping a replay keeps the gripper squeezing', async () => {
      const { arm, t } = await makeArm();
      wallAt(arm, t, 20);
      const start = here(arm);
      await arm.startPlay([{ deg: start, pause_s: 0, gripper: null }, { deg: start, pause_s: 5, gripper: 'grab', grab_ma: 350 },
        { deg: shift(start, { J1: 20 }), pause_s: 0, gripper: null }], { speedDps: 60 });
      const end = now() + 10;
      while (now() < end && !(arm.play?.phase === 'pause' && arm.play.i === 1)) { await arm.poll(); await sleep(10); }
      await arm.stopPlay();
      const g = arm.state('J4');
      assert.ok(g.goalDeg === arm.sq.goal && g.goalDeg > g.angle + 3);   // not "hold where it is": that would let go
      assert.ok(Math.abs(t.servos[3].r2(ADDR_GOAL_CURRENT) * MA_PER_UNIT - 350) < MA_PER_UNIT);
    });

    test('jog: holds everything, then follows its target inside the ranges', async () => {
      const { arm } = await makeArm();
      const [ok, msg] = await arm.startJog();
      assert.ok(ok, msg);
      assert.ok(arm.jogOn && arm.states.every((st) => st.torque && st.mode === MODE_POSITION));
      const start = here(arm);
      arm.setJogTarget({ J1: start.J1 + 15, J2: 500 });          // far past the shoulder's range: clamped
      await settle(arm, 2.5);
      assert.ok(Math.abs(arm.state('J1').angle - (start.J1 + 15)) < 1, `${arm.state('J1').angle}`);
      const j2 = arm.state('J2');
      assert.ok(Math.abs(j2.angle - j2.maxDeg) < 1.5, `${j2.angle}`);
      const [ok2, msg2] = await arm.stopJog();
      assert.ok(ok2 && !arm.jogOn && msg2.includes('hold'));
    });

    test('jog: ends with the joints holding when a motor switches off', async () => {
      const { arm } = await makeArm();
      await arm.startJog();
      await arm.hold(arm.state('J3'), false);
      const events = await settle(arm, 0.3);
      assert.ok(events.some((e) => e.startsWith('Gamepad control ended: J3 Elbow switched its motor off')), events.join('; '));
      assert.ok(!arm.jogOn && arm.state('J1').torque);
    });

    test('jog: another control (the Point tab) names itself in the messages', async () => {
      const { arm } = await makeArm();
      const [ok, msg] = await arm.startJog('Point control');
      assert.ok(ok && msg.startsWith('Point control on'), msg);
      await arm.hold(arm.state('J2'), false);
      const events = await settle(arm, 0.3);
      assert.ok(events.some((e) => e.startsWith('Point control ended: J2 Shoulder switched its motor off')), events.join('; '));
    });

    test('jog: ended by STOP and by a replay; a squeeze takes the gripper; not started after a STOP', async () => {
      const { arm } = await makeArm();
      await arm.startJog();
      arm.setJogTarget({ J4: -20 });
      await arm.squeeze(300);
      assert.ok(!('J4' in arm.jog.target) && arm.squeezeOn);
      arm.setJogTarget({ J4: -30 });                             // the gamepad opens it: the squeeze ends
      assert.ok(!arm.squeezeOn && arm.squeezing === null);
      await arm.startPlay([{ deg: here(arm), pause_s: 0, gripper: null }]);
      assert.ok(!arm.jogOn && arm.playOn);
      await arm.stopPlay();
      await arm.startJog();
      await arm.stopAll();
      assert.ok(!arm.jogOn && !arm.states.some((st) => st.torque));
      const p = arm.startJog();                                  // pressed, then STOP before it runs
      await arm.stopAll();
      const [ok] = await p;
      assert.ok(!ok && !arm.jogOn && !arm.states.some((st) => st.torque));
    });

    test('jog: keeps a squeezing gripper squeezing', async () => {
      const { arm, t } = await makeArm();
      wallAt(arm, t, 20);
      await arm.squeeze(350);
      await settle(arm, 1.2);
      assert.equal(arm.gripHeld, 'held');
      await arm.startJog();
      const g = arm.state('J4');
      assert.ok(g.goalDeg === arm.sq.goal && g.goalDeg > g.angle + 3 && arm.squeezing === 350);
      await arm.stopJog();
      assert.ok(Math.abs(t.servos[3].r2(ADDR_GOAL_CURRENT) * MA_PER_UNIT - 350) < MA_PER_UNIT);
    });

    test('teach: a grab with nothing in the gripper says so', async () => {
      const { arm } = await makeArm();
      const start = here(arm);
      await arm.startPlay([{ deg: start, pause_s: 0, gripper: null }, { deg: start, pause_s: 0, gripper: 'grab' }], { speedDps: 60 });
      const events = await playOut(arm, 10);
      assert.ok(events.some((e) => e.includes('Waypoint 2: the gripper closed without holding anything')), events.join('; '));
    });

    test('teach: a grab from fully open has time to close', async () => {
      const { arm, t } = await makeArm();
      const g = arm.state('J4');
      t.servos[3].raw = g.posFor(g.minDeg);                      // fully open: the longest close
      await settle(arm, 0.2);
      const start = here(arm);
      await arm.startPlay([{ deg: start, pause_s: 0, gripper: null }, { deg: start, pause_s: 0, gripper: 'grab' }], { speedDps: 60 });
      const events = await playOut(arm, 15);
      assert.ok(events.some((e) => e.includes('closed without holding anything')), events.join('; '));
    });

    test('teach: the gripper goes to a set opening', async () => {
      const { arm } = await makeArm();
      const s = new TeachSequence([{ deg: here(arm), pause_s: 0, gripper: 'to' }]);
      s.setOpening(0, -30);
      await arm.startPlay(s.waypoints, { speedDps: 60 });
      const events = await playOut(arm, 10);
      assert.ok(events.some((e) => e.startsWith('Replay finished')), events.join('; '));
      assert.ok(Math.abs(arm.state('J4').angle + 30) < 2.5, `${arm.state('J4').angle}`);
    });

    test('teach: free move ends before a replay starts', async () => {
      const { arm } = await freeArm();
      await arm.startFreeMove();
      const [ok, msg] = await arm.startPlay([{ deg: here(arm), pause_s: 0, gripper: null }]);
      assert.ok(ok, msg);
      assert.ok(!arm.freeMoveOn && arm.playOn);
      assert.ok(arm.states.every((st) => st.mode === MODE_POSITION && st.torque));
      await playOut(arm, 3);
    });

    test('teach: free move started during a replay ends the replay', async () => {
      const { arm } = await freeArm();
      await arm.startPlay([{ deg: shift(here(arm), { J1: 20 }), pause_s: 0, gripper: null }]);
      await arm.startFreeMove();
      const events = await settle(arm, 0.2);
      assert.ok(arm.freeMoveOn && !arm.playOn, events.join('; '));
    });

    test('teach: a joint that cannot keep up stops the replay', async () => {
      const { arm } = await makeArm();
      await arm.setStrength(arm.state('J2'), 10);                 // too weak to turn the gears
      const [ok, msg] = await arm.startPlay([{ deg: shift(here(arm), { J2: 6 }), pause_s: 0, gripper: null }]);
      assert.ok(ok, msg);
      const events = await playOut(arm, 6);
      assert.ok(events.some((e) => e.startsWith('Replay stopped: the shoulder did not reach waypoint 1')), events.join('; '));
      assert.ok(arm.states.every((st) => st.torque));
    });

    test('teach: a joint stopped a little short by its gears carries on', async () => {
      // 2026-12-15: the real shoulder stopped 2° short of waypoint 5 and the replay gave up
      const { arm, t } = await makeArm();
      t.servos[1].dead = 34;                                      // 3°
      const start = here(arm);
      await arm.startPlay([12, 24].map((d) => ({ deg: shift(start, { J2: d }), pause_s: 0, gripper: null })), { speedDps: 60 });
      const events = await playOut(arm, 12);
      assert.ok(events.some((e) => e.includes('shoulder stopped') && e.includes('short of waypoint 1')), events.join('; '));
      assert.ok(events.some((e) => e.startsWith('Replay finished')), events.join('; '));
    });

    test('teach: a joint stopped far short, or pushing hard, still stops the replay', async () => {
      for (const [dead, wall] of [[68, null], [0, 3]]) {          // 6° short; something 3° before the waypoint
        const { arm, t } = await makeArm();
        const s = arm.state('J2'), target = s.angle + 12;
        t.servos[1].dead = dead;
        if (wall) {
          const at = s.posFor(target - wall);
          t.servos[1].wall = s.posFor(target) < at ? [at, 4095] : [0, at];
        }
        await arm.startPlay([{ deg: shift(here(arm), { J2: 12 }), pause_s: 0, gripper: null }], { speedDps: 60 });
        const events = await playOut(arm, 8);
        assert.ok(events.some((e) => e.startsWith('Replay stopped: the shoulder did not reach waypoint 1')), events.join('; '));
        assert.ok(arm.states.every((st) => st.torque));
      }
    });

    test('teach: go to a pose, the gripper included', async () => {
      const { arm } = await makeArm();
      const target = shift(here(arm), { J1: 5, J4: 8 });
      const [ok, msg] = await arm.goToPose(target);
      assert.ok(ok, msg);
      const events = await playOut(arm, 6);
      assert.ok(events.includes("Arrived: the arm holds at the waypoint's pose."), events.join('; '));
      for (const st of arm.states) assert.ok(Math.abs(st.angle - target[st.joint.key]) < 1, st.label);
    });

    test('the shoulder starts with a higher strength limit', async () => {
      const { arm } = await makeArm();
      assert.equal(arm.state('J2').strengthMa, 1300);
      assert.ok(['J1', 'J3', 'J4'].every((k) => arm.state(k).strengthMa === 800));
    });

    test('a joint that cannot reach its target says so once', async () => {
      const { arm } = await makeArm();
      const st = arm.state('J1');
      await arm.hold(st, true);
      await arm.setStrength(st, 100);                            // too weak to turn the gears
      await arm.goTo(st, st.angle + 20);
      const events = await settle(arm, 1.2);
      const said = events.filter((e) => e.startsWith("J1 Base can't reach"));
      assert.ok(said.length === 1 && said[0].includes('100 mA'), events.join('; '));
      assert.ok(st.stuck);
      await arm.setStrength(st, 800);                            // strong enough again: it gets there, and the warning clears
      await settle(arm, 1);
      assert.ok(!st.stuck && Math.abs(st.angle - st.goalDeg) < 1, `${st.angle} vs ${st.goalDeg}`);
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
