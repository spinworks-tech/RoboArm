// The cases of software/console/tests/test_arm.py, against the simulated arm.
// Each case runs twice: straight on SimTransport, and through the packet code over a simulated cable.
import assert from 'node:assert/strict';
import { describe, test } from 'node:test';

import { Arm, JOINTS, degFromPos, posFromDeg } from '../js/arm.js';
import { PacketLink, PacketTransport, SimWire } from '../js/feetech.js';
import {
  ADDR_KP_LIVE, ADDR_LOCK, ADDR_OFFSET, Bus, CENTER, Feedback, MODE_CURRENT, MODE_POSITION, MODE_SPEED,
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
      const { arm } = await makeArm([new SimServo(2, { startPos: posFromDeg(100) })]);
      const st = arm.state('J2');
      await arm.setMode(st, MODE_SPEED);
      await arm.hold(st, true);
      await arm.setSpeed(st, 60);
      const events = await settle(arm, 1.5);
      assert.ok(events.some((e) => e.includes('safe limit')), events.join('; '));
      assert.equal(st.speedDps, 0);
      assert.ok(st.angle <= JOINTS[1].maxDeg + 1);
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
      const { arm, t } = await makeArm([new SimServo(2)]);
      let s = await arm.readSettings(2);
      assert.ok(s.kp === 32 && s.min_angle === -180 && s.max_angle >= 179.9);
      const [ok] = await arm.writeSettings(2, { kp: 40, max_angle: 90, prot_current: 1300 });
      assert.ok(ok);
      s = await arm.readSettings(2);
      assert.ok(s.kp === 40 && s.max_angle === 90 && s.prot_current === 1300, JSON.stringify(s));
      assert.equal(t.servos[0].mem[ADDR_KP_LIVE], 40);      // applied at once, not only after power-off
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
