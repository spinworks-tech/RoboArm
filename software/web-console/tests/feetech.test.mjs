// Packet code: bytes on the wire, replies, echo, junk, timeouts and bad checksums.
import assert from 'node:assert/strict';
import { test } from 'node:test';

import {
  INST_PING, INST_READ, INST_WRITE, PacketLink, PacketTransport, SimWire, buildPacket, parsePacket,
} from '../js/feetech.js';
import { SimServo } from '../js/hd1910.js';

const hex = (b) => Array.from(b, (x) => x.toString(16).padStart(2, '0')).join(' ');

// Expected bytes produced by scservo_sdk (PacketHandler(0)) for the same calls.
test('packets match scservo_sdk', () => {
  assert.equal(hex(buildPacket(1, INST_PING)), 'ff ff 01 02 01 fb');
  assert.equal(hex(buildPacket(1, INST_READ, [56, 15])), 'ff ff 01 04 02 38 0f b1');
  assert.equal(hex(buildPacket(254, INST_WRITE, [40, 0])), 'ff ff fe 04 03 28 00 d2');
  assert.equal(hex(buildPacket(3, INST_WRITE, [41, 20, 0, 8, 123, 0, 5, 0])), 'ff ff 03 0a 03 29 14 00 08 7b 00 05 00 2a');
});

test('parse skips junk and finds a split packet', () => {
  const reply = buildPacket(2, 0, [1, 2, 3]);
  const junk = Uint8Array.from([0x00, 0xff, 0x13, 0xff]);
  let r = parsePacket(Uint8Array.from([...junk, ...reply.slice(0, 4)]));
  assert.equal(r.packet, undefined);
  r = parsePacket(Uint8Array.from([...r.rest, ...reply.slice(4)]));
  assert.equal(hex(r.packet), hex(reply));
  assert.equal(r.rest.length, 0);
});

test('parse reports a bad checksum', () => {
  const p = buildPacket(2, 0, [9]);
  p[p.length - 1] ^= 1;
  assert.ok(parsePacket(p).corrupt);
});

function setup(servos, opts = {}) {
  const wire = new SimWire(servos, opts);
  const link = new PacketLink((b) => wire.send(b), { timeoutMs: 20 });
  wire.attach(link);
  return { wire, link, t: new PacketTransport(link, 'test') };
}

test('ping, read and write through the simulated cable', async () => {
  const s = new SimServo(1);
  const { t, wire } = setup([s]);
  assert.ok(await t.ping(1));
  assert.ok(!(await t.ping(2)));
  const kp = await t.read(1, 21, 3);
  assert.deepEqual(Array.from(kp), [32, 40, 0]);
  assert.ok(await t.write(1, 50, [44]));
  assert.equal(s.mem[50], 44);
  assert.equal(hex(wire.sent[0]), 'ff ff 01 02 01 fb');
});

test('a half-duplex echo of our own message is ignored', async () => {
  const { t } = setup([new SimServo(1)], { echo: true });
  assert.ok(await t.ping(1));
  assert.deepEqual(Array.from(await t.read(1, 21, 2)), [32, 40]);
});

test('one bad reply is retried', async () => {
  const { t, wire } = setup([new SimServo(1)], { corruptNext: 1 });
  assert.deepEqual(Array.from(await t.read(1, 21, 1)), [32]);
  assert.equal(wire.sent.length, 2);
});

test('broadcast does not wait for a reply', async () => {
  const servos = [new SimServo(1), new SimServo(2)];
  servos.forEach((s) => { s.mem[40] = 1; });
  const { t } = setup(servos);
  const t0 = performance.now();
  assert.ok(await t.write(254, 40, [0]));
  assert.ok(performance.now() - t0 < 15);
  assert.ok(servos.every((s) => s.mem[40] === 0));
});

test('no reply gives up after the time limit', async () => {
  const { t } = setup([]);
  const t0 = performance.now();
  assert.equal(await t.read(5, 0, 4), null);
  const ms = performance.now() - t0;
  assert.ok(ms >= 35 && ms < 200, `${ms} ms`);   // two tries of ~20 ms; timers may fire a little early
});
