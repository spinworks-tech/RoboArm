// Feetech serial protocol (the one scservo_sdk speaks), over Chrome's Web Serial API.
//
// Instruction packet: FF FF id len instr params... checksum   (len = params + 2)
// Status packet:      FF FF id len error params... checksum
// checksum = ~(id + len + instr/error + params) & 0xFF
//
// PacketLink knows nothing about Web Serial: it gets a send() function and is fed the bytes
// that arrive. That lets the tests run it against SimWire, a byte-level simulated cable.

import { BROADCAST_ID, sleep } from './hd1910.js';

export const INST_PING = 0x01;
export const INST_READ = 0x02;
export const INST_WRITE = 0x03;

export const USB_VENDOR_WCH = 0x1a86;      // CH343 / CH340 USB-serial chips (URT-2, Waveshare adapter)
export const DEFAULT_BAUD = 1_000_000;
const MAX_PACKET_LEN = 250;                 // as RXPACKET_MAX_LEN in scservo_sdk

export function checksum(bytes, from, to) {
  let sum = 0;
  for (let i = from; i < to; i++) sum += bytes[i];
  return ~sum & 0xff;
}

export function buildPacket(id, instr, params = []) {
  const p = new Uint8Array(params.length + 6);
  p[0] = 0xff; p[1] = 0xff; p[2] = id; p[3] = params.length + 2; p[4] = instr;
  p.set(params, 5);
  p[p.length - 1] = checksum(p, 2, p.length - 1);
  return p;
}

/**
 * Look for one packet at the start of buf, skipping junk like scservo_sdk's rxPacket does.
 * instruction = true parses messages to the servos (SimWire) instead of their replies.
 * Returns { packet, rest } when a whole packet is there, { rest } when more bytes are needed,
 * or { corrupt: true, rest } when a packet failed its checksum.
 */
export function parsePacket(buf, { instruction = false } = {}) {
  const maxId = instruction ? 0xfe : 0xfd;     // only messages we send may go to 254 (everyone)
  let b = buf;
  for (;;) {
    let i = 0;
    while (i < b.length - 1 && !(b[i] === 0xff && b[i + 1] === 0xff)) i++;
    if (i > 0) b = b.subarray(i);
    if (b.length < 6) return { rest: b };
    if (b[2] > maxId || b[3] > MAX_PACKET_LEN || b[4] > 0x7f || b[3] < 2) {
      b = b.subarray(1);                    // not a real header: drop one byte and look again
      continue;
    }
    const total = b[3] + 4;
    if (b.length < total) return { rest: b };
    const packet = b.slice(0, total);
    const rest = b.subarray(total);
    if (packet[total - 1] !== checksum(packet, 2, total - 1)) return { corrupt: true, rest };
    return { packet, rest };
  }
}

const sameBytes = (a, b) => a.length === b.length && a.every((v, i) => v === b[i]);

/** One request and its reply at a time. The caller (Bus) makes sure calls never overlap. */
export class PacketLink {
  constructor(send, { timeoutMs = 50 } = {}) {
    this.send = send;
    this.timeoutMs = timeoutMs;
    this.buf = new Uint8Array(0);
    this.waiter = null;
  }

  /** Bytes that arrived from the cable. */
  feed(chunk) {
    const b = new Uint8Array(this.buf.length + chunk.length);
    b.set(this.buf); b.set(chunk, this.buf.length);
    this.buf = b;
    this._check();
  }

  _check() {
    const w = this.waiter;
    if (!w) return;
    for (;;) {
      const r = parsePacket(this.buf);
      this.buf = r.rest;
      if (r.corrupt) return this._finish(null);
      if (!r.packet) return;
      if (sameBytes(r.packet, w.tx)) continue;   // our own message echoed back by a half-duplex adapter
      if (r.packet[2] !== w.id) continue;        // a late reply to an earlier request
      return this._finish(r.packet);
    }
  }

  _finish(packet) {
    const w = this.waiter;
    this.waiter = null;
    clearTimeout(w.timer);
    w.resolve(packet);
  }

  /** Send one packet. Resolves to the reply packet, or null on timeout or a bad reply. */
  async transact(id, instr, params, expectReply = true) {
    const tx = buildPacket(id, instr, params);
    this.buf = new Uint8Array(0);                // forget anything left over
    if (!expectReply) {
      await this.send(tx);
      return null;
    }
    const replyLen = instr === INST_READ ? params[1] + 6 : 6;
    // like scservo_sdk: time on the wire, plus room for USB latency (longer in a browser)
    const timeout = this.timeoutMs + ((tx.length + replyLen) * 10 * 1000) / DEFAULT_BAUD;
    const reply = new Promise((resolve) => {
      this.waiter = { id, tx, resolve, timer: setTimeout(() => this._finish(null), timeout) };
    });
    await this.send(tx);
    this._check();
    return reply;
  }
}

/** ping / read / write over a PacketLink, with one retry, like hd1910.SerialTransport. */
export class PacketTransport {
  constructor(link, name) {
    this.link = link;
    this.name = name;
  }

  async ping(sid) {
    return (await this.link.transact(sid, INST_PING, [])) !== null;
  }

  async read(sid, addr, n) {
    for (let i = 0; i < 2; i++) {    // one retry: a single corrupted reply is common on a busy bus
      const p = await this.link.transact(sid, INST_READ, [addr, n]);
      if (p && p[3] - 2 >= n) return p.slice(5, 5 + n);
    }
    return null;
  }

  async write(sid, addr, data) {
    if (sid === BROADCAST_ID) {
      await this.link.transact(sid, INST_WRITE, [addr, ...data], false);
      return true;
    }
    for (let i = 0; i < 2; i++) {
      if (await this.link.transact(sid, INST_WRITE, [addr, ...data])) return true;
    }
    return false;
  }

  async close() {}
}

// ---- Web Serial ------------------------------------------------------------------------------
export const webSerialSupported = () => typeof navigator !== 'undefined' && 'serial' in navigator;

export function describePort(port) {
  const info = port.getInfo?.() ?? {};
  const hex = (v) => v?.toString(16).padStart(4, '0');
  if (info.usbVendorId === undefined) return 'USB board';
  const chip = info.usbVendorId === USB_VENDOR_WCH ? 'WCH USB board' : 'USB board';
  return `${chip} ${hex(info.usbVendorId)}:${hex(info.usbProductId)}`;
}

/** Ask the user to pick the board (needs a click), or reuse one they picked before. */
export async function choosePort({ remembered = true } = {}) {
  if (remembered) {
    const known = await navigator.serial.getPorts();
    if (known.length === 1) return known[0];
  }
  return navigator.serial.requestPort({ filters: [{ usbVendorId: USB_VENDOR_WCH }] });
}

/** The real bus, through the USB adapter, with Web Serial. */
export class WebSerialTransport extends PacketTransport {
  constructor(port, baud = DEFAULT_BAUD) {
    const link = new PacketLink((bytes) => this._send(bytes));
    super(link, `${describePort(port)} @ ${baud} baud`);
    this.port = port;
    this.baud = baud;
    this.closing = false;
    this.onLost = null;          // called once if the board goes away (unplugged, cable)
  }

  static async open(port, baud = DEFAULT_BAUD) {
    const t = new WebSerialTransport(port, baud);
    await port.open({ baudRate: baud, bufferSize: 4096 });
    t.writer = port.writable.getWriter();
    t.readDone = t._readLoop();
    return t;
  }

  async _send(bytes) {
    await this.writer.write(bytes);
  }

  async _readLoop() {
    while (this.port.readable && !this.closing) {
      this.reader = this.port.readable.getReader();
      try {
        for (;;) {
          const { value, done } = await this.reader.read();
          if (done) break;
          if (value) this.link.feed(value);
        }
      } catch (e) {
        // a framing or buffer error keeps the port usable: get a new reader and go on.
        // Anything else (the board was unplugged) ends the loop.
        if (!this.closing && !['BreakError', 'FramingError', 'ParityError', 'BufferOverrunError'].includes(e.name)) {
          this.reader.releaseLock();
          this.reader = null;
          this.onLost?.(e);
          return;
        }
      } finally {
        this.reader?.releaseLock();
        this.reader = null;
      }
    }
  }

  async close() {
    this.closing = true;
    try { await this.reader?.cancel(); } catch { /* already gone */ }
    await this.readDone?.catch(() => {});
    try { this.writer?.releaseLock(); } catch { /* already gone */ }
    try { await this.port.close(); } catch { /* unplugged */ }
  }
}

// ---- simulated cable (tests) -----------------------------------------------------------------
/**
 * Simulated servos at the byte level: receives instruction packets, answers with status packets.
 * Used by the tests to check the packet code end to end. echo = repeat every sent byte, like
 * some half-duplex adapters do.
 */
export class SimWire {
  constructor(servos, { echo = false, latencyMs = 1, corruptNext = 0 } = {}) {
    this.servos = servos;
    this.echo = echo;
    this.latencyMs = latencyMs;
    this.corruptNext = corruptNext;    // corrupt the checksum of this many next replies
    this.link = null;
    this.sent = [];                    // every packet received, for the tests
    this.buf = new Uint8Array(0);
  }

  attach(link) { this.link = link; }

  async send(bytes) {
    this.sent.push(Uint8Array.from(bytes));
    if (this.echo) this._deliver(Uint8Array.from(bytes));
    const b = new Uint8Array(this.buf.length + bytes.length);
    b.set(this.buf); b.set(bytes, this.buf.length);
    this.buf = b;
    for (;;) {
      // instruction packets: same framing as status packets
      const r = parsePacket(this.buf, { instruction: true });
      this.buf = r.rest;
      if (!r.packet) break;
      this._handle(r.packet);
    }
    await sleep(0);
  }

  _deliver(bytes) {
    setTimeout(() => this.link.feed(bytes), this.latencyMs);
  }

  _handle(p) {
    const id = p[2], instr = p[4], params = p.slice(5, p.length - 1);
    const targets = id === BROADCAST_ID ? this.servos : this.servos.filter((s) => s.sid === id);
    if (id !== BROADCAST_ID && targets.length !== 1) {
      // nobody answers, or two servos answer at once and garble each other
      if (targets.length > 1) this._deliver(Uint8Array.from([0xff, 0xff, id, 2, 0, 0x55]));
      return;
    }
    let reply = null;
    if (instr === INST_PING) reply = [];
    else if (instr === INST_READ) reply = Array.from(targets[0].read(params[0], params[1]));
    else if (instr === INST_WRITE) {
      for (const s of targets) s.write(params[0], params.slice(1));
      reply = [];
    }
    if (reply === null || id === BROADCAST_ID) return;
    const out = buildPacket(id, 0, reply);    // status packet: error byte 0 in place of instr
    if (this.corruptNext > 0) {
      this.corruptNext--;
      out[out.length - 1] ^= 0xff;
    }
    this._deliver(out);
  }
}
