// Low-level access to Feetech HD1910M servos (HLS register map) on a TTL bus.
// Port of software/console/hd1910.py: keep the two in step.
//
// Every transport offers the same three async calls (ping, read, write):
//   - SerialTransport (feetech.js): the real bus, through the USB adapter, with Web Serial.
//   - SimTransport (here): simulated servos, for the demo and the tests.

// ---- HLS memory table ---------------------------------------------------------------------
// EEPROM (persistent once the lock at 55 is cleared)
export const ADDR_FW_MAJOR = 0;
export const ADDR_ID = 5;
export const ADDR_MIN_ANGLE = 9;          // 2 bytes, steps. Both limits 0 = multi-turn
export const ADDR_MAX_ANGLE = 11;         // 2 bytes, steps
export const ADDR_MAX_TEMP = 13;          // deg C
export const ADDR_MAX_VOLT = 14;          // 0.1 V
export const ADDR_MIN_VOLT = 15;          // 0.1 V
export const ADDR_MAX_TORQUE = 16;        // 2 bytes, 0.1 % duty; copied to 48 at power-on
export const ADDR_KP = 21;                // position loop P; copied to 50 at power-on
export const ADDR_KD = 22;
export const ADDR_KI = 23;
export const ADDR_DEADZONE_POS = 26;      // steps
export const ADDR_DEADZONE_NEG = 27;
export const ADDR_PROT_CURRENT = 28;      // 2 bytes, 6.5 mA units; copied to 44 at power-on
export const ADDR_OFFSET = 31;            // 2 bytes, position offset (sign bit: see Arm.centerHere)
export const ADDR_MODE = 33;              // 0 position, 1 speed, 2 current, 3 PWM; HD1910M ships in mode 4
export const ADDR_OVERCURRENT_TIME = 38;  // 10 ms units
// RAM
export const ADDR_TORQUE = 40;            // 0 off, 1 on
export const ADDR_ACC = 41;               // 8.7 deg/s^2 units, 0 = maximum
export const ADDR_GOAL_POS = 42;          // 2 bytes, sign-magnitude bit 15
export const ADDR_GOAL_CURRENT = 44;      // current limit in modes 0/1, setpoint in mode 2, PWM in mode 3
export const ADDR_GOAL_SPEED = 46;        // 2 bytes, sign-magnitude bit 15. 0 = do not move
export const ADDR_TORQUE_LIMIT = 48;      // 2 bytes, 0.1 %
export const ADDR_KP_LIVE = 50;
export const ADDR_KD_LIVE = 51;
export const ADDR_KI_LIVE = 52;
export const ADDR_LOCK = 55;              // 1 = EEPROM locked (default), 0 = writes are saved
export const ADDR_FEEDBACK = 56;          // 56..70: pos, speed, load, volt, temp, async, status, moving, target, current
export const FEEDBACK_LEN = 15;

export const BROADCAST_ID = 254;
export const MAX_ID = 253;

export const MODE_POSITION = 0, MODE_SPEED = 1, MODE_CURRENT = 2, MODE_PWM = 3;

export const STEPS_PER_REV = 4096;
export const CENTER = 2048;               // the arm is upright when every joint is here
export const MA_PER_UNIT = 6.5;
// Force mode: a positive current turns an HD1910M towards NEGATIVE angles (measured on the shoulder
// and felt on the elbow, 2026-12-11; it is the servo's own convention, so the same on every joint).
// arm.js multiplies every current it sends by this, so a + force on screen means towards + angles.
export const CURRENT_SIGN = -1;
export const STEPS_PER_SPEED_UNIT = 50;   // measured: speed 1 ~ 50 steps/s
export const DEG_PER_STEP = 360 / STEPS_PER_REV;

// Servo status bits (address 65)
export const STATUS_BITS = {
  0: 'supply voltage out of range',
  1: 'position sensor problem',
  2: 'too hot',
  3: 'current too high',
  5: 'overloaded',
};

// ---- encoding helpers -----------------------------------------------------------------------
/** Sign-magnitude encode: Feetech uses a direction bit, not two's complement. */
export const encSm = (v, bit = 15) => (v < 0 ? ((-v) | (1 << bit)) : v);
export const decSm = (raw, bit = 15) => (raw & (1 << bit) ? -(raw & ((1 << bit) - 1)) : raw);
export const le16 = (v) => [v & 0xff, (v >> 8) & 0xff];
export const u16 = (d, i = 0) => d[i] | (d[i + 1] << 8);
// Python's round() rounds halves to even; the protocol values only need "nearest", but keep
// the same results as the Python console for the shared test cases.
export const roundHalfEven = (x) => {
  const r = Math.round(x);
  return Math.abs(x % 1) === 0.5 && r % 2 !== 0 ? r - 1 : r;
};
export const stepsToDeg = (s) => s * DEG_PER_STEP;
export const degToSteps = (deg) => roundHalfEven(deg / DEG_PER_STEP);
export const speedUnitsToDps = (u) => u * STEPS_PER_SPEED_UNIT * DEG_PER_STEP;
export const dpsToSpeedUnits = (dps) => roundHalfEven(dps / (STEPS_PER_SPEED_UNIT * DEG_PER_STEP));
export const statusProblems = (status) =>
  Object.entries(STATUS_BITS).filter(([bit]) => status & (1 << Number(bit))).map(([, t]) => t);

export const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
export const now = () => performance.now() / 1000;   // seconds, like time.monotonic()

export class Feedback {
  constructor(f) { Object.assign(this, f); }

  static parse(d) {
    return new Feedback({
      pos: decSm(u16(d, 0)),            // steps (0..4095 in single-turn mode)
      speed: decSm(u16(d, 2)),          // speed units (~50 steps/s)
      load: decSm(u16(d, 4), 10) / 10,  // % PWM duty, signed
      volt: d[6] / 10,                  // V
      temp: d[7],                       // deg C
      status: d[9],                     // error bits
      moving: d[10],                    // bit0 moving, bit1 target reached
      current: decSm(u16(d, 13)) * MA_PER_UNIT,  // mA, signed
    });
  }
}

// ---- simulated servos -----------------------------------------------------------------------
function gauss(sd) {
  const u = 1 - Math.random(), v = Math.random();
  return sd * Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
}
const mod = (a, n) => ((a % n) + n) % n;

/**
 * A crude HD1910M: register memory plus first-order motion, enough to exercise the console.
 * ofsBit / ofsSense choose how the simulated firmware applies the position offset, so tests can
 * check that centring works whichever convention the real servo turns out to use.
 */
export class SimServo {
  constructor(sid, { startPos = CENTER, gravityMa = 0, ofsBit = 15, ofsSense = 1, mode = 4 } = {}) {
    const m = this.mem = new Uint8Array(90);
    this.wall = null;            // [lo, hi] positions it can't leave (something in the way), for tests
    this.soft = null;            // a soft wall (a gummy bear): it gives way this many mA per step pushed into it
    this.dead = 0;               // position mode gives up this many steps short of its goal (gear friction), for tests
    this.snag = null;            // [lo, hi, mA]: a stiff stretch (a catching rail), for tests
    m[0] = 3; m[1] = 46; m[3] = 10; m[4] = 31;          // firmware / servo version
    m[ADDR_ID] = sid;
    m[8] = 1;
    m.set(le16(0), ADDR_MIN_ANGLE);
    m.set(le16(4095), ADDR_MAX_ANGLE);
    m[ADDR_MAX_TEMP] = 80;
    m[ADDR_MAX_VOLT] = 100;
    m[ADDR_MIN_VOLT] = 40;
    m.set(le16(1000), ADDR_MAX_TORQUE);
    m[ADDR_KP] = 32; m[ADDR_KD] = 40; m[ADDR_KI] = 0;   // as read from a new HD1910M
    m[ADDR_DEADZONE_POS] = m[ADDR_DEADZONE_NEG] = 1;
    m.set(le16(500), ADDR_PROT_CURRENT);
    m[ADDR_MODE] = mode;
    m[ADDR_OVERCURRENT_TIME] = 200;
    m.set(le16(500), ADDR_GOAL_CURRENT);
    m.set(le16(1000), ADDR_TORQUE_LIMIT);
    m[ADDR_KP_LIVE] = 32; m[ADDR_KD_LIVE] = 40; m[ADDR_KI_LIVE] = 0;
    m[ADDR_LOCK] = 1;
    this.ofsBit = ofsBit; this.ofsSense = ofsSense;
    this.raw = startPos;          // encoder angle, steps (mod 4096)
    this.vel = 0;                 // steps/s
    this.current = 0;             // mA
    this.temp = 27;
    this.gravityMa = gravityMa;
    this.loadMa = null;           // () => mA gravity puts on the joint in force mode (arm.js addSimGravity)
    this.t = now();
  }

  r2(a) { return u16(this.mem, a); }
  get sid() { return this.mem[ADDR_ID]; }

  offset() {
    let raw = this.r2(ADDR_OFFSET);
    if (this.ofsBit === 11) raw &= 0x0fff;
    return decSm(raw, this.ofsBit) * this.ofsSense;
  }

  present() { return mod(Math.round(this.raw - this.offset()), STEPS_PER_REV); }

  step() {
    const t = now();
    const dt = Math.min(t - this.t, 0.2);
    this.t = t;
    const m = this.mem, mode = m[ADDR_MODE], on = m[ADDR_TORQUE] === 1;
    const limitMa = this.r2(ADDR_GOAL_CURRENT) * MA_PER_UNIT;
    let frictionMa = 120;
    if (this.snag && this.snag[0] <= this.present() && this.present() <= this.snag[1]) frictionMa += this.snag[2];
    let v = 0, stalled = false;
    if (on && (mode === MODE_POSITION || mode === 4)) {
      const goal = decSm(this.r2(ADDR_GOAL_POS));
      const vmax = Math.abs(decSm(this.r2(ADDR_GOAL_SPEED))) * STEPS_PER_SPEED_UNIT;
      const err = goal - this.present();
      if (this.dead && Math.abs(err) <= this.dead) {
        v = 0;
      } else if (vmax && limitMa > frictionMa) {
        v = Math.max(-vmax, Math.min(vmax, err * 12));
        if (Math.abs(v * dt) > Math.abs(err)) v = dt ? err / dt : 0;
      } else if (vmax && Math.abs(err) > 2) {
        stalled = true;            // too weak to move: it pushes with all the current it is allowed
      }
    } else if (on && mode === MODE_SPEED) {
      if (limitMa > frictionMa) v = decSm(this.r2(ADDR_GOAL_SPEED)) * STEPS_PER_SPEED_UNIT;
    } else if (on && mode === MODE_CURRENT) {
      // like the HD1910M: the current turns the joint the opposite way to its sign (CURRENT_SIGN)
      const i = CURRENT_SIGN * decSm(this.r2(ADDR_GOAL_CURRENT)) * MA_PER_UNIT - (this.loadMa ? this.loadMa() : 0);
      v = Math.sign(i || 1) * Math.max(0, Math.abs(i) - frictionMa) * 3;
    } else if (on && mode === MODE_PWM) {
      v = decSm(this.r2(ADDR_GOAL_CURRENT), 10) / 1000 * 3000;
    }
    this.vel = v;
    this.raw = mod(this.raw + v * dt, STEPS_PER_REV);
    let pressMa = 0;
    if (this.wall) {
      const give = this.soft && on ? Math.max(0, limitMa - frictionMa) / this.soft : 0;   // steps it gives way
      const lo = this.wall[0] > 0 ? this.wall[0] - give : 0, hi = this.wall[1] < STEPS_PER_REV - 1 ? this.wall[1] + give : this.wall[1];
      const p = this.present(), q = Math.round(Math.max(lo, Math.min(hi, p)));
      if (q !== p) {               // it ran into something: it stops there, pushing as hard as it may
        this.raw = mod(this.raw + q - p, STEPS_PER_REV);
        this.vel = v = 0;
        stalled = on;
      }
      if (this.soft && on) pressMa = frictionMa + this.soft * Math.max(0, this.wall[0] - q, q - this.wall[1]);
    }
    const hold = on ? this.gravityMa : 0;
    this.current = on ? 15 + (v ? frictionMa + Math.abs(v) * 0.15 : 0) + hold : 4;
    if (pressMa) this.current = Math.max(this.current, Math.min(limitMa, pressMa));
    if (stalled) this.current = limitMa;
    this.current += gauss(8);
    this.temp += dt * (this.current / 1000 * 0.4 - (this.temp - 27) * 0.01);
    // feedback registers
    m.set(le16(encSm(this.present())), 56);
    m.set(le16(encSm(Math.round(v / STEPS_PER_SPEED_UNIT))), 58);
    m.set(le16(encSm(Math.trunc(Math.min(1000, Math.abs(this.current) / 2)) * (v >= 0 ? 1 : -1), 10)), 60);
    m[62] = Math.max(0, Math.round(60 - this.current / 200 + gauss(0.4)));
    m[63] = Math.trunc(this.temp);
    m[65] = 0;
    m[66] = (Math.abs(v) > 1 ? 1 : 0) | (Math.abs(v) <= 1 ? 2 : 0);
    m.set(le16(encSm(Math.round(this.current / MA_PER_UNIT))), 69);
  }

  read(addr, n) {
    this.step();
    return this.mem.slice(addr, addr + n);
  }

  write(addr, data) {
    this.step();
    this.mem.set(data, addr);
  }
}

/** Simulated bus. Two servos with the same ID make every reply to that ID fail, like the real bus. */
export class SimTransport {
  constructor(servos = null) {
    // an arm that was just assembled: IDs set, but not yet centred
    this.servos = servos ?? [
      new SimServo(1, { startPos: 2210 }), new SimServo(2, { startPos: 1990, gravityMa: 90 }),
      new SimServo(3, { startPos: 2120, gravityMa: 60 }), new SimServo(4, { startPos: 2048 }),
    ];
    this.name = 'simulated arm (demo)';
  }

  _find(sid) {
    const hits = this.servos.filter((s) => s.sid === sid);
    return hits.length === 1 ? hits[0] : null;   // 0 or a collision: no clean reply
  }

  async ping(sid) { return this._find(sid) !== null; }

  async read(sid, addr, n) {
    const s = this._find(sid);
    return s ? s.read(addr, n) : null;
  }

  async write(sid, addr, data) {
    if (sid === BROADCAST_ID) {
      for (const s of this.servos) s.write(addr, data);
      return true;
    }
    const s = this._find(sid);
    if (!s) return false;
    s.write(addr, data);
    return true;
  }

  async close() {}
}

// ---- bus ------------------------------------------------------------------------------------
/**
 * Register access on top of a transport. Only one message is on the cable at a time: every call
 * waits its turn in a queue. Urgent calls (STOP) jump to the front of the queue.
 * Every call resolves to null/false on failure.
 */
export class Bus {
  constructor(transport) {
    this.t = transport;
    this.queue = [];
    this.busy = false;
  }

  get name() { return this.t.name; }

  /** Run fn (which may make several transport calls) with the cable to itself. */
  exclusive(fn, urgent = false) {
    return new Promise((resolve, reject) => {
      const job = { fn, resolve, reject };
      if (urgent) this.queue.unshift(job); else this.queue.push(job);
      this._pump();
    });
  }

  async _pump() {
    if (this.busy) return;
    this.busy = true;
    while (this.queue.length) {
      const job = this.queue.shift();
      try { job.resolve(await job.fn(this.t)); } catch (e) { job.reject(e); }
    }
    this.busy = false;
  }

  ping(sid) { return this.exclusive((t) => t.ping(sid)); }
  read(sid, addr, n) { return this.exclusive((t) => t.read(sid, addr, n)); }
  write(sid, addr, data, urgent = false) { return this.exclusive((t) => t.write(sid, addr, data), urgent); }

  async r1(sid, addr) {
    const d = await this.read(sid, addr, 1);
    return d ? d[0] : null;
  }

  async r2(sid, addr) {
    const d = await this.read(sid, addr, 2);
    return d ? u16(d) : null;
  }

  w1(sid, addr, v, urgent = false) { return this.write(sid, addr, [v & 0xff], urgent); }
  w2(sid, addr, v) { return this.write(sid, addr, le16(v)); }

  /** One write from 41: acceleration, goal position, current limit, speed (HLS WritePosEx). */
  moveBlock(sid, acc, pos, currentUnits, speedUnits) {
    const data = [acc, ...le16(encSm(pos)), ...le16(currentUnits), ...le16(encSm(speedUnits))];
    return this.write(sid, ADDR_ACC, data);
  }

  async feedback(sid) {
    const d = await this.read(sid, ADDR_FEEDBACK, FEEDBACK_LEN);
    return d ? Feedback.parse(d) : null;
  }

  /** Unlock, write each [addr, data], lock again. Values written while unlocked survive power-off. */
  writeEeprom(sid, writes) {
    return this.exclusive(async (t) => {
      let ok = await t.write(sid, ADDR_LOCK, [0]);
      for (const [addr, data] of writes) ok = (await t.write(sid, addr, data)) && ok;
      await sleep(20);
      return (await t.write(sid, ADDR_LOCK, [1])) && ok;
    });
  }

  close() { return this.exclusive((t) => t.close()); }
}
