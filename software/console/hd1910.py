"""Low-level access to Feetech HD1910M servos (HLS register map) on a TTL bus.

The HD1910M uses Feetech's HLS register layout, not the STS one. Findings from bench tests
(see the FeetechURT2 test bench) are noted next to each register.

Two transports implement the same three calls (ping, read, write):
  - SerialTransport: the real bus, through a Feetech URT-2 USB adapter (scservo_sdk).
  - SimTransport: simulated servos, so the console can be tried and tested without hardware.
"""
from __future__ import annotations

import math
import random
import threading
import time
from dataclasses import dataclass

# ---- HLS memory table --------------------------------------------------------------------
# EEPROM (persistent once the lock at 55 is cleared)
ADDR_FW_MAJOR = 0
ADDR_ID = 5
ADDR_MIN_ANGLE = 9           # 2 bytes, steps. Both limits 0 = multi-turn
ADDR_MAX_ANGLE = 11          # 2 bytes, steps
ADDR_MAX_TEMP = 13           # deg C
ADDR_MAX_VOLT = 14           # 0.1 V
ADDR_MIN_VOLT = 15           # 0.1 V
ADDR_MAX_TORQUE = 16         # 2 bytes, 0.1 % duty; copied to 48 at power-on
ADDR_KP = 21                 # position loop P; copied to 50 at power-on
ADDR_KD = 22                 # position loop D; copied to 51
ADDR_KI = 23                 # position loop I; copied to 52
ADDR_DEADZONE_POS = 26       # steps
ADDR_DEADZONE_NEG = 27       # steps
ADDR_PROT_CURRENT = 28       # 2 bytes, 6.5 mA units; copied to 44 at power-on
ADDR_OFFSET = 31             # 2 bytes, position offset (sign bit: see center_here)
ADDR_MODE = 33               # 0 position, 1 speed, 2 current, 3 PWM; HD1910M ships in undocumented mode 4
ADDR_OVERCURRENT_TIME = 38   # 10 ms units
# RAM
ADDR_TORQUE = 40             # 0 off, 1 on
ADDR_ACC = 41                # 8.7 deg/s^2 units, 0 = maximum
ADDR_GOAL_POS = 42           # 2 bytes, sign-magnitude bit 15
ADDR_GOAL_CURRENT = 44       # current limit in modes 0/1, current setpoint in mode 2, PWM in mode 3
ADDR_GOAL_SPEED = 46         # 2 bytes, sign-magnitude bit 15. 0 = do not move (even in position mode)
ADDR_TORQUE_LIMIT = 48       # 2 bytes, 0.1 %
ADDR_KP_LIVE = 50
ADDR_KD_LIVE = 51
ADDR_KI_LIVE = 52
ADDR_LOCK = 55               # 1 = EEPROM locked (default), 0 = writes are saved
ADDR_FEEDBACK = 56           # 56..70: pos, speed, load, volt, temp, async, status, moving, target, current
FEEDBACK_LEN = 15

BROADCAST_ID = 254
MAX_ID = 253

MODE_POSITION, MODE_SPEED, MODE_CURRENT, MODE_PWM = 0, 1, 2, 3

STEPS_PER_REV = 4096
CENTER = 2048                # the servo's middle position; the arm is upright when every joint is here
MA_PER_UNIT = 6.5
# Force mode: a positive current turns an HD1910M towards NEGATIVE angles (measured on the shoulder
# and felt on the elbow, 2026-12-11; it is the servo's own convention, so the same on every joint).
# arm.py multiplies every current it sends by this, so a + force on screen means towards + angles.
CURRENT_SIGN = -1
STEPS_PER_SPEED_UNIT = 50    # measured: speed 1 ~ 50 steps/s (0.732 rpm, matching the HLS table)
DEG_PER_STEP = 360.0 / STEPS_PER_REV

# Servo status bits (address 65)
STATUS_BITS = {
    0: "supply voltage out of range",
    1: "position sensor problem",
    2: "too hot",
    3: "current too high",
    5: "overloaded",
}


# ---- encoding helpers --------------------------------------------------------------------
def enc_sm(v: int, bit: int = 15) -> int:
    """Sign-magnitude encode: Feetech uses a direction bit, not two's complement."""
    return ((-v) | (1 << bit)) if v < 0 else v


def dec_sm(raw: int, bit: int = 15) -> int:
    return -(raw & ((1 << bit) - 1)) if raw & (1 << bit) else raw


def le16(v: int) -> bytes:
    return bytes([v & 0xFF, (v >> 8) & 0xFF])


def u16(data: bytes, i: int = 0) -> int:
    return data[i] | (data[i + 1] << 8)


def steps_to_deg(steps_from_center: float) -> float:
    return steps_from_center * DEG_PER_STEP


def deg_to_steps(deg: float) -> int:
    return int(round(deg / DEG_PER_STEP))


def speed_units_to_dps(units: float) -> float:
    return units * STEPS_PER_SPEED_UNIT * DEG_PER_STEP


def dps_to_speed_units(dps: float) -> int:
    return int(round(dps / (STEPS_PER_SPEED_UNIT * DEG_PER_STEP)))


def status_problems(status: int) -> list[str]:
    return [text for bit, text in STATUS_BITS.items() if status & (1 << bit)]


@dataclass
class Feedback:
    pos: int            # steps (0..4095 in single-turn mode)
    speed: int          # speed units (~50 steps/s)
    load: float         # % PWM duty, signed
    volt: float         # V
    temp: int           # deg C
    status: int         # error bits
    moving: int         # bit0 moving, bit1 target reached
    current: float      # mA, signed

    @staticmethod
    def parse(d: bytes) -> "Feedback":
        return Feedback(
            pos=dec_sm(u16(d, 0)),
            speed=dec_sm(u16(d, 2)),
            load=dec_sm(u16(d, 4), 10) / 10.0,
            volt=d[6] / 10.0,
            temp=d[7],
            status=d[9],
            moving=d[10],
            current=dec_sm(u16(d, 13)) * MA_PER_UNIT,
        )


# ---- transports --------------------------------------------------------------------------
class SerialTransport:
    """The real bus through scservo_sdk (pip install feetech-servo-sdk)."""

    def __init__(self, port: str, baud: int = 1_000_000):
        from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler

        self._ok = COMM_SUCCESS
        self.port = PortHandler(port)
        if not self.port.openPort():
            raise ConnectionError(f"could not open {port}")
        if not self.port.setBaudRate(baud):
            self.port.closePort()
            raise ConnectionError(f"could not set {baud} baud on {port}")
        self.ph = PacketHandler(0)  # little-endian (HLS/STS/SMS)
        self.name = f"{port} @ {baud} baud"

    def ping(self, sid: int) -> bool:
        _, res, _ = self.ph.ping(self.port, sid)
        return res == self._ok

    def read(self, sid: int, addr: int, n: int) -> bytes | None:
        for _ in range(2):  # one retry: a single corrupted reply is common on a busy bus
            data, res, _ = self.ph.readTxRx(self.port, sid, addr, n)
            if res == self._ok and len(data) >= n:
                return bytes(data[:n])
        return None

    def write(self, sid: int, addr: int, data: bytes) -> bool:
        if sid == BROADCAST_ID:
            self.ph.writeTxOnly(self.port, sid, addr, len(data), list(data))
            return True
        for _ in range(2):
            res, _ = self.ph.writeTxRx(self.port, sid, addr, len(data), list(data))
            if res == self._ok:
                return True
        return False

    def close(self) -> None:
        self.port.closePort()


class SimServo:
    """A crude HD1910M: register memory plus first-order motion, enough to exercise the console.

    ofs_bit / ofs_sense choose how the simulated firmware applies the position offset, so tests can
    check that centering works whichever convention the real servo turns out to use.
    """

    def __init__(self, sid: int, start_pos: int = CENTER, gravity_ma: float = 0.0,
                 ofs_bit: int = 15, ofs_sense: int = 1, mode: int = 4):
        self.mem = bytearray(90)
        self.wall: tuple[int, int] | None = None   # positions it can't leave (something in the way), for tests
        self.soft: float | None = None   # a soft wall (a gummy bear): it gives way this many mA per step pushed into it
        self.dead = 0                    # position mode gives up this many steps short of its goal (gear friction), for tests
        self.snag: tuple[int, int, float] | None = None   # (lo, hi, mA): a stiff stretch (a catching rail), for tests
        self.mem[0], self.mem[1], self.mem[3], self.mem[4] = 3, 46, 10, 31   # firmware / servo version
        self.mem[ADDR_ID] = sid
        self.mem[8] = 1
        self.mem[ADDR_MIN_ANGLE:ADDR_MIN_ANGLE + 2] = le16(0)
        self.mem[ADDR_MAX_ANGLE:ADDR_MAX_ANGLE + 2] = le16(4095)
        self.mem[ADDR_MAX_TEMP] = 80
        self.mem[ADDR_MAX_VOLT] = 100
        self.mem[ADDR_MIN_VOLT] = 40
        self.mem[ADDR_MAX_TORQUE:ADDR_MAX_TORQUE + 2] = le16(1000)
        self.mem[ADDR_KP], self.mem[ADDR_KD], self.mem[ADDR_KI] = 32, 40, 0   # as read from a new HD1910M
        self.mem[ADDR_DEADZONE_POS] = self.mem[ADDR_DEADZONE_NEG] = 1
        self.mem[ADDR_PROT_CURRENT:ADDR_PROT_CURRENT + 2] = le16(500)
        self.mem[ADDR_MODE] = mode
        self.mem[ADDR_OVERCURRENT_TIME] = 200
        self.mem[ADDR_GOAL_CURRENT:ADDR_GOAL_CURRENT + 2] = le16(500)
        self.mem[ADDR_TORQUE_LIMIT:ADDR_TORQUE_LIMIT + 2] = le16(1000)
        self.mem[ADDR_KP_LIVE], self.mem[ADDR_KD_LIVE], self.mem[ADDR_KI_LIVE] = 32, 40, 0
        self.mem[ADDR_LOCK] = 1
        self.ofs_bit, self.ofs_sense = ofs_bit, ofs_sense
        self.raw = float(start_pos)      # encoder angle, steps (mod 4096)
        self.vel = 0.0                   # steps/s
        self.current = 0.0               # mA
        self.temp = 27.0
        self.gravity_ma = gravity_ma
        self.load_ma = None              # () -> mA gravity puts on the joint in force mode (arm.add_sim_gravity)
        self.t = time.monotonic()

    # helpers
    def r2(self, a: int) -> int:
        return u16(self.mem, a)

    @property
    def sid(self) -> int:
        return self.mem[ADDR_ID]

    def offset(self) -> int:
        raw = self.r2(ADDR_OFFSET)
        if self.ofs_bit == 11:
            raw &= 0x0FFF
        return dec_sm(raw, self.ofs_bit) * self.ofs_sense

    def present(self) -> int:
        return int(round(self.raw - self.offset())) % STEPS_PER_REV

    def step(self) -> None:
        now = time.monotonic()
        dt, self.t = min(now - self.t, 0.2), now
        mode, on = self.mem[ADDR_MODE], self.mem[ADDR_TORQUE] == 1
        limit_ma = self.r2(ADDR_GOAL_CURRENT) * MA_PER_UNIT
        friction_ma = 120.0
        if self.snag and self.snag[0] <= self.present() <= self.snag[1]:
            friction_ma += self.snag[2]
        v = 0.0
        stalled = False
        if on and mode in (MODE_POSITION, 4):
            goal = dec_sm(self.r2(ADDR_GOAL_POS))
            vmax = abs(dec_sm(self.r2(ADDR_GOAL_SPEED))) * STEPS_PER_SPEED_UNIT
            err = goal - self.present()
            if self.dead and abs(err) <= self.dead:
                pass
            elif vmax and limit_ma > friction_ma:
                v = max(-vmax, min(vmax, err * 12.0))
                if abs(v * dt) > abs(err):
                    v = err / dt if dt else 0.0
            elif vmax and abs(err) > 2:
                stalled = True           # too weak to move: it pushes with all the current it is allowed
        elif on and mode == MODE_SPEED:
            if limit_ma > friction_ma:
                v = dec_sm(self.r2(ADDR_GOAL_SPEED)) * STEPS_PER_SPEED_UNIT
        elif on and mode == MODE_CURRENT:
            # like the HD1910M: the current turns the joint the opposite way to its sign (CURRENT_SIGN)
            i = CURRENT_SIGN * dec_sm(self.r2(ADDR_GOAL_CURRENT)) * MA_PER_UNIT - (self.load_ma() if self.load_ma else 0.0)
            v = math.copysign(max(0.0, abs(i) - friction_ma) * 3.0, i)
        elif on and mode == MODE_PWM:
            v = dec_sm(self.r2(ADDR_GOAL_CURRENT), 10) / 1000.0 * 3000.0
        self.vel = v
        self.raw = (self.raw + v * dt) % STEPS_PER_REV
        press_ma = 0.0
        if self.wall:
            give = max(0.0, limit_ma - friction_ma) / self.soft if self.soft and on else 0.0   # steps it gives way
            lo = self.wall[0] - give if self.wall[0] > 0 else 0
            hi = self.wall[1] + give if self.wall[1] < STEPS_PER_REV - 1 else self.wall[1]
            p = self.present()
            q = int(round(max(lo, min(hi, p))))
            if q != p:                   # it ran into something: it stops there, pushing as hard as it may
                self.raw = (self.raw + q - p) % STEPS_PER_REV
                self.vel, v, stalled = 0.0, 0.0, on
            if self.soft and on:
                press_ma = friction_ma + self.soft * max(0, self.wall[0] - q, q - self.wall[1])
        hold = self.gravity_ma if on else 0.0
        self.current = (15.0 + (friction_ma + abs(v) * 0.15 if v else 0.0) + hold) if on else 4.0
        if press_ma:
            self.current = max(self.current, min(limit_ma, press_ma))
        if stalled:
            self.current = limit_ma
        self.current += random.gauss(0, 8)
        self.temp += dt * (self.current / 1000.0 * 0.4 - (self.temp - 27.0) * 0.01)
        # feedback registers
        self.mem[56:58] = le16(enc_sm(self.present()))
        self.mem[58:60] = le16(enc_sm(int(round(v / STEPS_PER_SPEED_UNIT))))
        self.mem[60:62] = le16(enc_sm(int(min(1000, abs(self.current) / 2.0)) * (1 if v >= 0 else -1), 10))
        self.mem[62] = int(round(60 - self.current / 200.0 + random.gauss(0, 0.4)))
        self.mem[63] = int(self.temp)
        self.mem[65] = 0
        self.mem[66] = (1 if abs(v) > 1 else 0) | (2 if abs(v) <= 1 else 0)
        self.mem[69:71] = le16(enc_sm(int(round(self.current / MA_PER_UNIT))))

    def read(self, addr: int, n: int) -> bytes:
        self.step()
        return bytes(self.mem[addr:addr + n])

    def write(self, addr: int, data: bytes) -> None:
        self.step()
        self.mem[addr:addr + len(data)] = data


class SimTransport:
    """Simulated bus. Two servos with the same ID make every reply to that ID fail, like the real bus."""

    def __init__(self, servos: list[SimServo] | None = None):
        if servos is None:
            # an arm that was just assembled: IDs set, but not yet centred
            servos = [SimServo(1, start_pos=2210), SimServo(2, start_pos=1990, gravity_ma=90),
                      SimServo(3, start_pos=2120, gravity_ma=60), SimServo(4, start_pos=2048)]
        self.servos = servos
        self.name = "simulated arm (--demo)"
        self._lock = threading.Lock()

    def _find(self, sid: int) -> SimServo | None:
        hits = [s for s in self.servos if s.sid == sid]
        return hits[0] if len(hits) == 1 else None   # 0 or a collision: no clean reply

    def ping(self, sid: int) -> bool:
        return self._find(sid) is not None

    def read(self, sid: int, addr: int, n: int) -> bytes | None:
        s = self._find(sid)
        return s.read(addr, n) if s else None

    def write(self, sid: int, addr: int, data: bytes) -> bool:
        if sid == BROADCAST_ID:
            for s in self.servos:
                s.write(addr, data)
            return True
        s = self._find(sid)
        if not s:
            return False
        s.write(addr, data)
        return True

    def close(self) -> None:
        pass


# ---- bus ----------------------------------------------------------------------------------
class Bus:
    """Thread-safe register access on top of a transport. Every call returns None/False on failure."""

    def __init__(self, transport):
        self.t = transport
        self.lock = threading.RLock()

    @property
    def name(self) -> str:
        return self.t.name

    def ping(self, sid: int) -> bool:
        with self.lock:
            return self.t.ping(sid)

    def read(self, sid: int, addr: int, n: int) -> bytes | None:
        with self.lock:
            return self.t.read(sid, addr, n)

    def r1(self, sid: int, addr: int) -> int | None:
        d = self.read(sid, addr, 1)
        return d[0] if d else None

    def r2(self, sid: int, addr: int) -> int | None:
        d = self.read(sid, addr, 2)
        return u16(d) if d else None

    def write(self, sid: int, addr: int, data: bytes) -> bool:
        with self.lock:
            return self.t.write(sid, addr, data)

    def w1(self, sid: int, addr: int, v: int) -> bool:
        return self.write(sid, addr, bytes([v & 0xFF]))

    def w2(self, sid: int, addr: int, v: int) -> bool:
        return self.write(sid, addr, le16(v))

    def move_block(self, sid: int, acc: int, pos: int, current_units: int, speed_units: int) -> bool:
        """One write from 41: acceleration, goal position, current limit, speed (HLS WritePosEx)."""
        data = bytes([acc]) + le16(enc_sm(pos)) + le16(current_units) + le16(enc_sm(speed_units))
        return self.write(sid, ADDR_ACC, data)

    def feedback(self, sid: int) -> Feedback | None:
        d = self.read(sid, ADDR_FEEDBACK, FEEDBACK_LEN)
        return Feedback.parse(d) if d else None

    def write_eeprom(self, sid: int, writes: list[tuple[int, bytes]]) -> bool:
        """Unlock, write each (addr, data), lock again. Values written while unlocked survive power-off."""
        with self.lock:
            ok = self.w1(sid, ADDR_LOCK, 0)
            for addr, data in writes:
                ok = self.write(sid, addr, data) and ok
            time.sleep(0.02)
            return self.w1(sid, ADDR_LOCK, 1) and ok

    def close(self) -> None:
        with self.lock:
            self.t.close()


def find_urt2_port() -> str | None:
    """The URT-2 uses a WCH CH343 USB-serial chip (USB vendor 1a86)."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return None
    ports = sorted(list_ports.comports(), key=lambda p: p.device)
    for p in ports:
        if p.vid == 0x1A86:
            return p.device
    for p in ports:
        if "ACM" in p.device or "USB" in p.device:
            return p.device
    return None
