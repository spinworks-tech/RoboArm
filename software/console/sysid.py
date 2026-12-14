"""Measure the real arm so the MuJoCo model can be fitted to it (system identification).

Each test moves one joint (the base J1, shoulder J2 or elbow J3) while the others hold, and logs every
reading (angles, speeds, currents of all joints) to a JSON file. software/simulation/mujoco/sysid_fit.py
then fits the model's numbers to the logs. Tests, in the order to run them:

    rate     how many readings a second the bus gives (nothing moves)
    poses    shoulder / elbow: at several poses, the current at which the joint just starts to let the
             arm down (force-mode tries stepping down from what holds it)
             -> torque per amp (kt) and the friction when letting down
    sweep    slow moves at a few constant speeds, back and forth (position mode)
             -> dry and speed-dependent friction (damping)
    steps    short force-mode pushes from standing still
             -> the motor's inertia (armature)

    python sysid.py rate
    python sysid.py poses --joint J2        # shoulder (then --joint J3)
    python sysid.py sweep --joint J1        # J1, J2 and J3
    python sysid.py steps --joint J1        # J1, J2 and J3
    python sysid.py sweep --joint J2 --demo # on the simulated arm, to try the script

Safety (see measure_free_move.py): the arm must start upright-ish (motors off, moved by hand), every
target stays inside each joint's safe range minus a margin, every return to a start angle is checked,
and the arm must stay above the table (pose_problem). On any problem or Ctrl+C each joint holds where
it is, or switches off if it is near the end of its range. Keep a hand close under the arm.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import time

from arm import JOINTS, KT_NM_PER_A, MODE_POSITION, Arm, add_sim_gravity, current_units, gravity_torques
from hd1910 import (ADDR_GOAL_CURRENT, ADDR_MODE, ADDR_TORQUE, CURRENT_SIGN, MA_PER_UNIT, MODE_CURRENT, Bus, dps_to_speed_units,
                    enc_sm, speed_units_to_dps)
from measure_free_move import Abort

LOG_FORMAT = "roboarm-sysid"
LOG_VERSION = 1
LOG_DIR = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", "simulation", "mujoco", "sysid_logs"))
CONFIG_DIR = os.path.join(os.path.expanduser("~"), ".config", "roboarm")
USER_LOG_DIR = os.path.join(CONFIG_DIR, "sysid_logs")     # the console's Measure tab keeps its logs here...
RESULT_PATH = os.path.join(CONFIG_DIR, "sysid.json")      # ...and its result here (the web console reads this file)
RESULT_FORMAT = "roboarm-sysid-result"
RESULT_VERSION = 1
KT_RANGE = (0.05, 3.0)   # a fitted torque per amp outside this is a failed fit [N*m/A]
MIN_CORR = 0.8           # the edges must follow the weight this closely for kt to mean anything
KEYS = [j.key for j in JOINTS]

MARGIN_DEG = 15.0        # every target stays this far inside each joint's safe range
RETURN_TOL_DEG = 2.0     # a return to a start angle must get this close, or the test stops
TRAVEL_DPS = 15.0        # moves between test poses
LINK_MM = 104.0          # upper arm and forearm length (the model's L2 = L3)
MIN_WRIST_MM = 40.0      # the wrist stays this far above the shoulder axis...
MAX_UPPER_DEG = 75.0     # ...the upper arm leans at most this far from upright...
MAX_FORE_DEG = 105.0     # ...and the forearm points at most this far from straight up

# Test poses (shoulder, elbow) in degrees. Shoulder below 0 leans the arm to the front (+x); the forearm
# points at q2 - q3 from upright. A MuJoCo test checks them all against the table and the base.
POSES = {
    # the shoulder only goes down from pose to pose (it hardly lifts from standing still: 2026-12-14), never past
    # -45, the forearm always leaning forwards and the weight clearly pulling forwards (model 34..98 mN*m): at a
    # nearly balanced pose (forearm leaning back) the real arm turned out back-heavy and crept backwards
    # each pose at least 5 deg lower than the last: letting down by a degree or two never leaves it above the next
    "J2": [(-15, 0), (-20, 0), (-25, 0), (-30, 0), (-35, 20), (-40, 20), (-45, 20)],
    # the elbow: shoulder upright, the forearm leaning further out each time (letting down only)
    "J3": [(0, 25), (0, 40), (0, 55), (0, 70), (0, 85), (0, 95)],
}
MIN_POSE_NM = {"J2": 0.03, "J3": 0.015}   # a poses pose: the model's weight torque on the tested joint...
POSES_STEP_MA = {"J2": 13.0, "J3": 6.5}
MIN_LEAN_DEG = 15.0      # ...the forearm leaning at least this far forwards...
DRIFT_DEG = 6.0          # ...and the tested joint stays this close to where it got to at the pose, or the test
                         # stops (it sags ~1 deg each time it switches back to holding between tries)

SWEEP = {                # joint: (lo, hi, the pose of the shoulder and elbow while it sweeps)
    "J1": (-60.0, 60.0, (0.0, 0.0)),
    "J2": (-65.0, 30.0, (None, 0.0)),
    "J3": (20.0, 95.0, (0.0, None)),
}
STEP_START = {"J1": (0.0, 0.0, 0.0), "J2": (0.0, -30.0, 0.0), "J3": (0.0, 0.0, 60.0)}   # J1, J2, J3
SWEEP_DPS = (4.4, 8.8, 17.6, 35.2)   # the servo's speed comes in steps of ~4.4 deg/s
STEP_DELTA_MA = (80.0, 160.0, 240.0)
BAND_MAX_DPS = 20.0      # a band try stops as soon as the joint moves this fast (no hard drops)
STEP_DELTA_J1_MA = (150.0, 250.0, 350.0)   # no weight on the base: it needs more to beat the friction


def pose_problem(q2: float, q3: float) -> str | None:
    """None if the shoulder / elbow pose keeps the arm well above the table and away from the base."""
    if abs(q2) > MAX_UPPER_DEG:
        return f"the upper arm would lean {abs(q2):.0f} deg (at most {MAX_UPPER_DEG:.0f})"
    fore = q2 - q3
    if abs(fore) > MAX_FORE_DEG:
        return f"the forearm would point {abs(fore):.0f} deg from upright (at most {MAX_FORE_DEG:.0f})"
    z = LINK_MM * (math.cos(math.radians(q2)) + math.cos(math.radians(fore)))
    if z < MIN_WRIST_MM:
        return f"the wrist would be {z:.0f} mm above the shoulder axis (at least {MIN_WRIST_MM:.0f})"
    return None


def path_problem(a: tuple[float, float], b: tuple[float, float]) -> str | None:
    n = max(1, int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) / 2))
    for k in range(n + 1):
        u = k / n
        p = pose_problem(a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]))
        if p:
            return p
    return None


class Log:
    """Every reading of a test, and what was commanded, for sysid_fit.py."""

    def __init__(self, test: str, joint: str, demo: bool):
        self.test, self.joint, self.demo = test, joint, demo
        self.t0 = time.monotonic()
        self.rows: list[list] = []
        self.segments: list[dict] = []

    def seg(self, **info) -> int:
        self.segments.append({"seg": len(self.segments), **info})
        return len(self.segments) - 1

    def sample(self, arm: Arm, seg: int, cmd: float | None = None) -> None:
        q, v, i = [], [], []
        for k in KEYS:
            st = arm.state(k)
            ok = st.online and st.fb is not None
            q.append(round(st.angle, 3) if ok else None)
            v.append(round(st.speed_dps_now, 2) if ok else None)
            i.append(round(st.current_now, 1) if ok else None)
        self.rows.append([round(time.monotonic() - self.t0, 4), seg, cmd] + q + v + i)

    def save(self, folder: str, stopped: str | None = None) -> str:
        os.makedirs(folder, exist_ok=True)
        path = os.path.join(folder, f"sysid_{self.test}_{self.joint}_{time.strftime('%Y%m%d_%H%M%S')}.json")
        dur = self.rows[-1][0] - self.rows[0][0] if len(self.rows) > 1 else 0.0
        doc = {
            "format": LOG_FORMAT, "version": LOG_VERSION, "test": self.test, "joint": self.joint,
            "made": time.strftime("%Y-%m-%dT%H:%M:%S"), "demo": self.demo, "stopped": stopped,
            "kt_believed": KT_NM_PER_A, "readings_per_s": round((len(self.rows) - 1) / dur, 1) if dur else None,
            "units": "t s; q deg and v deg/s in the model's direction; i mA, + pushes towards + angles; "
                     "cmd: mA (force), deg/s (sweep) or none",
            "columns": ["t", "seg", "cmd"] + [f"q{n}" for n in range(1, 5)] + [f"v{n}" for n in range(1, 5)]
                       + [f"i{n}" for n in range(1, 5)],
            "segments": self.segments, "rows": self.rows,
        }
        with open(path, "w") as f:
            json.dump(doc, f, separators=(",", ":"))
        return path


class Stopped(Abort):
    """STOP was pressed: every motor is off and nothing may switch one on again."""


class Tester:
    def __init__(self, arm: Arm, log: Log, keys: list[str], idle_s: float = 0.0, say=print, cancel=None):
        self.arm, self.log = arm, log
        self.keys = keys                   # the joints that switch on (each holds or moves)
        self.idle_s = idle_s               # sleep between readings (the simulated bus answers at once)
        self.say = say                     # where the test's lines go (print, or the console's message box)
        self.cancel = cancel               # () -> True: stop now, the joints holding (the console is closing)
        self.stops = arm.stops             # STOP pressed since the start: arm.stops has changed
        self.status = ""                   # one line on what is happening now, for the console
        self.pose = None                   # index of the pose being measured (poses test)

    def alive(self) -> None:
        """Raises if STOP was pressed (Stopped) or the test must end. Called before anything that switches a
        motor on, under arm.lock, so a STOP pressed meanwhile can't be undone."""
        if self.arm.stops != self.stops:
            raise Stopped("STOP was pressed: every motor is off.")
        if self.cancel and self.cancel():
            raise Abort("Measurement cancelled.")

    def st(self, key):
        return self.arm.state(key)

    def check_range(self) -> None:
        for k in self.keys:
            st = self.st(k)
            if st.angle is None or not (st.min_deg + MARGIN_DEG <= st.angle <= st.max_deg - MARGIN_DEG):
                raise Abort(f"{st.label} is at {st.angle:+.1f} deg, outside {st.min_deg + MARGIN_DEG:+.0f}.."
                            f"{st.max_deg - MARGIN_DEG:+.0f} deg (its safe range minus {MARGIN_DEG:.0f} deg).")
        p = pose_problem(self.st("J2").angle, self.st("J3").angle)
        if p:
            raise Abort(f"Unsafe pose: {p}.")

    def read(self, seg: int, cmd: float | None = None) -> None:
        self.alive()
        events = [e for e in self.arm.poll() if "is connected" not in e]
        self.alive()
        if events:
            raise Abort(" ".join(events))
        self.log.sample(self.arm, seg, cmd)
        if self.idle_s:
            time.sleep(self.idle_s)

    def hold_all(self) -> None:
        arm = self.arm
        with arm.lock:
            self.alive()
            for k in self.keys:
                st = self.st(k)
                if st.mode != MODE_POSITION:
                    arm.set_mode(st, MODE_POSITION)
                if not st.torque:
                    arm.hold(st, True)

    def move_to(self, target: dict, dps: float = TRAVEL_DPS, tol: float = RETURN_TOL_DEG, kind: str = "move",
                timeout_extra: float = 3.0) -> int:
        """Position mode: every joint in target goes there at once, the fastest at dps; checks it got there."""
        arm = self.arm
        now = {k: self.st(k).angle for k in KEYS if self.st(k).online}
        for k, deg in target.items():
            st = self.st(k)
            if not (st.min_deg + MARGIN_DEG - 0.5 <= deg <= st.max_deg - MARGIN_DEG + 0.5):
                raise Abort(f"Target {deg:+.1f} deg for {st.label} is outside its safe range minus {MARGIN_DEG:.0f} deg.")
        end = dict(now, **target)
        p = path_problem((now["J2"], now["J3"]), (end["J2"], end["J3"]))
        if p:
            raise Abort(f"Not moving to {target}: on the way {p}.")
        far = max(abs(deg - now[k]) for k, deg in target.items())
        seg = self.log.seg(kind=kind, target=target, dps=dps)
        self.hold_all()
        with arm.lock:
            self.alive()
            for k, deg in target.items():
                st = self.st(k)
                share = abs(deg - now[k]) / far if far else 1.0
                st.move_dps = max(speed_units_to_dps(1), dps * share)   # all arrive together, near enough
                arm.go_to(st, deg)
        limit = time.monotonic() + far / dps + timeout_extra
        while time.monotonic() < limit:
            self.read(seg, dps if kind == "sweep" else None)
            self.check_range()
            if all(abs(self.st(k).angle - deg) <= tol for k, deg in target.items()):
                break
        for k in target:
            self.st(k).move_dps = TRAVEL_DPS
        miss = {k: self.st(k).angle for k, deg in target.items() if abs(self.st(k).angle - deg) > tol}
        if miss:
            raise Abort("Did not get to " + ", ".join(f"{self.st(k).label} {target[k]:+.1f} deg (it is at {a:+.1f})"
                                                      for k, a in miss.items()))
        return seg

    def settle(self, secs: float, seg: int | None = None) -> None:
        seg = self.log.seg(kind="hold") if seg is None else seg
        end = time.monotonic() + secs
        while time.monotonic() < end:
            self.read(seg)

    def force_try(self, key: str, ma: float, secs: float, max_move: float, kind: str, max_dps: float = 1e9,
                  **info) -> tuple[float, float]:
        """From holding: force mode with ma (+ = towards + angles) for secs, or until it has moved max_move
        or turns faster than max_dps.
        Returns (moved deg, mean current the servo reports in the second half)."""
        arm, st = self.arm, self.st(key)
        self.read(self.log.seg(kind="hold"))
        a0 = st.angle
        units = current_units(ma, st.joint.sign)     # the HD1910M turns against the sign: see CURRENT_SIGN
        sent = CURRENT_SIGN * st.joint.sign * units * MA_PER_UNIT   # what really goes, + towards + angles
        seg = self.log.seg(kind=kind, joint=key, ma=round(sent, 1), start=round(a0, 2), **info)
        with arm.lock:                               # as fast as possible: the motor is off in between
            self.alive()
            arm.bus.w1(st.id, ADDR_TORQUE, 0)
            arm.bus.w1(st.id, ADDR_MODE, MODE_CURRENT)
            st.mode = MODE_CURRENT
            arm.bus.w2(st.id, ADDR_GOAL_CURRENT, enc_sm(units))
            st.force_ma = ma                         # the watchdog in poll() stops it before the end of its range
            st.torque = arm.bus.w1(st.id, ADDR_TORQUE, 1)
        cur = []
        t0 = time.monotonic()
        try:
            while time.monotonic() - t0 < secs:
                self.read(seg, sent)
                cur.append(st.current_now)
                if abs(st.angle - a0) > max_move or abs(st.speed_dps_now or 0.0) > max_dps:
                    break
                self.check_range()
        finally:
            with arm.lock:
                arm.bus.w2(st.id, ADDR_GOAL_CURRENT, 0)
                st.force_ma = 0.0
        moved = st.angle - a0
        self.log.segments[seg]["moved"] = round(moved, 2)
        tail = cur[len(cur) // 2:] or cur or [0.0]
        return moved, sum(tail) / len(tail)


# ---- the tests ---------------------------------------------------------------------------
def need_ma(arm: Arm, key: str, weight: float = 1.0) -> float:
    deg = [arm.state(k).angle or 0.0 for k in KEYS]
    return weight * gravity_torques(deg)[KEYS.index(key)] / KT_NM_PER_A * 1000.0


def run_poses(t: Tester, key: str, o) -> None:
    """At each pose: force-mode tries from above what holds it, stepping down until the joint just starts to
    let down (creeps the way the weight pulls). Then on to the next pose, without lifting it back: the real
    shoulder lets down easily but hardly lifts from standing still (2026-12-14), so the poses go downwards.
    The log has, per pose, the lowest current that kept it still and the one at which it crept down."""
    first_pose = max(1, o.from_pose)
    poses = list(enumerate(POSES[key]))[first_pose - 1:]
    poses = poses[: o.max_poses] if o.max_poses else poses
    j = KEYS.index(key)
    step = o.step_ma or POSES_STEP_MA[key]
    for n, (q2, q3) in poses:
        tau = gravity_torques([0.0, q2, q3, 0.0])[j]
        if abs(tau) < MIN_POSE_NM[key] * o.weight or q2 - q3 > -MIN_LEAN_DEG:
            raise Abort(f"pose {q2:+.0f}, {q3:+.0f}: the weight on {t.st(key).label} is too small to be sure "
                        "which way it pulls")
        t.pose = n
        t.status = f"Pose {n + 1} of {len(POSES[key])}: going there"
        t.move_to({"J2": q2, "J3": q3})
        pose_deg = t.st(key).angle                  # where it really got to: drift is measured from here
        seg = t.log.seg(kind="hold")
        t.settle(max(o.settle_s, 0.3), seg)
        need = need_ma(t.arm, key, o.weight)
        s = 1.0 if need >= 0 else -1.0
        held = [r[11 + j] for r in t.log.rows if r[1] == seg and r[11 + j] is not None]
        held = sum(held) / len(held) if held else 0.0
        # three times the model's figure: above where the real shoulder lets down (up to 2.9 x on 2026-12-14: its
        # motor gives a third of the force the model counts on), far below where it lifts (over 600 mA). The
        # current it holds with in position mode varies too much (43..591 mA) to start from
        i = min(o.max_ma, 3 * abs(need) + step)
        t.say(f"pose {n + 1}/{len(POSES[key])}: shoulder {q2:+.0f}, elbow {q3:+.0f}  model: {need:+.0f} mA carries it, "
              f"holding takes {held:+.0f} mA; first try {s * i:+.0f} mA")
        first, lifted, raised = True, False, False
        while i >= -o.max_ma:
            off = t.st(key).angle - pose_deg
            if abs(off) > DRIFT_DEG:
                raise Abort(f"{t.st(key).label} has drifted {off:+.1f} deg from this pose (at most {DRIFT_DEG:.0f}).")
            t.status = (f"Pose {n + 1} of {len(POSES[key])}: the motor holds with {abs(i):.0f} mA"
                        + (" (pushing down)" if i < 0 else "") + ", watching whether the arm sinks")
            moved, servo = t.force_try(key, s * i, o.try_s, o.max_move, "band", max_dps=o.max_dps, pose=n,
                                       q2=q2, q3=q3)
            down = moved * s < -0.5
            t.say(f"   set {s * i:+5.0f} mA  servo {servo:+5.0f} mA  moved {moved:+5.1f} deg  "
                  + ("lets down" if down else "rises" if moved * s > 0.5 else "stays"))
            t.hold_all()
            t.settle(0.15)
            if moved * s > 0.5:
                if not lifted and i > abs(need):
                    lifted = True                     # started too high: once, from the model's figure
                    t.say("   it lifted: starting again from the model's figure")
                    i = abs(need)
                    continue
                t.say("   it crept the other way: the weight doesn't pull the way the model says here. Next pose.")
                break
            if down:
                if first and not raised and i * 1.5 <= o.max_ma:
                    raised = True                     # started too low: once more, higher, at the same pose
                    t.say("   it let down at the first try: once more, starting higher")
                    i *= 1.5
                    continue
                if first:
                    t.say("   it let down at the first try: no edge here")
                break
            first = False
            i -= step


def run_sweep(t: Tester, key: str, o) -> None:
    lo, hi, (p2, p3) = SWEEP[key]
    lo, hi = max(lo, t.st(key).min_deg + MARGIN_DEG), min(hi, t.st(key).max_deg - MARGIN_DEG)
    pose = {"J2": p2 if p2 is not None else lo, "J3": p3 if p3 is not None else lo}
    if key == "J1":
        pose["J1"] = lo
    t.move_to(pose)
    t.settle(o.settle_s)
    for dps in o.speeds:
        units = max(1, dps_to_speed_units(dps))
        real = speed_units_to_dps(units)
        for r in range(o.repeats):
            for target in (hi, lo):
                t.say(f"  {t.st(key).label}: to {target:+.0f} deg at {real:.1f} deg/s")
                t.move_to({key: target}, dps=real, kind="sweep", timeout_extra=4.0)
                t.settle(o.settle_s)


def run_steps(t: Tester, key: str, o) -> None:
    j1, q2, q3 = STEP_START[key]
    start = {"J2": q2, "J3": q3}
    if t.st("J1").online:
        start["J1"] = j1
    t.move_to(start)
    t.settle(o.settle_s)
    deltas = o.deltas or (STEP_DELTA_J1_MA if key == "J1" else STEP_DELTA_MA)
    for d in deltas:
        for s in (1.0, -1.0):
            need = need_ma(t.arm, key, o.weight)
            ma = need + s * d
            moved, servo = t.force_try(key, ma, o.step_s, o.max_step_move, "step", max_dps=o.max_step_dps, delta=s * d)
            t.say(f"  set {ma:+5.0f} mA (weight {need:+.0f}, push {s * d:+.0f})  servo {servo:+5.0f} mA  "
                  f"moved {moved:+5.1f} deg")
            t.move_to(start)
            t.settle(o.settle_s)


def run_rate(arm: Arm, n: int = 100) -> tuple[float, float]:
    st = arm.state("J2")
    t0 = time.monotonic()
    for _ in range(n):
        arm.poll()
    full = n / (time.monotonic() - t0)
    t0 = time.monotonic()
    for _ in range(n):
        arm.bus.feedback(st.id)
    one = n / (time.monotonic() - t0)
    return full, one


TESTS = {"poses": run_poses, "sweep": run_sweep, "steps": run_steps}


def make_demo_arm() -> Arm:
    from hd1910 import SimServo, SimTransport
    t = SimTransport([SimServo(1), SimServo(2), SimServo(3), SimServo(4)])
    add_sim_gravity(t.servos, scale=1.3)
    arm = Arm(Bus(t))
    arm.connect()
    return arm


def start_problem(arm: Arm, key: str, from_pose: int = 1) -> str | None:
    """None if a poses test of joint `key` may start from the pose the arm is in now; otherwise what to do,
    in plain words. The shoulder must not have to lift itself to the first pose: it hardly can."""
    missing = [arm.state(k).label for k in ("J2", "J3") if not arm.state(k).online]
    if missing:
        return f"{' and '.join(missing)} must be connected."
    for k in ("J1", "J2", "J3"):
        st = arm.state(k)
        if st.online and (st.angle is None or not (st.min_deg + MARGIN_DEG <= st.angle <= st.max_deg - MARGIN_DEG)):
            return (f"{st.label} is at {st.angle:+.0f}°, too close to the end of its range. Switch the motors off "
                    "(support the arm first) and stand the arm straight up by hand.")
    q2, q3 = arm.state("J2").angle, arm.state("J3").angle
    if pose_problem(q2, q3):
        return "The arm is too low. Switch the motors off (support the arm first) and stand it straight up by hand."
    first = POSES[key][max(1, from_pose) - 1][0]
    if q2 < first - RETURN_TOL_DEG:
        return (f"The shoulder leans further forward ({q2:+.0f}°) than the first pose ({first:+.0f}°), and it can "
                "hardly lift the arm. Switch the motors off (support the arm first) and stand it straight up by hand.")
    if q2 > 20:
        return "The arm leans backwards. Switch the motors off (support the arm first) and stand it straight up by hand."
    return None


def end_holding(arm: Arm, keys: list[str], say=print) -> None:
    """After a problem: each joint holds where it is if that is inside its safe range, otherwise its motor
    switches off so it doesn't push against anything. Not after STOP: then every motor stays off."""
    arm.poll()
    for k in keys:
        st = arm.state(k)
        try:
            if st.angle is not None and st.min_deg + 5 <= st.angle <= st.max_deg - 5:
                if st.mode != MODE_POSITION:
                    arm.set_mode(st, MODE_POSITION)
                arm.hold(st, True)
                say(f"{st.label}: holding at {st.angle:+.1f}°.")
            else:
                arm.hold(st, False)
                say(f"{st.label}: motor off (at {st.angle:+.1f}°, near the end of its range).")
        except Exception as e:               # noqa: BLE001
            say(f"{st.label}: could not set safely ({e}). Press STOP / switch off the 6 V supply.")


def measure(arm: Arm, test: str, key: str, o, demo: bool = False, say=print, cancel=None, tester=None) -> dict:
    """Runs one test and saves its log. On a problem the joints hold; on STOP every motor stays off.
    -> {"path", "stopped" (why, or None), "stop" (True after STOP), "carry_from" (1-based pose to carry on
    from after a stop part-way, or None)}. tester: a list that gets the Tester, for the console's status line."""
    keys = [k for k in ("J1", "J2", "J3") if arm.state(k).online]
    log = Log(test, key, demo)
    t = Tester(arm, log, keys, idle_s=0.002 if demo else 0.0, say=say, cancel=cancel)
    if tester is not None:
        tester.append(t)
    res = {"path": None, "stopped": None, "stop": False, "carry_from": None}
    try:
        TESTS[test](t, key, o)
    except Stopped as e:
        res.update(stopped=str(e), stop=True)
    except (Abort, KeyboardInterrupt, Exception) as e:      # noqa: BLE001
        res["stopped"] = "Ctrl+C" if isinstance(e, KeyboardInterrupt) else str(e) or type(e).__name__
        end_holding(arm, keys, say)
        if isinstance(e, KeyboardInterrupt):
            raise
    finally:
        if log.rows:
            res["path"] = log.save(o.out, res["stopped"])
    if res["stopped"] and test == "poses" and t.pose is not None and t.pose + 2 <= len(POSES[key]):
        res["carry_from"] = t.pose + 2
    t.status = "Stopped." if res["stopped"] else "Done."
    return res


def run(arm: Arm, test: str, key: str, o, demo: bool = False) -> str | None:
    """Command line: checks, asks, runs one test and saves its log. Returns the log's path."""
    need = ["J2", "J3"] + (["J1"] if key == "J1" else [])
    missing = [arm.state(k).label for k in need if not arm.state(k).online]
    if missing:
        raise SystemExit(f"These must answer: {', '.join(missing)}.")
    why = start_problem(arm, key, o.from_pose) if test == "poses" else None
    if why is None:
        try:
            Tester(arm, Log(test, key, demo), [k for k in ("J1", "J2", "J3") if arm.state(k).online]).check_range()
        except Abort as e:
            why = f"{e} Move the arm upright by hand (motors off) and run again."
    if why:
        raise SystemExit(f"Not starting: {why}")
    if not (o.yes or demo):
        input(f"\n{arm.state(key).label} will move ({test}); the other joints hold. Keep a hand close under the arm, "
              "not touching. Enter to start, Ctrl+C to cancel. ")
    res = measure(arm, test, key, o, demo)
    if res["stopped"]:
        print(f"\nSTOPPED: {res['stopped']}")
        print("Support the arm before relaxing any joint that is holding.")
    if res["path"]:
        print(f"\n{len(load_log(res['path'])['rows'])} readings saved to {res['path']}"
              + (f" (stopped early: {res['stopped']})" if res["stopped"] else ""))
        if res["carry_from"]:
            print(f"To carry on: --from-pose {res['carry_from']}")
    return res["path"]


# ---- the console-side fit of the poses test, and the result file --------------------------
def load_log(path: str) -> dict:
    with open(path) as f:
        doc = json.load(f)
    if doc.get("format") != LOG_FORMAT:
        raise ValueError(f"{os.path.basename(path)}: not a {LOG_FORMAT} log")
    return doc


def pose_edges(docs: list[dict], key: str) -> list[tuple[float, float]]:
    """(the model's weight torque N*m, the current mA below which the joint let the arm down) per pose:
    between the lowest current that kept it still and the highest at which it crept down."""
    j = KEYS.index(key)
    groups: dict = {}
    for n, doc in enumerate(docs):
        if doc.get("test") != "poses" or doc.get("joint") != key:
            continue
        first_row = {}
        for r in doc["rows"]:
            first_row.setdefault(r[1], r)
        for s in doc["segments"]:
            if s.get("kind") == "band" and "moved" in s and s["seg"] in first_row:
                q = [x or 0.0 for x in first_row[s["seg"]][3:7]]
                groups.setdefault((n, s["pose"]), []).append((s["ma"], s["moved"], q))
    out = []
    for tries in groups.values():
        pose = [sum(q[i] for _, _, q in tries) / len(tries) for i in range(4)]
        tau = gravity_torques(pose)[j]
        sg = 1.0 if tau >= 0 else -1.0
        up = [(sg * ma, sg * mv) for ma, mv, _ in tries]     # current towards lifting, movement up
        down = [i for i, mv in up if mv < -0.5]
        above = [i for i, mv in up if abs(mv) <= 0.5 and down and i > max(down)]
        if down and above:
            out.append((tau, sg * (max(down) + min(above)) / 2))
    return out


def fit_poses(docs: list[dict], key: str, kt_ref: float | None = None) -> dict:
    """The poses test's result for one joint. There  kt * current = weight - friction  (letting down), so a
    straight line through the poses gives kt and the friction. verdict:
      ok            kt_nm_per_a, friction_down_nm, rms_nm
      holds_itself  it never let down without being pushed: the gears hold the weight on their own; only a
                    lowest friction (with kt_ref, the friction at each pose)
      unclear       the edges don't follow the weight (kt can't be told)
      too_few       fewer than 3 poses measured"""
    edges = pose_edges(docs, key)
    res = {"verdict": "too_few", "poses": len(edges), "edges": [[round(t, 5), round(i, 1)] for t, i in edges]}
    if len(edges) < 3:
        return res
    tau = [abs(t) for t, _ in edges]
    cur = [i / 1000.0 * (1 if t >= 0 else -1) for t, i in edges]   # A towards lifting
    if all(c <= 0 for c in cur):
        k = kt_ref or KT_NM_PER_A
        fr = [t - k * c for t, c in zip(tau, cur)]
        res.update(verdict="holds_itself", friction_down_min_nm=round(max(tau), 4),
                   friction_down_nm=round(sum(fr) / len(fr), 4), kt_used=k)
        return res
    n = len(tau)
    mt, mc = sum(tau) / n, sum(cur) / n
    sc = sum((c - mc) ** 2 for c in cur)
    st = sum((t - mt) ** 2 for t in tau)
    sct = sum((c - mc) * (t - mt) for c, t in zip(cur, tau))
    corr = sct / math.sqrt(sc * st) if sc > 0 and st > 0 else 0.0
    kt = sct / sc if sc > 0 else 0.0
    fric = mt - kt * mc
    rms = math.sqrt(sum((t - kt * c - fric) ** 2 for t, c in zip(tau, cur)) / n)
    res.update(corr=round(corr, 3))
    if corr < MIN_CORR or not (KT_RANGE[0] < kt < KT_RANGE[1]):
        res["verdict"] = "unclear"
        return res
    res.update(verdict="ok", kt_nm_per_a=round(kt, 4), friction_down_nm=round(fric, 4), rms_nm=round(rms, 5))
    return res


def make_result(docs: list[dict], names: list[str]) -> dict:
    """The result file: per measured joint what fit_poses found (the elbow uses the shoulder's kt, the same motor)."""
    joints = {}
    for key in ("J2", "J3"):
        if any(d.get("test") == "poses" and d.get("joint") == key for d in docs):
            ref = joints.get("J2", {}).get("kt_nm_per_a")
            r = fit_poses(docs, key, ref)
            r.pop("edges", None)
            joints[key] = r
    return {"format": RESULT_FORMAT, "version": RESULT_VERSION, "made": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "kt_believed": KT_NM_PER_A, "joints": joints, "logs": names}


def check_result(doc) -> tuple[dict | None, str]:
    """A result file as the consoles accept it (the web console reads the same format)."""
    if not isinstance(doc, dict) or doc.get("format") != RESULT_FORMAT:
        return None, "This is not a RoboArm measurement result."
    if doc.get("version") != RESULT_VERSION:
        return None, f"Result version {doc.get('version')}: this console reads version {RESULT_VERSION}."
    joints = doc.get("joints")
    if not isinstance(joints, dict) or not joints:
        return None, "The result has no joints."
    for key, r in joints.items():
        if key not in ("J1", "J2", "J3", "J4") or not isinstance(r, dict) or r.get("verdict") not in (
                "ok", "holds_itself", "unclear", "too_few"):
            return None, f"Joint {key!r} in the result is not readable."
        for n in ("kt_nm_per_a", "friction_down_nm", "friction_down_min_nm"):
            if n in r and not (isinstance(r[n], (int, float)) and 0 <= r[n] < 10):
                return None, f"{key} {n} = {r[n]!r} is not a sensible number."
        if r["verdict"] == "ok" and "kt_nm_per_a" not in r:
            return None, f"{key}: the result says ok but has no torque per amp."
    return doc, ""


def result_words(doc: dict) -> list[str]:
    """The result in plain words, one line per joint."""
    names = {j.key: j.name for j in JOINTS}
    out = []
    for key, r in doc["joints"].items():
        name, v = names.get(key, key), r["verdict"]
        if v == "ok":
            out.append(f"{name}: its motor gives about {r['kt_nm_per_a'] / doc['kt_believed'] * 100:.0f} % of the "
                       f"force the console counts on ({r['kt_nm_per_a']:.2f} N·m per amp instead of "
                       f"{doc['kt_believed']:.2f}). Its gears hold back about {r['friction_down_nm']:.3f} N·m when "
                       f"letting the arm down. ({r['poses']} poses)")
        elif v == "holds_itself":
            out.append(f"{name}: its gears hold the arm up on their own, even with the motor doing nothing "
                       f"(they hold back at least {r['friction_down_min_nm']:.3f} N·m). The motor's strength can't "
                       f"be measured this way. ({r['poses']} poses)")
        elif v == "unclear":
            out.append(f"{name}: the readings don't follow the arm's weight, so nothing can be told. Measure again "
                       "with the arm standing on a firm table.")
        else:
            out.append(f"{name}: only {r['poses']} poses measured; at least 3 are needed. Measure again.")
    return out


def write_result(doc: dict, path: str = RESULT_PATH) -> None:
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w") as f:
        json.dump(doc, f, indent=2)
        f.write("\n")


def options(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("test", choices=["rate", *TESTS, "fit"], help="fit: the poses result from logs (no arm needed)")
    ap.add_argument("logs", nargs="*", help="fit: log files (default: every poses log in --out)")
    ap.add_argument("--result", default=None, help="fit: also save the result file here")
    ap.add_argument("--joint", choices=["J1", "J2", "J3"], default="J2")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--demo", action="store_true", help="simulated arm")
    ap.add_argument("--yes", action="store_true", help="don't ask before starting")
    ap.add_argument("--base-ok", action="store_true", help="allow the base (J1) tests: its lead must be long enough")
    ap.add_argument("--out", default=LOG_DIR, help="folder for the logs")
    ap.add_argument("--weight", type=float, default=1.0, help="the arm's weight / the model's, for the start currents")
    ap.add_argument("--settle-s", type=float, default=0.5)
    g = ap.add_argument_group("poses")
    g.add_argument("--max-ma", type=float, default=600.0)
    g.add_argument("--step-ma", type=float, help="mA between tries (shoulder 13, elbow 6.5: its weights are small)")
    g.add_argument("--try-s", type=float, default=0.6)
    g.add_argument("--max-move", type=float, default=2.0, help="a try stops after this many degrees")
    g.add_argument("--max-dps", type=float, default=BAND_MAX_DPS, help="...or at this speed")
    g.add_argument("--max-poses", type=int, default=0, help="only N poses")
    g.add_argument("--from-pose", type=int, default=1, help="start at pose N (to carry on after a stop)")
    g = ap.add_argument_group("sweep")
    g.add_argument("--speeds", type=float, nargs="+", default=list(SWEEP_DPS), help="deg/s")
    g.add_argument("--repeats", type=int, default=2)
    g = ap.add_argument_group("steps")
    g.add_argument("--deltas", type=float, nargs="+", help="mA pushed on top of the weight current")
    g.add_argument("--step-s", type=float, default=1.0)
    g.add_argument("--max-step-move", type=float, default=12.0)
    g.add_argument("--max-step-dps", type=float, default=45.0, help="a push stops at this speed")
    o = ap.parse_args(argv)
    if o.joint == "J1" and not o.base_ok:
        ap.error("the base tests wait for a longer servo lead: the base's lead is too short to twist it "
                 "(2026-12-14). Add --base-ok when it is long enough")
    if o.test == "poses" and o.joint == "J1":
        ap.error("poses is for the shoulder (J2) and elbow (J3): nothing weighs on the base")
    return o


def main(argv=None):
    o = options(argv)
    if o.test == "fit":
        import glob
        paths = o.logs or sorted(glob.glob(os.path.join(o.out, "sysid_poses_*.json")))
        docs = [load_log(p) for p in paths]
        doc = make_result(docs, [os.path.basename(p) for p in paths])
        print("\n".join(result_words(doc)) if doc["joints"] else "No poses logs.")
        if o.result:
            write_result(doc, o.result)
            print(f"saved {o.result}")
        return
    if o.demo:
        arm = make_demo_arm()
    else:
        from hd1910 import SerialTransport
        arm = Arm(Bus(SerialTransport(o.port)))
        arm.connect()
    print("pose: " + "  ".join(f"{s.joint.name} {s.angle:+.1f}" for s in arm.states if s.online))
    if o.test == "rate":
        full, one = run_rate(arm)
        print(f"all joints: {full:.0f} readings a second; one joint alone: {one:.0f} a second")
        return
    run(arm, o.test, o.joint, o, demo=o.demo)


if __name__ == "__main__":
    main()
