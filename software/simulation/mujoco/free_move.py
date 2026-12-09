"""Free move (issue #15): test gravity compensation with a simulated hand.

A pretend hand takes the gripper tip, drags it to a list of points, and lets go at each one.
The motors run the free-move controller the consoles will have:

    ~20 times a second: read the angles -> gravity torque of that pose (from the model)
                        -> current = torque / kt -> force setpoint of J2 and J3

Base (J1) gets no gravity current (its axis is vertical); the gripper (J4) holds its angle.
The arm starts holding a pose with the elbow bent (straight up is a dead point: pulling the tip
cannot bend a straight elbow), then switches straight to the full compensation. A ramp from
zero (--ramp 1) lets a loaded arm sag while the current builds up (36 mm straight out).
In the last 10 degrees before the end of its safe range a joint gets a soft wall: an extra current
pushing back, 50 mA per degree. It stays in force mode (holding the angle instead would need a
mode change, which switches the motor off for an instant), and lets go as soon as the hand pulls
the joint back.

The "real" arm can differ from what the controller believes: heavier links, a different kt,
more gearbox friction. The controller also sees the arm the way the consoles do: 20 readings a
second, a little bus delay, angles in 4096 steps per turn, currents in 6.5 mA steps, a cap.

After each "let go" we measure how far the tip moves in the next seconds:
    stays   < 5 mm      creeps  5..30 mm      drops   > 30 mm

Usage (needs mujoco and numpy; matplotlib for --plot):
    python free_move.py                       the tour with the model's own numbers
    python free_move.py --mass 1.3 --friction 0.05     links 30 % heavier, stiffer gearbox
    python free_move.py --strength 0              no compensation: Relax, for comparison
    python free_move.py --scenario limit      hand pushes the elbow past its safe range
    python free_move.py --sweep               table: mass error x gearbox friction
    python free_move.py --viewer              watch it (the hand is the green ball)
    python free_move.py --plot                angles, currents and hand force in risultati/
"""
from __future__ import annotations

import argparse
import time
from dataclasses import dataclass, field

import mujoco
import numpy as np

from braccio_hd1910_light import CARTELLA, GIUNTI, HD1910, minimum_jerk

XML = CARTELLA / "braccio_hd1910_light.xml"
# Safe ranges used by the consoles (software/console/arm.py JOINTS), degrees
SAFE_DEG = np.array([[-180.0, 180.0], [-120.0, 120.0], [-149.0, 149.0], [-79.8, 71.4]])
MA_PER_UNIT = 6.5             # servo current setpoint step
STEP_RAD = 2 * np.pi / 4096   # servo angle reading step
MOVING_BODIES = ("spalla", "braccio", "avambraccio", "pignone", "dito_dx", "dito_sx")
FINGER_R = 0.005              # finger travel per radian of J4 (pinion pitch radius)

STAYS_MM, DROPS_MM = 5.0, 30.0


@dataclass
class RealArm:
    """How the simulated real arm differs from the model the controller uses."""
    mass: float = 1.0       # real link masses / model masses
    kt: float = 1.0         # real torque per amp / believed (0.65 N*m/A)
    friction: float = 0.02  # dry friction of each gearbox J1..J3 [N*m] (model: 0.02)
    payload: float = 0.010  # kg in the gripper (the controller always assumes 10 g)


@dataclass
class Controller:
    """Free-move settings, as the consoles would run them."""
    rate_hz: float = 20.0       # readings per second
    latency_s: float = 0.010    # reading -> new setpoint in the servo
    strength: float = 1.0       # share of the computed gravity torque (0 = Relax)
    cap_ma: float = 600.0       # current cap in free move
    ramp_s: float = 0.0         # compensation ramps up from 0 over this time when switched on
    friction_ma: float = 0.0    # extra current in the direction of motion (0 = off)
    friction_dps: float = 3.0   # ... only above this speed
    wall_deg: float = 10.0      # soft wall: starts this far inside each end of the safe range
    wall_ma_per_deg: float = 50.0   # ... and pushes back this much harder per degree past its start
    wall_ma_per_dps: float = 5.0    # ... plus this much against each deg/s of speed
    wall_max_ma: float = 300.0      # ... at most
    kt: float = 0.65            # what the controller believes [N*m/A]


@dataclass
class Hand:
    """A hand holding the tip: a spring-damper towards where the hand is, with a force cap."""
    k: float = 300.0     # N/m
    c: float = 6.0       # N*s/m
    f_max: float = 10.0  # N


# ------------------------------------------------------------------ models
def load_model(real: RealArm | None = None):
    m = mujoco.MjModel.from_xml_path(str(XML))
    if real is not None:
        ids = [m.body(n).id for n in MOVING_BODIES]
        m.body_mass[ids] *= real.mass
        m.body_inertia[ids] *= real.mass
        m.body_mass[m.body("carico").id] = max(real.payload, 1e-6)
        for j in GIUNTI[:3]:
            m.dof_frictionloss[m.jnt_dofadr[m.joint(j).id]] = real.friction
    return m


def joint_index(m):
    qa = np.array([m.jnt_qposadr[m.joint(j).id] for j in GIUNTI])
    va = np.array([m.jnt_dofadr[m.joint(j).id] for j in GIUNTI])
    fingers = (m.jnt_qposadr[m.joint("dito_dx").id], m.jnt_qposadr[m.joint("dito_sx").id])
    return qa, va, fingers


def set_pose(m, d, q):
    qa, _, (dx, sx) = joint_index(m)
    d.qpos[qa] = q
    d.qpos[dx], d.qpos[sx] = FINGER_R * q[3], -FINGER_R * q[3]


class Gravity:
    """Torque gravity puts on J1..J4 in pose q, from the model the controller believes.
    MuJoCo's qfrc_bias at zero speed; the consoles will use a short formula checked against it."""

    def __init__(self, model):
        self.m, self.d = model, mujoco.MjData(model)
        self.va = joint_index(model)[1]

    def __call__(self, q):
        set_pose(self.m, self.d, q)
        self.d.qvel[:] = 0
        mujoco.mj_forward(self.m, self.d)
        return self.d.qfrc_bias[self.va].copy()


def tip(m, d):
    return d.site_xpos[m.site("tcp").id].copy()


def tip_of_pose(q):
    m = load_model()
    d = mujoco.MjData(m)
    set_pose(m, d, np.asarray(q, float))
    mujoco.mj_forward(m, d)
    return tip(m, d), d.ncon


# ------------------------------------------------------------------ the bench
@dataclass
class Command:
    hold: np.ndarray      # bool per joint: True = hold the angle, False = force setpoint
    hold_q: np.ndarray    # angle to hold [rad]
    current: np.ndarray   # force setpoint [A]


class Bench:
    def __init__(self, real=RealArm(), ctl=Controller(), hand=Hand(), q0=None):
        self.real, self.ctl, self.hand = real, ctl, hand
        self.m = load_model(real)
        self.d = mujoco.MjData(self.m)
        mujoco.mj_setConst(self.m, self.d)
        self.qa, self.va, _ = joint_index(self.m)
        self.servo = HD1910(kt=HD1910().kt * real.kt)   # the real motors
        self.gravity = Gravity(load_model())             # what the controller believes
        self.payload = self.m.body("carico").id
        set_pose(self.m, self.d, np.radians(START_DEG) if q0 is None else q0)
        mujoco.mj_forward(self.m, self.d)

        q = self.q.copy()
        # switching free move on: every joint starts by holding where it is
        self.hold, self.hold_q = np.ones(4, bool), q.copy()   # J4 (gripper) always holds
        self.cmd = Command(self.hold.copy(), q.copy(), np.zeros(4))
        self.pending = []                     # (time to apply, Command)
        self.free_since = 0.0
        self.in_wall = np.zeros(4, bool)      # inside the soft wall at the end of the range
        self.q_prev = self._read()
        self.next_read = 0.0
        self.hand_at = None                   # where the hand is (None = not holding)
        self.events = []
        self.log = {k: [] for k in ("t", "q", "i", "hold", "f_hand", "tip", "hand")}

    @property
    def q(self):
        return self.d.qpos[self.qa]

    @property
    def w(self):
        return self.d.qvel[self.va]

    def tip(self):
        return tip(self.m, self.d)

    def _read(self):
        return np.round(self.q / STEP_RAD) * STEP_RAD

    # -- the controller: what the console does at each reading
    def _decide(self):
        ctl, t = self.ctl, self.d.time
        q = self._read()
        v = (q - self.q_prev) * ctl.rate_hz
        self.q_prev = q
        ramp = 1.0 if ctl.ramp_s <= 0 else min(1.0, (t - self.free_since) / ctl.ramp_s)

        i = ctl.strength * ramp * self.gravity(q) / ctl.kt
        i[0] = 0.0                                    # base: vertical axis, no gravity load
        if ctl.friction_ma:
            moving = np.abs(np.degrees(v)) > ctl.friction_dps
            i += np.where(moving, np.sign(v) * ctl.friction_ma / 1000, 0.0)

        # soft wall at each end of the safe range: an extra push back, still in force mode
        qd = np.degrees(q)
        lo, hi = SAFE_DEG[:, 0] + ctl.wall_deg, SAFE_DEG[:, 1] - ctl.wall_deg
        for j in (1, 2):
            past = min(qd[j] - lo[j], 0.0) + max(qd[j] - hi[j], 0.0)   # < 0 below, > 0 above
            if past:   # spring plus damping (against the joint's speed), so letting go doesn't throw it
                push = past * ctl.wall_ma_per_deg + np.degrees(v[j]) * ctl.wall_ma_per_dps
                i[j] -= np.clip(push, -ctl.wall_max_ma, ctl.wall_max_ma) / 1000
            if bool(past) != self.in_wall[j]:
                self.in_wall[j] = bool(past)
                self.events.append((t, f"{GIUNTI[j]} at the end of its range ({qd[j]:+.0f} deg): pushing back"
                                    if past else f"{GIUNTI[j]} back inside its range"))
        cap = ctl.cap_ma / 1000
        i = np.round(np.clip(i, -cap, cap) * 1000 / MA_PER_UNIT) * MA_PER_UNIT / 1000
        hold, hold_q = self.hold, self.hold_q
        self.pending.append((t + ctl.latency_s, Command(hold.copy(), hold_q.copy(), i)))

    def switch_on(self):
        """Free move on: J1..J3 leave hold for force setpoints (ramped)."""
        self.hold[:3] = False
        self.free_since = self.d.time

    def step(self):
        d, ctl = self.d, self.ctl
        if d.time >= self.next_read - 1e-9:
            self._decide()
            self.next_read += 1.0 / ctl.rate_hz
        while self.pending and d.time >= self.pending[0][0] - 1e-9:
            self.cmd = self.pending.pop(0)[1]

        q, w, c = self.q, self.w, self.cmd
        u = self.servo.Kp * (c.hold_q - q) - self.servo.Kd * w
        tau_hold, i_hold = self.servo.coppia_da_tensione(u, w)
        tau_free, i_free = self.servo.coppia_da_corrente(c.current, w)
        tau = np.where(c.hold, tau_hold, tau_free)
        d.ctrl[:4] = tau

        f = np.zeros(3)
        p = self.tip()
        if self.hand_at is not None:
            pos, vel = self.hand_at
            v_tip = self._tip_velocity()
            f = self.hand.k * (pos - p) + self.hand.c * (vel - v_tip)
            n = np.linalg.norm(f)
            if n > self.hand.f_max:
                f *= self.hand.f_max / n
        d.xfrc_applied[self.payload, :3] = f
        mujoco.mj_step(self.m, d)

        lg = self.log
        lg["t"].append(d.time)
        lg["q"].append(q.copy())
        lg["i"].append(np.where(c.hold, i_hold, i_free))
        lg["hold"].append(c.hold.copy())
        lg["f_hand"].append(np.linalg.norm(f))
        lg["tip"].append(p)
        lg["hand"].append(None if self.hand_at is None else self.hand_at[0].copy())
        return f

    def _tip_velocity(self):
        jac = np.zeros((3, self.m.nv))
        mujoco.mj_jacSite(self.m, self.d, jac, None, self.m.site("tcp").id)
        return jac @ self.d.qvel


# ------------------------------------------------------------------ hand scripts
# Poses the hand drags the tip to (J1..J4 in degrees, J4 = gripper, kept at 0). Only the tip
# position of each pose is used: the hand doesn't know the joint angles.
START_DEG = (0, -30, -60, 0)   # free move is switched on here
TOUR_DEG = [
    (0, -60, -30, 0),     # forward and up
    (0, -90, 0, 0),       # straight out in front (most load on the shoulder)
    (40, -70, -60, 0),    # to the left, reaching down
    (-50, -30, -100, 0),  # to the right, low, elbow bent
    (0, 30, 60, 0),       # leaning back, forearm forward
    (0, -20, -90, 0),     # upper arm up, forearm horizontal (most load on the elbow)
]
# hand pushes the tip until the elbow would fold past its safe range, then back to normal
LIMIT_DEG = [(0, -40, -165, 0), (0, -60, -60, 0)]


@dataclass
class Result:
    target: np.ndarray
    reach_mm: float = 0.0      # tip to hand when the hand lets go
    hand_n: float = 0.0        # force the hand still needs to hold the tip there
    peak_hand_n: float = 0.0   # biggest force during the move
    drift_mm: float = 0.0      # tip movement after letting go
    drift_deg: np.ndarray = field(default_factory=lambda: np.zeros(4))
    current_ma: np.ndarray = field(default_factory=lambda: np.zeros(4))
    held: str = ""             # joints in the soft wall after letting go
    moving: bool = False       # the arm was still moving when the hand let go

    @property
    def verdict(self):
        if self.moving:
            return "moving"
        return "stays" if self.drift_mm < STAYS_MM else "creeps" if self.drift_mm < DROPS_MM else "drops"


def run(targets_deg, real=RealArm(), ctl=Controller(), hand=Hand(), move_s=2.0, settle_s=0.3,
        wait_s=2.0, on_step=None, still_mm_s=5.0, max_settle_s=1.5):
    """Hand tour: grab the tip, drag it to each target, let go, wait, measure. -> (bench, results)"""
    bench = Bench(real, ctl, hand)
    dt = bench.m.opt.timestep

    def hold_for(seconds, path=None, until=None):
        n = int(round(seconds / dt))
        peak = 0.0
        for k in range(n):
            if path is not None:
                bench.hand_at = path(k * dt)
            peak = max(peak, np.linalg.norm(bench.step()))
            if on_step:
                on_step(bench)
            if until is not None and until():
                break
        return peak

    def still():
        return 1000 * np.linalg.norm(bench._tip_velocity()) < still_mm_s

    bench.switch_on()
    hold_for(max(ctl.ramp_s, 0.2))   # let the ramp finish before the hand takes the tip
    results = []
    for q_deg in targets_deg:
        target, _ = tip_of_pose(np.radians(q_deg))
        start = bench.tip()
        res = Result(target)
        bench.hand_at = (start, np.zeros(3))        # take the tip
        hold_for(0.3)

        def path(t, a=start, b=target):
            s = np.clip(t / move_s, 0, 1)
            sh = 10 * s**3 - 15 * s**4 + 6 * s**5
            sd = (30 * s**2 - 60 * s**3 + 30 * s**4) / move_s if s < 1 else 0.0
            return a + (b - a) * sh, (b - a) * sd

        res.peak_hand_n = hold_for(move_s, path)
        at_target = lambda t, b=target: (b, np.zeros(3))
        hold_for(settle_s, at_target)
        hold_for(max_settle_s, at_target, until=still)   # a person waits until the arm is still
        res.moving = not still()
        res.reach_mm = 1000 * np.linalg.norm(bench.tip() - target)
        res.hand_n = bench.log["f_hand"][-1]

        bench.hand_at = None                        # let go
        p0, q0 = bench.tip(), bench.q.copy()
        hold_for(wait_s)
        res.drift_mm = 1000 * np.linalg.norm(bench.tip() - p0)
        res.drift_deg = np.degrees(bench.q - q0)
        res.current_ma = 1000 * np.mean(bench.log["i"][-int(0.2 / dt):], axis=0)
        res.held = " ".join(GIUNTI[j] for j in range(3) if bench.in_wall[j])
        results.append(res)
    return bench, results


def print_results(results, bench=None):
    print(f"{'#':>2}  {'hand takes the tip to':>24}  {'reached':>8}  {'hand force':>10}  "
          f"{'after letting go':>17}  {'currents J1 J2 J3 [mA]':>24}")
    for n, r in enumerate(results, 1):
        x, y, z = 1000 * r.target
        held = f"  (wall: {r.held})" if r.held else ""
        print(f"{n:>2}  x {x:+5.0f} y {y:+5.0f} z {z:+5.0f} mm  {r.reach_mm:5.1f} mm  {r.hand_n:6.2f} N    "
              f"{r.verdict:>6} {r.drift_mm:6.1f} mm  "
              + " ".join(f"{i:+7.0f}" for i in r.current_ma[:3]) + held)
    if bench is not None:
        for t, e in bench.events:
            print(f"    t = {t:5.2f} s  {e}")


# ------------------------------------------------------------------ sweep, plot, viewer
def sweep(ctl, masses=(0.8, 1.0, 1.2, 1.5), frictions=(0.0, 0.02, 0.05, 0.1)):
    print(f"Worst drift after letting go [mm] over the {len(TOUR_DEG)} points "
          f"(stays < {STAYS_MM:.0f}, drops > {DROPS_MM:.0f}); strength {ctl.strength:.0%}, "
          f"friction compensation {ctl.friction_ma:.0f} mA")
    print(f"{'real mass / model':>18} | " + " | ".join(f"friction {f:.2f} N*m" for f in frictions))
    for ms in masses:
        cells = []
        for fr in frictions:
            _, res = run(TOUR_DEG, RealArm(mass=ms, friction=fr), ctl)
            worst = max(res, key=lambda r: r.drift_mm)
            cells.append(f"{worst.drift_mm:7.1f} {worst.verdict:>6}")
        print(f"{ms:>17.0%}  | " + " | ".join(f"{c:>19s}" for c in cells))


def plot(bench, results, file):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    lg = bench.log
    t = np.array(lg["t"])
    q = np.degrees(np.array(lg["q"]))
    i = 1000 * np.array(lg["i"])
    fig, ax = plt.subplots(3, 1, figsize=(11, 9), sharex=True, constrained_layout=True)
    col = ("#7f8c8d", "#2f6db5", "#e67e22")
    holding = np.array([h is not None for h in lg["hand"]])
    for a in ax:
        a.fill_between(t, 0, 1, where=holding, transform=a.get_xaxis_transform(),
                       color="#2e7d32", alpha=0.08, lw=0)
    for j in range(3):
        ax[0].plot(t, q[:, j], color=col[j], label=GIUNTI[j])
        ax[1].plot(t, i[:, j], color=col[j], label=GIUNTI[j])
    ax[0].set_ylabel("angle [deg]")
    ax[0].legend(title="green = hand holds the tip")
    ax[1].axhline(bench.ctl.cap_ma, color="0.5", ls=":")
    ax[1].axhline(-bench.ctl.cap_ma, color="0.5", ls=":")
    ax[1].set_ylabel("motor current [mA]")
    ax[1].legend()
    ax[2].plot(t, lg["f_hand"], color="#2e7d32")
    ax[2].set_ylabel("hand force [N]")
    ax[2].set_xlabel("time [s]")
    r = bench.real
    fig.suptitle(f"Free move: real mass x{r.mass:.2f}, kt x{r.kt:.2f}, gearbox friction {r.friction:.2f} N*m, "
                 f"strength {bench.ctl.strength:.0%}  ->  "
                 + ", ".join(x.verdict for x in results))
    file.parent.mkdir(exist_ok=True)
    fig.savefig(file, dpi=110)
    print(f"saved {file}")


def watch(targets, real, ctl, hand):
    import mujoco.viewer

    state = {"v": None, "t0": None}

    def on_step(bench):
        v = state["v"]
        if v is None:
            state["v"] = v = mujoco.viewer.launch_passive(bench.m, bench.d)
            state["t0"] = time.perf_counter() - bench.d.time
        if not v.is_running():
            raise SystemExit
        if int(round(bench.d.time / bench.m.opt.timestep)) % 16:
            return
        with v.lock():
            v.user_scn.ngeom = 0
            if bench.hand_at is not None:
                g = v.user_scn.geoms[0]
                mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.012, 0, 0]),
                                    bench.hand_at[0], np.eye(3).flatten(), np.array([0.2, 0.75, 0.3, 0.6]))
                mujoco.mjv_connector(v.user_scn.geoms[1], mujoco.mjtGeom.mjGEOM_LINE, 3,
                                     bench.hand_at[0], bench.tip())
                v.user_scn.geoms[1].rgba[:] = (0.2, 0.75, 0.3, 1)
                v.user_scn.ngeom = 2
        v.sync()
        ahead = bench.d.time - (time.perf_counter() - state["t0"])
        if ahead > 0:
            time.sleep(ahead)

    bench, results = run(targets, real, ctl, hand, on_step=on_step)
    return bench, results


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--scenario", choices=("tour", "limit"), default="tour")
    ap.add_argument("--mass", type=float, default=1.0, help="real link masses / model (e.g. 1.3)")
    ap.add_argument("--kt", type=float, default=1.0, help="real kt / believed kt")
    ap.add_argument("--friction", type=float, default=0.02, help="gearbox dry friction [N*m]")
    ap.add_argument("--payload", type=float, default=0.010, help="kg in the gripper (controller assumes 0.010)")
    ap.add_argument("--strength", type=float, default=1.0, help="share of gravity compensated (0 = Relax)")
    ap.add_argument("--friction-ma", type=float, default=0.0, help="friction compensation current [mA]")
    ap.add_argument("--rate", type=float, default=20.0, help="readings per second")
    ap.add_argument("--ramp", type=float, default=0.0, help="seconds to ramp the compensation up from 0")
    ap.add_argument("--cap", type=float, default=600.0, help="current cap [mA]")
    ap.add_argument("--sweep", action="store_true", help="table over mass error and gearbox friction")
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--plot", action="store_true")
    a = ap.parse_args()

    real = RealArm(a.mass, a.kt, a.friction, a.payload)
    ctl = Controller(rate_hz=a.rate, strength=a.strength, cap_ma=a.cap, ramp_s=a.ramp, friction_ma=a.friction_ma)
    if a.sweep:
        sweep(ctl)
        return
    targets = TOUR_DEG if a.scenario == "tour" else LIMIT_DEG
    print(f"real arm: mass x{real.mass:.2f}, kt x{real.kt:.2f}, gearbox friction {real.friction:.3f} N*m, "
          f"payload {real.payload * 1000:.0f} g | controller: {ctl.rate_hz:.0f} Hz, strength {ctl.strength:.0%}, "
          f"cap {ctl.cap_ma:.0f} mA, friction compensation {ctl.friction_ma:.0f} mA\n")
    if a.viewer:
        bench, results = watch(targets, real, ctl, Hand())
    else:
        bench, results = run(targets, real, ctl)
    print_results(results, bench)
    if a.plot:
        plot(bench, results, CARTELLA / "risultati" / f"free_move_{a.scenario}.png")


if __name__ == "__main__":
    main()
