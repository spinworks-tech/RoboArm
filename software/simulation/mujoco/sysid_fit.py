"""Fit the MuJoCo model's joint numbers to logs of the real arm (system identification).

The logs come from software/console/sysid.py (tests poses, sweep, steps; JSON in sysid_logs/). For each
joint J1..J3 it fits:

    kt            torque per amp of the motor [N*m/A]          poses (or sweep) of J2 / J3
    frictionloss  dry friction of the gearbox [N*m]            sweep (or poses)
    damping       friction that grows with speed [N*m*s/rad]   sweep
    armature      the motor's inertia seen at the joint [kg*m^2] steps (MuJoCo replays each push)

How:
  poses  the current where the joint just falls and where it just rises: their middle carries the
         weight (the model's gravity torque / kt), half their gap is the dry friction.
  sweep  at a constant speed:  i = gravity torque / kt + sign(speed) * dry / kt + speed * damping / kt
         (straight least squares). If the servos report the current without its sign, the sign comes
         from the model and the fit is repeated until it stops changing.
  steps  each force-mode push is replayed in MuJoCo with the current that was sent (the other joints
         locked where they were) and the armature (and, with --free, damping / friction) is chosen so
         the simulated angle follows the measured one (Nelder-Mead, numpy only).

kt and the model's masses can't be told apart from currents alone: weigh the printed parts first,
so the model's masses are right, and kt is what is left.

    python sysid_fit.py                          # every log in sysid_logs/ -> sysid_params.json + plots
    python sysid_fit.py sysid_logs/sysid_sweep_J1_*.json --kt 0.6
    python sysid_fit.py --apply                  # ...and rebuild braccio_hd1910_light.xml with the numbers
    python sysid_fit.py --synthetic              # make logs from a model with known numbers and fit them

The model builder (braccio_hd1910_light.py) reads sysid_params.json: don't edit the XML by hand.
kt is only reported: the consoles' KT_NM_PER_A (arm.py, arm.js) and free_move.py must change together.
"""
from __future__ import annotations

import argparse
import glob
import json
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

CARTELLA = Path(__file__).parent
XML = CARTELLA / "braccio_hd1910_light.xml"
LOG_DIR = CARTELLA / "sysid_logs"
PARAMS = CARTELLA / "sysid_params.json"
RISULTATI = CARTELLA / "risultati"
PARAMS_FORMAT = "roboarm-sysid-params"
PARAMS_VERSION = 1
LOG_FORMAT = "roboarm-sysid"
KEYS = ("J1", "J2", "J3", "J4")
FITTED = ("J1", "J2", "J3")
KT_BELIEVED = 0.65
STEPS_WARN_DEG = 2.0         # replays further off the arm than this get a warning
KT_RANGE = (0.1, 3.0)         # a fitted kt outside this is a failed fit [N*m/A]
FINGER_R = 0.005
DEFAULTS = {"armature": 0.002, "damping": 0.005, "frictionloss": 0.02}   # braccio_hd1910_light.HD1910


# ---- logs ---------------------------------------------------------------------------------
class RunLog:
    def __init__(self, doc: dict, name: str = ""):
        if doc.get("format") != LOG_FORMAT:
            raise ValueError(f"{name}: not a {LOG_FORMAT} log")
        self.name, self.test, self.joint = name, doc["test"], doc["joint"]
        self.segments = {s["seg"]: s for s in doc["segments"]}
        rows = doc["rows"]
        f = lambda v: np.nan if v is None else float(v)
        self.t = np.array([r[0] for r in rows], float)
        self.seg = np.array([r[1] for r in rows], int)
        self.cmd = np.array([f(r[2]) for r in rows])
        self.q = np.array([[f(x) for x in r[3:7]] for r in rows]).reshape(-1, 4)
        self.v = np.array([[f(x) for x in r[7:11]] for r in rows]).reshape(-1, 4)
        self.i = np.array([[f(x) for x in r[11:15]] for r in rows]).reshape(-1, 4)

    def rows_of(self, seg: int) -> np.ndarray:
        return np.flatnonzero(self.seg == seg)

    def kinds(self, kind: str) -> list[dict]:
        return [s for s in self.segments.values() if s.get("kind") == kind]


def load_logs(paths) -> list[RunLog]:
    out = []
    for p in paths:
        with open(p) as fh:
            out.append(RunLog(json.load(fh), Path(p).name))
    return out


# ---- the model ----------------------------------------------------------------------------
class Bench:
    """The MuJoCo arm: gravity torques at a pose, and replays of a force-mode push."""

    def __init__(self, xml: Path = XML):
        self.m = mujoco.MjModel.from_xml_path(str(xml))
        self.d = mujoco.MjData(self.m)
        self.qadr = [self.m.jnt_qposadr[self.m.joint(k).id] for k in KEYS]
        self.dof = [self.m.jnt_dofadr[self.m.joint(k).id] for k in KEYS]
        self.fingers = [(self.m.jnt_qposadr[self.m.joint(n).id], s) for n, s in (("dito_dx", 1), ("dito_sx", -1))]
        self.act = [self.m.actuator(f"m_{k}").id for k in KEYS]

    def set_pose(self, deg) -> None:
        d = self.d
        d.qpos[:] = 0
        d.qvel[:] = 0
        q = np.radians(np.nan_to_num(np.asarray(deg, float)))
        for a, x in zip(self.qadr, q):
            d.qpos[a] = x
        for a, s in self.fingers:
            d.qpos[a] = s * FINGER_R * q[3]

    def gravity(self, deg) -> np.ndarray:
        """Torque [N*m] each motor must give to hold the pose (J1..J4)."""
        self.set_pose(deg)
        mujoco.mj_forward(self.m, self.d)
        return np.array([self.d.qfrc_bias[a] for a in self.dof])

    def set_joint(self, key: str, armature=None, damping=None, frictionloss=None) -> None:
        a = self.dof[KEYS.index(key)]
        if armature is not None:
            self.m.dof_armature[a] = armature
        if damping is not None:
            self.m.dof_damping[a] = damping
        if frictionloss is not None:
            self.m.dof_frictionloss[a] = frictionloss

    def replay(self, key: str, start_deg, t: np.ndarray, torque: np.ndarray) -> np.ndarray:
        """Joint `key` driven by torque(t) (held constant between samples) from rest at start_deg, the other
        joints locked there. Returns its angle [deg] at the times t."""
        m, d = self.m, self.d
        j = KEYS.index(key)
        self.set_pose(start_deg)
        mujoco.mj_forward(m, d)
        lock = [(self.qadr[k], self.dof[k], d.qpos[self.qadr[k]]) for k in range(4) if k != j]
        out = np.empty(len(t))
        out[0] = np.degrees(d.qpos[self.qadr[j]])
        n, sim_t = 0, t[0]
        for k in range(1, len(t)):
            while sim_t < t[k] - 1e-9:
                d.ctrl[:] = 0
                d.ctrl[self.act[j]] = torque[k - 1]
                for qa, da, val in lock:
                    d.qpos[qa] = val
                    d.qvel[da] = 0.0
                mujoco.mj_step(m, d)
                sim_t += m.opt.timestep
                n += 1
            out[k] = np.degrees(d.qpos[self.qadr[j]])
        return out


# ---- fits ---------------------------------------------------------------------------------
def band_fit(bench: Bench, logs: list[RunLog], key: str) -> dict | None:
    """poses: each pose's band -> the weight current (middle) and the dry friction (half the gap)."""
    j = KEYS.index(key)
    groups: dict = {}
    for lg in logs:
        if lg.test != "poses" or lg.joint != key:
            continue
        for s in lg.kinds("band"):
            rows = lg.rows_of(s["seg"])
            if len(rows) and "moved" in s:
                groups.setdefault((lg.name, s["pose"]), []).append((s["ma"], s["moved"], lg.q[rows[0]]))
    tau, mid, half = [], [], []
    for tries in groups.values():
        pose = np.nanmean([q for _, _, q in tries], axis=0)
        tg = bench.gravity(pose)[j]
        sg = 1.0 if tg >= 0 else -1.0
        up = sorted((sg * ma, sg * mv) for ma, mv, _ in tries)        # current towards lifting, movement up
        falls = [i for i, mv in up if mv < -1]
        rises = [i for i, mv in up if mv > 1]
        if not falls or not rises:
            continue
        last_fall, first_rise = max(falls), min(rises)
        stays = [i for i, mv in up if -1 <= mv <= 1 and last_fall < i < first_rise]
        lo = (last_fall + (min(stays) if stays else first_rise)) / 2
        hi = ((max(stays) if stays else last_fall) + first_rise) / 2
        tau.append(tg)
        mid.append(sg * (lo + hi) / 2 / 1000.0)
        half.append((hi - lo) / 2 / 1000.0)
    if len(tau) < 2:
        return None
    tau, mid = np.array(tau), np.array(mid)
    spread = np.ptp(tau) > 0.5 * np.max(np.abs(tau))     # an offset only if the torques differ enough to see it
    A = np.c_[tau, np.ones_like(tau)] if spread else tau[:, None]
    x, *_ = np.linalg.lstsq(A, mid, rcond=None)
    a, e = (x[0], x[1]) if spread else (x[0], 0.0)
    if not (KT_RANGE[0] < 1.0 / a < KT_RANGE[1]):
        return None
    kt = 1.0 / a
    return {"kt": float(kt), "offset_ma": float(e * 1000), "frictionloss": float(kt * np.mean(half)),
            "poses": len(tau), "tau": tau.tolist(), "mid_ma": (mid * 1000).tolist(),
            "half_ma": (np.array(half) * 1000).tolist()}


def speed_of(t: np.ndarray, q: np.ndarray, span_s: float = 0.1) -> np.ndarray:
    """Speed [deg/s] from the angle readings: the slope over about span_s around each reading."""
    v = np.full(len(t), np.nan)
    for n in range(len(t)):
        lo = np.searchsorted(t, t[n] - span_s / 2)
        hi = min(len(t) - 1, np.searchsorted(t, t[n] + span_s / 2))
        if hi > lo and t[hi] - t[lo] > span_s * 0.5:
            v[n] = (q[hi] - q[lo]) / (t[hi] - t[lo])
    return v


def sweep_samples(bench: Bench, logs: list[RunLog], key: str):
    """The steady part of each constant-speed move: (gravity torque, speed rad/s, current A)."""
    j = KEYS.index(key)
    tau, w, cur = [], [], []
    for lg in logs:
        if lg.test != "sweep" or lg.joint != key:
            continue
        for s in lg.kinds("sweep"):
            rows = lg.rows_of(s["seg"])
            if len(rows) < 10:
                continue
            t, q = lg.t[rows], lg.q[rows, j]
            v = speed_of(t, q)
            way = np.sign(s["target"][key] - q[0])
            ok = np.isfinite(v) & (np.abs(v - way * s["dps"]) < 0.35 * s["dps"]) & np.isfinite(lg.i[rows, j])
            ok &= (np.abs(q - q[0]) > 2) & (np.abs(q - s["target"][key]) > 2)
            for n in np.flatnonzero(ok):
                tau.append(bench.gravity(lg.q[rows[n]])[j])
                w.append(np.radians(v[n]))
                cur.append(lg.i[rows[n], j] / 1000.0)
    return np.array(tau), np.array(w), np.array(cur)


def sweep_fit(bench: Bench, logs: list[RunLog], key: str, kt: float | None = None) -> dict | None:
    """i = tau / kt + sign(w) * dry / kt + w * damping / kt + offset. kt given: only the friction is fitted."""
    tau, w, cur = sweep_samples(bench, logs, key)
    if len(w) < 20 or len(np.unique(np.sign(w))) < 2:
        return None
    free_kt = kt is None and np.ptp(tau) > 0.02
    cols = ([tau] if free_kt else []) + [np.sign(w), w, np.ones_like(w)]
    A = np.c_[tuple(cols)]
    known = np.zeros_like(cur) if free_kt else tau / (kt or KT_BELIEVED)
    big = np.abs(cur) > 0.02
    unsigned = big.sum() > 10 and np.mean(cur[big] < 0) < 0.02
    y = cur.copy()
    for _ in range(20 if unsigned else 1):
        x, *_ = np.linalg.lstsq(A, y - known, rcond=None)
        pred = A @ x + known
        if unsigned:
            new = np.abs(cur) * np.where(pred < 0, -1.0, 1.0)
            if np.allclose(new, y):
                break
            y = new
    k = kt or KT_BELIEVED
    if free_kt:
        if not (KT_RANGE[0] < 1.0 / x[0] < KT_RANGE[1]):
            return None
        k = 1.0 / x[0]
        x = x[1:]
    c, d, e = x
    rms = float(np.sqrt(np.mean((A @ (np.r_[1 / k, x] if free_kt else x) + known - y) ** 2)) * 1000)
    return {"kt": float(k) if free_kt else None, "frictionloss": float(k * c), "damping": float(k * d),
            "offset_ma": float(e * 1000), "samples": int(len(w)), "rms_ma": rms, "unsigned_current": bool(unsigned),
            "_plot": (tau, w, y, k, c, d, e)}


def step_segments(logs: list[RunLog], key: str):
    j = KEYS.index(key)
    out = []
    for lg in logs:
        if lg.test != "steps" or lg.joint != key:
            continue
        for s in lg.kinds("step"):
            rows = lg.rows_of(s["seg"])
            if len(rows) < 5:
                continue
            start = lg.q[rows[0]].copy()
            out.append({"t": lg.t[rows] - lg.t[rows[0]], "q": lg.q[rows, j], "start": start,
                        "ma": np.where(np.isfinite(lg.cmd[rows]), lg.cmd[rows], s["ma"]), "name": f"{lg.name}#{s['seg']}"})
    return out


def nelder_mead(f, x0, step=0.5, iters=200, tol=1e-4):
    n = len(x0)
    pts = [np.array(x0, float)] + [np.array(x0, float) + step * np.eye(n)[k] for k in range(n)]
    vals = [f(p) for p in pts]
    for _ in range(iters):
        order = np.argsort(vals)
        pts, vals = [pts[k] for k in order], [vals[k] for k in order]
        if abs(vals[-1] - vals[0]) <= tol * (abs(vals[0]) + 1e-12):
            break
        c = np.mean(pts[:-1], axis=0)
        r = c + (c - pts[-1])
        fr = f(r)
        if fr < vals[0]:
            e = c + 2 * (c - pts[-1])
            fe = f(e)
            pts[-1], vals[-1] = (e, fe) if fe < fr else (r, fr)
        elif fr < vals[-2]:
            pts[-1], vals[-1] = r, fr
        else:
            k = c + 0.5 * (pts[-1] - c)
            fk = f(k)
            if fk < vals[-1]:
                pts[-1], vals[-1] = k, fk
            else:
                pts = [pts[0]] + [pts[0] + 0.5 * (p - pts[0]) for p in pts[1:]]
                vals = [vals[0]] + [f(p) for p in pts[1:]]
    k = int(np.argmin(vals))
    return pts[k], vals[k]


def steps_fit(bench: Bench, logs: list[RunLog], key: str, kt: float, start: dict, free=("armature",)) -> dict | None:
    """Replays every push in MuJoCo; chooses the free numbers (log scale) so the angles match."""
    segs = step_segments(logs, key)
    if not segs:
        return None
    p = dict(DEFAULTS, **{k: v for k, v in start.items() if v is not None and v > 0})

    def sims(vals: dict):
        bench.set_joint(key, **vals)
        return [bench.replay(key, s["start"], s["t"], kt * s["ma"] / 1000.0) for s in segs]

    def cost(x):
        vals = dict(p, **{k: float(np.exp(v)) for k, v in zip(free, x)})
        err = np.concatenate([sim - s["q"] for sim, s in zip(sims(vals), segs)])
        return float(np.mean(err ** 2))

    x, best = nelder_mead(cost, [np.log(p[k]) for k in free], step=0.7, iters=60 * len(free))
    p.update({k: float(np.exp(v)) for k, v in zip(free, x)})
    out = sims(p)
    return dict({k: p[k] for k in free}, rms_deg=float(np.sqrt(best)), pushes=len(segs),
                _plot=[(s["t"], s["q"], sim, s["name"]) for s, sim in zip(segs, out)])


def fit_all(logs: list[RunLog], kt: float | None = None, free=("armature",), xml: Path = XML,
            quiet: bool = False) -> dict:
    """-> {"kt_nm_per_a", "joints": {J: {armature, damping, frictionloss}}, "details": {...}}"""
    say = (lambda *a: None) if quiet else print
    bench = Bench(xml)
    details: dict = {}
    kts = {}
    for key in ("J2", "J3"):
        b = band_fit(bench, logs, key)
        if b:
            details.setdefault(key, {})["poses"] = b
            kts[key] = b["kt"]
            say(f"{key} poses: kt {b['kt']:.3f} N*m/A from {b['poses']} poses, dry friction {b['frictionloss']:.4f} N*m, "
                f"offset {b['offset_ma']:+.0f} mA")
    if kt is None:
        for key in ("J2", "J3"):
            if key in kts:
                continue
            s = sweep_fit(bench, logs, key)
            if s and s["kt"]:
                kts[key] = s["kt"]
                say(f"{key} sweep: kt {s['kt']:.3f} N*m/A (no poses log)")
    kt_used = kt if kt is not None else (float(np.mean(list(kts.values()))) if kts else None)
    if kt_used is None:
        say(f"No poses log for the shoulder or elbow and no --kt: using the believed kt {KT_BELIEVED} N*m/A.")
    k = kt_used or KT_BELIEVED
    joints: dict = {}
    for key in FITTED:
        s = sweep_fit(bench, logs, key, k)
        res = {}
        if s:
            details.setdefault(key, {})["sweep"] = s
            say(f"{key} sweep: dry friction {s['frictionloss']:.4f} N*m, damping {s['damping']:.4f} N*m*s/rad, "
                f"offset {s['offset_ma']:+.0f} mA, {s['samples']} readings, rms {s['rms_ma']:.0f} mA"
                + ("  (current without sign)" if s["unsigned_current"] else ""))
            for n in ("frictionloss", "damping"):
                if s[n] > 0:
                    res[n] = s[n]
                else:
                    say(f"   {key} {n} came out {s[n]:.4f} (not physical): not used, the model keeps its own")
            if "frictionloss" not in res and "poses" in details.get(key, {}):
                res["frictionloss"] = details[key]["poses"]["frictionloss"]
        elif "poses" in details.get(key, {}):
            res["frictionloss"] = details[key]["poses"]["frictionloss"]
        st = steps_fit(bench, logs, key, k, res, free)
        if st:
            details.setdefault(key, {})["steps"] = st
            res.update({f: st[f] for f in free})
            say(f"{key} steps: " + ", ".join(f"{f} {st[f]:.4g}" for f in free)
                + f"  ({st['pushes']} pushes, rms {st['rms_deg']:.2f} deg)")
            if st["rms_deg"] > STEPS_WARN_DEG:
                say(f"   the replays miss the arm by {st['rms_deg']:.1f} deg on average: look at the plot; "
                    "try --free armature,damping,frictionloss, or the model may lack something (backlash, cable)")
        if res:
            joints[key] = {n: float(f"{v:.4g}") for n, v in res.items()}
    return {"kt_nm_per_a": float(f"{kt_used:.4g}") if kt_used else None, "kts": kts, "joints": joints, "details": details}


# ---- output -------------------------------------------------------------------------------
def write_params(res: dict, logs: list[RunLog], path: Path = PARAMS, merge: bool = True) -> dict:
    old = json.loads(path.read_text()) if merge and path.exists() else {}
    joints = dict(old.get("joints", {}))
    for key, vals in res["joints"].items():
        joints[key] = dict(joints.get(key, {}), **vals)
    doc = {"format": PARAMS_FORMAT, "version": PARAMS_VERSION, "made": time.strftime("%Y-%m-%d %H:%M"),
           "note": "made by sysid_fit.py; braccio_hd1910_light.py reads it. Don't edit by hand.",
           "kt_nm_per_a": res["kt_nm_per_a"] or old.get("kt_nm_per_a"),
           "logs": sorted(set(old.get("logs", [])) | {lg.name for lg in logs}), "joints": joints}
    path.write_text(json.dumps(doc, indent=2) + "\n")
    return doc


def check_params(p) -> tuple[dict | None, str]:
    if not isinstance(p, dict) or p.get("format") != PARAMS_FORMAT:
        return None, "not a sysid params file"
    if p.get("version") != PARAMS_VERSION:
        return None, f"version {p.get('version')} (this builder reads {PARAMS_VERSION})"
    joints = {}
    for key, vals in (p.get("joints") or {}).items():
        if key not in KEYS or not isinstance(vals, dict):
            return None, f"unknown joint {key!r}"
        for n, v in vals.items():
            if n not in DEFAULTS or not isinstance(v, (int, float)) or not (0 <= v < 10):
                return None, f"{key}.{n} = {v!r}"
        joints[key] = vals
    return joints, ""


def plot(res: dict, folder: Path = RISULTATI) -> list[Path]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    folder.mkdir(exist_ok=True)
    paths = []
    for key, det in res["details"].items():
        panels = [n for n in ("poses", "sweep", "steps") if n in det]
        fig, axs = plt.subplots(1, len(panels), figsize=(5.5 * len(panels), 4.2), squeeze=False)
        for ax, n in zip(axs[0], panels):
            d = det[n]
            if n == "poses":
                tau = np.array(d["tau"])
                ax.errorbar(tau, d["mid_ma"], yerr=d["half_ma"], fmt="o", label="band (measured)")
                xs = np.linspace(min(0, tau.min()), max(0, tau.max()), 2)
                ax.plot(xs, xs / d["kt"] * 1000 + d["offset_ma"], label=f"kt {d['kt']:.3f} N*m/A")
                ax.set_xlabel("model gravity torque [N*m]")
                ax.set_ylabel("current that carries it [mA]")
            elif n == "sweep":
                tau, w, y, k, c, dd, e = d["_plot"]
                ax.plot(np.degrees(w), (y - tau / k) * 1000, ".", ms=2, label="measured - gravity")
                ws = np.linspace(w.min(), w.max(), 200)
                ax.plot(np.degrees(ws), (np.sign(ws) * c + ws * dd + e) * 1000, label="fit")
                ax.set_xlabel("speed [deg/s]")
                ax.set_ylabel("friction current [mA]")
            else:
                for t, q, sim, name in d["_plot"]:
                    line, = ax.plot(t, q - q[0], lw=1)
                    ax.plot(t, sim - sim[0], "--", lw=1, color=line.get_color())
                ax.set_xlabel("time [s]  (solid: arm, dashed: MuJoCo)")
                ax.set_ylabel("angle from start [deg]")
            ax.set_title(f"{key} {n}")
            ax.grid(alpha=0.3)
            if n != "steps":
                ax.legend(fontsize=8)
        fig.tight_layout()
        p = folder / f"sysid_{key}.png"
        fig.savefig(p, dpi=110)
        plt.close(fig)
        paths.append(p)
    return paths


# ---- synthetic logs (a model with known numbers, to check the fit) ------------------------
def console_tests():
    sys.path.insert(0, str(CARTELLA.parents[1] / "console"))
    import sysid  # noqa: E402
    return sysid


def _doc(test, joint, segments, rows):
    return {"format": LOG_FORMAT, "version": 1, "test": test, "joint": joint, "made": "synthetic", "demo": True,
            "stopped": None, "segments": segments, "rows": rows}


def _row(t, seg, cmd, q, v=(0, 0, 0, 0), i=(0, 0, 0, 0)):
    return [round(t, 4), seg, cmd] + [round(float(x), 3) for x in q] + [float(x) for x in v] + [float(x) for x in i]


def synthetic_logs(true: dict, kt: float, rng=None, dt: float = 0.01, step_deltas=None) -> list[dict]:
    """Logs as sysid.py would write them for an arm whose joints have the numbers `true`
    ({J: {armature, damping, frictionloss}}) and whose motors give kt N*m/A. The angles are rounded
    to the servo's step and the currents to 6.5 mA, with 10 mA of noise."""
    rng = rng or np.random.default_rng(1)
    con = console_tests()
    bench = Bench()
    for key, vals in true.items():
        bench.set_joint(key, **vals)
    qstep, ustep = 360 / 4096, 6.5
    qz = lambda x: np.round(np.asarray(x) / qstep) * qstep
    iz = lambda x: np.round((np.asarray(x) + rng.normal(0, 10, np.shape(x))) / ustep) * ustep
    docs = []
    for key in ("J2", "J3"):                                     # poses
        j = KEYS.index(key)
        fc = true[key]["frictionloss"]
        segs, rows, t = [], [], 0.0
        for n, (q2, q3) in enumerate(con.POSES[key]):
            q = [0.0, q2, q3, 0.0]
            tg = bench.gravity(q)[j]
            s = 1.0 if tg >= 0 else -1.0
            need = abs(tg) / KT_BELIEVED * 1000
            start = need * 0.4
            for _ in range(6):                               # as sysid.run_poses: start lower until it falls
                i, fell, rose = start, False, False
                while abs(i) <= 600:
                    ma = s * round(i / ustep) * ustep
                    torque = kt * ma / 1000
                    moved = 3.0 if torque > tg + fc else -3.0 if torque < tg - fc else 0.0
                    segs.append({"seg": len(segs), "kind": "band", "joint": key, "ma": ma, "moved": moved, "pose": n})
                    rows.append(_row(t, len(segs) - 1, ma, q))
                    t += 1.0
                    rose, fell = moved * s > 0, fell or moved * s < 0
                    if rose or not fell:
                        break
                    i += 13.0
                if fell:
                    break
                start -= 4 * 13.0
        docs.append(_doc("poses", key, segs, rows))
    for key in FITTED:                                           # sweep
        j = KEYS.index(key)
        lo, hi, (p2, p3) = con.SWEEP[key]
        base = [lo if key == "J1" else 0.0, lo if p2 is None else p2, lo if p3 is None else p3, 0.0]
        fc, b = true[key]["frictionloss"], true[key]["damping"]
        segs, rows, t = [], [], 0.0
        for dps in con.SWEEP_DPS:
            for a, z in ((lo, hi), (hi, lo)):
                segs.append({"seg": len(segs), "kind": "sweep", "target": {key: z}, "dps": dps})
                way = np.sign(z - a)
                for x in np.arange(a, z, way * dps * dt):
                    q = list(base)
                    q[j] = x
                    w = np.radians(way * dps)
                    cur = (bench.gravity(q)[j] + fc * np.sign(w) + b * w) / kt * 1000
                    i4 = [0.0] * 4
                    i4[j] = float(iz(cur))
                    v4 = [0.0] * 4
                    v4[j] = way * dps
                    rows.append(_row(t, len(segs) - 1, dps, qz(q), v4, i4))
                    t += dt
        docs.append(_doc("sweep", key, segs, rows))
    for key in FITTED:                                           # steps
        j = KEYS.index(key)
        j1, q2, q3 = con.STEP_START[key]
        start = [j1, q2, q3, 0.0]
        deltas = step_deltas or (con.STEP_DELTA_J1_MA if key == "J1" else con.STEP_DELTA_MA)
        segs, rows, t0 = [], [], 0.0
        for dlt in deltas:
            for s in (1.0, -1.0):
                need = bench.gravity(start)[j] / KT_BELIEVED * 1000
                ma = round((need + s * dlt) / ustep) * ustep
                tt = np.arange(0, 1.0, dt)
                q = bench.replay(key, start, tt, np.full(len(tt), kt * ma / 1000))
                keep = np.flatnonzero(np.abs(q - q[0]) <= 20)
                keep = keep[: (np.flatnonzero(np.diff(keep) > 1)[0] + 1) if np.any(np.diff(keep) > 1) else None]
                segs.append({"seg": len(segs), "kind": "step", "joint": key, "ma": ma, "delta": s * dlt})
                for n in keep:
                    qq = list(start)
                    qq[j] = q[n]
                    rows.append(_row(t0 + tt[n], len(segs) - 1, ma, qz(qq)))
                t0 += 2.0
        docs.append(_doc("steps", key, segs, rows))
    return docs


SYNTH_TRUE = {"J1": {"armature": 0.003, "damping": 0.02, "frictionloss": 0.05},
              "J2": {"armature": 0.0025, "damping": 0.03, "frictionloss": 0.04},
              "J3": {"armature": 0.0035, "damping": 0.015, "frictionloss": 0.03}}
SYNTH_KT = 0.55


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("logs", nargs="*", help="log files (default: every sysid_logs/*.json)")
    ap.add_argument("--kt", type=float, help="torque per amp to use instead of fitting it [N*m/A]")
    ap.add_argument("--free", default="armature",
                    help="what the steps fit chooses, comma separated: armature, damping, frictionloss")
    ap.add_argument("--out", type=Path, default=PARAMS)
    ap.add_argument("--fresh", action="store_true", help="don't keep joints from an earlier sysid_params.json")
    ap.add_argument("--apply", action="store_true", help="rebuild braccio_hd1910_light.xml with the numbers")
    ap.add_argument("--no-plot", action="store_true")
    ap.add_argument("--synthetic", action="store_true", help="fit logs made from a model with known numbers")
    a = ap.parse_args(argv)
    free = tuple(x.strip() for x in a.free.split(",") if x.strip())
    bad = [x for x in free if x not in DEFAULTS]
    if bad:
        ap.error(f"--free: unknown {bad}")
    if a.synthetic:
        logs = [RunLog(d, f"synthetic_{d['test']}_{d['joint']}") for d in synthetic_logs(SYNTH_TRUE, SYNTH_KT)]
        print(f"synthetic arm: kt {SYNTH_KT}, " + "; ".join(f"{k} {v}" for k, v in SYNTH_TRUE.items()))
    else:
        paths = a.logs or sorted(glob.glob(str(LOG_DIR / "*.json")))
        if not paths:
            raise SystemExit(f"No logs: run software/console/sysid.py first (logs go to {LOG_DIR}).")
        logs = load_logs(paths)
    res = fit_all(logs, a.kt, free)
    if not res["joints"]:
        raise SystemExit("Nothing to fit in these logs.")
    if not a.no_plot:
        for p in plot(res):
            print(f"plot: {p}")
    if a.synthetic:
        return res
    doc = write_params(res, logs, a.out, merge=not a.fresh)
    print(f"\nsaved {a.out}: " + json.dumps(doc["joints"]))
    if res["kt_nm_per_a"]:
        print(f"kt {res['kt_nm_per_a']} N*m/A (the consoles believe {KT_BELIEVED}): to use it, change KT_NM_PER_A in "
              "console/arm.py and web-console/js/arm.js and the kt in free_move.py together.")
    if a.apply:
        import braccio_hd1910_light as b
        b.costruisci()
        print(f"rebuilt {XML.name} with the fitted numbers.")
    return res


if __name__ == "__main__":
    main()
