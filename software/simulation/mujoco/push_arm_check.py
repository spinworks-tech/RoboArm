"""Does a push planned in the flat pushing world (console/rl) work with the real arm model?

For random box states the learned policy (numpy copy, console/rl/policy_np.py) plans a push. Then:
  A  the Python inverse kinematics against MuJoCo's own forward kinematics (tcp site), at random poses;
  B  the path the tip would follow (down at the start, along the push, up) through the arm's rules:
     in reach, joints inside their safe range minus a margin, tip and elbow off the table, no joint jump;
  C  the same push driven through the full arm model with its real finger shapes, pushing a free box:
     the box's end pose against the flat world's prediction (the arm is moved by position, 30 mm/s).
Usage:  python push_arm_check.py [--trials 60] [--policy ~/.config/roboarm/push_policy.npz]
Needs mujoco and numpy."""
from __future__ import annotations

import argparse
import math
import os
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent.parent / "console"))

from rl import arm_ik, policy_np  # noqa: E402
from rl.grasp_geometry import can_grasp, in_reach  # noqa: E402
from rl.baselines import heuristic_policy, random_policy  # noqa: E402
from rl.push_env import FIT_MU, FIT_RHO, MAX_PUSHES, PushEnv, _gyration  # noqa: E402

XML = HERE / "braccio_hd1910_light.xml"
SAFE_DEG = np.array([[-180.0, 180.0], [-120.0, 120.0], [-149.0, 149.0], [-79.8, 71.4]])
MARGIN_DEG = 5.0
PUSH_Z, HOVER_Z = float(os.environ.get("ROBOARM_PUSH_Z", 17.0)), 45.0     # tip height while pushing / while moving over the object (mm)
SAMPLE_MM, SPEED_MM_S = 2.0, 30.0
MAX_JUMP_DEG = 10.0
CLOSED_J4_DEG = 70.0             # fingers closed: the pusher
FRICTION = 0.3
BOX_H = 0.016
RANGES = {k: (SAFE_DEG[k, 0] + MARGIN_DEG, SAFE_DEG[k, 1] - MARGIN_DEG) for k in range(3)}


class Rig:
    """The arm model with a free box on the table; the arm is moved by position (made heavy, so a push can't
    move it), the box reacts with its contacts."""

    def __init__(self):
        box = ('<body name="box" pos="0.15 0 %g"><freejoint/><inertial pos="0 0 0" mass="0.02" '
               'diaginertia="1e-6 4e-6 4.5e-6"/><geom name="box_g" type="box" size="0.03 0.01 %g" contype="1" '
               'conaffinity="1" friction="%g 0.005 0.0001" rgba="0.8 0.2 0.2 1"/></body></worldbody>'
               % (BOX_H / 2, BOX_H / 2, FRICTION))
        tmp = HERE / ("_push_arm_check_tmp_%d.xml" % os.getpid())       # next to the model, so meshdir still works
        tmp.write_text(XML.read_text().replace("</worldbody>", box))
        try:
            self.m = mujoco.MjModel.from_xml_path(str(tmp))
        finally:
            tmp.unlink()
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.frame_cb = None           # called ~15 times per simulated second while the arm moves (videos)
        self.frame_every = 66
        self._n = 0
        self.arm_q = [m.jnt_qposadr[m.joint(j).id] for j in ("J1", "J2", "J3", "J4")]
        self.arm_v = [m.jnt_dofadr[m.joint(j).id] for j in ("J1", "J2", "J3", "J4")]
        self.fing = (m.jnt_qposadr[m.joint("dito_dx").id], m.jnt_qposadr[m.joint("dito_sx").id])
        self.fing_v = (m.jnt_dofadr[m.joint("dito_dx").id], m.jnt_dofadr[m.joint("dito_sx").id])
        self.boxq = m.jnt_qposadr[m.joint(m.body("box").jntadr[0]).id]
        self.boxg = m.geom("box_g").id
        self.boxb = m.body("box").id
        self.tcp = m.site("tcp").id
        self.plane = m.geom("piano").id
        arm_bodies = [m.body(n).id for n in ("spalla", "braccio", "avambraccio", "pignone", "dito_dx", "dito_sx", "carico")]
        m.body_mass[arm_bodies] *= 1000.0
        m.body_inertia[arm_bodies] *= 1000.0
        m.body_gravcomp[arm_bodies] = 1.0          # weightless: only the commanded pose moves it
        self.arm_geoms = [g for g in range(m.ngeom) if m.geom_contype[g] == 2]
        for g in self.arm_geoms:
            m.geom_friction[g, 0] = FRICTION
        m.geom_friction[self.plane, 0] = FRICTION
        mujoco.mj_setConst(m, self.d)

    def pose(self, q, d=None):
        d = self.d if d is None else d
        d.qpos[self.arm_q[:3]] = np.radians(q[:3])
        j4 = np.radians(q[3] if len(q) > 3 else CLOSED_J4_DEG)
        d.qpos[self.arm_q[3]] = j4
        d.qpos[self.fing[0]], d.qpos[self.fing[1]] = 0.005 * j4, -0.005 * j4
        d.qvel[self.arm_v] = 0
        d.qvel[list(self.fing_v)] = 0

    def tip(self, q):
        self.pose(q)
        mujoco.mj_forward(self.m, self.d)
        return self.d.site_xpos[self.tcp] * 1000.0

    def set_box(self, x, y, th, w, l):
        m, d = self.m, self.d
        m.geom_size[self.boxg] = [l / 2000.0, w / 2000.0, BOX_H / 2]
        mass = 0.02
        m.body_mass[self.boxb] = mass
        a, b, c = l / 1000.0, w / 1000.0, BOX_H
        m.body_inertia[self.boxb] = [mass / 12 * (b * b + c * c), mass / 12 * (a * a + c * c), mass / 12 * (a * a + b * b)]
        mujoco.mj_setConst(m, d)          # before the pose: it resets qpos
        d.qpos[self.boxq:self.boxq + 7] = [x / 1000.0, y / 1000.0, BOX_H / 2, math.cos(th / 2), 0, 0, math.sin(th / 2)]
        d.qvel[:] = 0

    def box_pose(self):
        q = self.d.qpos[self.boxq:self.boxq + 7]
        th = 2 * math.atan2(q[6], q[3])
        return q[0] * 1000.0, q[1] * 1000.0, (th + math.pi) % (2 * math.pi) - math.pi, q[2] * 1000.0

    def run(self, qpath, mm_per_sample=SAMPLE_MM, seconds=None):
        """Drive the arm through the list of joint poses at SPEED_MM_S; -> number of steps the arm touched the table."""
        m, d = self.m, self.d
        steps = int(round(mm_per_sample / SPEED_MM_S / m.opt.timestep))
        touched = 0
        for k, (a, b) in enumerate(zip(qpath[:-1], qpath[1:])):
            if seconds is not None:
                steps = max(1, int(round(seconds[k] / m.opt.timestep)))
            for s in range(steps):
                self.pose(np.asarray(a) + (np.asarray(b) - np.asarray(a)) * (s + 1) / steps)
                mujoco.mj_step(m, d)
                self.pose(np.asarray(a) + (np.asarray(b) - np.asarray(a)) * (s + 1) / steps)
                self._n += 1
                if self.frame_cb is not None and self._n % self.frame_every == 0:
                    mujoco.mj_forward(m, d)
                    self.frame_cb()
                for c in d.contact[:d.ncon]:
                    if self.plane in (c.geom1, c.geom2) and (c.geom1 in self.arm_geoms or c.geom2 in self.arm_geoms):
                        touched += 1
                        break
        return touched


def tip_path(w0, w1):
    """Tip targets (mm): down over the start, along the push, up again."""
    pts = []

    def line(a, b):
        n = max(1, int(math.ceil(np.linalg.norm(np.subtract(b, a)) / SAMPLE_MM)))
        return [tuple(np.add(a, (np.subtract(b, a)) * i / n)) for i in range(n + 1)]

    a, b = (w0[0], w0[1], HOVER_Z), (w0[0], w0[1], PUSH_Z)
    c, e = (w1[0], w1[1], PUSH_Z), (w1[0], w1[1], HOVER_Z)
    return line(a, b) + line(b, c)[1:] + line(c, e)[1:]


def joint_path(pts):
    """-> (list of (J1, J2, J3, J4) or None, why-not)"""
    qs = []
    for p in pts:
        reach, q = arm_ik.ik(p)
        if not reach:
            return None, "out of reach"
        v = arm_ik.violation(q, RANGES)
        if v > 1e-6:
            return None, "breaks the arm's rules"
        if qs and max(abs(np.array(q) - qs[-1][:3])) > MAX_JUMP_DEG:
            return None, "joint jump"
        qs.append(tuple(q) + (CLOSED_J4_DEG,))
    return qs, ""


def check_fk(rig, n=300, seed=0):
    rng = np.random.default_rng(seed)
    err = 0.0
    for _ in range(n):
        q = [rng.uniform(-60, 60), rng.uniform(-100, 30), rng.uniform(10, 140)]
        err = max(err, float(np.linalg.norm(rig.tip(q + [0]) - np.array(arm_ik.fk(q)[0]))))
    return err


def closed_loop(rig, choose, episodes=30, seed=11):
    """Whole episodes in the full arm model: look, push (the arm model pushes a free box), look again, up to
    MAX_PUSHES. choose(env, rng) -> action. -> (success rate, mean pushes of the successes, reasons)."""
    env = PushEnv(seed, kinds=["box"], obs_noise=False)
    rng = np.random.default_rng(seed + 1)
    wins, used, why = 0, [], {}
    for _ in range(episodes):
        env.reset()
        env.mu = FIT_MU
        env.rho = _gyration(env.pts) * FIT_RHO
        l, w = 2 * np.abs(env.pts[:, 0]).max(), 2 * np.abs(env.pts[:, 1]).max()
        end = "out of pushes"
        for n in range(1, MAX_PUSHES + 1):
            env.n = n - 1
            w0, w1 = env.plan(choose(env, rng))
            qs = None
            if in_reach(*w0) and in_reach(*w1):
                qs, _ = joint_path(tip_path(w0, w1))
            if qs is not None:
                rig.set_box(env.x, env.y, env.th, w, l)
                mujoco.mj_forward(rig.m, rig.d)
                rig.run(qs)
                env.x, env.y, env.th, z = rig.box_pose()
                if z < BOX_H * 1000 / 2 - 3.0 or z > BOX_H * 1000 / 2 + 3.0:
                    end = "box tipped over"
                    break
            if can_grasp(env.pts, env.x, env.y, env.th):
                end = "grasp"
                used.append(n)
                break
            if not (60.0 <= math.hypot(env.x, env.y) <= 215.0) or abs(math.atan2(env.y, env.x)) > math.radians(80):
                end = "lost"
                break
        wins += end == "grasp"
        why[end] = why.get(end, 0) + 1
    return wins / episodes, (float(np.mean(used)) if used else float("nan")), why


def main(trials=60, policy_path=None, seed=3, quiet=False, episodes=0):
    policy_path = policy_path or os.path.expanduser("~/.config/roboarm/push_policy.npz")
    pol = policy_np.load(policy_path)
    rig = Rig()
    out = {"fk_err_mm": check_fk(rig)}
    env = PushEnv(seed, kinds=["box"], obs_noise=False)
    why, rows = {}, []
    for _ in range(trials):
        env.reset()
        env.mu = FIT_MU
        env.rho = _gyration(env.pts) * FIT_RHO
        a = pol(env.observe())
        w0, w1 = env.plan(a)
        if not (in_reach(*w0) and in_reach(*w1)):
            why["policy asked for an unreachable push"] = why.get("policy asked for an unreachable push", 0) + 1
            continue
        qs, reason = joint_path(tip_path(w0, w1))
        if qs is None:
            why[reason] = why.get(reason, 0) + 1
            continue
        why["ok"] = why.get("ok", 0) + 1
        # tip really goes where the IK says (full model)
        tip_err = max(np.linalg.norm(rig.tip(q) - np.array(p)) for q, p in zip(qs[::4], tip_path(w0, w1)[::4]))
        pts = env.pts
        l, w = 2 * np.abs(pts[:, 0]).max(), 2 * np.abs(pts[:, 1]).max()
        x0, y0, th0 = env.x, env.y, env.th
        rig.set_box(x0, y0, th0, w, l)
        mujoco.mj_forward(rig.m, rig.d)
        touched = rig.run(qs)
        mx, my, mth, mz = rig.box_pose()
        env._push(w0, w1)
        dpos = math.hypot(mx - env.x, my - env.y)
        dang = abs((mth - env.th + math.pi) % (2 * math.pi) - math.pi)
        moved = math.hypot(mx - x0, my - y0)
        rows.append(dict(dpos=dpos, dang=math.degrees(dang), moved=moved, tip_err=tip_err, touched=touched,
                         tipped=mz < BOX_H / 2 - 3.0 or mz > BOX_H * 1000 / 2 + 3.0,
                         agree=can_grasp(pts, mx, my, mth) == can_grasp(pts, env.x, env.y, env.th)))
    if episodes:
        learned = lambda e, r: pol(e.observe())
        out["closed_loop"] = {name: closed_loop(rig, f, episodes) for name, f in
                              (("learned", learned), ("hand-made rule", heuristic_policy), ("random", random_policy))}
    out["why"] = why
    out["rows"] = rows
    if rows:
        arr = lambda k: np.array([r[k] for r in rows], float)
        out.update(median_pos_mm=float(np.median(arr("dpos"))), p90_pos_mm=float(np.percentile(arr("dpos"), 90)),
                   median_ang_deg=float(np.median(arr("dang"))), p90_ang_deg=float(np.percentile(arr("dang"), 90)),
                   median_moved_mm=float(np.median(arr("moved"))), max_tip_err_mm=float(arr("tip_err").max()),
                   touched_table=int(sum(1 for r in rows if r["touched"])), tipped=int(sum(r["tipped"] for r in rows)),
                   grasp_agree=float(np.mean([r["agree"] for r in rows])))
    if not quiet:
        for k, v in out.items():
            if k == "closed_loop":
                for name, (sr, used, wy) in v.items():
                    print(f"closed loop in the arm model, {name:15s} success {sr:.2f}  pushes {used:.1f}  {wy}")
            elif k != "rows":
                print(f"{k:22s} {v}")
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=60)
    ap.add_argument("--policy", default=None)
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument("--episodes", type=int, default=0, help="whole closed-loop episodes per policy (slow)")
    a = ap.parse_args()
    main(a.trials, a.policy, a.seed, episodes=a.episodes)
