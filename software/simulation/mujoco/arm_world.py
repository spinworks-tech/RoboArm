"""The pushing world on the full arm model: PushEnv's rules and rewards, but a push is carried out by the
MuJoCo arm (real finger shapes) moving a free box, and the arm is checked against its rules. Also a real
grasp-and-lift to test the grasp rule, and a clock that counts what the real arm would take.
Needs mujoco. Used by run_sim_loop.py and tests."""
from __future__ import annotations

import math
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent.parent / "console"))

import mujoco  # noqa: E402

import push_arm_check as P  # noqa: E402
from rl import arm_ik  # noqa: E402
from rl.grasp_geometry import can_grasp, in_reach  # noqa: E402
from rl.push_env import FIT_MU, FIT_RHO, PushEnv, _gyration  # noqa: E402

TRANSIT_S = 2.5        # the real arm going from its resting pose to the start of a push and back (each push)
LOOK_S = 1.0           # the camera looking
PARK_S = 2.0           # to the resting pose after an episode
OPEN_J4_DEG = -79.8    # fingers wide open (model's J4 limit)
FINGER_MM_PER_RAD = 5.0
GRASP_Z = 15.0         # tip height when the fingers close (the arm rules keep the tip >= 15 mm)
FINGERS_GAP0_MM = 12.4  # inner gap of the fingers at J4 = 0 (finger collision boxes)
BLADE_GEOMS = ("dito_dx_dito_collision", "dito_sx_dito_collision")   # the closed fingers: the only parts that may touch the object
CLEAR_MM = -1.5        # no other part of the arm may overlap the object by more than 1.5 mm (a 2026-12-30 test: the forearm's head
                       # pressed the box against the table and the solver threw it ~100 mm, 1 push in 40; over random pushes about
                       # 30 % put some other arm part more than 1.5 mm into the box: the real arm cannot do those)


FULL_FLAGS = os.environ.get("ARM_FULL_FLAGS", "1") == "1"   # reachable-contact flags use the clearance rule too (0: old behaviour)


def approach(x0, y0, w0, w1):
    """How the pusher met the object, in the object's radial frame (0 deg = outward, away from the base). -> dict:
    dir_deg: direction of the push against the outward radial (0 pushes it outward, 180 inward, +-90 sideways);
    side_mm: where the pusher started along the radial, relative to the object's centre (negative: on the base side);
    az_deg: the azimuth of the pusher's start seen from the base axis (the arm's turn, J1)."""
    r = math.hypot(x0, y0) or 1.0
    u = np.array([x0, y0]) / r
    v = np.array([-u[1], u[0]])
    p = np.asarray(w1, float) - np.asarray(w0, float)
    d = math.degrees(math.atan2(p @ v, p @ u))
    rel = np.asarray(w0, float) - np.array([x0, y0])
    return dict(dir_deg=d, side_mm=float(rel @ u), across_mm=float(rel @ v), az_deg=math.degrees(math.atan2(w0[1], w0[0])))


def j4_for_gap(gap_mm: float) -> float:
    """J4 (degrees) that gives the fingers an inner gap of gap_mm."""
    return math.degrees((FINGERS_GAP0_MM - gap_mm) / 2.0 / FINGER_MM_PER_RAD)


class ArmPushEnv(PushEnv):
    """PushEnv whose pushes run in the MuJoCo arm model. Only boxes (the free body is a box)."""

    def __init__(self, seed=None, rig=None, **kw):
        self.rig = rig or P.Rig()
        self.clock = 0.0               # seconds the real arm would have spent
        self.refused = {}
        self._qs = None
        self.shadow = None             # list: for each push, what the flat world predicted and what the arm model did
        self.last_push = None
        self.noops = 0                 # pushes the arm could not or would not do
        self.clear_check = True        # False: the old behaviour (for comparisons)
        kw.setdefault("kinds", ["box"])
        super().__init__(seed, **kw)

    # ----- the object -----
    def reset(self, kind=None):
        obs = super().reset(kind or "box")
        self.mu = FIT_MU                    # for the flat world's prediction (shadow); the arm model has its own physics
        self.rho = _gyration(self.pts) * FIT_RHO
        self._sync_box()
        return obs

    def box_size(self):
        return 2 * np.abs(self.pts[:, 1]).max(), 2 * np.abs(self.pts[:, 0]).max()    # width, length

    def _sync_box(self):
        w, l = self.box_size()
        self.rig.set_box(self.x, self.y, self.th, w, l)
        mujoco.mj_forward(self.rig.m, self.rig.d)

    # ----- pushing -----
    _probing = False

    def _reach(self):
        # the reachable-contact flags. With the clearance rule on, they must use the same rule as the pushes (the flat check
        # accepts 97 % of random pushes, the arm with clearance only 68 %); without it the flat check is enough
        if self.clear_check and FULL_FLAGS:
            return super()._reach()
        self._probing = True
        try:
            return super()._reach()
        finally:
            self._probing = False

    def _can_reach(self, w0, w1):
        if self._probing:
            return PushEnv._can_reach(self, w0, w1)
        if not super()._can_reach(w0, w1):
            return False
        qs, why = P.joint_path(P.tip_path(w0, w1))
        if qs is None:
            self._why = why
            return False
        if self.clear_check and not self._clear_of_arm(w0, w1, qs):
            self._why = "the arm would press on the object"
            return False
        self._qs = qs
        return True

    def _clear_of_arm(self, w0, w1, qs):
        """Along the whole push, with the object riding ahead of the pusher, does any part of the arm but the finger blades
        overlap it by more than -CLEAR_MM mm?"""
        return self.min_clearance(w0, w1, qs)[0] >= CLEAR_MM

    def min_clearance(self, w0, w1, qs):
        """-> (the smallest distance in mm between the object and any arm part but the finger blades over the whole push,
        negative = overlapping; the name of that part). Works on its own copy of the simulation state."""
        rig = self.rig
        m = rig.m
        if getattr(self, "_scratch", None) is None:
            self._scratch = mujoco.MjData(m)
            self._blades = {m.geom(n).id for n in BLADE_GEOMS}
            self._others = [g for g in rig.arm_geoms if g not in self._blades]
        d = self._scratch
        tips = P.tip_path(w0, w1)
        fromto = np.zeros(6)
        h = P.BOX_H / 2
        best, who = 1e9, None
        for q, t in zip(qs, tips):
            x, y = (self.x + t[0] - w0[0]) / 1000.0, (self.y + t[1] - w0[1]) / 1000.0
            d.qpos[rig.boxq:rig.boxq + 7] = [x, y, h, math.cos(self.th / 2), 0, 0, math.sin(self.th / 2)]
            rig.pose(q, d)
            mujoco.mj_forward(m, d)
            for g in self._others:
                dist = mujoco.mj_geomDistance(m, d, g, rig.boxg, 0.02, fromto) * 1000.0
                if dist < best:
                    best, who = dist, mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g)
        return best, who

    def _on_refused(self, w0, w1):
        self.noops += 1
        why = getattr(self, "_why", None) or "out of the arm's zone"
        self.refused[why] = self.refused.get(why, 0) + 1

    def _push(self, w0, w1):
        self.last_push = (np.array(w0), np.array(w1))          # for the videos
        self._sync_box()
        steps0 = self.rig.d.time
        start = (self.x, self.y, self.th)
        pred = None
        if self.shadow is not None:           # what the flat world would have done from the same state
            f = PushEnv.__new__(PushEnv)
            f.__dict__.update(x=self.x, y=self.y, th=self.th, pts=self.pts, rho=self.rho, mu=self.mu, blade=self.blade,
                              gain=self.gain, g_in=self.g_in, g_side=self.g_side, g_out=self.g_out, g_turn=self.g_turn, far_noise=False)
            PushEnv._push(f, w0, w1)
            pred = (f.x, f.y, f.th)
        self.rig.run(self._qs)
        self.x, self.y, self.th, z = self.rig.box_pose()
        if pred is not None:
            self.shadow.append(dict(start=start, pred=pred, actual=(self.x, self.y, self.th), w0=tuple(w0), w1=tuple(w1),
                                    pts=self.pts, rho=self.rho, mu=self.mu))
        self.clock += (self.rig.d.time - steps0) + TRANSIT_S + LOOK_S

    # ----- grasping -----
    def grasp(self, squeeze_mm=0.8):
        """Close the fingers on the object where it lies and lift it. -> dict(lifted, why).
        The fingers are driven to a gap 0.8 mm under the object's width (no force model: a position squeeze)."""
        w_obj = None
        rig = self.rig
        self._sync_box()
        # the width between the fingers is across the arm's plane: ask the model, with the box where it is
        reach, q = arm_ik.ik((self.x, self.y, 45.0))
        if not reach:
            return dict(lifted=False, why="out of reach")
        pts = []
        for z in (45.0, GRASP_Z):
            pts.append(arm_ik.ik((self.x, self.y, z))[1])
        open_q = tuple(pts[0]) + (OPEN_J4_DEG,)
        down_q = tuple(pts[1]) + (OPEN_J4_DEG,)
        # width across the closing axis, measured in the model's frame: the finger faces are planes
        # perpendicular to the arm plane's horizontal direction, i.e. along J1
        j1 = math.radians(pts[1][0])
        a = j1 - self.th
        proj = self.pts @ np.array([math.cos(a), math.sin(a)])
        w_obj = float(proj.max() - proj.min())
        close_q = tuple(pts[1]) + (j4_for_gap(max(0.0, w_obj - squeeze_mm)),)
        lift_q = tuple(arm_ik.ik((self.x, self.y, 70.0))[1]) + (close_q[3],)
        for qq in (open_q, down_q, lift_q):
            if arm_ik.violation(qq[:3], P.RANGES) > 1e-6:
                return dict(lifted=False, why="breaks the arm's rules")
        rig.pose(open_q)
        mujoco.mj_forward(rig.m, rig.d)
        # does the open gripper at the top already hit the object? (the descent will tell)
        rig.run([open_q, down_q], seconds=[1.5])
        z_before = rig.box_pose()[3]
        rig.run([down_q, close_q], seconds=[1.2])
        rig.run([close_q, lift_q], seconds=[1.5])
        rig.run([lift_q, lift_q], seconds=[0.3])
        z = rig.box_pose()[3]
        self.clock += 12.0
        lifted = z > P.BOX_H * 1000 / 2 + 20.0
        return dict(lifted=lifted, why="" if lifted else ("knocked on the way down" if z_before > P.BOX_H * 500 + 2.0 else "slipped"),
                    width=w_obj, z=z)
