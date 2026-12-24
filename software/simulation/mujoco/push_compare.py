"""Far pushes one by one: where does the flat world's prediction differ from the arm model, and in which way?
Errors are split along the push, across it, and in the turn, and grouped by the push's direction relative to the base
(inward / sideways / outward) and by distance. One process, no video.
  python push_compare.py --policy ~/.config/roboarm/push_policy_v6.npz --episodes 60"""
from __future__ import annotations

import argparse
import math
import os
import pickle

import numpy as np

from arm_world import ArmPushEnv
from rl import policy_np
from rl.resetter import SimHuman


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def collect(a):
    pol = policy_np.load(os.path.expanduser(a.policy))
    w = ArmPushEnv(a.seed, far_bias=a.far_bias)
    w.shadow = []
    h = SimHuman(3.0)
    for ep in range(a.episodes):
        h.reset(w)
        o, d = w.observe(), False
        while not d:
            o, r, d, info = w.step(pol(o))
    return w.shadow


def analyse(rows):
    out = []
    for s in rows:
        w0, w1 = np.array(s["w0"]), np.array(s["w1"])
        dvec = (w1 - w0) / max(np.hypot(*(w1 - w0)), 1e-6)
        nvec = np.array([-dvec[1], dvec[0]])
        sx, sy, sth = s["start"]
        r = math.hypot(sx, sy)
        rad = np.array([sx, sy]) / r
        pa = np.array(s["pred"][:2]) - np.array([sx, sy])
        aa = np.array(s["actual"][:2]) - np.array([sx, sy])
        out.append(dict(r=r, radial=float(dvec @ rad), L=float(np.hypot(*(w1 - w0))),
                        pred_along=float(pa @ dvec), act_along=float(aa @ dvec),
                        pred_lat=float(pa @ nvec), act_lat=float(aa @ nvec),
                        pred_turn=math.degrees(wrap(s["pred"][2] - sth)), act_turn=math.degrees(wrap(s["actual"][2] - sth)),
                        pos_err=float(np.hypot(*(pa - aa)))))
    return out


def report(R):
    def line(name, Q):
        if len(Q) < 5:
            return
        g = lambda k: np.array([q[k] for q in Q])
        sgn = np.sign(g("pred_turn")) == np.sign(g("act_turn"))
        print(f"  {name:26s} n={len(Q):3d}  along-push moved {g('pred_along').mean():5.1f} flat vs {g('act_along').mean():5.1f} arm | "
              f"sideways {np.abs(g('pred_lat')).mean():4.1f} vs {np.abs(g('act_lat')).mean():4.1f} | turn {np.abs(g('pred_turn')).mean():4.1f} vs "
              f"{np.abs(g('act_turn')).mean():4.1f} deg, same direction {sgn.mean():.2f} | position error {np.median(g('pos_err')):.1f} mm")
    print(f"{len(R)} pushes")
    far = [q for q in R if q["r"] >= 150]
    near = [q for q in R if q["r"] < 150]
    for lab, Q in (("far (>=150 mm)", far), ("near", near)):
        print(lab)
        line("all", Q)
        line("inward (towards base)", [q for q in Q if q["radial"] < -0.5])
        line("sideways", [q for q in Q if abs(q["radial"]) <= 0.5])
        line("outward (away from base)", [q for q in Q if q["radial"] > 0.5])
        line("short push (<12 mm)", [q for q in Q if q["L"] < 12])
        line("long push (>=25 mm)", [q for q in Q if q["L"] >= 25])


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", default="~/.config/roboarm/push_policy_v6.npz")
    ap.add_argument("--episodes", type=int, default=60)
    ap.add_argument("--seed", type=int, default=21)
    ap.add_argument("--far-bias", type=float, default=1.0)
    ap.add_argument("--save", default=None)
    ap.add_argument("--load", default=None)
    a = ap.parse_args()
    rows = pickle.load(open(a.load, "rb")) if a.load else collect(a)
    if a.save:
        pickle.dump(rows, open(a.save, "wb"))
    report(analyse(rows))
