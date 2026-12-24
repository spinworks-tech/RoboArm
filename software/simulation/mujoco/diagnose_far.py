"""Why does the arm model do worse than the flat world for objects far from the base?
Runs a policy on starts 150-175 mm out (and, for comparison, near ones), one push at a time, and records for every push
whether the contact was moved to a reachable one (snap), whether the push was shortened to fit, and how far the flat
world's prediction is from what the arm model did. Light on the machine: one process, no video.
  python diagnose_far.py --policy ~/.config/roboarm/push_policy_v5.npz --episodes 60"""
from __future__ import annotations

import argparse
import math
import os

import numpy as np

from arm_world import ArmPushEnv
from rl import policy_np
from rl.resetter import SimHuman


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def main(a):
    pol = policy_np.load(os.path.expanduser(a.policy))
    rows, eps = [], []
    for name, bias in (("far", 1.0), ("near", 0.0)):
        w = ArmPushEnv(a.seed, far_bias=bias)
        w.shadow = []
        h = SimHuman(3.0)
        for ep in range(a.episodes):
            h.reset(w)
            while name == "near" and math.hypot(w.x, w.y) >= 150:      # near group: starts 95-150 only
                h.reset(w)
            o, d, k = w.observe(), False, 0
            r0 = math.hypot(w.x, w.y)
            while not d:
                n0, r_before = len(w.shadow), math.hypot(w.x, w.y)
                gap0 = w.gap()
                act = pol(o)
                o, r, d, info = w.step(act)
                k += 1
                row = dict(group=name, ep=ep, k=k, r_before=r_before, snapped=w.snapped, fit=w.fit_fraction,
                           refused=info["why"] == "unreachable", dgap=gap0 - w.gap(), r_after=math.hypot(w.x, w.y))
                if len(w.shadow) > n0:
                    s = w.shadow[-1]
                    row.update(pos_err=math.hypot(s["pred"][0] - s["actual"][0], s["pred"][1] - s["actual"][1]),
                               ang_err=abs(wrap(s["pred"][2] - s["actual"][2])),
                               mv_flat=math.hypot(s["pred"][0] - s["start"][0], s["pred"][1] - s["start"][1]),
                               mv_arm=math.hypot(s["actual"][0] - s["start"][0], s["actual"][1] - s["start"][1]),
                               turn_flat=abs(wrap(s["pred"][2] - s["start"][2])), turn_arm=abs(wrap(s["actual"][2] - s["start"][2])))
                rows.append(row)
            eps.append(dict(group=name, ep=ep, why=info["why"], pushes=k, r0=r0))
    for g in ("far", "near"):
        E = [e for e in eps if e["group"] == g]
        R = [r for r in rows if r["group"] == g]
        print(f"\n== {g} starts: {len(E)} episodes, success {np.mean([e['why'] == 'grasp' for e in E]):.2f}, "
              f"lost {sum(e['why'] == 'lost' for e in E)}, out of pushes {sum(e['why'] == 'out of pushes' for e in E)}, "
              f"pushes {len(R)}")
        P = [r for r in R if "pos_err" in r]
        print(f"   pushes snapped to another contact: {np.mean([r['snapped'] for r in R]):.2f}   shortened to fit: "
              f"{np.mean([r['fit'] not in (0.0, 1.0) for r in R]):.2f}   refused: {np.mean([r['refused'] for r in R]):.2f}")
        print(f"   flat vs arm: position error median {np.median([r['pos_err'] for r in P]):.1f} mm, angle {np.degrees(np.median([r['ang_err'] for r in P])):.1f} deg; "
              f"object moved {np.mean([r['mv_flat'] for r in P]):.1f} (flat) vs {np.mean([r['mv_arm'] for r in P]):.1f} mm (arm); "
              f"turned {np.degrees(np.mean([r['turn_flat'] for r in P])):.1f} vs {np.degrees(np.mean([r['turn_arm'] for r in P])):.1f} deg")
        for lab, sel in (("snapped", lambda r: r["snapped"]), ("not snapped", lambda r: not r["snapped"] and "pos_err" in r)):
            Q = [r for r in P if sel(r)]
            if Q:
                print(f"   {lab:12s} n={len(Q):3d}  pos err {np.median([r['pos_err'] for r in Q]):.1f} mm  ang err {np.degrees(np.median([r['ang_err'] for r in Q])):.1f} deg  "
                      f"gap closed {np.mean([r['dgap'] for r in Q]):+.1f} mm  object moved out by {np.mean([r['r_after'] - r['r_before'] for r in Q]):+.1f} mm")
        out = [r for r in R if r["r_after"] - r["r_before"] > 8]
        print(f"   pushes that moved the object >8 mm further out: {len(out)} of {len(R)}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", default="~/.config/roboarm/push_policy_v5.npz")
    ap.add_argument("--episodes", type=int, default=60)
    ap.add_argument("--seed", type=int, default=21)
    main(ap.parse_args())
