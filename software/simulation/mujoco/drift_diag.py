"""Why does an object drift away from the base? For every push of a policy in the arm model, record how the pusher approached
(arm_world.approach: direction against the outward radial, side, azimuth) and how far the object moved radially.
  python drift_diag.py --policy P.npz --episodes 100 --seed 77 [--csv out.csv]"""
import argparse
import math

import numpy as np

from arm_world import ArmPushEnv, approach
from rl import policy_np
from rl.resetter import SimHuman


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", required=True)
    ap.add_argument("--episodes", type=int, default=100)
    ap.add_argument("--seed", type=int, default=77)
    ap.add_argument("--csv", default=None)
    a = ap.parse_args()
    pol = policy_np.load(a.policy)
    world = ArmPushEnv(a.seed)
    human = SimHuman(3.0)
    rows, ends = [], []
    for ep in range(a.episodes):
        human.reset(world)
        obs, done, k = world.observe(), False, 0
        r_start = math.hypot(world.x, world.y)
        while not done:
            x0, y0 = world.x, world.y
            obs, r, done, info = world.step(pol(obs))
            k += 1
            if world.last_push is not None and info["why"] != "unreachable":
                p = approach(x0, y0, *world.last_push)
                L = float(np.hypot(*(world.last_push[1] - world.last_push[0])))
                rows.append((ep, k, r_start, math.hypot(x0, y0), math.hypot(world.x, world.y) - math.hypot(x0, y0), L,
                             p["dir_deg"], p["side_mm"], p["across_mm"], p["az_deg"]))
        ends.append((ep, r_start, info["why"], math.hypot(world.x, world.y)))
    R = np.array(rows)
    if a.csv:
        np.savetxt(a.csv, R, delimiter=",", header="ep,push,r_start,r_before,dr,length,dir_deg,side_mm,across_mm,az_deg")
    print(f"{len(R)} pushes in {a.episodes} episodes; ends {{{', '.join(f'{k}: {sum(1 for e in ends if e[2] == k)}' for k in sorted(set(e[2] for e in ends)))}}}")
    print("radial move of the object per push (mm, + = away from the base) by where the object stood before the push:")
    for lo, hi in ((0, 125), (125, 150), (150, 175), (175, 250)):
        s = R[(R[:, 3] >= lo) & (R[:, 3] < hi)]
        if len(s):
            print(f"  r {lo:3d}-{hi:3d} mm: {len(s):3d} pushes, mean {s[:, 4].mean():+5.1f}, median {np.median(s[:, 4]):+5.1f}, outward (>+3) {np.mean(s[:, 4] > 3):.0%}, "
                  f"inward (<-3) {np.mean(s[:, 4] < -3):.0%}; started on the base side {np.mean(s[:, 7] < 0):.0%}")
    print("by the push direction against the outward radial (0 = outward, 180 = inward):")
    for name, lo, hi in (("outward  (|d| < 60)", 0, 60), ("sideways (60-120)", 60, 120), ("inward   (> 120)", 120, 181)):
        s = R[(np.abs(R[:, 6]) >= lo) & (np.abs(R[:, 6]) < hi)]
        if len(s):
            f = s[s[:, 3] >= 150]
            print(f"  {name}: {len(s):3d} pushes, mean radial move {s[:, 4].mean():+5.1f} mm; at r >= 150: {len(f)} pushes, mean {f[:, 4].mean() if len(f) else float('nan'):+5.1f}")
    print("by the side the pusher started on (along the radial), at r >= 150:")
    f = R[R[:, 3] >= 150]
    for name, m in (("base side", f[:, 7] < 0), ("far side", f[:, 7] >= 0)):
        s = f[m]
        if len(s):
            print(f"  {name}: {len(s):3d} pushes, mean radial move {s[:, 4].mean():+5.1f} mm, mean direction {np.abs(s[:, 6]).mean():.0f} deg from outward")
    lost = [e for e in ends if e[2] == "lost"]
    for ep, r0, why, rf in lost:
        s = R[R[:, 0] == ep]
        print(f"  lost ep {ep}: started {r0:.0f} mm, ended {rf:.0f} mm; pushes (dir deg, side mm, dr mm): " + ", ".join(f"({q[6]:+.0f}, {q[7]:+.0f}, {q[4]:+.0f})" for q in s))


if __name__ == "__main__":
    main()
