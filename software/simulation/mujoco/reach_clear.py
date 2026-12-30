"""How many random pushes does the clearance rule refuse, and where? Compares three reach checks on the same pushes:
flat (the flat world's rule), arm (joint rules only) and arm + clearance (no arm part but the finger blades near the object).
   python reach_clear.py --n 2000"""
import argparse
import math

import numpy as np

from arm_world import ArmPushEnv
from rl.push_env import PushEnv


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=2000)
    a = ap.parse_args()
    env = ArmPushEnv(5)
    rng = np.random.default_rng(1)
    rows = []
    for _ in range(a.n):
        env.reset()
        act = rng.uniform(-1, 1, 3)
        w0, w1 = env.plan(act)
        flat = PushEnv._can_reach(env, w0, w1)
        env.clear_check = False
        arm = env._can_reach(w0, w1)
        env.clear_check = True
        clr = env._can_reach(w0, w1) if arm else False
        rows.append((math.hypot(env.x, env.y), flat, arm, clr))
    R = np.array(rows, float)
    print(f"{len(R)} random pushes: flat accepts {R[:, 1].mean():.2f}, arm accepts {R[:, 2].mean():.2f}, arm + clearance accepts {R[:, 3].mean():.2f}")
    print(f"of the pushes the arm accepts, the clearance rule refuses {1 - R[R[:, 2] == 1][:, 3].mean():.2f}")
    for lo, hi in ((0, 125), (125, 150), (150, 200)):
        s = R[(R[:, 0] >= lo) & (R[:, 0] < hi) & (R[:, 2] == 1)]
        if len(s):
            print(f"  object {lo}-{hi} mm from the base: {len(s)} pushes accepted by the arm, clearance refuses {1 - s[:, 3].mean():.2f}")


if __name__ == "__main__":
    main()
