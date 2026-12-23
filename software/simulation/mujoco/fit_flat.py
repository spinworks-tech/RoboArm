"""Fit the flat pushing world to the arm model: replay recorded pushes (diagnose.py --save-shadow) in the flat
world with different friction / rotation-resistance numbers and keep the best.
  python fit_flat.py shadow1.pkl [shadow2.pkl ...]"""
import itertools
import math
import pickle
import sys

import numpy as np

import arm_world  # noqa: F401  (puts console/ on the path)
from rl.push_env import PushEnv


def replay(recs, mu, rs, blade):
    pos, ang = [], []
    for r in recs:
        f = PushEnv.__new__(PushEnv)
        f.__dict__.update(x=r["start"][0], y=r["start"][1], th=r["start"][2], pts=r["pts"], rho=r["rho"] * rs, mu=mu, blade=blade)
        PushEnv._push(f, np.array(r["w0"]), np.array(r["w1"]))
        pos.append(math.hypot(f.x - r["actual"][0], f.y - r["actual"][1]))
        ang.append(abs((f.th - r["actual"][2] + math.pi) % (2 * math.pi) - math.pi))
    return np.array(pos), np.array(ang)


def loss(pos, ang):
    return float(np.mean(np.minimum(pos, 40) / 10.0 + np.minimum(ang, 1.0) / 0.2))


if __name__ == "__main__":
    recs = []
    for p in sys.argv[1:]:
        recs += pickle.load(open(p, "rb"))
    rng = np.random.default_rng(0)
    rng.shuffle(recs)
    fit, test = recs[: len(recs) * 2 // 3], recs[len(recs) * 2 // 3:]
    print(len(fit), "pushes to fit,", len(test), "to check")
    p0, a0 = replay(test, 0.3, 1.0, (9.6, 8.3))
    print(f"before (mu 0.3, rho x1.0):  position median {np.median(p0):.1f} mm, 90% {np.percentile(p0, 90):.1f};"
          f" angle median {math.degrees(np.median(a0)):.1f} deg, 90% {math.degrees(np.percentile(a0, 90)):.1f}")
    best = None
    for mu, rs in itertools.product((0.1, 0.2, 0.3, 0.45, 0.7), (1.0, 1.4, 2.0, 2.8, 4.0)):
        pos, ang = replay(fit, mu, rs, (9.6, 8.3))
        l = loss(pos, ang)
        if best is None or l < best[0]:
            best = (l, mu, rs)
        print(f"  mu {mu:.2f}  rho x{rs:.1f}  loss {l:.3f}  (median {np.median(pos):.1f} mm, {math.degrees(np.median(ang)):.1f} deg)")
    _, mu, rs = best
    pos, ang = replay(test, mu, rs, (9.6, 8.3))
    print(f"best mu {mu}, rho x{rs}; on pushes not used for the fit: position median {np.median(pos):.1f} mm, 90% {np.percentile(pos, 90):.1f};"
          f" angle median {math.degrees(np.median(ang)):.1f} deg, 90% {math.degrees(np.percentile(ang, 90)):.1f}")
