"""Harder checks of a trained policy than the training world: python3 -m rl.stress [policy.pt]"""
import os
import sys

import torch

from .baselines import evaluate, heuristic_policy, random_policy
from .train import Actor, learned_policy

CASES = {
    "same as training (fresh seed)": {},
    "friction 0.05-1.0": dict(mu_range=(0.05, 1.0)),
    "mass spread 0.5-1.6": dict(rho_range=(0.5, 1.6)),
    "camera noise 4 mm / 0.15 rad": dict(noise=(4.0, 0.15)),
    "longer objects (up to 90 mm)": dict(long_max=90.0),
    "all of these together": dict(mu_range=(0.05, 1.0), rho_range=(0.5, 1.6), noise=(4.0, 0.15), long_max=90.0),
}

if __name__ == "__main__":
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser("~/.config/roboarm/push_policy.pt")
    actor = Actor()
    actor.load_state_dict(torch.load(path))
    pol = learned_policy(actor)
    print(f"{'case':36s} {'learned':>8s} {'rule':>6s} {'random':>7s}")
    for name, kw in CASES.items():
        out = [evaluate(p, 400, seed=777, **kw)[0] for p in (pol, heuristic_policy, random_policy)]
        print(f"{name:36s} {out[0]:8.2f} {out[1]:6.2f} {out[2]:7.2f}")
