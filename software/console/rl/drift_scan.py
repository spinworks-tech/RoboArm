"""How much does each shift hurt a frozen policy?   python3 -m rl.drift_scan POLICY.npz [episodes]
Runs every shift on its own process and prints the success of the policy under each."""
import multiprocessing as mp
import sys

import numpy as np

from . import policy_np
from .push_env import PushEnv
from .shifts import SHIFTS, apply


def one(args):
    name, path, episodes, seed = args
    pol = policy_np.load(path)
    env = apply(PushEnv(seed, far_bias=0.5), name)
    wins = 0
    for _ in range(episodes):
        o, done = env.reset(), False
        while not done:
            o, r, done, info = env.step(pol(o))
        wins += info["success"]
    return name, wins / episodes


if __name__ == "__main__":
    path = sys.argv[1]
    episodes = int(sys.argv[2]) if len(sys.argv) > 2 else 200
    with mp.get_context("spawn").Pool(min(len(SHIFTS), 8)) as pool:
        res = dict(pool.map(one, [(n, path, episodes, 4242) for n in SHIFTS]))
    base = res["none"]
    for n, v in res.items():
        print(f"{n:16s} {v:.2f}  ({v - base:+.2f})", flush=True)
