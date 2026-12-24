"""Soft actor-critic trained directly in the MuJoCo arm model, starting from a policy made in the flat world.
Collection runs on many processes (one arm model each); learning is in this process.
  python train_arm.py --init ~/.config/roboarm/push_policy_v5.pt --steps 200000 --workers 28 --out out/arm_v1.pt
The first updates only train the critic (the actor starts good, the critic starts blank)."""
from __future__ import annotations

import argparse
import multiprocessing as mp
import os
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import torch

import arm_parallel
from rl import policy_np
from rl.train import SAC, Buffer


def load_init(agent, path):
    """An actor with fewer inputs (made before the reachable-contact flags): copy it, the new inputs start at zero."""
    sd = torch.load(os.path.expanduser(path), weights_only=True)
    new = agent.actor.state_dict()
    for k, v in sd.items():
        if new[k].shape == v.shape:
            new[k] = v
        else:                                         # first layer: more input columns than before
            w = torch.zeros_like(new[k])
            w[:, :v.shape[1]] = v
            new[k] = w
    agent.actor.load_state_dict(new)


def main(a):
    torch.set_num_threads(a.threads)
    agent = SAC(a.seed)
    if a.init:
        load_init(agent, a.init)
    agent.log_alpha.data.fill_(float(np.log(a.alpha)))
    buf = Buffer(a.buffer)
    ex = ProcessPoolExecutor(a.workers, mp_context=mp.get_context("spawn"))
    t, best, t0, last_eval = 0, -1.0, time.time(), 0
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    def evaluate():
        nonlocal best
        layers = policy_np.layers_of(agent.actor)
        per = max(1, a.eval_episodes // a.workers)
        res = [f.result() for f in [ex.submit(arm_parallel.evaluate_chunk, layers, per) for _ in range(a.workers)]]
        n = per * a.workers
        wins = sum(r[0] for r in res)
        why = {}
        for r in res:
            for k, v in r[2].items():
                why[k] = why.get(k, 0) + v
        starts = [s for r in res for s in r[3]]
        far = [w for r0, w in starts if r0 >= 150]
        near = [w for r0, w in starts if r0 < 150]
        sr = wins / n
        print(f"step {t:8d}  success {sr:.2f}  far {np.mean(far) if far else float('nan'):.2f} (n={len(far)})  near "
              f"{np.mean(near) if near else float('nan'):.2f} (n={len(near)})  {why}  alpha {agent.log_alpha.exp().item():.3f}  "
              f"{time.time() - t0:.0f}s", flush=True)
        torch.save(agent.actor.state_dict(), a.out.replace(".pt", "_latest.pt"))
        if sr >= best:
            best = sr
            torch.save(agent.actor.state_dict(), a.out)

    evaluate()                                        # where the starting policy stands in the arm model
    while t < a.steps:
        layers = policy_np.layers_of(agent.actor)
        futs = [ex.submit(arm_parallel.collect, layers, a.chunk) for _ in range(a.workers)]
        for f in futs:
            O, A, R, O2, D, _, _ = f.result()
            buf.add_many(O, A, R, O2, D)
            t += len(R)
        if buf.n >= 2000:
            for _ in range(int(a.workers * a.chunk * a.utd)):
                agent.update([buf], actor_update=t > a.critic_only)
        if t // a.eval_every > last_eval or t >= a.steps:
            last_eval = t // a.eval_every
            evaluate()
    ex.shutdown()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--init", default=None)
    ap.add_argument("--steps", type=int, default=200000)
    ap.add_argument("--out", default="out/arm_v1.pt")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--workers", type=int, default=28)
    ap.add_argument("--threads", type=int, default=4)
    ap.add_argument("--chunk", type=int, default=16)
    ap.add_argument("--utd", type=float, default=0.5)
    ap.add_argument("--alpha", type=float, default=0.03)
    ap.add_argument("--critic-only", type=int, default=15000, help="pushes before the actor starts learning")
    ap.add_argument("--buffer", type=int, default=300000)
    ap.add_argument("--eval-every", type=int, default=20000)
    ap.add_argument("--eval-episodes", type=int, default=224)
    main(ap.parse_args())
