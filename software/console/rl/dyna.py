"""Dyna: practise in an imagined world made by the learned push model, so far fewer real pushes are needed.

A policy (the SAC one, copied into the streaming learner) is trained in ModelEnv: the pushing world where what a push does
comes from the learned model (rl/push_model.py), not from the physics. Every round a few real pushes are done in the changed
world, the model is refreshed with them, and the policy practises tens of thousands of imagined pushes. A control agent gets
the same real pushes and learns from them directly (no imagination).

    python3 -m rl.dyna prepare --policy P.npz --out DIR/agent0.pt
    python3 -m rl.dyna run --pre DIR --agent DIR/agent0.pt --shift turn_hard --seed 0 --out result.json
"""
import argparse
import copy
import json
import os
import time

import numpy as np
import torch

from . import policy_np
from .push_env import PUSH_MAX, PushEnv
from .push_model import BASE, PushModel, base_obs, collect, moved
from .shifts import apply as apply_shift
from .stream import StreamAC, evaluate, run

OBS_NOISE = np.array([2.1, 2.1, 0.057])        # what the camera noise alone adds to a measured change (mm, mm, rad)


class ModelEnv(PushEnv):
    """The pushing world where a push's effect is the model's guess (a random ensemble member's, plus noise as big as it was wrong)."""

    def __init__(self, model, resid, seed=None, **kw):
        kw.setdefault("gain", False)
        super().__init__(seed, **kw)
        self.model, self.resid = model, np.asarray(resid, float)

    def _push(self, w0, w1):
        a = np.array(self.executed, float)
        a[2] = np.clip((float(np.hypot(*(np.asarray(w1) - np.asarray(w0)))) - self.push_min) / (PUSH_MAX - self.push_min) * 2 - 1, -1, 1)
        f = np.concatenate([base_obs(self, self.x, self.y, self.th), a])[None]
        D = self.model.predict(f)[:, 0]
        d = D[self.rng.integers(len(D))] + self.rng.normal(0.0, 1.0, 3) * self.resid
        self.x, self.y, self.th = moved((self.x, self.y, self.th), d)


def residual(model, X, Y):
    """How wrong the model is per number, with the camera's own noise taken out (it is added again when the world is observed)."""
    d = model.predict(X).mean(0) - np.asarray(Y) * np.array([20.0, 20.0, 0.5])
    s2 = (d ** 2).mean(0)                          # root mean square: a steady bias counts as error too
    return np.sqrt(np.maximum(s2 - OBS_NOISE ** 2, 0.0))


def practise(agent, env, steps, critic_only=0):
    """Streaming learning for `steps` pushes in env (real or imagined). -> success rate of the episodes finished."""
    obs, wins, eps = env.reset(), 0, 0
    agent.actor_on = critic_only == 0
    for step in range(1, steps + 1):
        if critic_only and step == critic_only + 1:
            agent.actor_on = True
        x = agent.norm(obs)
        a = agent.act(x)
        obs2, r, done, info = env.step(np.clip(a, -1, 1))
        agent.learn(x, a, r, agent.prep(obs2), info["why"] in ("grasp", "lost", "out of pushes"), done)
        obs = obs2
        if done:
            eps += 1
            wins += info["success"]
            obs = env.reset()
    return wins / max(eps, 1)


def prepare(a):
    agent = run(a.steps, a.seed, a.steps, 0, 0.5, False, None, init=os.path.expanduser(a.policy), critic_only=a.steps,
                entropy=0.0, kappa_actor=a.kappa_actor)
    torch.save(agent, a.out)


def dyna(a):
    rng = np.random.default_rng(a.seed)
    base = torch.load(a.agent, weights_only=False)
    dy, ctl = copy.deepcopy(base), copy.deepcopy(base)
    d = np.load(os.path.join(a.pre, "data.npz"))
    X0, Y0 = d["X"], d["Y"]
    model = PushModel(seed=a.seed)
    model.load(os.path.join(a.pre, "model.pt"))
    resid = residual(model, X0[:3000], Y0[:3000])
    real = apply_shift(PushEnv(a.seed + 11, far_bias=0.5), a.shift)
    ctl_env = apply_shift(PushEnv(a.seed + 31, far_bias=0.5), a.shift)

    def score(agent):
        return evaluate(agent, a.eval_eps, 900 + a.seed, shift=a.shift, far_bias=0.5)

    log, Xn, Yn, pushes, t0 = [], [], [], 0, time.time()
    s = score(dy)
    log.append(dict(pushes=0, dyna=s, control=s))
    print(f"real pushes 0: both agents {s:.2f} ({a.shift})", flush=True)
    for rnd in range(1, a.rounds + 1):
        X, Y = collect(real, a.real_per_round, rng, lambda o: dy.act(dy.prep(o), True), 0.3, 0.8)
        Xn += list(X)
        Yn += list(Y)
        pushes += a.real_per_round
        resid = residual(model, X, Y)                  # how wrong the model is on pushes it has not seen yet
        model.fit(X0, Y0, a.model_steps, 64, rng, new=(Xn, Yn))
        menv = ModelEnv(model, resid, a.seed + 100 + rnd, far_bias=0.5, long_max=real.long_max)
        imagined = practise(dy, menv, a.imag_steps)
        practise(ctl, ctl_env, a.real_per_round)
        sd, sc = score(dy), score(ctl)
        log.append(dict(pushes=pushes, dyna=sd, control=sc, imagined_success=imagined, resid=resid.tolist()))
        print(f"real pushes {pushes:4d}: dyna {sd:.2f}  control (same real pushes, no imagination) {sc:.2f}  "
              f"success inside the imagined world {imagined:.2f}  model off by {resid.round(2).tolist()}  ({time.time() - t0:.0f} s)", flush=True)
        if a.out:
            json.dump(log, open(a.out, "w"))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("prepare")
    p.add_argument("--policy", required=True)
    p.add_argument("--steps", type=int, default=20000)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--kappa-actor", type=float, default=12.0)
    p.add_argument("--out", required=True)
    q = sub.add_parser("run")
    q.add_argument("--pre", required=True)
    q.add_argument("--agent", required=True)
    q.add_argument("--shift", default="turn_hard")
    q.add_argument("--seed", type=int, default=0)
    q.add_argument("--rounds", type=int, default=5)
    q.add_argument("--real-per-round", type=int, default=100)
    q.add_argument("--imag-steps", type=int, default=20000)
    q.add_argument("--model-steps", type=int, default=800)
    q.add_argument("--eval-eps", type=int, default=150)
    q.add_argument("--out", default=None)
    args = ap.parse_args()
    prepare(args) if args.cmd == "prepare" else dyna(args)
