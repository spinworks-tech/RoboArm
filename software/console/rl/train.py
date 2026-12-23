"""Soft actor-critic on the planar pushing world (CPU, small networks, one process).
    python3 -m rl.train --steps 60000 --out ~/.config/roboarm/push_policy.pt
One env step = one push, so 60k steps is 60k pushes (~10 minutes here)."""
import argparse
import os
import time

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

from .baselines import evaluate, heuristic_policy
from .push_env import OBS_DIM, PushEnv

GAMMA, TAU, LR, BATCH, HID = 0.95, 0.01, 3e-4, 256, 128


def mlp(i, o):
    return nn.Sequential(nn.Linear(i, HID), nn.ReLU(), nn.Linear(HID, HID), nn.ReLU(), nn.Linear(HID, o))


class Actor(nn.Module):
    def __init__(self):
        super().__init__()
        self.net = mlp(OBS_DIM, 6)

    def forward(self, o, deterministic=False):
        mu, ls = self.net(o).chunk(2, -1)
        ls = ls.clamp(-5, 1.5)
        u = mu if deterministic else mu + torch.randn_like(mu) * ls.exp()
        a = torch.tanh(u)
        logp = (-0.5 * ((u - mu) / ls.exp()) ** 2 - ls - 0.9189385).sum(-1) - torch.log(1 - a * a + 1e-6).sum(-1)
        return a, logp


class Critic(nn.Module):
    def __init__(self):
        super().__init__()
        self.q1, self.q2 = mlp(OBS_DIM + 3, 1), mlp(OBS_DIM + 3, 1)

    def forward(self, o, a):
        x = torch.cat([o, a], -1)
        return self.q1(x).squeeze(-1), self.q2(x).squeeze(-1)


def act(actor, obs, deterministic=True):
    with torch.no_grad():
        return actor(torch.as_tensor(obs).unsqueeze(0), deterministic)[0][0].numpy()


def learned_policy(actor):
    return lambda env, rng: act(actor, env.observe_clean() if hasattr(env, "observe_clean") else env.observe())


class SAC:
    """Soft actor-critic with a replay buffer. update() draws from `buffers` (list of Buffer) evenly."""

    def __init__(self, seed=0, lr=LR):
        torch.manual_seed(seed)
        torch.set_num_threads(4)
        self.actor, self.critic, self.targ = Actor(), Critic(), Critic()
        self.targ.load_state_dict(self.critic.state_dict())
        self.log_alpha = torch.tensor(np.log(0.2), requires_grad=True)
        self.oa = torch.optim.Adam(self.actor.parameters(), lr)
        self.oc = torch.optim.Adam(self.critic.parameters(), lr)
        self.ol = torch.optim.Adam([self.log_alpha], lr)
        self.rng = np.random.default_rng(seed)

    def update(self, buffers, actor_update=True):
        parts = [b.sample(self.rng, BATCH // len(buffers)) for b in buffers if b.n > 0]
        o, a_, r_, o2_, d_ = (torch.as_tensor(np.concatenate([p[i] for p in parts])) for i in range(5))
        alpha = self.log_alpha.exp().detach()
        with torch.no_grad():
            a2, lp2 = self.actor(o2_)
            q1t, q2t = self.targ(o2_, a2)
            y = r_ + GAMMA * (1 - d_) * (torch.min(q1t, q2t) - alpha * lp2)
        q1, q2 = self.critic(o, a_)
        lc = F.mse_loss(q1, y) + F.mse_loss(q2, y)
        self.oc.zero_grad(); lc.backward(); self.oc.step()
        if actor_update:
            an, lp = self.actor(o)
            q1n, q2n = self.critic(o, an)
            la = (alpha * lp - torch.min(q1n, q2n)).mean()
            self.oa.zero_grad(); la.backward(); self.oa.step()
            ll = -(self.log_alpha * (lp.detach() - 3.0 * 0.5).mean())          # target entropy: -1.5
            self.ol.zero_grad(); ll.backward(); self.ol.step()
        with torch.no_grad():
            for p, pt in zip(self.critic.parameters(), self.targ.parameters()):
                pt.mul_(1 - TAU).add_(TAU * p)


class Buffer:
    def __init__(self, cap):
        self.cap, self.n, self.i = cap, 0, 0
        self.O, self.A = np.zeros((cap, OBS_DIM), np.float32), np.zeros((cap, 3), np.float32)
        self.R, self.D = np.zeros(cap, np.float32), np.zeros(cap, np.float32)
        self.O2 = np.zeros((cap, OBS_DIM), np.float32)

    def add(self, o, a, r, o2, d):
        i = self.i % self.cap
        self.O[i], self.A[i], self.R[i], self.O2[i], self.D[i] = o, a, r, o2, d
        self.i += 1
        self.n = min(self.i, self.cap)

    def sample(self, rng, k):
        idx = rng.integers(0, self.n, k)
        return self.O[idx], self.A[idx], self.R[idx], self.O2[idx], self.D[idx]


def terminal(info):
    return float(info["why"] in ("grasp", "lost"))


def train(steps, out, seed=0, eval_every=5000, log=print, guide=0.25):
    rng = np.random.default_rng(seed)
    env = PushEnv(seed)
    agent = SAC(seed)
    buf = Buffer(min(steps, 300000))
    obs, done, t0, best = env.reset(), False, time.time(), -1.0
    for t in range(steps):
        # the first pushes follow the hand-made rule part of the time, so the buffer holds some successes
        if t < 3000:
            a = heuristic_policy(env, rng) if rng.random() < guide else rng.uniform(-1, 1, 3)
        else:
            a = act(agent.actor, obs, deterministic=False)
        o2, r, done, info = env.step(a)
        buf.add(obs, a, r, o2, terminal(info))
        obs = env.reset() if done else o2
        if t >= 1000:
            agent.update([buf])
        if (t + 1) % eval_every == 0:
            sr, used, why = evaluate(learned_policy(agent.actor), 200, seed=1000)
            log(f"step {t + 1:7d}  success {sr:.2f}  pushes {used:.1f}  {why}  alpha {agent.log_alpha.exp().item():.3f}  {time.time() - t0:.0f}s")
            if sr >= best:
                best = sr
                os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
                torch.save(agent.actor.state_dict(), out)
    return agent.actor


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=60000)
    ap.add_argument("--out", default=os.path.expanduser("~/.config/roboarm/push_policy.pt"))
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    train(a.steps, a.out, a.seed)
