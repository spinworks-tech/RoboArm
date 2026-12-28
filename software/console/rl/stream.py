"""A streaming learner for the push task: it learns from every push as it happens, one sample at a time,
with no replay buffer and no batches (Elsayed, Vasan, Mahmood 2024, "Streaming Deep RL Finally Works": StreamAC(lambda)).

What makes one-sample deep RL stable there, and is done here:
  * eligibility traces (TD(lambda)) instead of a buffer,
  * ObGD: the step is made smaller whenever trace x error would overshoot,
  * layer-norm in every hidden layer and a sparse start (90 % of the weights zero),
  * the observations are normalised and the reward is scaled while learning, never from a stored dataset.
Also here, to see whether a long stream keeps its ability to learn (loss of plasticity): the share of dead units
and the effective rank of the last hidden layer, logged every report. And a drift switch: halfway through, the
world changes (friction), and we watch whether the success comes back.

  python3 -m rl.stream --steps 100000 --out stream.pt
"""
from __future__ import annotations

import argparse
import math
import time

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

from .push_env import OBS_DIM, PushEnv


def sparse_init(layer, sparsity=0.9):
    fan_in = layer.in_features
    scale = 1.0 / math.sqrt(fan_in)
    with torch.no_grad():
        w = torch.empty_like(layer.weight).uniform_(-scale, scale)
        keep = max(1, int(round((1 - sparsity) * fan_in)))
        for i in range(w.shape[0]):
            mask = torch.zeros(fan_in)
            mask[torch.randperm(fan_in)[:keep]] = 1.0
            w[i] *= mask
        layer.weight.copy_(w)
        layer.bias.zero_()


class Net(nn.Module):
    def __init__(self, n_in, n_out, hidden=128):
        super().__init__()
        self.l1, self.l2, self.out = nn.Linear(n_in, hidden), nn.Linear(hidden, hidden), nn.Linear(hidden, n_out)
        for l in (self.l1, self.l2, self.out):
            sparse_init(l)

    def features(self, x):
        h = F.leaky_relu(F.layer_norm(self.l1(x), (self.l1.out_features,)))
        return F.leaky_relu(F.layer_norm(self.l2(h), (self.l2.out_features,)))

    def forward(self, x):
        return self.out(self.features(x))


class Running:
    """Running mean and variance (Welford), for the observations and for the scale of the reward."""

    def __init__(self, n):
        self.n, self.mean, self.m2 = 0, np.zeros(n), np.zeros(n)

    def add(self, x):
        self.n += 1
        d = x - self.mean
        self.mean += d / self.n
        self.m2 += d * (x - self.mean)

    @property
    def std(self):
        return np.sqrt(self.m2 / max(self.n - 1, 1)) + 1e-6 if self.n > 1 else np.ones_like(self.mean)


class ObGD:
    """Eligibility trace over a net's parameters and the overshoot-bounded step."""

    def __init__(self, net, lr, kappa, gamma, lam):
        self.params = list(net.parameters())
        self.z = [torch.zeros_like(p) for p in self.params]
        self.lr, self.kappa, self.decay = lr, kappa, gamma * lam

    def add_grad(self):
        for z, p in zip(self.z, self.params):
            z.mul_(self.decay).add_(p.grad)
            p.grad = None

    def step(self, delta):
        dbar = max(abs(delta), 1.0)
        m = self.lr * self.kappa * dbar * sum(float(z.abs().sum()) for z in self.z)
        lr = self.lr / max(m, 1.0)
        with torch.no_grad():
            for z, p in zip(self.z, self.params):
                p.add_(z, alpha=lr * delta)

    def reset(self):
        for z in self.z:
            z.zero_()


class StreamAC:
    def __init__(self, seed=0, lr=1.0, gamma=0.95, lam=0.8, kappa_critic=2.0, kappa_actor=3.0, entropy=0.01,
                 hidden=128, center=False):
        torch.manual_seed(seed)
        self.gamma, self.entropy, self.center = gamma, entropy, center
        self.actor, self.critic = Net(OBS_DIM, 6, hidden), Net(OBS_DIM, 1, hidden)
        self.ta = ObGD(self.actor, lr, kappa_actor, gamma, lam)
        self.tc = ObGD(self.critic, lr, kappa_critic, gamma, lam)
        self.obs_stat = Running(OBS_DIM)
        self.ret_stat = Running(1)
        self.ret = 0.0
        self.rbar = 0.0                 # average reward, for centering
        self.recent = []

    # ----- helpers -----
    def norm(self, o):
        self.obs_stat.add(o.astype(np.float64))
        return self.prep(o)

    def prep(self, o):
        return torch.tensor(np.clip((o - self.obs_stat.mean) / self.obs_stat.std, -10, 10), dtype=torch.float32)

    def dist(self, x):
        out = self.actor(x)
        return out[:3], F.softplus(out[3:]) + 1e-3

    def act(self, x, deterministic=False):
        with torch.no_grad():
            mu, sd = self.dist(x)
            a = mu if deterministic else mu + sd * torch.randn(3)
        return a.numpy()

    # ----- one step of learning -----
    def learn(self, x, a, r, x2, terminal, done):
        # reward scale: divide by the running std of the discounted return
        self.ret = self.ret * self.gamma + r
        self.ret_stat.add(np.array([self.ret]))
        r = r / float(self.ret_stat.std[0])
        if self.center:
            r_c = r - self.rbar
        else:
            r_c = r
        v = self.critic(x)[0]
        with torch.no_grad():
            v2 = 0.0 if terminal else float(self.critic(x2)[0])
        delta = r_c + self.gamma * v2 - float(v)
        if self.center:
            self.rbar += 0.001 * delta
        v.backward()
        self.tc.add_grad()
        mu, sd = self.dist(x)
        logp = torch.distributions.Normal(mu, sd).log_prob(torch.tensor(a, dtype=torch.float32)).sum()
        logp.backward()
        self.ta.add_grad()
        self.tc.step(delta)
        self.ta.step(delta)
        if self.entropy > 0:                                # keep exploring: a small push towards a wider policy
            mu, sd = self.dist(x)
            (torch.log(sd).sum()).backward()
            with torch.no_grad():
                for p in self.ta.params:
                    if p.grad is not None:
                        p.add_(p.grad, alpha=self.entropy * self.ta.lr * 0.01)
                        p.grad = None
        if done:
            self.ta.reset()
            self.tc.reset()
            self.ret = 0.0

    # ----- plasticity -----
    def plasticity(self, obs_batch):
        """Share of dead units and the effective rank of the last hidden layer of the actor, on recent observations."""
        with torch.no_grad():
            X = torch.stack([self.prep(o) for o in obs_batch])
            H = self.actor.features(X)
            dead = float((H.std(0) < 1e-4).float().mean())
            s = torch.linalg.svdvals(H - H.mean(0))
            p = s / s.sum().clamp_min(1e-9)
            srank = float(torch.exp(-(p * torch.log(p.clamp_min(1e-12))).sum()))
        return dead, srank


def evaluate(agent, episodes, seed, **env_kw):
    env = PushEnv(seed, **env_kw)
    wins = 0
    for _ in range(episodes):
        o, done = env.reset(), False
        while not done:
            o, r, done, info = env.step(agent.act(agent.prep(o), deterministic=True))
        wins += info["success"]
    return wins / episodes


def run(steps, seed, report, drift_at, far_bias, center, out, **hp):
    agent = StreamAC(seed, center=center, **hp)
    env = PushEnv(seed, far_bias=far_bias)
    obs, t0 = env.reset(), time.time()
    wins, eps, hist, keep = 0, 0, [], []
    best = -1.0
    for step in range(1, steps + 1):
        if drift_at and step == drift_at:
            env.mu_range = (0.6, 1.2)                      # a much grippier table: pushes now move the object less
            print(f"--- drift at step {step}: friction 0.05-0.5 -> 0.6-1.2")
        x = agent.norm(obs)
        a = agent.act(x)
        obs2, r, done, info = env.step(np.clip(a, -1, 1))
        terminal = info["why"] in ("grasp", "lost", "out of pushes")
        agent.learn(x, a, r, agent.prep(obs2), terminal, done)
        keep.append(obs)
        keep = keep[-256:]
        obs = obs2
        if done:
            eps += 1
            wins += info["success"]
            hist.append(info["success"])
            obs = env.reset()
        if step % report == 0:
            dead, srank = agent.plasticity(keep)
            recent = np.mean(hist[-300:]) if hist else 0.0
            ev = evaluate(agent, 200, 1000 + seed, mu_range=env.mu_range)
            if out:
                snap = dict(actor=agent.actor.state_dict(), critic=agent.critic.state_dict(), mean=agent.obs_stat.mean, std=agent.obs_stat.std, step=step, eval=ev)
                torch.save(snap, out.replace('.pt', '_latest.pt'))
                if ev >= best:
                    best = ev
                    torch.save(snap, out.replace('.pt', '_best.pt'))
            print(f"step {step:7d}  stream success (last 300 eps) {recent:.2f}  eval {ev:.2f}  dead units {dead:.2f}  "
                  f"effective rank {srank:.1f}  {step / (time.time() - t0):.0f} steps/s", flush=True)
    if out:
        torch.save(dict(actor=agent.actor.state_dict(), critic=agent.critic.state_dict(),
                        mean=agent.obs_stat.mean, std=agent.obs_stat.std), out)
    return agent


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=100000)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--report", type=int, default=5000)
    ap.add_argument("--drift-at", type=int, default=0, help="step at which friction jumps (0: never)")
    ap.add_argument("--far-bias", type=float, default=0.5)
    ap.add_argument("--center", action="store_true", help="reward centering")
    ap.add_argument("--lr", type=float, default=1.0)
    ap.add_argument("--gamma", type=float, default=0.95)
    ap.add_argument("--lam", type=float, default=0.8)
    ap.add_argument("--kappa-critic", type=float, default=2.0)
    ap.add_argument("--kappa-actor", type=float, default=3.0)
    ap.add_argument("--entropy", type=float, default=0.01)
    ap.add_argument("--hidden", type=int, default=128)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    torch.set_num_threads(1)
    run(a.steps, a.seed, a.report, a.drift_at, a.far_bias, a.center, a.out, lr=a.lr, gamma=a.gamma, lam=a.lam,
        kappa_critic=a.kappa_critic, kappa_actor=a.kappa_actor, entropy=a.entropy, hidden=a.hidden)
