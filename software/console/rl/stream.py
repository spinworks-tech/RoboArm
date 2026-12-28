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
import os
import time

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

from .push_env import OBS_DIM, PushEnv
from .shifts import apply as apply_shift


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
        self.actor_on = True            # False: only the critic learns (warm-up, or a frozen actor as a control)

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
        self.tc.step(delta)
        if self.actor_on:
            mu, sd = self.dist(x)
            logp = torch.distributions.Normal(mu, sd).log_prob(torch.tensor(a, dtype=torch.float32)).sum()
            logp.backward()
            self.ta.add_grad()
            self.ta.step(delta)
        if self.actor_on and self.entropy > 0:                                # keep exploring: a small push towards a wider policy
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

    # ----- start from a finished policy (the SAC one) -----
    def distill(self, teacher, env_kw, states=40000, epochs=30, sd0=0.15, seed=0):
        """Copy the teacher (a function obs -> action in [-1, 1]) into the actor: its mean follows the teacher on states the
        teacher visits (with some noise in what it does, for variety), its spread starts at sd0."""
        env = PushEnv(seed + 500, **env_kw)
        rng = np.random.default_rng(seed)
        O, A = [], []
        obs = env.reset()
        while len(O) < states:
            O.append(obs)
            a_t = teacher(obs)
            A.append(a_t)
            obs, r, done, info = env.step(np.clip(a_t + rng.normal(0, 0.15, 3), -1, 1))
            if done:
                obs = env.reset()
        for o in O:
            self.obs_stat.add(o.astype(np.float64))
        X = torch.stack([self.prep(o) for o in O])
        Y = torch.tensor(np.array(A), dtype=torch.float32)
        sd_raw = float(np.log(np.expm1(sd0 - 1e-3)))                   # softplus^-1
        opt = torch.optim.Adam(self.actor.parameters(), 1e-3)
        n = len(X)
        for ep in range(epochs):
            perm = torch.randperm(n)
            tot = 0.0
            for i in range(0, n, 256):
                idx = perm[i:i + 256]
                out = self.actor(X[idx])
                loss = F.mse_loss(out[:, :3], Y[idx]) + 0.1 * F.mse_loss(out[:, 3:], torch.full_like(out[:, 3:], sd_raw))
                opt.zero_grad(); loss.backward(); opt.step()
                tot += float(loss) * len(idx)
        return tot / n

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


def evaluate(agent, episodes, seed, shift="none", **env_kw):
    env = apply_shift(PushEnv(seed, **env_kw), shift)
    wins = 0
    for _ in range(episodes):
        o, done = env.reset(), False
        while not done:
            o, r, done, info = env.step(agent.act(agent.prep(o), deterministic=True))
        wins += info["success"]
    return wins / episodes


def evaluate_fn(policy, episodes, seed, shift="none", **env_kw):
    env = apply_shift(PushEnv(seed, **env_kw), shift)
    wins = 0
    for _ in range(episodes):
        o, done = env.reset(), False
        while not done:
            o, r, done, info = env.step(policy(o))
        wins += info["success"]
    return wins / episodes


def run(steps, seed, report, drift_at, far_bias, center, out, init=None, critic_only=0, freeze=False, distill_states=15000, drift_kind="friction_high", **hp):
    agent = StreamAC(seed, center=center, **hp)
    env = PushEnv(seed, far_bias=far_bias)
    if init:
        from . import policy_np
        teacher = policy_np.load(os.path.expanduser(init))
        print(f"teacher (flat world, 200 eps): {evaluate_fn(teacher, 200, 1000 + seed):.2f}", flush=True)
        loss = agent.distill(teacher, dict(far_bias=far_bias), states=distill_states, seed=seed)
        print(f"copied into the streaming actor (loss {loss:.4f}): {evaluate(agent, 200, 1000 + seed):.2f}", flush=True)
    agent.actor_on = not (freeze or critic_only > 0)
    obs, t0 = env.reset(), time.time()
    wins, eps, hist, keep = 0, 0, [], []
    best = -1.0
    current_shift = "none"
    for step in range(1, steps + 1):
        if critic_only and step == critic_only + 1 and not freeze:
            agent.actor_on = True
            print(f"--- the actor starts learning at step {step}")
        if drift_at and step == drift_at:
            apply_shift(env, drift_kind)
            current_shift = drift_kind
            print(f"--- drift at step {step}: {drift_kind}", flush=True)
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
            ev = evaluate(agent, 200, 1000 + seed, shift=current_shift)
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
    ap.add_argument("--drift-kind", default="friction_high", help="which shift happens at --drift-at (see rl/shifts.py)")
    ap.add_argument("--init", default=None, help="a SAC policy (.npz) to copy into the streaming actor first")
    ap.add_argument("--distill-states", type=int, default=15000)
    ap.add_argument("--critic-only", type=int, default=0, help="steps at the start in which only the critic learns")
    ap.add_argument("--freeze-actor", action="store_true", help="control run: the actor never learns")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    torch.set_num_threads(1)
    run(a.steps, a.seed, a.report, a.drift_at, a.far_bias, a.center, a.out, lr=a.lr, gamma=a.gamma, lam=a.lam,
        kappa_critic=a.kappa_critic, kappa_actor=a.kappa_actor, entropy=a.entropy, hidden=a.hidden,
        init=a.init, critic_only=a.critic_only, freeze=a.freeze_actor, distill_states=a.distill_states, drift_kind=a.drift_kind)
