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

    def add_many(self, O, A, R, O2, D):
        for i in range(len(R)):
            self.add(O[i], A[i], R[i], O2[i], D[i])

    def sample(self, rng, k):
        idx = rng.integers(0, self.n, k)
        return self.O[idx], self.A[idx], self.R[idx], self.O2[idx], self.D[idx]


def terminal(info):
    return float(info["why"] in ("grasp", "lost"))


def train(steps, out, seed=0, eval_every=5000, log=print, guide=0.25, threads=4):
    torch.set_num_threads(threads)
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


def train_parallel(steps, out, seed=0, workers=8, utd=0.5, eval_every=20000, eval_episodes=400, chunk=64,
                   threads=4, resume=False, log=print):
    """Collect pushes on `workers` processes with the current actor, learn in this process.
    Writes the best actor to `out` and, every evaluation, a checkpoint `out + '.ckpt'` (resume=True continues it)."""
    import multiprocessing as mp
    from concurrent.futures import ProcessPoolExecutor

    from . import parallel, policy_np
    torch.set_num_threads(threads)
    agent = SAC(seed)
    buf = Buffer(300000)                  # a fixed size, so a checkpoint fits a longer resumed run
    t, best, ck = 0, -1.0, out + ".ckpt"
    if resume and os.path.exists(ck):
        c = torch.load(ck, weights_only=False)
        agent.actor.load_state_dict(c["actor"]); agent.critic.load_state_dict(c["critic"])
        agent.targ.load_state_dict(c["targ"]); agent.log_alpha.data.fill_(c["log_alpha"])
        t, best = c["t"], c["best"]
        n = c["buf"]["n"]
        for k in ("O", "A", "R", "O2", "D"):
            getattr(buf, k)[:n] = c["buf"][k]
        buf.i = buf.n = n
        log(f"resumed at step {t}")
    ex = ProcessPoolExecutor(workers, mp_context=mp.get_context("spawn"))
    t0, round_ = time.time(), 0
    last_eval = t // eval_every
    while t < steps:
        layers = policy_np.layers_of(agent.actor)
        warm = t < 3000
        futs = [ex.submit(parallel.collect, layers, chunk, seed * 1000 + (round_ * workers + i) % 100000, warm)
                for i in range(workers)]
        round_ += 1
        for f in futs:
            O, A, R, O2, D, _, _ = f.result()
            buf.add_many(O, A, R, O2, D)
            t += len(R)
        if buf.n >= 1000:
            for _ in range(int(workers * chunk * utd)):
                agent.update([buf])
        if t // eval_every > last_eval or t >= steps:
            last_eval = t // eval_every
            per = max(1, eval_episodes // workers)
            efuts = [ex.submit(parallel.evaluate_chunk, layers, per, 900000 + i) for i in range(workers)]
            res = [f.result() for f in efuts]
            n = per * workers
            wins = sum(r[0] for r in res)
            used = [u for r in res for u in r[1]]
            why = {}
            for r in res:
                for k, v in r[2].items():
                    why[k] = why.get(k, 0) + v
            sr = wins / n
            log(f"step {t:8d}  success {sr:.2f}  pushes {np.mean(used) if used else float('nan'):.1f}  {why}  alpha "
                f"{agent.log_alpha.exp().item():.3f}  {time.time() - t0:.0f}s")
            if sr >= best:
                best = sr
                os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
                torch.save(agent.actor.state_dict(), out)
            torch.save(dict(actor=agent.actor.state_dict(), critic=agent.critic.state_dict(), targ=agent.targ.state_dict(),
                            log_alpha=float(agent.log_alpha.item()), t=t, best=best,
                            buf=dict(O=buf.O[:buf.n], A=buf.A[:buf.n], R=buf.R[:buf.n], O2=buf.O2[:buf.n], D=buf.D[:buf.n], n=buf.n)), ck)
    ex.shutdown()
    return agent.actor


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=60000)
    ap.add_argument("--out", default=os.path.expanduser("~/.config/roboarm/push_policy.pt"))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--workers", type=int, default=0, help="collect on this many processes (0: one process)")
    ap.add_argument("--utd", type=float, default=0.5, help="learning updates per collected push (with --workers)")
    ap.add_argument("--threads", type=int, default=4, help="torch threads for the learning")
    ap.add_argument("--eval-every", type=int, default=20000)
    ap.add_argument("--eval-episodes", type=int, default=400)
    ap.add_argument("--resume", action="store_true")
    a = ap.parse_args()
    if a.workers:
        train_parallel(a.steps, a.out, a.seed, a.workers, a.utd, a.eval_every, a.eval_episodes, threads=a.threads, resume=a.resume)
    else:
        train(a.steps, a.out, a.seed, threads=a.threads)
