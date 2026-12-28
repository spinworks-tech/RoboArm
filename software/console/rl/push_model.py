"""A learned model of what a push does, and a planner that uses it (the Alberta Plan's "learn a model, then plan").

The model sees what the camera would give (the object's pose and outline, noise included) and the push, and predicts
how the object's pose changes, in the object's own frame: (dx mm, dy mm, dtheta rad). A small ensemble of networks:
the planner prefers pushes the members agree on. The arm's reach rules are geometry, not learned: they come from the
environment's plan / fit functions, as they would from the arm's inverse kinematics on the real arm.

The planner tries ~250 random pushes, asks the model where each would leave the object, scores that by how much too
wide the object still is for the fingers (the "grasp gap"), and does the best one. With depth 2 it also looks one push
further ahead from the best few.

    python3 -m rl.push_model pretrain --policy P.npz --pushes 40000 --out DIR
    python3 -m rl.push_model adapt --pre DIR --shift turn_hard --seed 0 --budget 1000 --out result.json
"""
import argparse
import json
import math
import os
import time

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

from . import policy_np
from .grasp_geometry import closing_angle, grasp_gap, in_reach
from .push_env import MAX_PUSHES, PUSH_MAX, R_GONE, PushEnv
from .shifts import apply as apply_shift

torch.set_num_threads(1)
BASE = 26                                   # the first numbers of an observation: pose (4), outline rays (16), 6 more
SCALE = np.array([20.0, 20.0, 0.5])        # mm, mm, rad: the model works in these units


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def pose_of(obs):
    """(x mm, y mm, theta) as the camera reports the object."""
    return obs[0] * 60.0 + 140.0, obs[1] * 80.0, math.atan2(obs[3], obs[2])


def base_obs(env, x, y, th):
    """The first BASE numbers of an observation of the object standing at (x, y, th), without noise."""
    az = closing_angle(x, y)
    rel = th - az
    gap = grasp_gap(env.pts, x, y, th, env.opening)
    return np.concatenate([[(x - 140.0) / 60.0, y / 80.0, math.cos(th), math.sin(th)], env.rays / 30.0,
                           [math.cos(2 * rel), math.sin(2 * rel), gap / 20.0, az / 1.0,
                            math.hypot(x, y) / 150.0 - 1.0, 1.0 - env.n / MAX_PUSHES]]).astype(np.float32)


def target(o0, o1):
    """What happened in one push, from the two camera views: the change of pose in the first pose's frame, scaled."""
    x0, y0, t0 = pose_of(o0)
    x1, y1, t1 = pose_of(o1)
    c, s = math.cos(t0), math.sin(t0)
    dx, dy = x1 - x0, y1 - y0
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(t1 - t0)]) / SCALE


def moved(pose, d):
    """The pose after a change d = (dx, dy, dtheta) in the object's frame (mm, mm, rad)."""
    x, y, t = pose
    c, s = math.cos(t), math.sin(t)
    return x + c * d[0] - s * d[1], y + s * d[0] + c * d[1], t + d[2]


class PushModel:
    def __init__(self, members=3, hidden=128, seed=0, lr=1e-3):
        torch.manual_seed(seed)
        self.lr, self.hidden = lr, hidden
        self.nets = [nn.Sequential(nn.Linear(BASE + 3, hidden), nn.ReLU(), nn.Linear(hidden, hidden), nn.ReLU(),
                                   nn.Linear(hidden, 3)) for _ in range(members)]
        self.opts = [torch.optim.Adam(n.parameters(), lr) for n in self.nets]

    def predict(self, X):
        """-> [members, n, 3], real units."""
        with torch.no_grad():
            x = torch.as_tensor(np.asarray(X, np.float32))
            return np.stack([n(x).numpy() for n in self.nets]) * SCALE

    def fit(self, X, Y, steps, batch, rng, new=None, share=0.75):
        """Gradient steps on (X, Y); with new=(Xn, Yn) a share of every batch comes from the new data (online learning)."""
        X, Y = torch.as_tensor(X), torch.as_tensor(Y)
        if new is not None and len(new[0]):
            Xn, Yn = torch.as_tensor(np.asarray(new[0], np.float32)), torch.as_tensor(np.asarray(new[1], np.float32))
        else:
            Xn = None
        loss = 0.0
        for _ in range(steps):
            for net, opt in zip(self.nets, self.opts):
                if Xn is not None:
                    k = int(batch * share)
                    i, j = rng.integers(len(Xn), size=k), rng.integers(len(X), size=batch - k)
                    xb, yb = torch.cat([Xn[i], X[j]]), torch.cat([Yn[i], Y[j]])
                else:
                    j = rng.integers(len(X), size=batch)
                    xb, yb = X[j], Y[j]
                l = F.smooth_l1_loss(net(xb), yb)
                opt.zero_grad()
                l.backward()
                opt.step()
                loss = float(l)
        return loss

    def error(self, X, Y):
        """(rms position error mm, rms angle error rad) of the members' average, on held-out pushes."""
        d = self.predict(X).mean(0) - np.asarray(Y) * SCALE
        return float(np.sqrt((d[:, :2] ** 2).sum(1).mean())), float(np.sqrt((d[:, 2] ** 2).mean()))

    def save(self, path):
        torch.save([n.state_dict() for n in self.nets], path)

    def load(self, path):
        for n, sd in zip(self.nets, torch.load(path)):
            n.load_state_dict(sd)
        self.opts = [torch.optim.Adam(n.parameters(), self.lr) for n in self.nets]


# ----- planning -----
def candidates(env, rng, n):
    """Random pushes the arm can do, as (the action to give, the action as it will be done: shortened if it must be)."""
    out = []
    for a in rng.uniform(-1, 1, (n, 3)):
        env.fit_fraction = 0.0
        w0, w1 = env.plan(a)
        e = env._fit(w0, w1)
        if e is None:
            continue
        done = a.copy()
        if 0.0 < env.fit_fraction < 1.0:
            done[2] = np.clip((float(np.hypot(*(e - w0))) - env.push_min) / (PUSH_MAX - env.push_min) * 2 - 1, -1, 1)
        out.append((a, done))
    return out


def badness(env, pose):
    """How far the object at this pose is from being graspable (mm; <= 0: graspable); big if it is lost."""
    x, y, th = pose
    if not (R_GONE[0] <= math.hypot(x, y) <= R_GONE[1]) or abs(math.atan2(y, x)) > math.radians(80):
        return 60.0
    return max(grasp_gap(env.pts, x, y, th, env.opening), -4.0) + (0.0 if in_reach(x, y) else 15.0)


def rate(env, model, pose, cands, risk):
    """For every candidate push: the model's risk-adjusted badness of where it leaves the object, and the mean pose."""
    b0 = base_obs(env, *pose)
    D = model.predict(np.stack([np.concatenate([b0, d]) for _, d in cands]))
    K, n, _ = D.shape
    scores, means = np.zeros(n), []
    for i in range(n):
        bs = np.array([badness(env, moved(pose, D[k, i])) for k in range(K)])
        L = env.push_min + (cands[i][1][2] + 1) / 2 * (PUSH_MAX - env.push_min)
        scores[i] = bs.mean() + risk * bs.std() + 0.02 * L
        means.append(moved(pose, D[:, i].mean(0)))
    return scores, means


def choose(env, obs, model, rng, n=256, depth=1, risk=1.0, explore=0.0, top=6, n2=96):
    """The push to do now (an action in [-1, 1]^3), planned from the camera view `obs`."""
    pose0 = pose_of(obs)
    saved = (env.x, env.y, env.th, env.fit_fraction, env.n)
    env.x, env.y, env.th = pose0
    try:
        cands = candidates(env, rng, n)
        if not cands or (explore and rng.random() < explore):
            return cands[rng.integers(len(cands))][0] if cands else rng.uniform(-1, 1, 3)
        scores, means = rate(env, model, pose0, cands, risk)
        if depth >= 2:
            value = scores.copy()
            env.n += 1
            for i in np.argsort(scores)[:top]:
                if scores[i] <= 0.5 or badness(env, means[i]) >= 60.0:
                    continue
                env.x, env.y, env.th = means[i]
                second = candidates(env, rng, n2)
                if second:
                    value[i] = min(scores[i], rate(env, model, means[i], second, risk)[0].min() + 0.5)
            scores = value
        return cands[int(np.argmin(scores))][0]
    finally:
        env.x, env.y, env.th, env.fit_fraction, env.n = saved


# ----- data and tests -----
def collect(env, n, rng, policy=None, noise=0.3, p_policy=0.5):
    """n pushes done in env, half by a policy (with noise) and half at random: (inputs, targets)."""
    X, Y = [], []
    obs = env.reset()
    while len(X) < n:
        if policy is not None and rng.random() < p_policy:
            a = np.clip(policy(obs) + rng.normal(0, noise, 3), -1, 1)
        else:
            a = rng.uniform(-1, 1, 3)
        obs2, _, done, info = env.step(a)
        if info["why"] != "unreachable":
            X.append(np.concatenate([obs[:BASE], info["action_done"]]))
            Y.append(target(obs, obs2))
        obs = env.reset() if done else obs2
    return np.array(X, np.float32), np.array(Y, np.float32)


def success_mpc(env, model, episodes, rng, **kw):
    wins = 0
    for _ in range(episodes):
        obs, done = env.reset(), False
        while not done:
            obs, _, done, info = env.step(choose(env, obs, model, rng, **kw))
        wins += info["success"]
    return wins / episodes


def success_policy(env, policy, episodes):
    wins = 0
    for _ in range(episodes):
        obs, done = env.reset(), False
        while not done:
            obs, _, done, info = env.step(policy(obs))
        wins += info["success"]
    return wins / episodes


def pretrain(a):
    rng = np.random.default_rng(a.seed)
    policy = policy_np.load(os.path.expanduser(a.policy)) if a.policy else None
    t0 = time.time()
    X, Y = collect(PushEnv(a.seed, far_bias=0.5), a.pushes, rng, policy)
    print(f"{len(X)} pushes collected in {time.time() - t0:.0f} s", flush=True)
    Xt, Yt = collect(PushEnv(a.seed + 1, far_bias=0.5), 2000, rng, policy)
    model = PushModel(seed=a.seed)
    for chunk in range(5):
        loss = model.fit(X, Y, a.steps // 5, 256, rng)
        print(f"  training {chunk + 1}/5  loss {loss:.4f}  held-out error {model.error(Xt, Yt)[0]:.1f} mm, {model.error(Xt, Yt)[1]:.3f} rad", flush=True)
    os.makedirs(a.out, exist_ok=True)
    model.save(os.path.join(a.out, "model.pt"))
    np.savez(os.path.join(a.out, "data.npz"), X=X, Y=Y)


def adapt(a):
    rng = np.random.default_rng(a.seed)
    d = np.load(os.path.join(a.pre, "data.npz"))
    X0, Y0 = d["X"], d["Y"]
    model = PushModel(seed=a.seed)
    model.load(os.path.join(a.pre, "model.pt"))
    policy = policy_np.load(os.path.expanduser(a.policy)) if a.policy else None
    env = apply_shift(PushEnv(a.seed + 11, far_bias=0.5), a.shift)
    Xh, Yh = collect(apply_shift(PushEnv(a.seed + 21, far_bias=0.5), a.shift), 1000, rng, policy)    # held-out, in the new world

    def evaluate():
        ev = apply_shift(PushEnv(900 + a.seed, far_bias=0.5), a.shift)
        return success_mpc(ev, model, a.eval_eps, np.random.default_rng(5), depth=a.depth)

    log = []
    if policy is not None:
        frozen = success_policy(apply_shift(PushEnv(900 + a.seed, far_bias=0.5), a.shift), policy, a.eval_eps)
        print(f"frozen SAC policy under {a.shift}: {frozen:.2f}", flush=True)
        log.append(dict(frozen_policy=frozen))
    Xn, Yn = [], []
    pushes, obs, t0 = 0, env.reset(), time.time()
    while True:
        if pushes % a.eval_every == 0:
            e_pos, e_ang = model.error(Xh, Yh)
            ok = evaluate()
            log.append(dict(pushes=pushes, success=ok, err_mm=e_pos, err_rad=e_ang))
            print(f"pushes {pushes:5d}  planner success {ok:.2f}  model error {e_pos:5.1f} mm {e_ang:.3f} rad  ({time.time() - t0:.0f} s)", flush=True)
            if a.out:
                json.dump(log, open(a.out, "w"))
        if pushes >= a.budget:
            break
        act = choose(env, obs, model, rng, depth=1, explore=a.explore)
        obs2, _, done, info = env.step(act)
        if info["why"] != "unreachable":
            Xn.append(np.concatenate([obs[:BASE], info["action_done"]]))
            Yn.append(target(obs, obs2))
            model.fit(X0, Y0, a.updates, 64, rng, new=(Xn, Yn))
        pushes += 1
        obs = env.reset() if done else obs2


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("pretrain")
    p.add_argument("--policy", default=None)
    p.add_argument("--pushes", type=int, default=40000)
    p.add_argument("--steps", type=int, default=6000)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--out", required=True)
    q = sub.add_parser("adapt")
    q.add_argument("--pre", required=True)
    q.add_argument("--shift", default="turn_hard")
    q.add_argument("--policy", default=None, help="the SAC policy, to report how the frozen one does")
    q.add_argument("--seed", type=int, default=0)
    q.add_argument("--budget", type=int, default=1000)
    q.add_argument("--eval-every", type=int, default=100)
    q.add_argument("--eval-eps", type=int, default=100)
    q.add_argument("--depth", type=int, default=1)
    q.add_argument("--explore", type=float, default=0.25)
    q.add_argument("--updates", type=int, default=4, help="gradient steps after every push")
    q.add_argument("--out", default=None)
    args = ap.parse_args()
    pretrain(args) if args.cmd == "pretrain" else adapt(args)
