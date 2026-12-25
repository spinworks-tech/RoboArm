"""Worker functions for collecting pushes in the MuJoCo arm model on many cores (numpy + mujoco only, no torch).
Each worker process keeps one arm model and one running episode between calls."""
import os

import numpy as np

from arm_world import ArmPushEnv
from rl.policy_np import forward, sample

_S = {}
ENV_KW = dict(far_bias=float(os.environ.get("ARM_FAR_BIAS", "0.5")), gain=False)        # the arm model is the real thing here: no flat-world gains


def _env():
    if "env" not in _S:
        seed = os.getpid() % 100000
        _S.update(env=ArmPushEnv(seed, **ENV_KW), rng=np.random.default_rng(seed + 7), obs=None, done=True)
    return _S


def collect(layers, n, guide=False):
    """n pushes with the (stochastic) actor given as numpy layers. -> arrays of transitions."""
    S = _env()
    env, rng = S["env"], S["rng"]
    env.far_bias = ENV_KW["far_bias"]
    O, A, R, O2, D = [], [], [], [], []
    wins = eps = 0
    for _ in range(n):
        if S["done"]:
            S["obs"], S["done"] = env.reset(), False
        obs = S["obs"]
        a = sample(layers, obs, rng)
        o2, r, done, info = env.step(a)
        O.append(obs); A.append(info.get("action_done", a)); R.append(r); O2.append(o2)
        D.append(float(info["why"] in ("grasp", "lost")))
        S["obs"], S["done"] = o2, done
        if done:
            eps += 1
            wins += info["success"]
    f = lambda x: np.array(x, np.float32)
    return f(O), f(A), f(R), f(O2), f(D), wins, eps


def evaluate_chunk(layers, episodes):
    """Deterministic policy on fresh episodes drawn evenly over the whole start zone (far_bias 0).
    -> (wins, pushes of the wins, reasons, [(start radius, won)])"""
    S = _env()
    env = S["env"]
    env.far_bias = 0.0
    wins, used, why, starts = 0, [], {}, []
    for _ in range(episodes):
        obs, done = env.reset(), False
        r0 = float(np.hypot(env.x, env.y))
        while not done:
            obs, r, done, info = env.step(np.tanh(forward(layers, obs)[0]))
        wins += info["success"]
        why[info["why"]] = why.get(info["why"], 0) + 1
        starts.append((r0, bool(info["success"])))
        if info["success"]:
            used.append(env.n)
    S["done"] = True                      # the collecting episode was interrupted
    return wins, used, why, starts
