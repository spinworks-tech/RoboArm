"""Worker functions for collecting pushes on many cores (numpy only: no torch in the workers)."""
import numpy as np

from .baselines import heuristic_policy
from .policy_np import forward, sample
from .push_env import PushEnv

_S = {}


def _env(seed):
    if _S.get("seed") != seed:
        _S.update(seed=seed, env=PushEnv(seed, far_bias=0.5), rng=np.random.default_rng(seed + 7), obs=None, done=True)
    return _S


def collect(layers, n, seed, warm=False, guide=0.25):
    """n pushes with the actor given as numpy layers (or the warm-up mix). -> arrays of transitions + episode stats."""
    S = _env(seed)
    env, rng = S["env"], S["rng"]
    O, A, R, O2, D = [], [], [], [], []
    wins = eps = 0
    for _ in range(n):
        if S["done"]:
            S["obs"], S["done"] = env.reset(), False
        obs = S["obs"]
        if warm:
            a = heuristic_policy(env, rng) if rng.random() < guide else rng.uniform(-1, 1, 3)
        else:
            a = sample(layers, obs, rng)
        o2, r, done, info = env.step(a)
        O.append(obs); A.append(info.get("action_done", a)); R.append(r); O2.append(o2); D.append(float(info["why"] in ("grasp", "lost")))
        S["obs"], S["done"] = o2, done
        if done:
            eps += 1
            wins += info["success"]
    f = lambda x: np.array(x, np.float32)
    return f(O), f(A), f(R), f(O2), f(D), wins, eps


def evaluate_chunk(layers, episodes, seed, env_kw=None):
    """Deterministic policy on `episodes` fresh episodes. -> (wins, pushes of the wins, reasons)."""
    env = PushEnv(seed, **(env_kw or {}))
    wins, used, why = 0, [], {}
    for _ in range(episodes):
        obs, done = env.reset(), False
        while not done:
            obs, r, done, info = env.step(np.tanh(forward(layers, env.observe())[0]))
        wins += info["success"]
        why[info["why"]] = why.get(info["why"], 0) + 1
        if info["success"]:
            used.append(env.n)
    return wins, used, why
