"""Policies to compare the learned one with: random pushes, and a hand-made rule."""
import math

import numpy as np

from .push_env import CONE, PUSH_MAX, PUSH_MIN, PUSHER_R, _closest, _ray_hit
from .grasp_geometry import closing_angle, in_reach


def random_policy(env, rng):
    return rng.uniform(-1, 1, 3)


def heuristic_policy(env, rng=None):
    """Turn the object's long side until it is across the radial line (the fingers close along it).
    Tries pushing the long side near each end, picks one that turns the object the right way and that the
    arm can reach."""
    pts = env.pts
    # long axis direction in the object frame: the farthest outline ray
    angs = np.linspace(-math.pi, math.pi, 72, endpoint=False)
    hits = np.array([_ray_hit(pts, a) for a in angs])
    long_a = angs[hits.argmax()]
    az = closing_angle(env.x, env.y)
    # want the long axis tangential: world angle of the long axis = az + pi/2 (mod pi)
    cur = env.th + long_a
    err = (az + math.pi / 2 - cur + math.pi / 2) % math.pi - math.pi / 2     # signed, (-pi/2, pi/2]
    best, best_score = None, -1e9
    L = hits.max()
    for end in (1, -1):
        for side in (1, -1):
            # contact point: on the long side, 0.8 of the half length from the middle
            u = np.array([math.cos(long_a), math.sin(long_a)]) * end
            v = np.array([-u[1], u[0]]) * side
            ang = math.atan2(0.8 * L * u[1] + 1e-3 * v[1], 0.8 * L * u[0] + 1e-3 * v[0])
            ang = math.atan2((0.8 * L * u + 3 * v)[1], (0.8 * L * u + 3 * v)[0])
            a0 = ang / math.pi
            c = np.array([math.cos(ang), math.sin(ang)]) * _ray_hit(pts, ang)
            _, c, n = _closest(pts, c)
            torque = c[0] * (-n[1]) - c[1] * (-n[0])          # push along -n at c
            if torque * err <= 0:
                continue
            length = min(PUSH_MAX, max(PUSH_MIN, abs(err) * 0.8 * L + 4.0))
            a = np.array([a0, 0.0, (length - PUSH_MIN) / (PUSH_MAX - PUSH_MIN) * 2 - 1])
            w0, w1 = env.plan(a)
            score = (in_reach(*w0) and in_reach(*w1)) * 10 - abs(torque)
            score = (10.0 if (in_reach(*w0) and in_reach(*w1)) else 0.0) + abs(torque) / L
            if score > best_score:
                best, best_score = a, score
    return best if best is not None else rng.uniform(-1, 1, 3) if rng is not None else np.zeros(3)


def evaluate(policy, episodes=200, seed=0, kinds=None, **env_kw):
    """success rate and mean pushes used (successes only)."""
    from .push_env import PushEnv
    env = PushEnv(seed, kinds=kinds, **env_kw)
    rng = np.random.default_rng(seed + 1)
    wins, used, why = 0, [], {}
    for _ in range(episodes):
        obs, done = env.reset(), False
        while not done:
            obs, r, done, info = env.step(policy(env, rng))
        wins += info["success"]
        why[info["why"]] = why.get(info["why"], 0) + 1
        if info["success"]:
            used.append(env.n)
    return wins / episodes, (float(np.mean(used)) if used else float("nan")), why
