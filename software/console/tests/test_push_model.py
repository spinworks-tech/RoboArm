"""The learned push model: pose bookkeeping, the planner's candidates, and that it can learn."""
import math

import numpy as np

from rl import push_model as pm
from rl.push_env import PushEnv


def test_target_and_moved_agree():
    env = PushEnv(1, obs_noise=False, memory=False, reach_flags=False)
    o0 = env.observe()
    p0 = pm.pose_of(o0)
    d = np.array([5.0, -3.0, 0.2])
    x, y, t = pm.moved(p0, d)
    o1 = o0.copy()
    o1[0], o1[1], o1[2], o1[3] = (x - 140.0) / 60.0, y / 80.0, math.cos(t), math.sin(t)
    assert np.allclose(pm.target(o0, o1) * pm.SCALE, d, atol=1e-4)


def test_base_obs_matches_the_env():
    env = PushEnv(2, obs_noise=False, memory=False, reach_flags=False)
    obs = env.observe()
    assert np.allclose(pm.base_obs(env, env.x, env.y, env.th), obs[:pm.BASE], atol=1e-5)


def test_candidates_are_reachable_and_planning_restores_the_env():
    env = PushEnv(3, memory=False, reach_flags=False)
    obs = env.observe()
    before = (env.x, env.y, env.th, env.n)
    model = pm.PushModel(members=2, hidden=16)
    rng = np.random.default_rng(0)
    a = pm.choose(env, obs, model, rng, n=40, depth=2, top=2, n2=10)
    assert a.shape == (3,) and np.all(np.abs(a) <= 1)
    assert (env.x, env.y, env.th, env.n) == before
    for given, done in pm.candidates(env, rng, 30):
        assert np.all(np.abs(done) <= 1)


def test_the_model_learns_a_simple_push():
    env = PushEnv(4, obs_noise=False)
    rng = np.random.default_rng(0)
    X, Y = pm.collect(env, 300, rng)
    model = pm.PushModel(members=2, hidden=32)
    e0 = model.error(X, Y)[0]
    model.fit(X, Y, 300, 64, rng)
    assert model.error(X, Y)[0] < e0
