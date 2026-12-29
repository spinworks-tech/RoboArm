import numpy as np

from rl import dyna
from rl.push_model import PushModel


def test_the_imagined_world_runs_and_moves_the_object():
    env = dyna.ModelEnv(PushModel(members=2, hidden=16), [1.0, 1.0, 0.05], seed=1, far_bias=0.5)
    obs = env.reset()
    assert obs.shape[0] == 46
    for _ in range(12):
        obs, r, done, info = env.step(np.array([0.2, 0.1, 0.0]))
        assert np.isfinite(obs).all() and np.isfinite(r)
        if done:
            obs = env.reset()


def test_residual_removes_the_camera_noise():
    class Fake:
        def predict(self, X):
            return np.zeros((1, len(X), 3))
    rng = np.random.default_rng(0)
    Y = rng.normal(0, 1, (4000, 3)) * (dyna.OBS_NOISE / np.array([20.0, 20.0, 0.5]))
    assert dyna.residual(Fake(), np.zeros((4000, 3)), Y).max() < 0.5
    big = dyna.residual(Fake(), np.zeros((4000, 3)), Y + np.array([1.0, 0.0, 0.0]))      # a steady error is not noise
    assert big[0] > 15.0
