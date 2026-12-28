"""Changes to the pushing world, for drift tests: what a robot meets after it was trained (a different table, a camera
that moved, longer objects). Each shift is a set of attributes of a PushEnv, applied after it was made."""
import numpy as np

from .push_env import BLADE

SHIFTS = {
    "none": {},
    "friction_high": dict(mu_range=(0.6, 1.2)),
    "friction_low": dict(mu_range=(0.01, 0.04)),
    "turn_hard": dict(rho_range=(3.5, 5.0)),             # objects resist turning much more
    "turn_easy": dict(rho_range=(0.9, 1.2)),
    "camera_noisy": dict(noise=(5.0, 0.15)),              # position noise 5 mm, angle noise 0.15 rad
    "camera_shifted": dict(obs_bias=np.array([10.0, -8.0, 0.12])),
    "long_objects": dict(long_max=85.0),
    "big_pusher": dict(blade=(15.0, 13.0)),
}


def apply(env, name):
    for k, v in SHIFTS[name].items():
        setattr(env, k, v)
    return env
