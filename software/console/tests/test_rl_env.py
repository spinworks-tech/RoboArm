"""The planar pushing world and the grasp rule (rl/)."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from rl.baselines import evaluate, heuristic_policy, random_policy  # noqa: E402
from rl.grasp_geometry import GRIPPER_OPEN_MM, MARGIN_MM, can_grasp, grasp_gap, width_along  # noqa: E402
from rl.push_env import PushEnv, _closest, _ray_hit  # noqa: E402

BOX = np.array([[-30.0, -8.0], [30.0, -8.0], [30.0, 8.0], [-30.0, 8.0]])


def test_ray_hit_and_distance_on_a_box():
    assert abs(_ray_hit(BOX, 0.0) - 30.0) < 1e-6
    assert abs(_ray_hit(BOX, math.pi / 2) - 8.0) < 1e-6
    assert abs(_ray_hit(BOX, math.pi) - 30.0) < 1e-6
    d, c, n = _closest(BOX, np.array([0.0, 20.0]))
    assert abs(d - 12.0) < 1e-6 and np.allclose(n, [0, 1])
    d, c, n = _closest(BOX, np.array([0.0, 5.0]))
    assert d < 0 and abs(d + 3.0) < 1e-6


def test_width_depends_on_direction():
    assert abs(width_along(BOX, 0.0, 0.0) - 60) < 1e-9
    assert abs(width_along(BOX, 0.0, math.pi / 2) - 16) < 1e-9
    assert abs(width_along(BOX, math.pi / 2, 0.0) - 16) < 1e-9


def test_grasp_rule():
    # a 16 mm wide, 60 mm long box straight ahead: closes along x (radial), so long side must be across
    assert can_grasp(BOX, 140.0, 0.0, math.pi / 2)           # long side tangential: width 16 fits
    assert not can_grasp(BOX, 140.0, 0.0, 0.0)               # long side radial: 60 mm
    assert not can_grasp(BOX, 30.0, 0.0, math.pi / 2)        # too near the base
    assert grasp_gap(BOX, 140.0, 0.0, 0.0) > 0
    assert abs(grasp_gap(BOX, 140.0, 0.0, math.pi / 2) - (16 - (GRIPPER_OPEN_MM - MARGIN_MM))) < 1e-9


def test_a_push_at_the_end_turns_the_box_and_a_central_push_slides_it():
    e = PushEnv(0, obs_noise=False)
    e.pts, e.rho, e.mu, e.x, e.y, e.th = BOX, 20.0, 0.3, 140.0, 0.0, 0.0
    # push on the +y long side near the +x end, towards -y: turns it clockwise (negative angle)
    e._push(np.array([140 + 22.0, 8 + 7.0]), np.array([140 + 22.0, 8 - 5.0]))
    assert e.th < -0.05 and e.x < 140.0 or e.th < -0.05
    e.x, e.y, e.th = 140.0, 0.0, 0.0
    e._push(np.array([140.0, 8 + 7.0]), np.array([140.0, 8 - 5.0]))
    assert abs(e.th) < 0.05 and e.y < -3.0                    # sliding, hardly turning


def test_untouched_object_does_not_move_and_unreachable_push_is_free_of_effect():
    e = PushEnv(1, obs_noise=False)
    e.reset()
    pose = (e.x, e.y, e.th)
    e._push(np.array([0.0, 0.0]), np.array([10.0, 0.0]))
    assert (e.x, e.y, e.th) == pose


def test_reset_is_deterministic_and_never_starts_unreachable_shapes():
    a, b = PushEnv(7).reset(), PushEnv(7).reset()
    assert np.allclose(a, b)
    e = PushEnv(3)
    for _ in range(30):
        e.reset()
        widths = [width_along(e.pts, 0.0, t) for t in np.linspace(0, math.pi, 90)]
        assert min(widths) <= GRIPPER_OPEN_MM - MARGIN_MM - 1.0      # some orientation fits


def test_heuristic_beats_random():
    h, _, _ = evaluate(heuristic_policy, episodes=120, seed=5)
    r, _, _ = evaluate(random_policy, episodes=120, seed=5)
    assert h > r + 0.15
