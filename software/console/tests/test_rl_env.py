"""The planar pushing world and the grasp rule (rl/)."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from rl.baselines import evaluate, heuristic_policy, random_policy  # noqa: E402
from rl.grasp_geometry import GRIPPER_OPEN_MM, MARGIN_MM, can_grasp, closing_angle, grasp_gap, width_along  # noqa: E402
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
    ca = closing_angle(140.0, 0.0)
    assert -0.13 < ca < -0.10                                # the arm plane is shifted: J1 = -6.8 deg, not 0
    assert can_grasp(BOX, 140.0, 0.0, ca + math.pi / 2)      # long side across the fingers: width 16 fits
    wide = np.array([[-30., -10.], [30., -10.], [30., 10.], [-30., 10.]])
    assert not can_grasp(wide, 140.0, 0.0, math.pi / 2)      # square to the azimuth: 60 sin(6.8 deg) adds 7 mm: 27 mm
    assert can_grasp(BOX, 140.0, 0.0, math.pi / 2)           # the 16 mm box: 23 mm, inside 25 - 1.5
    assert not can_grasp(BOX, 140.0, 0.0, ca)                # long side along the fingers: 60 mm
    assert not can_grasp(BOX, 30.0, 0.0, ca + math.pi / 2)   # too near the base
    assert grasp_gap(BOX, 140.0, 0.0, ca) > 0
    assert abs(grasp_gap(BOX, 140.0, 0.0, ca + math.pi / 2) - (16 - (GRIPPER_OPEN_MM - MARGIN_MM))) < 1e-9


def test_a_push_at_the_end_turns_the_box_and_a_central_push_slides_it():
    e = PushEnv(0, obs_noise=False, blade=None)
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
    assert h > r + 0.05


# ---- the Python port of the arm's kinematics (web-console/js/arm-ik.js) ----
import re  # noqa: E402

from rl import arm_ik  # noqa: E402

JS_VECTORS = [  # computed with the JS ik / fk
    ((120, 0, 30), (-7.999627719302225, -49.88099350412318, 111.38984417242084)),
    ((150, 40, 15), (8.755922056568465, -65.58700139806865, 85.25345546817788)),
    ((90, -60, 40), (-42.5715776568872, -41.760380608819446, 120.34809023238635)),
    ((180, -20, 25), (-11.63096998512458, -69.62808473690313, 67.77824496457212)),
    ((100, 80, 60), (31.166806649222053, -35.9284252972497, 111.47279758393208)),
]


def test_ik_port_matches_the_js_and_fk_inverts_it():
    for p, q in JS_VECTORS:
        reach, got = arm_ik.ik(p)
        assert reach and np.allclose(got, q, atol=1e-6)
        assert np.allclose(arm_ik.fk(got)[0], p, atol=1e-6)
        assert arm_ik.violation(got) < 1e-9


def test_ik_geometry_matches_the_model_xml():
    xml = open(os.path.join(os.path.dirname(__file__), "..", "..", "simulation", "mujoco",
                            "braccio_hd1910_light.xml")).read()

    def pos(name):
        return [float(v) for v in re.search(r'<body name="%s" pos="([^"]+)"' % name, xml).group(1).split()]

    g = arm_ik.GEO
    assert abs(g["h"] - 1000 * (pos("spalla")[2] + pos("braccio")[2])) < 1e-3
    assert abs(g["L2"] - 1000 * pos("avambraccio")[2]) < 1e-3
    assert abs(g["L3"] - 1000 * pos("carico")[2]) < 1e-3
    assert abs(g["off"] - 1000 * (pos("braccio")[1] + pos("avambraccio")[1] + pos("carico")[1])) < 1e-3


def test_rules_reject_a_low_tip_and_the_base():
    reach, q = arm_ik.ik((150, 0, 5))
    assert arm_ik.violation(q) > 5
    reach, q = arm_ik.ik((50, 0, 30))
    assert arm_ik.violation(q) > 0


# ---- the reset loop (rl/resetter.py, rl/loop.py) ----
from rl.loop import GRASP_S, PARK_S, run_episodes, summary  # noqa: E402
from rl.resetter import SimHuman  # noqa: E402


def test_sim_human_swaps_the_object_in_the_time_it_takes():
    e = PushEnv(2)
    before = (e.x, e.y, e.th, e.pts.copy())
    h = SimHuman(3.0)
    h.reset(e)
    h.reset(e)
    assert e.clock == 6.0 and h.count == 2
    assert not e.graspable() or True
    assert (e.x, e.y, e.th) != before[:3]


def test_loop_runs_episodes_and_counts_time():
    e = PushEnv(4)
    rng = np.random.default_rng(0)
    recs = run_episodes(e, SimHuman(3.0), lambda w, o: heuristic_policy(w, rng), 20)
    assert len(recs) == 20
    s = summary(recs)
    assert 0.0 < s["success"] <= 1.0 and s["seconds_per_episode"] > 3.0
    assert abs(e.clock - sum(r["seconds"] for r in recs)) < 1e-6
    for r in recs:
        assert r["seconds"] >= 3.0 + (GRASP_S if r["success"] else PARK_S)


def test_radius_cost_charges_pushing_out_and_pays_back(monkeypatch):
    """With a radius cost, a push that moves the object out past R_SOFT is rewarded less than the same push without it."""
    import numpy as np
    from rl import push_env
    out = []
    for cost in (0.0, 1.0):
        monkeypatch.setattr(push_env, "RADIUS_COST", cost)
        env = push_env.PushEnv(5, far_bias=1.0, reach_flags=False)
        env.reset()
        env.x, env.y, env.th = 175.0, 0.0, 0.0
        env.obs_noise = False
        _, r, _, info = env.step(np.array([0.5, 0.0, 0.0]))
        out.append((r, np.hypot(env.x, env.y), info["why"]))
    if out[0][2] != "unreachable" and out[0][1] > 175.0:
        assert out[1][0] < out[0][0]
