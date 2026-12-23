"""push_arm_check.py: the Python kinematics against the arm model, and a push through the full model."""
import os
import sys

import numpy as np
import pytest

pytest.importorskip("mujoco")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import push_arm_check as P  # noqa: E402


@pytest.fixture(scope="module")
def rig():
    return P.Rig()


def test_python_ik_agrees_with_the_model(rig):
    assert P.check_fk(rig, n=100) < 0.1          # mm


def test_a_free_box_stays_put_and_a_push_moves_it(rig):
    import mujoco
    rig.set_box(140.0, 0.0, 0.0, 16.0, 50.0)
    for _ in range(300):
        mujoco.mj_step(rig.m, rig.d)
    x, y, th, z = rig.box_pose()
    assert abs(x - 140) < 0.5 and abs(y) < 0.5 and abs(z - P.BOX_H * 500) < 0.5
    # push the box's far (+x) face towards -x with the closed fingers: it slides
    qs, why = P.joint_path(P.tip_path((172.0, 0.0), (140.0, 0.0)))
    assert qs is not None, why
    rig.set_box(140.0, 0.0, 0.0, 16.0, 50.0)
    mujoco.mj_forward(rig.m, rig.d)
    assert rig.run(qs) == 0                      # the arm never touched the table
    x2, y2, th2, z2 = rig.box_pose()
    assert x2 < 135.0 and abs(z2 - P.BOX_H * 500) < 3.0


def test_paths_through_the_base_or_out_of_reach_are_refused():
    qs, why = P.joint_path(P.tip_path((20.0, 0.0), (40.0, 0.0)))
    assert qs is None
    qs, why = P.joint_path(P.tip_path((260.0, 0.0), (240.0, 0.0)))
    assert qs is None


def test_the_reset_loop_runs_in_the_arm_model():
    import arm_world
    from rl.loop import run_episodes
    from rl.resetter import SimHuman
    import numpy as np
    from rl.baselines import heuristic_policy
    world = arm_world.ArmPushEnv(5)
    rng = np.random.default_rng(0)
    recs = run_episodes(world, SimHuman(3.0), lambda w, o: heuristic_policy(w, rng), 3)
    assert len(recs) == 3 and world.clock > 9.0
    assert all(r["why"] in ("grasp", "lost", "out of pushes") for r in recs)
