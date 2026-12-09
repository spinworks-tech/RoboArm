"""Free move bench (issue #15): the simulated hand tour behaves as the issue expects."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import free_move as fm  # noqa: E402


@pytest.fixture(scope="module")
def nominal():
    return fm.run(fm.TOUR_DEG)


def test_gravity_shoulder_horizontal():
    """Issue #15: about 0.12 N*m (~190 mA) holds the arm straight out; no load on the base."""
    tau = fm.Gravity(fm.load_model())(np.radians([0, -90, 0, 0]))
    assert tau[1] == pytest.approx(0.124, abs=0.003)
    assert tau[0] == pytest.approx(0, abs=1e-9)
    assert 1000 * tau[1] / fm.Controller().kt == pytest.approx(190, abs=5)


def test_tour_points_are_reachable_and_clear():
    for q in fm.TOUR_DEG + [fm.START_DEG]:
        p, ncon = fm.tip_of_pose(np.radians(q))
        assert ncon == 0 and p[2] > 0.03


def test_model_numbers_arm_stays_where_left(nominal):
    bench, results = nominal
    for r in results:
        assert r.verdict == "stays", r
        assert r.reach_mm < 10 and r.hand_n < 3      # the hand barely has to push
    assert not any(r.held for r in results)          # no joint left in the soft wall


def test_free_joints_respect_cap_and_base_gets_no_gravity_current(nominal):
    bench, _ = nominal
    i = np.array(bench.log["i"])
    hold = np.array(bench.log["hold"])
    assert np.all(np.abs(i[~hold]) <= bench.ctl.cap_ma / 1000 + 1e-9)
    assert np.all(i[~hold[:, 0], 0] == 0)
    assert hold[:, 3].all()                          # the gripper always holds


def test_without_compensation_arm_drops():
    _, results = fm.run(fm.TOUR_DEG, ctl=fm.Controller(strength=0))
    assert sum(r.verdict == "drops" for r in results) >= 4


def test_wrong_masses_are_caught_by_soft_wall():
    """Links 50 % heavier: the arm falls, but the soft wall stops it inside its safe range."""
    bench, results = fm.run(fm.TOUR_DEG, fm.RealArm(mass=1.5))
    assert any(r.verdict == "drops" for r in results)
    assert any("end of its range" in e for _, e in bench.events)
    q = np.degrees(np.array(bench.log["q"]))
    assert np.all(q[:, :3] >= fm.SAFE_DEG[:3, 0]) and np.all(q[:, :3] <= fm.SAFE_DEG[:3, 1])


def test_without_compensation_wall_keeps_joints_in_range():
    bench, _ = fm.run(fm.TOUR_DEG, ctl=fm.Controller(strength=0))
    q = np.degrees(np.array(bench.log["q"]))
    assert np.all(q[:, :3] >= fm.SAFE_DEG[:3, 0]) and np.all(q[:, :3] <= fm.SAFE_DEG[:3, 1])


def test_gearbox_friction_hides_moderate_mass_error():
    _, results = fm.run(fm.TOUR_DEG, fm.RealArm(mass=1.3, friction=0.06))
    assert all(r.verdict == "stays" for r in results)


def test_soft_wall_pushes_back_without_throwing_the_arm():
    """The hand pushes the elbow past the wall and lets go: it springs back a little, no further."""
    bench, results = fm.run(fm.LIMIT_DEG)
    msgs = [e for _, e in bench.events]
    assert msgs[0].startswith("J3 at the end of its range")
    assert "J3 back inside its range" in msgs
    assert results[0].drift_mm < 50                 # without the wall's damping: about 210 mm
    # the wall is soft: a hand pushing hard (10 N) gets a little past the end of the range
    q = np.degrees(np.array(bench.log["q"]))
    assert q[:, 2].min() >= fm.SAFE_DEG[2, 0] - 2
    assert results[1].verdict == "stays"


def test_bench_uses_the_consoles_numbers():
    """The controller here must match software/console/arm.py (and so arm.js)."""
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "console"))
    import arm
    c = fm.Controller()
    assert (c.cap_ma, c.wall_deg, c.wall_ma_per_deg, c.wall_ma_per_dps, c.wall_max_ma, c.kt) == (
        arm.FREE_CAP_MA, arm.WALL_DEG, arm.WALL_MA_PER_DEG, arm.WALL_MA_PER_DPS, arm.WALL_MAX_MA, arm.KT_NM_PER_A)
    assert np.allclose(fm.SAFE_DEG, [[j.min_deg, j.max_deg] for j in arm.JOINTS])
    g = fm.Gravity(fm.load_model())
    for q in ([0, -90, 0, 0], [30, -40, -70, 20], [0, 60, 100, 0]):
        assert np.allclose(g(np.radians(q)), arm.gravity_torques(q), atol=1e-6)
