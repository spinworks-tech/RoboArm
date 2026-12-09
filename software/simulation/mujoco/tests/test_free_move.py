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
    assert not bench.events                          # never reached a range edge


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


def test_wrong_masses_are_caught_at_range_edge():
    """Links 50 % heavier: the arm falls, but holds at the edge of its safe range."""
    bench, results = fm.run(fm.TOUR_DEG, fm.RealArm(mass=1.5))
    assert any(r.verdict == "drops" for r in results)
    assert any("reached its range edge" in e for _, e in bench.events)
    q = np.degrees(np.array(bench.log["q"]))
    assert np.all(q[:, :3] >= fm.SAFE_DEG[:3, 0]) and np.all(q[:, :3] <= fm.SAFE_DEG[:3, 1])


def test_gearbox_friction_hides_moderate_mass_error():
    _, results = fm.run(fm.TOUR_DEG, fm.RealArm(mass=1.3, friction=0.06))
    assert all(r.verdict == "stays" for r in results)


def test_range_edge_holds_then_frees():
    bench, results = fm.run(fm.LIMIT_DEG)
    msgs = [e for _, e in bench.events]
    assert msgs[0].startswith("J3 reached its range edge")
    assert "J3 free again" in msgs
    assert results[0].held == "J3"
    assert results[1].verdict == "stays" and not results[1].held
