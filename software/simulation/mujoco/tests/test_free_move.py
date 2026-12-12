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


def let_go_segments(bench):
    """Joint angles [deg] after each time the hand lets go, until it takes the tip again. The start of
    the run, before the hand first takes the tip, is not a let-go: the motors hold the arm then."""
    q = np.degrees(np.array(bench.log["q"]))
    held = np.array([h is not None for h in bench.log["hand"]])
    segs, start = [], None
    for k, h in enumerate(held):
        if not h and start is None:
            start = k
        elif h and start is not None:
            if start > 0:
                segs.append(q[start:k])
            start = None
    if start is not None:
        segs.append(q[start:])
    return segs


def inside(q):
    return np.all(q[:, :3] >= fm.SAFE_DEG[:3, 0]) and np.all(q[:, :3] <= fm.SAFE_DEG[:3, 1])


# Until 12 December 2026 these two tests checked the whole run, hand included: on the flat base the upper
# arm hit the table at about J2 = -116 deg, before the end of its range. On the one-piece pedestal the
# arm stands 17.9 mm higher and nothing stops it there, so they check what the soft wall itself does.

def test_wrong_masses_are_caught_by_soft_wall():
    """Links 50 % heavier: the arm falls, but once the hand lets go the soft wall keeps it inside its
    safe range. (While the hand holds the tip it can pull a joint past the end: a soft wall is weaker
    than a hand on purpose.)"""
    bench, results = fm.run(fm.TOUR_DEG, fm.RealArm(mass=1.5))
    assert any(r.verdict == "drops" for r in results)
    assert any("end of its range" in e for _, e in bench.events)
    segs = let_go_segments(bench)
    assert len(segs) == len(fm.TOUR_DEG)
    for q in segs:
        assert inside(q), f"J2 down to {q[:, 1].min():.1f} deg after letting go"


def test_without_compensation_wall_keeps_joints_in_range():
    """No compensation: each time the hand lets go the arm falls freely. The wall can't stop a fall
    from high up before the end of the range, but it brakes it to a few degrees past the end and pushes
    the arm back: it comes to rest well inside its range, in the wall. (Without the wall it rests on the
    end of the range, about 120 deg.)"""
    bench, _ = fm.run(fm.TOUR_DEG, ctl=fm.Controller(strength=0))
    over = 3.0   # deg past the end of the safe range, at most, during a fall
    back = 5.0   # deg inside the end, at least, where it comes to rest
    for q in let_go_segments(bench):
        assert np.all(q[:, :3] >= fm.SAFE_DEG[:3, 0] - over) and np.all(q[:, :3] <= fm.SAFE_DEG[:3, 1] + over), \
            f"J2 down to {q[:, 1].min():.1f} deg"
        rest = q[-1, :3]
        assert np.all(rest >= fm.SAFE_DEG[:3, 0] + back) and np.all(rest <= fm.SAFE_DEG[:3, 1] - back), \
            f"comes to rest at J2 {rest[1]:.1f} deg"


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
