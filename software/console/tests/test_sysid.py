"""sysid.py: the measuring script for the model fit (system identification), on the simulated arm."""
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import sysid  # noqa: E402
from arm import JOINTS, Arm, add_sim_gravity, gravity_torques, pos_from_deg  # noqa: E402
from hd1910 import MODE_POSITION, Bus, SimServo, SimTransport  # noqa: E402


def demo_arm(scale=1.3, **start_deg):
    sv = [SimServo(j.id, start_pos=pos_from_deg(j.sign * start_deg.get(j.key, 0.0))) for j in JOINTS]
    t = SimTransport(sv)
    add_sim_gravity(t.servos, scale=scale)
    arm = Arm(Bus(t))
    arm.connect()
    return arm, t


def opts(tmp_path, *args):
    return sysid.options([*args, "--yes", "--out", str(tmp_path), "--settle-s", "0.05"])


def load(path):
    with open(path) as f:
        return json.load(f)


def test_default_poses_are_safe_and_bad_ones_refused():
    for key, poses in sysid.POSES.items():
        for q2, q3 in poses:
            assert sysid.pose_problem(q2, q3) is None, (key, q2, q3)
    assert sysid.pose_problem(-90, 0)            # upper arm too far over
    assert sysid.pose_problem(-60, -60 + 150)    # forearm pointing down at the table
    assert sysid.pose_problem(-70, 60)           # wrist low
    assert sysid.path_problem((-60, -40), (-60, 60))   # fine at both ends, not on the way


def test_poses_logs_a_band_and_ends_holding(tmp_path):
    arm, _ = demo_arm()
    o = opts(tmp_path, "poses", "--joint", "J2", "--max-poses", "2", "--try-s", "0.25", "--step-ma", "26")
    doc = load(sysid.run(arm, "poses", "J2", o, demo=True))
    assert doc["format"] == sysid.LOG_FORMAT and doc["test"] == "poses" and doc["stopped"] is None
    assert len(doc["columns"]) == len(doc["rows"][0]) == 15
    for pose in (0, 1):
        tries = [s for s in doc["segments"] if s["kind"] == "band" and s["pose"] == pose]
        ma = [s["ma"] for s in tries]
        assert ma == sorted(ma, reverse=True)              # stepping down from above what holds it
        assert all(abs(s["moved"]) <= 0.5 for s in tries[:-1]) and tries[-1]["moved"] < -0.5   # still, then lets down
    moves = [s for s in doc["segments"] if s["kind"] == "move"]
    assert len(moves) == 2                                 # no lifting back after letting down: on to the next pose
    for k in ("J1", "J2", "J3"):
        st = arm.state(k)
        assert st.mode == MODE_POSITION and st.torque


def test_sweep_moves_at_the_set_speed(tmp_path):
    arm, _ = demo_arm()
    with pytest.raises(SystemExit):                # the base waits for a longer lead
        opts(tmp_path, "sweep", "--joint", "J1")
    o = opts(tmp_path, "sweep", "--joint", "J1", "--base-ok", "--speeds", "35", "--repeats", "1")
    doc = load(sysid.run(arm, "sweep", "J1", o, demo=True))
    sweeps = [s for s in doc["segments"] if s["kind"] == "sweep"]
    assert [s["target"]["J1"] for s in sweeps] == [60.0, -60.0]
    assert sweeps[0]["dps"] == pytest.approx(35.2, abs=0.1)
    q1 = [r[3] for r in doc["rows"] if r[1] == sweeps[0]["seg"]]
    assert max(q1) > 58 and min(q1) < -55


def test_steps_push_both_ways_and_return(tmp_path):
    arm, _ = demo_arm()
    o = opts(tmp_path, "steps", "--joint", "J3", "--deltas", "200", "--step-s", "0.4")
    doc = load(sysid.run(arm, "steps", "J3", o, demo=True))
    steps = [s for s in doc["segments"] if s["kind"] == "step"]
    assert len(steps) == 2 and steps[0]["moved"] > 1 and steps[1]["moved"] < -1
    assert arm.state("J3").angle == pytest.approx(60, abs=1.5)


def test_refuses_to_start_outside_the_safe_poses(tmp_path):
    arm, _ = demo_arm(J2=-70, J3=80)               # forearm pointing at the table
    with pytest.raises(SystemExit, match="Not starting"):
        sysid.run(arm, "sweep", "J2", opts(tmp_path, "sweep"), demo=True)
    assert not arm.state("J2").torque


def test_a_return_that_fails_stops_the_test_and_keeps_the_log(tmp_path):
    arm, _ = demo_arm()
    arm.state("J3").strength_ma = 60.0             # too weak to turn the simulated gears: it can't get there
    o = opts(tmp_path, "steps", "--joint", "J3", "--deltas", "200", "--step-s", "0.3")
    path = sysid.run(arm, "steps", "J3", o, demo=True)
    doc = load(path)
    assert "Did not get to" in doc["stopped"] or "can't reach" in doc["stopped"]   # its own check or the stuck warning
    assert not [s for s in doc["segments"] if s["kind"] == "step"]   # nothing was pushed


def test_poses_pull_clearly_forwards():
    """2026-12-14: at a nearly balanced pose the real arm was back-heavy and crept backwards 84 deg."""
    for key, poses in sysid.POSES.items():
        j = ["J1", "J2", "J3"].index(key)
        for q2, q3 in poses:
            assert abs(gravity_torques([0, q2, q3, 0])[j]) >= sysid.MIN_POSE_NM[key], (key, q2, q3)
            assert q2 - q3 <= -sysid.MIN_LEAN_DEG, (key, q2, q3)   # the forearm leans forwards
        shoulder = [q2 for q2, _ in poses]
        if key == "J2":                                       # the shoulder never has to lift itself
            assert all(b <= a - 5 for a, b in zip(shoulder, shoulder[1:]))
        else:
            assert shoulder == sorted(shoulder, reverse=True)


def test_an_arm_pulling_the_other_way_is_not_pushed_over(tmp_path):
    """The weight pulls the other way to the model's (2026-12-14: a back-heavy arm crept back 84 deg):
    at most two creeps the wrong way per pose, and the joint never wanders far from its pose."""
    arm, _ = demo_arm(scale=-1.3)
    o = opts(tmp_path, "poses", "--joint", "J2", "--max-poses", "3", "--try-s", "0.25")
    doc = load(sysid.run(arm, "poses", "J2", o, demo=True))
    for pose in (0, 1, 2):
        tries = [s for s in doc["segments"] if s["kind"] == "band" and s["pose"] == pose]
        assert tries and sum(s["moved"] > 0.5 for s in tries) <= 2
    for seg in doc["segments"]:
        if seg["kind"] == "band":
            q2 = [r[4] for r in doc["rows"] if r[1] == seg["seg"]]
            assert max(abs(q - seg["q2"]) for q in q2) < sysid.DRIFT_DEG + o.max_move + 2.5   # + the move's tolerance


def test_from_pose_carries_on(tmp_path):
    arm, _ = demo_arm()
    o = opts(tmp_path, "poses", "--joint", "J2", "--from-pose", "6", "--try-s", "0.25", "--step-ma", "26")
    doc = load(sysid.run(arm, "poses", "J2", o, demo=True))
    assert sorted({s["pose"] for s in doc["segments"] if s["kind"] == "band"}) == [5, 6]
