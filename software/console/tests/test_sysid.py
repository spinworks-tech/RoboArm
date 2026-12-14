"""sysid.py: the measuring script for the model fit (system identification), on the simulated arm."""
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import sysid  # noqa: E402
from arm import JOINTS, Arm, add_sim_gravity, pos_from_deg  # noqa: E402
from hd1910 import MODE_POSITION, Bus, SimServo, SimTransport  # noqa: E402


def demo_arm(**start_deg):
    sv = [SimServo(j.id, start_pos=pos_from_deg(j.sign * start_deg.get(j.key, 0.0))) for j in JOINTS]
    t = SimTransport(sv)
    add_sim_gravity(t.servos, scale=1.3)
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
    o = opts(tmp_path, "poses", "--joint", "J2", "--max-poses", "1", "--try-s", "0.25", "--step-ma", "52")
    doc = load(sysid.run(arm, "poses", "J2", o, demo=True))
    assert doc["format"] == sysid.LOG_FORMAT and doc["test"] == "poses" and doc["stopped"] is None
    assert len(doc["columns"]) == len(doc["rows"][0]) == 15
    tries = [s for s in doc["segments"] if s["kind"] == "band"]
    moved = [s["moved"] for s in tries]
    assert min(moved) < -1 and max(moved) > 1              # it fell, then rose
    for k in ("J1", "J2", "J3"):
        st = arm.state(k)
        assert st.mode == MODE_POSITION and st.torque


def test_sweep_moves_at_the_set_speed(tmp_path):
    arm, _ = demo_arm()
    o = opts(tmp_path, "sweep", "--joint", "J1", "--speeds", "35", "--repeats", "1")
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
