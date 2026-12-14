"""sysid.py: the measuring script for the model fit (system identification), on the simulated arm."""
import json
import os
import time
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
        tries = tries[1:] if tries[0]["moved"] > 0.5 else tries   # started above the band: once, lower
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


def fake_poses_log(key, kt, fric, step=6.5):
    """A poses log as the test writes it, for an arm with torque per amp kt and friction fric (letting down)."""
    j = ["J1", "J2", "J3"].index(key)
    segs, rows = [], []
    for n, (q2, q3) in enumerate(sysid.POSES[key]):
        tau = gravity_torques([0, q2, q3, 0])[j]
        sg = 1 if tau >= 0 else -1
        edge = (abs(tau) - fric) / kt * 1000                 # mA towards lifting below which it lets down
        i = 3 * abs(tau) / 0.65 * 1000 + step
        while True:
            down = i < edge
            segs.append({"seg": len(segs), "kind": "band", "joint": key, "ma": sg * i, "pose": n,
                         "moved": -1.5 * sg if down else 0.0})
            rows.append([len(rows) * 0.1, len(segs) - 1, sg * i, 0.0, q2, q3, 0.0] + [0.0] * 8)
            if down:
                break
            i -= step
    return {"format": sysid.LOG_FORMAT, "test": "poses", "joint": key, "segments": segs, "rows": rows}


def test_fit_poses_finds_kt_and_friction():
    r = sysid.fit_poses([fake_poses_log("J2", 0.22, 0.03)], "J2")
    assert r["verdict"] == "ok" and r["poses"] == len(sysid.POSES["J2"])
    assert r["kt_nm_per_a"] == pytest.approx(0.22, rel=0.05)
    assert r["friction_down_nm"] == pytest.approx(0.03, abs=0.003)


def test_fit_poses_gears_that_hold_the_arm_on_their_own():
    """As the real elbow (2026-12-14): it only let down when pushed, at every pose."""
    r = sysid.fit_poses([fake_poses_log("J3", 0.22, 0.06)], "J3", kt_ref=0.22)
    assert r["verdict"] == "holds_itself"
    assert r["friction_down_nm"] == pytest.approx(0.06, abs=0.003)
    assert r["friction_down_min_nm"] <= 0.06


def test_fit_poses_unclear_and_too_few():
    doc = fake_poses_log("J2", 0.22, 0.03)
    assert sysid.fit_poses([doc], "J3")["verdict"] == "too_few"
    flat = fake_poses_log("J2", 0.22, 0.03)
    for s in flat["segments"]:                     # every pose lets down at the same current: no slope
        if s["moved"]:
            s["ma"] = 80.0
    assert sysid.fit_poses([flat], "J2")["verdict"] in ("unclear", "ok")


def test_result_file_roundtrip_and_words(tmp_path):
    doc = sysid.make_result([fake_poses_log("J2", 0.22, 0.03), fake_poses_log("J3", 0.22, 0.06)], ["a", "b"])
    assert doc["joints"]["J2"]["verdict"] == "ok" and doc["joints"]["J3"]["verdict"] == "holds_itself"
    path = tmp_path / "sysid.json"
    sysid.write_result(doc, str(path))
    back = json.loads(path.read_text())
    assert sysid.check_result(back)[0] is not None
    words = sysid.result_words(back)
    assert "Shoulder" in words[0] and "%" in words[0] and "Elbow" in words[1] and "on their own" in words[1]
    assert sysid.check_result({"format": "x"})[0] is None
    bad = dict(back, joints={"J2": {"verdict": "ok"}})
    assert sysid.check_result(bad)[0] is None


def test_start_problem_refuses_a_shoulder_that_would_have_to_lift():
    arm, _ = demo_arm(J2=-30)
    assert "lift" in sysid.start_problem(arm, "J2")       # first pose -15: it would have to lift
    assert sysid.start_problem(arm, "J2", from_pose=4) is None   # pose 4 is -30: no lift
    arm, _ = demo_arm()
    assert sysid.start_problem(arm, "J2") is None and sysid.start_problem(arm, "J3") is None


def test_stop_ends_a_measurement_with_every_motor_off(tmp_path):
    import threading
    arm, _ = demo_arm()
    o = opts(tmp_path, "poses", "--joint", "J2", "--try-s", "0.25")
    out = {}
    th = threading.Thread(target=lambda: out.update(sysid.measure(arm, "poses", "J2", o, demo=True, say=lambda m: None)))
    th.start()
    time.sleep(1.5)
    arm.stop_all()
    th.join(10)
    assert out["stop"] and out["path"]
    time.sleep(0.5)
    assert not any(s.torque for s in arm.states)
