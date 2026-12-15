import os
import sys
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from arm import (  # noqa: E402
    TEACH_FORMAT, TEACH_GRAB_MA, TEACH_GRAB_MAX_MA, TEACH_GRAB_MIN_MA, TEACH_MAX_DPS, TEACH_MAX_PAUSE_S, TEACH_MIN_MOVE_S, TeachSequence, check_sequence, move_time,
    read_sequence_file, smooth_step, waypoint_problems,
    DOCK_JOINTS, DOCK_POSE, GRIPPER_CLOSED_DEG, GRIPPER_OPEN_MARGIN_DEG, JOINTS, Arm, deg_from_pos, pos_from_deg,
)
from hd1910 import (  # noqa: E402
    ADDR_GOAL_CURRENT, MA_PER_UNIT, ADDR_KP_LIVE, ADDR_LOCK, ADDR_MAX_ANGLE, ADDR_MIN_ANGLE, ADDR_OFFSET, CENTER, MODE_CURRENT, MODE_POSITION, MODE_SPEED, Bus, Feedback,
    SimServo, SimTransport, dec_sm, enc_sm, le16,
)


def make_arm(servos=None):
    t = SimTransport(servos)
    arm = Arm(Bus(t))
    arm.connect()
    return arm, t


def raw(key, deg):
    """The servo's position for a joint angle in the model's direction (the shoulder and elbow count the
    other way: Joint.sign)."""
    return pos_from_deg(next(j for j in JOINTS if j.key == key).sign * deg)


def settle(arm, secs):
    end = time.monotonic() + secs
    while time.monotonic() < end:
        arm.poll()
        time.sleep(0.01)


def test_sign_magnitude():
    assert enc_sm(-1) == 0x8001 and dec_sm(0x8001) == -1
    assert enc_sm(-5, 10) == 0x405 and dec_sm(0x405, 10) == -5
    assert dec_sm(enc_sm(1234)) == 1234


def test_feedback_parse():
    d = bytearray(15)
    d[0:2] = le16(enc_sm(-10))
    d[4:6] = le16(enc_sm(-250, 10))
    d[6], d[7], d[9], d[10] = 61, 33, 0b100, 1
    d[13:15] = le16(enc_sm(20))
    f = Feedback.parse(bytes(d))
    assert (f.pos, f.load, f.volt, f.temp, f.current) == (-10, -25.0, 6.1, 33, 130.0)


def test_angles():
    assert deg_from_pos(CENTER) == 0
    assert deg_from_pos(0) == -180
    assert round(deg_from_pos(CENTER + 1024)) == 90
    assert pos_from_deg(-500) == 0 and pos_from_deg(500) == 4095


def test_connect_finds_all_joints():
    arm, _ = make_arm()
    assert all(s.online for s in arm.states)
    assert arm.state("J1").orig_mode == 4


@pytest.mark.parametrize("bit,sense", [(15, 1), (15, -1), (11, 1), (11, -1)])
@pytest.mark.parametrize("start", [2400, 1700, CENTER + 1, 100])
def test_center_here_any_offset_convention(bit, sense, start):
    arm, t = make_arm([SimServo(1, start_pos=start, ofs_bit=bit, ofs_sense=sense)])
    st = arm.state("J1")
    ok, msg = arm.center_here(st)
    assert ok, msg
    assert abs(arm.bus.feedback(1).pos - CENTER) <= 1
    assert t.servos[0].mem[ADDR_LOCK] == 1          # EEPROM locked again


def test_center_here_twice_is_stable():
    arm, _ = make_arm([SimServo(1, start_pos=2500)])
    st = arm.state("J1")
    assert arm.center_here(st)[0]
    assert arm.center_here(st)[0]
    assert abs(arm.bus.feedback(1).pos - CENTER) <= 1


def test_center_here_to_a_target_angle():
    arm, _ = make_arm([SimServo(4, start_pos=1000)])
    ok, msg = arm.center_here(arm.state("J4"), 71.4)
    assert ok, msg
    assert abs(-deg_from_pos(arm.bus.feedback(4).pos) - 71.4) <= 0.2       # the gripper counts the other way


def test_centre_all_in_the_dock():
    starts = {1: 2300, 2: 1800, 3: 2600, 4: 3000}
    arm, t = make_arm([SimServo(i, start_pos=p) for i, p in starts.items()])
    arm.hold(arm.state("J3"), True)
    ok, msg = arm.center_all_here()
    assert ok, msg
    for k, deg in DOCK_POSE.items():
        st = arm.state(k)
        assert abs(st.joint.sign * deg_from_pos(arm.bus.feedback(st.id).pos) - deg) <= 0.2 and not st.torque
    assert t.servos[3].r2(ADDR_OFFSET) == 0                     # the gripper is not changed
    assert arm.bus.feedback(4).pos == 3000
    # pressed again in the same place, nothing moves
    ok, msg = arm.center_all_here()
    assert ok, msg
    assert abs(arm.state("J3").joint.sign * deg_from_pos(arm.bus.feedback(3).pos) - DOCK_POSE["J3"]) <= 0.2


def test_dock_pose_is_inside_the_safe_ranges():
    for k, deg in DOCK_POSE.items():
        j = next(j for j in JOINTS if j.key == k)
        assert j.min_deg < deg < j.max_deg


def test_centre_all_saves_nothing_if_a_joint_is_missing():
    arm, t = make_arm([SimServo(1, start_pos=2300), SimServo(3, start_pos=2600)])
    ok, msg = arm.center_all_here()
    assert not ok and "Nothing saved" in msg and "Shoulder" in msg
    assert all(s.r2(ADDR_OFFSET) == 0 for s in t.servos)


def test_gripper_closed_then_open():
    arm, t = make_arm([SimServo(4, start_pos=900)])
    g = t.servos[0]
    ok, msg = arm.gripper_closed_here()
    assert ok, msg
    assert abs(-deg_from_pos(arm.bus.feedback(4).pos) - GRIPPER_CLOSED_DEG) <= 0.2   # it counts the other way
    assert g.r2(ADDR_MIN_ANGLE) == pos_from_deg(-GRIPPER_CLOSED_DEG)       # so closed is the servo's lowest angle
    # too little travel: not opened yet
    ok, msg = arm.gripper_open_here()
    assert not ok and "Open it fully" in msg
    # opened by hand to the other end, about 123 deg away as on the first arm (the servo counts up)
    g.raw += 123 / 360 * 4096
    ok, msg = arm.gripper_open_here()
    assert ok, msg
    open_deg = arm.state("J4").angle
    assert abs(open_deg - (GRIPPER_CLOSED_DEG - 123)) <= 0.2
    assert g.r2(ADDR_MAX_ANGLE) == pos_from_deg(-round(open_deg + GRIPPER_OPEN_MARGIN_DEG, 1))
    assert g.mem[ADDR_LOCK] == 1 and not arm.state("J4").torque


def test_center_restores_offset_when_servo_ignores_it():
    s = SimServo(1, start_pos=2500)
    s.offset = lambda: 0                              # firmware that ignores the offset register
    s.mem[ADDR_OFFSET:ADDR_OFFSET + 2] = le16(77)
    arm, _ = make_arm([s])
    ok, msg = arm.center_here(arm.state("J1"))
    assert not ok and "put back" in msg
    assert s.r2(ADDR_OFFSET) == 77


def test_move_to_center_and_go_to():
    arm, _ = make_arm([SimServo(2, start_pos=2300)])
    st = arm.state("J2")
    arm.move_to_center(st, dps=90)
    settle(arm, 0.8)
    assert abs(st.angle) < 0.5 and st.torque and st.mode == MODE_POSITION
    arm.go_to(st, 10)
    settle(arm, 0.6)
    assert abs(st.angle - 10) < 0.5


def test_go_to_is_clamped_to_safe_range():
    arm, _ = make_arm([SimServo(2)])
    st = arm.state("J2")
    arm.hold(st, True)
    msg = arm.go_to(st, 170)
    assert st.goal_deg == JOINTS[1].max_deg and "safe range" in msg


def test_hold_does_not_jump():
    arm, _ = make_arm([SimServo(3, start_pos=2600)])
    st = arm.state("J3")
    before = st.angle
    arm.hold(st, True)
    settle(arm, 0.3)
    assert abs(st.angle - before) < 0.5


def test_speed_mode_stops_at_limit():
    arm, _ = make_arm([SimServo(2, start_pos=raw("J2", 100))])
    st = arm.state("J2")
    arm.set_mode(st, MODE_SPEED)
    arm.hold(st, True)
    arm.set_speed(st, 60)
    events = []
    end = time.monotonic() + 1.5
    while time.monotonic() < end:
        events += arm.poll()
        time.sleep(0.01)
    assert any("safe limit" in e for e in events)
    assert st.speed_dps == 0
    assert st.angle <= JOINTS[1].max_deg + 1


def test_force_mode_direction_and_limit():
    """+ pushes towards + angles (the simulated servo, like the HD1910M, turns against the current's sign),
    and the watchdog stops it before the end of the range."""
    arm, _ = make_arm([SimServo(2, start_pos=raw("J2", 100))])
    st = arm.state("J2")
    arm.set_mode(st, MODE_CURRENT)
    arm.hold(st, True)
    arm.set_force(st, 400)
    events = []
    end = time.monotonic() + 1.5
    while time.monotonic() < end:
        events += arm.poll()
        time.sleep(0.01)
    assert any("safe limit (+120" in e for e in events), events
    assert 100 < st.angle <= JOINTS[1].max_deg + 1
    assert st.force_ma == 0


def test_force_mode_capped():
    arm, _ = make_arm([SimServo(4)])
    st = arm.state("J4")
    arm.set_mode(st, MODE_CURRENT)
    arm.hold(st, True)
    arm.set_force(st, 99999)
    assert st.force_ma <= min(1500, st.prot_ma)


def test_change_id():
    arm, t = make_arm([SimServo(1)])
    ok, msg = arm.change_id(1, 3)
    assert ok, msg
    assert t.servos[0].sid == 3 and t.servos[0].mem[ADDR_LOCK] == 1
    assert arm.state("J3").online and not arm.state("J1").online


def test_change_id_refuses_taken_id():
    arm, _ = make_arm([SimServo(1), SimServo(2)])
    ok, msg = arm.change_id(1, 2)
    assert not ok and "already uses" in msg


def test_duplicate_ids_are_invisible():
    arm, _ = make_arm([SimServo(1), SimServo(1)])
    assert arm.scan(5) == []


def test_settings_roundtrip():
    arm, t = make_arm([SimServo(9)])                     # not an arm joint: angles as the servo counts them
    s = arm.read_settings(9)
    assert s["kp"] == 32 and s["min_angle"] == -180 and s["max_angle"] >= 179.9
    ok, _ = arm.write_settings(9, {"kp": 40, "max_angle": 90, "prot_current": 1300})
    assert ok
    s = arm.read_settings(9)
    assert s["kp"] == 40 and s["max_angle"] == 90 and s["prot_current"] == 1300
    assert t.servos[0].mem[ADDR_KP_LIVE] == 40           # applied at once, not only after power-off


def test_angle_limits_of_a_reversed_joint():
    """The shoulder counts the other way: its lowest angle is the servo's highest, and back."""
    arm, t = make_arm([SimServo(2)])
    ok, msg = arm.write_settings(2, {"min_angle": -100, "max_angle": 60})
    assert ok, msg
    s = arm.read_settings(2)
    assert s["min_angle"] == -100 and s["max_angle"] == 60
    assert t.servos[0].r2(ADDR_MIN_ANGLE) == pos_from_deg(-60) and t.servos[0].r2(ADDR_MAX_ANGLE) == pos_from_deg(100)
    ok, msg = arm.write_settings(2, {"max_angle": -110})
    assert not ok and "below" in msg


def test_shoulder_and_elbow_count_the_other_way():
    """Measured in the dock (2026-12-13): the servos read shoulder +46, elbow -133 where the model has
    about -50 and +130. + on screen must turn them as in the simulator."""
    arm, t = make_arm([SimServo(2, start_pos=pos_from_deg(46.1)), SimServo(3, start_pos=pos_from_deg(-133.3))])
    j2, j3 = arm.state("J2"), arm.state("J3")
    assert abs(j2.angle + 46.1) < 0.1 and abs(j3.angle - 133.3) < 0.1
    arm.hold(j2, True)
    arm.go_to(j2, -30)
    settle(arm, 1.0)
    assert abs(t.servos[0].present() - pos_from_deg(30)) <= 2 and abs(j2.angle + 30) < 0.3


def test_settings_validation():
    arm, _ = make_arm([SimServo(2)])
    assert not arm.write_settings(2, {"kp": 999})[0]
    assert not arm.write_settings(2, {"min_angle": 50, "max_angle": 10})[0]


def test_stop_all():
    arm, _ = make_arm()
    for st in arm.states:
        arm.hold(st, True)
    arm.stop_all()
    arm.poll()
    assert not any(st.torque for st in arm.states)


def test_shutdown_restores_factory_mode():
    arm, t = make_arm([SimServo(1)])
    st = arm.state("J1")
    arm.set_mode(st, MODE_SPEED)
    arm.shutdown(relax=True)
    assert t.servos[0].mem[33] == 4


def test_recording(tmp_path):
    arm, _ = make_arm()
    path = arm.start_recording(str(tmp_path))
    arm.poll()
    arm.poll()
    arm.stop_recording()
    lines = open(path).read().splitlines()
    assert lines[0].startswith("time_s") and len(lines) == 1 + 2 * 4


# ---- free move (issue #15) ------------------------------------------------------------------
import json  # noqa: E402

from arm import FREE_CAP_MA, add_sim_gravity, free_move_currents, gravity_torques  # noqa: E402

# poses and torques from MuJoCo (software/simulation/mujoco/gravity_table.py); npm test checks the same file
GRAVITY_CASES = os.path.join(os.path.dirname(__file__), "..", "..", "simulation", "mujoco", "gravity_cases.json")


def test_gravity_torques_match_mujoco():
    with open(GRAVITY_CASES, encoding="utf-8") as f:
        cases = json.load(f)["cases"]
    assert len(cases) > 100
    for c in cases:
        mine = gravity_torques(c["deg"])
        for j in range(4):
            assert abs(mine[j] - c["torque_Nm"][j]) <= max(1e-4, 0.01 * abs(c["torque_Nm"][j])), c


def test_free_move_currents():
    still = [0.0] * 4
    ma, wall = free_move_currents([0, -90, 0, 0], still)["J2"]
    assert abs(ma - 190) < 5 and not wall                     # issue #15: ~190 mA straight out
    assert free_move_currents([0, -90, 0, 0], still, strength=0.5)["J2"][0] == int(ma / 2 / 6.5) * 6.5
    assert free_move_currents([0, -90, 0, 0], still, flip={"J2": True})["J2"][0] == -ma
    low = free_move_currents([0, -115, 0, 0], still, strength=0)["J2"]
    assert low[1] and low[0] > 200
    high = free_move_currents([0, 0, 145, 0], still, strength=0)["J3"]
    assert high[1] and high[0] < 0
    moving = free_move_currents([0, -112, 0, 0], [0, -40, 0, 0], strength=0)["J2"][0]
    assert moving > free_move_currents([0, -112, 0, 0], still, strength=0)["J2"][0]
    assert free_move_currents([0, -119, 0, 0], [0, -200, 0, 0], strength=3)["J2"][0] <= FREE_CAP_MA


def free_arm(scale=1.0):
    arm, t = make_arm([SimServo(1, start_pos=raw("J1", 20)), SimServo(2, start_pos=raw("J2", -90)),
                       SimServo(3, start_pos=raw("J3", 0)), SimServo(4)])
    add_sim_gravity(t.servos, scale)
    return arm, t


def settle_events(arm, secs):
    events = []
    end = time.monotonic() + secs
    while time.monotonic() < end:
        events += arm.poll()
        time.sleep(0.01)
    return events


def test_free_move_carries_the_arm():
    arm, _ = free_arm()
    base = arm.state("J1")
    arm.hold(base, True)
    msg = arm.start_free_move(strength=1.0)
    assert arm.free_move_on, msg
    j2, j3 = arm.state("J2"), arm.state("J3")
    assert j2.mode == MODE_CURRENT and j2.torque and j3.mode == MODE_CURRENT and j3.torque
    assert not base.torque                                    # the base turns freely
    assert abs(j2.force_ma - 190) < 10
    settle(arm, 0.5)
    assert abs(j2.angle + 90) < 1 and abs(j3.angle) < 1


def test_free_move_moved_by_hand_stays():
    arm, t = free_arm()
    arm.start_free_move()
    t.servos[1].raw = raw("J2", -40)                          # the hand moves the shoulder
    t.servos[2].raw = raw("J3", -70)                          # and the elbow
    settle(arm, 0.5)
    assert abs(arm.state("J2").angle + 40) < 1 and abs(arm.state("J3").angle + 70) < 1
    assert arm.free_move_on


def test_free_move_heavier_arm_caught_by_soft_wall():
    arm, _ = free_arm(scale=3.0)
    arm.start_free_move()
    events = settle_events(arm, 1.5)
    a = arm.state("J2").angle
    assert JOINTS[1].min_deg < a < -100
    assert any("end of its safe range" in e for e in events), events


def test_free_move_off_holds():
    arm, _ = free_arm()
    arm.start_free_move()
    settle(arm, 0.2)
    arm.stop_free_move()
    j2 = arm.state("J2")
    assert not arm.free_move_on and j2.mode == MODE_POSITION and j2.torque
    settle(arm, 0.3)
    assert abs(j2.angle + 90) < 1


def test_stop_ends_free_move():
    arm, t = free_arm()
    arm.start_free_move()
    arm.stop_all()
    settle(arm, 0.2)
    assert not arm.free_move_on
    assert all(s.mem[40] == 0 for s in t.servos)


def test_changing_a_joint_ends_free_move():
    arm, _ = free_arm()
    arm.start_free_move()
    arm.set_mode(arm.state("J2"), MODE_SPEED)
    events = settle_events(arm, 0.1)
    assert not arm.free_move_on and any(e.startswith("Free move ended") for e in events), events
    j3 = arm.state("J3")
    assert j3.mode == MODE_POSITION and j3.torque


def test_free_move_needs_shoulder_and_elbow():
    arm, _ = make_arm([SimServo(2)])
    msg = arm.start_free_move()
    assert not arm.free_move_on and "J3 Elbow" in msg


# ---- the arm profile and the gripper's calibrated range ----
from arm import (  # noqa: E402
    PROFILE_FORMAT, check_profile, default_profile, read_profile_file, write_profile_file,
)


def calibrated_gripper(start=900, travel=123):
    arm, t = make_arm([SimServo(4, start_pos=start)])
    assert arm.gripper_closed_here()[0]
    t.servos[0].raw += travel / 360 * 4096                    # opened by hand (the servo counts up)
    ok, msg = arm.gripper_open_here()
    assert ok, msg
    return arm, t


def test_gripper_range_comes_from_its_calibration():
    arm, t = make_arm([SimServo(4)])
    st = arm.state("J4")
    assert (st.min_deg, st.max_deg) == (JOINTS[3].min_deg, JOINTS[3].max_deg)   # not calibrated: the model's
    arm, t = calibrated_gripper()
    st = arm.state("J4")
    assert st.max_deg == GRIPPER_CLOSED_DEG and abs(st.min_deg - (GRIPPER_CLOSED_DEG - 123 + 2)) < 0.2
    arm.hold(st, True)
    msg = arm.go_to(st, -170)
    assert "limited" in msg and st.goal_deg == round(st.min_deg, 1)
    # a new connection reads it back from the servo
    arm2 = Arm(Bus(t))
    arm2.connect()
    assert arm2.state("J4").range == st.range


def test_save_closed_clears_an_old_open_limit():
    arm, t = make_arm([SimServo(4, start_pos=900)])
    t.servos[0].mem[ADDR_MAX_ANGLE:ADDR_MAX_ANGLE + 2] = le16(pos_from_deg(100))   # left over, in the way
    assert arm.gripper_closed_here()[0]
    st = arm.state("J4")
    assert st.max_deg == GRIPPER_CLOSED_DEG and st.min_deg == JOINTS[3].min_deg   # open side: the model's, until Save open


def test_profile_defaults_and_checks():
    p = default_profile()
    assert check_profile(p)[0] == p
    assert all(p["joints"][j.key]["sign"] == j.sign for j in JOINTS) and p["dock_pose"] == DOCK_POSE
    assert check_profile({"format": "something else"})[0] is None
    assert "newer" in check_profile({**p, "version": 99})[1]
    assert check_profile({**p, "joints": {"J2": {"sign": 2}}})[0] is None
    assert check_profile({**p, "dock_pose": {"J2": 500}})[0] is None
    partial, _ = check_profile({"format": PROFILE_FORMAT, "version": 1, "joints": {"J1": {"sign": 1}}})
    assert partial["joints"]["J1"]["sign"] == 1 and partial["joints"]["J2"]["sign"] == JOINTS[1].sign


def test_apply_profile_flips_a_joint_and_switches_it_off():
    arm, _ = make_arm([SimServo(1, start_pos=pos_from_deg(30)), SimServo(2)])
    base = arm.state("J1")
    arm.hold(base, True)
    a = base.angle
    p = default_profile()
    p["joints"]["J1"]["sign"] = -base.joint.sign
    p["dock_pose"]["J2"] = -45.0
    ok, msg = arm.apply_profile(p)
    assert ok and "Base" in msg and "Dock angle of the shoulder" in msg, msg
    assert abs(base.angle + a) < 0.1 and not base.torque
    assert arm.dock_pose["J2"] == -45.0
    assert arm.apply_profile(p) == (True, "Profile in use: nothing changed.")


def test_calibrate_in_the_dock_uses_the_profile():
    arm, t = make_arm([SimServo(i, start_pos=2000 + 50 * i) for i in (1, 2, 3)])
    p = default_profile()
    p["dock_pose"] = {"J1": 80.0, "J2": -40.0, "J3": 120.0}
    assert arm.apply_profile(p)[0]
    ok, msg = arm.center_all_here()
    assert ok and "shoulder -40°" in msg, msg
    for k, deg in p["dock_pose"].items():
        assert abs(arm.state(k).angle - deg) <= 0.2


def test_profile_file_round_trip_puts_back_the_calibration(tmp_path):
    arm, t = calibrated_gripper()
    j4 = t.servos[0]
    good_off, good_range = j4.r2(ADDR_OFFSET), arm.state("J4").range
    path = str(tmp_path / "profile.json")
    write_profile_file(path, arm.export_profile())
    p, why = read_profile_file(path)
    assert p and p["servos"]["J4"]["offset"] == good_off, why
    # the servo loses its calibration (a factory reset, or another console)
    ok, _ = arm.write_settings(4, {"min_angle": -180, "max_angle": 179.9, "kp": 50})
    assert ok
    j4.mem[ADDR_OFFSET:ADDR_OFFSET + 2] = le16(0)
    changes = arm.servo_changes(p)
    assert any("Lowest angle" in c for c in changes) and any("Highest angle" in c for c in changes), changes
    assert not any("centre" in c for c in changes)
    ok, msg = arm.restore_servos(p)                           # without the centres
    assert ok, msg
    assert arm.state("J4").range == good_range and j4.r2(ADDR_OFFSET) == 0
    assert arm.read_settings(4)["kp"] == 32
    assert "centre" in arm.servo_changes(p, centres=True)[-1]
    ok, msg = arm.restore_servos(p, centres=True)
    assert ok and j4.r2(ADDR_OFFSET) == good_off and j4.mem[ADDR_LOCK] == 1, msg
    assert arm.restore_servos(p, centres=True) == (True, "The servos already hold the values in the file: nothing to write.")


def test_profile_file_errors(tmp_path):
    assert "no file" in read_profile_file(str(tmp_path / "missing.json"))[1]
    bad = tmp_path / "bad.json"
    bad.write_text("{not json")
    assert read_profile_file(str(bad))[0] is None


def test_angle_limits_narrow_a_joint_for_the_console_too():
    """Short cables: the shoulder is limited to -60..+30 on tab 5; moves, the watchdog and the free-move wall
    keep to it, and a new connection reads it back."""
    arm, t = make_arm([SimServo(2, start_pos=raw("J2", 0))])
    st = arm.state("J2")
    ok, msg = arm.write_settings(2, {"min_angle": -60, "max_angle": 30})
    assert ok, msg
    assert (st.min_deg, st.max_deg) == (-60, 30)
    arm.hold(st, True)
    assert "limited" in arm.go_to(st, 80) and st.goal_deg == 30
    arm.set_mode(st, MODE_SPEED)
    arm.hold(st, True)
    arm.set_speed(st, -60)
    events = settle_events(arm, 1.5)
    assert any("safe limit (-60" in e for e in events), events
    assert st.angle > -62
    wall = free_move_currents([0, -55, 0, 0], [0] * 4, strength=0, ranges={"J2": (-60, 30)})["J2"]
    assert wall[1] and wall[0] > 0                               # pushes back towards the allowed range
    arm2 = Arm(Bus(t))
    arm2.connect()
    assert arm2.state("J2").range == (-60, 30)
    ok, _ = arm.write_settings(2, {"min_angle": -180, "max_angle": 179.9})   # wider than the model: no change
    assert ok and st.range is None and (st.min_deg, st.max_deg) == (-120, 120)


def test_set_limits_from_the_move_tab():
    arm, t = make_arm([SimServo(2, start_pos=raw("J2", 10)), SimServo(4)])
    st = arm.state("J2")
    ok, msg = arm.set_limits(st, -60, 30)
    assert ok and "-60.0..+30.0" in msg, msg
    assert st.range == (-60, 30)
    ok, msg = arm.set_limits(st, 20, 40)                        # the shoulder is at +10: outside
    assert not ok and "Move it inside" in msg and st.range == (-60, 30)
    assert not arm.set_limits(st, 30, -60)[0]
    ok, msg = arm.set_limits(st, -999, 999)                     # beyond the safe range: no limits
    assert ok and "no limits" in msg and st.range is None, msg
    assert arm.read_settings(2)["min_angle"] <= -179.9 and arm.read_settings(2)["max_angle"] >= 179.9
    assert not arm.set_limits(arm.state("J4"), -40, 60)[0]      # the gripper: Save closed / Save open


# ---- teach and replay (the same cases as the web console's tests) ------------------------------
POSE = {"J1": 10.0, "J2": -20.0, "J3": 30.0, "J4": 0.0}


def wp(deg, pause=0.0, gripper=None):
    return {"deg": dict(deg), "pause_s": pause, "gripper": gripper}


def shift(pose, **d):
    return {k: v + d.get(k, 0.0) for k, v in pose.items()}


def here(arm):
    return arm.pose_now()[0]


def play_out(arm, secs, each=lambda a: None):
    """Poll until the replay ends (or secs pass). -> events; calls each(arm) after every reading."""
    events = []
    end = time.monotonic() + secs
    while arm.play_on and time.monotonic() < end:
        events += arm.poll()
        each(arm)
        time.sleep(0.01)
    return events


def test_teach_smooth_curve_and_move_time():
    assert smooth_step(0) == (0, 0) and smooth_step(1) == (1, 0) and smooth_step(0.5) == (0.5, 1.875)
    assert smooth_step(-1) == (0, 0)
    assert move_time({"J1": 0, "J2": 0}, {"J1": 60, "J2": -10}, 30) == 3.75
    assert move_time({"J1": 0}, {"J1": 2}, 30) == TEACH_MIN_MOVE_S
    assert move_time({"J1": 5}, {"J1": 5}, 30) == 0


def test_teach_editing_a_sequence():
    s = TeachSequence()
    s.add(POSE)
    s.add(shift(POSE, J1=10.04))
    assert s.add(shift(POSE, J1=5), 0) == 1
    assert [w["deg"]["J1"] for w in s.waypoints] == [10, 15, 20]
    assert s.move(2, -1) == 1
    assert [w["deg"]["J1"] for w in s.waypoints] == [10, 20, 15]
    assert s.move(0, -1) == 0
    s.set_pause(1, 2.345)
    s.set_gripper(1, "close")
    s.replace(1, shift(POSE, J1=-15))
    assert s.waypoints[1] == {"deg": shift(POSE, J1=-15), "pause_s": 2.3, "gripper": "close", "grab_ma": 500.0}
    s.set_pause(0, 999)
    assert s.waypoints[0]["pause_s"] == TEACH_MAX_PAUSE_S
    with pytest.raises(ValueError):
        s.set_gripper(0, "squeeze")
    assert s.uses_gripper_actions
    s.remove(1)
    assert not s.uses_gripper_actions and len(s) == 2


def test_teach_sequence_file_round_trip_and_checks(tmp_path):
    s = TeachSequence([], 45)
    s.add(POSE)
    s.add(shift(POSE, J2=70))
    s.set_gripper(1, "open")
    s.set_pause(0, 1.5)
    path = str(tmp_path / "seq.json")
    write_profile_file(path, s.to_file())
    back, why = read_sequence_file(path)
    assert back, why
    assert back.waypoints == s.waypoints and back.speed_dps == 45
    file = s.to_file()
    assert check_sequence({"format": "roboarm-profile"})[0] is None
    assert "newer" in check_sequence(dict(file, version=9))[1]
    bad = lambda w: check_sequence(dict(file, waypoints=[w]))[1]  # noqa: E731
    assert "shoulder" in bad({"deg": dict(POSE, J2=130)})
    assert "elbow" in bad({"deg": dict(POSE, J3="x")})
    assert "pause" in bad({"deg": POSE, "pause_s": -1})
    assert "gripper" in bad({"deg": POSE, "gripper": "squeeze"})
    assert "list" in check_sequence(dict(file, waypoints=None))[1]
    d, _ = check_sequence({"format": TEACH_FORMAT, "version": 1, "waypoints": [{"deg": POSE}], "speed_dps": 1000})
    assert d.waypoints[0] == {"deg": POSE, "pause_s": 0.0, "gripper": None, "grab_ma": 500.0} and d.speed_dps == TEACH_MAX_DPS
    assert "no file" in read_sequence_file(str(tmp_path / "nothing.json"))[1]


def test_teach_waypoints_outside_a_joints_range():
    wps = [wp(POSE), wp(shift(POSE, J2=-20))]
    assert waypoint_problems(wps, {}) == []
    probs = waypoint_problems(wps, {"J2": (-30, 30)})
    assert len(probs) == 1 and probs[0].startswith("Waypoint 2: the shoulder")


def test_teach_add_the_present_pose_refused_outside_a_range():
    arm, t = make_arm()
    pose, why = arm.pose_now()
    assert pose, why
    assert list(pose) == ["J1", "J2", "J3", "J4"]
    assert arm.set_limits(arm.state("J2"), -30, 30)[0]
    t.servos[1].raw = raw("J2", 40)
    arm.poll()
    none, msg = arm.pose_now()
    assert none is None and "shoulder" in msg and "outside" in msg
    t.servos[1].raw = raw("J2", 30.3)
    arm.poll()
    assert arm.pose_now()[0]["J2"] == 30


def test_teach_play_all_joints_start_and_arrive_together():
    arm, _ = make_arm()
    start = here(arm)
    seq = TeachSequence()
    seq.add(shift(start, J1=3))
    seq.add(shift(start, J1=40, J2=-25, J3=30, J4=-20))
    ok, msg = arm.start_play(seq.waypoints, 60)
    assert ok and msg.startswith("Going slowly to waypoint 1"), msg
    assert all(st.torque and st.mode == MODE_POSITION for st in arm.states)
    spread = [0.0, 0]

    def each(a):
        p = a.play
        if not p or p["phase"] != "move":
            return
        seg = p["seg"]
        done = [(a.state(k).angle - seg["a"][k]) / (seg["b"][k] - seg["a"][k]) for k in seg["keys"]]
        if any(0.1 < x < 0.9 for x in done):
            spread[0] = max(spread[0], max(done) - min(done))
            spread[1] += 1
    events = play_out(arm, 8, each)
    assert any(e.startswith("Replay finished") for e in events), events
    assert spread[1] > 5 and spread[0] < 0.12, spread
    end = seq.waypoints[1]["deg"]
    for st in arm.states:
        assert abs(st.angle - end[st.joint.key]) < 1, (st.label, st.angle)
        assert st.torque


def test_teach_refused_outside_a_range_nothing_switches_on():
    arm, _ = make_arm()
    assert arm.set_limits(arm.state("J2"), -30, 30)[0]
    ok, msg = arm.start_play([wp(dict(here(arm), J2=50))])
    assert not ok and "Waypoint 1: the shoulder" in msg, msg
    assert not arm.play_on and not any(st.torque for st in arm.states)


def test_teach_refused_without_all_four_joints():
    arm, _ = make_arm([SimServo(1), SimServo(2), SimServo(3)])
    ok, msg = arm.start_play([wp(POSE)])
    assert not ok and "J4 Gripper" in msg, msg


def test_teach_stop_during_a_replay():
    arm, t = make_arm()
    arm.start_play([wp(shift(here(arm), J1=30))])
    settle(arm, 0.3)
    arm.stop_all()
    settle(arm, 0.3)
    assert not arm.play_on
    assert all(s.mem[40] == 0 for s in t.servos)


def test_teach_stop_holds_the_joints():
    arm, _ = make_arm()
    arm.start_play([wp(shift(here(arm), J1=30))])
    settle(arm, 0.6)
    ok, _ = arm.stop_play()
    at = arm.state("J1").angle
    settle(arm, 0.4)
    assert ok and not arm.play_on
    assert all(st.torque and st.mode == MODE_POSITION for st in arm.states)
    assert abs(arm.state("J1").angle - at) < 1


def test_teach_a_motor_switching_off_ends_the_replay():
    arm, t = make_arm()
    arm.start_play([wp(shift(here(arm), J1=30))])
    settle(arm, 0.2)
    t.servos[2].mem[40] = 0
    events = settle_events(arm, 0.2)
    assert not arm.play_on
    assert any(e.startswith("Replay ended: J3 Elbow switched its motor off") for e in events), events
    assert all(arm.state(k).torque for k in ("J1", "J2", "J4"))


def test_teach_a_lost_joint_ends_the_replay():
    arm, t = make_arm()
    arm.start_play([wp(shift(here(arm), J1=30))])
    settle(arm, 0.2)
    del t.servos[3]
    events = settle_events(arm, 0.6)
    assert not arm.play_on
    assert any(e.startswith("Replay ended: J4 Gripper lost contact") for e in events), events
    assert all(arm.state(k).torque for k in ("J1", "J2", "J3"))


def test_teach_loop_goes_round_again():
    arm, _ = make_arm()
    start = here(arm)
    arm.start_play([wp(start), wp(shift(start, J1=10))], 60, loop=True)
    end = time.monotonic() + 6
    while time.monotonic() < end and not (arm.play and arm.play["lap"] == 2 and arm.play["i"] == 1):
        arm.poll()
        time.sleep(0.01)
    assert arm.play_on and arm.play["lap"] == 2 and "round 2" in arm.play_status()
    arm.stop_play()
    assert not arm.play_on


def test_teach_gripper_actions_close_and_move_only_there():
    arm, _ = make_arm()
    start = here(arm)
    g0 = start["J4"]
    moved = [0.0]

    def each(a):
        if a.play and a.play["phase"] == "move":
            moved[0] = max(moved[0], abs(a.state("J4").angle - g0))
    arm.start_play([wp(start), wp(shift(start, J1=20, J4=-40), 0.2, "close")], 60)
    events = play_out(arm, 10, each)
    assert any(e.startswith("Replay finished") for e in events), events
    assert moved[0] < 1
    g = arm.state("J4")
    assert abs(g.angle - g.max_deg) < 2.5


def wall_at(arm, deg):
    """The gripper's simulated servo can't close past deg: something is in the gripper."""
    g = arm.state("J4")
    at, closed = g.pos_for(deg), g.pos_for(g.max_deg)
    arm.bus.t.servos[3].wall = (at, 4095) if closed < at else (0, at)


def test_teach_grab_holds_something_with_its_waypoints_strength():
    arm, t = make_arm()
    wall_at(arm, 20)
    start = here(arm)
    arm.start_play([wp(start), dict(wp(start, 0.3, "grab"), grab_ma=400)], 60)
    events = play_out(arm, 10)
    assert any(e.startswith("Replay finished") for e in events), events
    assert any("Waypoint 2: the gripper holds something" in e for e in events), events
    assert not any("can't reach" in e for e in events), events
    g = t.servos[3]
    assert abs(g.r2(ADDR_GOAL_CURRENT) * MA_PER_UNIT - 400) < MA_PER_UNIT    # still squeezing at the end
    assert abs(arm.state("J4").angle - 20) < 2 and arm.squeezing == 400


def test_a_squeeze_stops_a_little_past_where_it_touches_a_soft_object():
    from arm import GRIP_TOUCH_MA, grip_past_deg
    arm, t = make_arm()
    wall_at(arm, 20)
    t.servos[3].soft = 2.0           # a gummy bear: each step further into it takes 2 mA more
    ok, msg = arm.squeeze(600)
    assert ok and "touches" in msg, msg
    events = settle_events(arm, 4)
    g = arm.state("J4")
    # without the touch, 600 mA pushes it in until 600 mA balances it: (600 - 120) / 2 steps, about 21 deg
    assert arm.sq["touch"] is not None and 0 <= arm.sq["touch"] - 20 < 2.5, arm.sq
    assert 0 < g.angle - 20 <= grip_past_deg(600) + 2.5, g.angle
    assert any("holds something" in e for e in events), events
    assert abs(t.servos[3].r2(ADDR_GOAL_CURRENT) * MA_PER_UNIT - 600) < MA_PER_UNIT
    arm.set_squeeze(100)             # gentler: the same touch, less far, less current
    settle(arm, 0.5)
    assert arm.sq["goal"] == round(arm.sq["touch"] + grip_past_deg(100), 1) and GRIP_TOUCH_MA > 100


def snag_at(arm, lo_deg, hi_deg, ma=60.0):
    """The gripper's simulated servo closes stiffly between these angles (a catching rail)."""
    g = arm.state("J4")
    a, b = sorted((g.pos_for(lo_deg), g.pos_for(hi_deg)))
    arm.bus.t.servos[3].snag = (a, b, ma)


def test_an_empty_gripper_that_catches_on_the_way_is_not_said_to_hold_something():
    """2026-12-15, gamepad: an empty gripper caught for a moment while closing; the squeeze took that for a touch
    and said twice that it held something. A press that reaches its goal without pushing on anything closes on."""
    arm, t = make_arm()
    g = arm.state("J4")
    arm.release_grip()
    settle(arm, 3)
    snag_at(arm, g.angle + 10, g.angle + 13)       # 150 mA can't pass it, the press's 1000 mA can
    ok, _ = arm.squeeze(1000)
    assert ok
    events = settle_events(arm, 8)
    assert not any("holds something" in e for e in events), events
    assert any("nothing between the fingers" in e for e in events), events
    assert abs(g.angle - g.max_deg) < 2.5, g.angle


def measure_out(arm, secs=60):
    """Poll until measuring the gripper's closing ends -> its messages."""
    events, end = [], time.monotonic() + secs
    while arm.gmeas_on and time.monotonic() < end:
        events += arm.poll()
        time.sleep(0.01)
    return events + settle_events(arm, 0.3)


def stiff_rails(arm, ma):
    """The simulated gripper needs ma more to slide, all along its travel."""
    arm.bus.t.servos[3].snag = (0, 4095, ma)


def test_measure_grip_close_finds_the_current_that_closes_smoothly():
    from arm import GRIP_MEASURE_END_DEG
    arm, t = make_arm()
    stiff_rails(arm, 100)                         # friction 220 mA: 150 and 200 get stuck, 250 slides
    ok, msg = arm.measure_grip_close()
    assert ok and arm.gmeas_on, msg
    events = measure_out(arm)
    assert any("gets stuck with 150 mA" in e for e in events), events
    assert any("Gripper measured: it closes smoothly with 250 mA" in e for e in events), events
    assert arm.profile["gripper_close_ma"] == 250 and arm.profile_changed
    g = arm.state("J4")
    settle(arm, 3)
    assert g.torque and abs(g.angle - (g.min_deg + GRIP_MEASURE_END_DEG)) < 2.5, g.angle   # ends open, holding
    assert arm.touch_ma(100) == 250                # a squeeze now closes with it
    stiff_rails(arm, 0)
    arm.bus.t.servos[3].snag = (0, 4095, 60)       # 180 mA: the old gentle 150 would stall
    ok, msg = arm.squeeze(400)
    assert ok and "Tip" not in msg
    events = settle_events(arm, 8)
    assert any("nothing between the fingers" in e for e in events), events
    assert not any("holds something" in e for e in events), events


def test_measure_grip_close_rails_too_stiff_and_stop(monkeypatch):
    import arm as arm_mod
    monkeypatch.setattr(arm_mod, "GRIP_MEASURE_LEVELS_MA", (150.0, 200.0))
    arm, t = make_arm()
    stiff_rails(arm, 500)
    assert arm.measure_grip_close()[0]
    events = measure_out(arm)
    assert any("too stiff" in e for e in events), events
    assert arm.profile["gripper_close_ma"] is None and not arm.profile_changed
    assert arm.measure_grip_close()[0]             # STOP ends it: every motor off, nothing switches back on
    settle(arm, 0.5)
    arm.stop_all()
    events = settle_events(arm, 2)
    assert not arm.gmeas_on and not any(s.torque for s in arm.states)


def test_profile_keeps_the_gripper_closing_current():
    from arm import check_profile, default_profile, profile_changes
    p = default_profile()
    assert p["gripper_close_ma"] is None
    clean, why = check_profile(dict(p, gripper_close_ma=300))
    assert clean["gripper_close_ma"] == 300, why
    assert "closing current: not measured -> 300 mA" in "; ".join(profile_changes(p, clean))
    assert check_profile(dict(p, gripper_close_ma=5000))[0] is None
    assert check_profile(dict(p, gripper_close_ma="300"))[0] is None
    old = dict(p)
    del old["gripper_close_ma"]                    # a profile from before: not measured
    assert check_profile(old)[0]["gripper_close_ma"] is None
    arm, _ = make_arm()
    assert "Tip" in arm.squeeze(300)[1]


def test_a_squeeze_on_an_object_already_between_the_fingers_finds_it():
    arm, t = make_arm()
    g = arm.state("J4")
    wall_at(arm, g.angle)                          # it can't close at all
    ok, _ = arm.squeeze(300)
    events = settle_events(arm, 4)
    assert any("holds something" in e for e in events), events


def test_teach_a_squeeze_live_then_let_go():
    arm, t = make_arm()
    wall_at(arm, 25)
    ok, msg = arm.squeeze(300)
    assert ok, msg
    assert arm.state("J4").torque and arm.squeeze_on
    events = settle_events(arm, 1.5)
    assert any("holds something at +25°" in e for e in events), events
    assert "Holding something" in arm.grip_status()
    arm.set_squeeze(650)                                       # stronger, at once
    assert abs(t.servos[3].r2(ADDR_GOAL_CURRENT) * MA_PER_UNIT - 650) < MA_PER_UNIT
    arm.set_squeeze(5000)                                      # kept inside the grab range
    assert abs(t.servos[3].r2(ADDR_GOAL_CURRENT) * MA_PER_UNIT - TEACH_GRAB_MAX_MA) < MA_PER_UNIT
    ok, _ = arm.release_grip()
    assert ok and not arm.squeeze_on and arm.squeezing is None
    t.servos[3].wall = None
    settle(arm, 3)
    g = arm.state("J4")
    assert abs(g.angle - g.min_deg) < 2.5


def test_a_squeeze_is_refused_during_a_replay_and_ended_by_stop():
    arm, _ = make_arm()
    arm.start_play([wp(shift(here(arm), J1=20))])
    ok, msg = arm.squeeze(300)
    assert not ok and "Stop the replay" in msg
    arm.stop_play()
    assert arm.squeeze(300)[0]
    arm.stop_all()
    assert not arm.squeeze_on and arm.squeezing is None and not arm.state("J4").torque


def test_stopping_a_replay_keeps_the_gripper_squeezing():
    arm, t = make_arm()
    wall_at(arm, 20)
    start = here(arm)
    arm.start_play([wp(start), dict(wp(start, 5, "grab"), grab_ma=350), wp(shift(start, J1=20))], 60)
    play_out_until = time.monotonic() + 10
    while time.monotonic() < play_out_until and not (arm.play and arm.play["phase"] == "pause" and arm.play["i"] == 1):
        arm.poll()
        time.sleep(0.02)
    arm.stop_play()
    g = arm.state("J4")
    assert g.goal_deg == arm.sq["goal"] and g.goal_deg > g.angle + 3   # not "hold where it is": that would let go
    assert abs(t.servos[3].r2(ADDR_GOAL_CURRENT) * MA_PER_UNIT - 350) < MA_PER_UNIT


def test_teach_grab_with_nothing_in_the_gripper_says_so():
    arm, _ = make_arm()
    start = here(arm)
    arm.start_play([wp(start), wp(start, 0, "grab")], 60)
    events = play_out(arm, 10)
    assert any("Waypoint 2: the gripper closed without holding anything" in e for e in events), events


def test_teach_grab_from_fully_open_has_time_to_close():
    arm, t = make_arm()
    g = arm.state("J4")
    t.servos[3].raw = g.pos_for(g.min_deg)                       # fully open: the longest close
    settle(arm, 0.2)
    start = here(arm)
    arm.start_play([wp(start), wp(start, 0, "grab")], 60)
    events = play_out(arm, 15)
    assert any("closed without holding anything" in e for e in events), events


def test_teach_gripper_goes_to_a_set_opening():
    arm, _ = make_arm()
    start = here(arm)
    s = TeachSequence([wp(start), wp(start, 0, "to")])
    s.set_opening(1, -30)
    s.set_opening(0, -500)                                      # kept inside the model's range
    assert s.waypoints[0]["deg"]["J4"] == JOINTS[3].min_deg
    arm.start_play(s.waypoints[1:], 60)
    events = play_out(arm, 10)
    assert any(e.startswith("Replay finished") for e in events), events
    assert abs(arm.state("J4").angle + 30) < 2.5
    assert "Moving the gripper" not in arm.play_status()


def test_teach_older_files_still_load_and_each_waypoint_keeps_its_grab_strength():
    s, err = check_sequence({"format": TEACH_FORMAT, "version": 1, "waypoints": [wp(POSE, 0, "close")]})
    assert s and not err and s.waypoints[0]["grab_ma"] == TEACH_GRAB_MA
    s, _ = check_sequence({"format": TEACH_FORMAT, "version": 2, "grab_ma": 300,     # one strength for all
                           "waypoints": [wp(POSE, 0, "grab"), wp(POSE)]})
    assert [w["grab_ma"] for w in s.waypoints] == [300, 300]
    s.set_grab_ma(1, 5000)
    assert s.waypoints[1]["grab_ma"] == TEACH_GRAB_MAX_MA
    f = s.to_file()
    assert f["version"] == 3 and "grab_ma" not in f and f["waypoints"][1]["grab_ma"] == TEACH_GRAB_MAX_MA
    s2, _ = check_sequence(dict(f, waypoints=[dict(wp(POSE), grab_ma=10)]))
    assert s2.waypoints[0]["grab_ma"] == TEACH_GRAB_MIN_MA
    bad, err = check_sequence(dict(f, waypoints=[wp(POSE, 0, "squeeze")]))
    assert bad is None and "grab" in err
    bad, err = check_sequence(dict(f, waypoints=[dict(wp(POSE), grab_ma="hard")]))
    assert bad is None and "grab strength" in err
    s3 = TeachSequence()
    s3.add(POSE)
    s3.replace(0, shift(POSE, J1=5))
    assert s3.waypoints[0]["grab_ma"] == TEACH_GRAB_MA


def test_teach_free_move_ends_before_a_replay():
    arm, _ = free_arm()
    arm.start_free_move()
    ok, msg = arm.start_play([wp(here(arm))])
    assert ok, msg
    assert not arm.free_move_on and arm.play_on
    assert all(st.mode == MODE_POSITION and st.torque for st in arm.states)
    play_out(arm, 3)


def test_teach_free_move_during_a_replay_ends_it():
    arm, _ = free_arm()
    arm.start_play([wp(shift(here(arm), J1=20))])
    arm.start_free_move()
    settle(arm, 0.2)
    assert arm.free_move_on and not arm.play_on


def test_teach_a_joint_that_cannot_keep_up_stops_the_replay():
    arm, _ = make_arm()
    arm.set_strength(arm.state("J2"), 10)
    ok, msg = arm.start_play([wp(shift(here(arm), J2=6))])
    assert ok, msg
    events = play_out(arm, 6)
    assert any(e.startswith("Replay stopped: the shoulder did not reach waypoint 1") for e in events), events
    assert all(st.torque for st in arm.states)


def test_teach_a_joint_stopped_a_little_short_by_its_gears_carries_on():
    """2026-12-15: the real shoulder stopped 2 deg short of waypoint 5 and the replay gave up."""
    arm, t = make_arm()
    t.servos[1].dead = 34                                          # 3 deg
    start = here(arm)
    arm.start_play([wp(shift(start, J2=12)), wp(shift(start, J2=24))], 60)
    events = play_out(arm, 12)
    assert any("shoulder stopped" in e and "short of waypoint 1" in e for e in events), events
    assert any(e.startswith("Replay finished") for e in events), events


def test_teach_a_joint_stopped_far_short_or_pushing_hard_still_stops_the_replay():
    for dead, wall in ((68, None), (0, 3)):                        # 6 deg short; something 3 deg before the waypoint
        arm, t = make_arm()
        s = arm.state("J2")
        target = s.angle + 12
        t.servos[1].dead = dead
        if wall:
            at = s.pos_for(target - wall)
            t.servos[1].wall = (at, 4095) if s.pos_for(target) < at else (0, at)
        arm.start_play([wp(shift(here(arm), J2=12))], 60)
        events = play_out(arm, 8)
        assert any(e.startswith("Replay stopped: the shoulder did not reach waypoint 1") for e in events), events
        assert all(st.torque for st in arm.states)


def test_teach_go_to_a_pose():
    arm, _ = make_arm()
    target = shift(here(arm), J1=5, J4=8)
    ok, msg = arm.go_to_pose(target)
    assert ok, msg
    events = play_out(arm, 6)
    assert "Arrived: the arm holds at the waypoint's pose." in events, events
    for st in arm.states:
        assert abs(st.angle - target[st.joint.key]) < 1, st.label


# ---- strength limits ----
def test_the_shoulder_starts_with_a_higher_strength_limit():
    arm, _ = make_arm()
    assert arm.state("J2").strength_ma == 1300
    assert all(arm.state(k).strength_ma == 800 for k in ("J1", "J3", "J4"))


def test_a_joint_that_cannot_reach_its_target_says_so_once():
    arm, _ = make_arm()
    st = arm.state("J1")
    arm.hold(st, True)
    arm.set_strength(st, 100)                  # too weak to turn the gears
    arm.go_to(st, st.angle + 20)
    events = settle_events(arm, 1.2)
    said = [e for e in events if e.startswith("J1 Base can't reach")]
    assert len(said) == 1 and "100 mA" in said[0], events
    assert st.stuck
    arm.set_strength(st, 800)                  # strong enough again: it gets there, and the warning clears
    settle(arm, 1.0)
    assert not st.stuck and abs(st.angle - st.goal_deg) < 1


# ---- gamepad control (jog) ----
def test_jog_holds_everything_then_follows_its_target_inside_the_ranges():
    arm, _ = make_arm()
    ok, msg = arm.start_jog()
    assert ok, msg
    assert arm.jog_on and all(st.torque and st.mode == MODE_POSITION for st in arm.states)
    start = here(arm)
    arm.set_jog_target({"J1": start["J1"] + 15, "J2": 500})       # far past the shoulder's range: clamped
    settle(arm, 2.5)
    assert abs(arm.state("J1").angle - (start["J1"] + 15)) < 1
    j2 = arm.state("J2")
    assert abs(j2.angle - j2.max_deg) < 1.5
    ok, msg = arm.stop_jog()
    assert ok and not arm.jog_on and "hold" in msg


def test_jog_ends_with_the_joints_holding_when_a_motor_switches_off():
    arm, _ = make_arm()
    arm.start_jog()
    arm.hold(arm.state("J3"), False)
    events = settle_events(arm, 0.3)
    assert any(e.startswith("Gamepad control ended: J3 Elbow switched its motor off") for e in events), events
    assert not arm.jog_on and arm.state("J1").torque


def test_jog_another_control_names_itself_in_the_messages():
    arm, _ = make_arm()
    ok, msg = arm.start_jog("Point control")
    assert ok and msg.startswith("Point control on"), msg
    arm.hold(arm.state("J2"), False)
    events = settle_events(arm, 0.3)
    assert any(e.startswith("Point control ended: J2 Shoulder switched its motor off") for e in events), events


def test_jog_is_ended_by_stop_and_by_a_replay_and_a_squeeze_takes_the_gripper():
    arm, _ = make_arm()
    arm.start_jog()
    arm.set_jog_target({"J4": -20})
    arm.squeeze(300)
    assert "J4" not in arm.jog["target"] and arm.squeeze_on
    arm.set_jog_target({"J4": -30})                                 # the gamepad opens it: the squeeze ends
    assert not arm.squeeze_on and arm.squeezing is None
    arm.start_play([wp(here(arm))])
    assert not arm.jog_on and arm.play_on
    arm.stop_play()
    arm.start_jog()
    arm.stop_all()
    assert not arm.jog_on and not any(st.torque for st in arm.states)


def test_jog_keeps_a_squeezing_gripper_squeezing():
    arm, t = make_arm()
    wall_at(arm, 20)
    arm.squeeze(350)
    settle(arm, 1.2)
    assert arm.grip_held == "held"
    arm.start_jog()
    g = arm.state("J4")
    assert g.goal_deg == arm.sq["goal"] and g.goal_deg > g.angle + 3 and arm.squeezing == 350
    arm.stop_jog()
    assert abs(t.servos[3].r2(ADDR_GOAL_CURRENT) * MA_PER_UNIT - 350) < MA_PER_UNIT
