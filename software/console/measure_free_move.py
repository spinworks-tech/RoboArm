"""Measure what Free move needs on the real arm (issue #15): direction, torque per mA, friction.

For one joint (the shoulder by default) it tries one force at a time, starting from holding:

    hold at the start angle -> force mode with current I for 0.6 s -> note how far and which way
    the joint moved, and the current the servo reports -> hold again, back to the start angle

Each try stops early once the joint has moved 4 degrees. The other carrying joint (the elbow, for
the shoulder) holds its angle the whole time. From the tries:

    falls for small I, stays still in a band, rises for large I
    -> the middle of the band is the current that carries the joint's weight
    -> torque per amp = the model's gravity torque / that current; half the band = gearbox friction

Before you start: lean the arm out (shoulder between -110 and -40 degrees) so it has weight to
carry, keep a hand close under it without touching it, and keep the 6 V supply on.

    python measure_free_move.py                 # shoulder, up to 500 mA
    python measure_free_move.py --joint J3      # elbow (forearm leaning out)
    python measure_free_move.py --demo          # on the simulated arm, to try the script
"""
from __future__ import annotations

import argparse
import time

from arm import (FREE_JOINTS, JOINTS, KT_NM_PER_A, Arm, add_sim_gravity, current_units, gravity_torques, pos_from_deg)
from hd1910 import ADDR_GOAL_CURRENT, ADDR_TORQUE, CURRENT_SIGN, MODE_CURRENT, MODE_POSITION, Bus, enc_sm

TRY_S = 0.6
MAX_MOVE_DEG = 4.0
MARGIN_DEG = 15.0      # every try stays this far inside each joint's safe range
RETURN_TOL_DEG = 2.0   # going back to the start angle must get this close, or the script stops


class Abort(Exception):
    """Something isn't as expected: stop at once."""


def check_range(arm, keys=FREE_JOINTS):
    for k in keys:
        st = arm.state(k)
        j = st.joint
        if st.angle is None or not (j.min_deg + MARGIN_DEG <= st.angle <= j.max_deg - MARGIN_DEG):
            raise Abort(f"{st.label} is at {st.angle:+.1f} deg, outside {j.min_deg + MARGIN_DEG:+.0f}.."
                        f"{j.max_deg - MARGIN_DEG:+.0f} deg (its safe range minus {MARGIN_DEG:.0f} deg).")


def hold_at(arm, st, deg, settle_s=1.0):
    """Position mode, hold where it is, then go back to deg, and check it got there."""
    if st.mode != MODE_POSITION:
        arm.set_mode(st, MODE_POSITION)
    arm.hold(st, True)
    msg = arm.go_to(st, deg)
    end = time.monotonic() + settle_s
    while time.monotonic() < end:
        arm.poll()
        time.sleep(0.02)
    if abs(st.angle - deg) > RETURN_TOL_DEG:
        raise Abort(f"{st.label} did not get back to {deg:+.1f} deg: it is at {st.angle:+.1f} deg "
                    f"(mode {st.mode}, motor {'on' if st.torque else 'off'}; go_to said: {msg})")


def try_current(arm, st, ma):
    """From holding: force mode with ma (+ = towards + angles) for TRY_S.
    Returns (moved deg, the servo's current in the same convention, seconds)."""
    arm.poll()
    a0 = st.angle
    units = current_units(ma)                    # the HD1910M turns against the sign: see CURRENT_SIGN
    with arm.lock:                               # as fast as possible: the motor is off in between
        arm.bus.w1(st.id, ADDR_TORQUE, 0)
        arm.bus.w1(st.id, 33, MODE_CURRENT)
        st.mode = MODE_CURRENT
        arm.bus.w2(st.id, ADDR_GOAL_CURRENT, enc_sm(units))
        st.torque = arm.bus.w1(st.id, ADDR_TORQUE, 1)
    readings = []
    t0 = time.monotonic()
    end = t0 + TRY_S
    while time.monotonic() < end:
        arm.poll()
        readings.append(CURRENT_SIGN * st.fb.current)
        if abs(st.angle - a0) > MAX_MOVE_DEG:
            break
        j = st.joint
        if not (j.min_deg + MARGIN_DEG <= st.angle <= j.max_deg - MARGIN_DEG):
            break                                # the caller's check_range stops the script
        time.sleep(0.02)
    moved = st.angle - a0
    with arm.lock:
        arm.bus.w2(st.id, ADDR_GOAL_CURRENT, 0)
    tail = readings[len(readings) // 2:] or readings
    return moved, sum(tail) / len(tail), time.monotonic() - t0


def confirm(a, st, other):
    if not (a.yes or a.demo):
        input(f"\nThe {st.joint.name.lower()} and {other.joint.name.lower()} will switch on and the "
              f"{st.joint.name.lower()} will move a few degrees at a time.\nHand close to the arm, "
              "not touching. Enter to start, Ctrl+C to cancel. ")


class safe_end:
    """On the way out (done, stopped by a check, Ctrl+C or an error): each joint holds where it is if
    that is inside its safe range, otherwise its motor switches off so it doesn't push against anything."""

    def __init__(self, arm, *sts):
        self.arm, self.sts = arm, sts
        self.stopped = False

    def __enter__(self):
        return self

    def __exit__(self, kind, err, tb):
        arm = self.arm
        if kind is not None:
            self.stopped = True
            print(f"\nSTOPPED: {err}" if kind is Abort else f"\nSTOPPED ({kind.__name__}: {err})")
        arm.poll()
        for st in self.sts:
            try:
                j = st.joint
                if st.angle is not None and j.min_deg + 5 <= st.angle <= j.max_deg - 5:
                    if st.mode != MODE_POSITION:
                        arm.set_mode(st, MODE_POSITION)
                    arm.hold(st, True)
                    print(f"{st.label}: holding at {st.angle:+.1f} deg.")
                else:
                    arm.hold(st, False)
                    print(f"{st.label}: motor OFF (at {st.angle:+.1f} deg, near the end of its range).")
            except Exception as e:               # noqa: BLE001
                print(f"{st.label}: could not set safely ({e}). Press STOP / switch off the 6 V supply.")
        print("Support the arm before relaxing any joint that is holding.")
        return kind is Abort                     # an Abort is reported, not re-raised


def direction(arm, st, other, a):
    """Which way does a positive current turn the joint? Small pushes, both ways, from upright."""
    bad = [s for s in (st, other) if abs(s.angle) > 15]
    if bad:
        raise SystemExit(f"--direction starts from upright: {', '.join(s.label for s in bad)} is more than "
                         "15 deg from 0. Move the arm upright by hand (motors off) and run again.")
    confirm(a, st, other)
    start, res = st.angle, {}
    with safe_end(arm, st, other) as guard:
        hold_at(arm, other, other.angle, 0.3)
        hold_at(arm, st, start)
        for sign in ((-1, 1) if a.negative_first else (1, -1)):
            check_range(arm)
            moved, servo_ma, secs = try_current(arm, st, sign * a.push_ma)
            res[sign] = moved
            print(f"  set {sign * a.push_ma:+5.0f} mA  servo reports {servo_ma:+5.0f} mA  "
                  f"moved {moved:+5.1f} deg in {secs:.2f} s")
            check_range(arm)
            hold_at(arm, st, start)
    if guard.stopped or len(res) < 2:
        return
    if abs(res[1]) < 0.5 and abs(res[-1]) < 0.5:
        print(f"\nNeither push moved it: {a.push_ma:.0f} mA doesn't beat the friction. Try --push-ma 150.")
    elif res[1] > 0 > res[-1]:
        print(f"\nNormal: a positive current turns {st.label} towards positive angles (as the model assumes).")
    elif res[1] < 0 < res[-1]:
        print(f"\nREVERSED: a positive current turns {st.label} towards negative angles. "
              "Tick 'Push the other way' for this joint in Free move.")
    else:
        print("\nUnclear (both pushes moved it the same way: the arm may not be balanced upright). "
              "Run again, or try a bigger --push-ma.")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--joint", choices=FREE_JOINTS, default="J2")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--max-ma", type=float, default=500.0)
    ap.add_argument("--step-ma", type=float, default=26.0)
    ap.add_argument("--demo", action="store_true", help="simulated arm (twice as heavy as the model)")
    ap.add_argument("--direction", action="store_true",
                    help="only find which way a positive current turns the joint: small pushes from upright")
    ap.add_argument("--negative-first", action="store_true", help="--direction: push negative first")
    ap.add_argument("--push-ma", type=float, default=100.0, help="current for --direction")
    ap.add_argument("--reverse", action="store_true", help="try currents of the opposite sign to the model's "
                    "(in case CURRENT_SIGN is wrong for this joint)")
    ap.add_argument("--yes", action="store_true", help="don't ask before starting")
    a = ap.parse_args()

    if a.demo:
        from hd1910 import SimServo, SimTransport
        t = SimTransport([SimServo(1), SimServo(2, start_pos=pos_from_deg(-80)),
                          SimServo(3, start_pos=pos_from_deg(-20)), SimServo(4)])
        add_sim_gravity(t.servos, scale=2.0)
    else:
        from hd1910 import SerialTransport
        t = SerialTransport(a.port)
    arm = Arm(Bus(t))
    arm.connect()
    st = arm.state(a.joint)
    other = arm.state("J3" if a.joint == "J2" else "J2")
    if not (st.online and other.online):
        raise SystemExit("The shoulder and elbow must both answer.")
    print("pose: " + "  ".join(f"{s.joint.name} {s.angle:+.1f}" for s in arm.states if s.online))
    try:
        check_range(arm)
    except Abort as e:
        raise SystemExit(f"Not starting: {e} Move the arm by hand (motors off) and run again.")
    if a.direction:
        return direction(arm, st, other, a)
    deg = [s.angle or 0.0 for s in arm.states]
    k = [j.key for j in JOINTS].index(a.joint)
    tau = gravity_torques(deg)[k]
    need = tau / KT_NM_PER_A * 1000
    print(f"model: gravity torque on {st.label} {tau:+.4f} N*m -> {need:+.0f} mA at kt {KT_NM_PER_A} N*m/A")
    if abs(need) < 60:
        raise SystemExit("Too little weight on this joint here: lean the arm out further and run again.")
    confirm(a, st, other)

    start = st.angle
    sign = (1.0 if need > 0 else -1.0) * (-1.0 if a.reverse else 1.0)
    rows = []
    moved_back = 0.0
    with safe_end(arm, st, other) as guard:
        hold_at(arm, other, other.angle, 0.3)
        hold_at(arm, st, start)
        i = 0.0
        while i <= a.max_ma + 1e-6:
            check_range(arm)
            moved, servo_ma, secs = try_current(arm, st, sign * i)
            up = moved * (1.0 if need > 0 else -1.0)   # > 0: against gravity (up), < 0: falling
            rows.append((sign * i, moved, servo_ma, up))
            what = "rises" if up > 1 else "falls" if up < -1 else "stays"
            print(f"  set {sign * i:+5.0f} mA  servo reports {servo_ma:+5.0f} mA  moved {moved:+5.1f} deg in {secs:.2f} s  {what}")
            check_range(arm)
            hold_at(arm, st, start)
            if up > 1 and i > 0:
                break                            # found the top of the band
            i += a.step_ma
        # direction check: a small push the other way should make it fall faster than 0 mA does
        check_range(arm)
        moved_back, servo_back, secs = try_current(arm, st, -sign * 2 * a.step_ma)
        print(f"  set {-sign * 2 * a.step_ma:+5.0f} mA  servo reports {servo_back:+5.0f} mA  "
              f"moved {moved_back:+5.1f} deg in {secs:.2f} s  (other way)")
        check_range(arm)
        hold_at(arm, st, start)

    if guard.stopped:
        return
    falls = [r for r in rows if r[3] < -1]
    rises = [r for r in rows if r[3] > 1]
    print()
    if not rises:
        print(f"It never rose, up to {a.max_ma:.0f} mA.")
        if rows and moved_back * sign > rows[0][3] * sign - 0.5 and abs(moved_back) < abs(rows[0][1]) + 0.5:
            print("Pushing the other way did not make it fall faster: the current may not act as a force "
                  "in this mode, or the direction is reversed. Check the 'servo reports' column.")
        return
    lo = max((abs(r[0]) for r in falls), default=0.0)
    hi = min(abs(r[0]) for r in rises)
    mid = (lo + hi) / 2
    print(f"falls up to {lo:.0f} mA, rises from {hi:.0f} mA: carries its weight at about {mid:.0f} mA")
    print(f"model said {abs(need):.0f} mA -> free-move weight setting to use: about {mid / abs(need) * 100:.0f} %")
    print(f"torque per amp: about {abs(tau) / (mid / 1000):.2f} N*m/A (model {KT_NM_PER_A}); "
          f"gearbox friction about {abs(tau) / (mid / 1000) * (hi - lo) / 2000:.3f} N*m")
    print("direction: positive current pushes towards " + ("positive" if sign * rises[0][1] > 0 else "negative")
          + " angles" + ("" if sign * rises[0][1] > 0 else "  -> tick 'Push the other way' for this joint"))


if __name__ == "__main__":
    main()
