"""RoboArm logic on top of the HD1910M bus: joints, safety limits, centring, IDs and settings.

Nothing here draws on screen, so it can be tested against the simulated bus (tests/test_arm.py).
Angles are joint angles in degrees from upright: 0 deg = the servo's middle position (step 2048).
"""
from __future__ import annotations

import csv
import json
import math
import os
import threading
import time
from dataclasses import dataclass, field, replace

from hd1910 import (
    ADDR_DEADZONE_NEG, ADDR_DEADZONE_POS, ADDR_GOAL_CURRENT, ADDR_ID, ADDR_KD, ADDR_KD_LIVE, ADDR_KI,
    ADDR_KI_LIVE, ADDR_KP, ADDR_KP_LIVE, ADDR_LOCK, ADDR_MAX_ANGLE, ADDR_MAX_TEMP, ADDR_MAX_TORQUE,
    ADDR_MAX_VOLT, ADDR_MIN_ANGLE, ADDR_MIN_VOLT, ADDR_MODE, ADDR_OFFSET, ADDR_OVERCURRENT_TIME,
    ADDR_PROT_CURRENT, ADDR_TORQUE, ADDR_TORQUE_LIMIT, BROADCAST_ID, CENTER, CURRENT_SIGN, DEG_PER_STEP, MA_PER_UNIT,
    MAX_ID, MODE_CURRENT, MODE_POSITION, MODE_SPEED, STEPS_PER_REV, Bus, Feedback, deg_to_steps,
    dps_to_speed_units, enc_sm, le16, speed_units_to_dps, status_problems, steps_to_deg, u16,
)
from gravity_model import GRAVITY_MODEL


@dataclass(frozen=True)
class Joint:
    key: str          # J1..J4
    name: str         # plain name shown to the user
    role: str         # what it does, in a few words
    id: int           # servo ID on the bus
    min_deg: float    # safe range, from the MuJoCo model
    max_deg: float
    sign: int = 1     # -1: the servo counts its angle the other way round to the MuJoCo model (see below)
    strength_ma: float = 800.0   # current limit for moves it starts with (DEFAULT_STRENGTH_MA; the shoulder more)


# The shoulder lifts the whole arm: straight out (+87.6 deg, elbow +62.8 deg) it stalled at the usual 800 mA
# and lifted well at 1300-1350 mA, 1300 being the sweet spot (first arm, 2026-12-13), far more than the model's weight needs: the motor gives
# less force per mA than KT_NM_PER_A says, or the gears are stiffer there. So it starts with more.
SHOULDER_STRENGTH_MA = 1300.0

# Every angle, speed and current in this file is in the MuJoCo model's direction: + on screen turns a joint
# the way + turns it in the simulator. The shoulder and elbow servos are mounted so that they count the
# other way (measured on the arm in the calibration dock, 2026-12-13: shoulder +46, elbow -133 deg where
# the model has -50 and +130), so Joint.sign = -1 flips them at the servo. Nothing in the servo changes.
# The base and the gripper count the other way too (seen against the simulator in the web console, 2026-12-13:
# opening the gripper by hand made the simulated fingers snap shut, the reading having wrapped past -180 deg).
JOINTS = [
    Joint("J1", "Base", "turns the whole arm left and right", 1, -180.0, 180.0, sign=-1),
    Joint("J2", "Shoulder", "tilts the upper arm forward and back", 2, -120.0, 120.0, sign=-1, strength_ma=SHOULDER_STRENGTH_MA),
    Joint("J3", "Elbow", "bends the forearm", 3, -149.0, 149.0, sign=-1),
    Joint("J4", "Gripper", "opens and closes the fingers", 4, -79.8, 71.4, sign=-1),
]

MODE_LABELS = {
    MODE_POSITION: "Go to an angle",
    MODE_SPEED: "Spin at a steady speed",
    MODE_CURRENT: "Push with a set force",
}

ACC = 20                     # ~174 deg/s^2: smooth starts and stops
MAX_SPEED_DPS = 90.0         # speed-mode cap for beginners
MAX_FORCE_MA = 1500.0        # force-mode cap (the servo's own current limit may be lower)
DEFAULT_STRENGTH_MA = 800.0  # current limit while moving; below ~500 mA the gears may not turn
DEFAULT_MOVE_DPS = 30.0
LOOKAHEAD_S = 0.15           # speed/force watchdog: stop this far before a limit
# A joint holding at an angle "can't reach its target" when it is this far from it, not moving, and using at
# least this share of its strength limit, for this long: the console says so once
STUCK_DEG = 1.5
STUCK_SHARE = 0.75           # the current reading wobbles: 793 of 800 mA on the stalled shoulder
STUCK_S = 0.5

# ---- free move (issue #15): the motors carry the arm's weight ------------------------------
# Tested in software/simulation/mujoco/free_move.py before it came here: keep the numbers in step.
KT_NM_PER_A = 0.65           # motor torque per amp (estimate from the nameplate)
FREE_JOINTS = ("J2", "J3")   # shoulder and elbow carry the arm; the base and gripper don't
DOCK_JOINTS = ("J1", "J2", "J3")  # the calibration dock holds these (DOCK_POSE); the gripper stays free
# The calibration dock (docs/calibration_dock.md, issue #20) holds the same three joints at these angles,
# whatever tool is on the gripper servo. Checked against the MuJoCo model: J4's face at (-16.70, 79.67,
# 25.73) mm, pointing straight down. The dock slides onto the +y side of the one-piece Waveshare base.
DOCK_POSE = {"J1": 90.0, "J2": -50.0, "J3": 130.0}
# Gripper calibration: closed tight, then fully open, by hand. Closed is J4's top end in the MuJoCo model
# (fingers touching); fully open is its other end, about 151 deg away.
GRIPPER_CLOSED_DEG = 71.4
GRIPPER_TRAVEL_DEG = 151.2   # closed to fully open in the model (J4 range -79.8 .. +71.4 deg)
GRIPPER_OPEN_MARGIN_DEG = 2.0  # the open limit stops this short of the end, so the motor never stalls on it
# Where the free-move strength starts: on the first arm about 155 % of the model's weight carries it best
# (user, 2026-12-13, after the direction fixes); the motors give less force per mA than KT_NM_PER_A says.
FREE_DEFAULT_STRENGTH = 1.55
FREE_CAP_MA = 600.0          # most current free move sends
WALL_DEG = 10.0              # soft wall: starts this far inside each end of the safe range...
WALL_MA_PER_DEG = 50.0       # ...pushes back this much per degree past its start...
WALL_MA_PER_DPS = 5.0        # ...plus this much per deg/s of speed, so letting go doesn't throw the joint...
WALL_MAX_MA = 300.0          # ...and at most this much

# ---- teach and replay (issue #25): a sequence of poses (waypoints), played back -----------------
# Waypoints are joint angles in the model's direction (what JointState.angle gives), so a sequence works on
# any calibrated arm. Moves are in joint space: every joint follows the same smooth curve (smooth_step), so
# they all start and arrive together, without a jolt. The console sends each joint its next point on the
# curve at every reading (~20 a second); one speed unit of the servo (~4.4 deg/s) is too coarse to give
# each joint its own speed instead.
TEACH_FORMAT = "roboarm-sequence"
TEACH_VERSION = 3            # 2: grab and open-to; 3: each waypoint its own grab_ma. Versions 1 and 2 still load
TEACH_DEFAULT_DPS = 30.0     # fastest joint's top speed on a move
TEACH_MIN_DPS = 5.0
TEACH_MAX_DPS = 60.0
TEACH_APPROACH_DPS = 10.0    # the slow move to waypoint 1 before playing, and Go to this pose
TEACH_GRIP_DPS = 45.0        # the gripper opening or closing at a waypoint
TEACH_MIN_MOVE_S = 1.0       # shortest move: small moves stay gentle too
TEACH_LEAD_S = 0.1           # each target is this far ahead on the curve, so the servo keeps up
TEACH_ARRIVE_DEG = 2.0       # a joint has reached a waypoint this close to it...
TEACH_LATE_S = 1.5           # ...at most this long after the move's planned end, or the replay stops
TEACH_SHORT_DEG = 4.0        # ...unless it stands still this close without pushing hard: gear friction holds it there
                             # (the real shoulder stops ~2 deg short, 2026-12-15), so the replay carries on
TEACH_GRIP_TIMEOUT_S = 8.0   # the gripper's open / close / grab is done after this even if something stops it (a grab from fully open: ~5 s)
TEACH_EDGE_DEG = 0.5         # a pose this little past the end of a range is taken as the end
TEACH_MAX_PAUSE_S = 60.0
TEACH_MAX_WAYPOINTS = 100
# Grab (a squeeze): the gripper closes slowly and gently until it touches the object (GRIP_TOUCH_*), then
# squeezes with at most the waypoint's grab current, and at most grip_past_deg further than where it touched,
# so a soft object is not crushed. Taught with the object in the gripper (squeeze / set_squeeze). The numbers
# are guesses, not tried on the arm yet (200 mA without the touch flattened a gummy bear, 2026-12-14)
TEACH_GRAB_MA = 500.0
TEACH_GRAB_MIN_MA = 30.0
TEACH_GRAB_MAX_MA = 1000.0
TEACH_HELD_DEG = 3.0         # a grab that stops this far short of the closed end has something in it
GRIP_TOUCH_MA = 150.0        # closing to find the object: at most this current (the gears must still turn)
GRIP_TOUCH_DPS = 30.0        # ...and this slowly
GRIP_TOUCH_RISE_MA = 40.0    # touched: the current rises this far above what closing freely takes as it slows, or it stops
GRIP_PAST_DEG = 1.0          # after the touch it may close this much further...
GRIP_PAST_DEG_PER_100MA = 1.0  # ...plus this per 100 mA of grab current (500 mA: 6 deg, ~0.5 mm per finger)
GRIP_GOAL_TOL_DEG = 2.0      # a press that stops this near its goal without pushing touched nothing: it closes on
                             # (an empty gripper said it held something, 2026-12-15: it had caught for a moment)
GRIP_STILL_S = 1.5           # not seen closing for this long: it can't move, the object is already between the fingers
# Measuring the gripper's closing (Centre tab, measure_grip_close): with the gripper empty, it closes at
# GRIP_TOUCH_DPS with each current in turn until it closes smoothly; a squeeze then closes to the touch with
# that current, kept in the arm profile (gripper_close_ma). The real gripper's rails take ~170 mA to slide:
# 150 mA stalled it, and a moment's catch looked like an object (2026-12-15)
GRIP_MEASURE_LEVELS_MA = (150.0, 200.0, 250.0, 300.0, 350.0, 400.0, 500.0, 600.0)
GRIP_MEASURE_TRIES = 2       # it must close smoothly this many times in a row
GRIP_MEASURE_OPEN_MA = 600.0  # opening between tries (it is empty: nothing to crush)
GRIP_MEASURE_END_DEG = 5.0   # it stays this far from either end
GRIP_MEASURE_EDGE_DEG = 15.0  # the speed is judged this far from where it starts and stops (speeding up, slowing)
GRIP_MEASURE_STALL_S = 1.5   # not moving for this long: stuck (or at the end)
GRIP_CLOSE_MA_RANGE = (50.0, 1000.0)   # a profile's gripper_close_ma must be inside this


def grip_past_deg(ma: float) -> float:
    """How far past the touch a grab of ma may close the gripper (degrees)."""
    return GRIP_PAST_DEG + ma / 100.0 * GRIP_PAST_DEG_PER_100MA
# At a waypoint the gripper: stays (None); goes to its open or closed end; grabs (closes until it holds
# something, at grab_ma); or goes "to" the opening stored with the waypoint (its deg["J4"])
GRIPPER_ACTIONS = (None, "open", "close", "grab", "to")

# Gamepad control (web console, tab 9): the page moves a target for the joints (from the sticks, through the
# inverse kinematics) and poll() sends it to the servos at every reading, like a replay
JOG_DPS = 90.0               # the servos' top speed towards a streamed target


def gravity_torques(deg: list[float]) -> list[float]:
    """Torque gravity puts on each joint [N*m] in a pose (degrees, J1..J4): the torque the motor must
    give to hold it. Only the shoulder and elbow carry weight; their axes are parallel and horizontal,
    so it is a sum of mass x g x horizontal distance. The numbers come from the MuJoCo model
    (gravity_model.py); the formula is explained in software/simulation/mujoco/gravity_table.py."""
    g = GRAVITY_MODEL
    q2, q3 = math.radians(deg[1]), math.radians(deg[2])
    q4 = math.radians(deg[3]) if len(deg) > 3 else 0.0

    def h(phi, v):
        return v[0] * math.cos(phi) - v[1] * math.sin(phi)

    cf = (g["c_f"][0] + g["finger_shift"] * q4 / g["m_f"], g["c_f"][1])
    fore = g["m_f"] * h(q2 - q3, cf)
    return [0.0, g["g"] * (g["m_u"] * h(q2, g["c_u"]) + g["m_f"] * h(q2, g["e"]) + fore), -g["g"] * fore, 0.0]


def free_move_currents(deg: list[float], dps: list[float], strength: float = 1.0,
                       flip: dict | None = None, ranges: dict | None = None) -> dict:
    """Free-move currents for the shoulder and elbow: the share `strength` of the gravity current,
    plus the soft wall near the ends of the range. flip: {"J2": True} if that motor turned out to push
    the other way. ranges: {"J2": (lo, hi)} where a joint's range is narrower than the model's (its limits).
    -> {"J2": (mA, in_wall), "J3": ...}"""
    tau = gravity_torques(deg)
    flip = flip or {}
    out = {}
    for key in FREE_JOINTS:
        i = next(n for n, j in enumerate(JOINTS) if j.key == key)
        j = JOINTS[i]
        ma = strength * tau[i] / KT_NM_PER_A * 1000.0
        lo, hi = (ranges or {}).get(key, (j.min_deg, j.max_deg))
        past = min(deg[i] - (lo + WALL_DEG), 0.0) + max(deg[i] - (hi - WALL_DEG), 0.0)
        if past:
            push = past * WALL_MA_PER_DEG + (dps[i] if i < len(dps) else 0.0) * WALL_MA_PER_DPS
            ma -= max(-WALL_MAX_MA, min(WALL_MAX_MA, push))
        if flip.get(key):
            ma = -ma
        ma = max(-FREE_CAP_MA, min(FREE_CAP_MA, ma))
        out[key] = (math.trunc(ma / MA_PER_UNIT) * MA_PER_UNIT + 0.0, past != 0)
    return out


def add_sim_gravity(servos, scale: float = 1.0) -> None:
    """Gives simulated servos (SimServo) the arm's weight in force mode, so free move can be tried
    on the simulated bus. scale > 1: the "real" arm is heavier than the model."""
    by_id = {s.sid: s for s in servos}

    def angles():
        return [j.sign * deg_from_pos(by_id[j.id].present()) if j.id in by_id else 0.0 for j in JOINTS]

    for i, j in enumerate(JOINTS):
        if j.id in by_id and j.key in FREE_JOINTS:
            by_id[j.id].load_ma = lambda i=i, sg=j.sign: sg * scale * gravity_torques(angles())[i] / KT_NM_PER_A * 1000.0


def current_units(ma: float, sign: int = 1) -> int:
    """Force setpoint for the servo: mA towards + angles (the joint's sign) -> signed register units
    (see CURRENT_SIGN)."""
    return int(round(CURRENT_SIGN * sign * ma / MA_PER_UNIT))


def deg_from_pos(pos: int) -> float:
    """Present position (0..4095) -> degrees from upright (-180..+180)."""
    d = (pos - CENTER) % STEPS_PER_REV
    if d >= STEPS_PER_REV // 2:
        d -= STEPS_PER_REV
    return steps_to_deg(d)


def pos_from_deg(deg: float) -> int:
    return max(0, min(STEPS_PER_REV - 1, CENTER + deg_to_steps(deg)))


@dataclass
class JointState:
    joint: Joint
    id: int
    online: bool = False
    fb: Feedback | None = None
    torque: bool = False
    mode: int | None = None
    orig_mode: int | None = None
    prot_ma: float = 3250.0
    goal_deg: float = 0.0
    speed_dps: float = 0.0
    force_ma: float = 0.0
    move_dps: float = DEFAULT_MOVE_DPS
    strength_ma: float = DEFAULT_STRENGTH_MA
    stuck_since: float | None = None   # when it started pushing at its strength limit without reaching its target
    stuck: bool = False                # ...and it has been said
    misses: int = 0
    last_try: float = 0.0
    peak_ma: float = 0.0
    range: tuple[float, float] | None = None   # the gripper's range from its calibration (Save open / closed)

    @property
    def min_deg(self) -> float:
        """Lowest angle the console drives this joint to: the model's safe range, or the gripper's calibration."""
        return self.range[0] if self.range else self.joint.min_deg

    @property
    def max_deg(self) -> float:
        return self.range[1] if self.range else self.joint.max_deg

    @property
    def angle(self) -> float | None:
        return self.joint.sign * deg_from_pos(self.fb.pos) if self.fb else None

    @property
    def speed_dps_now(self) -> float | None:
        return self.joint.sign * speed_units_to_dps(self.fb.speed) if self.fb else None

    @property
    def current_now(self) -> float | None:
        """The motor's current, mA, + when it pushes towards + angles."""
        return CURRENT_SIGN * self.joint.sign * self.fb.current if self.fb else None

    def pos_for(self, deg: float) -> int:
        """Angle (model direction) -> the servo's position."""
        return pos_from_deg(self.joint.sign * deg)

    @property
    def label(self) -> str:
        return f"{self.joint.key} {self.joint.name}"


# ---- settings (EEPROM) ------------------------------------------------------------------
@dataclass(frozen=True)
class Setting:
    key: str
    label: str
    unit: str
    help: str
    addr: int
    size: int
    lo: float
    hi: float
    scale: float = 1.0           # user value = raw * scale (+ shift)
    angle: bool = False          # raw is a position: user value = degrees from upright
    live: int | None = None      # RAM copy to update at once, so the change works without a power cycle
    also: int | None = None      # second EEPROM address that gets the same value
    advanced: bool = False
    decimals: int = 0
    factory: float = 0.0         # value read from a new HD1910M (firmware 3.46)

    def to_user(self, raw: int) -> float:
        if self.angle:
            return round(steps_to_deg(raw - CENTER), 1)
        return round(raw * self.scale, self.decimals)

    def to_raw(self, value: float) -> int:
        if self.angle:
            return pos_from_deg(value)
        return int(round(value / self.scale))


SETTINGS = [
    Setting("kp", "Stiffness (P)", "", "How hard the motor pushes back toward its target. Higher = snappier "
            "and holds better; too high and the joint shakes.", ADDR_KP, 1, 0, 254, live=ADDR_KP_LIVE,
            factory=32),
    Setting("kd", "Damping (D)", "", "Brakes the motor as it nears the target, to stop overshoot and wobble. "
            "Too high and it buzzes.", ADDR_KD, 1, 0, 254, live=ADDR_KD_LIVE, factory=40),
    Setting("ki", "Drift correction (I)", "", "Slowly adds push when the joint stays a little off target, "
            "e.g. under gravity. Leave at 0 unless needed.", ADDR_KI, 1, 0, 254, live=ADDR_KI_LIVE, advanced=True,
            factory=0),
    Setting("min_angle", "Lowest angle allowed", "deg", "Neither the servo nor the console goes "
            "below this angle (0 = upright): use it for short cables, or to keep a joint away from something. "
            "-180 means no limit on this side. On the gripper, Save open sets it.", ADDR_MIN_ANGLE, 2, -180, 180, angle=True,
            decimals=1, factory=-180),
    Setting("max_angle", "Highest angle allowed", "deg", "Neither the servo nor the console goes "
            "above this angle. +180 means no limit on this side. On the gripper, Save closed sets it.", ADDR_MAX_ANGLE, 2, -180, 180, angle=True, decimals=1,
            factory=179.9),
    Setting("prot_current", "Current limit", "mA", "Most current the motor may draw. Lower = gentler "
            "and safer for fingers; too low and the arm cannot lift itself.", ADDR_PROT_CURRENT, 2, 0, 13300,
            scale=MA_PER_UNIT, factory=3250),
    Setting("max_torque", "Maximum power", "%", "Caps the motor drive. 100 = full strength.",
            ADDR_MAX_TORQUE, 2, 0, 100, scale=0.1, live=ADDR_TORQUE_LIMIT, decimals=1, factory=100),
    Setting("max_temp", "Shut-off temperature", "C", "Above this the servo switches its motor off "
            "to protect itself.", ADDR_MAX_TEMP, 1, 30, 100, factory=80),
    Setting("min_volt", "Lowest supply voltage", "V", "Below this the servo reports a voltage problem. "
            "The arm runs on 6 V.", ADDR_MIN_VOLT, 1, 3.5, 25.4, scale=0.1, decimals=1, advanced=True,
            factory=4.0),
    Setting("max_volt", "Highest supply voltage", "V", "Above this the servo reports a voltage problem. "
            "The servo is rated up to 8.4 V.", ADDR_MAX_VOLT, 1, 3.5, 25.4, scale=0.1, decimals=1,
            advanced=True, factory=10.0),
    Setting("overcurrent_time", "Over-current delay", "ms", "How long the current may stay above the limit "
            "before the servo cuts out.", ADDR_OVERCURRENT_TIME, 1, 0, 2540, scale=10, advanced=True,
            factory=2000),
    Setting("deadzone", "Dead zone", "steps", "Tiny position errors (1 step = 0.09 deg) the motor ignores, "
            "so it does not hunt back and forth.", ADDR_DEADZONE_POS, 1, 0, 16, also=ADDR_DEADZONE_NEG,
            advanced=True, factory=1),
]
SETTINGS_BY_KEY = {s.key: s for s in SETTINGS}


# ---- the arm profile ----------------------------------------------------------------------
# What the console knows about this arm beyond what the servos store: which way each joint counts, and the
# dock's angles. Kept on this computer (PROFILE_PATH; the web console keeps it in the browser), so a new
# version of the console keeps it, and saved to a file with a copy of each servo's calibration. The web
# console reads and writes the same file format.
PROFILE_FORMAT = "roboarm-profile"
PROFILE_VERSION = 1
PROFILE_PATH = os.path.join(os.path.expanduser("~"), ".config", "roboarm", "profile.json")


def default_profile() -> dict:
    """The built-in values: what this version of the console assumes when no profile is kept."""
    return {"format": PROFILE_FORMAT, "version": PROFILE_VERSION,
            "joints": {j.key: {"sign": j.sign} for j in JOINTS},
            "dock_pose": dict(DOCK_POSE), "gripper_close_ma": None}


def check_profile(p) -> tuple[dict | None, str]:
    """A profile read from a file or typed in -> (the clean profile, "") or (None, what is wrong). Missing
    values take the built-in ones; a copy of the servos' calibration ("servos") is kept as it is."""
    if not isinstance(p, dict) or p.get("format") != PROFILE_FORMAT:
        return None, "This is not a RoboArm profile file."
    if not isinstance(p.get("version"), int) or p["version"] > PROFILE_VERSION:
        return None, "This profile was made by a newer version of the console. Update the console first."
    out = default_profile()
    joints = p.get("joints") or {}
    for j in JOINTS:
        sign = (joints.get(j.key) or {}).get("sign", j.sign)
        if sign not in (1, -1):
            return None, f"{j.key} {j.name}: the direction must be 1 or -1, not {sign!r}."
        out["joints"][j.key]["sign"] = sign
    dock = p.get("dock_pose") or {}
    for j in JOINTS:
        if j.key not in out["dock_pose"]:
            continue
        v = dock.get(j.key, out["dock_pose"][j.key])
        if not isinstance(v, (int, float)) or isinstance(v, bool) or not j.min_deg <= v <= j.max_deg:
            return None, f"Dock angle of the {j.name.lower()}: {v!r} is outside {j.min_deg:+.0f}..{j.max_deg:+.0f} deg."
        out["dock_pose"][j.key] = float(v)
    close = p.get("gripper_close_ma")
    if close is not None:
        lo, hi = GRIP_CLOSE_MA_RANGE
        if not isinstance(close, (int, float)) or isinstance(close, bool) or not lo <= close <= hi:
            return None, f"The gripper's closing current must be {lo:.0f}..{hi:.0f} mA, not {close!r}."
        out["gripper_close_ma"] = float(close)
    if isinstance(p.get("servos"), dict):
        out["servos"] = p["servos"]
    return out, ""


def profile_changes(old: dict, new: dict) -> list[str]:
    """Plain-words list of what applying `new` changes, for the question asked first."""
    out = []
    for j in JOINTS:
        a, b = old["joints"][j.key]["sign"], new["joints"][j.key]["sign"]
        if a != b:
            out.append(f"{j.name}: turns {'the other way to' if b < 0 else 'the same way as'} the simulator")
    for k, v in new["dock_pose"].items():
        if old["dock_pose"].get(k) != v:
            name = next(j.name for j in JOINTS if j.key == k).lower()
            out.append(f"Dock angle of the {name}: {old['dock_pose'].get(k, 0):+.1f} -> {v:+.1f} deg")
    a, b = old.get("gripper_close_ma"), new.get("gripper_close_ma")
    if a != b:
        word = lambda x: "not measured" if x is None else f"{x:.0f} mA"   # noqa: E731
        out.append(f"The gripper's closing current: {word(a)} -> {word(b)}")
    return out


def read_profile_file(path: str) -> tuple[dict | None, str]:
    try:
        with open(path) as f:
            return check_profile(json.load(f))
    except FileNotFoundError:
        return None, f"There is no file {path}."
    except (OSError, ValueError) as e:
        return None, f"Could not read {path}: {e}"


def write_profile_file(path: str, p: dict) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w") as f:
        json.dump(p, f, indent=2)
        f.write("\n")


# ---- teach: the sequence --------------------------------------------------------------------
# The sequence the Teach tab keeps (also kept on this computer, SEQUENCE_PATH) and saves to a file. The web
# console reads and writes the same file format.
SEQUENCE_PATH = os.path.join(os.path.expanduser("~"), ".config", "roboarm", "sequence.json")


def smooth_step(u: float) -> tuple[float, float]:
    """The curve every joint follows on a move, u = 0..1 of the move's time -> (share of the way done, its
    rate). Starts and stops with no speed and no acceleration; top rate 1.875 at the middle."""
    u = max(0.0, min(1.0, u))
    return u * u * u * (10 - 15 * u + 6 * u * u), 30 * u * u * (1 - u) * (1 - u)


def move_time(a: dict, b: dict, dps: float) -> float:
    """Seconds for a move from pose a to pose b (degrees by joint) whose fastest joint peaks at dps."""
    d = max((abs(b[k] - a[k]) for k in b if k in a), default=0.0)
    return 0.0 if d < 0.05 else max(TEACH_MIN_MOVE_S, 1.875 * d / dps)


def new_waypoint(deg: dict) -> dict:
    return {"deg": {j.key: round(float(deg[j.key]), 1) for j in JOINTS}, "pause_s": 0.0, "gripper": None,
            "grab_ma": TEACH_GRAB_MA}


def waypoint_problems(waypoints: list, ranges: dict) -> list[str]:
    """Waypoints outside the joints' ranges ({key: (lo, hi)}, the arm's st.min_deg..max_deg), in plain words."""
    out = []
    for n, w in enumerate(waypoints, 1):
        for j in JOINTS:
            lo, hi = ranges.get(j.key, (j.min_deg, j.max_deg))
            v = w["deg"][j.key]
            if not lo - 1e-6 <= v <= hi + 1e-6:
                out.append(f"Waypoint {n}: the {j.name.lower()} at {v:+.1f}° is outside its range "
                           f"{lo:+.1f}..{hi:+.1f}°. Replace or remove it.")
    return out


class TeachSequence:
    """The waypoints of the Teach tab, and the changes made to them there. Each waypoint:
    {"deg": {J1..J4: angle}, "pause_s": seconds to wait there, "gripper": one of GRIPPER_ACTIONS,
     "grab_ma": the current a grab there squeezes with}."""

    def __init__(self, waypoints: list | None = None, speed_dps: float = TEACH_DEFAULT_DPS):
        self.waypoints = waypoints or []
        self.speed_dps = speed_dps

    def __len__(self) -> int:
        return len(self.waypoints)

    def add(self, deg: dict, at: int | None = None) -> int:
        """Add a pose after waypoint `at` (index), or at the end. -> its index."""
        if len(self.waypoints) >= TEACH_MAX_WAYPOINTS:
            raise ValueError(f"A sequence has at most {TEACH_MAX_WAYPOINTS} waypoints.")
        i = len(self.waypoints) if at is None else max(0, min(len(self.waypoints), at + 1))
        self.waypoints.insert(i, new_waypoint(deg))
        return i

    def remove(self, i: int) -> None:
        del self.waypoints[i]

    def move(self, i: int, d: int) -> int:
        """Move waypoint i up (d = -1) or down (+1). -> its new index."""
        k = i + d
        if not (0 <= i < len(self.waypoints) and 0 <= k < len(self.waypoints)):
            return i
        w = self.waypoints
        w[i], w[k] = w[k], w[i]
        return k

    def replace(self, i: int, deg: dict) -> None:
        """New angles for waypoint i; its pause and gripper action stay."""
        self.waypoints[i]["deg"] = new_waypoint(deg)["deg"]

    def set_pause(self, i: int, s: float) -> None:
        self.waypoints[i]["pause_s"] = round(max(0.0, min(TEACH_MAX_PAUSE_S, float(s))), 1)

    def set_gripper(self, i: int, action: str | None) -> None:
        if action not in GRIPPER_ACTIONS:
            raise ValueError(f"Gripper action must be open, close, grab, to or none, not {action!r}.")
        self.waypoints[i]["gripper"] = action

    def set_opening(self, i: int, deg: float) -> None:
        """The gripper angle waypoint i goes to with the "to" action (its stored gripper angle)."""
        j = next(j for j in JOINTS if j.key == "J4")
        self.waypoints[i]["deg"]["J4"] = round(max(j.min_deg, min(j.max_deg, float(deg))), 1)

    def set_grab_ma(self, i: int, ma: float) -> None:
        """How hard a grab at waypoint i squeezes."""
        self.waypoints[i]["grab_ma"] = clamp_grab(ma)

    def clear(self) -> None:
        self.waypoints = []

    @property
    def uses_gripper_actions(self) -> bool:
        """If any waypoint has a gripper action, the gripper moves only there."""
        return any(w["gripper"] for w in self.waypoints)

    def to_file(self) -> dict:
        return {"format": TEACH_FORMAT, "version": TEACH_VERSION, "saved": time.strftime("%Y-%m-%d %H:%M:%S"),
                "speed_dps": self.speed_dps, "waypoints": [dict(w, deg=dict(w["deg"])) for w in self.waypoints]}


def clamp_grab(ma: float) -> float:
    return float(round(max(TEACH_GRAB_MIN_MA, min(TEACH_GRAB_MAX_MA, float(ma)))))


def check_sequence(p) -> tuple[TeachSequence | None, str]:
    """A sequence read from a file -> (TeachSequence, "") or (None, what is wrong). Angles must be inside the
    model's safe ranges; the arm's own, narrower ranges are checked before playing (waypoint_problems)."""
    if not isinstance(p, dict) or p.get("format") != TEACH_FORMAT:
        return None, "This is not a RoboArm sequence file."
    if not isinstance(p.get("version"), int) or p["version"] > TEACH_VERSION:
        return None, "This sequence was made by a newer version of the console. Update the console first."
    wps = p.get("waypoints")
    if not isinstance(wps, list) or len(wps) > TEACH_MAX_WAYPOINTS:
        return None, f"The file needs a list of at most {TEACH_MAX_WAYPOINTS} waypoints."
    num = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)  # noqa: E731
    out = []
    grab0 = p.get("grab_ma", TEACH_GRAB_MA)              # version 2: one grab current for the whole sequence
    grab0 = clamp_grab(grab0) if num(grab0) else TEACH_GRAB_MA
    for n, w in enumerate(wps, 1):
        deg = w.get("deg") if isinstance(w, dict) else None
        if not isinstance(deg, dict):
            return None, f"Waypoint {n} has no angles."
        for j in JOINTS:
            v = deg.get(j.key)
            if not num(v) or not j.min_deg <= v <= j.max_deg:
                return None, (f"Waypoint {n}: the {j.name.lower()}'s angle {v!r} is outside its safe range "
                              f"{j.min_deg:+.0f}..{j.max_deg:+.0f}°.")
        pause = w.get("pause_s", 0.0)
        if not num(pause) or not 0 <= pause <= TEACH_MAX_PAUSE_S:
            return None, f"Waypoint {n}: the pause must be 0 to {TEACH_MAX_PAUSE_S:.0f} s, not {pause!r}."
        grip = w.get("gripper")
        if grip not in GRIPPER_ACTIONS:
            return None, f"Waypoint {n}: the gripper action must be open, close, grab, to or none, not {grip!r}."
        grab = w.get("grab_ma", grab0)
        if not num(grab):
            return None, f"Waypoint {n}: the grab strength must be a number of mA, not {grab!r}."
        out.append({"deg": {j.key: float(deg[j.key]) for j in JOINTS}, "pause_s": float(pause), "gripper": grip,
                    "grab_ma": clamp_grab(grab)})
    speed = p.get("speed_dps", TEACH_DEFAULT_DPS)
    speed = max(TEACH_MIN_DPS, min(TEACH_MAX_DPS, float(speed))) if num(speed) else TEACH_DEFAULT_DPS
    return TeachSequence(out, speed), ""


def read_sequence_file(path: str) -> tuple[TeachSequence | None, str]:
    try:
        with open(path) as f:
            return check_sequence(json.load(f))
    except FileNotFoundError:
        return None, f"There is no file {path}."
    except (OSError, ValueError) as e:
        return None, f"Could not read {path}: {e}"


class Arm:
    def __init__(self, bus: Bus, joints: list[Joint] = JOINTS):
        self.bus = bus
        self.joints = joints
        self.states = [JointState(j, j.id, strength_ma=j.strength_ma) for j in joints]
        self.lock = threading.RLock()
        self.stops = 0               # counts STOP presses: a task started before a STOP must not switch a motor on
        self.rec_file = None
        self.rec_writer = None
        self.rec_path: str | None = None
        self.t0 = time.monotonic()
        self.free: dict | None = None   # free move settings and state while it is on
        self.play: dict | None = None   # the replay of a taught sequence while it runs
        self.grip: dict | None = None   # teaching how hard a grab squeezes (squeeze), while it is on
        self.squeezing: float | None = None   # the current the gripper squeezes with (a grab), until it is moved
        self.sq: dict | None = None           # that squeeze: closing to the touch, then pressing (_squeeze_step)
        self.jog: dict | None = None    # gamepad control: the joints' target, streamed by poll(), while it is on
        self.dock_pose = dict(DOCK_POSE)
        self.profile = default_profile()
        self.profile_changed = False    # the arm changed the profile itself (a measurement): the console keeps it
        self.gmeas: dict | None = None  # measuring the gripper's closing (measure_grip_close), while it runs

    # ---- connection ----
    def state(self, key: str) -> JointState:
        return next(s for s in self.states if s.joint.key == key)

    def connect(self) -> list[JointState]:
        """Look for every joint's servo. Returns the ones that answered."""
        with self.lock:
            for st in self.states:
                st.id = st.joint.id
                self._attach(st)
            return [s for s in self.states if s.online]

    def _attach(self, st: JointState) -> bool:
        st.last_try = time.monotonic()
        if not self.bus.ping(st.id):
            st.online = False
            return False
        mode = self.bus.r1(st.id, ADDR_MODE)
        if st.orig_mode is None:
            st.orig_mode = mode
        st.mode = mode
        st.torque = bool(self.bus.r1(st.id, ADDR_TORQUE))
        prot = self.bus.r2(st.id, ADDR_PROT_CURRENT)
        if prot:
            st.prot_ma = prot * MA_PER_UNIT
            st.strength_ma = min(st.joint.strength_ma, st.prot_ma)
        st.fb = self.bus.feedback(st.id)
        st.online = st.fb is not None
        st.misses = 0
        if st.online:
            st.range = self._servo_range(st)
        return st.online

    def _servo_range(self, st: JointState) -> tuple[float, float] | None:
        """The range set by the servo's own angle limits ("Lowest / Highest angle allowed", tab 5), in the
        model's direction, or None where they leave the model's safe range as it is. For the base, shoulder
        and elbow they can only narrow it (short cables, or a user's choice). For the gripper they are its
        two ends from Save closed / Save open, which replace the model's; a side without a limit yet (after
        Save closed, before Save open) keeps the model's end."""
        d = self.bus.read(st.id, ADDR_MIN_ANGLE, 4)
        if d is None:
            return None
        lo, hi = (steps_to_deg(u16(d, i) - CENTER) for i in (0, 2))
        if st.joint.sign < 0:
            lo, hi = -hi, -lo
        j = st.joint
        if st.joint.key == "J4":
            lo = j.min_deg if lo <= -179.8 else round(lo, 1)
            hi = j.max_deg if hi >= 179.8 else round(hi, 1)
        else:
            lo, hi = max(j.min_deg, round(lo, 1)), min(j.max_deg, round(hi, 1))
        if (lo, hi) == (j.min_deg, j.max_deg) or lo >= hi:
            return None
        return (lo, hi)

    def scan(self, top: int = 20) -> list[int]:
        with self.lock:
            return [i for i in range(0, min(top, MAX_ID) + 1) if self.bus.ping(i)]

    # ---- polling, called ~20 times a second from a background thread ----
    def poll(self) -> list[str]:
        events: list[str] = []
        with self.lock:
            now = time.monotonic()
            for st in self.states:
                if not st.online:
                    if now - st.last_try > 2.0 and self._attach(st):
                        events.append(f"{st.label} (ID {st.id}) is connected.")
                    continue
                fb = self.bus.feedback(st.id)
                if fb is None:
                    st.misses += 1
                    if st.misses >= 5:
                        st.online = False
                        st.last_try = now
                        events.append(f"Lost contact with {st.label} (ID {st.id}). Check its cable.")
                    continue
                st.misses = 0
                st.fb = fb
                st.peak_ma = max(st.peak_ma, abs(fb.current))
                tq = self.bus.r1(st.id, ADDR_TORQUE)
                if tq is not None:
                    if st.torque and not tq:
                        why = ", ".join(status_problems(fb.status)) or "protection or power dip"
                        events.append(f"{st.label} switched its motor off by itself ({why}).")
                    st.torque = bool(tq)
                events += self._watchdog(st)
                events += self._stuck_check(st, now)
            if self.free:
                events += self._free_move_step()
            if self.sq:
                events += self._squeeze_step()
            if self.play:
                events += self._play_step()
            if self.grip:
                events += self._grip_step()
            if self.jog:
                events += self._jog_step()
            if self.gmeas:
                events += self._gmeas_step()
            if self.rec_writer:
                self._record()
        return events

    def _watchdog(self, st: JointState) -> list[str]:
        """Speed and force modes have no target angle, so stop them before a joint limit."""
        if self._free_joint(st):
            return []                   # free move has its own soft wall
        if not st.torque or st.mode not in (MODE_SPEED, MODE_CURRENT) or st.fb is None:
            return []
        cmd = st.speed_dps if st.mode == MODE_SPEED else st.force_ma
        if cmd == 0:
            return []
        a = st.angle
        ahead = a + (st.speed_dps_now or 0.0) * LOOKAHEAD_S
        if (cmd > 0 and max(a, ahead) >= st.max_deg - 1) or (cmd < 0 and min(a, ahead) <= st.min_deg + 1):
            self._zero_command(st)
            edge = st.max_deg if cmd > 0 else st.min_deg
            return [f"{st.label} stopped: it reached its safe limit ({edge:+.0f} deg)."]
        return []

    def _stuck_check(self, st: JointState, now: float) -> list[str]:
        """A joint holding at an angle that can't reach its target because it already uses all the current it
        is allowed (its strength limit): say so once, with what to do. Not the gripper: for it, pushing
        without getting there is holding something."""
        if st.joint.key == "J4":
            return []
        f = st.fb
        held_short = (st.torque and st.mode == MODE_POSITION and f is not None
                      and abs(st.angle - st.goal_deg) > STUCK_DEG and abs(st.speed_dps_now or 0.0) < 2.0)
        if not held_short:                    # it got there, it moves, or its motor is off: all clear
            st.stuck_since, st.stuck = None, False
            return []
        if abs(f.current) < STUCK_SHARE * st.strength_ma:
            if not st.stuck:                  # not at its limit (a dip in the reading doesn't clear a warning)
                st.stuck_since = None
            return []
        if st.stuck_since is None:
            st.stuck_since = now
        if st.stuck or now - st.stuck_since < STUCK_S:
            return []
        st.stuck = True
        return [f"{st.label} can't reach {st.goal_deg:+.1f}°: it is pushing as hard as it is allowed "
                f"({st.strength_ma:.0f} mA). Raise its strength limit on the Move tab, or check that nothing "
                "is in its way."]

    # ---- free move ----
    def _free_joint(self, st: JointState) -> bool:
        return self.free is not None and st.joint.key in FREE_JOINTS

    @property
    def free_move_on(self) -> bool:
        return self.free is not None

    def start_free_move(self, strength: float = 1.0, flip: dict | None = None) -> str:
        """Free move on: the shoulder and elbow switch to force mode with the current that carries their
        weight in the present pose, straight away (no ramp: ramping up from 0 lets a loaded arm sag).
        The base relaxes so it turns by hand; the gripper is left as it is."""
        with self.lock:
            sts = [self.state(k) for k in FREE_JOINTS]
            missing = [st for st in sts if not st.online]
            if missing:
                return f"Free move needs {' and '.join(st.label for st in missing)}: not connected."
            for st in sts:
                fb = self.bus.feedback(st.id)
                if fb is None:
                    return f"{st.label} does not answer."
                st.fb = fb
            self.play = self.jog = None                  # a replay or gamepad control ends: free move takes over
            free = {"strength": strength, "flip": dict(flip or {}), "last": None, "wall": {}, "sent": {}}
            cur = free_move_currents([s.angle or 0.0 for s in self.states], [0.0] * 4, strength, free["flip"],
                                     self._ranges())
            for st in sts:
                self.set_mode(st, MODE_CURRENT)          # motor off first, as for every mode change
                ma = cur[st.joint.key][0]
                self.bus.w2(st.id, ADDR_GOAL_CURRENT, enc_sm(current_units(ma, st.joint.sign)))
                st.torque = self.bus.w1(st.id, ADDR_TORQUE, 1)
                st.force_ma = free["sent"][st.joint.key] = ma
            base = self.state("J1")
            if base.online and base.torque:
                self.hold(base, False)
            free["last"] = (time.monotonic(), [s.angle or 0.0 for s in self.states])
            self.free = free
            return "Free move is on: the motors carry the arm. Push it anywhere; it stays where you leave it."

    def set_free_move(self, strength: float | None = None, flip: dict | None = None) -> None:
        """Change strength or flip while free move is on (used at the next reading)."""
        if self.free is not None:
            if strength is not None:
                self.free["strength"] = strength
            if flip is not None:
                self.free["flip"] = dict(flip)

    def stop_free_move(self) -> str:
        """Free move off: the shoulder and elbow hold where they are."""
        with self.lock:
            if self.free is None:
                return "Free move is already off."
            self.free = None
            return self._hold_free_joints("Free move is off: the shoulder and elbow hold where they are.")

    def _hold_free_joints(self, msg: str) -> str:
        for k in FREE_JOINTS:
            st = self.state(k)
            if st.online and st.torque:
                self.set_mode(st, MODE_POSITION)
                self.hold(st, True)
        return msg

    def _free_move_step(self) -> list[str]:
        """One free-move update, after every reading (~20 a second)."""
        free = self.free
        sts = [self.state(k) for k in FREE_JOINTS]
        gone = next((st for st in sts if not st.online or not st.torque or st.mode != MODE_CURRENT), None)
        if gone:
            self.free = None
            why = "lost contact" if not gone.online else "switched its motor off" if not gone.torque else "changed mode"
            return [self._hold_free_joints(f"Free move ended: {gone.label} {why}. "
                                           "The joints still on hold where they are.")]
        t = time.monotonic()
        deg = [s.angle or 0.0 for s in self.states]
        t0, deg0 = free["last"]
        dt = t - t0
        dps = [(d - d0) / dt if dt > 0.005 else 0.0 for d, d0 in zip(deg, deg0)]
        free["last"] = (t, deg)
        cur = free_move_currents(deg, dps, free["strength"], free["flip"], self._ranges())
        events = []
        for st in sts:
            key = st.joint.key
            ma, wall = cur[key]
            if ma != free["sent"].get(key):
                self.bus.w2(st.id, ADDR_GOAL_CURRENT, enc_sm(current_units(ma, st.joint.sign)))
                free["sent"][key] = st.force_ma = ma
            if wall and not free["wall"].get(key):
                events.append(f"{st.label} is near the end of its safe range: it pushes back.")
            free["wall"][key] = wall
        return events

    def ranges(self) -> dict:
        """Each joint's range as the console drives it: {key: (st.min_deg, st.max_deg)}."""
        return {s.joint.key: (s.min_deg, s.max_deg) for s in self.states}

    _ranges = ranges

    # ---- commands ----
    def _units(self, ma: float) -> int:
        return max(1, int(round(ma / MA_PER_UNIT)))

    def _zero_command(self, st: JointState) -> None:
        if st.mode == MODE_SPEED:
            st.speed_dps = 0.0
            self.bus.move_block(st.id, ACC, 0, self._units(st.strength_ma), 0)
        elif st.mode == MODE_CURRENT:
            st.force_ma = 0.0
            self.bus.w2(st.id, ADDR_GOAL_CURRENT, 0)

    def stop_all(self) -> None:
        """Emergency stop: motor power off everywhere (broadcast, then each servo to be sure)."""
        with self.lock:
            self.stops += 1
            self.free = self.play = self.grip = self.squeezing = self.jog = self.gmeas = None
            self.bus.w1(BROADCAST_ID, ADDR_TORQUE, 0)
            for st in self.states:
                st.speed_dps = st.force_ma = 0.0
                if st.online:
                    self.bus.w1(st.id, ADDR_TORQUE, 0)
                st.torque = False

    def set_mode(self, st: JointState, mode: int) -> bool:
        """Changing mode always switches the motor off first, so nothing jumps."""
        with self.lock:
            self.bus.w1(st.id, ADDR_TORQUE, 0)
            st.torque = False
            ok = self.bus.w1(st.id, ADDR_MODE, mode)
            if ok:
                st.mode = mode
            st.speed_dps = st.force_ma = 0.0
            if st.angle is not None:
                st.goal_deg = round(st.angle, 1)
            return ok

    def hold(self, st: JointState, on: bool) -> str:
        with self.lock:
            if st.joint.key == "J4":
                self.squeezing = None                 # holding where it is (or relaxing) lets go
            if not on:
                self.bus.w1(st.id, ADDR_TORQUE, 0)
                st.torque = False
                return f"{st.label} is relaxed (motor off)."
            if st.mode not in MODE_LABELS:
                self.set_mode(st, MODE_POSITION)
            fb = self.bus.feedback(st.id)
            if fb is None:
                return f"{st.label} does not answer."
            st.fb = fb
            if st.mode == MODE_POSITION:
                st.goal_deg = round(st.angle, 1)        # hold where it is: no jump
                self.bus.move_block(st.id, ACC, fb.pos, self._units(st.strength_ma), self._move_units(st))
            elif st.mode == MODE_SPEED:
                st.speed_dps = 0.0
                self.bus.move_block(st.id, ACC, 0, self._units(st.strength_ma), 0)
            else:
                st.force_ma = 0.0
                self.bus.w2(st.id, ADDR_GOAL_CURRENT, 0)
            ok = self.bus.w1(st.id, ADDR_TORQUE, 1)
            st.torque = ok
            return f"{st.label} is holding (motor on)." if ok else f"{st.label}: could not switch the motor on."

    def _move_units(self, st: JointState) -> int:
        return max(1, dps_to_speed_units(st.move_dps))

    def go_to(self, st: JointState, deg: float) -> str:
        """Position mode: move to an angle, clamped to the joint's safe range."""
        with self.lock:
            clamped = max(st.min_deg, min(st.max_deg, deg))
            if st.joint.key == "J4":
                self.squeezing = None
            st.goal_deg = round(clamped, 1)
            note = "" if clamped == deg else f" (limited to the safe range {st.min_deg:+.0f}..{st.max_deg:+.0f} deg)"
            if st.mode != MODE_POSITION or not st.torque:
                return f"Target set to {st.goal_deg:+.1f} deg{note}. Press Hold to power the motor."
            self.bus.move_block(st.id, ACC, st.pos_for(clamped), self._units(st.strength_ma),
                                self._move_units(st))
            return f"{st.label} moving to {st.goal_deg:+.1f} deg{note}."

    def set_speed(self, st: JointState, dps: float) -> str:
        with self.lock:
            dps = max(-MAX_SPEED_DPS, min(MAX_SPEED_DPS, dps))
            units = dps_to_speed_units(st.joint.sign * dps)
            st.speed_dps = st.joint.sign * speed_units_to_dps(units)   # what the servo can really do
            if st.mode != MODE_SPEED or not st.torque:
                return f"Speed set to {st.speed_dps:+.1f} deg/s. Press Hold to power the motor."
            self.bus.move_block(st.id, ACC, 0, self._units(st.strength_ma), units)
            return f"{st.label} spinning at {st.speed_dps:+.1f} deg/s."

    def set_force(self, st: JointState, ma: float) -> str:
        with self.lock:
            cap = min(MAX_FORCE_MA, st.prot_ma)
            ma = max(-cap, min(cap, ma))
            units = int(ma / MA_PER_UNIT)               # truncate: never above the cap
            st.force_ma = units * MA_PER_UNIT
            if st.mode != MODE_CURRENT or not st.torque:
                return f"Force set to {st.force_ma:+.0f} mA. Press Hold to power the motor."
            self.bus.w2(st.id, ADDR_GOAL_CURRENT, enc_sm(CURRENT_SIGN * st.joint.sign * units))
            return f"{st.label} pushing with {st.force_ma:+.0f} mA."

    def set_move_speed(self, st: JointState, dps: float) -> None:
        with self.lock:
            st.move_dps = max(speed_units_to_dps(1), min(MAX_SPEED_DPS * 2, dps))
            if st.torque and st.mode == MODE_POSITION:
                self.go_to(st, st.goal_deg)

    def set_strength(self, st: JointState, ma: float) -> None:
        with self.lock:
            st.strength_ma = max(MA_PER_UNIT * 10, min(st.prot_ma, ma))
            if st.torque and st.mode == MODE_POSITION:
                self.go_to(st, st.goal_deg)
            elif st.torque and st.mode == MODE_SPEED:
                self.set_speed(st, st.speed_dps)

    # ---- centring ----
    def move_to_center(self, st: JointState, dps: float = 20.0) -> str:
        """Drive the servo slowly to its middle position (0 deg = upright)."""
        with self.lock:
            if st.mode != MODE_POSITION:
                self.set_mode(st, MODE_POSITION)
            st.move_dps = dps
            st.goal_deg = 0.0
            self.bus.move_block(st.id, ACC, CENTER, self._units(st.strength_ma), self._move_units(st))
            st.torque = self.bus.w1(st.id, ADDR_TORQUE, 1)
            return f"{st.label} moving to its centre (0 deg) at {dps:.0f} deg/s."

    def center_here(self, st: JointState, target_deg: float = 0.0) -> tuple[bool, str]:
        """Make the present position the servo's new centre, saved in the servo. With target_deg, make
        the present position read that angle instead (the gripper's closed end, for example).

        The HLS map has no 'set middle' command (the STS 'write 128 to torque enable' trick is not
        documented for HLS), so this writes the position offset (address 31). Neither the sign bit
        (bit 15 per the HLS table, bit 11 on STS servos) nor which way the offset is applied has been
        confirmed on the HD1910M, so each candidate is written and checked against the servo's own
        reading; the original offset is put back if none works.
        """
        with self.lock, self.bus.lock:
            sid = st.id
            was_holding = st.torque
            self.bus.w1(sid, ADDR_TORQUE, 0)
            st.torque = False
            orig = self.bus.r2(sid, ADDR_OFFSET)
            if orig is None:
                return False, f"{st.label} does not answer."
            self.bus.w1(sid, ADDR_LOCK, 0)
            try:
                self.bus.w2(sid, ADDR_OFFSET, 0)
                time.sleep(0.05)
                fb = self.bus.feedback(sid)
                if fb is None:
                    self.bus.w2(sid, ADDR_OFFSET, orig)
                    return False, f"{st.label} stopped answering; offset left unchanged."
                sg = st.joint.sign
                goal = CENTER + deg_to_steps(sg * target_deg)
                d = (fb.pos - goal + STEPS_PER_REV // 2) % STEPS_PER_REV - STEPS_PER_REV // 2  # -2048..2047
                found = None
                if abs(d) <= 1:
                    found = (0, "none needed")
                else:
                    cands = []
                    for v, bit in ((d, 15), (-d, 15), (d, 11), (-d, 11)):
                        raw = enc_sm(v, bit)
                        if raw not in [c[0] for c in cands]:
                            cands.append((raw, f"sign bit {bit}"))
                    for raw, how in cands:
                        self.bus.w2(sid, ADDR_OFFSET, raw)
                        time.sleep(0.05)
                        fb = self.bus.feedback(sid)
                        if fb and abs(sg * deg_from_pos(fb.pos) - target_deg) <= 3 * DEG_PER_STEP:
                            found = (raw, how)
                            break
                if found is None:
                    self.bus.w2(sid, ADDR_OFFSET, orig)
                    return False, (f"{st.label}: the servo did not accept a new centre; its old setting "
                                   f"was put back. Please report this.")
            finally:
                self.bus.w1(sid, ADDR_LOCK, 1)
            st.fb = self.bus.feedback(sid) or st.fb
            st.goal_deg = target_deg
            if was_holding:
                self.hold(st, True)
            now = "the centre (0 deg)" if target_deg == 0 else f"{target_deg:+.1f} deg"
            return True, (f"{st.label}: this position is now {now}. "
                          f"Moved the zero by {steps_to_deg(d):+.1f} deg ({found[1]}).")

    def center_all_here(self) -> tuple[bool, str]:
        """Calibrate in the dock: the base, shoulder and elbow rest in the calibration dock, and each servo
        is told the angle it is at there (self.dock_pose: DOCK_POSE, or the arm profile's).

        All three must answer, or nothing is saved. Free move and a replay end and the three motors switch
        off (the dock holds the arm; a motor holding would push against it). The joints are saved one by
        one with center_here, stopping at the first that fails, then read back: each must read its angle.
        The gripper is not changed: it is set from its two ends.
        """
        pose = self.dock_pose
        with self.lock:
            sts = [self.state(k) for k in DOCK_JOINTS]
            missing = [s.label for s in sts if not s.online]
            if missing:
                return False, f"Nothing saved: {', '.join(missing)} not connected."
            self.free = self.play = self.grip = self.jog = None
            for s in sts:
                self.bus.w1(s.id, ADDR_TORQUE, 0)
                s.torque = False
            done = []
            for s in sts:
                ok, msg = self.center_here(s, pose[s.joint.key])
                if not ok:
                    saved = f" Saved before it: {', '.join(done)}." if done else " Nothing was saved."
                    return False, msg + saved + " The joints after it were not changed."
                done.append(s.label)
            bad = []
            for s in sts:
                fb = self.bus.feedback(s.id)
                if fb is None or abs(s.joint.sign * deg_from_pos(fb.pos) - pose[s.joint.key]) > 3 * DEG_PER_STEP:
                    bad.append(s.label)
                else:
                    s.fb = fb
            if bad:
                return False, (f"Saved, but {', '.join(bad)} do not read the right angle now. Check that "
                               "the arm rests in the dock and didn't move, then calibrate again.")
            pose_txt = ", ".join(f"{s.joint.name.lower()} {pose[s.joint.key]:+.0f}°" for s in sts)
            return True, (f"Calibrated in the dock ({pose_txt}), saved in the servos. Their motors are off. "
                          "To check: lift the arm out of the dock, then press Stand the arm straight up. "
                          "The gripper was not changed.")

    def gripper_closed_here(self) -> tuple[bool, str]:
        """Gripper calibration, step 1: the gripper is closed tight (by hand, motor off). This position
        becomes GRIPPER_CLOSED_DEG, as in the simulator, and the servo's highest allowed angle."""
        st = self.state("J4")
        if not st.online:
            return False, f"{st.label} is not connected."
        with self.lock:
            self.play = self.grip = self.squeezing = self.jog = None
            self.bus.w1(st.id, ADDR_TORQUE, 0)
            st.torque = False
            ok, msg = self.center_here(st, GRIPPER_CLOSED_DEG)
            if not ok:
                return False, msg
            # the open side has no limit until Save open: an old one could fence the servo in the wrong place
            ok, msg = self.write_settings(st.id, {"min_angle": -180.0, "max_angle": GRIPPER_CLOSED_DEG})
            if not ok:
                return False, f"Gripper: closed is set, but saving it as the highest angle failed: {msg}"
            st.range = self._servo_range(st)
        return True, (f"Gripper: closed is saved (it reads {GRIPPER_CLOSED_DEG:+.1f} deg, as in the simulator). "
                      "Now open it fully by hand and press Save open.")

    def gripper_open_here(self) -> tuple[bool, str]:
        """Gripper calibration, step 2: the gripper is fully open (by hand, motor off). Saves the
        servo's lowest allowed angle GRIPPER_OPEN_MARGIN_DEG short of here, and reports the travel."""
        st = self.state("J4")
        if not st.online:
            return False, f"{st.label} is not connected."
        with self.lock:
            self.play = self.grip = self.squeezing = self.jog = None
            self.bus.w1(st.id, ADDR_TORQUE, 0)
            st.torque = False
            fb = self.bus.feedback(st.id)
            if fb is None:
                return False, f"{st.label} does not answer."
            st.fb = fb
            a = st.angle
            travel = GRIPPER_CLOSED_DEG - a
            if travel < GRIPPER_TRAVEL_DEG / 2:
                return False, (f"Gripper: it reads {a:+.1f} deg, only {travel:.0f} deg from closed. Open it fully "
                               "and press Save open again. (Save closed first, with the gripper closed tight.)")
            lo = round(a + GRIPPER_OPEN_MARGIN_DEG, 1)
            ok, msg = self.write_settings(st.id, {"min_angle": lo})
            if not ok:
                return False, f"Gripper: saving the open setting failed: {msg}"
            st.range = self._servo_range(st)
        note = ""
        if abs(travel - GRIPPER_TRAVEL_DEG) > 10:
            note = (f" That is {travel - GRIPPER_TRAVEL_DEG:+.0f} deg off the simulator's {GRIPPER_TRAVEL_DEG:.0f} deg: "
                    "check that it was closed tight and is fully open.")
        return True, (f"Gripper: open is saved at {lo:+.1f} deg ({GRIPPER_OPEN_MARGIN_DEG:.0f} deg short of fully "
                      f"open, {a:+.1f} deg). It travels {travel:.0f} deg from closed to open.{note}")

    # ---- IDs ----
    def change_id(self, old: int, new: int) -> tuple[bool, str]:
        with self.lock:
            if not 1 <= new <= MAX_ID:
                return False, f"ID must be between 1 and {MAX_ID}."
            if new == old:
                return False, f"The servo already has ID {new}."
            if self.bus.ping(new):
                return False, f"Another servo already uses ID {new}. Give that one a different ID first."
            if not self.bus.ping(old):
                return False, f"No servo answers on ID {old}."
            self.bus.w1(old, ADDR_TORQUE, 0)
            self.bus.w1(old, ADDR_LOCK, 0)
            self.bus.w1(old, ADDR_ID, new)
            time.sleep(0.05)
            self.bus.w1(new, ADDR_LOCK, 1)
            ok = self.bus.ping(new) and not self.bus.ping(old)
            for st in self.states:     # a joint servo may have moved to or from this ID
                if st.id in (old, new) or st.joint.id in (old, new):
                    st.id = st.joint.id
                    st.orig_mode = None
                    self._attach(st)
            if ok:
                return True, f"Done: the servo that was ID {old} is now ID {new} (saved in the servo)."
            return False, f"ID change {old} -> {new} could not be confirmed. Scan the bus again."

    # ---- limits ----
    def set_limits(self, st: JointState, lo: float, hi: float) -> tuple[bool, str]:
        """Narrow a joint's range (short cables, or the user's choice): saved as the servo's own angle
        limits, which the console keeps to as well. A side at or beyond the model's safe range is saved as
        no limit. Refused if the joint is outside the new range now (a holding motor would jump to it).
        Not for the gripper: its ends come from Save closed / Save open."""
        j = st.joint
        if j.key == "J4":
            return False, "The gripper's ends are set on the Centre tab: Save closed, then Save open."
        if not st.online:
            return False, f"{st.label} is not connected."
        lo, hi = round(max(lo, j.min_deg), 1), round(min(hi, j.max_deg), 1)
        if lo >= hi:
            return False, f"{st.label}: the lowest angle must be below the highest."
        a = st.angle
        if a is not None and not lo - 0.5 <= a <= hi + 0.5:
            return False, (f"{st.label} is at {a:+.1f} deg, outside {lo:+.1f}..{hi:+.1f} deg. Move it inside "
                           "the new range first.")
        ok, msg = self.write_settings(st.id, {"min_angle": -180.0 if lo <= j.min_deg else lo,
                                              "max_angle": 180.0 if hi >= j.max_deg else hi})
        if not ok:
            return False, msg
        if st.range is None:
            return True, f"{st.label}: no limits, the full safe range {j.min_deg:+.0f}..{j.max_deg:+.0f} deg. Saved in the servo."
        return True, f"{st.label}: allowed range now {st.min_deg:+.1f}..{st.max_deg:+.1f} deg. Saved in the servo."

    # ---- the arm profile ----
    def apply_profile(self, p: dict) -> tuple[bool, str]:
        """Use a profile (see check_profile): the joints' directions and the dock's angles. Nothing is written
        to the servos. A joint whose direction changes is switched off first, and free move ends."""
        clean, why = check_profile(p)
        if clean is None:
            return False, why
        changes = profile_changes(self.profile, clean)
        with self.lock:
            for st in self.states:
                sign = clean["joints"][st.joint.key]["sign"]
                if sign != st.joint.sign:
                    self.free = self.play = self.grip = self.jog = None
                    if st.online:
                        self.bus.w1(st.id, ADDR_TORQUE, 0)
                    st.torque = False
                    st.speed_dps = st.force_ma = 0.0
                    st.joint = replace(st.joint, sign=sign)
                    if st.online:
                        st.range = self._servo_range(st)
                    if st.angle is not None:
                        st.goal_deg = round(st.angle, 1)
            self.dock_pose = dict(clean["dock_pose"])
            self.profile = {k: v for k, v in clean.items() if k != "servos"}
        if not changes:
            return True, "Profile in use: nothing changed."
        return True, "Profile in use. Changed: " + "; ".join(changes) + "."

    def export_profile(self) -> dict:
        """The profile in use, with a copy of each connected servo's calibration: its centre (the raw
        position offset) and every setting, as read now."""
        out = dict(self.profile)
        out["saved"] = time.strftime("%Y-%m-%d %H:%M:%S")
        servos = {}
        for st in self.states:
            if not st.online:
                continue
            with self.lock:
                off = self.bus.r2(st.id, ADDR_OFFSET)
            sets = self.read_settings(st.id)
            if off is not None and sets is not None:
                servos[st.joint.key] = {"id": st.id, "offset": off, "settings": sets}
        out["servos"] = servos
        return out

    def servo_changes(self, p: dict, centres: bool = False) -> list[str]:
        """What restore_servos would change on the connected servos, in plain words."""
        out = []
        for key, saved in (p.get("servos") or {}).items():
            st = next((s for s in self.states if s.joint.key == key), None)
            if st is None or not st.online:
                continue
            now = self.read_settings(st.id) or {}
            for k, v in (saved.get("settings") or {}).items():
                if k in SETTINGS_BY_KEY and now.get(k) is not None and abs(now[k] - v) > 1e-6:
                    out.append(f"{st.joint.name}: {SETTINGS_BY_KEY[k].label} {now[k]:g} -> {v:g}")
            if centres and saved.get("offset") is not None:
                with self.lock:
                    off = self.bus.r2(st.id, ADDR_OFFSET)
                if off is not None and off != saved["offset"]:
                    out.append(f"{st.joint.name}: centre")
        return out

    def restore_servos(self, p: dict, centres: bool = False) -> tuple[bool, str]:
        """Write a profile file's copy of the servos' calibration back into the connected servos: every
        setting, and with centres=True also each centre (only right for the very same servos). The joints
        written to are switched off first. Each value is read back."""
        done, bad = [], []
        for key, saved in (p.get("servos") or {}).items():
            st = next((s for s in self.states if s.joint.key == key), None)
            if st is None or not st.online:
                continue
            now = self.read_settings(st.id) or {}
            sets = {k: v for k, v in (saved.get("settings") or {}).items()
                    if k in SETTINGS_BY_KEY and now.get(k) is not None and abs(now[k] - v) > 1e-6}
            off = saved.get("offset") if centres else None
            if off is not None:
                with self.lock:
                    if self.bus.r2(st.id, ADDR_OFFSET) == off:
                        off = None
            if not sets and off is None:
                continue
            with self.lock:
                self.free = self.play = self.grip = self.jog = None
                self.bus.w1(st.id, ADDR_TORQUE, 0)
                st.torque = False
            ok = True
            if sets:
                ok, _ = self.write_settings(st.id, sets)
                back = self.read_settings(st.id) or {}
                ok = ok and all(abs(back.get(k, 1e9) - v) < 0.2 for k, v in sets.items())
            if off is not None:
                with self.lock, self.bus.lock:
                    self.bus.w1(st.id, ADDR_LOCK, 0)
                    try:
                        self.bus.w2(st.id, ADDR_OFFSET, off)
                    finally:
                        self.bus.w1(st.id, ADDR_LOCK, 1)
                    ok = ok and self.bus.r2(st.id, ADDR_OFFSET) == off
                    st.fb = self.bus.feedback(st.id) or st.fb
            with self.lock:
                st.range = self._servo_range(st)
            (done if ok else bad).append(st.joint.name)
        if bad:
            return False, f"Could not put back everything in: {', '.join(bad)}. Check the cables and try again."
        if not done:
            return True, "The servos already hold the values in the file: nothing to write."
        return True, f"Put back into the servos: {', '.join(done)}. Their motors are off."

    # ---- teach and replay ----
    def pose_now(self) -> tuple[dict | None, str]:
        """The present pose, to add as a waypoint -> ({J1..J4: deg}, "") or (None, why not). Every joint must
        be connected and inside its range (st.min_deg..max_deg); within TEACH_EDGE_DEG past an end counts as
        the end. Works with the motors off and with free move on."""
        missing = [st.label for st in self.states if not st.online or st.fb is None]
        if missing:
            return None, f"Not added: {', '.join(missing)} not connected."
        out = {}
        for st in self.states:
            a, lo, hi = st.angle, st.min_deg, st.max_deg
            if not lo - TEACH_EDGE_DEG <= a <= hi + TEACH_EDGE_DEG:
                return None, (f"Not added: the {st.joint.name.lower()} is at {a:+.1f}°, outside its range "
                              f"{lo:+.1f}..{hi:+.1f}°. Move it inside first, or change its limits on the Move tab.")
            out[st.joint.key] = round(max(lo, min(hi, a)), 1)
        return out, ""

    @property
    def play_on(self) -> bool:
        return self.play is not None

    @property
    def play_index(self) -> int | None:
        """The waypoint the replay is going to or at (index), or None."""
        p = self.play
        return p["i"] if p and p["kind"] == "play" else None

    def play_status(self) -> str:
        """What the replay is doing, in plain words."""
        p = self.play
        if p is None:
            return "Not playing."
        if p["kind"] == "goto":
            return "Going slowly to the waypoint's pose."
        n, i = len(p["wps"]), p["i"] + 1
        lap = f" (round {p['lap']})" if p["loop"] else ""
        if p["phase"] == "approach":
            return f"Going slowly to waypoint 1 of {n}, to start from there."
        if p["phase"] == "move":
            return f"Moving to waypoint {i} of {n}{lap}."
        if p["phase"] == "grip":
            what = {"open": "Opening the gripper", "close": "Closing the gripper", "grab": "Grabbing",
                    "to": f"Moving the gripper to {p['grip_to']:+.0f}°"}[p["grip"]]
            return f"{what} at waypoint {i}{lap}."
        left = p["wps"][p["i"]]["pause_s"] - (time.monotonic() - p["t"])
        return f"Pausing at waypoint {i} ({max(0.0, left):.1f} s left){lap}."

    def start_play(self, waypoints: list, speed_dps: float = TEACH_DEFAULT_DPS, loop: bool = False) -> tuple[bool, str]:
        """Play a taught sequence: free move ends, every motor switches on holding where it is, the arm goes
        slowly to waypoint 1, then from waypoint to waypoint at up to speed_dps. Refused if a joint is missing
        or a waypoint is outside a joint's range. Pressed again while playing: starts again from waypoint 1."""
        return self._start_play([dict(w, deg=dict(w["deg"])) for w in waypoints], speed_dps, loop, "play")

    def go_to_pose(self, deg: dict) -> tuple[bool, str]:
        """Go to one pose (a waypoint's), slowly, the gripper included; then hold there."""
        return self._start_play([new_waypoint(deg)], TEACH_APPROACH_DPS, False, "goto")

    def set_play_speed(self, dps: float) -> None:
        """New top speed for the replay, from its next move."""
        if self.play is not None:
            self.play["speed"] = max(TEACH_MIN_DPS, min(TEACH_MAX_DPS, dps))

    def stop_play(self) -> tuple[bool, str]:
        """End the replay: every joint holds where it is."""
        with self.lock:
            if self.play is None:
                return True, "Nothing is playing."
            self.play = None
            return True, self._hold_all("Replay stopped: the joints hold where they are.")

    def _start_play(self, wps: list, speed: float, loop: bool, kind: str) -> tuple[bool, str]:
        if not wps:
            return False, "Add at least one waypoint first."
        with self.lock:
            missing = [st.label for st in self.states if not st.online or st.fb is None]
            if missing:
                return False, f"Not started: {', '.join(missing)} not connected. Replay needs all four joints."
            probs = waypoint_problems(wps, self._ranges())
            if probs:
                more = f" ({len(probs) - 1} more like it.)" if len(probs) > 1 else ""
                return False, f"Not started. {probs[0]}{more}"
            self.play = self.grip = self.jog = None      # a squeeze being taught or gamepad control ends
            if self.free is not None:                    # free move ends first; the shoulder and elbow hold
                self.free = None
                self._hold_free_joints("")
            for st in self.states:
                if st.mode != MODE_POSITION:
                    self.set_mode(st, MODE_POSITION)     # motor off first, as for every mode change
                msg = self.hold(st, True)                # holds where it is: no jump
                if not st.torque:
                    return False, f"Not started: {msg}"
            speed = max(TEACH_MIN_DPS, min(TEACH_MAX_DPS, speed))
            p = {"kind": kind, "wps": wps, "speed": speed, "loop": loop, "lap": 1, "i": 0, "phase": "approach",
                 "grips": kind == "play" and any(w["gripper"] for w in wps), "t": time.monotonic(), "grip": None}
            p["seg"] = self._segment(p, min(speed, TEACH_APPROACH_DPS))
            self.play = p
        if kind == "goto":
            return True, "Going slowly to the waypoint's pose."
        n = len(wps)
        how = "in a loop until you press Stop" if loop else "once"
        return True, (f"Going slowly to waypoint 1 first. Then it plays {n} waypoint{'s' if n > 1 else ''} {how}, "
                      f"at up to {speed:.0f}°/s.")

    def _segment(self, p: dict, dps: float) -> dict:
        """A move from where the joints are now to waypoint p["i"]. With gripper actions in the sequence the
        gripper is left out: it moves only where a waypoint opens or closes it."""
        target = p["wps"][p["i"]]["deg"]
        keys = [st.joint.key for st in self.states if not (p["grips"] and st.joint.key == "J4")]
        a = {k: self.state(k).angle for k in keys}
        b = {k: target[k] for k in keys}
        moving = [k for k in keys if abs(b[k] - a[k]) >= 0.05]
        return {"t0": time.monotonic(), "T": move_time(a, b, dps), "a": a, "b": b, "keys": moving, "sent": {}}

    def _send_segment(self, seg: dict, el: float) -> None:
        """Each moving joint's next point on the curve: a little ahead (TEACH_LEAD_S), at the curve's speed."""
        T = seg["T"]
        for k in seg["keys"]:
            st = self.state(k)
            d = seg["b"][k] - seg["a"][k]
            s, _ = smooth_step((el + TEACH_LEAD_S) / T)
            _, rate = smooth_step(el / T)
            q = seg["a"][k] + d * s
            speed = max(2, dps_to_speed_units(abs(d) * rate / T) + 1)   # at least ~9 deg/s: a joint that lags catches up
            pos = st.pos_for(q)
            if seg["sent"].get(k) != (pos, speed):
                self.bus.move_block(st.id, ACC, pos, self._units(st.strength_ma), speed)
                seg["sent"][k] = (pos, speed)
                st.goal_deg = round(q, 1)

    def _hold_all(self, msg: str) -> str:
        """Every joint whose motor is on holds where it is; a gripper squeezing something keeps squeezing
        (holding where it is would let go of it)."""
        for st in self.states:
            if st.online and st.torque and st.mode == MODE_POSITION:
                if st.joint.key == "J4" and self.squeezing is not None:
                    continue
                self.hold(st, True)
        return msg

    # ---- squeezing: teach how hard a grab holds the object ----
    def _send_squeeze(self, ma: float) -> float:
        """Squeeze with at most ma: the gripper closes slowly with a small current until it touches the object
        (_squeeze_step), then presses with ma, at most grip_past_deg(ma) past the touch. Called again with a
        new ma: the same squeeze, stronger or weaker. -> the current used (inside the grab range and the
        servo's protection)."""
        st = self.state("J4")
        ma = min(clamp_grab(ma), st.prot_ma)
        if self.squeezing is None or self.sq is None:
            self.sq = {"t": time.monotonic(), "touch": None, "base": None, "goal": round(st.max_deg, 1),
                       "closing": False, "sure": False}
        self.squeezing = ma
        if self.sq["touch"] is not None:
            self._press(ma)
            return ma
        st.goal_deg = self.sq["goal"] = round(st.max_deg, 1)
        self.bus.move_block(st.id, ACC, st.pos_for(st.max_deg), self._units(self.touch_ma(ma)),
                            dps_to_speed_units(GRIP_TOUCH_DPS))
        return ma

    def touch_ma(self, ma: float) -> float:
        """The current a squeeze closes to the touch with: the gripper's measured closing current (Centre tab),
        or else a small one, at most the grab's."""
        close = self.profile.get("gripper_close_ma")
        return min(close, self.state("J4").prot_ma) if close else min(ma, GRIP_TOUCH_MA)

    # ---- measuring the gripper's closing ----
    def measure_grip_close(self) -> tuple[bool, str]:
        """With the gripper empty: it opens, then closes slowly with each of GRIP_MEASURE_LEVELS_MA in turn until
        it closes smoothly GRIP_MEASURE_TRIES times; that current goes into the profile (gripper_close_ma).
        Runs inside poll() (_gmeas_step); ends with the gripper open, holding. Nothing is written to the servo."""
        st = self.state("J4")
        if not st.online or st.fb is None:
            return False, f"{st.label} is not connected."
        if self.play is not None or self.jog is not None or self.free is not None:
            return False, "Stop the replay, the gamepad or free move first."
        with self.lock:
            self.grip = self.squeezing = self.sq = None
            if st.mode != MODE_POSITION:
                self.set_mode(st, MODE_POSITION)       # motor off first, as for every mode change
            if not st.torque:
                msg = self.hold(st, True)
                if not st.torque:
                    return False, msg
            self.gmeas = {"level": 0, "try": 0, "currents": [], "stops": self.stops}
            self._gm_move("open")
        return True, ("Measuring the gripper: it opens, then closes slowly, a little harder each time, until it "
                      "closes smoothly. About a minute.")

    @property
    def gmeas_on(self) -> bool:
        return self.gmeas is not None

    def _gm_move(self, phase: str) -> None:
        st, gm = self.state("J4"), self.gmeas
        if phase == "open":
            target, ma, dps = st.min_deg + GRIP_MEASURE_END_DEG, GRIP_MEASURE_OPEN_MA, TEACH_GRIP_DPS
        else:
            target, ma, dps = st.max_deg - GRIP_MEASURE_END_DEG, GRIP_MEASURE_LEVELS_MA[gm["level"]], GRIP_TOUCH_DPS
        now = time.monotonic()
        st.goal_deg = gm["goal"] = round(target, 1)
        gm.update(phase=phase, start=st.angle, best=st.angle, moved_t=now, slow=0, cur=[])
        self.bus.move_block(st.id, ACC, st.pos_for(target), self._units(min(ma, st.prot_ma)), dps_to_speed_units(dps))

    def _gm_end(self) -> None:
        """The measurement is over: the gripper opens and holds there."""
        st = self.state("J4")
        self.gmeas = None
        st.goal_deg = round(st.min_deg + GRIP_MEASURE_END_DEG, 1)
        self.bus.move_block(st.id, ACC, st.pos_for(st.goal_deg), self._units(st.strength_ma),
                            dps_to_speed_units(TEACH_GRIP_DPS))

    def _gmeas_step(self) -> list[str]:
        """Measuring the gripper's closing, after every reading."""
        st, gm = self.state("J4"), self.gmeas
        if self.stops != gm["stops"]:
            self.gmeas = None
            return []
        if not (st.online and st.torque and st.mode == MODE_POSITION) or st.angle is None:
            self.gmeas = None
            return ["Measuring the gripper stopped: its motor is off or its contact was lost."]
        if st.goal_deg != gm["goal"]:
            self.gmeas = None
            return ["Measuring the gripper stopped: the gripper was moved from elsewhere."]
        now, a = time.monotonic(), st.angle
        if abs(a - gm["best"]) > 1.0:
            gm["best"], gm["moved_t"] = a, now
        arrived = abs(a - gm["goal"]) < 2.0
        stalled = now - gm["moved_t"] > GRIP_MEASURE_STALL_S
        if gm["phase"] == "open":
            if arrived or stalled:         # stalled: its open end comes before the model's (not saved yet)
                self._gm_move("close")
            return []
        if gm["start"] + GRIP_MEASURE_EDGE_DEG <= a <= gm["goal"] - GRIP_MEASURE_EDGE_DEG:
            gm["cur"].append(abs(st.fb.current))
            if (st.speed_dps_now or 0.0) < 0.5 * GRIP_TOUCH_DPS:
                gm["slow"] += 1
        if not (arrived or stalled):
            return []
        ma = GRIP_MEASURE_LEVELS_MA[gm["level"]]
        reached = arrived or a >= gm["goal"] - GRIP_MEASURE_EDGE_DEG   # fingers that meet a little early: closed
        if reached and gm["slow"] == 0:
            gm["try"] += 1
            gm["currents"] += gm["cur"]
            if gm["try"] < GRIP_MEASURE_TRIES:
                self._gm_move("open")
                return [f"Gripper: closes smoothly with {ma:.0f} mA ({gm['try']} of {GRIP_MEASURE_TRIES})."]
            cur = sorted(gm["currents"]) or [0.0]
            self.profile = dict(self.profile, gripper_close_ma=ma)
            self.profile_changed = True
            self._gm_end()
            return [f"Gripper measured: it closes smoothly with {ma:.0f} mA (sliding takes about "
                    f"{cur[len(cur) // 2]:.0f} mA). A grab now closes with {ma:.0f} mA to find the object."]
        what = "drags" if reached else "gets stuck"
        gm.update(level=gm["level"] + 1, currents=[])
        gm["try"] = 0
        if gm["level"] >= len(GRIP_MEASURE_LEVELS_MA):
            self._gm_end()
            return [f"Gripper: it still {what} with {ma:.0f} mA, the most this tries. Its rails are too stiff: look "
                    "for rough spots, sand or grease them, and measure again. Nothing was changed."]
        self._gm_move("open")
        return [f"Gripper: it {what} with {ma:.0f} mA. Trying {GRIP_MEASURE_LEVELS_MA[gm['level']]:.0f} mA."]

    def _press(self, ma: float) -> None:
        """Touched: squeeze with ma, to at most grip_past_deg(ma) past the touch."""
        st = self.state("J4")
        goal = min(st.max_deg, self.sq["touch"] + grip_past_deg(ma))
        st.goal_deg = self.sq["goal"] = round(goal, 1)
        self.sq["press_t"] = time.monotonic()
        self.bus.move_block(st.id, ACC, st.pos_for(goal), self._units(ma), dps_to_speed_units(GRIP_TOUCH_DPS))

    def _squeeze_step(self) -> list[str]:
        """A squeeze closing to find the object, after every reading: touched when the current rises above
        what closing freely takes (GRIP_TOUCH_RISE_MA), or when the gripper stops short of its closed end.
        Then checked: a press that reaches its goal without pushing on anything touched nothing (the gripper
        only caught for a moment): it closes on from there to find the object."""
        st, sq = self.state("J4"), self.sq
        if self.squeezing is None or not (st.online and st.torque and st.mode == MODE_POSITION) \
                or st.goal_deg != sq["goal"]:
            self.sq = None                         # it ended, or the gripper was moved from elsewhere
            return []
        cur, v = abs(st.fb.current) if st.fb else 0.0, abs(st.speed_dps_now or 0.0)
        if sq["touch"] is not None:
            if sq["sure"] or time.monotonic() - sq["press_t"] < 0.4 or v >= 1.0:
                return []
            pushing = cur >= (sq["base"] or 0.0) + GRIP_TOUCH_RISE_MA
            if abs(st.angle - sq["goal"]) <= GRIP_GOAL_TOL_DEG and not pushing \
                    and st.max_deg - st.angle > TEACH_HELD_DEG:
                sq.update(t=time.monotonic(), touch=None, hits=0, closing=False)   # nothing there: close on
                self._send_squeeze(self.squeezing)
            else:
                sq["sure"] = True
            return []
        el = time.monotonic() - sq["t"]
        if el < 0.3 or st.max_deg - st.angle <= TEACH_HELD_DEG:
            return []                              # starting, or closed: nothing (thick enough) in it
        closing = (st.speed_dps_now or 0.0) * (1 if st.max_deg >= st.min_deg else -1)   # deg/s towards closed
        if closing >= 0.5 * GRIP_TOUCH_DPS:
            sq["closing"] = True                   # seen closing: a stop from now on is a touch, not the turn round
        slowed = v < 0.5 * GRIP_TOUCH_DPS
        rise = sq["base"] is not None and cur >= sq["base"] + GRIP_TOUCH_RISE_MA and slowed
        if rise or (v < 1.0 and el > 0.5 and (sq["closing"] or el > GRIP_STILL_S)):
            sq["hits"] = sq.get("hits", 0) + 1         # two readings in a row: one slow reading is not a touch
            if sq["hits"] >= 2:
                sq["touch"] = st.angle
                self._press(self.squeezing)
            return []
        sq["hits"] = 0
        if closing >= 0.5 * GRIP_TOUCH_DPS:            # closing freely: what that takes
            sq["base"] = cur if sq["base"] is None else 0.8 * sq["base"] + 0.2 * cur
        return []

    def squeeze_touched(self) -> bool:
        """The squeeze has found the object (or it is not closing to find it)."""
        return self.sq is None or (self.sq["touch"] is not None and self.sq["sure"])

    def squeeze(self, ma: float) -> tuple[bool, str]:
        """Teach a grab: with the object in the gripper, close on it and keep squeezing with ma. The motor
        switches on holding where it is first. set_squeeze changes how hard, live; release_grip opens."""
        st = self.state("J4")
        if not st.online or st.fb is None:
            return False, f"{st.label} is not connected."
        if self.play is not None:
            return False, "Stop the replay first."
        with self.lock:
            if st.mode != MODE_POSITION:
                self.set_mode(st, MODE_POSITION)       # motor off first, as for every mode change
            if not st.torque:
                msg = self.hold(st, True)
                if not st.torque:
                    return False, msg
            if self.jog is not None:
                self.jog["target"].pop("J4", None)     # the squeeze moves the gripper now, not the gamepad
            ma = self._send_squeeze(ma)
            self.grip = {"t": time.monotonic(), "said": None}
        tip = "" if self.profile.get("gripper_close_ma") else (
            " Tip: measure the gripper's closing on tab 2 · Centre, so a stiff spot isn't taken for an object.")
        return True, (f"Squeezing: the gripper closes gently until it touches the object, then squeezes with up to "
                      f"{ma:.0f} mA, only a little further." + tip)

    def set_squeeze(self, ma: float) -> None:
        """A new squeeze strength while teaching a grab, at once."""
        with self.lock:
            if self.grip is not None:
                self._send_squeeze(ma)

    def release_grip(self) -> tuple[bool, str]:
        """Let go: the gripper opens to its open end."""
        st = self.state("J4")
        with self.lock:
            self.grip = self.squeezing = None
            if self.jog is not None:
                self.jog["target"].pop("J4", None)
            if not (st.online and st.torque and st.mode == MODE_POSITION):
                return False, "The gripper's motor is off: open it by hand."
            st.goal_deg = round(st.min_deg, 1)
            self.bus.move_block(st.id, ACC, st.pos_for(st.min_deg), self._units(st.strength_ma),
                                dps_to_speed_units(TEACH_GRIP_DPS))
        return True, "Opening the gripper."

    @property
    def squeeze_on(self) -> bool:
        return self.grip is not None

    @property
    def grip_held(self) -> str | None:
        """While teaching or doing a squeeze: "held" (it holds something), "empty" (closed on nothing), or None."""
        return self.grip["said"] if self.grip else None

    def grip_status(self) -> str:
        """While teaching a grab: what the gripper is doing, in plain words."""
        if self.grip is None:
            return ""
        st, said = self.state("J4"), self.grip["said"]
        if said is None:
            return "Closing…"
        f = st.fb
        now = f" Using {abs(f.current):.0f} of {self.squeezing:.0f} mA now." if f and self.squeezing else ""
        if said == "held":
            return f"Holding something at {st.angle:+.0f}°.{now}"
        return "Closed all the way: nothing between the fingers."

    # ---- gamepad control ----
    @property
    def jog_on(self) -> bool:
        return self.jog is not None

    def start_jog(self, who: str = "Gamepad control") -> tuple[bool, str]:
        """Gamepad control: free move and a replay end, every motor switches on holding where it is, then
        set_jog_target moves the joints. Needs all four joints. who names the control in the messages (the web
        console's Point tab streams through this too)."""
        with self.lock:
            missing = [st.label for st in self.states if not st.online or st.fb is None]
            if missing:
                return False, f"Not started: {', '.join(missing)} not connected. {who} needs all four joints."
            self.play = self.grip = None
            if self.free is not None:                    # free move ends first; the shoulder and elbow hold
                self.free = None
                self._hold_free_joints("")
            for st in self.states:
                if st.mode != MODE_POSITION:
                    self.set_mode(st, MODE_POSITION)     # motor off first, as for every mode change
                if st.joint.key == "J4" and st.torque and self.squeezing is not None:
                    continue                             # a gripper squeezing something keeps squeezing
                msg = self.hold(st, True)                # holds where it is: no jump
                if not st.torque:
                    return False, f"Not started: {msg}"
            self.jog = {"target": {}, "sent": {}, "who": who}
        return True, f"{who} on: every motor holds where it is."

    def set_jog_target(self, deg: dict) -> None:
        """New targets for some joints ({key: angle}, the model's direction), kept inside each joint's range.
        poll() sends them. A target for the gripper ends a squeeze."""
        with self.lock:
            if self.jog is None:
                return
            for k, v in deg.items():
                st = self.state(k)
                self.jog["target"][k] = max(st.min_deg, min(st.max_deg, float(v)))
                if k == "J4":
                    self.grip = self.squeezing = None

    def stop_jog(self, msg: str = "Gamepad control off: the joints hold where they are.") -> tuple[bool, str]:
        """End gamepad control: every joint holds where it is (a squeezing gripper keeps squeezing)."""
        with self.lock:
            if self.jog is None:
                return True, "Nothing to stop: no control is on."
            self.jog = None
            return True, self._hold_all(msg)

    def _jog_step(self) -> list[str]:
        """Gamepad control, after every reading: each joint is sent its target."""
        bad = next((st for st in self.states if not st.online or not st.torque or st.mode != MODE_POSITION), None)
        if bad:
            who = self.jog.get("who", "Gamepad control")
            self.jog = None
            why = "lost contact" if not bad.online else "switched its motor off" if not bad.torque else "changed mode"
            return [self._hold_all(f"{who} ended: {bad.label} {why}. The joints still on hold where "
                                   "they are.")]
        units = dps_to_speed_units(JOG_DPS)
        for k, deg in self.jog["target"].items():
            st = self.state(k)
            pos = st.pos_for(deg)
            if self.jog["sent"].get(k) != pos:
                self.bus.move_block(st.id, ACC, pos, self._units(st.strength_ma), units)
                self.jog["sent"][k] = pos
                st.goal_deg = round(deg, 1)
        return []

    def _grip_step(self) -> list[str]:
        """Teaching a grab, after every reading: say once when the gripper holds something or closes empty."""
        st, g = self.state("J4"), self.grip
        if not (st.online and st.torque and st.mode == MODE_POSITION):
            self.grip = self.squeezing = None
            return ["The squeeze ended: the gripper's motor is off or its contact was lost."]
        if self.sq is None or st.goal_deg != self.sq["goal"]:    # moved from elsewhere (tab 3, Go here…)
            self.grip = None
            return []
        if not self.squeeze_touched() and st.max_deg - st.angle > TEACH_HELD_DEG:
            return []                                  # still closing to find the object
        if time.monotonic() - g["t"] < 0.5 or abs(st.speed_dps_now or 0.0) >= 1.0:
            if abs(st.speed_dps_now or 0.0) >= 1.0:
                g["said"] = None                        # it moves again (the object slipped or was taken out)
            return []
        now = "held" if st.max_deg - st.angle > TEACH_HELD_DEG else "empty"
        if now == g["said"]:
            return []
        g["said"] = now
        if now == "held":
            return [f"The gripper holds something at {st.angle:+.0f}°, squeezing with up to {self.squeezing:.0f} mA. "
                    "Change the strength until it holds firmly without crushing it."]
        return ["The gripper closed all the way: nothing between the fingers."]

    def _stopped_short(self, key: str, off: float) -> bool:
        """A joint that is `off` degrees from its waypoint stands still there without pushing hard: friction in its
        gears holds it, nothing is in its way."""
        st = self.state(key)
        return (off <= TEACH_SHORT_DEG and abs(st.speed_dps_now or 0.0) < 2.0
                and abs(st.fb.current) < STUCK_SHARE * st.strength_ma)

    def _play_step(self) -> list[str]:
        """One replay update, after every reading (~20 a second)."""
        p = self.play
        bad = next((st for st in self.states if not st.online or not st.torque or st.mode != MODE_POSITION), None)
        if bad:
            self.play = None
            why = "lost contact" if not bad.online else "switched its motor off" if not bad.torque else "changed mode"
            return [self._hold_all(f"Replay ended: {bad.label} {why}. The joints still on hold where they are.")]
        t = time.monotonic()
        if p["phase"] in ("approach", "move"):
            seg = p["seg"]
            el = t - seg["t0"]
            if seg["T"] > 0:
                self._send_segment(seg, el)
            if el < seg["T"]:
                return []
            off = {k: abs(self.state(k).angle - seg["b"][k]) for k in seg["keys"] if k != "J4"}
            worst = max(off, key=off.get, default=None)
            if worst is not None and off[worst] > TEACH_ARRIVE_DEG and not seg.get("short"):
                if el <= seg["T"] + TEACH_LATE_S:
                    return []
                st = self.state(worst)
                name = st.joint.name.lower()
                where = "the pose" if p["kind"] == "goto" else f"waypoint {p['i'] + 1}"
                if not all(self._stopped_short(k, d) for k, d in off.items() if d > TEACH_ARRIVE_DEG):
                    self.play = None
                    return [self._hold_all(
                        f"Replay stopped: the {name} did not reach {where} (it is {off[worst]:.1f}° away, using "
                        f"{abs(st.fb.current):.0f} of the {st.strength_ma:.0f} mA it is allowed). Something may be in "
                        "the way, or its strength limit (tab 3) is too low. The joints hold where they are.")]
                seg["short"] = True                    # close enough: the next reading carries on
                return [f"The {name} stopped {off[worst]:.1f}° short of {where} (friction in its gears). "
                        "Carrying on."] if p["lap"] == 1 else []
            wp = p["wps"][p["i"]]
            if p["kind"] == "play" and wp["gripper"]:
                st, act = self.state("J4"), wp["gripper"]
                to = {"open": st.min_deg, "close": st.max_deg, "grab": st.max_deg,
                      "to": max(st.min_deg, min(st.max_deg, wp["deg"]["J4"]))}[act]
                p.update(phase="grip", grip=act, t=t, grip_to=to)
                if act == "grab":
                    self._send_squeeze(wp.get("grab_ma", TEACH_GRAB_MA))
                else:
                    self.squeezing = None
                    st.goal_deg = to
                    self.bus.move_block(st.id, ACC, st.pos_for(to), self._units(st.strength_ma),
                                        dps_to_speed_units(TEACH_GRIP_DPS))
                return []
            p.update(phase="pause", t=t)
        if p["phase"] == "grip":
            st = self.state("J4")
            el = t - p["t"]
            stuck = el > 0.5 and abs(st.speed_dps_now or 0.0) < 1.0     # closed on something
            if p["grip"] == "grab" and not self.squeeze_touched():
                stuck = False                                            # still closing to find the object
            if abs(st.angle - p["grip_to"]) > TEACH_ARRIVE_DEG and not stuck and el < TEACH_GRIP_TIMEOUT_S:
                return []
            p.update(phase="pause", t=t)
            if p["grip"] == "grab":
                n = p["i"] + 1
                if p["grip_to"] - st.angle > TEACH_HELD_DEG:
                    if p["lap"] == 1:
                        return [f"Waypoint {n}: the gripper holds something, at {st.angle:+.0f}°."]
                else:
                    return [f"Waypoint {n}: the gripper closed without holding anything."]
                return []
        if p["phase"] == "pause":
            if t - p["t"] < p["wps"][p["i"]]["pause_s"]:
                return []
            if p["kind"] == "goto":
                self.play = None
                return ["Arrived: the arm holds at the waypoint's pose."]
            if p["i"] + 1 >= len(p["wps"]):
                if not p["loop"]:
                    self.play = None
                    return [f"Replay finished: the arm holds at waypoint {len(p['wps'])}."]
                p["lap"] += 1
            p["i"] = (p["i"] + 1) % len(p["wps"])
            p.update(phase="move", seg=self._segment(p, p["speed"]))
        return []

    # ---- settings ----
    def read_settings(self, sid: int) -> dict[str, float] | None:
        with self.lock:
            d = self.bus.read(sid, 0, 40)
        if d is None:
            return None
        out = {}
        for s in SETTINGS:
            raw = d[s.addr] if s.size == 1 else u16(d, s.addr)
            out[s.key] = s.to_user(raw)
        if self._sign(sid) < 0:      # a reversed joint: the servo's highest angle is the arm's lowest
            out["min_angle"], out["max_angle"] = -out["max_angle"], -out["min_angle"]
        return out

    def _sign(self, sid: int) -> int:
        return next((st.joint.sign for st in self.states if st.id == sid), 1)

    def write_settings(self, sid: int, values: dict[str, float]) -> tuple[bool, str]:
        names = ", ".join(SETTINGS_BY_KEY[k].label for k in values)
        to_servo = dict(values)
        if self._sign(sid) < 0:
            flip = {"min_angle": "max_angle", "max_angle": "min_angle"}
            to_servo = {flip.get(k, k): (-v if k in flip else v) for k, v in values.items()}
        writes, live = [], []
        for key, value in to_servo.items():
            s = SETTINGS_BY_KEY[key]
            if not s.lo <= value <= s.hi:
                return False, f"{s.label}: {value} is outside {s.lo:g}..{s.hi:g} {s.unit}."
            raw = s.to_raw(value)
            data = bytes([raw]) if s.size == 1 else le16(raw)
            writes.append((s.addr, data))
            if s.also is not None:
                writes.append((s.also, data))
            if s.live is not None:
                live.append((s.live, data))
        if "min_angle" in values or "max_angle" in values:
            cur = self.read_settings(sid) or {}
            lo, hi = values.get("min_angle", cur.get("min_angle")), values.get("max_angle", cur.get("max_angle"))
            if lo is not None and hi is not None and lo >= hi:
                return False, "The lowest angle must be below the highest angle."
        with self.lock:
            ok = self.bus.write_eeprom(sid, writes)
            for addr, data in live:
                ok = self.bus.write(sid, addr, data) and ok
            for st in self.states:
                if st.id == sid and "prot_current" in values:
                    st.prot_ma = values["prot_current"]
                    st.strength_ma = min(st.strength_ma, st.prot_ma)
                if st.id == sid and st.online and ("min_angle" in values or "max_angle" in values):
                    st.range = self._servo_range(st)      # the console keeps to the new limits at once
        return ok, (f"Saved to servo ID {sid}: {names}." if ok else f"Some writes to ID {sid} failed.")

    # ---- recording ----
    def start_recording(self, folder: str = ".") -> str:
        with self.lock:
            self.stop_recording()
            self.rec_path = os.path.join(folder, time.strftime("roboarm_log_%Y%m%d_%H%M%S.csv"))
            self.rec_file = open(self.rec_path, "w", newline="")
            self.rec_writer = csv.writer(self.rec_file)
            self.rec_writer.writerow(["time_s", "joint", "id", "mode", "motor_on", "angle_deg", "speed_dps",
                                      "current_mA", "load_pct", "voltage_V", "temperature_C", "status"])
            return self.rec_path

    def stop_recording(self) -> str | None:
        with self.lock:
            path = self.rec_path
            if self.rec_file:
                self.rec_file.close()
            self.rec_file = self.rec_writer = self.rec_path = None
            return path

    def _record(self) -> None:
        t = f"{time.monotonic() - self.t0:.3f}"
        for st in self.states:
            f = st.fb
            if st.online and f:
                self.rec_writer.writerow([t, st.joint.key, st.id, st.mode, int(st.torque), f"{st.angle:.2f}",
                                          f"{st.speed_dps_now:.1f}", f"{f.current:.0f}", f"{f.load:.1f}",
                                          f"{f.volt:.1f}", f.temp, f.status])

    # ---- shutdown ----
    def shutdown(self, relax: bool) -> None:
        with self.lock:
            self.free = self.play = self.grip = self.jog = None
            self.stop_recording()
            if not relax:
                return
            for st in self.states:
                if st.online:
                    self.bus.w1(st.id, ADDR_TORQUE, 0)
                    if st.orig_mode is not None and st.orig_mode != st.mode:
                        self.bus.w1(st.id, ADDR_MODE, st.orig_mode)
