// RoboArm logic on top of the HD1910M bus: joints, safety limits, centring, IDs and settings.
// Port of software/console/arm.py: keep the two in step.
//
// Nothing here draws on screen, so it can be tested against the simulated bus (tests/arm.test.mjs).
// Angles are joint angles in degrees from upright: 0 deg = the servo's middle position (step 2048).

import {
  ADDR_ACC, ADDR_DEADZONE_NEG, ADDR_DEADZONE_POS, ADDR_FEEDBACK, ADDR_GOAL_CURRENT, ADDR_ID, ADDR_KD, ADDR_KD_LIVE, ADDR_KI,
  ADDR_KI_LIVE, ADDR_KP, ADDR_KP_LIVE, ADDR_LOCK, ADDR_MAX_ANGLE, ADDR_MAX_TEMP, ADDR_MAX_TORQUE,
  ADDR_MAX_VOLT, ADDR_MIN_ANGLE, ADDR_MIN_VOLT, ADDR_MODE, ADDR_OFFSET, ADDR_OVERCURRENT_TIME,
  ADDR_PROT_CURRENT, ADDR_TORQUE, ADDR_TORQUE_LIMIT, BROADCAST_ID, CENTER, DEG_PER_STEP, MA_PER_UNIT,
  CURRENT_SIGN, MAX_ID, MODE_CURRENT, MODE_POSITION, MODE_SPEED, STEPS_PER_REV, decSm, degToSteps, dpsToSpeedUnits, encSm,
  le16, now, roundHalfEven, sleep, speedUnitsToDps, statusProblems, stepsToDeg, u16,
} from './hd1910.js';
import { GRAVITY_MODEL } from './gravity-model.js';

// The shoulder lifts the whole arm: straight out (+87.6°, elbow +62.8°) it stalled at the usual 800 mA and lifted
// well at 1300-1350 mA, 1300 being the sweet spot (first arm, 2026-12-13), far more than the model's weight needs: the motor gives less force
// per mA than KT_NM_PER_A says, or the gears are stiffer there. So it starts with more (strengthMa; the other
// joints start with DEFAULT_STRENGTH_MA).
export const SHOULDER_STRENGTH_MA = 1300;

// Every angle, speed and current here is in the MuJoCo model's direction: + on screen turns a joint the way +
// turns it in the simulator. The shoulder and elbow servos are mounted so that they count the other way
// (measured on the arm in the calibration dock, 2026-12-13: shoulder +46, elbow -133° where the model has
// -50 and +130), so sign: -1 flips them at the servo. Nothing in the servo changes.
// The base and the gripper count the other way too (seen against the simulator in the web console, 2026-12-13:
// opening the gripper by hand made the simulated fingers snap shut, the reading having wrapped past -180°).
export const JOINTS = [
  { key: 'J1', name: 'Base', role: 'turns the whole arm left and right', id: 1, minDeg: -180, maxDeg: 180, sign: -1 },
  { key: 'J2', name: 'Shoulder', role: 'tilts the upper arm forward and back', id: 2, minDeg: -120, maxDeg: 120, sign: -1, strengthMa: SHOULDER_STRENGTH_MA },
  { key: 'J3', name: 'Elbow', role: 'bends the forearm', id: 3, minDeg: -149, maxDeg: 149, sign: -1 },
  { key: 'J4', name: 'Gripper', role: 'opens and closes the fingers', id: 4, minDeg: -79.8, maxDeg: 71.4, sign: -1 },
];

export const MODE_LABELS = {
  [MODE_POSITION]: 'Go to an angle',
  [MODE_SPEED]: 'Spin at a steady speed',
  [MODE_CURRENT]: 'Push with a set force',
};

export const ACC = 20;                     // ~174 deg/s^2: smooth starts and stops
export const MAX_SPEED_DPS = 90;           // speed-mode cap for beginners
export const MAX_FORCE_MA = 1500;          // force-mode cap (the servo's own current limit may be lower)
export const DEFAULT_STRENGTH_MA = 800;    // current limit while moving; below ~500 mA the gears may not turn
export const DEFAULT_MOVE_DPS = 30;
export const LOOKAHEAD_S = 0.15;           // speed/force watchdog: stop this far before a limit
// A joint holding at an angle "can't reach its target" when it is this far from it, not moving, and using at
// least this share of its strength limit, for this long: the console says so once
export const STUCK = { deg: 1.5, share: 0.75, s: 0.5 };   // the current reading wobbles: 793 of 800 mA on the stalled shoulder

// ---- free move (issue #15): the motors carry the arm's weight ------------------------------
// Tested in software/simulation/mujoco/free_move.py before it came here: keep the numbers in step.
export const KT_NM_PER_A = 0.65;           // motor torque per amp (estimate from the nameplate)
export const FREE_JOINTS = ['J2', 'J3'];   // shoulder and elbow carry the arm; the base and gripper don't
export const DOCK_JOINTS = ['J1', 'J2', 'J3'];  // the calibration dock holds these (DOCK_POSE); the gripper stays free
// The calibration dock (docs/calibration_dock.md, issue #20) holds the same three joints at these angles,
// whatever tool is on the gripper servo. Checked against the MuJoCo model: J4's face at (-16.70, 79.67,
// 25.73) mm, pointing straight down. The dock slides onto the +y side of the one-piece Waveshare base.
export const DOCK_POSE = { J1: 90, J2: -50, J3: 130 };
// Gripper calibration: closed tight, then fully open, by hand. Closed is J4's top end in the MuJoCo model
// (fingers touching); fully open is its other end, about 151° away.
export const GRIPPER_CLOSED_DEG = 71.4;
export const GRIPPER_TRAVEL_DEG = 151.2;   // closed to fully open in the model (J4 range -79.8 .. +71.4°)
export const GRIPPER_OPEN_MARGIN_DEG = 2;  // the open limit stops this short of the end, so the motor never stalls on it
// Where the free-move strength starts: on the first arm about 155 % of the model's weight carries it best
// (user, 2026-12-13, after the direction fixes); the motors give less force per mA than KT_NM_PER_A says.
export const FREE_DEFAULT_STRENGTH = 1.55;

export const FREE_MOVE = {
  capMa: 600,          // most current free move sends
  wallDeg: 10,         // soft wall: starts this far inside each end of the safe range...
  wallMaPerDeg: 50,    // ...pushes back this much per degree past its start...
  wallMaPerDps: 5,     // ...plus this much per deg/s of speed, so letting go doesn't throw the joint...
  wallMaxMa: 300,      // ...and at most this much
};

// ---- teach and replay (issue #25): a sequence of poses (waypoints), played back -----------------
// Waypoints are joint angles in the model's direction (what JointState.angle gives), so a sequence works on
// any calibrated arm. Moves are in joint space: every joint follows the same smooth curve (smoothStep), so
// they all start and arrive together, without a jolt. The console sends each joint its next point on the
// curve at every reading (~20 a second); one speed unit of the servo (~4.4°/s) is too coarse to give each
// joint its own speed instead. Same numbers as arm.py.
export const TEACH_FORMAT = 'roboarm-sequence';
export const TEACH_VERSION = 3;   // 2: grab and open-to; 3: each waypoint its own grab_ma. Versions 1 and 2 still load
export const TEACH = {
  defaultDps: 30,      // fastest joint's top speed on a move
  minDps: 5,
  maxDps: 60,
  approachDps: 10,     // the slow move to waypoint 1 before playing, and Go to this pose
  gripDps: 45,         // the gripper opening or closing at a waypoint
  minMoveS: 1,         // shortest move: small moves stay gentle too
  leadS: 0.1,          // each target is this far ahead on the curve, so the servo keeps up
  arriveDeg: 2,        // a joint has reached a waypoint this close to it...
  lateS: 1.5,          // ...at most this long after the move's planned end, or the replay stops
  shortDeg: 4,         // ...unless it stands still this close without pushing hard: gear friction holds it there
                       // (the real shoulder stops ~2° short, 2026-12-15), so the replay carries on
  gripTimeoutS: 8,     // the gripper's open / close / grab is done after this even if something stops it (a grab from fully open: ~5 s)
  edgeDeg: 0.5,        // a pose this little past the end of a range is taken as the end
  maxPauseS: 60,
  maxWaypoints: 100,
  grabMa: 500,         // grab (a squeeze): closes slowly and gently until it touches the object (GRIP), then squeezes
                       // with at most the waypoint's grab current, and at most gripPastDeg further than the touch, so a
                       // soft object is not crushed. Taught with the object in the gripper (squeeze / setSqueeze).
                       // Guesses, not tried on the arm yet (200 mA without the touch flattened a gummy bear, 2026-12-14)
  grabMinMa: 30,
  grabMaxMa: 1000,
  heldDeg: 3,          // a grab that stops this far short of the closed end has something in it
};
// At a waypoint the gripper: stays (null); goes to its open or closed end; grabs (closes until it holds
// something, at grab_ma); or goes 'to' the opening stored with the waypoint (its deg.J4)
// A squeeze first closes to find the object (as arm.py's GRIP_TOUCH_*, GRIP_PAST_*)
export const GRIP = {
  touchMa: 150,        // closing to find the object: at most this current (the gears must still turn)
  touchDps: 30,        // ...and this slowly
  touchRiseMa: 40,     // touched: the current rises this far above what closing freely takes as it slows, or it stops
  pastDeg: 1,          // after the touch it may close this much further...
  pastDegPer100Ma: 1,  // ...plus this per 100 mA of grab current (500 mA: 6°, ~0.5 mm per finger)
  goalTolDeg: 2,       // a press that stops this near its goal without pushing touched nothing: it closes on
                       // (an empty gripper said it held something, 2026-12-15: it had caught for a moment)
  stillS: 1.5,         // not seen closing for this long: it can't move, the object is already between the fingers
};
// Measuring the gripper's closing (Centre tab, measureGripClose; as arm.py's GRIP_MEASURE_*): with the gripper
// empty, it closes at GRIP.touchDps with each current in turn until it closes smoothly; a squeeze then closes to
// the touch with that current, kept in the arm profile (gripper_close_ma). The real gripper's rails take ~170 mA
// to slide: 150 mA stalled it, and a moment's catch looked like an object (2026-12-15)
export const GRIP_MEASURE = {
  levelsMa: [150, 200, 250, 300, 350, 400, 500, 600],
  tries: 2,            // it must close smoothly this many times in a row
  openMa: 600,         // opening between tries (it is empty: nothing to crush)
  endDeg: 5,           // it stays this far from either end
  edgeDeg: 15,         // the speed is judged this far from where it starts and stops (speeding up, slowing)
  stallS: 1.5,         // not moving for this long: stuck (or at the end)
};
export const GRIP_CLOSE_MA_RANGE = [50, 1000];   // a profile's gripper_close_ma must be inside this
/** How far past the touch a grab of ma may close the gripper (degrees). */
export const gripPastDeg = (ma) => GRIP.pastDeg + (ma / 100) * GRIP.pastDegPer100Ma;

export const GRIPPER_ACTIONS = [null, 'open', 'close', 'grab', 'to'];

// Gamepad control (tab 9): the page moves a target for the joints (from the sticks, through the inverse
// kinematics) and poll() sends it to the servos at every reading, like a replay
export const JOG_DPS = 90;   // the servos' top speed towards a streamed target

/**
 * Torque gravity puts on each joint [N*m] in a pose (degrees, J1..J4). The torque the motor must
 * give to hold the pose. Only the shoulder and elbow carry weight: their axes are parallel and
 * horizontal, so it is a sum of mass x g x horizontal distance. The numbers come from the MuJoCo
 * model (gravity-model.js); the formula is explained in software/simulation/mujoco/gravity_table.py.
 */
export function gravityTorques(deg) {
  const G = GRAVITY_MODEL;
  const rad = (d) => (d * Math.PI) / 180;
  const q2 = rad(deg[1]), q3 = rad(deg[2]), q4 = rad(deg[3] ?? 0);
  const h = (phi, [x, z]) => x * Math.cos(phi) - z * Math.sin(phi);
  const cf = [G.c_f[0] + (G.finger_shift * q4) / G.m_f, G.c_f[1]];
  const fore = G.m_f * h(q2 - q3, cf);
  return [0, G.g * (G.m_u * h(q2, G.c_u) + G.m_f * h(q2, G.e) + fore), -G.g * fore, 0];
}

/**
 * Free-move currents for the shoulder and elbow: the share `strength` of the gravity current,
 * plus the soft wall near the ends of the range. deg: angles J1..J4; dps: speeds J1..J4 (deg/s);
 * flip: { J2: true } if that motor turned out to push the other way. ranges: { J2: [lo, hi] } where a joint's
 * range is narrower than the model's (its limits). -> { J2: { ma, wall }, J3: ... }
 */
export function freeMoveCurrents(deg, dps, { strength = 1, flip = {}, ranges = {} } = {}) {
  const tau = gravityTorques(deg);
  const out = {};
  for (const key of FREE_JOINTS) {
    const i = JOINTS.findIndex((j) => j.key === key);
    const j = JOINTS[i];
    let ma = (strength * tau[i] / KT_NM_PER_A) * 1000;
    const [lo, hi] = ranges[key] ?? [j.minDeg, j.maxDeg];
    const past = Math.min(deg[i] - (lo + FREE_MOVE.wallDeg), 0) + Math.max(deg[i] - (hi - FREE_MOVE.wallDeg), 0);
    if (past) ma -= clamp(past * FREE_MOVE.wallMaPerDeg + (dps[i] ?? 0) * FREE_MOVE.wallMaPerDps, -FREE_MOVE.wallMaxMa, FREE_MOVE.wallMaxMa);
    if (flip[key]) ma = -ma;
    ma = clamp(ma, -FREE_MOVE.capMa, FREE_MOVE.capMa);
    out[key] = { ma: Math.trunc(ma / MA_PER_UNIT) * MA_PER_UNIT || 0, wall: past !== 0 };
  }
  return out;
}

/** Gives simulated servos (SimServo) the arm's weight in force mode, so free move can be tried
 *  in the demo and the tests. scale > 1: the "real" arm is heavier than the model. */
export function addSimGravity(servos, { scale = 1 } = {}) {
  const byId = (id) => servos.find((s) => s.sid === id);
  const angles = () => JOINTS.map((j) => { const s = byId(j.id); return s ? j.sign * degFromPos(s.present()) : 0; });
  JOINTS.forEach((j, i) => {
    const s = byId(j.id);
    if (s && FREE_JOINTS.includes(j.key)) s.loadMa = () => ((j.sign * scale * gravityTorques(angles())[i]) / KT_NM_PER_A) * 1000;
  });
}

/** Force setpoint for the servo: mA towards + angles (the joint's sign) -> signed register units (see CURRENT_SIGN). */
export const currentUnits = (ma, sign = 1) => Math.round((CURRENT_SIGN * sign * ma) / MA_PER_UNIT) || 0;

const r1dp = (x) => Math.round(x * 10) / 10;
const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
const sgn = (x, d = 1) => `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(d)}`;
const mod = (a, n) => ((a % n) + n) % n;

/** Present position (0..4095) -> degrees from upright (-180..+180). */
export function degFromPos(pos) {
  let d = mod(pos - CENTER, STEPS_PER_REV);
  if (d >= STEPS_PER_REV / 2) d -= STEPS_PER_REV;
  return stepsToDeg(d);
}

export const posFromDeg = (deg) => clamp(CENTER + degToSteps(deg), 0, STEPS_PER_REV - 1);

export class JointState {
  constructor(joint) {
    this.joint = joint;
    this.id = joint.id;
    this.online = false;
    this.fb = null;
    this.torque = false;
    this.mode = null;
    this.origMode = null;
    this.protMa = 3250;
    this.goalDeg = 0;
    this.speedDps = 0;
    this.forceMa = 0;
    this.moveDps = DEFAULT_MOVE_DPS;
    this.strengthMa = joint.strengthMa ?? DEFAULT_STRENGTH_MA;
    this.stuckSince = null;      // when it started pushing at its strength limit without reaching its target
    this.stuck = false;          // ...and it has been said
    this.misses = 0;
    this.lastTry = 0;
    this.peakMa = 0;
    this.range = null;           // [lo, hi] where the servo's angle limits narrow the range (the gripper: its two ends)
  }

  /** Lowest angle the console drives this joint to: the model's safe range, narrowed by the servo's limits. */
  get minDeg() { return this.range ? this.range[0] : this.joint.minDeg; }
  get maxDeg() { return this.range ? this.range[1] : this.joint.maxDeg; }

  get angle() { return this.fb ? this.joint.sign * degFromPos(this.fb.pos) : null; }
  get speedDpsNow() { return this.fb ? this.joint.sign * speedUnitsToDps(this.fb.speed) : null; }
  /** The motor's current, mA, + when it pushes towards + angles. */
  get currentNow() { return this.fb ? CURRENT_SIGN * this.joint.sign * this.fb.current : null; }
  /** Angle (model direction) -> the servo's position. */
  posFor(deg) { return posFromDeg(this.joint.sign * deg); }
  get label() { return `${this.joint.key} ${this.joint.name}`; }
}

// ---- settings (EEPROM) --------------------------------------------------------------------
function setting(s) {
  const st = { scale: 1, angle: false, live: null, also: null, advanced: false, decimals: 0, factory: 0, ...s };
  st.toUser = (raw) => {
    if (st.angle) return r1dp(stepsToDeg(raw - CENTER));
    const f = 10 ** st.decimals;
    return Math.round(raw * st.scale * f) / f;
  };
  st.toRaw = (value) => (st.angle ? posFromDeg(value) : roundHalfEven(value / st.scale));
  return Object.freeze(st);
}

export const SETTINGS = [
  setting({ key: 'kp', label: 'Stiffness (P)', unit: '', help: 'How hard the motor pushes back toward its target. Higher = snappier and holds better; too high and the joint shakes.', addr: ADDR_KP, size: 1, lo: 0, hi: 254, live: ADDR_KP_LIVE, factory: 32 }),
  setting({ key: 'kd', label: 'Damping (D)', unit: '', help: 'Brakes the motor as it nears the target, to stop overshoot and wobble. Too high and it buzzes.', addr: ADDR_KD, size: 1, lo: 0, hi: 254, live: ADDR_KD_LIVE, factory: 40 }),
  setting({ key: 'ki', label: 'Drift correction (I)', unit: '', help: 'Slowly adds push when the joint stays a little off target, e.g. under gravity. Leave at 0 unless needed.', addr: ADDR_KI, size: 1, lo: 0, hi: 254, live: ADDR_KI_LIVE, advanced: true, factory: 0 }),
  setting({ key: 'min_angle', label: 'Lowest angle allowed', unit: '°', help: 'Neither the servo nor the console goes below this angle (0 = upright): use it for short cables, or to keep a joint away from something. −180 means no limit on this side. On the gripper, Save open sets it.', addr: ADDR_MIN_ANGLE, size: 2, lo: -180, hi: 180, angle: true, decimals: 1, factory: -180 }),
  setting({ key: 'max_angle', label: 'Highest angle allowed', unit: '°', help: 'Neither the servo nor the console goes above this angle. +180 means no limit on this side. On the gripper, Save closed sets it.', addr: ADDR_MAX_ANGLE, size: 2, lo: -180, hi: 180, angle: true, decimals: 1, factory: 179.9 }),
  setting({ key: 'prot_current', label: 'Current limit', unit: 'mA', help: 'Most current the motor may draw. Lower = gentler and safer for fingers; too low and the arm cannot lift itself.', addr: ADDR_PROT_CURRENT, size: 2, lo: 0, hi: 13300, scale: MA_PER_UNIT, factory: 3250 }),
  setting({ key: 'max_torque', label: 'Maximum power', unit: '%', help: 'Caps the motor drive. 100 = full strength.', addr: ADDR_MAX_TORQUE, size: 2, lo: 0, hi: 100, scale: 0.1, live: ADDR_TORQUE_LIMIT, decimals: 1, factory: 100 }),
  setting({ key: 'max_temp', label: 'Shut-off temperature', unit: '°C', help: 'Above this the servo switches its motor off to protect itself.', addr: ADDR_MAX_TEMP, size: 1, lo: 30, hi: 100, factory: 80 }),
  setting({ key: 'min_volt', label: 'Lowest supply voltage', unit: 'V', help: 'Below this the servo reports a voltage problem. The arm runs on 6 V.', addr: ADDR_MIN_VOLT, size: 1, lo: 3.5, hi: 25.4, scale: 0.1, decimals: 1, advanced: true, factory: 4.0 }),
  setting({ key: 'max_volt', label: 'Highest supply voltage', unit: 'V', help: 'Above this the servo reports a voltage problem. The servo is rated up to 8.4 V.', addr: ADDR_MAX_VOLT, size: 1, lo: 3.5, hi: 25.4, scale: 0.1, decimals: 1, advanced: true, factory: 10.0 }),
  setting({ key: 'overcurrent_time', label: 'Over-current delay', unit: 'ms', help: 'How long the current may stay above the limit before the servo cuts out.', addr: ADDR_OVERCURRENT_TIME, size: 1, lo: 0, hi: 2540, scale: 10, advanced: true, factory: 2000 }),
  setting({ key: 'deadzone', label: 'Dead zone', unit: 'steps', help: 'Tiny position errors (1 step = 0.09°) the motor ignores, so it does not hunt back and forth.', addr: ADDR_DEADZONE_POS, size: 1, lo: 0, hi: 16, also: ADDR_DEADZONE_NEG, advanced: true, factory: 1 }),
];
export const SETTINGS_BY_KEY = Object.fromEntries(SETTINGS.map((s) => [s.key, s]));

/** One task at a time (the Python version uses an RLock; here the public methods take the lock
 *  and call the private _methods, which never take it again). */
class Mutex {
  constructor() { this.p = Promise.resolve(); }
  run(fn) {
    const r = this.p.then(fn);
    this.p = r.catch(() => {});
    return r;
  }
}

// ---- the arm profile ------------------------------------------------------------------------
// What the console knows about this arm beyond what the servos store: which way each joint counts, and the
// dock's angles. The page keeps it in the browser (the terminal console in a file), so a new version of the
// console keeps it, and saves it to a file with a copy of each servo's calibration. Same format as arm.py.
export const PROFILE_FORMAT = 'roboarm-profile';
export const PROFILE_VERSION = 1;

/** The built-in values: what this version of the console assumes when no profile is kept. */
export function defaultProfile() {
  return {
    format: PROFILE_FORMAT, version: PROFILE_VERSION,
    joints: Object.fromEntries(JOINTS.map((j) => [j.key, { sign: j.sign }])),
    dock_pose: { ...DOCK_POSE },
    gripper_close_ma: null,
  };
}

/** A profile from a file or typed in -> [clean profile, ''] or [null, what is wrong]. Missing values take the
 *  built-in ones; a copy of the servos' calibration (servos) is kept as it is. */
export function checkProfile(p) {
  if (!p || typeof p !== 'object' || p.format !== PROFILE_FORMAT) return [null, 'This is not a RoboArm profile file.'];
  if (!Number.isInteger(p.version) || p.version > PROFILE_VERSION) {
    return [null, 'This profile was made by a newer version of the console. Update the console first.'];
  }
  const out = defaultProfile();
  const joints = p.joints ?? {};
  for (const j of JOINTS) {
    const sign = joints[j.key]?.sign ?? j.sign;
    if (sign !== 1 && sign !== -1) return [null, `${j.key} ${j.name}: the direction must be 1 or -1, not ${JSON.stringify(sign)}.`];
    out.joints[j.key].sign = sign;
  }
  const dock = p.dock_pose ?? {};
  for (const j of JOINTS) {
    if (!(j.key in out.dock_pose)) continue;
    const v = dock[j.key] ?? out.dock_pose[j.key];
    if (typeof v !== 'number' || !Number.isFinite(v) || v < j.minDeg || v > j.maxDeg) {
      return [null, `Dock angle of the ${j.name.toLowerCase()}: ${JSON.stringify(v)} is outside ${sgn(j.minDeg, 0)}..${sgn(j.maxDeg, 0)}°.`];
    }
    out.dock_pose[j.key] = v;
  }
  const close = p.gripper_close_ma ?? null;
  if (close !== null) {
    const [lo, hi] = GRIP_CLOSE_MA_RANGE;
    if (typeof close !== 'number' || !Number.isFinite(close) || close < lo || close > hi) {
      return [null, `The gripper's closing current must be ${lo}..${hi} mA, not ${JSON.stringify(close)}.`];
    }
    out.gripper_close_ma = close;
  }
  if (p.servos && typeof p.servos === 'object') out.servos = p.servos;
  return [out, ''];
}

/** Plain-words list of what applying `next` changes, for the question asked first. */
export function profileChanges(old, next) {
  const out = [];
  for (const j of JOINTS) {
    const a = old.joints[j.key].sign, b = next.joints[j.key].sign;
    if (a !== b) out.push(`${j.name}: turns ${b < 0 ? 'the other way to' : 'the same way as'} the simulator`);
  }
  for (const [k, v] of Object.entries(next.dock_pose)) {
    if (old.dock_pose[k] !== v) {
      const name = JOINTS.find((j) => j.key === k).name.toLowerCase();
      out.push(`Dock angle of the ${name}: ${sgn(old.dock_pose[k] ?? 0)} -> ${sgn(v)}°`);
    }
  }
  const a = old.gripper_close_ma ?? null, b = next.gripper_close_ma ?? null;
  if (a !== b) {
    const word = (x) => (x === null ? 'not measured' : `${x.toFixed(0)} mA`);
    out.push(`The gripper's closing current: ${word(a)} -> ${word(b)}`);
  }
  return out;
}

// ---- teach: the sequence ----------------------------------------------------------------------
// The sequence the Teach tab keeps (also in this browser) and saves to a file. Same file format as arm.py.

/** The curve every joint follows on a move, u = 0..1 of the move's time -> [share of the way done, its rate].
 *  Starts and stops with no speed and no acceleration; top rate 1.875 at the middle. */
export function smoothStep(u) {
  u = clamp(u, 0, 1);
  return [u * u * u * (10 - 15 * u + 6 * u * u), 30 * u * u * (1 - u) * (1 - u)];
}

/** Seconds for a move from pose a to pose b ({ key: deg }) whose fastest joint peaks at dps. */
export function moveTime(a, b, dps) {
  let d = 0;
  for (const k of Object.keys(b)) if (k in a) d = Math.max(d, Math.abs(b[k] - a[k]));
  return d < 0.05 ? 0 : Math.max(TEACH.minMoveS, (1.875 * d) / dps);
}

export function newWaypoint(deg) {
  return { deg: Object.fromEntries(JOINTS.map((j) => [j.key, r1dp(Number(deg[j.key])) + 0])), pause_s: 0, gripper: null, grab_ma: TEACH.grabMa };
}

const copyWaypoint = (w) => ({ ...w, deg: { ...w.deg } });
export const clampGrab = (ma) => Math.round(clamp(Number(ma) || TEACH.grabMa, TEACH.grabMinMa, TEACH.grabMaxMa));

/** Waypoints outside the joints' ranges ({ key: [lo, hi] }, the arm's st.minDeg..maxDeg), in plain words. */
export function waypointProblems(waypoints, ranges) {
  const out = [];
  waypoints.forEach((w, n) => {
    for (const j of JOINTS) {
      const [lo, hi] = ranges[j.key] ?? [j.minDeg, j.maxDeg];
      const v = w.deg[j.key];
      if (!(v >= lo - 1e-6 && v <= hi + 1e-6)) {
        out.push(`Waypoint ${n + 1}: the ${j.name.toLowerCase()} at ${sgn(v)}° is outside its range ${sgn(lo)}..${sgn(hi)}°. Replace or remove it.`);
      }
    }
  });
  return out;
}

/** The waypoints of the Teach tab, and the changes made to them there. Each waypoint:
 *  { deg: { J1..J4: angle }, pause_s: seconds to wait there, gripper: one of GRIPPER_ACTIONS,
 *    grab_ma: the current a grab there squeezes with }. */
export class TeachSequence {
  constructor(waypoints = [], speedDps = TEACH.defaultDps) {
    this.waypoints = waypoints;
    this.speedDps = speedDps;
  }

  get length() { return this.waypoints.length; }

  /** Add a pose after waypoint `at` (index), or at the end. -> its index. */
  add(deg, at = null) {
    if (this.waypoints.length >= TEACH.maxWaypoints) throw new Error(`A sequence has at most ${TEACH.maxWaypoints} waypoints.`);
    const i = at === null ? this.waypoints.length : clamp(at + 1, 0, this.waypoints.length);
    this.waypoints.splice(i, 0, newWaypoint(deg));
    return i;
  }

  remove(i) { this.waypoints.splice(i, 1); }

  /** Move waypoint i up (d = -1) or down (+1). -> its new index. */
  move(i, d) {
    const k = i + d, w = this.waypoints;
    if (!(i >= 0 && i < w.length && k >= 0 && k < w.length)) return i;
    [w[i], w[k]] = [w[k], w[i]];
    return k;
  }

  /** New angles for waypoint i; its pause and gripper action stay. */
  replace(i, deg) { this.waypoints[i].deg = newWaypoint(deg).deg; }

  setPause(i, s) { this.waypoints[i].pause_s = r1dp(clamp(Number(s) || 0, 0, TEACH.maxPauseS)) + 0; }

  setGripper(i, action) {
    if (!GRIPPER_ACTIONS.includes(action)) throw new Error(`Gripper action must be open, close, grab, to or none, not ${JSON.stringify(action)}.`);
    this.waypoints[i].gripper = action;
  }

  /** The gripper angle waypoint i goes to with the 'to' action (its stored gripper angle). */
  setOpening(i, deg) {
    const j = JOINTS.find((x) => x.key === 'J4');
    this.waypoints[i].deg.J4 = r1dp(clamp(Number(deg) || 0, j.minDeg, j.maxDeg)) + 0;
  }

  /** How hard a grab at waypoint i squeezes. */
  setGrabMa(i, ma) { this.waypoints[i].grab_ma = clampGrab(ma); }

  clear() { this.waypoints = []; }

  /** If any waypoint has a gripper action, the gripper moves only there. */
  get usesGripperActions() { return this.waypoints.some((w) => w.gripper); }

  toFile() {
    return { format: TEACH_FORMAT, version: TEACH_VERSION, saved: timestamp(), speed_dps: this.speedDps, waypoints: this.waypoints.map(copyWaypoint) };
  }
}

/** A sequence from a file -> [TeachSequence, ''] or [null, what is wrong]. Angles must be inside the model's
 *  safe ranges; the arm's own, narrower ranges are checked before playing (waypointProblems). */
export function checkSequence(p) {
  if (!p || typeof p !== 'object' || p.format !== TEACH_FORMAT) return [null, 'This is not a RoboArm sequence file.'];
  if (!Number.isInteger(p.version) || p.version > TEACH_VERSION) {
    return [null, 'This sequence was made by a newer version of the console. Update the console first.'];
  }
  const wps = p.waypoints;
  if (!Array.isArray(wps) || wps.length > TEACH.maxWaypoints) return [null, `The file needs a list of at most ${TEACH.maxWaypoints} waypoints.`];
  const num = (v) => typeof v === 'number' && Number.isFinite(v);
  const out = [];
  const grab0 = num(p.grab_ma) ? clampGrab(p.grab_ma) : TEACH.grabMa;   // version 2: one grab current for all
  for (const [i, w] of wps.entries()) {
    const n = i + 1;
    const deg = w && typeof w === 'object' ? w.deg : null;
    if (!deg || typeof deg !== 'object') return [null, `Waypoint ${n} has no angles.`];
    for (const j of JOINTS) {
      const v = deg[j.key];
      if (!num(v) || v < j.minDeg || v > j.maxDeg) {
        return [null, `Waypoint ${n}: the ${j.name.toLowerCase()}'s angle ${JSON.stringify(v ?? null)} is outside its safe range ${sgn(j.minDeg, 0)}..${sgn(j.maxDeg, 0)}°.`];
      }
    }
    const pause = w.pause_s ?? 0;
    if (!num(pause) || pause < 0 || pause > TEACH.maxPauseS) return [null, `Waypoint ${n}: the pause must be 0 to ${TEACH.maxPauseS} s, not ${JSON.stringify(pause)}.`];
    const grip = w.gripper ?? null;
    if (!GRIPPER_ACTIONS.includes(grip)) return [null, `Waypoint ${n}: the gripper action must be open, close, grab, to or none, not ${JSON.stringify(grip)}.`];
    const grab = w.grab_ma ?? grab0;
    if (!num(grab)) return [null, `Waypoint ${n}: the grab strength must be a number of mA, not ${JSON.stringify(grab)}.`];
    out.push({ deg: Object.fromEntries(JOINTS.map((j) => [j.key, deg[j.key]])), pause_s: pause, gripper: grip, grab_ma: clampGrab(grab) });
  }
  const speed = num(p.speed_dps) ? clamp(p.speed_dps, TEACH.minDps, TEACH.maxDps) : TEACH.defaultDps;
  return [new TeachSequence(out, speed), ''];
}

function timestamp() {
  const d = new Date();
  const pad = (n) => String(n).padStart(2, '0');
  return `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())} ${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}`;
}

export class Arm {
  constructor(bus, joints = JOINTS) {
    this.bus = bus;
    this.joints = joints;
    this.states = joints.map((j) => new JointState(j));
    this.lock = new Mutex();
    this.stops = 0;              // counts STOP presses: a task started before a STOP must not switch a motor on
    this.rec = null;             // { name, rows } while recording
    this.free = null;            // free move settings and state while it is on
    this.play = null;            // the replay of a taught sequence while it runs
    this.grip = null;            // teaching how hard a grab squeezes (squeeze), while it is on
    this.squeezing = null;       // the current the gripper squeezes with (a grab), until it is moved
    this.sq = null;              // that squeeze: closing to the touch, then pressing (_squeezeStep)
    this.jog = null;             // gamepad control: the joints' target, streamed by poll(), while it is on
    this.dockPose = { ...DOCK_POSE };
    this.profile = defaultProfile();
    this.profileChanged = false;  // the arm changed the profile itself (a measurement): the page keeps it
    this.gmeas = null;            // measuring the gripper's closing (measureGripClose), while it runs
    this.t0 = now();
  }

  // ---- connection ----
  state(key) { return this.states.find((s) => s.joint.key === key); }

  /** Look for every joint's servo. Resolves to the ones that answered. */
  connect() {
    return this.lock.run(async () => {
      for (const st of this.states) {
        st.id = st.joint.id;
        await this._attach(st);
      }
      return this.states.filter((s) => s.online);
    });
  }

  async _attach(st) {
    st.lastTry = now();
    if (!(await this.bus.ping(st.id))) {
      st.online = false;
      return false;
    }
    const mode = await this.bus.r1(st.id, ADDR_MODE);
    if (st.origMode === null) st.origMode = mode;
    st.mode = mode;
    st.torque = Boolean(await this.bus.r1(st.id, ADDR_TORQUE));
    const prot = await this.bus.r2(st.id, ADDR_PROT_CURRENT);
    if (prot) {
      st.protMa = prot * MA_PER_UNIT;
      st.strengthMa = Math.min(st.joint.strengthMa ?? DEFAULT_STRENGTH_MA, st.protMa);
    }
    st.fb = await this.bus.feedback(st.id);
    st.online = st.fb !== null;
    st.misses = 0;
    if (st.online) st.range = await this._servoRange(st);
    return st.online;
  }

  /**
   * The range set by the servo's own angle limits ("Lowest / Highest angle allowed", tab 5), in the model's
   * direction, or null where they leave the model's safe range as it is. For the base, shoulder and elbow
   * they can only narrow it (short cables, or a user's choice). For the gripper they are its two ends from
   * Save closed / Save open, which replace the model's; a side without a limit yet keeps the model's end.
   */
  async _servoRange(st) {
    const d = await this.bus.read(st.id, ADDR_MIN_ANGLE, 4);
    if (d === null) return null;
    let lo = stepsToDeg(u16(d, 0) - CENTER), hi = stepsToDeg(u16(d, 2) - CENTER);
    if (st.joint.sign < 0) [lo, hi] = [-hi, -lo];
    const j = st.joint;
    if (j.key === 'J4') {
      lo = lo <= -179.8 ? j.minDeg : r1dp(lo);
      hi = hi >= 179.8 ? j.maxDeg : r1dp(hi);
    } else {
      lo = Math.max(j.minDeg, r1dp(lo));
      hi = Math.min(j.maxDeg, r1dp(hi));
    }
    if ((lo === j.minDeg && hi === j.maxDeg) || lo >= hi) return null;
    return [lo + 0, hi + 0];
  }

  /** Each joint's range as the console drives it: { key: [st.minDeg, st.maxDeg] }. */
  ranges() { return Object.fromEntries(this.states.map((s) => [s.joint.key, [s.minDeg, s.maxDeg]])); }

  _ranges() { return this.ranges(); }

  scan(top = 20) {
    return this.lock.run(async () => {
      const ids = [];
      for (let i = 0; i <= Math.min(top, MAX_ID); i++) if (await this.bus.ping(i)) ids.push(i);
      return ids;
    });
  }

  // ---- polling, called ~20 times a second ----
  poll() {
    return this.lock.run(async () => {
      const events = [];
      const t = now();
      for (const st of this.states) {
        if (!st.online) {
          if (t - st.lastTry > 2 && (await this._attach(st))) events.push(`${st.label} (ID ${st.id}) is connected.`);
          continue;
        }
        const fb = await this.bus.feedback(st.id);
        if (fb === null) {
          st.misses += 1;
          if (st.misses >= 5) {
            st.online = false;
            st.lastTry = t;
            events.push(`Lost contact with ${st.label} (ID ${st.id}). Check its cable.`);
          }
          continue;
        }
        st.misses = 0;
        st.fb = fb;
        st.peakMa = Math.max(st.peakMa, Math.abs(fb.current));
        const tq = await this.bus.r1(st.id, ADDR_TORQUE);
        if (tq !== null) {
          if (st.torque && !tq) {
            const why = statusProblems(fb.status).join(', ') || 'protection or power dip';
            events.push(`${st.label} switched its motor off by itself (${why}).`);
          }
          st.torque = Boolean(tq);
        }
        events.push(...(await this._watchdog(st)));
        events.push(...this._stuckCheck(st, t));
      }
      if (this.free) events.push(...(await this._freeMoveStep()));
      if (this.sq) await this._squeezeStep();
      if (this.play) events.push(...(await this._playStep()));
      if (this.grip) events.push(...this._gripStep());
      if (this.jog) events.push(...(await this._jogStep()));
      if (this.gmeas) events.push(...(await this._gmeasStep()));
      if (this.rec) this._record();
      return events;
    });
  }

  /** Speed and force modes have no target angle, so stop them before a joint limit. */
  async _watchdog(st) {
    if (this._freeJoint(st)) return [];          // free move has its own soft wall
    if (!st.torque || ![MODE_SPEED, MODE_CURRENT].includes(st.mode) || st.fb === null) return [];
    const cmd = st.mode === MODE_SPEED ? st.speedDps : st.forceMa;
    if (cmd === 0) return [];
    const a = st.angle;
    const ahead = a + (st.speedDpsNow ?? 0) * LOOKAHEAD_S;
    if ((cmd > 0 && Math.max(a, ahead) >= st.maxDeg - 1) || (cmd < 0 && Math.min(a, ahead) <= st.minDeg + 1)) {
      await this._zeroCommand(st);
      const edge = cmd > 0 ? st.maxDeg : st.minDeg;
      return [`${st.label} stopped: it reached its safe limit (${sgn(edge, 0)}°).`];
    }
    return [];
  }

  /** A joint holding at an angle that can't reach its target because it already uses all the current it is
   *  allowed (its strength limit): say so once, with what to do. */
  _stuckCheck(st, t) {
    if (st.joint.key === 'J4') return [];   // the gripper: pushing without getting there is holding something
    const f = st.fb;
    const heldShort = st.torque && st.mode === MODE_POSITION && f !== null
      && Math.abs(st.angle - st.goalDeg) > STUCK.deg && Math.abs(st.speedDpsNow ?? 0) < 2;
    if (!heldShort) {                    // it got there, it moves, or its motor is off: all clear
      st.stuckSince = null;
      st.stuck = false;
      return [];
    }
    if (Math.abs(f.current) < STUCK.share * st.strengthMa) {
      if (!st.stuck) st.stuckSince = null;   // not at its limit (a dip in the reading doesn't clear a warning)
      return [];
    }
    if (st.stuckSince === null) st.stuckSince = t;
    if (st.stuck || t - st.stuckSince < STUCK.s) return [];
    st.stuck = true;
    return [`${st.label} can't reach ${sgn(st.goalDeg)}°: it is pushing as hard as it is allowed (${st.strengthMa.toFixed(0)} mA). Raise its strength limit on the Move tab, or check that nothing is in its way.`];
  }

  // ---- free move ----
  _freeJoint(st) { return this.free !== null && FREE_JOINTS.includes(st.joint.key); }

  get freeMoveOn() { return this.free !== null; }

  /**
   * Free move on: the shoulder and elbow switch to force mode with the current that carries their
   * weight in the present pose, straight away (no ramp: ramping up from 0 lets a loaded arm sag).
   * The base relaxes so it turns by hand; the gripper is left as it is.
   * options: { strength: 0..1.5, flip: { J2: bool, J3: bool } }
   */
  startFreeMove(options = {}) {
    const stops = this.stops;
    return this.lock.run(async () => {
      const sts = FREE_JOINTS.map((k) => this.state(k));
      const missing = sts.filter((st) => !st.online);
      if (missing.length) return `Free move needs ${missing.map((st) => st.label).join(' and ')}: not connected.`;
      for (const st of sts) {
        const fb = await this.bus.feedback(st.id);
        if (fb === null) return `${st.label} does not answer.`;
        st.fb = fb;
      }
      if (this.stops !== stops) return 'Free move not started, because STOP was pressed.';
      this.play = this.jog = null;                       // a replay or gamepad control ends: free move takes over
      const free = { strength: 1, flip: {}, ...options, stops, last: null, wall: {}, sent: {} };
      const cur = freeMoveCurrents(this.states.map((s) => s.angle ?? 0), [0, 0, 0, 0], { ...free, ranges: this._ranges() });
      for (const st of sts) {
        await this._setMode(st, MODE_CURRENT);          // motor off first, as for every mode change
        const { ma } = cur[st.joint.key];
        await this.bus.w2(st.id, ADDR_GOAL_CURRENT, encSm(currentUnits(ma, st.joint.sign)));
        if (this.stops !== stops) return 'Free move not started, because STOP was pressed.';
        st.torque = await this.bus.w1(st.id, ADDR_TORQUE, 1);
        st.forceMa = ma;
        free.sent[st.joint.key] = ma;
      }
      const base = this.state('J1');
      if (base.online && base.torque) await this._hold(base, false);
      this.free = free;
      free.last = { t: now(), deg: this.states.map((s) => s.angle ?? 0) };
      return 'Free move is on: the motors carry the arm. Push it anywhere; it stays where you leave it.';
    });
  }

  /** Change strength or flip while free move is on (used at the next reading). */
  setFreeMove(options) {
    if (this.free) Object.assign(this.free, options);
  }

  /** Free move off: the shoulder and elbow hold where they are. */
  stopFreeMove() {
    const stops = this.stops;
    return this.lock.run(async () => {
      if (!this.free) return 'Free move is already off.';
      this.free = null;
      return this._holdFreeJoints(stops, 'Free move is off: the shoulder and elbow hold where they are.');
    });
  }

  async _holdFreeJoints(stops, msg) {
    for (const k of FREE_JOINTS) {
      const st = this.state(k);
      if (!st.online || !st.torque) continue;
      await this._setMode(st, MODE_POSITION);
      await this._hold(st, true, stops);
    }
    return msg;
  }

  /** One free-move update, after every reading (~20 a second). */
  async _freeMoveStep() {
    const free = this.free;
    if (this.stops !== free.stops) { this.free = null; return []; }
    const sts = FREE_JOINTS.map((k) => this.state(k));
    const gone = sts.find((st) => !st.online || !st.torque || st.mode !== MODE_CURRENT);
    if (gone) {
      this.free = null;
      const why = !gone.online ? 'lost contact' : !gone.torque ? 'switched its motor off' : 'changed mode';
      return [await this._holdFreeJoints(free.stops, `Free move ended: ${gone.label} ${why}. The joints still on hold where they are.`)];
    }
    const t = now();
    const deg = this.states.map((s) => s.angle ?? 0);
    const dt = t - free.last.t;
    const dps = deg.map((d, i) => (dt > 0.005 ? (d - free.last.deg[i]) / dt : 0));
    free.last = { t, deg };
    const cur = freeMoveCurrents(deg, dps, { ...free, ranges: this._ranges() });
    const events = [];
    for (const st of sts) {
      const key = st.joint.key, c = cur[key];
      if (c.ma !== free.sent[key]) {
        await this.bus.w2(st.id, ADDR_GOAL_CURRENT, encSm(currentUnits(c.ma, st.joint.sign)));
        free.sent[key] = st.forceMa = c.ma;
      }
      if (c.wall && !free.wall[key]) events.push(`${st.label} is near the end of its safe range: it pushes back.`);
      free.wall[key] = c.wall;
    }
    return events;
  }

  // ---- commands ----
  _units(ma) { return Math.max(1, Math.round(ma / MA_PER_UNIT)); }

  async _zeroCommand(st) {
    if (st.mode === MODE_SPEED) {
      st.speedDps = 0;
      await this.bus.moveBlock(st.id, ACC, 0, this._units(st.strengthMa), 0);
    } else if (st.mode === MODE_CURRENT) {
      st.forceMa = 0;
      await this.bus.w2(st.id, ADDR_GOAL_CURRENT, 0);
    }
  }

  /**
   * Emergency stop: motor power off everywhere (broadcast, then each servo to be sure).
   * Does not wait for the task that is running: the messages jump to the front of the queue.
   */
  async stopAll() {
    this.stops += 1;
    this.free = this.play = this.grip = this.squeezing = this.jog = this.gmeas = null;
    for (const st of this.states) {
      st.speedDps = st.forceMa = 0;
      st.torque = false;
    }
    const sends = [this.bus.w1(BROADCAST_ID, ADDR_TORQUE, 0, true)];
    for (const st of this.states) if (st.online) sends.push(this.bus.w1(st.id, ADDR_TORQUE, 0, true));
    await Promise.all(sends);
    for (const st of this.states) st.torque = false;
  }

  setMode(st, mode) { return this.lock.run(() => this._setMode(st, mode)); }

  /** Changing mode always switches the motor off first, so nothing jumps. */
  async _setMode(st, mode) {
    await this.bus.w1(st.id, ADDR_TORQUE, 0);
    st.torque = false;
    const ok = await this.bus.w1(st.id, ADDR_MODE, mode);
    if (ok) st.mode = mode;
    st.speedDps = st.forceMa = 0;
    if (st.angle !== null) st.goalDeg = r1dp(st.angle);
    return ok;
  }

  hold(st, on) {
    const stops = this.stops;
    return this.lock.run(() => this._hold(st, on, stops));
  }

  async _hold(st, on, stops = this.stops) {
    if (st.joint.key === 'J4') this.squeezing = null;   // holding where it is (or relaxing) lets go
    if (!on) {
      await this.bus.w1(st.id, ADDR_TORQUE, 0);
      st.torque = false;
      return `${st.label} is relaxed (motor off).`;
    }
    if (this.stops !== stops) return `${st.label}: not switched on, because STOP was pressed.`;
    if (!(st.mode in MODE_LABELS)) await this._setMode(st, MODE_POSITION);
    const fb = await this.bus.feedback(st.id);
    if (fb === null) return `${st.label} does not answer.`;
    st.fb = fb;
    if (st.mode === MODE_POSITION) {
      st.goalDeg = r1dp(st.angle);                // hold where it is: no jump
      await this.bus.moveBlock(st.id, ACC, fb.pos, this._units(st.strengthMa), this._moveUnits(st));
    } else if (st.mode === MODE_SPEED) {
      st.speedDps = 0;
      await this.bus.moveBlock(st.id, ACC, 0, this._units(st.strengthMa), 0);
    } else {
      st.forceMa = 0;
      await this.bus.w2(st.id, ADDR_GOAL_CURRENT, 0);
    }
    if (this.stops !== stops) return `${st.label}: not switched on, because STOP was pressed.`;
    const ok = await this.bus.w1(st.id, ADDR_TORQUE, 1);
    st.torque = ok;
    return ok ? `${st.label} is holding (motor on).` : `${st.label}: could not switch the motor on.`;
  }

  _moveUnits(st) { return Math.max(1, dpsToSpeedUnits(st.moveDps)); }

  goTo(st, deg) { return this.lock.run(() => this._goTo(st, deg)); }

  /** Position mode: move to an angle, clamped to the joint's safe range. */
  async _goTo(st, deg) {
    const clamped = clamp(deg, st.minDeg, st.maxDeg);
    if (st.joint.key === 'J4') this.squeezing = null;
    st.goalDeg = r1dp(clamped);
    const note = clamped === deg ? '' : ` (limited to the safe range ${sgn(st.minDeg, 0)}..${sgn(st.maxDeg, 0)}°)`;
    if (st.mode !== MODE_POSITION || !st.torque) {
      return `Target set to ${sgn(st.goalDeg)}°${note}. Press Hold to power the motor.`;
    }
    await this.bus.moveBlock(st.id, ACC, st.posFor(clamped), this._units(st.strengthMa), this._moveUnits(st));
    return `${st.label} moving to ${sgn(st.goalDeg)}°${note}.`;
  }

  setSpeed(st, dps) { return this.lock.run(() => this._setSpeed(st, dps)); }

  async _setSpeed(st, dps) {
    dps = clamp(dps, -MAX_SPEED_DPS, MAX_SPEED_DPS);
    const units = dpsToSpeedUnits(st.joint.sign * dps);
    st.speedDps = st.joint.sign * speedUnitsToDps(units) + 0;   // what the servo can really do (+0: no -0)
    if (st.mode !== MODE_SPEED || !st.torque) {
      return `Speed set to ${sgn(st.speedDps)}°/s. Press Hold to power the motor.`;
    }
    await this.bus.moveBlock(st.id, ACC, 0, this._units(st.strengthMa), units);
    return `${st.label} spinning at ${sgn(st.speedDps)}°/s.`;
  }

  setForce(st, ma) {
    return this.lock.run(async () => {
      const cap = Math.min(MAX_FORCE_MA, st.protMa);
      ma = clamp(ma, -cap, cap);
      const units = Math.trunc(ma / MA_PER_UNIT);   // truncate: never above the cap
      st.forceMa = units * MA_PER_UNIT;
      if (st.mode !== MODE_CURRENT || !st.torque) {
        return `Force set to ${sgn(st.forceMa, 0)} mA. Press Hold to power the motor.`;
      }
      await this.bus.w2(st.id, ADDR_GOAL_CURRENT, encSm(CURRENT_SIGN * st.joint.sign * units));
      return `${st.label} pushing with ${sgn(st.forceMa, 0)} mA.`;
    });
  }

  setMoveSpeed(st, dps) {
    return this.lock.run(async () => {
      st.moveDps = clamp(dps, speedUnitsToDps(1), MAX_SPEED_DPS * 2);
      if (st.torque && st.mode === MODE_POSITION) await this._goTo(st, st.goalDeg);
      return `${st.label}: move speed ${st.moveDps.toFixed(0)}°/s.`;
    });
  }

  setStrength(st, ma) {
    return this.lock.run(async () => {
      st.strengthMa = clamp(ma, MA_PER_UNIT * 10, st.protMa);
      if (st.torque && st.mode === MODE_POSITION) await this._goTo(st, st.goalDeg);
      else if (st.torque && st.mode === MODE_SPEED) await this._setSpeed(st, st.speedDps);
      return `${st.label}: strength limit ${st.strengthMa.toFixed(0)} mA.`;
    });
  }

  /** Centre tab nudge: switch the motor on in position mode if needed, then move by d degrees. */
  nudge(st, d) {
    const stops = this.stops;
    return this.lock.run(async () => {
      if (!st.online || st.angle === null) return `${st.label} is not connected.`;
      if (st.mode !== MODE_POSITION || !st.torque) {
        await this._setMode(st, MODE_POSITION);
        const msg = await this._hold(st, true, stops);
        if (!st.torque) return msg;
      }
      st.moveDps = Math.min(st.moveDps, 20);
      return this._goTo(st, st.goalDeg + d);
    });
  }

  // ---- centring ----
  moveToCenter(st, dps = 20) {
    const stops = this.stops;
    return this.lock.run(() => this._moveToCenter(st, dps, stops));
  }

  /** Drive the servo slowly to its middle position (0 deg = upright). */
  async _moveToCenter(st, dps, stops) {
    if (this.stops !== stops) return `${st.label}: not moved, because STOP was pressed.`;
    if (st.mode !== MODE_POSITION) await this._setMode(st, MODE_POSITION);
    st.moveDps = dps;
    st.goalDeg = 0;
    await this.bus.moveBlock(st.id, ACC, CENTER, this._units(st.strengthMa), this._moveUnits(st));
    if (this.stops !== stops) return `${st.label}: not moved, because STOP was pressed.`;
    st.torque = await this.bus.w1(st.id, ADDR_TORQUE, 1);
    return `${st.label} moving to its centre (0°) at ${dps.toFixed(0)}°/s.`;
  }

  centerAll(dps = 20) {
    const stops = this.stops;
    return this.lock.run(async () => {
      const msgs = [];
      for (const st of this.states) if (st.online) msgs.push(await this._moveToCenter(st, dps, stops));
      return msgs.join(' ') || 'No joints connected.';
    });
  }

  /**
   * Make the present position the servo's new centre, saved in the servo. Resolves to [ok, message].
   *
   * The HLS map has no 'set middle' command, so this writes the position offset (address 31).
   * Neither the sign bit (bit 15 per the HLS table, bit 11 on STS servos) nor which way the offset
   * is applied has been confirmed on the HD1910M, so each candidate is written and checked against
   * the servo's own reading; the original offset is put back if none works.
   */
  centerHere(st, targetDeg = 0) {
    const stops = this.stops;
    return this.lock.run(() => this.bus.exclusive((t) => this._centerHere(st, t, stops, targetDeg)));
  }

  /** With targetDeg, the present position is made to read that angle instead of 0° (the gripper's closed end). */
  async _centerHere(st, t, stops, targetDeg = 0) {
    // runs with the cable to itself (bus.exclusive), so it talks to the transport t directly
    const sid = st.id;
    const r2 = async (a) => { const d = await t.read(sid, a, 2); return d ? u16(d) : null; };
    const w1 = (a, v) => t.write(sid, a, [v & 0xff]);
    const w2 = (a, v) => t.write(sid, a, le16(v));
    const presentPos = async () => {
      const d = await t.read(sid, ADDR_FEEDBACK, 2);
      return d ? decSm(u16(d)) : null;
    };

    const wasHolding = st.torque;
    await w1(ADDR_TORQUE, 0);
    st.torque = false;
    const orig = await r2(ADDR_OFFSET);
    if (orig === null) return [false, `${st.label} does not answer.`];
    let d, found = null;
    await w1(ADDR_LOCK, 0);
    try {
      await w2(ADDR_OFFSET, 0);
      await sleep(50);
      const pos = await presentPos();
      if (pos === null) {
        await w2(ADDR_OFFSET, orig);
        return [false, `${st.label} stopped answering; offset left unchanged.`];
      }
      const goal = CENTER + degToSteps(st.joint.sign * targetDeg);
      d = mod(pos - goal + STEPS_PER_REV / 2, STEPS_PER_REV) - STEPS_PER_REV / 2;   // -2048..2047 steps
      if (Math.abs(d) <= 1) {
        found = [0, 'none needed'];
      } else {
        const cands = [];
        for (const [v, bit] of [[d, 15], [-d, 15], [d, 11], [-d, 11]]) {
          const raw = encSm(v, bit);
          if (!cands.some((c) => c[0] === raw)) cands.push([raw, `sign bit ${bit}`]);
        }
        for (const [raw, how] of cands) {
          await w2(ADDR_OFFSET, raw);
          await sleep(50);
          const p = await presentPos();
          if (p !== null && Math.abs(st.joint.sign * degFromPos(p) - targetDeg) <= 3 * DEG_PER_STEP) {
            found = [raw, how];
            break;
          }
        }
      }
      if (found === null) {
        await w2(ADDR_OFFSET, orig);
        return [false, `${st.label}: the servo did not accept a new centre; its old setting was put back. Please report this.`];
      }
    } finally {
      await w1(ADDR_LOCK, 1);
    }
    st.goalDeg = targetDeg;
    if (wasHolding && this.stops === stops) {
      // the same as _hold(st, true), but on the transport we already have
      const pos = await presentPos();
      if (pos !== null) {
        await t.write(sid, ADDR_ACC, [ACC, ...le16(encSm(pos)), ...le16(this._units(st.strengthMa)), ...le16(encSm(this._moveUnits(st)))]);
        st.torque = await w1(ADDR_TORQUE, 1);
      }
    }
    const now = targetDeg === 0 ? 'the centre (0°)' : `${sgn(targetDeg)}°`;
    return [true, `${st.label}: this position is now ${now}. Moved the zero by ${sgn(stepsToDeg(d))}° (${found[1]}).`];
  }

  /**
   * Calibrate in the dock: the base, shoulder and elbow rest in the calibration dock, and each servo is
   * told the angle it is at there (this.dockPose: DOCK_POSE, or the arm profile's). Resolves to [ok, message].
   *
   * All three must answer, or nothing is saved. Free move and a replay end and the three motors switch off
   * (the dock holds the arm; a motor holding would push against it). The joints are saved one by one with
   * _centerHere, stopping at the first that fails or at a STOP, then read back: each must read its angle.
   * The gripper is not changed: it is set from its two ends.
   */
  centerAllHere() {
    const stops = this.stops;
    const pose = this.dockPose;
    return this.lock.run(async () => {
      const sts = DOCK_JOINTS.map((k) => this.state(k));
      const missing = sts.filter((s) => !s.online).map((s) => s.label);
      if (missing.length) return [false, `Nothing saved: ${missing.join(', ')} not connected.`];
      this.free = this.play = this.grip = this.jog = null;
      for (const s of sts) {
        await this.bus.w1(s.id, ADDR_TORQUE, 0);
        s.torque = false;
      }
      const done = [];
      const saved = () => (done.length ? ` Saved before it: ${done.join(', ')}.` : ' Nothing was saved.');
      for (const s of sts) {
        if (this.stops !== stops) return [false, `Calibrating stopped, because STOP was pressed.${saved()}`];
        const [ok, msg] = await this.bus.exclusive((t) => this._centerHere(s, t, stops, pose[s.joint.key]));
        if (!ok) return [false, `${msg}${saved()} The joints after it were not changed.`];
        done.push(s.label);
      }
      const bad = [];
      for (const s of sts) {
        const fb = await this.bus.feedback(s.id);
        if (!fb || Math.abs(s.joint.sign * degFromPos(fb.pos) - pose[s.joint.key]) > 3 * DEG_PER_STEP) bad.push(s.label);
        else s.fb = fb;
      }
      if (bad.length) {
        return [false, `Saved, but ${bad.join(', ')} do not read the right angle now. Check that the arm rests in the dock and didn't move, then calibrate again.`];
      }
      const poseTxt = sts.map((s) => `${s.joint.name.toLowerCase()} ${sgn(pose[s.joint.key], 0)}°`).join(', ');
      return [true, `Calibrated in the dock (${poseTxt}), saved in the servos. Their motors are off. To check: lift the arm out of the dock, then press Stand the arm straight up. The gripper was not changed.`];
    });
  }

  /**
   * Gripper calibration, step 1: the gripper is closed tight (by hand, motor off). This position becomes
   * GRIPPER_CLOSED_DEG, as in the simulator, and the servo's highest allowed angle. Resolves to [ok, message].
   */
  gripperClosedHere() {
    const stops = this.stops;
    return this.lock.run(async () => {
      const st = this.state('J4');
      if (!st.online) return [false, `${st.label} is not connected.`];
      this.play = this.grip = this.squeezing = this.jog = null;
      await this.bus.w1(st.id, ADDR_TORQUE, 0);
      st.torque = false;
      const [ok, msg] = await this.bus.exclusive((t) => this._centerHere(st, t, stops, GRIPPER_CLOSED_DEG));
      if (!ok) return [false, msg];
      // the open side has no limit until Save open: an old one could fence the servo in the wrong place
      const [ok2, msg2] = await this._writeSettings(st.id, { min_angle: -180, max_angle: GRIPPER_CLOSED_DEG });
      if (!ok2) return [false, `Gripper: closed is set, but saving it as the highest angle failed: ${msg2}`];
      return [true, `Gripper: closed is saved (it reads ${sgn(GRIPPER_CLOSED_DEG)}°, as in the simulator). Now open it fully by hand and press Save open.`];
    });
  }

  /**
   * Gripper calibration, step 2: the gripper is fully open (by hand, motor off). Saves the servo's lowest
   * allowed angle GRIPPER_OPEN_MARGIN_DEG short of here, and reports the travel. Resolves to [ok, message].
   */
  gripperOpenHere() {
    return this.lock.run(async () => {
      const st = this.state('J4');
      if (!st.online) return [false, `${st.label} is not connected.`];
      this.play = this.grip = this.squeezing = this.jog = null;
      await this.bus.w1(st.id, ADDR_TORQUE, 0);
      st.torque = false;
      const fb = await this.bus.feedback(st.id);
      if (!fb) return [false, `${st.label} does not answer.`];
      st.fb = fb;
      const a = st.angle;
      const travel = GRIPPER_CLOSED_DEG - a;
      if (travel < GRIPPER_TRAVEL_DEG / 2) {
        return [false, `Gripper: it reads ${sgn(r1dp(a))}°, only ${travel.toFixed(0)}° from closed. Open it fully and press Save open again. (Save closed first, with the gripper closed tight.)`];
      }
      const lo = r1dp(a + GRIPPER_OPEN_MARGIN_DEG);
      const [ok, msg] = await this._writeSettings(st.id, { min_angle: lo });
      if (!ok) return [false, `Gripper: saving the open setting failed: ${msg}`];
      const note = Math.abs(travel - GRIPPER_TRAVEL_DEG) > 10
        ? ` That is ${sgn(Math.round(travel - GRIPPER_TRAVEL_DEG))}° off the simulator's ${GRIPPER_TRAVEL_DEG.toFixed(0)}°: check that it was closed tight and is fully open.`
        : '';
      return [true, `Gripper: open is saved at ${sgn(lo)}° (${GRIPPER_OPEN_MARGIN_DEG}° short of fully open, ${sgn(r1dp(a))}°). It travels ${travel.toFixed(0)}° from closed to open.${note}`];
    });
  }

  // ---- IDs ----
  changeId(old, nw) {
    return this.lock.run(async () => {
      if (!(nw >= 1 && nw <= MAX_ID)) return [false, `ID must be between 1 and ${MAX_ID}.`];
      if (nw === old) return [false, `The servo already has ID ${nw}.`];
      if (await this.bus.ping(nw)) return [false, `Another servo already uses ID ${nw}. Give that one a different ID first.`];
      if (!(await this.bus.ping(old))) return [false, `No servo answers on ID ${old}.`];
      await this.bus.w1(old, ADDR_TORQUE, 0);
      await this.bus.w1(old, ADDR_LOCK, 0);
      await this.bus.w1(old, ADDR_ID, nw);
      await sleep(50);
      await this.bus.w1(nw, ADDR_LOCK, 1);
      const ok = (await this.bus.ping(nw)) && !(await this.bus.ping(old));
      for (const st of this.states) {   // a joint servo may have moved to or from this ID
        if ([old, nw].includes(st.id) || [old, nw].includes(st.joint.id)) {
          st.id = st.joint.id;
          st.origMode = null;
          await this._attach(st);
        }
      }
      if (ok) return [true, `Done: the servo that was ID ${old} is now ID ${nw} (saved in the servo).`];
      return [false, `ID change ${old} → ${nw} could not be confirmed. Scan the bus again.`];
    });
  }

  // ---- limits ----
  /** Narrow a joint's range (short cables, or the user's choice): saved as the servo's own angle limits, which
   *  the console keeps to as well. A side at or beyond the model's safe range is saved as no limit. Refused if
   *  the joint is outside the new range now (a holding motor would jump to it). Not for the gripper: its ends
   *  come from Save closed / Save open. -> [ok, message] */
  setLimits(st, lo, hi) {
    return this.lock.run(async () => {
      const j = st.joint;
      if (j.key === 'J4') return [false, "The gripper's ends are set on the Centre tab: Save closed, then Save open."];
      if (!st.online) return [false, `${st.label} is not connected.`];
      lo = r1dp(Math.max(lo, j.minDeg));
      hi = r1dp(Math.min(hi, j.maxDeg));
      if (!(lo < hi)) return [false, `${st.label}: the lowest angle must be below the highest.`];
      const a = st.angle;
      if (a !== null && !(a >= lo - 0.5 && a <= hi + 0.5)) {
        return [false, `${st.label} is at ${sgn(a)}°, outside ${sgn(lo)}..${sgn(hi)}°. Move it inside the new range first.`];
      }
      const [ok, msg] = await this._writeSettings(st.id, { min_angle: lo <= j.minDeg ? -180 : lo, max_angle: hi >= j.maxDeg ? 180 : hi });
      if (!ok) return [false, msg];
      if (st.range === null) return [true, `${st.label}: no limits, the full safe range ${sgn(j.minDeg, 0)}..${sgn(j.maxDeg, 0)}°. Saved in the servo.`];
      return [true, `${st.label}: allowed range now ${sgn(st.minDeg)}..${sgn(st.maxDeg)}°. Saved in the servo.`];
    });
  }

  // ---- the arm profile ----
  /** Use a profile (see checkProfile): the joints' directions and the dock's angles. Nothing is written to the
   *  servos. A joint whose direction changes is switched off first, and free move ends. -> [ok, message] */
  applyProfile(p) {
    const [clean, why] = checkProfile(p);
    if (!clean) return Promise.resolve([false, why]);
    const changes = profileChanges(this.profile, clean);
    return this.lock.run(async () => {
      for (const st of this.states) {
        const sign = clean.joints[st.joint.key].sign;
        if (sign === st.joint.sign) continue;
        this.free = this.play = this.grip = this.jog = null;
        if (st.online) await this.bus.w1(st.id, ADDR_TORQUE, 0);
        st.torque = false;
        st.speedDps = st.forceMa = 0;
        st.joint = { ...st.joint, sign };
        if (st.online) st.range = await this._servoRange(st);
        if (st.angle !== null) st.goalDeg = r1dp(st.angle);
      }
      this.dockPose = { ...clean.dock_pose };
      const { servos, ...rest } = clean;   // eslint-disable-line no-unused-vars
      this.profile = rest;
      if (!changes.length) return [true, 'Profile in use: nothing changed.'];
      return [true, `Profile in use. Changed: ${changes.join('; ')}.`];
    });
  }

  /** The profile in use, with a copy of each connected servo's calibration: its centre (the raw position
   *  offset) and every setting, as read now. */
  exportProfile() {
    return this.lock.run(async () => {
      const servos = {};
      for (const st of this.states) {
        if (!st.online) continue;
        const off = await this.bus.r2(st.id, ADDR_OFFSET);
        const sets = await this._readSettings(st.id);
        if (off !== null && sets !== null) servos[st.joint.key] = { id: st.id, offset: off, settings: sets };
      }
      const d = new Date();
      const pad = (n) => String(n).padStart(2, '0');
      const saved = `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())} ${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}`;
      return { ...this.profile, saved, servos };
    });
  }

  /** What restoreServos would change on the connected servos, in plain words. */
  servoChanges(p, centres = false) {
    return this.lock.run(async () => {
      const out = [];
      for (const [key, saved] of Object.entries(p.servos ?? {})) {
        const st = this.states.find((s) => s.joint.key === key);
        if (!st?.online) continue;
        const cur = (await this._readSettings(st.id)) ?? {};
        for (const [k, v] of Object.entries(saved.settings ?? {})) {
          if (k in SETTINGS_BY_KEY && cur[k] !== undefined && Math.abs(cur[k] - v) > 1e-6) {
            out.push(`${st.joint.name}: ${SETTINGS_BY_KEY[k].label} ${cur[k]} -> ${v}`);
          }
        }
        if (centres && Number.isInteger(saved.offset)) {
          const off = await this.bus.r2(st.id, ADDR_OFFSET);
          if (off !== null && off !== saved.offset) out.push(`${st.joint.name}: centre`);
        }
      }
      return out;
    });
  }

  /** Write a profile file's copy of the servos' calibration back into the connected servos: every setting,
   *  and with centres also each centre (only right for the very same servos). The joints written to are
   *  switched off first, and each value is read back. -> [ok, message] */
  restoreServos(p, centres = false) {
    const stops = this.stops;
    return this.lock.run(async () => {
      const done = [], bad = [];
      for (const [key, saved] of Object.entries(p.servos ?? {})) {
        const st = this.states.find((s) => s.joint.key === key);
        if (!st?.online) continue;
        if (this.stops !== stops) return [false, `Stopped, because STOP was pressed. Put back before it: ${done.join(', ') || 'nothing'}.`];
        const cur = (await this._readSettings(st.id)) ?? {};
        const sets = Object.fromEntries(Object.entries(saved.settings ?? {})
          .filter(([k, v]) => k in SETTINGS_BY_KEY && cur[k] !== undefined && Math.abs(cur[k] - v) > 1e-6));
        let off = centres && Number.isInteger(saved.offset) ? saved.offset : null;
        if (off !== null && (await this.bus.r2(st.id, ADDR_OFFSET)) === off) off = null;
        if (!Object.keys(sets).length && off === null) continue;
        this.free = this.play = this.grip = this.jog = null;
        await this.bus.w1(st.id, ADDR_TORQUE, 0);
        st.torque = false;
        let ok = true;
        if (Object.keys(sets).length) {
          [ok] = await this._writeSettings(st.id, sets);
          const back = (await this._readSettings(st.id)) ?? {};
          ok = ok && Object.entries(sets).every(([k, v]) => Math.abs((back[k] ?? 1e9) - v) < 0.2);
        }
        if (off !== null) {
          await this.bus.exclusive(async (t) => {
            await t.write(st.id, ADDR_LOCK, [0]);
            try { await t.write(st.id, ADDR_OFFSET, le16(off)); } finally { await t.write(st.id, ADDR_LOCK, [1]); }
          });
          ok = ok && (await this.bus.r2(st.id, ADDR_OFFSET)) === off;
          st.fb = (await this.bus.feedback(st.id)) ?? st.fb;
        }
        st.range = await this._servoRange(st);
        (ok ? done : bad).push(st.joint.name);
      }
      if (bad.length) return [false, `Could not put back everything in: ${bad.join(', ')}. Check the cables and try again.`];
      if (!done.length) return [true, 'The servos already hold the values in the file: nothing to write.'];
      return [true, `Put back into the servos: ${done.join(', ')}. Their motors are off.`];
    });
  }

  // ---- teach and replay ----
  /** The present pose, to add as a waypoint -> [{ J1..J4: deg }, ''] or [null, why not]. Every joint must be
   *  connected and inside its range (st.minDeg..maxDeg); within TEACH.edgeDeg past an end counts as the end.
   *  Works with the motors off and with free move on. */
  poseNow() {
    const missing = this.states.filter((st) => !st.online || !st.fb).map((st) => st.label);
    if (missing.length) return [null, `Not added: ${missing.join(', ')} not connected.`];
    const out = {};
    for (const st of this.states) {
      const a = st.angle, lo = st.minDeg, hi = st.maxDeg;
      if (!(a >= lo - TEACH.edgeDeg && a <= hi + TEACH.edgeDeg)) {
        return [null, `Not added: the ${st.joint.name.toLowerCase()} is at ${sgn(a)}°, outside its range ${sgn(lo)}..${sgn(hi)}°. Move it inside first, or change its limits on the Move tab.`];
      }
      out[st.joint.key] = r1dp(clamp(a, lo, hi)) + 0;
    }
    return [out, ''];
  }

  get playOn() { return this.play !== null; }

  /** The waypoint the replay is going to or at (index), or null. */
  get playIndex() { return this.play?.kind === 'play' ? this.play.i : null; }

  /** What the replay is doing, in plain words. */
  playStatus() {
    const p = this.play;
    if (!p) return 'Not playing.';
    if (p.kind === 'goto') return "Going slowly to the waypoint's pose.";
    const n = p.wps.length, i = p.i + 1;
    const lap = p.loop ? ` (round ${p.lap})` : '';
    if (p.phase === 'approach') return `Going slowly to waypoint 1 of ${n}, to start from there.`;
    if (p.phase === 'move') return `Moving to waypoint ${i} of ${n}${lap}.`;
    if (p.phase === 'grip') {
      const what = { open: 'Opening the gripper', close: 'Closing the gripper', grab: 'Grabbing', to: `Moving the gripper to ${sgn(p.gripTo, 0)}°` }[p.grip];
      return `${what} at waypoint ${i}${lap}.`;
    }
    const left = p.wps[p.i].pause_s - (now() - p.t);
    return `Pausing at waypoint ${i} (${Math.max(0, left).toFixed(1)} s left)${lap}.`;
  }

  /**
   * Play a taught sequence: free move ends, every motor switches on holding where it is, the arm goes slowly
   * to waypoint 1, then from waypoint to waypoint at up to speedDps. Refused if a joint is missing or a
   * waypoint is outside a joint's range. Pressed again while playing: starts again from waypoint 1.
   * -> [ok, message]
   */
  startPlay(waypoints, { speedDps = TEACH.defaultDps, loop = false } = {}) {
    return this._startPlay(waypoints.map(copyWaypoint), speedDps, loop, 'play');
  }

  /** Go to one pose (a waypoint's), slowly, the gripper included; then hold there. -> [ok, message] */
  goToPose(deg) { return this._startPlay([newWaypoint(deg)], TEACH.approachDps, false, 'goto'); }

  /** New top speed for the replay, from its next move. */
  setPlaySpeed(dps) { if (this.play) this.play.speed = clamp(dps, TEACH.minDps, TEACH.maxDps); }

  /** End the replay: every joint holds where it is. -> [ok, message] */
  stopPlay() {
    const stops = this.stops;
    return this.lock.run(async () => {
      if (!this.play) return [true, 'Nothing is playing.'];
      this.play = null;
      return [true, await this._holdAll(stops, 'Replay stopped: the joints hold where they are.')];
    });
  }

  _startPlay(wps, speed, loop, kind) {
    const stops = this.stops;
    if (!wps.length) return Promise.resolve([false, 'Add at least one waypoint first.']);
    const stopped = [false, 'Replay not started, because STOP was pressed.'];
    return this.lock.run(async () => {
      const missing = this.states.filter((st) => !st.online || !st.fb).map((st) => st.label);
      if (missing.length) return [false, `Not started: ${missing.join(', ')} not connected. Replay needs all four joints.`];
      const probs = waypointProblems(wps, this._ranges());
      if (probs.length) return [false, `Not started. ${probs[0]}${probs.length > 1 ? ` (${probs.length - 1} more like it.)` : ''}`];
      if (this.stops !== stops) return stopped;
      this.play = this.grip = this.jog = null;            // a squeeze being taught or gamepad control ends
      if (this.free) {                                    // free move ends first; the shoulder and elbow hold
        this.free = null;
        await this._holdFreeJoints(stops, '');
      }
      for (const st of this.states) {
        if (st.mode !== MODE_POSITION) await this._setMode(st, MODE_POSITION);   // motor off first
        const msg = await this._hold(st, true, stops);    // holds where it is: no jump
        if (this.stops !== stops) return stopped;
        if (!st.torque) return [false, `Not started: ${msg}`];
      }
      speed = clamp(speed, TEACH.minDps, TEACH.maxDps);
      const p = {
        kind, wps, speed, loop, stops, lap: 1, i: 0, phase: 'approach', t: now(), grip: null,
        grips: kind === 'play' && wps.some((w) => w.gripper),
      };
      p.seg = this._segment(p, Math.min(speed, TEACH.approachDps));
      this.play = p;
      if (kind === 'goto') return [true, "Going slowly to the waypoint's pose."];
      const n = wps.length;
      return [true, `Going slowly to waypoint 1 first. Then it plays ${n} waypoint${n > 1 ? 's' : ''} ${loop ? 'in a loop until you press Stop' : 'once'}, at up to ${speed.toFixed(0)}°/s.`];
    });
  }

  /** A move from where the joints are now to waypoint p.i. With gripper actions in the sequence the gripper
   *  is left out: it moves only where a waypoint opens or closes it. */
  _segment(p, dps) {
    const target = p.wps[p.i].deg;
    const keys = this.states.map((st) => st.joint.key).filter((k) => !(p.grips && k === 'J4'));
    const a = Object.fromEntries(keys.map((k) => [k, this.state(k).angle]));
    const b = Object.fromEntries(keys.map((k) => [k, target[k]]));
    return { t0: now(), T: moveTime(a, b, dps), a, b, keys: keys.filter((k) => Math.abs(b[k] - a[k]) >= 0.05), sent: {} };
  }

  /** Each moving joint's next point on the curve: a little ahead (TEACH.leadS), at the curve's speed. */
  async _sendSegment(seg, el) {
    const T = seg.T;
    for (const k of seg.keys) {
      const st = this.state(k);
      const d = seg.b[k] - seg.a[k];
      const [s] = smoothStep((el + TEACH.leadS) / T);
      const [, rate] = smoothStep(el / T);
      const q = seg.a[k] + d * s;
      const speed = Math.max(2, dpsToSpeedUnits((Math.abs(d) * rate) / T) + 1);   // at least ~9°/s: a joint that lags catches up
      const pos = st.posFor(q);
      const last = seg.sent[k];
      if (!last || last[0] !== pos || last[1] !== speed) {
        await this.bus.moveBlock(st.id, ACC, pos, this._units(st.strengthMa), speed);
        seg.sent[k] = [pos, speed];
        st.goalDeg = r1dp(q);
      }
    }
  }

  /** Every joint whose motor is on holds where it is; a gripper squeezing something keeps squeezing (holding
   *  where it is would let go of it). */
  async _holdAll(stops, msg) {
    for (const st of this.states) {
      if (st.joint.key === 'J4' && this.squeezing !== null) continue;
      if (st.online && st.torque && st.mode === MODE_POSITION) await this._hold(st, true, stops);
    }
    return msg;
  }

  // ---- squeezing: teach how hard a grab holds the object ----
  /** The gripper closes towards its closed end with at most ma: it stops on whatever is in it and keeps
   *  squeezing with that current. -> the current used (inside the grab range and the servo's protection). */
  /** Squeeze with at most ma: the gripper closes slowly with a small current until it touches the object
   *  (_squeezeStep), then presses with ma, at most gripPastDeg(ma) past the touch. Called again with a new ma:
   *  the same squeeze, stronger or weaker. -> the current used (inside the grab range and the servo's protection) */
  async _sendSqueeze(ma) {
    const st = this.state('J4');
    ma = Math.min(clampGrab(ma), st.protMa);
    if (this.squeezing === null || !this.sq) {
      this.sq = { t: now(), touch: null, base: null, goal: r1dp(st.maxDeg), closing: false, sure: false };
    }
    this.squeezing = ma;
    if (this.sq.touch !== null) {
      await this._press(ma);
      return ma;
    }
    st.goalDeg = this.sq.goal = r1dp(st.maxDeg);
    await this.bus.moveBlock(st.id, ACC, st.posFor(st.maxDeg), this._units(this.touchMa(ma)), dpsToSpeedUnits(GRIP.touchDps));
    return ma;
  }

  /** The current a squeeze closes to the touch with: the gripper's measured closing current (Centre tab), or
   *  else a small one, at most the grab's. */
  touchMa(ma) {
    const close = this.profile.gripper_close_ma;
    return close ? Math.min(close, this.state('J4').protMa) : Math.min(ma, GRIP.touchMa);
  }

  // ---- measuring the gripper's closing ----
  /** With the gripper empty: it opens, then closes slowly with each of GRIP_MEASURE.levelsMa in turn until it
   *  closes smoothly GRIP_MEASURE.tries times; that current goes into the profile (gripper_close_ma). Runs
   *  inside poll() (_gmeasStep); ends with the gripper open, holding. Nothing is written to the servo. */
  measureGripClose() {
    const stops = this.stops;
    return this.lock.run(async () => {
      const st = this.state('J4');
      if (!st.online || !st.fb) return [false, `${st.label} is not connected.`];
      if (this.play || this.jog || this.free) return [false, 'Stop the replay, the gamepad or free move first.'];
      if (this.stops !== stops) return [false, 'Not started, because STOP was pressed.'];
      this.grip = this.squeezing = this.sq = null;
      if (st.mode !== MODE_POSITION) await this._setMode(st, MODE_POSITION);   // motor off first
      if (!st.torque) {
        const msg = await this._hold(st, true, stops);
        if (!st.torque) return [false, msg];
      }
      if (this.stops !== stops) return [false, 'Not started, because STOP was pressed.'];
      this.gmeas = { level: 0, try: 0, currents: [], stops };
      await this._gmMove('open');
      return [true, 'Measuring the gripper: it opens, then closes slowly, a little harder each time, until it closes smoothly. About a minute.'];
    });
  }

  get gmeasOn() { return this.gmeas !== null; }

  async _gmMove(phase) {
    const st = this.state('J4'), gm = this.gmeas;
    const [target, ma, dps] = phase === 'open'
      ? [st.minDeg + GRIP_MEASURE.endDeg, GRIP_MEASURE.openMa, TEACH.gripDps]
      : [st.maxDeg - GRIP_MEASURE.endDeg, GRIP_MEASURE.levelsMa[gm.level], GRIP.touchDps];
    st.goalDeg = gm.goal = r1dp(target);
    Object.assign(gm, { phase, start: st.angle, best: st.angle, movedT: now(), slow: 0, cur: [] });
    await this.bus.moveBlock(st.id, ACC, st.posFor(target), this._units(Math.min(ma, st.protMa)), dpsToSpeedUnits(dps));
  }

  /** The measurement is over: the gripper opens and holds there. */
  async _gmEnd() {
    const st = this.state('J4');
    this.gmeas = null;
    st.goalDeg = r1dp(st.minDeg + GRIP_MEASURE.endDeg);
    await this.bus.moveBlock(st.id, ACC, st.posFor(st.goalDeg), this._units(st.strengthMa), dpsToSpeedUnits(TEACH.gripDps));
  }

  /** Measuring the gripper's closing, after every reading. */
  async _gmeasStep() {
    const st = this.state('J4'), gm = this.gmeas;
    if (this.stops !== gm.stops) { this.gmeas = null; return []; }
    if (!(st.online && st.torque && st.mode === MODE_POSITION) || st.angle === null) {
      this.gmeas = null;
      return ['Measuring the gripper stopped: its motor is off or its contact was lost.'];
    }
    if (st.goalDeg !== gm.goal) {
      this.gmeas = null;
      return ['Measuring the gripper stopped: the gripper was moved from elsewhere.'];
    }
    const t = now(), a = st.angle;
    if (Math.abs(a - gm.best) > 1) { gm.best = a; gm.movedT = t; }
    const arrived = Math.abs(a - gm.goal) < 2;
    const stalled = t - gm.movedT > GRIP_MEASURE.stallS;
    if (gm.phase === 'open') {
      if (arrived || stalled) await this._gmMove('close');   // stalled: its open end comes before the model's
      return [];
    }
    if (a >= gm.start + GRIP_MEASURE.edgeDeg && a <= gm.goal - GRIP_MEASURE.edgeDeg) {
      gm.cur.push(Math.abs(st.fb.current));
      if ((st.speedDpsNow ?? 0) < 0.5 * GRIP.touchDps) gm.slow += 1;
    }
    if (!(arrived || stalled)) return [];
    const ma = GRIP_MEASURE.levelsMa[gm.level];
    const reached = arrived || a >= gm.goal - GRIP_MEASURE.edgeDeg;   // fingers that meet a little early: closed
    if (reached && gm.slow === 0) {
      gm.try += 1;
      gm.currents.push(...gm.cur);
      if (gm.try < GRIP_MEASURE.tries) {
        await this._gmMove('open');
        return [`Gripper: closes smoothly with ${ma} mA (${gm.try} of ${GRIP_MEASURE.tries}).`];
      }
      const cur = [...gm.currents].sort((x, y) => x - y);
      this.profile = { ...this.profile, gripper_close_ma: ma };
      this.profileChanged = true;
      await this._gmEnd();
      return [`Gripper measured: it closes smoothly with ${ma} mA (sliding takes about ${(cur[Math.floor(cur.length / 2)] ?? 0).toFixed(0)} mA). A grab now closes with ${ma} mA to find the object.`];
    }
    const what = reached ? 'drags' : 'gets stuck';
    Object.assign(gm, { level: gm.level + 1, try: 0, currents: [] });
    if (gm.level >= GRIP_MEASURE.levelsMa.length) {
      await this._gmEnd();
      return [`Gripper: it still ${what} with ${ma} mA, the most this tries. Its rails are too stiff: look for rough spots, sand or grease them, and measure again. Nothing was changed.`];
    }
    await this._gmMove('open');
    return [`Gripper: it ${what} with ${ma} mA. Trying ${GRIP_MEASURE.levelsMa[gm.level]} mA.`];
  }

  /** Touched: squeeze with ma, to at most gripPastDeg(ma) past the touch. */
  async _press(ma) {
    const st = this.state('J4');
    const goal = Math.min(st.maxDeg, this.sq.touch + gripPastDeg(ma));
    st.goalDeg = this.sq.goal = r1dp(goal);
    this.sq.pressT = now();
    await this.bus.moveBlock(st.id, ACC, st.posFor(goal), this._units(ma), dpsToSpeedUnits(GRIP.touchDps));
  }

  /** A squeeze closing to find the object, after every reading: touched when the current rises above what
   *  closing freely takes (GRIP.touchRiseMa), or when the gripper stops short of its closed end.
   *  Then checked: a press that reaches its goal without pushing on anything touched nothing (the gripper
   *  only caught for a moment): it closes on from there to find the object. */
  async _squeezeStep() {
    const st = this.state('J4'), sq = this.sq;
    if (this.squeezing === null || !(st.online && st.torque && st.mode === MODE_POSITION) || st.goalDeg !== sq.goal) {
      this.sq = null;                              // it ended, or the gripper was moved from elsewhere
      return;
    }
    const cur = st.fb ? Math.abs(st.fb.current) : 0, v = Math.abs(st.speedDpsNow ?? 0);
    if (sq.touch !== null) {
      if (sq.sure || now() - sq.pressT < 0.4 || v >= 1) return;
      const pushing = cur >= (sq.base ?? 0) + GRIP.touchRiseMa;
      if (Math.abs(st.angle - sq.goal) <= GRIP.goalTolDeg && !pushing && st.maxDeg - st.angle > TEACH.heldDeg) {
        Object.assign(sq, { t: now(), touch: null, hits: 0, closing: false });   // nothing there: close on
        await this._sendSqueeze(this.squeezing);
      } else {
        sq.sure = true;
      }
      return;
    }
    const el = now() - sq.t;
    if (el < 0.3 || st.maxDeg - st.angle <= TEACH.heldDeg) return;   // starting, or closed: nothing (thick enough) in it
    const closing = (st.speedDpsNow ?? 0) * (st.maxDeg >= st.minDeg ? 1 : -1);   // °/s towards closed
    if (closing >= 0.5 * GRIP.touchDps) sq.closing = true;   // seen closing: a stop from now on is a touch, not the turn round
    const slowed = v < 0.5 * GRIP.touchDps;
    const rise = sq.base !== null && cur >= sq.base + GRIP.touchRiseMa && slowed;
    if (rise || (v < 1 && el > 0.5 && (sq.closing || el > GRIP.stillS))) {
      sq.hits = (sq.hits ?? 0) + 1;                // two readings in a row: one slow reading is not a touch
      if (sq.hits >= 2) {
        sq.touch = st.angle;
        await this._press(this.squeezing);
      }
      return;
    }
    sq.hits = 0;
    if (closing >= 0.5 * GRIP.touchDps) sq.base = sq.base === null ? cur : 0.8 * sq.base + 0.2 * cur;   // closing freely: what that takes
  }

  /** The squeeze has found the object (or it is not closing to find it). */
  get squeezeTouched() { return !this.sq || (this.sq.touch !== null && this.sq.sure); }

  /** Teach a grab: with the object in the gripper, close on it and keep squeezing with ma. The motor switches
   *  on holding where it is first. setSqueeze changes how hard, live; releaseGrip opens. -> [ok, message] */
  squeeze(ma) {
    const stops = this.stops;
    return this.lock.run(async () => {
      const st = this.state('J4');
      if (!st.online || !st.fb) return [false, `${st.label} is not connected.`];
      if (this.play) return [false, 'Stop the replay first.'];
      if (this.stops !== stops) return [false, 'Not started, because STOP was pressed.'];
      if (st.mode !== MODE_POSITION) await this._setMode(st, MODE_POSITION);   // motor off first
      if (!st.torque) {
        const msg = await this._hold(st, true, stops);
        if (!st.torque) return [false, msg];
      }
      if (this.stops !== stops) return [false, 'Not started, because STOP was pressed.'];
      ma = await this._sendSqueeze(ma);
      if (this.jog) delete this.jog.target.J4;            // the squeeze moves the gripper now, not the gamepad
      this.grip = { t: now(), said: null };
      const tip = this.profile.gripper_close_ma ? '' : " Tip: measure the gripper's closing on tab 2 · Centre, so a stiff spot isn't taken for an object.";
      return [true, `Squeezing: the gripper closes gently until it touches the object, then squeezes with up to ${ma.toFixed(0)} mA, only a little further.${tip}`];
    });
  }

  /** A new squeeze strength while teaching a grab, at once. */
  setSqueeze(ma) {
    const stops = this.stops;
    return this.lock.run(async () => {
      if (this.grip && this.stops === stops) await this._sendSqueeze(ma);
    });
  }

  /** Let go: the gripper opens to its open end. -> [ok, message] */
  releaseGrip() {
    return this.lock.run(async () => {
      const st = this.state('J4');
      this.grip = this.squeezing = null;
      if (this.jog) delete this.jog.target.J4;
      if (!(st.online && st.torque && st.mode === MODE_POSITION)) return [false, "The gripper's motor is off: open it by hand."];
      st.goalDeg = r1dp(st.minDeg);
      await this.bus.moveBlock(st.id, ACC, st.posFor(st.minDeg), this._units(st.strengthMa), dpsToSpeedUnits(TEACH.gripDps));
      return [true, 'Opening the gripper.'];
    });
  }

  get squeezeOn() { return this.grip !== null; }

  /** While teaching or doing a squeeze: 'held' (it holds something), 'empty' (closed on nothing), or null. */
  get gripHeld() { return this.grip ? this.grip.said : null; }

  // ---- gamepad control ----
  get jogOn() { return this.jog !== null; }

  /** Gamepad control: free move and a replay end, every motor switches on holding where it is, then
   *  setJogTarget moves the joints. Needs all four joints. who names the control in the messages (the
   *  Point tab streams through this too). -> [ok, message] */
  startJog(who = 'Gamepad control') {
    const stops = this.stops;
    const stopped = [false, `${who} not started, because STOP was pressed.`];
    return this.lock.run(async () => {
      const missing = this.states.filter((st) => !st.online || !st.fb).map((st) => st.label);
      if (missing.length) return [false, `Not started: ${missing.join(', ')} not connected. ${who} needs all four joints.`];
      if (this.stops !== stops) return stopped;
      this.play = this.grip = null;
      if (this.free) {                                    // free move ends first; the shoulder and elbow hold
        this.free = null;
        await this._holdFreeJoints(stops, '');
      }
      for (const st of this.states) {
        if (st.mode !== MODE_POSITION) await this._setMode(st, MODE_POSITION);   // motor off first
        if (st.joint.key === 'J4' && st.torque && this.squeezing !== null) continue;   // keeps squeezing
        const msg = await this._hold(st, true, stops);    // holds where it is: no jump
        if (this.stops !== stops) return stopped;
        if (!st.torque) return [false, `Not started: ${msg}`];
      }
      this.jog = { target: {}, sent: {}, stops, who };
      return [true, `${who} on: every motor holds where it is.`];
    });
  }

  /** New targets for some joints ({ key: angle }, the model's direction), kept inside each joint's range.
   *  poll() sends them. A target for the gripper ends a squeeze. */
  setJogTarget(deg) {
    if (!this.jog) return;
    for (const [k, v] of Object.entries(deg)) {
      const st = this.state(k);
      this.jog.target[k] = clamp(Number(v), st.minDeg, st.maxDeg);
      if (k === 'J4') this.grip = this.squeezing = null;
    }
  }

  /** End gamepad control: every joint holds where it is (a squeezing gripper keeps squeezing). */
  stopJog(msg = 'Gamepad control off: the joints hold where they are.') {
    const stops = this.stops;
    return this.lock.run(async () => {
      if (!this.jog) return [true, 'Nothing to stop: no control is on.'];
      this.jog = null;
      return [true, await this._holdAll(stops, msg)];
    });
  }

  /** Gamepad control, after every reading: each joint is sent its target. */
  async _jogStep() {
    const j = this.jog;
    if (this.stops !== j.stops) { this.jog = null; return []; }
    const bad = this.states.find((st) => !st.online || !st.torque || st.mode !== MODE_POSITION);
    if (bad) {
      this.jog = null;
      const why = !bad.online ? 'lost contact' : !bad.torque ? 'switched its motor off' : 'changed mode';
      return [await this._holdAll(j.stops, `${j.who} ended: ${bad.label} ${why}. The joints still on hold where they are.`)];
    }
    const units = dpsToSpeedUnits(JOG_DPS);
    for (const [k, deg] of Object.entries(j.target)) {
      const st = this.state(k);
      const pos = st.posFor(deg);
      if (j.sent[k] !== pos) {
        await this.bus.moveBlock(st.id, ACC, pos, this._units(st.strengthMa), units);
        j.sent[k] = pos;
        st.goalDeg = r1dp(deg);
      }
    }
    return [];
  }

  /** While teaching a grab: what the gripper is doing, in plain words. */
  gripStatus() {
    if (!this.grip) return '';
    const st = this.state('J4'), said = this.grip.said;
    if (said === null) return 'Closing…';
    if (said === 'held') {
      const f = st.fb;
      const use = f && this.squeezing ? ` Using ${Math.abs(f.current).toFixed(0)} of ${this.squeezing.toFixed(0)} mA now.` : '';
      return `Holding something at ${sgn(st.angle, 0)}°.${use}`;
    }
    return 'Closed all the way: nothing between the fingers.';
  }

  /** Teaching a grab, after every reading: say once when the gripper holds something or closes empty. */
  _gripStep() {
    const st = this.state('J4'), g = this.grip;
    if (!(st.online && st.torque && st.mode === MODE_POSITION)) {
      this.grip = this.squeezing = null;
      return ["The squeeze ended: the gripper's motor is off or its contact was lost."];
    }
    if (!this.sq || st.goalDeg !== this.sq.goal) { this.grip = null; return []; }   // moved from elsewhere (tab 3, Go here…)
    if (!this.squeezeTouched && st.maxDeg - st.angle > TEACH.heldDeg) return [];    // still closing to find the object
    const moving = Math.abs(st.speedDpsNow ?? 0) >= 1;
    if (moving) g.said = null;                    // it moves again (the object slipped or was taken out)
    if (now() - g.t < 0.5 || moving) return [];
    const state = st.maxDeg - st.angle > TEACH.heldDeg ? 'held' : 'empty';
    if (state === g.said) return [];
    g.said = state;
    if (state === 'held') {
      return [`The gripper holds something at ${sgn(st.angle, 0)}°, squeezing with up to ${this.squeezing.toFixed(0)} mA. Change the strength until it holds firmly without crushing it.`];
    }
    return ['The gripper closed all the way: nothing between the fingers.'];
  }

  /** A joint that is `off` degrees from its waypoint stands still there without pushing hard: friction in its
   *  gears holds it, nothing is in its way. */
  _stoppedShort(key, off) {
    const st = this.state(key);
    return off <= TEACH.shortDeg && Math.abs(st.speedDpsNow ?? 0) < 2
      && Math.abs(st.fb.current) < STUCK.share * st.strengthMa;
  }

  /** One replay update, after every reading (~20 a second). */
  async _playStep() {
    const p = this.play;
    if (this.stops !== p.stops) { this.play = null; return []; }
    const bad = this.states.find((st) => !st.online || !st.torque || st.mode !== MODE_POSITION);
    if (bad) {
      this.play = null;
      const why = !bad.online ? 'lost contact' : !bad.torque ? 'switched its motor off' : 'changed mode';
      return [await this._holdAll(p.stops, `Replay ended: ${bad.label} ${why}. The joints still on hold where they are.`)];
    }
    const t = now();
    if (p.phase === 'approach' || p.phase === 'move') {
      const seg = p.seg;
      const el = t - seg.t0;
      if (seg.T > 0) await this._sendSegment(seg, el);
      if (el < seg.T) return [];
      let worst = null, off = 0, short = true;
      for (const k of seg.keys) {
        if (k === 'J4') continue;
        const e = Math.abs(this.state(k).angle - seg.b[k]);
        if (e > off) { off = e; worst = k; }
        if (e > TEACH.arriveDeg && !this._stoppedShort(k, e)) short = false;
      }
      if (worst !== null && off > TEACH.arriveDeg && !seg.short) {
        if (el <= seg.T + TEACH.lateS) return [];
        const st = this.state(worst), name = st.joint.name.toLowerCase();
        const where = p.kind === 'goto' ? 'the pose' : `waypoint ${p.i + 1}`;
        if (short) {
          seg.short = true;                        // close enough: the next reading carries on
          return p.lap === 1 ? [`The ${name} stopped ${off.toFixed(1)}° short of ${where} (friction in its gears). Carrying on.`] : [];
        }
        this.play = null;
        return [await this._holdAll(p.stops, `Replay stopped: the ${name} did not reach ${where} (it is ${off.toFixed(1)}° away, using ${Math.abs(st.fb.current).toFixed(0)} of the ${st.strengthMa.toFixed(0)} mA it is allowed). Something may be in the way, or its strength limit (tab 3) is too low. The joints hold where they are.`)];
      }
      const wp = p.wps[p.i];
      if (p.kind === 'play' && wp.gripper) {
        const st = this.state('J4'), act = wp.gripper;
        const to = { open: st.minDeg, close: st.maxDeg, grab: st.maxDeg, to: clamp(wp.deg.J4, st.minDeg, st.maxDeg) }[act];
        Object.assign(p, { phase: 'grip', grip: act, t, gripTo: to });
        if (act === 'grab') {
          await this._sendSqueeze(wp.grab_ma ?? TEACH.grabMa);
        } else {
          this.squeezing = null;
          st.goalDeg = to;
          await this.bus.moveBlock(st.id, ACC, st.posFor(to), this._units(st.strengthMa), dpsToSpeedUnits(TEACH.gripDps));
        }
        return [];
      }
      Object.assign(p, { phase: 'pause', t });
    }
    if (p.phase === 'grip') {
      const st = this.state('J4');
      const el = t - p.t;
      const stuck = el > 0.5 && Math.abs(st.speedDpsNow ?? 0) < 1     // closed on something
        && (p.grip !== 'grab' || this.squeezeTouched);                 // a grab: once it found the object
      if (Math.abs(st.angle - p.gripTo) > TEACH.arriveDeg && !stuck && el < TEACH.gripTimeoutS) return [];
      Object.assign(p, { phase: 'pause', t });
      if (p.grip === 'grab') {
        const n = p.i + 1;
        if (p.gripTo - st.angle > TEACH.heldDeg) {
          return p.lap === 1 ? [`Waypoint ${n}: the gripper holds something, at ${sgn(st.angle, 0)}°.`] : [];
        }
        return [`Waypoint ${n}: the gripper closed without holding anything.`];
      }
    }
    if (p.phase === 'pause') {
      if (t - p.t < p.wps[p.i].pause_s) return [];
      if (p.kind === 'goto') {
        this.play = null;
        return ["Arrived: the arm holds at the waypoint's pose."];
      }
      if (p.i + 1 >= p.wps.length) {
        if (!p.loop) {
          this.play = null;
          return [`Replay finished: the arm holds at waypoint ${p.wps.length}.`];
        }
        p.lap += 1;
      }
      p.i = (p.i + 1) % p.wps.length;
      p.phase = 'move';
      p.seg = this._segment(p, p.speed);
    }
    return [];
  }

  // ---- settings ----
  readSettings(sid) { return this.lock.run(() => this._readSettings(sid)); }

  async _readSettings(sid) {
    const d = await this.bus.read(sid, 0, 40);
    if (d === null) return null;
    const out = {};
    for (const s of SETTINGS) out[s.key] = s.toUser(s.size === 1 ? d[s.addr] : u16(d, s.addr));
    if (this._sign(sid) < 0) {   // a reversed joint: the servo's highest angle is the arm's lowest
      [out.min_angle, out.max_angle] = [-out.max_angle + 0, -out.min_angle + 0];
    }
    return out;
  }

  _sign(sid) { return this.states.find((s) => s.id === sid)?.joint.sign ?? 1; }

  /** values: { key: user value }. Resolves to [ok, message]. */
  writeSettings(sid, values) { return this.lock.run(() => this._writeSettings(sid, values)); }

  async _writeSettings(sid, values) {
    {
      const writes = [], live = [];
      let toServo = values;
      if (this._sign(sid) < 0) {
        const flip = { min_angle: 'max_angle', max_angle: 'min_angle' };
        toServo = Object.fromEntries(Object.entries(values).map(([k, v]) => (k in flip ? [flip[k], -v + 0] : [k, v])));
      }
      for (const [key, value] of Object.entries(toServo)) {
        const s = SETTINGS_BY_KEY[key];
        if (!(value >= s.lo && value <= s.hi)) return [false, `${s.label}: ${value} is outside ${s.lo}..${s.hi} ${s.unit}.`];
        const raw = s.toRaw(value);
        const data = s.size === 1 ? [raw & 0xff] : le16(raw);
        writes.push([s.addr, data]);
        if (s.also !== null) writes.push([s.also, data]);
        if (s.live !== null) live.push([s.live, data]);
      }
      if ('min_angle' in values || 'max_angle' in values) {
        const cur = (await this._readSettings(sid)) ?? {};
        const lo = values.min_angle ?? cur.min_angle, hi = values.max_angle ?? cur.max_angle;
        if (lo !== undefined && hi !== undefined && lo >= hi) return [false, 'The lowest angle must be below the highest angle.'];
      }
      let ok = await this.bus.writeEeprom(sid, writes);
      for (const [addr, data] of live) ok = (await this.bus.write(sid, addr, data)) && ok;
      for (const st of this.states) {
        if (st.id === sid && 'prot_current' in values) {
          st.protMa = values.prot_current;
          st.strengthMa = Math.min(st.strengthMa, st.protMa);
        }
        if (st.id === sid && st.online && ('min_angle' in values || 'max_angle' in values)) {
          st.range = await this._servoRange(st);   // the console keeps to the new limits at once
        }
      }
      const names = Object.keys(values).map((k) => SETTINGS_BY_KEY[k].label).join(', ');
      return [ok, ok ? `Saved to servo ID ${sid}: ${names}.` : `Some writes to ID ${sid} failed.`];
    }
  }

  // ---- recording (kept in memory; the page downloads it as a CSV file) ----
  startRecording() {
    const ts = new Date().toISOString().replace(/[-:]/g, '').replace('T', '_').slice(0, 15);
    this.rec = {
      name: `roboarm_log_${ts}.csv`,
      rows: [['time_s', 'joint', 'id', 'mode', 'motor_on', 'angle_deg', 'speed_dps', 'current_mA', 'load_pct',
        'voltage_V', 'temperature_C', 'status']],
    };
    return this.rec.name;
  }

  /** Resolves to { name, csv, samples } or null if nothing was being recorded. */
  stopRecording() {
    const r = this.rec;
    this.rec = null;
    if (!r) return null;
    return { name: r.name, csv: r.rows.map((row) => row.join(',')).join('\n') + '\n', samples: r.rows.length - 1 };
  }

  _record() {
    const t = (now() - this.t0).toFixed(3);
    for (const st of this.states) {
      const f = st.fb;
      if (st.online && f) {
        this.rec.rows.push([t, st.joint.key, st.id, st.mode, Number(st.torque), st.angle.toFixed(2),
          st.speedDpsNow.toFixed(1), f.current.toFixed(0), f.load.toFixed(1), f.volt.toFixed(1), f.temp, f.status]);
      }
    }
  }

  // ---- shutdown ----
  shutdown(relax) {
    this.free = this.play = this.grip = this.jog = null;
    return this.lock.run(async () => {
      if (!relax) return;
      for (const st of this.states) {
        if (st.online) {
          await this.bus.w1(st.id, ADDR_TORQUE, 0);
          st.torque = false;
          if (st.origMode !== null && st.origMode !== st.mode) await this.bus.w1(st.id, ADDR_MODE, st.origMode);
        }
      }
    });
  }
}
