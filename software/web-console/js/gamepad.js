// The Gamepad tab's logic, without the page: reading an Xbox-style pad (the browser's "standard" mapping),
// turning its buttons into actions (short and long presses), and moving the tip from the sticks with the
// inverse kinematics. Tested in Node; gamepad-panel.js draws the tab and talks to the arm.
import { fk, ik, violation } from './arm-ik.js';

export const PAD = {
  dead: 0.15,          // stick dead zone
  reachMm: 80,         // mm/s at full stick, normal speed: reach out / in, up / down, and table moves
  swingDps: 45,        // degrees/s at full stick: swinging the arm
  levels: [0.4, 1, 1.8],
  levelNames: ['slow', 'normal', 'fast'],
  precision: 0.2,      // LB held: this share of the speed
  holdMs: 1000,        // a long press (Menu: play; RB: remove the last waypoint)
  trigger: 0.08,       // a trigger counts as pulled past this
  openDps: 60,         // LT pulled fully: the gripper opens this fast (degrees/s)
  maxJointDps: 150,    // a step that would turn a joint faster than this is refused (near the base axis)
  strengthStep: 25,    // D-pad left / right: grab strength step (mA)
};

// standard mapping: https://w3c.github.io/gamepad/#remapping
const BUTTONS = { a: 0, b: 1, x: 2, y: 3, lb: 4, rb: 5, lt: 6, rt: 7, view: 8, menu: 9, up: 12, down: 13, left: 14, right: 15 };

/** A pad's state: sticks (up and right positive), triggers 0..1, buttons pressed. */
export function readPad(gp) {
  const ax = (i) => gp.axes[i] ?? 0;
  const btn = {};
  for (const [k, i] of Object.entries(BUTTONS)) btn[k] = !!gp.buttons[i]?.pressed;
  return {
    lx: ax(0), ly: -ax(1), rx: ax(2), ry: -ax(3),
    lt: gp.buttons[6]?.value ?? 0, rt: gp.buttons[7]?.value ?? 0, btn,
  };
}

/** A stick axis with its dead zone, then squared: fine control near the middle. */
export function shape(v) {
  const m = Math.abs(v);
  if (m < PAD.dead) return 0;
  return Math.sign(v) * ((Math.min(1, m) - PAD.dead) / (1 - PAD.dead)) ** 2;
}

/** The sticks' move command, shaped. flipLx turns the left stick's left / right the other way round (on by
 *  default: on the first real test, left / right felt backwards). */
export function stickCmd(s, { flipLx = true } = {}) {
  const lx = shape(s.lx);
  return { lx: flipLx ? -lx || 0 : lx, ly: shape(s.ly), ry: shape(s.ry) };
}

/** Buttons -> actions. Most act when pressed; Menu and RB act when let go (short press) or once held for
 *  PAD.holdMs (long press): Menu = toggle / play, RB = save / removeLast. */
export class PadButtons {
  constructor() { this.prev = {}; this.down = {}; this.fired = {}; }

  update(state, tMs) {
    const out = [];
    const b = state.btn;
    const press = (k) => b[k] && !this.prev[k];
    const PRESS = { b: 'stop', a: 'grab', x: 'open', y: 'home', view: 'mode', up: 'faster', down: 'slower', left: 'gentler', right: 'firmer' };
    if (press('b')) out.push('stop');              // first: STOP wins over anything pressed with it
    for (const [k, act] of Object.entries(PRESS)) if (k !== 'b' && press(k)) out.push(act);
    for (const [k, short, long] of [['menu', 'toggle', 'play'], ['rb', 'save', 'removeLast']]) {
      if (press(k)) { this.down[k] = tMs; this.fired[k] = false; }
      if (b[k] && !this.fired[k] && tMs - this.down[k] >= PAD.holdMs) { this.fired[k] = true; out.push(long); }
      if (!b[k] && this.prev[k] && !this.fired[k]) out.push(short);
    }
    this.prev = { ...b };
    return out;
  }
}

/** Where the tip goes from the sticks: one move per axis, so the tip slides along an edge.
 *  Crane mode: lx swings the arm (+ = anticlockwise seen from above, to your right when the arm reaches
 *  towards you), ly reaches out / in, ry raises / lowers. Table mode (you stand in front of the arm, on its
 *  +x side): ly = away from you (-x), lx = to your right (+y), ry = up. -> [{ x, y, z }, ...] */
function axisMoves(tip, cmd, dt, mode, mul) {
  // each move takes a share f (0..1) of its full step, so a step can be shortened near a straight arm
  const v = PAD.reachMm * mul * dt;
  const moves = [];
  if (mode === 'table') {
    if (cmd.ly) moves.push((p, f) => ({ ...p, x: p.x - cmd.ly * v * f }));
    if (cmd.lx) moves.push((p, f) => ({ ...p, y: p.y + cmd.lx * v * f }));
  } else {
    if (cmd.lx) {
      const w = cmd.lx * PAD.swingDps * mul * dt * Math.PI / 180;
      moves.push((p, f) => ({
        x: p.x * Math.cos(w * f) - p.y * Math.sin(w * f), y: p.x * Math.sin(w * f) + p.y * Math.cos(w * f), z: p.z,
      }));
    }
    if (cmd.ly) {
      moves.push((p, f) => {
        const r = Math.hypot(p.x, p.y), k = (r + cmd.ly * v * f) / r;
        return { x: p.x * k, y: p.y * k, z: p.z };
      });
    }
  }
  if (cmd.ry) moves.push((p, f) => ({ ...p, z: p.z + cmd.ry * v * f }));
  return moves;
}

const MIN_SHARE = 0.02;   // a step shortened below this share of its full length counts as refused

/** One step of gamepad control. state = { tip, q, elbowUp }, cmd = { lx, ly, ry } (shaped), opts = { mode,
 *  mul, ranges }. A move is kept if the tip stays in reach and the pose breaks no rule (violation) or breaks
 *  them no more than before (so a pose that starts outside the rules can move, and come back in). A step that
 *  would turn a joint faster than PAD.maxJointDps is shortened (near a straight arm the tip slows down).
 *  -> { tip, q, elbowUp, edge }: edge = a move was refused. */
export function jogStep(state, cmd, dt, { mode = 'crane', mul = 1, ranges = {} } = {}) {
  let { tip, q } = state;
  let edge = false;
  const maxDeg = PAD.maxJointDps * Math.max(dt, 1e-3);
  const turn = (to) => Math.max(...['J1', 'J2', 'J3'].map((k) => Math.abs(to[k] - q[k])));
  for (const move of axisMoves(tip, cmd, dt, mode, mul)) {
    let f = 1, cand = move(tip, 1), res = ik(cand, state.elbowUp);
    for (let i = 0; i < 4 && res.reach && turn(res.q) > maxDeg; i++) {   // too fast: shorten the step
      f *= 0.9 * maxDeg / turn(res.q);
      cand = move(tip, f);
      res = ik(cand, state.elbowUp);
    }
    const now = violation(q, ranges);
    if (!res.reach || f < MIN_SHARE || turn(res.q) > maxDeg || violation(res.q, ranges) > now + 1e-9) {
      edge = true;
      continue;
    }
    tip = cand;
    q = res.q;
  }
  return { tip, q, elbowUp: state.elbowUp, edge };
}

/** Nearly straight (elbow within 8°): the sticks can hardly move the tip from here; Y (ready pose) helps. */
export function nearlyStraight(q) { return Math.abs(q.J3) < 8; }

/** The control state for the joints' present angles. */
export function jogStart(q) {
  const qq = { J1: q.J1, J2: q.J2, J3: q.J3 };
  return { tip: fk(qq).tip, q: qq, elbowUp: qq.J3 >= 0 };
}

/** The ready pose (Y): arm leaning towards you, forearm pointing forward and a little down. */
export const READY = { J1: 0, J2: -30, J3: 90 };

/** The squeeze strength for a trigger pulled t (0..1), in PAD.strengthStep steps between lo and hi mA. */
export function triggerMa(t, lo, hi) {
  return Math.round((lo + Math.min(1, Math.max(0, t)) * (hi - lo)) / PAD.strengthStep) * PAD.strengthStep;
}
