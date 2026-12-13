// The Free move tab (issue #15): the motors carry the arm's weight, so it can be moved by hand
// and stays where it is left. The logic is in arm.js (startFreeMove, freeMoveCurrents); this file
// only draws the tab. Strength and the "push the other way" choices are remembered in the browser.
import { FREE_DEFAULT_STRENGTH, FREE_JOINTS, JOINTS, KT_NM_PER_A, gravityTorques } from './arm.js';

// v2: the servos' reversed current direction is now built in (CURRENT_SIGN), so ticks saved
// before that (v1) would reverse it a second time: they are not read.
// v3: the joints' directions (joint.sign, 2026-12-13) are built in too, and the strength starts at
// FREE_DEFAULT_STRENGTH: v2 ticks and strengths are not read either.
const STORE = 'roboarm-free-move-v3';
const DEFAULTS = { strength: FREE_DEFAULT_STRENGTH, flip: {} };
const STEP = 0.05;
const MAX_STRENGTH = 2.5;

const $ = (sel, root) => root.querySelector(sel);
const sgn = (x, d = 0) => `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(d)}`;

function load() {
  try {
    return { ...DEFAULTS, ...JSON.parse(localStorage.getItem(STORE) || '{}') };
  } catch {
    return { ...DEFAULTS };
  }
}

export function createFreePanel({ root, getArm, run, say, ask }) {
  const opts = load();
  const save = () => localStorage.setItem(STORE, JSON.stringify(opts));
  const arm = () => getArm();

  root.innerHTML = `
    <p class="intro">The motors carry the arm's weight: push it with your hand to any position, and it stays
      there when you let go. Useful to try poses and to check how far the arm reaches.</p>
    <article class="free-main">
      <label class="free-switch" title="key F">
        <input type="checkbox" role="switch" data-act="free"><strong>Free move</strong>
        <span class="free-state badge off">off</span>
      </label>
      <label class="free-strength">How much of the arm's weight the motors carry: <strong data-val></strong>
        <input type="range" data-act="strength" min="0" max="${MAX_STRENGTH * 100}" step="5" title="↑ ↓">
      </label>
      <small class="muted">Raise it until the arm stays where you leave it. Too low and it sinks;
        too high and it drifts upwards. On the first arm it needed about 150 % or more.</small>
    </article>
    <article class="notice free-warn">
      <ul>
        <li><strong>Hold the arm before you press STOP</strong> (<kbd>Space</kbd>): STOP switches every motor off, so the arm drops.</li>
        <li>Switching to another browser tab or window ends Free move: the arm then holds where it is.</li>
        <li>Near the end of its range a joint pushes back gently, so it can't fall past it.</li>
      </ul>
    </article>
    <div class="overflow-auto">
      <table class="free-joints">
        <thead><tr><th>Joint</th><th>Angle</th><th>Current needed to carry it</th><th>Motor current now</th>
          <th>What it does</th><th>Direction</th></tr></thead>
        <tbody>
          ${JOINTS.map((j) => `
          <tr data-key="${j.key}">
            <td><strong>${j.name}</strong></td>
            <td class="num" data-c="angle">—</td>
            <td class="num" data-c="need">—</td>
            <td class="num" data-c="now">—</td>
            <td data-c="does">—</td>
            <td>${FREE_JOINTS.includes(j.key)
              ? `<label title="Tick it if this joint feels heavier, not lighter, with Free move on."><input type="checkbox" data-flip="${j.key}"> Push the other way</label>`
              : ''}</td>
          </tr>`).join('')}
        </tbody>
      </table>
    </div>
    <details class="free-help">
      <summary>First time? Check each motor's direction</summary>
      <ol>
        <li>Lower the weight setting to 25 %, and hold the arm out in front with one hand.</li>
        <li>Switch Free move on. The arm should feel <strong>lighter</strong>.</li>
        <li>If the shoulder or the elbow feels <strong>heavier</strong> instead, switch Free move off, tick
          <em>Push the other way</em> for that joint, and try again.</li>
        <li>Then raise the weight setting step by step until the arm stays where you leave it (about 155 % on the first arm).</li>
      </ol>
    </details>`;

  const sw = $('[data-act=free]', root);
  const badge = $('.free-state', root);
  const slider = $('[data-act=strength]', root);
  const val = $('[data-val]', root);

  function showStrength() {
    slider.value = String(Math.round(opts.strength * 100));
    val.textContent = `${Math.round(opts.strength * 100)} %`;
  }

  function setStrength(x) {
    opts.strength = Math.max(0, Math.min(MAX_STRENGTH, Math.round(x * 100) / 100));
    save();
    showStrength();
    arm()?.setFreeMove({ strength: opts.strength });
  }

  async function toggle(on) {
    const a = arm();
    if (!a) return;
    if (on && !a.freeMoveOn) {
      const ok = await ask('Switch Free move on?',
        'Hold the arm with one hand first.\n'
        + 'The shoulder and elbow will carry the arm\'s weight; the base turns freely; the gripper stays as it is.\n'
        + 'STOP (Space) switches every motor off, and the arm drops.', 'Switch on');
      if (ok) await run(a.startFreeMove({ strength: opts.strength, flip: { ...opts.flip } }));
    } else if (!on && a.freeMoveOn) {
      await run(a.stopFreeMove());
    }
    refresh();
  }

  sw.addEventListener('change', () => toggle(sw.checked));
  slider.addEventListener('input', () => setStrength(Number(slider.value) / 100));
  root.addEventListener('change', (e) => {
    const key = e.target.dataset?.flip;
    if (!key) return;
    opts.flip[key] = e.target.checked;
    save();
    arm()?.setFreeMove({ flip: { ...opts.flip } });
    say(`${JOINTS.find((j) => j.key === key).name}: ${e.target.checked ? 'pushes the other way' : 'normal direction'} in Free move.`);
  });
  for (const key of FREE_JOINTS) $(`[data-flip=${key}]`, root).checked = Boolean(opts.flip[key]);
  showStrength();

  function refresh() {
    const a = arm();
    if (!a) return;
    const on = a.freeMoveOn;
    sw.checked = on;
    badge.textContent = on ? 'on' : 'off';
    badge.classList.toggle('off', !on);
    badge.classList.toggle('on', on);
    root.classList.toggle('free-on', on);
    const deg = a.states.map((s) => s.angle ?? 0);
    const tau = gravityTorques(deg);
    JOINTS.forEach((j, i) => {
      const st = a.states[i];
      const row = $(`tr[data-key=${j.key}]`, root);
      const cell = (c) => $(`[data-c=${c}]`, row);
      const live = st.online && st.fb;
      cell('angle').textContent = live ? `${sgn(st.angle, 1)}°` : 'not connected';
      const free = FREE_JOINTS.includes(j.key);
      cell('need').textContent = free && live ? `${sgn((tau[i] / KT_NM_PER_A) * 1000)} mA` : free ? '—' : 'none';
      cell('now').textContent = live ? `${sgn(st.currentNow)} mA` : '—';
      let does = '—';
      if (on) {
        if (j.key === 'J1') does = st.torque ? 'Holding' : 'Turns freely (motor off)';
        else if (free) does = a.free?.wall?.[j.key] ? 'Pushing back from the end of its range' : 'Carries its weight';
        else does = st.torque ? 'Holding, as before' : 'Motor off, as before';
      }
      cell('does').textContent = does;
    });
  }

  return {
    refresh,
    /** Keys on this tab: F = Free move on/off, ↑ ↓ = weight setting. Returns true if used. */
    handleKey(e) {
      if (e.code === 'KeyF' && !e.shiftKey) { toggle(!arm()?.freeMoveOn); return true; }
      if (e.key === 'ArrowUp') { setStrength(opts.strength + STEP); return true; }
      if (e.key === 'ArrowDown') { setStrength(opts.strength - STEP); return true; }
      return false;
    },
  };
}
