// The Move tab: every joint on screen at once, each with its own motor switch, mode buttons and slider.
//
// - Angle: the slider is the target angle. With the motor off it follows the joint (moved by hand),
//   and can't be dragged: switch the motor on first, so nothing moves by surprise.
// - Speed: the slider is a joystick. Hold it to spin; let go and it springs back to 0 (stop).
// - Force: the slider is the push. It stays until you press Stop or move it back to 0.
//
// Mouse: click a row to select it, wheel over a slider to nudge it (Shift = big steps),
// double-click a slider to go to 0. Keys: see handleKey() and the shortcuts dialog in index.html.
//
// While a slider is dragged, only the latest value is sent: a new command goes out as soon as the
// previous one is done, so the cable never queues up stale targets.
import { JOINTS, MAX_FORCE_MA, MAX_SPEED_DPS } from './arm.js';
import { MODE_CURRENT, MODE_POSITION, MODE_SPEED, statusProblems } from './hd1910.js';

const MODES = [
  { mode: MODE_POSITION, label: 'Angle', unit: '°', step: 0.5, small: 1, big: 10,
    hint: 'Drag the slider, or type an angle (0 = upright). The dot under the slider is where the joint is now.' },
  { mode: MODE_SPEED, label: 'Speed', unit: '°/s', step: 1, small: 5, big: 20,
    hint: 'Hold the slider to spin, further = faster; let go to stop. The joint also stops by itself at the end of its safe range.' },
  { mode: MODE_CURRENT, label: 'Force', unit: 'mA', step: 10, small: 50, big: 200,
    hint: 'The joint pushes until something stops it, and keeps pushing until you press Stop. It stops by itself at the end of its safe range.' },
];
const MODE_BY_ID = Object.fromEntries(MODES.map((m) => [m.mode, m]));
const QUIET_MS = 700;
const MODE_KEYS = { KeyA: MODE_POSITION, KeyS: MODE_SPEED, KeyF: MODE_CURRENT };          // after the user touches a control, the page leaves it alone this long

const $ = (sel, root) => root.querySelector(sel);
const sgn = (x, d = 1) => `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(d)}`;
const fmt = (v, m) => (m.mode === MODE_CURRENT ? sgn(v, 0) : sgn(v, m.mode === MODE_SPEED ? 0 : 1));

/** Calls fn with the newest value only, one call at a time. */
function latestOnly(fn) {
  let pending = null, busy = false;
  return async (v) => {
    pending = { v };
    if (busy) return;
    busy = true;
    try {
      while (pending) {
        const { v: x } = pending;
        pending = null;
        await fn(x);
      }
    } finally {
      busy = false;
    }
  };
}

const fmtDeg = (x) => `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(1)}°`;

export function createMovePanel({ root, getArm, run, say, ask, showKeys }) {
  const rows = {};       // key -> { el, sendSlider, touched, dragging }
  let sel = 0;           // selected joint (index): the one the keys act on

  root.innerHTML = `
    <div class="move-toolbar">
      <div role="group">
        <button class="ok" data-all="hold" title="Shift+H">Hold all</button>
        <button class="secondary" data-all="relax" title="Shift+R">Relax all</button>
        <button class="secondary outline" data-all="center" title="Shift+C">Stand straight up (all to 0°)</button>
      </div>
      <small class="muted">Click a joint or press <kbd>1</kbd>–<kbd>4</kbd>, then <kbd>←</kbd> <kbd>→</kbd> to move it.
        <kbd>Space</kbd> stops everything. <a href="#" data-act="keys">All shortcuts <kbd>?</kbd></a></small>
    </div>
    ${JOINTS.map((j, i) => `
    <article class="jrow" data-key="${j.key}">
      <div class="jhead">
        <div class="jname"><span class="jnum">${i + 1}</span><div><strong>${j.name}</strong><small>${j.role}</small></div></div>
        <label class="motor" title="H = hold (motor on), R = relax"><input type="checkbox" role="switch" data-act="motor"><span>Motor off</span></label>
        <div role="group" class="modes">
          ${MODES.map((m) => `<button class="secondary outline" data-mode="${m.mode}" title="key ${m.label[0]}">${m.label}</button>`).join('')}
        </div>
        <div class="jnow"><span class="big">—</span><small class="target"></small></div>
        <span class="hdot" title="not connected"></span>
      </div>
      <div class="jslider">
        <span class="lim lo"></span>
        <div class="slider-wrap">
          <input type="range" aria-label="${j.name}" title="Drag, or use the mouse wheel. Double-click: back to 0.">
          <span class="zero"></span>
          <span class="now" hidden></span>
        </div>
        <span class="lim hi"></span>
        <div class="jctl">
        <form class="fine" role="group">
          <button type="button" class="secondary outline" data-step="-1" aria-label="less" title="←  (Shift+← big step)">−</button>
          <input type="number" step="any" aria-label="${j.name} value">
          <button type="button" class="secondary outline" data-step="1" aria-label="more" title="→  (Shift+→ big step)">+</button>
        </form>
        <button class="secondary stopj" data-act="zero" title="key 0">Stop</button>
        <button class="secondary outline centrej" data-act="centre" title="key C: go to 0°">0°</button>
        </div>
      </div>
      <div class="jfoot">
        <span class="facts"></span>
        <details class="tune">
          <summary>Move speed &amp; strength</summary>
          <label>Move speed <strong class="ms-val"></strong>
            <input type="range" data-tune="speed" min="5" max="${MAX_SPEED_DPS * 2}" step="5"></label>
          <label>Strength limit <strong class="st-val"></strong>
            <input type="range" data-tune="strength" min="100" step="50"></label>
        </details>
        <details class="tune limits">
          <summary>Limits</summary>
          ${j.key === 'J4'
    ? `<small>The gripper's two ends are set on tab 2 · Centre: <strong>Save closed</strong>, then <strong>Save open</strong>.</small>`
    : `<small class="lim-now"></small>
          <small>Short cable, or something in the way? Move the joint to the furthest it may go, then press:</small>
          <div role="group">
            <button class="secondary outline" data-lim="lo-here">Lowest = here</button>
            <button class="secondary outline" data-lim="hi-here">Highest = here</button>
          </div>
          <small>Or type them (degrees, 0 = straight up):</small>
          <div class="lim-type">
            <label>lowest <input type="number" step="0.1" data-lim-in="lo"></label>
            <label>highest <input type="number" step="0.1" data-lim-in="hi"></label>
            <button class="warning" data-lim="save">Save</button>
            <button class="secondary outline" data-lim="clear">No limits</button>
          </div>`}
        </details>
      </div>
      <p class="hint"></p>
    </article>`).join('')}`;

  const arm = () => getArm();
  const stateOf = (key) => arm().state(key);
  const modeOf = (st) => MODE_BY_ID[st.mode];

  function command(st, v) {
    const a = arm();
    if (st.mode === MODE_POSITION) return a.goTo(st, v);
    if (st.mode === MODE_SPEED) return a.setSpeed(st, v);
    if (st.mode === MODE_CURRENT) return a.setForce(st, v);
    return Promise.resolve('Pick Angle, Speed or Force first.');
  }

  function forceCap(st) { return Math.min(MAX_FORCE_MA, st.protMa); }

  /** Slider range and step for the joint's mode. */
  function configure(row, st) {
    const m = modeOf(st);
    const s = $('input[type=range]', row.el);
    const num = $('.fine input', row.el);
    let lo = -1, hi = 1;
    if (st.mode === MODE_POSITION) { lo = st.minDeg; hi = st.maxDeg; }
    else if (st.mode === MODE_SPEED) { lo = -MAX_SPEED_DPS; hi = MAX_SPEED_DPS; }
    else if (st.mode === MODE_CURRENT) { hi = forceCap(st); lo = -hi; }
    const key = `${st.mode}:${lo}:${hi}`;
    if (row.configured === key) return;
    row.configured = key;
    for (const el of [s, num]) { el.min = lo; el.max = hi; el.step = m?.step ?? 1; }
    // the gripper's angle ends are its two ends: say which is which
    const grip = st.joint.key === 'J4' && st.mode === MODE_POSITION;
    $('.lim.lo', row.el).textContent = m ? `${grip ? 'open ' : ''}${fmt(lo, m)}${m.unit}` : '';
    $('.lim.hi', row.el).textContent = m ? `${grip ? 'closed ' : ''}${fmt(hi, m)}${m.unit}` : '';
    $('.zero', row.el).style.setProperty('--p', (0 - lo) / (hi - lo));
    $('.hint', row.el).textContent = m ? m.hint : 'Pick Angle, Speed or Force to move this joint.';
  }

  /** The value the controls should show when the user isn't touching them. */
  function shownValue(st) {
    if (st.mode === MODE_POSITION) return st.torque ? st.goalDeg : (st.angle ?? 0);
    if (st.mode === MODE_SPEED) return st.speedDps;
    if (st.mode === MODE_CURRENT) return st.forceMa;
    return 0;
  }

  function refresh() {
    const a = arm();
    if (!a) return;
    const t = performance.now();
    for (const st of a.states) {
      const row = rows[st.joint.key];
      const el = row.el;
      const online = st.online && st.fb;
      const m = modeOf(st);
      el.classList.toggle('offline', !online);
      el.classList.toggle('on', Boolean(online && st.torque));
      configure(row, st);

      // header
      const sw = $('[data-act=motor]', el);
      sw.disabled = !online;
      if (t - row.switchTouched > QUIET_MS) sw.checked = st.torque;
      $('.motor span', el).textContent = st.torque ? 'Motor on' : 'Motor off';
      for (const b of el.querySelectorAll('[data-mode]')) {
        const active = Number(b.dataset.mode) === st.mode;
        b.classList.toggle('outline', !active);
        b.setAttribute('aria-pressed', String(active));
        b.disabled = !online;
      }
      $('.big', el).textContent = online ? `${sgn(st.angle)}°` : '—';
      let target = '';
      if (online && st.torque && st.mode === MODE_POSITION) target = `target ${sgn(st.goalDeg)}°`;
      else if (online && st.mode === MODE_SPEED) target = `spinning ${sgn(st.speedDps, 0)}°/s`;
      else if (online && st.mode === MODE_CURRENT) target = `pushing ${sgn(st.forceMa, 0)} mA`;
      $('.target', el).textContent = target;

      // health
      const dot = $('.hdot', el);
      let problems = [];
      if (online) {
        problems = statusProblems(st.fb.status);
        if (st.fb.volt && st.fb.volt < 4.8) problems.push('supply voltage low');
        if (st.fb.temp >= 60) problems.push('getting hot');
      }
      dot.className = `hdot ${!online ? 'bad' : problems.length ? 'warn' : 'ok'}`;
      dot.title = !online ? 'not connected' : problems.join(', ') || 'OK';

      // slider and value
      const s = $('input[type=range]', el);
      const num = $('.fine input', el);
      const usable = online && m && (st.torque || st.mode !== MODE_POSITION);
      s.disabled = !usable;
      num.disabled = !usable;
      for (const b of el.querySelectorAll('.fine button, .stopj')) b.disabled = !usable;
      $('.centrej', el).disabled = !online;
      el.classList.toggle('selected', JOINTS[sel].key === st.joint.key);
      if (!row.dragging && t - row.touched > QUIET_MS) {
        const v = shownValue(st);
        s.value = v;
        if (document.activeElement !== num) num.value = m ? fmt(v, m).replace('−', '-').replace('+', '') : '';
      }
      const now = $('.now', el);
      if (online && st.mode === MODE_POSITION && st.torque) {
        now.hidden = false;
        now.style.setProperty('--p', (st.angle - Number(s.min)) / (Number(s.max) - Number(s.min)));
      } else if (online && st.mode === MODE_SPEED && st.torque) {
        now.hidden = false;
        now.style.setProperty('--p', Math.max(0, Math.min(1, (st.speedDpsNow + MAX_SPEED_DPS) / (2 * MAX_SPEED_DPS))));
      } else {
        now.hidden = true;
      }
      s.style.setProperty('--fill', (Number(s.value) - Number(s.min)) / (Number(s.max) - Number(s.min)));

      // footer
      if (!online) {
        $('.facts', el).innerHTML = `<span class="h-bad">Not connected</span> (looking for servo ID ${st.id})`;
      } else {
        const f = st.fb;
        $('.facts', el).innerHTML = `speed ${sgn(st.speedDpsNow, 0)}°/s · ${f.current.toFixed(0)} mA · effort ${sgn(f.load, 0)} % · ${f.temp} °C`
          + (problems.length ? ` · <span class="h-warn">${problems.join(', ')}</span>` : '');
      }
      $('.hint', el).classList.toggle('stuck', online && st.stuck);
      if (online && st.stuck) {
        $('.hint', el).textContent = `It can't reach ${sgn(st.goalDeg, 1)}°: it is pushing as hard as it is allowed (${st.strengthMa.toFixed(0)} mA). Raise its strength limit under Move speed & strength, or check that nothing is in its way.`;
      } else if (st.mode !== null && !(st.mode in MODE_BY_ID) && online) {
        $('.hint', el).textContent = 'This servo is in its factory mode. Pick Angle, Speed or Force, or just switch the motor on (that picks Angle).';
      } else if (online && st.mode === MODE_POSITION && !st.torque) {
        $('.hint', el).textContent = 'Switch the motor on to move this joint. The slider follows the joint while the motor is off.';
      } else if (m) {
        $('.hint', el).textContent = m.hint;
      }
      const ms = $('[data-tune=speed]', el), stg = $('[data-tune=strength]', el);
      stg.max = Math.max(100, Math.round(st.protMa / 50) * 50);
      if (t - row.tuneTouched > QUIET_MS) {
        ms.value = st.moveDps;
        stg.value = st.strengthMa;
      }
      $('.ms-val', el).textContent = `${Number(ms.value).toFixed(0)}°/s`;
      $('.st-val', el).textContent = `${Number(stg.value).toFixed(0)} mA`;
      const limNow = $('.lim-now', el);
      if (limNow) {
        limNow.textContent = st.range
          ? `Allowed now: ${fmtDeg(st.minDeg)} to ${fmtDeg(st.maxDeg)} (limited; the safe range is ${fmtDeg(st.joint.minDeg)} to ${fmtDeg(st.joint.maxDeg)}).`
          : `Allowed now: the full safe range, ${fmtDeg(st.joint.minDeg)} to ${fmtDeg(st.joint.maxDeg)}.`;
      }
    }
  }

  function select(i, { focus = false } = {}) {
    sel = Math.max(0, Math.min(JOINTS.length - 1, i));
    const row = rows[JOINTS[sel].key];
    for (const r of Object.values(rows)) r.el.classList.toggle('selected', r === row);
    row.el.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
    if (focus) {
      const s = $('input[type=range]', row.el);
      (s.disabled ? $('[data-act=motor]', row.el) : s).focus({ preventScroll: true });
    }
  }

  /** Move a joint's control by steps (small or big), as the − + buttons do. */
  function nudge(key, steps, big = false) {
    const st = stateOf(key), row = rows[key];
    const m = modeOf(st);
    if (!st.online) return say(`${st.label} is not connected.`, 'warn');
    if (!m) return say(`${st.label}: pick Angle, Speed or Force first (keys A, S, F).`, 'warn');
    if (st.mode === MODE_POSITION && !st.torque) return say(`${st.label}: switch the motor on first (key H).`, 'warn');
    const s = $('input[type=range]', row.el);
    row.touched = performance.now();
    const v = Math.max(Number(s.min), Math.min(Number(s.max), shownValue(st) + steps * (big ? m.big : m.small)));
    s.value = v;
    $('.fine input', row.el).value = v;
    return row.sendSlider(v).then(() => null);
  }

  function zero(key) {
    const x = stateOf(key);
    rows[key].touched = performance.now();
    if (x.mode === MODE_POSITION && x.angle !== null) return run(arm().goTo(x, Math.round(x.angle * 10) / 10));
    return run(command(x, 0));
  }

  async function setMode(key, mode) {
    const x = stateOf(key);
    if (x.mode === mode) return;
    if (!x.online) return say(`${x.label} is not connected.`, 'warn');
    rows[key].touched = performance.now();
    await run(arm().setMode(x, mode), () => say(`${x.label}: ${MODE_BY_ID[mode].label}. The motor is off; switch it on to start (key H).`));
  }

  async function all(what) {
    const a = arm();
    const on = a.states.filter((x) => x.online);
    if (!on.length) return say('No joints connected.', 'warn');
    if (what === 'hold') for (const x of on) await run(a.hold(x, true));
    else if (what === 'relax') for (const x of on) await run(a.hold(x, false));
    else if (what === 'center') {
      const ok = await ask('Move every joint to its centre?',
        'All four motors switch on and move slowly to 0°, so the arm stands straight up.\nMake sure nothing is in the way: lift the arm out of the dock first.', 'Move them');
      if (ok) await run(a.centerAll());
    }
  }

  // ---- events ----
  for (const j of JOINTS) {
    const el = root.querySelector(`.jrow[data-key="${j.key}"]`);
    const row = { el, touched: 0, switchTouched: 0, tuneTouched: 0, dragging: false, configured: '' };
    rows[j.key] = row;
    const st = () => stateOf(j.key);
    const s = $('input[type=range]', el);
    const num = $('.fine input', el);
    row.sendSlider = latestOnly((v) => command(st(), v));
    const touch = () => { row.touched = performance.now(); };
    const index = JOINTS.indexOf(j);
    el.addEventListener('pointerdown', () => select(index));
    el.addEventListener('focusin', () => select(index));

    // mouse wheel over the slider: nudge (Shift = big steps). Only over the slider itself, so the page still scrolls.
    s.parentElement.addEventListener('wheel', (e) => {
      if (s.disabled) return;
      e.preventDefault();
      select(index);
      nudge(j.key, e.deltaY < 0 || e.deltaX > 0 ? 1 : -1, e.shiftKey);
    }, { passive: false });
    s.addEventListener('dblclick', () => {
      if (s.disabled) return;
      touch();
      s.value = 0;
      num.value = 0;
      run(command(st(), 0));
    });

    s.addEventListener('pointerdown', () => { row.dragging = true; touch(); });
    s.addEventListener('input', () => {
      touch();
      s.style.setProperty('--fill', (Number(s.value) - Number(s.min)) / (Number(s.max) - Number(s.min)));
      num.value = s.value;
      row.sendSlider(Number(s.value));
    });
    s.addEventListener('change', () => { touch(); run(command(st(), Number(s.value))); });
    const release = () => {
      if (!row.dragging) return;
      row.dragging = false;
      touch();
      if (st().mode === MODE_SPEED && Number(s.value) !== 0) {   // joystick: let go = stop
        s.value = 0;
        num.value = 0;
        run(command(st(), 0));
      }
    };
    s.addEventListener('pointerup', release);
    s.addEventListener('pointercancel', release);
    s.addEventListener('lostpointercapture', release);

    $('.fine', el).addEventListener('submit', (e) => {
      e.preventDefault();
      const v = parseFloat(num.value);
      if (Number.isNaN(v)) return say('Type a number first.', 'warn');
      touch();
      run(command(st(), v));
      num.blur();
    });
    for (const b of el.querySelectorAll('[data-step]')) {
      b.addEventListener('click', (e) => nudge(j.key, Number(b.dataset.step), e.shiftKey));
    }
    $('.stopj', el).addEventListener('click', () => zero(j.key));
    $('.centrej', el).addEventListener('click', () => { touch(); run(arm().moveToCenter(st())); });
    $('[data-act=motor]', el).addEventListener('change', (e) => {
      row.switchTouched = performance.now();
      run(arm().hold(st(), e.target.checked));
    });
    for (const b of el.querySelectorAll('[data-mode]')) {
      b.addEventListener('click', () => setMode(j.key, Number(b.dataset.mode)));
    }
    const tuneTouch = () => { row.tuneTouched = performance.now(); };
    $('[data-tune=speed]', el).addEventListener('input', (e) => { tuneTouch(); $('.ms-val', el).textContent = `${e.target.value}°/s`; });
    $('[data-tune=speed]', el).addEventListener('change', (e) => { tuneTouch(); run(arm().setMoveSpeed(st(), Number(e.target.value))); });
    $('[data-tune=strength]', el).addEventListener('input', (e) => { tuneTouch(); $('.st-val', el).textContent = `${e.target.value} mA`; });
    $('[data-tune=strength]', el).addEventListener('change', (e) => { tuneTouch(); run(arm().setStrength(st(), Number(e.target.value))); });
    const lims = $('details.limits', el);
    const fillLimits = () => {
      if (!arm() || !$('[data-lim-in=lo]', el)) return;
      $('[data-lim-in=lo]', el).value = String(st().minDeg);
      $('[data-lim-in=hi]', el).value = String(st().maxDeg);
    };
    lims.addEventListener('toggle', () => { if (lims.open) fillLimits(); });
    lims.addEventListener('click', async (e) => {
      const what = e.target.closest('[data-lim]')?.dataset.lim;
      const s = arm() && st();
      if (!what || !s) return;
      if (!s.online) { say(`${s.label} is not connected.`, 'warn'); return; }
      let lo = s.minDeg, hi = s.maxDeg;
      const here = Math.round((s.angle ?? 0) * 10) / 10;
      if (what === 'lo-here') lo = here;
      else if (what === 'hi-here') hi = here;
      else if (what === 'clear') { lo = s.joint.minDeg; hi = s.joint.maxDeg; }
      else {
        lo = parseFloat($('[data-lim-in=lo]', el).value);
        hi = parseFloat($('[data-lim-in=hi]', el).value);
        if (Number.isNaN(lo) || Number.isNaN(hi)) { say('Type both angles first.', 'warn'); return; }
      }
      const body = what === 'clear'
        ? `${s.label} may move over its full safe range again, ${fmtDeg(s.joint.minDeg)} to ${fmtDeg(s.joint.maxDeg)}.\n`
        : `${s.label} will only move between ${fmtDeg(Math.max(lo, s.joint.minDeg))} and ${fmtDeg(Math.min(hi, s.joint.maxDeg))}. It is at ${fmtDeg(here)} now.\n`;
      if (await ask(what === 'clear' ? `Remove the limits of the ${s.joint.name.toLowerCase()}?` : `Limit the ${s.joint.name.toLowerCase()}?`,
        `${body}The console and the servo both keep to it. The setting is stored inside the servo.`, 'Save')) {
        await run(arm().setLimits(s, lo, hi));
        fillLimits();
      }
    });
  }

  root.querySelector('[data-act=keys]').addEventListener('click', (e) => { e.preventDefault(); showKeys(); });
  root.querySelector('.move-toolbar').addEventListener('click', (e) => {
    const what = e.target.closest('[data-all]')?.dataset.all;
    if (what && arm()) all(what);
  });

  return {
    refresh,
    /**
     * Keys for the Move tab. Returns true if the key was used. Space (STOP) and the tab keys are
     * handled by the page; text fields keep their own keys (the page doesn't call this then).
     */
    handleKey(e) {
      const a = arm();
      if (!a || e.ctrlKey || e.metaKey || e.altKey) return false;
      const key = JOINTS[sel].key;
      const st = stateOf(key);
      const digit = /^Digit([1-4])$/.exec(e.code);
      if (digit && !e.shiftKey) { select(Number(digit[1]) - 1, { focus: true }); return true; }
      switch (e.code) {
        case 'ArrowUp': select(sel - 1, { focus: true }); return true;
        case 'ArrowDown': select(sel + 1, { focus: true }); return true;
        case 'ArrowLeft': nudge(key, -1, e.shiftKey); return true;
        case 'ArrowRight': nudge(key, 1, e.shiftKey); return true;
        case 'PageDown': nudge(key, -1, true); return true;
        case 'PageUp': nudge(key, 1, true); return true;
        case 'Digit0': case 'Numpad0': case 'Home': zero(key); return true;
        case 'KeyH':
          if (e.shiftKey) all('hold'); else run(a.hold(st, true));
          return true;
        case 'KeyR':
          if (e.shiftKey) all('relax'); else run(a.hold(st, false));
          return true;
        case 'KeyC':
          if (e.shiftKey) all('center'); else run(a.moveToCenter(st));
          return true;
        default:
          if (e.code in MODE_KEYS && !e.shiftKey) { setMode(key, MODE_KEYS[e.code]); return true; }
          return false;
      }
    },
    reset() {
      for (const row of Object.values(rows)) {
        row.configured = '';
        row.touched = row.switchTouched = row.tuneTouched = 0;
        row.dragging = false;
        for (const d of row.el.querySelectorAll('details')) d.open = false;
      }
      select(0);
    },
  };
}
