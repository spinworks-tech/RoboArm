// Tab 9 · Gamepad: drive the arm with an Xbox-style pad. The sticks move the gripper tip (crane or table
// mode, through the inverse kinematics), the triggers squeeze and open the gripper, and the pad rumbles when
// it gets hold of something. The maths is in gamepad.js / arm-ik.js; the arm streams the joints' target from
// poll() (Arm.startJog / setJogTarget / stopJog). Web only: the terminal console has no gamepad.
import { TEACH } from './arm.js';
import { fk } from './arm-ik.js';
import { clock, size, startRecording } from './recorder.js';
import { checkRegion, createRegionPicker } from './record-region.js';
import { PAD, PadButtons, READY, jogStart, jogStep, nearlyStraight, readPad, shape, stickCmd, triggerMa } from './gamepad.js';

const $ = (sel, root) => root.querySelector(sel);
const sgn = (x, d = 0) => `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(d)}`;

// what each control does, for the table on the tab (k = what lights up while it is used)
const CONTROLS = [
  ['Menu ☰', 'menu', 'Start / stop controlling (motors on, holding where they are). <strong>Hold 1 s: play the Teach sequence</strong>'],
  ['B (red)', 'b', '<strong>STOP all motors</strong> (the arm drops)'],
  ['Left stick ↔', 'lx', 'Crane: swing the arm left / right. Table: move the tip left / right'],
  ['Left stick ↕', 'ly', 'Crane: reach out / pull in. Table: move the tip away from you / towards you'],
  ['Right stick ↕', 'ry', 'Raise / lower the tip'],
  ['LB (hold)', 'lb', 'Precision: slow, for lining up on something'],
  ['RT', 'rt', 'Squeeze: the further you pull, the harder. Once it holds something it stays gripped: you can let go'],
  ['LT', 'lt', 'Open the gripper: the further you pull, the faster (all the way: opens fully)'],
  ['A', 'a', 'Grab in one press, at the grab strength'],
  ['X', 'x', 'Let go (open fully)'],
  ['Y', 'y', 'Go slowly to the ready pose'],
  ['RB', 'rb', 'Save this pose as a Teach waypoint (with what the gripper does). <strong>Hold 1 s: remove the last one</strong>'],
  ['D-pad ↑ ↓', 'updown', 'Speed: slow / normal / fast'],
  ['D-pad ← →', 'leftright', 'Grab strength for A: −/+ 25 mA'],
  ['View ⧉', 'view', 'Crane mode / table mode'],
];

const STRAIGHT = 'The arm is (nearly) straight, so the sticks can\'t move the tip from here. Press Y to go slowly to the ready pose first.';

export function createGamepadPanel({ root, getArm, run, say, stopAll, teach, camera }) {
  const arm = () => getArm();
  const buttons = new PadButtons();
  const c = {
    visible: false, raf: 0, last: 0, shown: 0, mode: 'crane', level: 1, grabMa: TEACH.grabMa,
    state: null, glide: null, rt: false, latched: false, held: null, ma: 0, sent: 0, pending: false,
    edgeAt: 0, buzzAt: 0, openedFull: false, pad: null, status: null, stuckS: 0,
  };
  const SAVE_KEY = 'roboarm-gamepad';
  const opts = { flipLx: true, recPart: false, recRegion: null };
  try { Object.assign(opts, JSON.parse(localStorage.getItem(SAVE_KEY) || '{}')); } catch { /* keep the defaults */ }

  root.innerHTML = `
    <p class="intro">Drive the arm with an <strong>Xbox gamepad</strong> (USB or Bluetooth, or any pad the browser
      knows). Plug it in and press any button on it, then press <strong>Menu ☰</strong> to take control: every
      motor switches on, holding where it is. The sticks move the gripper's tip; let go and the arm holds where it
      is. <strong>B</strong>, the red button, stops every motor, like Space.</p>
    <article class="pad-status">
      <div><strong data-pad>No gamepad.</strong> <span class="muted" data-rumble></span></div>
      <div data-ctrl>Not controlling.</div>
      <button data-act="toggle">Start controlling</button>
    </article>
    <div class="pad-view"></div>
    <p class="muted pad-view-note"></p>
    <article class="pad-rec">
      <strong>Record a video</strong>
      <label><input type="radio" name="pad-rec-what" value="camera" checked> Camera only</label>
      <label><input type="radio" name="pad-rec-what" value="overlay"> Camera + the simulated arm on top</label>
      <label><input type="checkbox" data-opt="recPart" ${opts.recPart ? 'checked' : ''}> Only part of the picture (privacy)</label>
      <button data-act="rec">● Record</button>
      <span data-rec-status class="muted"></span>
      <a data-rec-file hidden></a>
      <div class="rec-part" data-rec-part hidden>
        <p class="muted" data-rec-note></p>
        <div data-rec-pick></div>
      </div>
    </article>
    <div class="pad-grid">
      <article>
        <h4>Now</h4>
        <p data-tip>—</p>
        <p data-grip>—</p>
        <p>Mode: <strong data-mode></strong> · speed: <strong data-level></strong> · grab strength (A):
          <strong data-grab></strong></p>
        <p class="muted"><small>The arm has no wrist: the sticks place the tip, and the fingers always point along
          the forearm. The tip keeps above the table and away from the base; at an edge the pad bumps.</small></p>
        <label><input type="checkbox" data-opt="flipLx" ${opts.flipLx ? 'checked' : ''}> Flip the left stick's left /
          right</label>
        <p class="muted"><small>Tick or untick this if pushing the left stick left moves the arm the wrong way.</small></p>
      </article>
      <article>
        <h4>Controls</h4>
        <table class="pad-map"><tbody>
          ${CONTROLS.map(([b, k, what]) => `<tr data-k="${k}"><td><kbd>${b}</kbd></td><td>${what}</td></tr>`).join('')}
        </tbody></table>
      </article>
    </div>
    <article class="notice"><ul>
      <li>Rumble: one firm pulse = got hold of something; two quick buzzes = closed on nothing; a soft bump = edge
        (out of reach, a joint's limit, the table or the base); a long buzz = STOP.</li>
      <li>Control ends with the joints holding if the pad is unplugged, you leave this tab or the page, or a joint
        is lost or switches off. A gripper that is squeezing something keeps squeezing.</li>
      <li><strong>Crane mode</strong>: as if you sat on the arm. <strong>Table mode</strong>: as you see it,
        standing in front of the arm.</li>
    </ul></article>`;

  // ---- rumble ----
  function rumble(strong, weak, ms) {
    const act = c.pad?.vibrationActuator;
    if (act?.playEffect) act.playEffect('dual-rumble', { startDelay: 0, duration: ms, strongMagnitude: strong, weakMagnitude: weak }).catch(() => {});
  }
  const buzz = {
    got: () => rumble(1, 0.6, 140),
    missed: () => { rumble(0.5, 0.5, 70); setTimeout(() => rumble(0.5, 0.5, 70), 160); },
    edge: () => rumble(0.25, 0.15, 60),
    tick: () => rumble(0, 0.35, 40),
    long: () => rumble(1, 1, 450),
  };

  // ---- control ----
  async function toggle() {
    const a = arm();
    if (!a) return;
    if (a.jogOn) { await run(a.stopJog()); return; }
    const [ok] = await run(a.startJog());
    if (ok) {
      c.state = jogStart(Object.fromEntries(a.states.map((s) => [s.joint.key, s.angle])));
      c.glide = null;
      c.latched = a.squeezing !== null;
      c.ma = a.squeezing ?? 0;
      c.stuckS = 0;
      if (nearlyStraight(c.state.q)) say(STRAIGHT, 'warn');
    }
  }

  /** What the gripper is doing now, for a waypoint saved with RB. */
  function gripperNow(a) {
    if (a.squeezing !== null) return { gripper: 'grab', grab_ma: a.squeezing };
    const g = a.state('J4');
    if (g.online && g.fb && g.angle <= g.minDeg + 3) return { gripper: 'open' };
    return {};
  }

  function onAction(act, a) {
    if (act === 'stop') { stopAll(); buzz.long(); c.rt = c.latched = false; return; }
    if (act === 'toggle') { toggle(); return; }
    if (act === 'play') { buzz.got(); teach.playNow(); return; }
    if (act === 'save') { if (teach.addWaypoint(gripperNow(a)) !== null) buzz.tick(); return; }
    if (act === 'removeLast') { if (teach.removeLast() !== null) buzz.missed(); return; }
    if (act === 'mode') {
      c.mode = c.mode === 'crane' ? 'table' : 'crane';
      say(c.mode === 'crane' ? 'Gamepad: crane mode (left stick swings and reaches).' : 'Gamepad: table mode (left stick moves the tip as you see it).');
      buzz.tick();
      return;
    }
    if (act === 'faster' || act === 'slower') {
      c.level = Math.max(0, Math.min(PAD.levels.length - 1, c.level + (act === 'faster' ? 1 : -1)));
      buzz.tick();
      return;
    }
    if (act === 'gentler' || act === 'firmer') {
      c.grabMa = Math.max(TEACH.grabMinMa, Math.min(TEACH.grabMaxMa, c.grabMa + (act === 'firmer' ? 1 : -1) * PAD.strengthStep));
      buzz.tick();
      return;
    }
    if (!a.jogOn) return;                         // the rest needs control on (motors holding)
    if (act === 'grab') {
      c.latched = true;
      c.ma = c.grabMa;
      run(a.squeeze(c.grabMa));
    } else if (act === 'open') {
      c.latched = c.rt = false;
      run(a.releaseGrip());
    } else if (act === 'home') {
      const from = { ...c.state.q }, to = { ...READY };
      const T = Math.max(0.6, ...Object.keys(to).map((k) => Math.abs(to[k] - from[k]) / 30));
      c.glide = { from, to, t0: performance.now(), T };
      say('Gamepad: going slowly to the ready pose.');
    }
  }

  function grip(a, s, t, dt) {
    // RT: squeeze, harder the further it is pulled; latched once it holds something
    if (s.rt > PAD.trigger) {
      const ma = triggerMa((s.rt - PAD.trigger) / (1 - PAD.trigger), TEACH.grabMinMa, TEACH.grabMaxMa);
      if (!c.rt) {
        c.rt = true;
        if (!a.squeezeOn && !c.pending) {
          c.pending = true;
          c.ma = ma;
          a.squeeze(ma).then(() => { c.pending = false; }, () => { c.pending = false; });
        }
      } else if (a.squeezeOn) {
        const want = c.latched ? Math.max(ma, c.ma) : ma;    // gripped: easing the trigger doesn't loosen it
        if (Math.abs(want - c.ma) >= PAD.strengthStep && t - c.sent > 100) {
          c.ma = want;
          c.sent = t;
          a.setSqueeze(want);
        }
      }
      if (c.latched && t - c.buzzAt > 150) {                 // feel how hard it squeezes
        c.buzzAt = t;
        rumble(0, 0.15 + 0.5 * (c.ma - TEACH.grabMinMa) / (TEACH.grabMaxMa - TEACH.grabMinMa), 150);
      }
    } else if (c.rt && s.rt < PAD.trigger / 2) {
      c.rt = false;
      if (!c.latched && a.squeezeOn) run(a.hold(a.state('J4'), true));   // let go before touching: it stops closing
    }
    // contact
    const held = a.gripHeld;
    if (held !== c.held) {
      if (held === 'held') { c.latched = true; buzz.got(); }
      if (held === 'empty') buzz.missed();
      c.held = held;
    }
    // LT: open, faster the further it is pulled; all the way: open fully
    if (s.lt > 0.95) {
      if (!c.openedFull) { c.openedFull = true; c.latched = false; run(a.releaseGrip()); }
    } else {
      c.openedFull = false;
      if (s.lt > PAD.trigger) {
        const g = a.state('J4');
        const from = a.jog?.target.J4 ?? g.angle;
        c.latched = false;
        a.setJogTarget({ J4: Math.max(g.minDeg, from - PAD.openDps * s.lt * dt) });
      }
    }
  }

  function frame(t) {
    c.raf = c.visible ? requestAnimationFrame(frame) : 0;
    const dt = Math.min(0.1, Math.max(0, (t - (c.last || t)) / 1000));
    c.last = t;
    const a = arm();
    const pads = navigator.getGamepads ? [...navigator.getGamepads()].filter(Boolean) : [];
    c.pad = pads.find((p) => p.mapping === 'standard') ?? pads[0] ?? null;
    if (!c.pad) {
      c.status = null;
      if (a?.jogOn) run(a.stopJog('Gamepad control ended: the gamepad was unplugged. The joints hold where they are.'));
      show(t);
      return;
    }
    const s = readPad(c.pad);
    c.status = s;
    if (!a) { show(t); return; }
    for (const act of buttons.update(s, t)) onAction(act, a);
    if (a.jogOn && c.state) {
      if (c.glide) {
        const u = Math.min(1, (t - c.glide.t0) / 1000 / c.glide.T), e = u * u * (3 - 2 * u);
        const q = Object.fromEntries(Object.keys(c.glide.to).map((k) => [k, c.glide.from[k] + (c.glide.to[k] - c.glide.from[k]) * e]));
        a.setJogTarget(q);
        c.state = { tip: fk(q).tip, q, elbowUp: q.J3 >= 0 };
        if (u >= 1) c.glide = null;
      } else {
        const cmd = stickCmd(s, opts);
        if (cmd.lx || cmd.ly || cmd.ry) {
          const mul = PAD.levels[c.level] * (s.btn.lb ? PAD.precision : 1);
          const next = jogStep(c.state, cmd, dt, { mode: c.mode, mul, ranges: a.ranges() });
          if (next.q !== c.state.q) a.setJogTarget(next.q);
          c.state = next;
          if (next.edge && t - c.edgeAt > 350) { c.edgeAt = t; buzz.edge(); }
          c.stuckS = next.q === c.state.q ? c.stuckS + dt : 0;
          if (c.stuckS > 1.5 && nearlyStraight(next.q)) { c.stuckS = -10; say(STRAIGHT, 'warn'); }
        }
      }
      grip(a, s, t, dt);
    } else {
      c.rt = false;
    }
    show(t);
  }

  function showViewNote() {
    const turn = 'Click a side of the cube (top left) to look from there, or drag the arm to turn it; + and − come closer or step back, ⌂ is the usual view.';
    $('.pad-view-note', root).innerHTML = camera.overlayOn
      ? 'The blue arm is the simulator, drawn over the camera picture (lined up on tab 6 · Camera). The cube (top left) and + / − show the simulated arm alone, from any side; 📷 brings the camera picture back.'
      : camera.padOwn
        ? `The simulated arm copies the real one. ${turn} 📷 brings back the camera picture.`
        : camera.linedUp
          ? `The simulated arm copies the real one. ${turn} To see it over the camera picture here, start the camera once on tab 6 · Camera (the browser asks to allow it).`
          : `The simulated arm copies the real one. ${turn} To see it over the camera picture, line up the camera once on tab 6 · Camera.`;
  }

  // ---- drawing ----
  function show(t) {
    if (t - c.shown < 100) return;
    c.shown = t;
    showPart();
    const a = arm();
    $('[data-pad]', root).textContent = c.pad ? `Gamepad: ${c.pad.id.replace(/\s*\(.*$/, '') || 'connected'}` : 'No gamepad. Plug it in and press any button on it.';
    $('[data-rumble]', root).textContent = c.pad ? (c.pad.vibrationActuator ? '· rumble works' : '· no rumble on this computer (everything else works)') : '';
    const on = !!a?.jogOn;
    const ctrl = $('[data-ctrl]', root);
    ctrl.textContent = on ? `Controlling: ${c.mode} mode.${c.state && !c.glide && nearlyStraight(c.state.q) ? ' The arm is straight: press Y first.' : ''}` : a?.playOn ? `Playing the Teach sequence: ${a.playStatus()}` : 'Not controlling. Press Menu ☰ on the pad (or the button) to start.';
    ctrl.classList.toggle('playing', on);
    $('[data-act=toggle]', root).textContent = on ? 'Stop controlling (joints hold)' : 'Start controlling';
    $('[data-mode]', root).textContent = c.mode;
    $('[data-level]', root).textContent = PAD.levelNames[c.level];
    $('[data-grab]', root).textContent = `${c.grabMa} mA`;
    if (a && a.states.every((s) => s.online && s.fb)) {
      const q = Object.fromEntries(a.states.map((s) => [s.joint.key, s.angle]));
      const p = fk(q).tip;
      $('[data-tip]', root).textContent = `Tip: ${sgn(p.x)} mm forward · ${sgn(p.y)} mm left · ${p.z.toFixed(0)} mm high (reach ${Math.hypot(p.x, p.y).toFixed(0)} mm)`;
      const g = a.gripStatus();
      $('[data-grip]', root).textContent = `Gripper: ${g || (a.squeezing !== null ? `squeezing with up to ${a.squeezing.toFixed(0)} mA` : `${sgn(q.J4)}°`)}`;
    }
    const s = c.status;
    const live = s ? {
      menu: s.btn.menu, b: s.btn.b, lx: !!shape(s.lx), ly: !!shape(s.ly), ry: !!shape(s.ry), lb: s.btn.lb, rt: s.rt > PAD.trigger,
      lt: s.lt > PAD.trigger, a: s.btn.a, x: s.btn.x, y: s.btn.y, rb: s.btn.rb, updown: s.btn.up || s.btn.down,
      leftright: s.btn.left || s.btn.right, view: s.btn.view,
    } : {};
    for (const tr of root.querySelectorAll('tr[data-k]')) tr.classList.toggle('on', !!live[tr.dataset.k]);
  }

  function saveOpts() {
    try { localStorage.setItem(SAVE_KEY, JSON.stringify(opts)); } catch { /* not saved, still used */ }
  }

  root.addEventListener('change', (e) => {
    const box = e.target.closest('[data-opt=flipLx]');
    if (e.target.closest('[data-opt=recPart]')) { setPart(e.target.checked); return; }
    if (!box) return;
    opts.flipLx = box.checked;
    saveOpts();
    say(`Gamepad: left stick left / right ${opts.flipLx ? 'flipped' : 'as the pad reports it'}.`);
  });
  // ---- recording a video ----
  const recBtn = $('[data-act=rec]', root), recStatus = $('[data-rec-status]', root), recFile = $('[data-rec-file]', root);
  let rec = null, recTimer = 0, recUrl = null;
  const recWhat = () => $('[name=pad-rec-what]:checked', root).value;

  // only part of the picture: the box on a live preview
  const recPart = $('[data-opt=recPart]', root), recNote = $('[data-rec-note]', root);
  const picker = createRegionPicker($('[data-rec-pick]', root), checkRegion(opts.recRegion), (region) => {
    opts.recRegion = region;
    saveOpts();
  });
  let recStarting = false;

  /** The preview follows the tick box and the camera. */
  function showPart() {
    const on = opts.recPart && c.visible;
    $('[data-rec-part]', root).hidden = !opts.recPart;
    $('[data-rec-pick]', root).hidden = !camera.stream;
    picker.setStream(on ? camera.stream : null);
    const text = !camera.stream
      ? 'The camera is off. Press Record: the camera starts and shows here, so you can check the box before anything is recorded.'
      : rec ? 'Only what is inside the box is being recorded. The box stays where it is until you stop.'
        : 'Only what is inside the box is recorded; the dark part never gets into the video. Drag the box to move it, or a corner to change its size. The box does not follow the camera: if you move the camera, check it again.';
    if (recNote.textContent !== text) recNote.textContent = text;
  }

  async function setPart(on) {
    opts.recPart = on;
    saveOpts();
    showPart();
    if (on && !camera.stream) {
      await camera.startForTab();
      showPart();
    }
  }

  async function startRec() {
    if (recStarting) return;
    recStarting = true;
    try { await beginRec(); } finally { recStarting = false; }
  }

  async function beginRec() {
    const what = recWhat();
    if (what === 'overlay' && !camera.overlayOn) {
      say(camera.linedUp
        ? 'To record the arm on top of the camera picture, the picture must show here: press 📷 (top left of the view), or start the camera on tab 6 · Camera.'
        : 'To record the arm on top of the camera picture, line up the camera first on tab 6 · Camera. "Camera only" works without it.', 'warn');
      return;
    }
    if (!camera.stream && !(await camera.startForTab())) {
      say('Not recording: the camera did not start.', 'warn');
      return;
    }
    const part = opts.recPart;
    if (part && !picker.live) {                   // never record a box the user hasn't seen on the picture
      showPart();
      say('Not recording yet: check that the box under the Record button holds only what you want to show, then press Record again.', 'warn');
      return;
    }
    try {
      rec = startRecording({
        what, stream: camera.stream, view: camera.view,
        video: part && what === 'camera' ? picker.video : camera.video,
        region: part ? picker.region : null,
        onDone({ blob, name, seconds }) {
          if (recUrl) URL.revokeObjectURL(recUrl);
          recUrl = URL.createObjectURL(blob);
          recFile.href = recUrl;
          recFile.download = name;
          recFile.textContent = `Download ${name} (${clock(seconds)}, ${size(blob.size)})`;
          recFile.hidden = false;
          recStatus.textContent = '';
          say(`Recording saved: ${name}. Use the Download link under the view to keep it.`, 'ok');
        },
      });
    } catch (e) {
      say(`Not recording: ${e.message}`, 'err');
      return;
    }
    picker.lock(true);
    recPart.disabled = true;
    showPart();
    recFile.hidden = true;
    recBtn.textContent = '■ Stop recording';
    recBtn.classList.add('recording');
    say(`Recording ${what === 'camera' ? 'the camera picture' : 'the camera picture with the simulated arm on top'}${part ? ', only the part inside the box' : ''}${rec.ext === 'mp4' ? '' : ' (this browser can only make WebM files, not MP4)'}.`);
    const tick = () => {
      if (!rec) return;
      recStatus.textContent = `● ${clock(rec.seconds())} · ${size(rec.bytes())}`;
      if (rec.seconds() > 60 * 30) stopRec('Recording stopped after 30 minutes.');
    };
    tick();
    recTimer = setInterval(tick, 500);
  }

  function stopRec(why) {
    if (!rec) return;
    clearInterval(recTimer);
    rec.stop();
    rec = null;
    picker.lock(false);
    recPart.disabled = false;
    showPart();
    recBtn.textContent = '● Record';
    recBtn.classList.remove('recording');
    if (why) say(why);
  }

  root.addEventListener('click', (e) => {
    if (e.target.closest('[data-act=rec]')) { if (rec) stopRec(); else startRec(); }
    if (e.target.closest('[data-act=toggle]')) toggle();
  });

  return {
    /** The tab is shown or hidden: read the pad only while it is shown; leaving it ends control. */
    show(on) {
      if (on === c.visible) return;
      c.visible = on;
      if (on && !c.raf) { c.last = 0; c.raf = requestAnimationFrame(frame); }
      if (!on && arm()?.jogOn) run(arm().stopJog('Gamepad control ended: you left the Gamepad tab. The joints hold where they are.'));
      if (!on) stopRec('Recording stopped: you left the Gamepad tab.');
      showPart();
      if (on) camera.lend($('.pad-view', root), showViewNote).then(showViewNote);
      else camera.giveBack();
    },
    refresh() {},
  };
}
