// The Teach tab (issue #25): teach the arm a sequence of poses (waypoints) and play it back. The logic is
// in arm.js (TeachSequence, startPlay, poseNow); this file only draws the tab. The sequence is kept in the
// browser, and saved to / loaded from a file in the same format as the terminal console's.
import { JOINTS, TEACH, TeachSequence, checkSequence, waypointProblems } from './arm.js';

const STORE = 'roboarm-teach-v1';     // the sequence kept in this browser (same format as the file)

const $ = (sel, root) => root.querySelector(sel);
const sgn = (x, d = 1) => `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(d)}`;
const GRIP_LABEL = { '': 'leave it', open: 'Open it', close: 'Close it', grab: 'Grab (gentle)', to: 'Open to…' };

function load() {
  try {
    const [seq] = checkSequence(JSON.parse(localStorage.getItem(STORE) || 'null'));
    return seq ?? new TeachSequence();
  } catch {
    return new TeachSequence();
  }
}

export function createTeachPanel({ root, getArm, run, say, ask }) {
  let seq = load();
  let last = null;                 // { loop } of the last Play, for Restart
  const arm = () => getArm();
  const keep = () => localStorage.setItem(STORE, JSON.stringify(seq.toFile()));

  root.innerHTML = `
    <p class="intro">Teach the arm a sequence of poses (<strong>waypoints</strong>), then play it back. Move the
      arm by hand with the motors off, or with <strong>Free move</strong> on (tab 7), or with tab 3, and press
      <strong>Add this pose</strong> at each step. Playing moves every joint together, smoothly, from one
      waypoint to the next.</p>
    <article class="teach-now">
      <div><strong>Pose now:</strong> <span data-now>—</span></div>
      <button data-act="add" title="key A">Add this pose</button>
    </article>
    <div class="overflow-auto">
      <table class="teach-table">
        <thead><tr><th>#</th>${JOINTS.map((j) => `<th>${j.name}</th>`).join('')}
          <th title="At this waypoint, after the arm arrives">Gripper here</th>
          <th title="Seconds to wait at this waypoint">Wait</th><th></th></tr></thead>
        <tbody></tbody>
      </table>
    </div>
    <p class="muted teach-grip-note" hidden><small>Some waypoints set the gripper, so the gripper moves only there:
      the gripper angles in the list (greyed out) are not used. <strong>Open it</strong> / <strong>Close it</strong>:
      all the way. <strong>Grab</strong>: it closes gently until it touches the object, then squeezes with the strength
      you teach it (<em>Teach…</em>), only a little further, wherever the object sits.
      <strong>Open to…</strong>: to the opening you type (or press <em>now</em> to take the gripper's angle).</small></p>
    <article class="teach-squeeze" hidden>
      <h4>Teach the grab at waypoint <span data-sq-n></span></h4>
      <ol>
        <li>Hold the object between the fingers, where the gripper will meet it.</li>
        <li>Press <strong>Squeeze</strong>: the gripper closes gently until it touches the object, then squeezes, only
          a little further (more strength: a little further and harder).</li>
        <li>Move <strong>Strength</strong> until it holds the object firmly without crushing it. Pull it gently to
          check. Less for soft or fragile things.</li>
        <li>The strength is kept for this waypoint: playing it squeezes the same, wherever the object sits in the
          gripper. <strong>Open</strong> lets go.</li>
      </ol>
      <label class="teach-speed">Strength: up to <strong data-sq-ma></strong>
        <input type="range" data-act="sq-strength" min="${TEACH.grabMinMa}" max="${TEACH.grabMaxMa}" step="25">
      </label>
      <div class="row">
        <button data-act="sq-squeeze">Squeeze</button>
        <button data-act="sq-open" class="secondary">Open</button>
        <button data-act="sq-done" class="secondary outline">Done</button>
      </div>
      <p class="teach-status" data-sq-status>Not squeezing.</p>
    </article>
    <article class="teach-play">
      <label class="teach-speed">Speed: the fastest joint moves at up to <strong data-speed></strong>
        <input type="range" data-act="speed" min="${TEACH.minDps}" max="${TEACH.maxDps}" step="5">
      </label>
      <div class="row">
        <button data-act="play" title="key P">▶ Play once</button>
        <button data-act="loop" class="secondary" title="key L">⟳ Play in a loop</button>
        <button data-act="stop" class="secondary outline" title="key S">■ Stop (joints hold)</button>
        <button data-act="restart" class="secondary outline">↺ Restart</button>
      </div>
      <p class="teach-status" data-status>Not playing.</p>
    </article>
    <div class="row">
      <button data-act="save" class="secondary">Save sequence to file</button>
      <button data-act="load" class="secondary">Load sequence from file</button>
      <button data-act="clear" class="secondary outline">Remove all waypoints</button>
      <input type="file" data-act="file" accept=".json,application/json" hidden>
    </div>
    <article class="notice">
      <ul>
        <li>Before playing, the arm goes <strong>slowly</strong> to waypoint 1, from wherever it is.</li>
        <li><strong>Stop</strong> keeps every joint holding where it is. <strong>STOP</strong> (<kbd>Space</kbd>)
          switches every motor off, so the arm drops: hold it first if you can.</li>
        <li>Switching to another browser tab or window ends the replay: the joints then hold where they are.</li>
        <li>Each joint keeps to its allowed range (limits on tab 3, the gripper's ends on tab 2). A waypoint
          outside it is shown in red and the sequence won't play.</li>
      </ul>
    </article>`;

  const body = $('tbody', root);
  const slider = $('[data-act=speed]', root);
  const fileIn = $('[data-act=file]', root);

  const sqPanel = $('.teach-squeeze', root);
  const sqSlider = $('[data-act=sq-strength]', root);
  let sq = null;                   // the waypoint whose grab is being taught

  function showSqueeze() {
    if (sq !== null && seq.waypoints[sq]?.gripper !== 'grab') sq = null;
    sqPanel.hidden = sq === null;
    if (sq === null) return;
    const ma = seq.waypoints[sq].grab_ma;
    $('[data-sq-n]', root).textContent = String(sq + 1);
    sqSlider.value = String(ma);
    $('[data-sq-ma]', root).textContent = `${ma.toFixed(0)} mA`;
  }

  function showSpeed() {
    slider.value = String(seq.speedDps);
    $('[data-speed]', root).textContent = `${seq.speedDps.toFixed(0)}°/s`;
  }

  /** Rebuild the list (only when the sequence changes, so a field being typed in keeps its focus). */
  function render() {
    keep();
    if (!seq.length) {
      body.innerHTML = `<tr><td colspan="${JOINTS.length + 4}" class="muted">No waypoints yet. Put the arm in its first pose and press Add this pose.</td></tr>`;
    } else {
      body.innerHTML = seq.waypoints.map((w, i) => `
        <tr data-i="${i}">
          <td><strong>${i + 1}</strong></td>
          ${JOINTS.map((j) => `<td class="num${j.key === 'J4' ? ` grip${w.gripper === 'to' ? ' used' : ''}` : ''}">${sgn(w.deg[j.key])}°</td>`).join('')}
          <td class="teach-grip"><select data-field="gripper" aria-label="gripper at waypoint ${i + 1}">
            ${Object.entries(GRIP_LABEL).map(([v, t]) => `<option value="${v}" ${(w.gripper ?? '') === v ? 'selected' : ''}>${t}</option>`).join('')}
          </select>${w.gripper === 'to' ? `
            <input type="number" data-field="opening" step="1" value="${w.deg.J4}" aria-label="gripper opening at waypoint ${i + 1}, degrees">°
            <button class="secondary outline" data-act="opening-now" title="Use the gripper's angle now">now</button>` : ''}${w.gripper === 'grab' ? `
            <span class="muted">${w.grab_ma.toFixed(0)} mA</span>
            <button class="secondary outline" data-act="sq-teach" title="Teach how hard it squeezes, with the object in the gripper">Teach…</button>` : ''}</td>
          <td><input type="number" data-field="pause" min="0" max="${TEACH.maxPauseS}" step="0.5" value="${w.pause_s}" aria-label="wait at waypoint ${i + 1}, seconds"> s</td>
          <td class="teach-btns">
            <button class="secondary outline" data-act="up" title="Move up" ${i === 0 ? 'disabled' : ''}>↑</button>
            <button class="secondary outline" data-act="down" title="Move down" ${i === seq.length - 1 ? 'disabled' : ''}>↓</button>
            <button class="secondary outline" data-act="replace" title="Replace with the pose now">Replace</button>
            <button class="secondary outline" data-act="goto" title="Move the arm here, slowly">Go here</button>
            <button class="secondary outline" data-act="remove" title="Remove this waypoint" aria-label="remove waypoint ${i + 1}">✕</button>
          </td>
        </tr>`).join('');
    }
    $('.teach-grip-note', root).hidden = !seq.usesGripperActions;
    root.classList.toggle('grip-actions', seq.usesGripperActions);
    showSpeed();
    showSqueeze();
    refresh();
  }

  function addPose(at = null) {
    const a = arm();
    if (!a) return;
    const [pose, why] = a.poseNow();
    if (!pose) { say(why, 'warn'); return; }
    try {
      const i = seq.add(pose, at);
      say(`Waypoint ${i + 1} added: ${JOINTS.map((j) => `${j.name.toLowerCase()} ${sgn(pose[j.key])}°`).join(', ')}.`, 'ok');
    } catch (e) {
      say(e.message, 'warn');
    }
    render();
  }

  async function play(loop, { confirm = true } = {}) {
    const a = arm();
    if (!a) return;
    if (!seq.length) { say('Add at least one waypoint first.', 'warn'); return; }
    const probs = waypointProblems(seq.waypoints, a.ranges());
    if (probs.length) { say(`Not started. ${probs[0]}`, 'err'); return; }
    const n = seq.length;
    const ok = a.playOn || !confirm || await ask(loop ? 'Play the sequence in a loop?' : 'Play the sequence?',
      `All four motors switch on and hold where they are${a.freeMoveOn ? ' (Free move ends)' : ''}.\n`
      + `The arm goes slowly to waypoint 1, then plays ${n} waypoint${n > 1 ? 's' : ''} at up to ${seq.speedDps.toFixed(0)}°/s${loop ? ', round and round until you press Stop' : ''}.\n`
      + 'Keep the space around the arm clear. STOP (Space) switches every motor off: the arm drops.', loop ? 'Play in a loop' : 'Play');
    if (!ok) return;
    last = { loop };
    await run(a.startPlay(seq.waypoints, { speedDps: seq.speedDps, loop }));
    refresh();
  }

  async function goTo(i) {
    const a = arm();
    if (!a) return;
    const probs = waypointProblems([seq.waypoints[i]], a.ranges());
    if (probs.length) { say(probs[0].replace('Waypoint 1', `Waypoint ${i + 1}`), 'err'); return; }
    if (!a.playOn && !(await ask(`Move the arm to waypoint ${i + 1}?`,
      'All four motors switch on and the arm moves slowly to this pose, the gripper too. Then it holds there.', 'Move it'))) return;
    await run(a.goToPose(seq.waypoints[i].deg));
    refresh();
  }

  async function stop() {
    const a = arm();
    if (a?.playOn) await run(a.stopPlay());
    refresh();
  }

  function saveFile() {
    if (!seq.length) { say('There are no waypoints to save yet.', 'warn'); return; }
    const f = seq.toFile();
    const name = `roboarm_sequence_${f.saved.slice(0, 10)}.json`;
    const url = URL.createObjectURL(new Blob([`${JSON.stringify(f, null, 2)}\n`], { type: 'application/json' }));
    const link = Object.assign(document.createElement('a'), { href: url, download: name });
    document.body.append(link);
    link.click();
    link.remove();
    setTimeout(() => URL.revokeObjectURL(url), 5000);
    say(`Saved ${seq.length} waypoints as ${name}, in your Downloads folder.`, 'ok');
  }

  async function loadFile(file) {
    let next, why;
    try {
      [next, why] = checkSequence(JSON.parse(await file.text()));
    } catch (e) {
      [next, why] = [null, `Could not read ${file.name}: ${e.message}`];
    }
    if (!next) { say(why, 'err'); return; }
    if (seq.length && !(await ask('Load this sequence?', `The ${seq.length} waypoints in the list are replaced by the ${next.length} in ${file.name}.`, 'Load it'))) return;
    seq = next;
    render();
    say(`Loaded ${seq.length} waypoints from ${file.name}.`, 'ok');
    const a = arm();
    const probs = a ? waypointProblems(seq.waypoints, a.ranges()) : [];
    if (probs.length) say(`${probs[0]}${probs.length > 1 ? ` (${probs.length - 1} more like it.)` : ''}`, 'warn');
  }

  root.addEventListener('click', async (e) => {
    const btn = e.target.closest('button[data-act]');
    if (!btn) return;
    const act = btn.dataset.act;
    const i = Number(btn.closest('tr[data-i]')?.dataset.i);
    if (act === 'add') addPose();
    else if (act === 'play') play(false);
    else if (act === 'loop') play(true);
    else if (act === 'stop') stop();
    else if (act === 'restart') {
      if (!last) { say('Press Play first.', 'warn'); return; }
      await run(arm()?.startPlay(seq.waypoints, { speedDps: seq.speedDps, loop: last.loop }));
      refresh();
    } else if (act === 'save') saveFile();
    else if (act === 'load') fileIn.click();
    else if (act === 'clear') {
      if (seq.length && await ask('Remove all waypoints?', `The ${seq.length} waypoints in the list are removed. Save them to a file first if you want to keep them.`, 'Remove them')) {
        seq.clear();
        render();
      }
    } else if (act === 'opening-now') {
      const g = arm()?.state('J4');
      if (!g?.online || !g.fb) { say('The gripper is not connected.', 'warn'); return; }
      seq.setOpening(i, g.angle);
      say(`Waypoint ${i + 1}: the gripper opens to ${sgn(seq.waypoints[i].deg.J4)}°, its angle now.`, 'ok');
      render();
    } else if (act === 'up' || act === 'down') {
      sq = null;
      seq.move(i, act === 'up' ? -1 : 1);
      render();
    } else if (act === 'remove') {
      sq = null;
      seq.remove(i);
      say(`Waypoint ${i + 1} removed.`);
      render();
    } else if (act === 'replace') {
      const [pose, why] = arm()?.poseNow() ?? [null, 'Not connected.'];
      if (!pose) { say(why.replace('Not added', 'Not replaced'), 'warn'); return; }
      seq.replace(i, pose);
      say(`Waypoint ${i + 1} is now the pose the arm is in.`, 'ok');
      render();
    } else if (act === 'goto') goTo(i);
    else if (act === 'sq-teach') { sq = i; showSqueeze(); sqPanel.scrollIntoView({ block: 'nearest' }); }
    else if (act === 'sq-squeeze') {
      const a = arm();
      if (a && sq !== null) await run(a.squeeze(seq.waypoints[sq].grab_ma));
      refresh();
    } else if (act === 'sq-open') {
      const a = arm();
      if (a) await run(a.releaseGrip());
      refresh();
    } else if (act === 'sq-done') { sq = null; showSqueeze(); }
  });

  root.addEventListener('change', (e) => {
    const field = e.target.dataset?.field;
    const i = Number(e.target.closest('tr[data-i]')?.dataset.i);
    if (field === 'gripper') {
      seq.setGripper(i, e.target.value || null);
      if (e.target.value === 'grab') sq = i;           // teach how hard it squeezes
      render();
    } else if (field === 'opening') {
      seq.setOpening(i, e.target.value);
      render();
    } else if (field === 'pause') {
      seq.setPause(i, e.target.value);
      e.target.value = String(seq.waypoints[i].pause_s);
      keep();
    }
  });

  sqSlider.addEventListener('input', () => {      // live: a squeeze going on follows the slider
    if (sq === null) return;
    seq.setGrabMa(sq, sqSlider.value);
    $('[data-sq-ma]', root).textContent = `${seq.waypoints[sq].grab_ma.toFixed(0)} mA`;
    keep();
    const a = arm();
    if (a?.squeezeOn) a.setSqueeze(seq.waypoints[sq].grab_ma);
  });
  sqSlider.addEventListener('change', () => render());

  slider.addEventListener('input', () => {
    seq.speedDps = Number(slider.value);
    showSpeed();
    keep();
    arm()?.setPlaySpeed(seq.speedDps);
  });

  fileIn.addEventListener('change', () => {
    const f = fileIn.files[0];
    fileIn.value = '';
    if (f) loadFile(f);
  });

  function refresh() {
    const a = arm();
    if (!a) return;
    const live = a.states.every((s) => s.online && s.fb);
    $('[data-now]', root).textContent = a.states.map((s) => `${s.joint.name} ${s.online && s.fb ? `${sgn(s.angle)}°` : '—'}`).join(' · ')
      + (live ? '' : ' (not every joint is connected)');
    const on = a.playOn;
    const status = $('[data-status]', root);
    status.textContent = a.playStatus();
    status.classList.toggle('playing', on);
    $('[data-act=stop]', root).disabled = !on;
    $('[data-act=restart]', root).disabled = !last;
    const bad = new Set(waypointProblems(seq.waypoints, a.ranges()).map((p) => Number(/^Waypoint (\d+)/.exec(p)[1]) - 1));
    const sqStatus = $('[data-sq-status]', root);
    sqStatus.textContent = a.gripStatus() || 'Not squeezing.';
    sqStatus.classList.toggle('playing', a.squeezeOn);
    $('[data-act=sq-squeeze]', root).disabled = on;
    const at = a.playIndex;
    for (const tr of body.querySelectorAll('tr[data-i]')) {
      const i = Number(tr.dataset.i);
      tr.classList.toggle('playing', i === at);
      if (tr.classList.contains('bad') !== bad.has(i)) {
        tr.classList.toggle('bad', bad.has(i));
        tr.title = bad.has(i) ? 'Outside a joint\'s allowed range: Replace or remove it' : '';
      }
    }
  }

  render();

  return {
    refresh,
    /** From the gamepad: add the pose the arm is in, with what the gripper does there
     *  ({ gripper, grab_ma }). -> the new waypoint's number, or null. */
    addWaypoint({ gripper = null, grab_ma: grabMa = null } = {}) {
      const a = arm();
      if (!a) return null;
      const [pose, why] = a.poseNow();
      if (!pose) { say(why, 'warn'); return null; }
      let i;
      try {
        i = seq.add(pose);
      } catch (e) {
        say(e.message, 'warn');
        return null;
      }
      if (gripper) seq.setGripper(i, gripper);
      if (grabMa !== null) seq.setGrabMa(i, grabMa);
      const what = gripper === 'grab' ? `grab, ${seq.waypoints[i].grab_ma.toFixed(0)} mA` : gripper === 'open' ? 'gripper open' : 'gripper left as it is';
      say(`Waypoint ${i + 1} saved from the gamepad (${what}).`, 'ok');
      render();
      return i + 1;
    },
    /** From the gamepad: remove the last waypoint. -> how many are left, or null if there were none. */
    removeLast() {
      if (!seq.length) { say('There is no waypoint to remove.', 'warn'); return null; }
      seq.remove(seq.length - 1);
      say(`Waypoint ${seq.length + 1} removed (from the gamepad).`);
      render();
      return seq.length;
    },
    /** From the gamepad (Menu held one second): play the sequence once, without the dialog. */
    playNow() { return play(false, { confirm: false }); },
    get length() { return seq.length; },
    /** Keys on this tab: A = add this pose, P = play once, L = play in a loop, S = stop (joints hold). */
    handleKey(e) {
      if (e.shiftKey) return false;
      if (e.code === 'KeyA') { addPose(); return true; }
      if (e.code === 'KeyP') { play(false); return true; }
      if (e.code === 'KeyL') { play(true); return true; }
      if (e.code === 'KeyS') { stop(); return true; }
      return false;
    },
  };
}
