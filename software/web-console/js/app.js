// RoboArm console in the browser: the page. Port of the screens in software/console/roboarm_console.py.
import {
  Arm, DOCK_JOINTS, GRIPPER_CLOSED_DEG, JOINTS, checkProfile, defaultProfile, profileChanges, MODE_LABELS, SETTINGS, SETTINGS_BY_KEY, addSimGravity, degFromPos,
} from './arm.js';
import { WebSerialTransport, choosePort, webSerialSupported } from './feetech.js';
import { createCameraPanel } from './camera-panel.js';
import { createFreePanel } from './free-panel.js';
import { createMovePanel } from './move-panel.js';
import { createTeachPanel } from './teach-panel.js';
import { createGamepadPanel } from './gamepad-panel.js';
import { createPointPanel } from './point-panel.js';
import {
  ADDR_MODE, Bus, SimTransport, sleep, statusProblems,
} from './hd1910.js';

const POLL_MS = 50;
const HIST_LEN = 120;                                   // 6 s of total current at 20 readings a second
const JOINT_BY_ID = Object.fromEntries(JOINTS.map((j) => [j.id, j]));
const PROFILE_STORE = 'roboarm-profile-v1';   // the arm profile kept in this browser (same format as the file)

const $ = (sel, root = document) => root.querySelector(sel);
const $$ = (sel, root = document) => [...root.querySelectorAll(sel)];
const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const sgn = (x, d = 1) => `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(d)}`;

const ui = {
  arm: null,
  transport: null,
  running: false,
  pollDone: null,
  tab: 'move',
  loaded: {},                      // settings as read from the servo
  hist: new Array(HIST_LEN).fill(0),
  scan: [],                        // [{ id, fb, mode }]
  scanSel: 0,
};
window.roboarm = ui;   // for the browser's console and the page tests: roboarm.arm.states

function modeName(mode) {
  if (mode in MODE_LABELS) return MODE_LABELS[mode];
  return mode === 4 ? 'factory setting' : mode === null ? '—' : `unknown (${mode})`;
}

/** [text, css class] for a joint's health. */
function health(st) {
  const f = st.fb;
  if (!st.online || !f) return ['not connected', 'h-bad'];
  const problems = statusProblems(f.status);
  if (f.volt && f.volt < 4.8) problems.push('supply voltage low');
  if (f.temp >= 60) problems.push('getting hot');
  return problems.length ? [problems.join(', '), 'h-warn'] : ['OK', 'h-ok'];
}

// ---- messages ----------------------------------------------------------------------------
function say(text, kind = '') {
  const li = document.createElement('li');
  const t = document.createElement('time');
  t.textContent = new Date().toLocaleTimeString();
  li.append(t, document.createTextNode(text));
  if (kind) li.className = kind;
  const box = $('#messages');
  box.append(li);
  while (box.children.length > 200) box.firstChild.remove();
  box.scrollTop = box.scrollHeight;
}

/** Run an arm command and report what it says. Results: a message, or [ok, message]. */
async function run(promise, then) {
  let res;
  try {
    res = await promise;
  } catch (e) {
    res = [false, `Error: ${e.message}`];
  }
  if (Array.isArray(res)) say(res[1], res[0] ? 'ok' : 'err');
  else if (typeof res === 'string') say(res);
  if (then) await then(res);
  return res;
}

// ---- dialogs -----------------------------------------------------------------------------
function ask(title, body, yes = 'Yes, do it') {
  const dlg = $('#confirm');
  $('#confirm-title').textContent = title;
  $('#confirm-body').textContent = body;
  $('#confirm-yes').textContent = yes;
  dlg.showModal();
  return new Promise((resolve) => {
    const done = (v) => () => { dlg.close(); cleanup(); resolve(v); };
    const yesH = done(true), noH = done(false), cancelH = () => { cleanup(); resolve(false); };
    const cleanup = () => {
      $('#confirm-yes').removeEventListener('click', yesH);
      $('#confirm-no').removeEventListener('click', noH);
      dlg.removeEventListener('cancel', cancelH);
    };
    $('#confirm-yes').addEventListener('click', yesH);
    $('#confirm-no').addEventListener('click', noH);
    dlg.addEventListener('cancel', cancelH);
  });
}

function askQuit() {
  const dlg = $('#quit');
  dlg.showModal();
  return new Promise((resolve) => {
    const onClick = (e) => {
      const c = e.target.closest('[data-choice]')?.dataset.choice;
      if (!c) return;
      dlg.removeEventListener('click', onClick);
      dlg.close();
      resolve(c);
    };
    dlg.addEventListener('click', onClick);
    dlg.addEventListener('cancel', () => { dlg.removeEventListener('click', onClick); resolve('cancel'); }, { once: true });
  });
}

// ---- connecting ----------------------------------------------------------------------------
function checkBrowser() {
  const box = $('#unsupported');
  const msgs = [];
  if (!webSerialSupported()) {
    msgs.push('This browser cannot talk to USB boards. Open this page in <strong>Chrome or Edge on a laptop or desktop computer</strong> (Windows, macOS or Linux). You can still try the demo here.');
  } else if (!window.isSecureContext) {
    msgs.push('Chrome only allows USB access on pages opened from <code>https://</code> or <code>http://localhost</code>. See the README for how to open the page.');
  } else if (navigator.userAgentData?.mobile) {
    msgs.push('This page is made for a laptop or desktop computer, with the USB board plugged into it.');
  }
  if (msgs.length) {
    box.innerHTML = msgs.join('<br>');
    box.hidden = false;
    $('#connect').disabled = !webSerialSupported() || !window.isSecureContext;
  }
}

async function connectUsb() {
  let port;
  try {
    port = await choosePort();
  } catch (e) {
    if (e.name === 'NotFoundError') say('No board was chosen. Press Connect again and pick the USB board in the list.', 'warn');
    else say(`Could not ask for the USB board: ${e.message}`, 'err');
    return;
  }
  let t;
  try {
    t = await WebSerialTransport.open(port);
  } catch (e) {
    let hint = '';
    if (/Linux/.test(navigator.userAgent) && !/Android/.test(navigator.userAgent)) {
      hint = ' On Linux your user must be in the "dialout" group: sudo usermod -aG dialout $USER, then log out and back in.';
    }
    if (e.name === 'InvalidStateError') hint = ' The board is already open, maybe in another tab or in the terminal console. Close that first.';
    say(`Could not open the USB board: ${e.message}.${hint}`, 'err');
    return;
  }
  t.onLost = () => boardLost();
  await start(t);
}

async function start(transport) {
  ui.transport = transport;
  ui.arm = new Arm(new Bus(transport));
  const kept = keptProfile();
  ui.profileSource = '';
  if (kept) {
    const [ok, msg] = await ui.arm.applyProfile(kept);
    ui.profileSource = ok ? 'the profile kept in this browser' : '';
    if (!ok) say(`The arm profile kept in this browser was not used: ${msg}`, 'warn');
  }
  showProfile();
  ui.hist.fill(0);
  ui.loaded = {};
  ui.scan = [];
  movePanel.reset();
  showSettings({});
  setSettingsEnabled(false);
  renderScan();
  showTab('move');
  $('#bus-name').textContent = transport.name;
  $('#welcome').hidden = true;
  $('#console').hidden = false;
  $('#connect').hidden = $('#demo').hidden = true;
  $('#disconnect').hidden = false;
  say('Welcome! Press Space at any time to switch every motor off.');
  const found = await ui.arm.connect();
  if (found.length === JOINTS.length) say('All four servos answered. Start with tab 2 · Centre if the arm is new.', 'ok');
  else if (found.length) say(`Found ${found.map((s) => s.label).join(', ')}. Missing joints are tried again every 2 s.`, 'warn');
  else say('No servo answered on IDs 1–4. Check that the 6 V power is on. New servos come with ID 1; if none answers, open tab 1 · Servo IDs and press Scan.', 'warn');
  ui.running = true;
  ui.pollDone = pollLoop();
}

async function pollLoop() {
  while (ui.running) {
    const t0 = performance.now();
    let events;
    try {
      events = await ui.arm.poll();
    } catch (e) {
      // a USB hiccup must not stop the page
      events = [`Bus error: ${e.message}`];
      await sleep(1000);
    }
    if (!ui.running) break;
    refresh(events);
    await sleep(Math.max(0, POLL_MS - (performance.now() - t0)));
  }
}

async function stopPolling() {
  ui.running = false;
  await ui.pollDone?.catch(() => {});
}

function resetPage() {
  ui.arm = ui.transport = null;
  $('#bus-name').textContent = 'not connected';
  $('#welcome').hidden = false;
  $('#console').hidden = true;
  $('#connect').hidden = $('#demo').hidden = false;
  $('#disconnect').hidden = true;
  if (ui.recording) stopRecording();
  cameraPanel.show(false);
  cameraPanel.stopCamera();
}

async function disconnect() {
  const choice = await askQuit();
  if (choice === 'cancel') return;
  await stopPolling();
  if (ui.recording) stopRecording();
  try {
    await ui.arm.shutdown(choice === 'relax');
    await ui.arm.bus.close();
  } catch (e) {
    say(`Error while disconnecting: ${e.message}`, 'err');
  }
  say(choice === 'relax' ? 'Disconnected. Every motor is relaxed.' : 'Disconnected. The motors keep holding.');
  resetPage();
}

async function boardLost() {
  if (!ui.transport) return;
  await stopPolling();
  say('The USB board was unplugged or stopped answering. The motors may still be on: switch off the 6 V supply if the arm is holding.', 'err');
  try { await ui.transport.close(); } catch { /* gone */ }
  resetPage();
}

// ---- refresh (after every reading) ---------------------------------------------------------
function refresh(events) {
  for (const e of events) say(e, /stopped|Lost|switched its motor off|error|Free move ended|Replay ended|did not reach|can't reach|end of its safe range|too stiff/i.test(e) ? 'warn' : '');
  if (ui.arm.profileChanged) {                 // the arm measured something for the profile: keep it
    ui.arm.profileChanged = false;
    localStorage.setItem(PROFILE_STORE, JSON.stringify(ui.arm.profile));
    ui.profileSource = 'the profile kept in this browser';
    showProfile();
    ask('Save the arm profile to a file?',
      'The measurement is kept in this browser. Save the profile to a file as well, so you have a copy and the terminal console can load it. (It also holds a copy of every servo\'s calibration.)',
      'Save to file').then((yes) => { if (yes) saveProfileFile(); });
  }
  const states = ui.arm.states;
  const on = states.filter((s) => s.online && s.fb);
  const total = on.reduce((a, s) => a + Math.abs(s.fb.current), 0);
  ui.hist.push(total);
  ui.hist.shift();
  const sum = $('#summary');
  if (on.length) {
    const volt = Math.min(...on.map((s) => s.fb.volt));
    const motors = on.filter((s) => s.torque).length;
    sum.innerHTML = `<strong>${on.length} of ${states.length}</strong> servos connected · supply <strong>${volt.toFixed(1)} V</strong>`
      + ` · total current <strong>${(total / 1000).toFixed(2)} A</strong> · motors on: <strong>${motors}</strong>`
      + (ui.arm.rec ? ' · <span class="rec">● recording</span>' : '');
  } else {
    sum.innerHTML = `<span class="h-warn">No servos connected</span> · ${esc(ui.arm.bus.name)}`;
  }
  if (ui.tab === 'move') movePanel.refresh();
  else if (ui.tab === 'center') refreshCenter();
  else if (ui.tab === 'readings') refreshReadings(on, total);
  else if (ui.tab === 'camera') cameraPanel.refresh();
  else if (ui.tab === 'free') freePanel.refresh();
  else if (ui.tab === 'teach') teachPanel.refresh();
  else if (ui.tab === 'gamepad') cameraPanel.refresh();   // the 3D arm on the Gamepad tab copies the real one
  else if (ui.tab === 'point') { cameraPanel.refresh(); pointPanel.refresh(); }
}

// ---- tabs ----------------------------------------------------------------------------------
function showTab(name) {
  ui.tab = name;
  for (const b of $$('.tabs [role="tab"]')) b.setAttribute('aria-selected', String(b.dataset.tab === name));
  for (const p of $$('[role="tabpanel"]')) p.hidden = p.id !== `tab-${name}`;
  if (name !== 'gamepad') gamepadPanel.show(false);    // gives the 3D view back to the Camera tab first
  if (name !== 'point') pointPanel.show(false);
  cameraPanel.show(name === 'camera');
  if (name === 'gamepad') gamepadPanel.show(true);
  if (name === 'point') pointPanel.show(true);
  if (ui.arm) refresh([]);
}

// ---- 1 · Servo IDs ---------------------------------------------------------------------------
function buildIds() {
  $('#id-target').innerHTML = JOINTS.map((j) => `<option value="${j.id}">${j.key} ${j.name} → ID ${j.id}</option>`).join('');
}

async function scan() {
  const top = $('#scan-all').checked ? 253 : 20;
  say(`Scanning IDs 0–${top}…`);
  $('#scan').setAttribute('aria-busy', 'true');
  try {
    const arm = ui.arm;
    const ids = await arm.scan(top);
    const rows = [];
    for (const id of ids) rows.push({ id, fb: await arm.bus.feedback(id), mode: await arm.bus.r1(id, ADDR_MODE) });
    ui.scan = rows;
    ui.scanSel = 0;
    renderScan();
    if (!rows.length) say('No servo found. Is the 6 V power on? If two servos share an ID, neither shows up: connect them one at a time. Try the full search too.', 'warn');
    else say(`Found servo ID(s): ${ids.join(', ')}.`, 'ok');
  } finally {
    $('#scan').removeAttribute('aria-busy');
  }
}

function renderScan() {
  const body = $('#scan-table tbody');
  if (!ui.scan.length) {
    body.innerHTML = '<tr><td colspan="7" class="muted">Press Scan to see which servos are on the cable.</td></tr>';
    return;
  }
  body.innerHTML = ui.scan.map((r, i) => {
    const j = JOINT_BY_ID[r.id];
    const f = r.fb;
    const sign = j ? ui.arm.state(j.key).joint.sign : 1;
    return `<tr data-i="${i}" class="${i === ui.scanSel ? 'selected' : ''}">
      <td><input type="radio" name="scan-pick" ${i === ui.scanSel ? 'checked' : ''} aria-label="select ID ${r.id}"></td>
      <td><strong>${r.id}</strong></td>
      <td>${j ? `${j.key} ${j.name}` : '<span class="h-warn">no joint uses this ID</span>'}</td>
      <td>${f ? `${sgn(sign * degFromPos(f.pos))}°` : '—'}</td>
      <td>${f ? `${f.volt.toFixed(1)} V` : '—'}</td>
      <td>${f ? `${f.temp} °C` : '—'}</td>
      <td>${esc(modeName(r.mode))}</td></tr>`;
  }).join('');
}

async function changeId() {
  if (!ui.scan.length) {
    say('Press Scan first, then select a servo in the list.', 'warn');
    return;
  }
  const old = ui.scan[Math.min(ui.scanSel, ui.scan.length - 1)].id;
  const custom = $('#id-custom').value.trim();
  const nw = /^\d+$/.test(custom) ? Number(custom) : Number($('#id-target').value);
  const j = JOINT_BY_ID[nw];
  const what = j ? `the ${j.name} (${j.key})` : 'no arm joint';
  const extra = ui.scan.length > 1 ? '\n\nMore than one servo is connected. That is fine as long as their IDs differ.' : '';
  if (await ask(`Change servo ID ${old} to ID ${nw}?`, `ID ${nw} is ${what}. The new number is saved inside the servo.${extra}`, 'Change the ID')) {
    await run(ui.arm.changeId(old, nw), () => scan());
  }
}

// ---- 2 · Centre ----------------------------------------------------------------------------
function buildCenter() {
  $('#center-rows').innerHTML = JOINTS.map((j) => `
    <div class="center-row" data-key="${j.key}">
      <strong>${j.key} ${j.name}</strong>
      <span class="cangle">—</span>
      <button class="secondary" data-act="go">Go to 0°</button>
      <div role="group">${[-5, -1, 1, 5].map((d) => `<button class="secondary outline" data-act="nudge" data-d="${d}">${d > 0 ? '+' : '−'}${Math.abs(d)}°</button>`).join('')}</div>
      <button class="warning" data-act="set">Save this as 0°</button>
      <button class="secondary outline" data-act="relax">Relax</button>
    </div>`).join('');
}

function refreshCenter() {
  for (const s of ui.arm.states) {
    const cell = $(`.center-row[data-key="${s.joint.key}"] .cangle`);
    cell.innerHTML = s.online && s.fb
      ? `now <strong>${sgn(s.angle)}°</strong>${s.torque ? ' <span class="badge on">on</span>' : ''}`
      : '<span class="h-bad">not connected</span>';
  }
  const close = ui.arm.profile.gripper_close_ma;
  $('#cgrip-close-info').innerHTML = ui.arm.gmeasOn ? '<span class="badge on">measuring…</span>'
    : close ? `Closes with <strong>${close} mA</strong> (measured)`
      : '<span class="h-warn">Not measured yet: grabs close with 150 mA</span>';
  $('#cgrip-measure').disabled = ui.arm.gmeasOn;
}

async function onCenterClick(e) {
  const btn = e.target.closest('button[data-act]');
  if (!btn || !ui.arm) return;
  const s = ui.arm.state(btn.closest('.center-row').dataset.key);
  const act = btn.dataset.act;
  if (act === 'go') await run(ui.arm.moveToCenter(s));
  else if (act === 'nudge') await run(ui.arm.nudge(s, Number(btn.dataset.d)));
  else if (act === 'relax') await run(ui.arm.hold(s, false));
  else if (act === 'set') {
    if (!s.online) {
      say(`${s.label} is not connected.`, 'warn');
      return;
    }
    const ok = await ask(`Save this position as the centre of ${s.label}?`,
      `The joint is at ${sgn(s.angle)}° now. After saving, this exact position becomes 0°.\n`
      + `Only do this when the ${s.joint.name.toLowerCase()} points straight up.\n`
      + 'The setting is stored inside the servo.', 'Save as 0°');
    if (ok) await run(ui.arm.centerHere(s));
  }
}

// ---- 3 · Move: see move-panel.js; 6 · Camera: see camera-panel.js -----------------------------
let movePanel;
let cameraPanel;
let freePanel;
let teachPanel;
let gamepadPanel;
let pointPanel;

function showKeys() {
  const dlg = $('#keys');
  if (!dlg.open) dlg.showModal();
}

// ---- 4 · Readings --------------------------------------------------------------------------
function refreshReadings(on, total) {
  $('#readings tbody').innerHTML = ui.arm.states.map((s) => {
    const f = s.online ? s.fb : null;
    const [htext, hcls] = health(s);
    const name = `${s.joint.key} ${s.joint.name}`;
    if (!f) return `<tr><td>${name}</td><td>${s.id}</td>${'<td>—</td>'.repeat(8)}<td class="${hcls}">${esc(htext)}</td></tr>`;
    return `<tr><td>${name}</td><td>${s.id}</td><td>${s.torque ? '<span class="badge on">on</span>' : 'off'}</td>
      <td>${esc(modeName(s.mode))}</td><td>${sgn(s.angle)}°</td><td>${sgn(s.speedDpsNow)}°/s</td>
      <td>${f.current.toFixed(0)} mA</td><td>${sgn(f.load)} %</td><td>${f.volt.toFixed(1)} V</td><td>${f.temp} °C</td>
      <td class="${hcls}">${esc(htext)}</td></tr>`;
  }).join('');
  if (on.length) {
    const peak = Math.max(...on.map((s) => s.peakMa));
    const hottest = on.reduce((a, b) => (b.fb.temp > a.fb.temp ? b : a));
    $('#totals').innerHTML = `Total current <strong>${(total / 1000).toFixed(2)} A</strong> · highest single-servo peak `
      + `${(peak / 1000).toFixed(2)} A · lowest supply ${Math.min(...on.map((s) => s.fb.volt)).toFixed(1)} V · `
      + `hottest ${hottest.label} ${hottest.fb.temp} °C`;
  } else {
    $('#totals').textContent = '';
  }
  drawChart();
}

function drawChart() {
  const c = $('#chart');
  const dpr = window.devicePixelRatio || 1;
  const w = c.clientWidth, h = c.clientHeight;
  if (c.width !== w * dpr || c.height !== h * dpr) { c.width = w * dpr; c.height = h * dpr; }
  const g = c.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);
  const css = getComputedStyle(document.documentElement);
  const line = css.getPropertyValue('--pico-primary').trim() || '#0172ad';
  const muted = css.getPropertyValue('--pico-muted-color').trim() || '#888';
  const grid = css.getPropertyValue('--pico-muted-border-color').trim() || '#ddd';
  const top = Math.max(500, ...ui.hist) * 1.15;             // mA; at least 0.5 A full scale
  const pad = 30;
  g.strokeStyle = grid;
  g.fillStyle = muted;
  g.font = '11px system-ui, sans-serif';
  g.lineWidth = 1;
  for (const frac of [0, 0.5, 1]) {
    const y = h - 4 - frac * (h - 12);
    g.beginPath(); g.moveTo(pad, y); g.lineTo(w, y); g.stroke();
    g.fillText(`${((top * frac) / 1000).toFixed(1)} A`, 0, y + 4);
  }
  const x = (i) => pad + (i / (HIST_LEN - 1)) * (w - pad);
  const y = (v) => h - 4 - (v / top) * (h - 12);
  g.beginPath();
  ui.hist.forEach((v, i) => (i ? g.lineTo(x(i), y(v)) : g.moveTo(x(i), y(v))));
  g.strokeStyle = line;
  g.lineWidth = 2;
  g.stroke();
  g.lineTo(x(HIST_LEN - 1), y(0));
  g.lineTo(x(0), y(0));
  g.closePath();
  g.globalAlpha = 0.12;
  g.fillStyle = line;
  g.fill();
  g.globalAlpha = 1;
}

function toggleRecording() {
  if (ui.arm.rec) stopRecording();
  else {
    const name = ui.arm.startRecording();
    ui.recording = true;
    $('#rec').textContent = 'Stop recording and download';
    say(`Recording every reading. Press Stop recording to download ${name}.`);
  }
}

function stopRecording() {
  ui.recording = false;
  $('#rec').textContent = 'Start recording';
  const r = ui.arm?.stopRecording();
  if (!r) return;
  const url = URL.createObjectURL(new Blob([r.csv], { type: 'text/csv' }));
  const a = Object.assign(document.createElement('a'), { href: url, download: r.name });
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 5000);
  say(`Recording saved as ${r.name} (${r.samples} readings), in your Downloads folder.`, 'ok');
}

// ---- the arm profile (tab 5) ----------------------------------------------------------------
function keptProfile() {
  try {
    const p = JSON.parse(localStorage.getItem(PROFILE_STORE) || 'null');
    return p ? checkProfile(p)[0] : null;
  } catch { return null; }
}

function buildProfile() {
  const dockKeys = Object.keys(defaultProfile().dock_pose);
  const cell = 'style="width: auto; margin: 0; padding: 0.25rem 0.5rem"';
  $('#prof-rows').innerHTML = `<table class="striped" style="width: auto"><tbody>${JOINTS.map((j) => `
    <tr><th>${j.key} ${j.name}</th><td>
      <select data-sign="${j.key}" aria-label="${j.name} direction" ${cell}>
        <option value="1">turns the same way as the simulator</option>
        <option value="-1">turns the other way</option>
      </select></td></tr>`).join('')}
    <tr><th>Dock angles</th><td>${dockKeys.map((k) => {
      const j = JOINTS.find((x) => x.key === k);
      return `${j.name.toLowerCase()} <input type="number" step="0.1" data-dock-in="${k}" aria-label="dock angle of the ${j.name.toLowerCase()}" style="width: 5.5rem; display: inline-block; margin: 0 0.75rem 0 0.25rem; padding: 0.25rem 0.5rem">°`;
    }).join(' ')}</td></tr></tbody></table>`;
}

function showProfile() {
  const p = ui.arm?.profile ?? defaultProfile();
  for (const j of JOINTS) $(`[data-sign=${j.key}]`).value = String(p.joints[j.key].sign);
  for (const [k, v] of Object.entries(p.dock_pose)) {
    $(`[data-dock-in=${k}]`).value = String(v);
    const span = $(`[data-dock=${k}]`);
    if (span) span.textContent = sgn(v, 0);
  }
  $('#prof-source').innerHTML = `In use: <strong>${esc(ui.profileSource || 'the built-in values')}</strong>`;
}

function profileFromScreen() {
  const p = defaultProfile();
  p.gripper_close_ma = ui.arm?.profile.gripper_close_ma ?? null;   // measured, not on this screen
  for (const j of JOINTS) p.joints[j.key].sign = Number($(`[data-sign=${j.key}]`).value);
  for (const k of Object.keys(p.dock_pose)) p.dock_pose[k] = Number($(`[data-dock-in=${k}]`).value);
  return p;
}

/** Ask, then use a profile (keeping it in this browser), then offer to put back the servos' copy. */
async function useProfile(p, source, forget = false) {
  if (!ui.arm) return;
  const [clean, why] = checkProfile(p);
  if (!clean) { say(why, 'err'); return; }
  const changes = profileChanges(ui.arm.profile, clean);
  if (!changes.length && !clean.servos) { say('Nothing to change: these are the values in use.'); return; }
  if (changes.length && !(await ask('Use this arm profile?',
    `It changes:\n• ${changes.join('\n• ')}\nA joint whose direction changes switches its motor off. Nothing is written to the servos.`,
    'Use it'))) return;
  const [ok, msg] = await ui.arm.applyProfile(clean);
  say(msg, ok ? 'ok' : 'err');
  if (!ok) return;
  if (forget) localStorage.removeItem(PROFILE_STORE);
  else localStorage.setItem(PROFILE_STORE, JSON.stringify(ui.arm.profile));
  ui.profileSource = forget ? '' : source;
  showProfile();
  if (clean.servos) await offerServoRestore(clean);
}

async function offerServoRestore(p) {
  const changes = await ui.arm.servoChanges(p);
  if (!changes.length) say('The servos already hold the settings in the file.');
  else if (await ask("Put back the servos' settings from the file?",
    `• ${changes.slice(0, 14).join('\n• ')}${changes.length > 14 ? '\n…' : ''}\n`
    + 'The centres are not changed. The motors of these joints switch off. The settings are stored inside the servos.',
    'Put them back')) {
    await run(ui.arm.restoreServos(p, false));
  }
  const centres = (await ui.arm.servoChanges(p, true)).filter((c) => c.endsWith('centre'));
  if (centres.length && await ask('Also put back the centres from the file?',
    `Only if these are the same servos as when the file was saved: a replaced servo needs to be calibrated again instead.\n• ${centres.join('\n• ')}`,
    'Put back the centres')) {
    await run(ui.arm.restoreServos(p, true));
  }
}

async function saveProfileFile() {
  if (!ui.arm) return;
  const p = await ui.arm.exportProfile();
  const name = `roboarm_profile_${p.saved.slice(0, 10)}.json`;
  const url = URL.createObjectURL(new Blob([`${JSON.stringify(p, null, 2)}\n`], { type: 'application/json' }));
  const a = Object.assign(document.createElement('a'), { href: url, download: name });
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 5000);
  say(`Saved the arm profile and the servos' calibration as ${name}, in your Downloads folder.`, 'ok');
}

async function loadProfileFile(file) {
  let p;
  try {
    p = JSON.parse(await file.text());
  } catch (e) {
    say(`Could not read ${file.name}: ${e.message}`, 'err');
    return;
  }
  await useProfile(p, file.name);
}

// ---- 5 · Settings --------------------------------------------------------------------------
function buildSettings() {
  $('#set-joint').innerHTML = JOINTS.map((j) => `<option value="${j.key}">${j.key} ${j.name} (ID ${j.id})</option>`).join('');
  $('#settings-rows').innerHTML = SETTINGS.map((s) => `
    <div class="set-row ${s.advanced ? 'advanced' : ''}" data-key="${s.key}">
      <label for="set-${s.key}">${s.label}</label>
      <input id="set-${s.key}" type="number" step="any" disabled>
      <span>${s.unit}</span>
      <span class="help">${esc(s.help)} <em>(factory: ${s.factory})</em></span>
    </div>`).join('');
}

function settingsState() { return ui.arm.state($('#set-joint').value); }

function setSettingsEnabled(on) {
  for (const id of ['#set-save', '#set-revert', '#set-factory']) $(id).disabled = !on;
}

function showSettings(values) {
  for (const s of SETTINGS) {
    const inp = $(`#set-${s.key}`);
    const v = values[s.key];
    inp.value = v === undefined ? '' : v.toFixed(s.decimals);
    inp.disabled = v === undefined;
  }
  markChanged();
}

function markChanged() {
  for (const row of $$('.set-row')) {
    const v = parseFloat($('input', row).value);
    const old = ui.loaded[row.dataset.key];
    row.classList.toggle('changed', old !== undefined && !Number.isNaN(v) && Math.abs(v - old) > 1e-6);
  }
}

async function readSettings() {
  const s = settingsState();
  const values = await ui.arm.readSettings(s.id);
  if (values === null) {
    say(`${s.label} (ID ${s.id}) does not answer.`, 'err');
    return;
  }
  ui.loaded = values;
  showSettings(values);
  setSettingsEnabled(true);
  say(`Read the settings of ${s.label} (ID ${s.id}).`);
}

async function saveSettings() {
  const s = settingsState();
  const changes = {};
  for (const setting of SETTINGS) {
    const txt = $(`#set-${setting.key}`).value.trim();
    const v = Number(txt);
    if (txt === '' || Number.isNaN(v)) {
      say(`${setting.label}: "${txt}" is not a number.`, 'err');
      return;
    }
    if (Math.abs(v - (ui.loaded[setting.key] ?? v)) > 1e-6) changes[setting.key] = v;
  }
  if (!Object.keys(changes).length) {
    say('Nothing changed.');
    return;
  }
  const lines = Object.entries(changes).map(([k, v]) => `${SETTINGS_BY_KEY[k].label}: ${ui.loaded[k]} → ${v}`).join('\n');
  if (await ask(`Save to ${s.label} (ID ${s.id})?`, lines, 'Save')) {
    await run(ui.arm.writeSettings(s.id, changes), () => readSettings());
  }
}

// ---- STOP, keys, leaving the page ------------------------------------------------------------
function stopAll() {
  if (!ui.arm) return;
  ui.arm.stopAll();                    // straight away: its messages jump the queue
  say('STOP: every motor is switched off.', 'err');
}

function typingInField(e) {
  const t = e.target;
  return t instanceof HTMLElement && (t.matches('input:not([type="radio"]):not([type="checkbox"]), select, textarea') || t.isContentEditable);
}

const TAB_ORDER = ['ids', 'center', 'move', 'readings', 'settings', 'camera', 'free', 'teach', 'gamepad', 'point'];

function onKey(e) {
  if (e.code === 'Space') {
    // Space stops everything, even when a button or field has the focus
    e.preventDefault();
    if (!e.repeat) stopAll();
    return;
  }
  if ($('dialog[open]') || typingInField(e) || e.ctrlKey || e.metaKey || e.altKey) return;
  if (e.key === '?') {
    e.preventDefault();
    showKeys();
    return;
  }
  const tab = /^Digit([0-9])$/.exec(e.code);
  if (tab && e.shiftKey && ui.arm) {
    e.preventDefault();
    showTab(TAB_ORDER[(Number(tab[1]) + 9) % 10]);     // Shift+0 = tab 10
    return;
  }
  if (ui.arm && ui.tab === 'move' && movePanel.handleKey(e)) e.preventDefault();
  else if (ui.arm && ui.tab === 'free' && freePanel.handleKey(e)) e.preventDefault();
  else if (ui.arm && ui.tab === 'teach' && teachPanel.handleKey(e)) e.preventDefault();
}

function anyMotorOn() { return ui.arm?.states.some((s) => s.torque); }

function wireEvents() {
  $('#connect').addEventListener('click', connectUsb);
  $('#demo').addEventListener('click', () => start(demoTransport()));
  $('#disconnect').addEventListener('click', disconnect);
  $('#stop').addEventListener('click', stopAll);
  $('#theme').addEventListener('click', () => {
    const html = document.documentElement;
    html.dataset.theme = html.dataset.theme === 'dark' ? 'light' : 'dark';
    localStorage.setItem('roboarm-theme', html.dataset.theme);
  });
  document.addEventListener('keydown', onKey, true);
  document.addEventListener('keyup', (e) => { if (e.code === 'Space') e.preventDefault(); }, true);   // no button "click" from Space

  for (const b of $$('.tabs [role="tab"]')) b.addEventListener('click', () => showTab(b.dataset.tab));

  // ids
  $('#scan').addEventListener('click', scan);
  $('#id-apply').addEventListener('click', changeId);
  $('#scan-table tbody').addEventListener('click', (e) => {
    const tr = e.target.closest('tr[data-i]');
    if (!tr) return;
    ui.scanSel = Number(tr.dataset.i);
    renderScan();
    const id = ui.scan[ui.scanSel].id;
    if (JOINT_BY_ID[id]) $('#id-target').value = String(id);
  });

  // centre
  $('#center-rows').addEventListener('click', onCenterClick);
  const centreAll = async () => {
    const sts = DOCK_JOINTS.map((k) => ui.arm?.state(k));
    if (!ui.arm) return;
    const missing = sts.filter((s) => !s.online).map((s) => s.label);
    if (missing.length) {
      say(`${missing.join(', ')} not connected: calibrating needs the base, shoulder and elbow.`, 'warn');
      return;
    }
    const now = sts.map((s) => `${s.joint.name.toLowerCase()} ${sgn(s.angle)}°`).join(', ');
    const body = `Now: ${now}. After saving, this exact position reads ${sts.map((s) => `${s.joint.name.toLowerCase()} ${sgn(ui.arm.dockPose[s.joint.key], 0)}°`).join(', ')}.\n`
      + 'Only do this with the arm resting in the calibration dock, the gripper servo in the fork, facing down.\n';
    if (await ask('Calibrate in the dock?',
      `${body}The arm does not move: their motors switch off. The settings are stored inside the servos. The gripper is not changed.`, 'Calibrate')) {
      await run(ui.arm.centerAllHere());
    }
  };
  $('#cdock').addEventListener('click', centreAll);
  for (const which of ['closed', 'open']) {
    $(`#cgrip-${which}`).addEventListener('click', async () => {
      if (!ui.arm) return;
      const s = ui.arm.state('J4');
      if (!s.online) {
        say(`${s.label} is not connected.`, 'warn');
        return;
      }
      const ok = which === 'closed'
        ? await ask("Save the gripper's closed position?",
          `The gripper is at ${sgn(s.angle)}° now. Only do this with the gripper closed tight.\n`
          + `After saving, this position reads ${sgn(GRIPPER_CLOSED_DEG)}° (closed, as in the simulator) and the servo will not close past it.\n`
          + 'Its motor switches off. The settings are stored inside the servo.', 'Save closed')
        : await ask("Save the gripper's open position?",
          `The gripper is at ${sgn(s.angle)}° now. Only do this with the gripper open all the way, after Save closed.\n`
          + 'The servo will not open past it. Its motor switches off. The setting is stored inside the servo.', 'Save open');
      if (ok) await run(which === 'closed' ? ui.arm.gripperClosedHere() : ui.arm.gripperOpenHere());
    });
  }
  $('#cgrip-measure').addEventListener('click', async () => {
    if (!ui.arm) return;
    if (await ask('Measure how hard the gripper closes?',
      'Take everything out of the gripper first.\nIts motor switches on. The gripper opens, then closes slowly, a little harder each time, until it closes smoothly: about a minute. It ends open, holding.\nNothing is stored in the servo: the result is kept in the arm profile.', 'Measure')) {
      await run(ui.arm.measureGripClose());
    }
  });
  $('#cgo-all').addEventListener('click', async () => {
    if (await ask('Move every joint to its centre?',
      'All four motors switch on and move slowly to 0°, so the arm stands straight up.\nMake sure nothing is in the way: lift the arm out of the dock first.', 'Move them')) {
      await run(ui.arm.centerAll());
    }
  });

  // shortcuts dialog
  $('#keys [data-close]').addEventListener('click', () => $('#keys').close());

  // readings
  $('#rec').addEventListener('click', toggleRecording);
  $('#peaks').addEventListener('click', () => { for (const s of ui.arm.states) s.peakMa = 0; });

  // settings
  $('#set-joint').addEventListener('change', () => {
    ui.loaded = {};
    showSettings({});
    setSettingsEnabled(false);
  });
  $('#set-read').addEventListener('click', readSettings);
  $('#set-revert').addEventListener('click', () => showSettings(ui.loaded));
  $('#set-factory').addEventListener('click', () => {
    showSettings(Object.fromEntries(SETTINGS.map((s) => [s.key, s.factory])));
    say('Factory values filled in. Press Save to servo to write them.');
  });
  $('#set-save').addEventListener('click', saveSettings);
  $('#prof-apply').addEventListener('click', () => useProfile(profileFromScreen(), 'values set on this page'));
  $('#prof-default').addEventListener('click', () => useProfile(defaultProfile(), '', true));
  $('#prof-save').addEventListener('click', saveProfileFile);
  $('#prof-load').addEventListener('click', () => $('#prof-file').click());
  $('#prof-file').addEventListener('change', (e) => {
    const f = e.target.files[0];
    e.target.value = '';
    if (f) loadProfileFile(f);
  });
  $('#settings-rows').addEventListener('input', markChanged);
  $('#set-adv').addEventListener('change', (e) => $('#settings-rows').classList.toggle('show-adv', e.target.checked));

  // the board unplugged (Chrome tells every page that uses it)
  if (webSerialSupported()) {
    navigator.serial.addEventListener('disconnect', (e) => {
      if (ui.transport?.port && e.target === ui.transport.port) boardLost();
    });
  }
  // leaving the page: ask first if a motor is on, and relax everything on the way out
  window.addEventListener('beforeunload', (e) => {
    if (anyMotorOn()) e.preventDefault();
  });
  // in a background tab the browser slows the readings to about one a second: too slow for free move or a replay
  document.addEventListener('visibilitychange', () => {
    if (document.hidden && ui.arm?.freeMoveOn) {
      run(ui.arm.stopFreeMove(), () => say('Free move ended because the page went to the background.', 'warn'));
    }
    if (document.hidden && ui.arm?.jogOn) {
      run(ui.arm.stopJog(`${ui.arm.jog.who} ended because the page went to the background. The joints hold where they are.`));
    }
    if (document.hidden && ui.arm?.playOn) {
      run(ui.arm.stopPlay(), () => say('The replay ended because the page went to the background.', 'warn'));
    }
  });
  window.addEventListener('pagehide', () => {
    if (ui.arm) ui.arm.stopAll();
  });
  window.addEventListener('resize', () => { if (ui.tab === 'readings' && ui.arm) drawChart(); });
}

/** The demo arm: simulated servos that feel the arm's weight in force mode (for Free move). */
function demoTransport() {
  const t = new SimTransport();
  addSimGravity(t.servos);
  return t;
}

function init() {
  const saved = localStorage.getItem('roboarm-theme');
  if (saved) document.documentElement.dataset.theme = saved;
  else if (matchMedia('(prefers-color-scheme: dark)').matches) document.documentElement.dataset.theme = 'dark';
  buildIds();
  buildCenter();
  movePanel = createMovePanel({ root: $('#tab-move'), getArm: () => ui.arm, run, say, ask, showKeys });
  buildSettings();
  buildProfile();
  showProfile();
  cameraPanel = createCameraPanel({ root: $('#tab-camera'), getArm: () => ui.arm, say });
  freePanel = createFreePanel({ root: $('#tab-free'), getArm: () => ui.arm, run, say, ask });
  teachPanel = createTeachPanel({ root: $('#tab-teach'), getArm: () => ui.arm, run, say, ask });
  pointPanel = createPointPanel({ root: $('#tab-point'), getArm: () => ui.arm, run, say, camera: cameraPanel });
  gamepadPanel = createGamepadPanel({ root: $('#tab-gamepad'), getArm: () => ui.arm, run, say, stopAll, teach: teachPanel, camera: cameraPanel });
  wireEvents();
  checkBrowser();
  if (new URLSearchParams(location.search).has('demo')) start(demoTransport());
}

init();
