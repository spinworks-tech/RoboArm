// RoboArm console in the browser: the page. Port of the screens in software/console/roboarm_console.py.
import {
  Arm, JOINTS, MAX_SPEED_DPS, MODE_LABELS, SETTINGS, SETTINGS_BY_KEY, degFromPos,
} from './arm.js';
import { WebSerialTransport, choosePort, webSerialSupported } from './feetech.js';
import {
  ADDR_MODE, Bus, MODE_CURRENT, MODE_POSITION, MODE_SPEED, SimTransport, sleep, statusProblems,
} from './hd1910.js';

const POLL_MS = 50;
const HIST_LEN = 120;                                   // 6 s of total current at 20 readings a second
const JOINT_BY_ID = Object.fromEntries(JOINTS.map((j) => [j.id, j]));
const MODE_ORDER = [MODE_POSITION, MODE_SPEED, MODE_CURRENT];
// per mode: [unit, small step, big step]
const STEPS = { [MODE_POSITION]: ['°', 1, 10], [MODE_SPEED]: ['°/s', 1, 10], [MODE_CURRENT]: ['mA', 10, 50] };

const $ = (sel, root = document) => root.querySelector(sel);
const $$ = (sel, root = document) => [...root.querySelectorAll(sel)];
const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const sgn = (x, d = 1) => `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(d)}`;

const ui = {
  arm: null,
  transport: null,
  running: false,
  pollDone: null,
  sel: 'J1',                       // joint selected on the Move tab
  tab: 'move',
  loaded: {},                      // settings as read from the servo
  hist: new Array(HIST_LEN).fill(0),
  scan: [],                        // [{ id, fb, mode }]
  scanSel: 0,
};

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
  ui.hist.fill(0);
  ui.sel = 'J1';
  ui.loaded = {};
  ui.scan = [];
  $('input[name="joint"][value="J1"]').checked = true;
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
  syncModeRadios();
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
  for (const e of events) say(e, /stopped|Lost|switched its motor off|error/i.test(e) ? 'warn' : '');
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
  if (ui.tab === 'move') refreshMove();
  else if (ui.tab === 'center') refreshCenter();
  else if (ui.tab === 'readings') refreshReadings(on, total);
}

// ---- tabs ----------------------------------------------------------------------------------
function showTab(name) {
  ui.tab = name;
  for (const b of $$('.tabs [role="tab"]')) b.setAttribute('aria-selected', String(b.dataset.tab === name));
  for (const p of $$('[role="tabpanel"]')) p.hidden = p.id !== `tab-${name}`;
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
    return `<tr data-i="${i}" class="${i === ui.scanSel ? 'selected' : ''}">
      <td><input type="radio" name="scan-pick" ${i === ui.scanSel ? 'checked' : ''} aria-label="select ID ${r.id}"></td>
      <td><strong>${r.id}</strong></td>
      <td>${j ? `${j.key} ${j.name}` : '<span class="h-warn">no joint uses this ID</span>'}</td>
      <td>${f ? `${sgn(degFromPos(f.pos))}°` : '—'}</td>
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
      <button class="secondary" data-act="go">Move to centre</button>
      <div role="group">${[-5, -1, 1, 5].map((d) => `<button class="secondary outline" data-act="nudge" data-d="${d}">${d > 0 ? '+' : '−'}${Math.abs(d)}°</button>`).join('')}</div>
      <button class="warning" data-act="set">Save as centre</button>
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
      + 'The setting is stored inside the servo.', 'Save as centre');
    if (ok) await run(ui.arm.centerHere(s));
  }
}

// ---- 3 · Move ------------------------------------------------------------------------------
function buildMove() {
  $('#move-joint').insertAdjacentHTML('beforeend', JOINTS.map((j, i) => `
    <label><input type="radio" name="joint" value="${j.key}" ${i === 0 ? 'checked' : ''}> ${j.key} ${j.name}</label>`).join(''));
  $('#move-mode').insertAdjacentHTML('beforeend', MODE_ORDER.map((m) => `
    <label><input type="radio" name="mode" value="${m}"> ${MODE_LABELS[m]}</label>`).join(''));
}

const selState = () => ui.arm.state(ui.sel);

function syncModeRadios() {
  const st = selState();
  for (const r of $$('input[name="mode"]')) r.checked = Number(r.value) === st.mode;
}

function refreshMove() {
  const st = selState();
  const j = st.joint;
  const card = $('#move-status');
  if (!st.online || !st.fb) {
    card.innerHTML = `<h4>${j.key} ${j.name}</h4><p class="muted">${j.role}</p>
      <p class="h-bad">Not connected (looking for servo ID ${st.id}).</p>`;
  } else {
    const f = st.fb;
    let target;
    if (st.mode === MODE_POSITION) target = `target <strong>${sgn(st.goalDeg)}°</strong>`;
    else if (st.mode === MODE_SPEED) target = `set speed <strong>${sgn(st.speedDps)}°/s</strong>`;
    else if (st.mode === MODE_CURRENT) target = `set force <strong>${sgn(st.forceMa, 0)} mA</strong>`;
    else target = 'choose how to move it on the left';
    const [htext, hcls] = health(st);
    card.innerHTML = `
      <h4>${j.key} ${j.name} <span class="badge ${st.torque ? 'on' : 'off'}">${st.torque ? 'motor ON (holding)' : 'motor off (relaxed)'}</span></h4>
      <p class="muted">${j.role} · <em>${esc(modeName(st.mode))}</em></p>
      <p><span class="big">${sgn(st.angle)}°</span> &nbsp; ${target}</p>
      <div class="facts">
        <span>speed ${sgn(st.speedDpsNow)}°/s</span><span>current ${f.current.toFixed(0)} mA</span>
        <span>effort ${sgn(f.load)} %</span><span>${f.temp} °C</span>
        <span>safe range ${sgn(j.minDeg, 0)}° to ${sgn(j.maxDeg, 0)}°</span>
        <span>health: <span class="${hcls}">${esc(htext)}</span></span>
      </div>`;
  }
  $('#movespeed-label').innerHTML = `Move speed <strong>${st.moveDps.toFixed(0)}°/s</strong>`;
  $('#strength-label').innerHTML = `Strength limit <strong>${st.strengthMa.toFixed(0)} mA</strong>`;
  $('#pos-extras').hidden = ![MODE_POSITION, MODE_SPEED].includes(st.mode);
  const [unit, small, big] = STEPS[st.mode] ?? ['', 1, 10];
  for (const b of $$('[data-adj]')) {
    const a = b.dataset.adj;
    b.textContent = `${a[0] === '-' ? '−' : '+'}${a.endsWith('big') ? big : small}`;
  }
  $('#move-value').placeholder = unit ? `value in ${unit}` : 'pick a mode first';
  const hints = {
    [MODE_POSITION]: 'Type an angle in degrees (0 = upright), or use the buttons, ← → or PgUp PgDn.',
    [MODE_SPEED]: `Type a speed in °/s (minus = other way, up to ±${MAX_SPEED_DPS}). The joint stops by itself at the end of its safe range.`,
    [MODE_CURRENT]: 'Type a force as motor current in mA (minus = other way). The joint pushes until something stops it. It stops by itself at the end of its safe range.',
  };
  $('#move-hint').textContent = hints[st.mode] ?? 'Choose how to move the joint, then press Hold.';
  $('#overview').innerHTML = ui.arm.states.map((s) => {
    const jj = s.joint;
    const pct = (a) => ((Math.max(jj.minDeg, Math.min(jj.maxDeg, a)) - jj.minDeg) / (jj.maxDeg - jj.minDeg)) * 100;
    const a = s.online ? s.angle : null;
    const goal = s.torque && s.mode === MODE_POSITION ? s.goalDeg : null;
    return `<div class="joint-bar ${jj.key === ui.sel ? 'sel' : ''}">
      <span>${jj.key === ui.sel ? '▶' : ''}</span><span>${jj.key} ${jj.name}</span>
      <span class="val">${a === null ? '—' : `${sgn(a)}°`}</span>
      <div class="track"><div class="line"></div><div class="zero" style="left:${pct(0)}%"></div>
        ${goal === null ? '' : `<div class="goal" style="left:${pct(goal)}%"></div>`}
        ${a === null ? '' : `<div class="now" style="left:${pct(a)}%"></div>`}
        <span class="lim">${sgn(jj.minDeg, 0)}°</span><span class="lim hi">${sgn(jj.maxDeg, 0)}°</span></div></div>`;
  }).join('');
}

function adjust(sign, big) {
  const st = selState();
  if (!(st.mode in STEPS)) {
    say('Choose how to move the joint first (left panel).', 'warn');
    return;
  }
  const [, small, large] = STEPS[st.mode];
  const step = sign * (big ? large : small);
  if (st.mode === MODE_POSITION) run(ui.arm.goTo(st, st.goalDeg + step));
  else if (st.mode === MODE_SPEED) run(ui.arm.setSpeed(st, st.speedDps + step));
  else run(ui.arm.setForce(st, st.forceMa + step));
}

function applyValue() {
  const inp = $('#move-value');
  const v = parseFloat(inp.value);
  if (Number.isNaN(v)) {
    say('Type a number first.', 'warn');
    return;
  }
  const st = selState();
  const fn = { [MODE_POSITION]: 'goTo', [MODE_SPEED]: 'setSpeed', [MODE_CURRENT]: 'setForce' }[st.mode];
  if (fn) run(ui.arm[fn](st, v));
  else say('Choose how to move the joint first (left panel).', 'warn');
  inp.value = '';
}

function stopHere() {
  const st = selState();
  if (st.mode === MODE_POSITION && st.angle !== null) run(ui.arm.goTo(st, Math.round(st.angle * 10) / 10));
  else if (st.mode === MODE_SPEED) run(ui.arm.setSpeed(st, 0));
  else if (st.mode === MODE_CURRENT) run(ui.arm.setForce(st, 0));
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

function onKey(e) {
  if (e.code === 'Space' && !e.repeat) {
    // Space stops everything, even when a button or field has the focus
    e.preventDefault();
    stopAll();
    return;
  }
  if (e.code === 'Space') { e.preventDefault(); return; }
  if (!ui.arm || ui.tab !== 'move' || typingInField(e) || $('dialog[open]')) return;
  const keys = { ArrowLeft: [-1, false], ArrowRight: [1, false], PageDown: [-1, true], PageUp: [1, true] };
  if (keys[e.key]) {
    e.preventDefault();
    adjust(...keys[e.key]);
  }
}

function anyMotorOn() { return ui.arm?.states.some((s) => s.torque); }

function wireEvents() {
  $('#connect').addEventListener('click', connectUsb);
  $('#demo').addEventListener('click', () => start(new SimTransport()));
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
  $('#cgo-all').addEventListener('click', async () => {
    if (await ask('Move every joint to its centre?',
      'All four motors switch on and move slowly to 0°, so the arm stands straight up.\nMake sure nothing is in the way.', 'Move them')) {
      await run(ui.arm.centerAll());
    }
  });

  // move
  $('#move-joint').addEventListener('change', (e) => {
    ui.sel = e.target.value;
    syncModeRadios();
    refreshMove();
  });
  $('#move-mode').addEventListener('change', async (e) => {
    const st = selState();
    const mode = Number(e.target.value);
    if (st.mode === mode) return;
    if (!st.online) {
      say(`${st.label} is not connected.`, 'warn');
      syncModeRadios();
      return;
    }
    await run(ui.arm.setMode(st, mode), () => {
      say(`${st.label}: ${MODE_LABELS[mode]}. The motor is off; press Hold to start.`);
      syncModeRadios();
    });
  });
  $('#hold').addEventListener('click', () => run(ui.arm.hold(selState(), true), syncModeRadios));
  $('#relax').addEventListener('click', () => run(ui.arm.hold(selState(), false)));
  for (const b of $$('[data-adj]')) {
    b.addEventListener('click', () => adjust(b.dataset.adj[0] === '-' ? -1 : 1, b.dataset.adj.endsWith('big')));
  }
  $('#move-form').addEventListener('submit', (e) => { e.preventDefault(); applyValue(); });
  $('#move-zero').addEventListener('click', stopHere);
  $('#ms-up').addEventListener('click', () => run(ui.arm.setMoveSpeed(selState(), Math.round(selState().moveDps * 1.5))));
  $('#ms-down').addEventListener('click', () => run(ui.arm.setMoveSpeed(selState(), Math.round(selState().moveDps / 1.5))));
  $('#st-up').addEventListener('click', () => run(ui.arm.setStrength(selState(), selState().strengthMa + 100)));
  $('#st-down').addEventListener('click', () => run(ui.arm.setStrength(selState(), selState().strengthMa - 100)));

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
  window.addEventListener('pagehide', () => {
    if (ui.arm) ui.arm.stopAll();
  });
  window.addEventListener('resize', () => { if (ui.tab === 'readings' && ui.arm) drawChart(); });
}

function init() {
  const saved = localStorage.getItem('roboarm-theme');
  if (saved) document.documentElement.dataset.theme = saved;
  else if (matchMedia('(prefers-color-scheme: dark)').matches) document.documentElement.dataset.theme = 'dark';
  buildIds();
  buildCenter();
  buildMove();
  buildSettings();
  wireEvents();
  checkBrowser();
  if (new URLSearchParams(location.search).has('demo')) start(new SimTransport());
}

init();
