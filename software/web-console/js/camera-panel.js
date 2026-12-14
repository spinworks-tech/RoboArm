// The Camera tab: the webcam picture next to (or under) the simulated arm, which copies the real arm's
// joint angles. Line the 3D view up with the camera once, by hand or with the printed marker sheet,
// and any difference between the real arm and the model shows at a glance.
//
// Nothing here sends anything to the servos: the tab only reads the angles the console already polls.
// three.js, MuJoCo and js-aruco2 load the first time the tab is opened (sim-view.js, marker-sheet.js).
import { JOINTS } from './arm.js';
import { BASE_STICKERS, SHEET, baseFromStickers, cameraFromMarkers, focalFromFov } from './camera-pose.js';
import { loadAruco, printSheet, sheetSvg, stickersSvg } from './marker-sheet.js';
import { createViewNav } from './view-cube.js';

const STORE = 'roboarm-camera';
const SEARCH_MS = 1500;          // how long "Find the sheet" looks
const SEARCH_FRAMES = 12;        // ...or this many pictures with markers in them
const WORK_WIDTH = 1280;         // pictures are searched at most this wide
const SHEET_IDS = new Set([...SHEET.markers, ...BASE_STICKERS.markers].map((m) => m.id));   // the sheet's and the base stickers'

const $ = (sel, root) => root.querySelector(sel);
const sgn = (x, d = 1) => `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(d)}`;

function loadSettings() {
  try { return JSON.parse(localStorage.getItem(STORE)) || {}; } catch { return {}; }
}

export function createCameraPanel({ root, getArm, say }) {
  const saved = loadSettings();
  const opts = {
    layout: saved.layout === 'overlay' ? 'overlay' : 'side',
    opacity: saved.opacity ?? 0.6,
    bright: saved.bright ?? true,
    showSheet: saved.showSheet ?? true,
    raise: saved.raise ?? 0,
    deviceId: saved.deviceId || '',
    view: saved.view || null,
    padView: saved.padView || null,   // the Gamepad tab's own view (view cube, zoom, dragging)
    base: saved.base || null,         // where the base stands, from its stickers ({ x, y, yaw }); null = on the outline
  };
  let view = null;             // sim-view.js, once loaded
  let loading = null;
  let AR = null;
  let stream = null;
  let visible = false;
  let searching = false;
  let marksTimer = 0;
  let saveTimer = 0;
  let lent = null;             // the Gamepad or Point tab's box, while the view is shown there
  let lentCamera = false;      // ...and the camera was started for it
  let onLentChange = () => {};
  let padOwn = false;          // the Gamepad tab shows its own view, not the camera picture (until 📷)
  let padCam = null;           // which view the 3D camera has there: 'overlay' (the line-up) or 'own'
  let tabView = null;          // this tab's view, put back when the Gamepad tab gives it back
  let nav = null;              // view-cube.js, on the Gamepad and Point tabs only
  let DEFAULT_VIEW = null;
  const lastDeg = [0, 0, 0, 0];

  root.innerHTML = `
    <p class="intro">Point a webcam at the arm. The <strong>simulated arm copies the real arm's angles</strong>, so you can
      see whether the two match. Line the 3D view up with the camera once (below), then lay the simulated arm
      <strong>on top of the picture</strong>: where they don't overlap, the real arm is not where the model thinks it is.</p>
    <div class="row cam-bar">
      <button data-act="start">Start the camera</button>
      <select data-act="device" aria-label="camera" hidden></select>
      <button class="secondary outline" data-act="stop" hidden>Stop the camera</button>
      <div role="group" class="cam-layout">
        <button class="secondary" data-layout="side" title="The camera picture and the 3D view next to each other">Side by side</button>
        <button class="secondary" data-layout="overlay" title="The simulated arm drawn over the camera picture">On top of the picture</button>
      </div>
    </div>
    <div class="cam-stage">
      <div class="cam-box cam-video-box">
        <video playsinline muted></video>
        <canvas class="cam-marks"></canvas>
        <p class="cam-empty">No camera yet. Press <strong>Start the camera</strong>; the browser asks first.</p>
      </div>
      <div class="cam-box cam-sim-box"><p class="cam-empty cam-loading">The 3D arm loads when you open this tab.</p></div>
    </div>
    <p class="cam-angles muted"></p>
    <div class="grid cam-help">
      <article>
        <header><strong>Line up the 3D view with the camera</strong></header>
        <p><strong>Automatic, with the printed sheet</strong></p>
        <ol>
          <li><button class="secondary outline" data-act="print">Print the marker sheet</button> on A4 at 100 %. Check the 100 mm line with a ruler.</li>
          <li>Lay it flat under the arm: the base on the dashed square, the arm's front towards the arrow.</li>
          <li>Optional, so the base needn't sit exactly on the square:
            <button class="secondary outline" data-act="print-stickers">Print the base stickers</button> and stick the
            two small squares on the base's top, at the corners on the arm's right (away from the dock). The page
            then finds where the base really stands.</li>
          <li>Keep the camera still, with most of the sheet in view, and press
            <button data-act="find">Find the sheet</button></li>
        </ol>
        <p><strong>By hand</strong>: drag the 3D view to turn it, right-drag (or <kbd>Shift</kbd>+drag) to slide it,
          and the mouse wheel to come closer. Then:</p>
        <label>Lens <span class="val" data-val="fov"></span>
          <input type="range" data-opt="fov" min="15" max="90" step="0.5">
          <small>How much the camera sees, top to bottom. Wide-angle webcams: 45–60°.</small></label>
        <label>Tilt <span class="val" data-val="roll"></span>
          <input type="range" data-opt="roll" min="-30" max="30" step="0.25">
          <small>Turns the 3D view, for a camera that isn't level.</small></label>
        <button class="secondary outline" data-act="reset">Start again from the default view</button>
      </article>
      <article>
        <header><strong>How it looks</strong></header>
        <label>See-through <span class="val" data-val="opacity"></span>
          <input type="range" data-opt="opacity" min="0.1" max="1" step="0.05">
          <small>How solid the simulated arm is, on top of the picture.</small></label>
        <label><input type="checkbox" role="switch" data-opt="bright"> Bright blue arm
          <small>Easier to tell apart from the real arm.</small></label>
        <label><input type="checkbox" role="switch" data-opt="showSheet"> Show the sheet
          <small>The printed sheet's outline, to check the line-up.</small></label>
        <label>The base stands <input type="number" data-opt="raise" min="0" max="200" step="0.5" class="inline-num"> mm above the sheet
          <small>0 if the base sits on the sheet. On the lower plate, its height.</small></label>
      </article>
    </div>`;

  const video = $('video', root);
  const stage = $('.cam-stage', root);
  const note = $('.cam-loading', root);
  const videoBox = $('.cam-video-box', root);
  const simBox = $('.cam-sim-box', root);
  const marks = $('.cam-marks', root);
  const work = document.createElement('canvas');

  // ---- settings -------------------------------------------------------------------------------------
  function save() {
    clearTimeout(saveTimer);
    saveTimer = setTimeout(() => {
      if (view && !lent) opts.view = view.getView();
      if (view && lent && padCam === 'own') opts.padView = view.getView();
      localStorage.setItem(STORE, JSON.stringify(opts));
    }, 300);
  }

  function showValues() {
    const v = view?.getView();
    if (v) {
      $('[data-opt="fov"]', root).value = v.fov;
      $('[data-val="fov"]', root).textContent = `${v.fov.toFixed(0)}°`;
      $('[data-opt="roll"]', root).value = v.roll;
      $('[data-val="roll"]', root).textContent = `${sgn(v.roll)}°`;
    }
    $('[data-opt="opacity"]', root).value = opts.opacity;
    $('[data-val="opacity"]', root).textContent = `${Math.round(opts.opacity * 100)} % solid`;
    $('[data-opt="bright"]', root).checked = opts.bright;
    $('[data-opt="showSheet"]', root).checked = opts.showSheet;
    if (document.activeElement !== $('[data-opt="raise"]', root)) $('[data-opt="raise"]', root).value = opts.raise;
    for (const b of root.querySelectorAll('[data-layout]')) {
      b.classList.toggle('secondary', b.dataset.layout !== opts.layout);
      b.setAttribute('aria-pressed', String(b.dataset.layout === opts.layout));
    }
  }

  /** Lined up with the camera on this tab (by the sheet or by hand, then "On top of the picture"). */
  const linedUp = () => Boolean(opts.view) && opts.layout === 'overlay';
  /** The arm on top of the picture: as chosen here; on the Gamepad tab only once lined up. */
  const overlayOn = () => Boolean(stream) && (lent ? linedUp() && !padOwn : opts.layout === 'overlay');

  function applyOpts() {
    if (!view) return;
    view.setMode(overlayOn() ? 'overlay' : 'side');
    view.setOpacity(opts.opacity);
    view.setBright(opts.bright);
    view.setShowSheet(opts.showSheet);
    view.setBaseRaise(opts.raise);
    view.setBasePose(opts.base);
  }

  // ---- layout: the 3D canvas lives in its own box, or on top of the video --------------------------
  function placeCanvas() {
    const overlay = overlayOn();
    stage.classList.toggle('overlay', overlay);
    stage.classList.toggle('no-video', !stream || (lent && !overlay));
    stage.classList.toggle('lent', Boolean(lent));
    if (view) {
      const host = overlay ? videoBox : simBox;
      if (view.canvas.parentElement !== host) host.append(view.canvas);
      note.hidden = true;
      placePadView(host);
    }
    applyOpts();
    resize();
    if (lent) onLentChange();
  }

  /** On the Gamepad tab: the camera line-up over the picture, or the tab's own view with the view cube. */
  function placePadView(host) {
    if (!lent) {
      if (nav) nav.el.hidden = true;
      view.setControls(true);
      return;
    }
    view.setControls(!overlayOn());               // over the camera picture, dragging would undo the line-up
    const want = overlayOn() ? 'overlay' : 'own';
    if (want !== padCam) {
      if (padCam === null) tabView = view.getView();
      else if (padCam === 'own') opts.padView = view.getView();
      view.setView(want === 'overlay' ? tabView : opts.padView || DEFAULT_VIEW);
      padCam = want;
    }
    if (!nav) {
      nav = createViewNav(host, view, {
        defaultView: DEFAULT_VIEW,
        onUse() {
          if (padCam !== 'overlay') return;
          opts.padView = { ...tabView, roll: 0 };     // the own view starts where the line-up was
          padOwn = true;
          placeCanvas();
        },
        onCamera() { padOwn = false; placeCanvas(); },
      });
      // a move from the cube or zoom buttons is saved once it is done
      nav.el.addEventListener('click', () => setTimeout(save, 400));
    }
    if (nav.el.parentElement !== host) host.append(nav.el);
    nav.el.hidden = false;
    nav.setCamera(padOwn && linedUp() && Boolean(stream));
  }

  /** Back to this tab's own view (the Gamepad tab gave the 3D view back). */
  function leavePadView() {
    if (padCam === 'own') opts.padView = view.getView();
    if (padCam && tabView) view.setView(tabView);
    padCam = null;
    tabView = null;
  }

  function aspect() {
    return video.videoWidth && video.videoHeight ? video.videoWidth / video.videoHeight : 4 / 3;
  }

  function resize() {
    const a = aspect();
    videoBox.style.aspectRatio = simBox.style.aspectRatio = String(a);
    if (view?.canvas.parentElement) {
      const box = view.canvas.parentElement;
      view.setSize(box.clientWidth, Math.round(box.clientWidth / a));
    }
    marks.width = videoBox.clientWidth;
    marks.height = videoBox.clientHeight;
  }
  new ResizeObserver(() => resize()).observe(stage);

  // ---- loading the 3D arm ---------------------------------------------------------------------------
  function ensureView() {
    if (!loading) {
      note.hidden = false;
      loading = (async () => {
        AR = await loadAruco().catch((e) => { say(`Could not load the marker finder: ${e.message}`, 'warn'); return null; });
        const sim = await import('./sim-view.js');
        const { createSimView } = sim;
        DEFAULT_VIEW = sim.DEFAULT_VIEW;
        view = await createSimView({
          status: (t) => { if (t) note.textContent = `${t} (about 8 MB the first time)`; },
          onUserMove: () => { if (!lent) showValues(); save(); },
          sheetSvg: AR ? sheetSvg(AR) : null,
        });
        if (opts.view) view.setView(opts.view);
        view.setAngles(lastDeg);
        placeCanvas();
        showValues();
        if (visible || lent) view.start();
        window.roboarm.camera = { view, opts, video };     // for the page tests
      })().catch((e) => {
        loading = null;
        note.hidden = false;
        note.textContent = `Could not load the 3D arm: ${e.message}`;
        say(`Camera tab: could not load the 3D arm: ${e.message}`, 'err');
      });
    }
    return loading;
  }

  // ---- the webcam -----------------------------------------------------------------------------------
  async function startCamera(deviceId = opts.deviceId) {
    if (!navigator.mediaDevices?.getUserMedia) {
      say('This browser cannot use a camera here. The page must come from https:// or http://localhost.', 'err');
      return;
    }
    stopCamera(false);
    const want = { width: { ideal: 1280 }, height: { ideal: 720 } };
    try {
      stream = await navigator.mediaDevices.getUserMedia({ video: deviceId ? { ...want, deviceId: { exact: deviceId } } : want, audio: false });
    } catch (e) {
      if (deviceId && e.name === 'OverconstrainedError') return startCamera('');    // the saved camera is gone
      const why = e.name === 'NotAllowedError' ? 'the browser was not allowed to use it. Allow the camera in the address bar and try again.'
        : e.name === 'NotFoundError' ? 'no camera was found. Plug in a webcam and try again.'
          : e.name === 'NotReadableError' ? 'it is in use by another program. Close that first.' : e.message;
      say(`Could not start the camera: ${why}`, 'err');
      stream = null;
      return;
    }
    video.srcObject = stream;
    await video.play().catch(() => {});
    const track = stream.getVideoTracks()[0];
    opts.deviceId = track.getSettings().deviceId || '';
    save();
    track.addEventListener('ended', () => { say('The camera stopped (unplugged?).', 'warn'); stopCamera(); });
    $('.cam-empty', videoBox).hidden = true;
    $('[data-act="start"]', root).hidden = true;
    $('[data-act="stop"]', root).hidden = false;
    await listCameras();
    say(`Camera on: ${track.label || 'webcam'} (${video.videoWidth} × ${video.videoHeight}).`, 'ok');
    placeCanvas();
  }

  async function listCameras() {
    const sel = $('[data-act="device"]', root);
    const cams = (await navigator.mediaDevices.enumerateDevices()).filter((d) => d.kind === 'videoinput');
    sel.innerHTML = cams.map((c, i) => `<option value="${c.deviceId}">${c.label || `Camera ${i + 1}`}</option>`).join('');
    sel.value = opts.deviceId;
    sel.hidden = cams.length < 2;
  }

  function stopCamera(update = true) {
    if (stream) for (const t of stream.getTracks()) t.stop();
    stream = null;
    video.srcObject = null;
    if (!update) return;
    $('.cam-empty', videoBox).hidden = false;
    $('[data-act="start"]', root).hidden = false;
    $('[data-act="stop"]', root).hidden = true;
    $('[data-act="device"]', root).hidden = true;
    placeCanvas();
  }

  // ---- finding the sheet ----------------------------------------------------------------------------
  /** Markers in the present picture, in work-canvas pixels. */
  function detectOnce(detector) {
    const s = Math.min(1, WORK_WIDTH / video.videoWidth);
    work.width = Math.round(video.videoWidth * s);
    work.height = Math.round(video.videoHeight * s);
    const g = work.getContext('2d', { willReadFrequently: true });
    g.drawImage(video, 0, 0, work.width, work.height);
    return detector.detect(g.getImageData(0, 0, work.width, work.height)).filter((m) => SHEET_IDS.has(m.id));
  }

  function drawMarks(found) {
    const g = marks.getContext('2d');
    g.clearRect(0, 0, marks.width, marks.height);
    const kx = marks.width / work.width, ky = marks.height / work.height;
    g.lineWidth = 3;
    g.strokeStyle = '#2ecc40';
    g.fillStyle = '#2ecc40';
    g.font = 'bold 14px system-ui, sans-serif';
    for (const m of found) {
      g.beginPath();
      m.corners.forEach((c, i) => (i ? g.lineTo(c.x * kx, c.y * ky) : g.moveTo(c.x * kx, c.y * ky)));
      g.closePath();
      g.stroke();
      g.fillText(String(m.id), m.corners[0].x * kx + 4, m.corners[0].y * ky + 16);
    }
    clearTimeout(marksTimer);
    marksTimer = setTimeout(() => g.clearRect(0, 0, marks.width, marks.height), 4000);
  }

  async function findSheet() {
    if (searching) return;
    if (!stream) { say('Start the camera first.', 'warn'); return; }
    await ensureView();
    if (!view) return;
    if (!AR) AR = await loadAruco().catch(() => null);
    if (!AR) { say('The marker finder could not be loaded, so the view can only be lined up by hand.', 'err'); return; }
    searching = true;
    const btn = $('[data-act="find"]', root);
    btn.setAttribute('aria-busy', 'true');
    try {
      const detector = new AR.Detector({ dictionaryName: SHEET.dictionary });
      const all = [];
      let pictures = 0, last = [];
      const t0 = performance.now();
      while (performance.now() - t0 < SEARCH_MS && pictures < SEARCH_FRAMES) {
        await new Promise((r) => requestAnimationFrame(r));
        const found = detectOnce(detector);
        if (found.length) { all.push(...found); pictures++; last = found; }
      }
      drawMarks(last);
      if (!all.length) {
        say('No marker of the sheet was found. Is the sheet in the picture, flat, well lit and not too small? Each black square should be at least 40 pixels wide.', 'warn');
        return;
      }
      const fovNow = view.getView().fov;
      const res = cameraFromMarkers(all, work.width, work.height, focalFromFov(fovNow, work.height));
      if (!res.ok) { say(`Could not work out where the camera is: ${res.reason}.`, 'err'); return; }
      if (res.error > 4) {
        say(`The markers don't agree with each other (about ${res.error.toFixed(0)} pixels apart). Did the camera or the sheet move? Keep both still and try again; check the sheet was printed at 100 %.`, 'warn');
        return;
      }
      view.setFromCamera(res.cam, work.height);
      const b = baseFromStickers(all, res.cam, opts.raise);
      opts.base = b.ok ? { x: b.x, y: b.y, yaw: b.yaw } : null;
      opts.layout = 'overlay';
      placeCanvas();
      showValues();
      save();
      const n = res.markers.length;
      const lens = res.focalMeasured ? `the lens sees ${view.getView().fov.toFixed(0)}° top to bottom`
        : 'the lens could not be measured from so few markers, so the Lens setting was kept';
      const sheetN = res.markers.filter((id) => SHEET.markers.some((m) => m.id === id)).length;
      say(`Found ${sheetN} of ${SHEET.markers.length} markers: the 3D view now matches the camera, to about ${Math.max(0.1, res.error).toFixed(1)} pixels; ${lens}.`, 'ok');
      if (b.ok) {
        const way = (v, plus, minus) => `${Math.abs(v).toFixed(0)} mm ${v >= 0 ? plus : minus}`;
        say(`Found the base by its sticker${b.markers.length > 1 ? 's' : ''}: it stands ${way(b.x, 'forward', 'back')} and ${way(b.y, 'to the left', 'to the right')} of the outline, turned ${Math.abs(b.yaw).toFixed(1)}° ${b.yaw >= 0 ? 'anticlockwise' : 'clockwise'}. The simulated arm stands there too.`, 'ok');
      } else if (b.reason !== 'no base sticker in the picture') {
        say(`The base stickers were found, but ${b.reason}: the arm is taken to stand on the outline. Check the stickers are on the right corners, their tops towards the arm's front.`, 'warn');
      }
    } finally {
      searching = false;
      btn.removeAttribute('aria-busy');
    }
  }

  // ---- controls --------------------------------------------------------------------------------------
  root.addEventListener('click', async (e) => {
    const b = e.target.closest('button');
    if (!b) return;
    if (b.dataset.layout) {
      opts.layout = b.dataset.layout;
      if (opts.layout === 'overlay' && !stream) say('Start the camera to see the arm on top of the picture.', 'warn');
      placeCanvas(); showValues(); save();
      return;
    }
    const act = b.dataset.act;
    if (act === 'start') await startCamera();
    else if (act === 'stop') { stopCamera(); say('Camera off.'); }
    else if (act === 'find') await findSheet();
    else if (act === 'reset') {
      await ensureView();
      const { DEFAULT_VIEW } = await import('./sim-view.js');
      view?.setView(DEFAULT_VIEW);
      showValues(); save();
    } else if (act === 'print-stickers') {
      try {
        AR = AR || await loadAruco();
        if (!printSheet(stickersSvg(AR), 'RoboArm base stickers', 'A4 portrait')) say('The browser blocked the new window. Allow pop-ups for this page, then press Print again.', 'warn');
      } catch (err) {
        say(`Could not make the stickers: ${err.message}`, 'err');
      }
    } else if (act === 'print') {
      try {
        AR = AR || await loadAruco();
        if (!printSheet(sheetSvg(AR))) say('The browser blocked the new window. Allow pop-ups for this page, then press Print again.', 'warn');
      } catch (err) {
        say(`Could not make the sheet: ${err.message}`, 'err');
      }
    }
  });

  root.addEventListener('change', (e) => {
    if (e.target.dataset.act === 'device') startCamera(e.target.value);
  });

  root.addEventListener('input', (e) => {
    const k = e.target.dataset.opt;
    if (!k) return;
    const v = e.target.type === 'checkbox' ? e.target.checked : Number(e.target.value);
    if (k === 'fov') view?.setFov(v);
    else if (k === 'roll') view?.setRoll(v);
    else if (k === 'raise') { if (Number.isFinite(v) && v >= 0) opts.raise = v; }
    else opts[k] = v;
    applyOpts();
    showValues();
    save();
  });

  // double-click a slider: back to its usual value, as on the Move tab
  root.addEventListener('dblclick', (e) => {
    const k = e.target.dataset?.opt;
    if (k === 'roll') { view?.setRoll(0); showValues(); save(); }
  });

  video.addEventListener('loadedmetadata', resize);
  showValues();

  // ---- lending the view to the Gamepad and Point tabs ---------------------------------------------------------
  /** Show the 3D arm in host (the Gamepad tab): over the camera picture if this tab was lined up (the
   *  camera starts if the browser already allows it), or on its own, with the view cube. The Point tab too. */
  async function lend(host, onChange = () => {}) {
    lent = host;
    onLentChange = onChange;
    padOwn = false;                               // a lined-up camera picture comes first
    host.append(stage);
    ensureView();
    if (linedUp() && !stream && await cameraAllowed()) {
      lentCamera = true;
      await startCamera();
      if (!stream) lentCamera = false;
    }
    if (lent !== host) return;                    // given back meanwhile
    if (stream) video.play().catch(() => {});
    placeCanvas();
    view?.start();
  }

  async function cameraAllowed() {
    try {
      return (await navigator.permissions.query({ name: 'camera' })).state === 'granted';
    } catch {
      return false;
    }
  }

  /** The view comes back to this tab. A camera started only for the Gamepad tab stops. */
  function giveBack() {
    if (!lent) return;
    if (view) leavePadView();
    save();
    lent = null;
    onLentChange = () => {};
    $('.cam-angles', root).before(stage);
    const started = lentCamera;
    lentCamera = false;
    // a camera started for the Gamepad tab stops, unless the page goes on to this tab (shown just after)
    setTimeout(() => { if (started && !visible && !lent) stopCamera(); }, 0);
    if (stream) video.play().catch(() => {});
    placeCanvas();
    showValues();
    if (!visible) view?.stop();
  }

  // ---- called by the page ----------------------------------------------------------------------------
  return {
    lend,
    giveBack,
    /** The 3D view (sim-view.js) once loaded, for the Point tab; null before. */
    get view() { return view; },
    /** How high the arm's base stands above the sheet / table, mm (tab 6 setting). */
    get raise() { return opts.raise; },
    /** For the Gamepad tab: is the arm drawn over the camera picture? */
    get overlayOn() { return overlayOn(); },
    get linedUp() { return linedUp(); },
    /** For the Gamepad tab: it shows its own view although the camera picture could be shown (📷). */
    get padOwn() { return padOwn && linedUp() && Boolean(stream); },
    /** For recording on the Gamepad tab: the camera's stream (null while off) and its <video>. */
    get stream() { return stream; },
    get video() { return video; },
    /** The Gamepad tab wants the camera for a recording: start it (the browser may ask), as for a lined-up
     *  camera, so it stops again when the tab gives the view back. -> true if it runs. */
    async startForTab() {
      if (stream) return true;
      if (!lent) return false;
      lentCamera = true;
      await startCamera();
      if (!stream) { lentCamera = false; return false; }
      placeCanvas();
      return true;
    },
    show(on) {
      visible = on;
      if (on) {
        ensureView();
        placeCanvas();
        view?.start();
      } else if (!lent) {
        view?.stop();
      }
    },
    /** After every reading: copy the real arm's angles to the simulated one. */
    refresh() {
      const arm = getArm();
      if (!arm) return;
      const parts = [];
      JOINTS.forEach((j, i) => {
        const s = arm.state(j.key);
        const ok = s?.online && s.fb;
        if (ok) lastDeg[i] = s.angle;
        parts.push(ok ? `${j.name} <strong>${sgn(s.angle)}°</strong>` : `${j.name} <span class="h-bad">not connected</span>`);
      });
      view?.setAngles(lastDeg);
      $('.cam-angles', root).innerHTML = `The simulated arm copies: ${parts.join(' · ')}`;
    },
    stopCamera() { stopCamera(); },
  };
}
