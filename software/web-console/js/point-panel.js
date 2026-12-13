// Tab 10 · Point (experimental): click a spot on the camera picture (lined up on tab 6) and the gripper's tip
// goes there, a little above the table. Step 1 of "Arm Perception" (GitHub discussion #26): it measures how
// well the camera, the line-up and the arm agree, before the page tries to find objects by itself.
//
// The 3D view is borrowed from the Camera tab (camera.lend), as on the Gamepad tab. point.js plans the path;
// it is streamed through the arm's jog (startJog / setJogTarget), so STOP, the joint ranges and "the joints
// hold when it ends" are the same as for the gamepad.
import { POINT, follower, planPoint, tipError } from './point.js';

const $ = (sel, root) => root.querySelector(sel);
const sgn = (x, d = 0) => `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(d)}`;
const WHO = 'Point control';
const SETTLE_MS = 800;         // after the last target, wait this long before measuring where the tip is

export function createPointPanel({ root, getArm, run, say, camera }) {
  const arm = () => getArm();
  const c = { visible: false, spot: null, plan: null, follow: null, raf: 0, last: 0, down: null, hover: POINT.hoverMm, speed: POINT.speedMm };

  root.innerHTML = `
    <p class="experimental"><strong>Experimental.</strong> This tab is new and still being tried out: keep a hand
      near <kbd>Space</kbd> (STOP), and tell us how it went in the
      <a href="https://github.com/spinworks-tech/RoboArm/discussions/26" target="_blank" rel="noopener">Arm Perception discussion</a>.</p>
    <p class="intro"><strong>Click a spot on the table</strong> in the picture below, then press <strong>Go there</strong>:
      the gripper's tip goes up, round the base and down until it is a little above that spot. With the camera
      lined up on tab 6 · Camera, put a coin on the table, click it, and see how close the tip gets: that is how
      well the camera, the line-up and the arm agree.</p>
    <div class="pad-view pt-view"></div>
    <p class="muted pad-view-note pt-view-note"></p>
    <article class="pt-panel">
      <p data-spot>No spot yet: click the table in the picture.</p>
      <p data-plan class="muted"></p>
      <div class="pt-settings">
        <label>Stop above the table <input type="number" data-opt="hover" min="${POINT.minHover}" max="${POINT.maxHover}" step="5" value="${POINT.hoverMm}" class="inline-num"> mm
          <small>How high the tip stays above the spot. Start high; go lower once it is close.</small></label>
        <label>Speed <input type="number" data-opt="speed" min="${POINT.minSpeed}" max="${POINT.maxSpeed}" step="5" value="${POINT.speedMm}" class="inline-num"> mm/s
          <small>How fast the tip moves along the way.</small></label>
      </div>
      <div class="row">
        <button data-act="go" disabled>Go there</button>
        <button class="secondary outline" data-act="stop" disabled>Stop (joints hold)</button>
      </div>
      <p data-result></p>
    </article>`;

  const host = $('.pt-view', root);

  // ---- the spot ----
  function showNote() {
    $('.pt-view-note', root).innerHTML = camera.overlayOn
      ? 'The arm is drawn over the camera picture (lined up on tab 6 · Camera): click where the tip should go. The green rings are where the page thinks you clicked on the table.'
      : camera.linedUp
        ? 'This is the simulated arm. Clicking it works too, but to point at real things, show the camera picture (📷), or start the camera once on tab 6 · Camera.'
        : 'This is the simulated arm: you can click its table to try the tab. To point at real things, line up the camera once on tab 6 · Camera.';
  }

  const angles = (a) => Object.fromEntries(a.states.map((s) => [s.joint.key, s.angle]));
  const ready = (a) => a && a.states.every((s) => s.online && s.fb);

  function replan() {
    const a = arm();
    if (!c.spot) return;
    if (!ready(a)) {
      c.plan = { ok: false, why: 'Every joint must be connected to plan the move.' };
    } else {
      c.plan = planPoint(angles(a), c.spot, { hover: c.hover, raise: camera.raise, ranges: a.ranges() });
    }
    draw();
  }

  function draw() {
    const view = camera.view;
    const reach = c.spot ? Math.hypot(c.spot.x, c.spot.y) : 0;
    $('[data-spot]', root).textContent = c.spot
      ? `Spot: ${c.spot.x.toFixed(0)} mm in front of the base, ${Math.abs(c.spot.y).toFixed(0)} mm to its ${c.spot.y >= 0 ? 'left' : 'right'} (${reach.toFixed(0)} mm from its axis).`
      : 'No spot yet: click the table in the picture.';
    const p = c.plan;
    $('[data-plan]', root).textContent = !p ? '' : p.ok
      ? `The way there: ${p.length.toFixed(0)} mm, about ${Math.ceil(p.length / c.speed + p.glideS)} s${p.glide ? ', after first bending the elbow to the ready pose' : ''}.`
      : p.why;
    $('[data-plan]', root).classList.toggle('h-bad', Boolean(p && !p.ok));
    const going = Boolean(c.follow);
    $('[data-act=go]', root).disabled = going || !(p && p.ok);
    $('[data-act=stop]', root).disabled = !going;
    if (!view) return;
    if (!c.visible || !c.spot) { view.setMarks(null); return; }
    const raise = camera.raise;
    view.setMarks({
      ok: Boolean(p?.ok),
      spot: { x: c.spot.x, y: c.spot.y, z: -raise + 0.5 },
      goal: { x: c.spot.x, y: c.spot.y, z: c.hover - raise },
      path: p?.ok ? p.pts : null,
    });
  }

  // a click (not a drag) on the 3D view: the table point under it
  host.addEventListener('pointerdown', (e) => {
    if (e.target.classList?.contains('sim-canvas') && e.button === 0) c.down = { x: e.clientX, y: e.clientY, t: performance.now() };
  });
  host.addEventListener('pointerup', (e) => {
    const d = c.down;
    c.down = null;
    if (!d || Math.hypot(e.clientX - d.x, e.clientY - d.y) > 5 || performance.now() - d.t > 600) return;
    if (c.follow) { say('The arm is moving: wait until it arrives, or press Stop.', 'warn'); return; }
    const view = camera.view;
    const hit = view?.pickTable(e.clientX, e.clientY);
    if (!hit) { say('That is above the horizon: click the table.', 'warn'); return; }
    c.spot = { x: hit[0] * 1000, y: hit[1] * 1000 };
    $('[data-result]', root).textContent = '';
    replan();
  });

  root.addEventListener('input', (e) => {
    const k = e.target.dataset.opt;
    const v = Number(e.target.value);
    if (!Number.isFinite(v)) return;
    if (k === 'hover') c.hover = Math.min(POINT.maxHover, Math.max(POINT.minHover, v));
    if (k === 'speed') c.speed = Math.min(POINT.maxSpeed, Math.max(POINT.minSpeed, v));
    if (k && !c.follow) replan();
  });

  // ---- going there ----
  async function go() {
    const a = arm();
    replan();                                   // from where the arm is now
    if (!c.plan?.ok || c.follow) return;
    const plan = c.plan;
    const [ok] = await run(a.startJog(WHO));
    if (!ok) return;
    c.follow = follower(plan, angles(a), c.speed);
    c.goal = plan.goal;
    c.last = 0;
    $('[data-result]', root).textContent = 'Going…';
    draw();
    c.raf = requestAnimationFrame(frame);
  }

  function frame(t) {
    const a = arm();
    if (!c.follow) return;
    if (!a?.jogOn) {                            // STOP, a motor off, a lost joint: the arm said why
      c.follow = null;
      $('[data-result]', root).textContent = 'Stopped before arriving.';
      draw();
      return;
    }
    const dt = c.last ? Math.min(0.1, (t - c.last) / 1000) : 0;
    c.last = t;
    const { q, done } = c.follow.step(dt);
    a.setJogTarget(q);
    if (!done) { c.raf = requestAnimationFrame(frame); return; }
    c.follow = null;
    draw();
    const goal = c.goal;
    $('[data-result]', root).textContent = 'Arriving…';
    setTimeout(async () => {
      const b = arm();
      if (!b?.jogOn || b.jog?.who !== WHO) { $('[data-result]', root).textContent = 'Stopped before arriving.'; return; }
      const err = tipError(angles(b), goal);
      await run(b.stopJog(`Point: arrived above the spot. The joints hold there.`));
      $('[data-result]', root).innerHTML = `Arrived. The servos put the tip <strong>${err.toFixed(0)} mm</strong> from where it was sent`
        + ` (${goal.x.toFixed(0)}, ${sgn(goal.y)}, ${(goal.z + camera.raise).toFixed(0)} mm above the table).`
        + ' Now look at the real arm: is the tip above the spot you clicked?';
      replan();
    }, SETTLE_MS);
  }

  async function stop(msg = 'Point control stopped: the joints hold where they are.') {
    c.follow = null;
    cancelAnimationFrame(c.raf);
    const a = arm();
    if (a?.jogOn && a.jog?.who === WHO) await run(a.stopJog(msg));
    draw();
  }

  root.addEventListener('click', (e) => {
    const act = e.target.closest('[data-act]')?.dataset.act;
    if (act === 'go') go();
    else if (act === 'stop') stop();
  });

  return {
    show(on) {
      if (on === c.visible) return;
      c.visible = on;
      if (on) {
        camera.lend(host, showNote).then(() => { showNote(); replan(); draw(); });
      } else {
        if (c.follow) stop('Point control ended: you left the Point tab. The joints hold where they are.');
        camera.view?.setMarks(null);
        camera.giveBack();
      }
    },
    /** After every reading: the plan follows the arm while it stands still. */
    refresh() {
      if (c.visible && !c.follow && c.spot && !arm()?.jogOn) {
        const now = performance.now();
        if (!c.replanned || now - c.replanned > 1000) { c.replanned = now; replan(); }
      }
    },
  };
}
