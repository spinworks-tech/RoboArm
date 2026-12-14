// Video recording for the Gamepad tab: the camera picture alone, or the camera picture with the simulated
// arm drawn on top (as the tab shows it once the camera is lined up on tab 6). MediaRecorder writes MP4
// where the browser can (Chrome / Edge 126 and later), otherwise WebM. Web only.

/** The formats tried, best first. */
export const VIDEO_TYPES = [
  'video/mp4;codecs=avc1.42E01E',
  'video/mp4;codecs=avc1',
  'video/mp4',
  'video/webm;codecs=vp9',
  'video/webm;codecs=vp8',
  'video/webm',
];

export const REC = { fps: 30, bitsPerSecond: 5_000_000, maxMinutes: 30 };

/** The first type the browser can record -> { type, ext } or null. */
export function pickType(isSupported) {
  for (const type of VIDEO_TYPES) {
    if (isSupported(type)) return { type, ext: type.startsWith('video/mp4') ? 'mp4' : 'webm' };
  }
  return null;
}

/** roboarm-2026-12-14-153012-overlay.mp4 */
export function fileName(date, what, ext) {
  const p = (n) => String(n).padStart(2, '0');
  const d = `${date.getFullYear()}-${p(date.getMonth() + 1)}-${p(date.getDate())}`;
  const t = `${p(date.getHours())}${p(date.getMinutes())}${p(date.getSeconds())}`;
  return `roboarm-${d}-${t}-${what}.${ext}`;
}

/** 83 s -> "1:23"; bytes -> "4.2 MB". */
export function clock(s) {
  const n = Math.max(0, Math.floor(s));
  return `${Math.floor(n / 60)}:${String(n % 60).padStart(2, '0')}`;
}
export function size(bytes) {
  return bytes < 1e6 ? `${Math.max(1, Math.round(bytes / 1e3))} kB` : `${(bytes / 1e6).toFixed(1)} MB`;
}

/**
 * Starts a recording. what = 'camera' (stream: the camera's MediaStream) or 'overlay' (video: the camera's
 * <video>, view: the 3D view, drawn on top after each of its frames). -> { stop(), seconds(), bytes() };
 * onDone({ blob, name, seconds }) once stopped.
 */
export function startRecording({ what, stream, video, view, onDone }) {
  const kind = pickType((t) => globalThis.MediaRecorder?.isTypeSupported?.(t));
  if (!kind) throw new Error('This browser cannot record video.');
  let source, unhook = () => {};
  if (what === 'camera') {
    source = new MediaStream(stream.getVideoTracks().map((t) => t.clone()));
  } else {
    const comp = document.createElement('canvas');
    comp.width = video.videoWidth || 1280;
    comp.height = video.videoHeight || 720;
    const ctx = comp.getContext('2d');
    // right after the 3D view draws a frame its canvas still holds it, so it can be copied
    unhook = view.onFrame(() => {
      ctx.drawImage(video, 0, 0, comp.width, comp.height);
      ctx.drawImage(view.canvas, 0, 0, comp.width, comp.height);
    });
    source = comp.captureStream(REC.fps);
  }
  const rec = new MediaRecorder(source, { mimeType: kind.type, videoBitsPerSecond: REC.bitsPerSecond });
  const chunks = [];
  let bytes = 0;
  const t0 = performance.now();
  let t1 = 0;
  rec.ondataavailable = (e) => { if (e.data.size) { chunks.push(e.data); bytes += e.data.size; } };
  rec.onstop = () => {
    unhook();
    for (const t of source.getTracks()) t.stop();
    const seconds = ((t1 || performance.now()) - t0) / 1000;
    onDone({ blob: new Blob(chunks, { type: kind.type.split(';')[0] }), name: fileName(new Date(), what, kind.ext), seconds, ext: kind.ext });
  };
  rec.start(1000);
  return {
    ext: kind.ext,
    stop() { if (rec.state !== 'inactive') { t1 = performance.now(); rec.stop(); } },
    seconds: () => ((t1 || performance.now()) - t0) / 1000,
    bytes: () => bytes,
  };
}
