// The printed marker sheet: the arm stands on it, and the camera finds it to line up the 3D view.
// The layout is SHEET in camera-pose.js; the markers come from js-aruco2's dictionary.
import { SHEET, worldToPage } from './camera-pose.js';
import { ARUCO_BASE } from './vendor.js';

let arucoLoading = null;

/** Loads js-aruco2 (plain scripts that define window.CV and window.AR) once. */
export function loadAruco() {
  if (!arucoLoading) {
    const add = (file) => new Promise((resolve, reject) => {
      const s = document.createElement('script');
      s.src = ARUCO_BASE + file;
      s.onload = resolve;
      s.onerror = () => reject(new Error(`Could not load ${s.src}`));
      document.head.append(s);
    });
    arucoLoading = add('cv.js').then(() => add('aruco.js')).then(() => window.AR);
    arucoLoading.catch(() => { arucoLoading = null; });
  }
  return arucoLoading;
}

/** The sheet as SVG, in millimetres. AR = js-aruco2. */
export function sheetSvg(AR) {
  const dict = new AR.Dictionary(SHEET.dictionary);
  const n = Math.sqrt(dict.nBits);             // data cells per side (6)
  const cell = SHEET.marker / (n + 2);         // + the black border, one cell wide
  const parts = [];
  for (const m of SHEET.markers) {
    const bits = dict.codeList[m.id];
    parts.push(`<rect x="${m.x}" y="${m.y}" width="${SHEET.marker}" height="${SHEET.marker}" fill="#000"/>`);
    for (let y = 0; y < n; y++) {
      for (let x = 0; x < n; x++) {
        if (bits[y * n + x] === '1') {
          // a hair bigger than the cell so neighbouring white cells print without seams
          parts.push(`<rect x="${(m.x + (x + 1) * cell).toFixed(3)}" y="${(m.y + (y + 1) * cell).toFixed(3)}" width="${(cell + 0.02).toFixed(3)}" height="${(cell + 0.02).toFixed(3)}" fill="#fff"/>`);
        }
      }
    }
  }
  const b = SHEET.base;
  const [bx0, by0] = worldToPage(b.x1 / 1000, b.y1 / 1000);
  const [bx1, by1] = worldToPage(b.x0 / 1000, b.y0 / 1000);
  const [ox, oy] = [SHEET.origin.x, SHEET.origin.y];
  const midX = (bx0 + bx1) / 2;
  const text = (x, y, size, s, extra = '') => `<text x="${x}" y="${y}" font-size="${size}" font-family="sans-serif" text-anchor="middle" ${extra}>${s}</text>`;
  return `<svg xmlns="http://www.w3.org/2000/svg" width="${SHEET.width}mm" height="${SHEET.height}mm" viewBox="0 0 ${SHEET.width} ${SHEET.height}">
  <rect width="${SHEET.width}" height="${SHEET.height}" fill="#fff"/>
  ${parts.join('\n  ')}
  <rect x="${bx0}" y="${by0}" width="${bx1 - bx0}" height="${by1 - by0}" fill="none" stroke="#000" stroke-width="0.5" stroke-dasharray="3 2"/>
  ${text(midX, by0 + 14, 5, 'Stand the arm\'s base here')}
  ${text(midX, by0 + 21, 3.2, 'edges on the dashed line', 'fill="#555"')}
  <line x1="${ox - 4}" y1="${oy}" x2="${ox + 4}" y2="${oy}" stroke="#000" stroke-width="0.3"/>
  <line x1="${ox}" y1="${oy - 4}" x2="${ox}" y2="${oy + 4}" stroke="#000" stroke-width="0.3"/>
  <line x1="${midX}" y1="${by0 - 3}" x2="${midX}" y2="${by0 - 30}" stroke="#000" stroke-width="1"/>
  <path d="M ${midX - 4} ${by0 - 24} L ${midX} ${by0 - 32} L ${midX + 4} ${by0 - 24} Z" fill="#000"/>
  ${text(midX, by0 - 36, 5, 'FRONT OF THE ARM', 'font-weight="bold"')}
  ${text(midX, by1 + 8, 3.4, 'With the Base joint at 0°, the arm leans this way (towards FRONT) when the Shoulder goes below 0°.')}
  <line x1="${midX - 50}" y1="${SHEET.height - 22}" x2="${midX + 50}" y2="${SHEET.height - 22}" stroke="#000" stroke-width="0.6"/>
  <line x1="${midX - 50}" y1="${SHEET.height - 25}" x2="${midX - 50}" y2="${SHEET.height - 19}" stroke="#000" stroke-width="0.6"/>
  <line x1="${midX + 50}" y1="${SHEET.height - 25}" x2="${midX + 50}" y2="${SHEET.height - 19}" stroke="#000" stroke-width="0.6"/>
  ${text(midX, SHEET.height - 14, 3.4, 'This line must measure exactly 100 mm. If not, print again at 100 % (turn off "fit to page").')}
  ${text(midX, SHEET.height - 8, 3, 'RoboArm camera sheet · keep it flat and do not cover the black squares', 'fill="#555"')}
</svg>`;
}

/** Opens the sheet in a new window, ready to print on A4 (landscape). */
export function printSheet(svg) {
  const html = `<!DOCTYPE html><html><head><meta charset="utf-8"><title>RoboArm camera sheet</title>
<style>@page { size: A4 landscape; margin: 0 } html, body { margin: 0 } svg { display: block }
@media screen { body { background: #888; padding: 1rem } svg { background: #fff; margin: auto; box-shadow: 0 2px 8px #0005 } }</style>
</head><body>${svg}<script>window.onload = () => setTimeout(() => window.print(), 300);<\/script></body></html>`;
  const url = URL.createObjectURL(new Blob([html], { type: 'text/html' }));
  const w = window.open(url, '_blank');
  setTimeout(() => URL.revokeObjectURL(url), 60000);
  return Boolean(w);
}
