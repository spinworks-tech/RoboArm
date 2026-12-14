// The printed marker sheet: the arm stands on it, and the camera finds it to line up the 3D view.
// The layout is SHEET in camera-pose.js; the markers come from js-aruco2's dictionary.
import { BASE_STICKERS, SHEET, worldToPage } from './camera-pose.js';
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

/** One marker as SVG rects: its black square's top-left at (x0, y0) mm, side size mm. */
function markerRects(dict, id, x0, y0, size) {
  const n = Math.sqrt(dict.nBits);             // data cells per side (6)
  const cell = size / (n + 2);                 // + the black border, one cell wide
  const bits = dict.codeList[id];
  const parts = [`<rect x="${x0}" y="${y0}" width="${size}" height="${size}" fill="#000"/>`];
  for (let y = 0; y < n; y++) {
    for (let x = 0; x < n; x++) {
      if (bits[y * n + x] === '1') {
        // a hair bigger than the cell so neighbouring white cells print without seams
        parts.push(`<rect x="${(x0 + (x + 1) * cell).toFixed(3)}" y="${(y0 + (y + 1) * cell).toFixed(3)}" width="${(cell + 0.02).toFixed(3)}" height="${(cell + 0.02).toFixed(3)}" fill="#fff"/>`);
      }
    }
  }
  return parts;
}

const svgText = (x, y, size, s, extra = '') => `<text x="${x}" y="${y}" font-size="${size}" font-family="sans-serif" ${extra.includes('text-anchor') ? '' : 'text-anchor="middle" '}${extra}>${s}</text>`;

/** The sheet as SVG, in millimetres. AR = js-aruco2. */
export function sheetSvg(AR) {
  const dict = new AR.Dictionary(SHEET.dictionary);
  const parts = SHEET.markers.flatMap((m) => markerRects(dict, m.id, m.x, m.y, SHEET.marker));
  const b = SHEET.base;
  const [bx0, by0] = worldToPage(b.x1 / 1000, b.y1 / 1000);
  const [bx1, by1] = worldToPage(b.x0 / 1000, b.y0 / 1000);
  const [ox, oy] = [SHEET.origin.x, SHEET.origin.y];
  const midX = (bx0 + bx1) / 2;
  const text = svgText;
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

/**
 * The base stickers as SVG (A4 portrait, mm): each marker with a white border and a cut line, and a map of
 * the base's top seen from above, showing where each goes. AR = js-aruco2.
 */
export function stickersSvg(AR) {
  const dict = new AR.Dictionary(SHEET.dictionary);
  const s = BASE_STICKERS.marker, pad = BASE_STICKERS.border;   // white border inside the cut line
  const parts = [];
  // the base's top, from above, 1:1, the arm's front at the top of the page (as on the camera sheet)
  const b = SHEET.base, ox = 105, oy = 150;    // page point of the base joint's axis
  const P = (x, y) => [ox - y, oy - x];        // base mm -> page mm
  const [bx0, by0] = P(b.x1, b.y1), [bx1, by1] = P(b.x0, b.y0);
  parts.push(`<rect x="${bx0}" y="${by0}" width="${bx1 - bx0}" height="${by1 - by0}" fill="none" stroke="#000" stroke-width="0.5"/>`);
  parts.push(`<rect x="${ox - 24.5}" y="${oy - 10}" width="34" height="20" fill="#ddd" stroke="#999" stroke-width="0.3"/>`);
  parts.push(svgText(ox - 7.5, oy + 1.5, 3, 'base servo', 'fill="#555"'));
  parts.push(svgText((bx0 + bx1) / 2, by0 - 14, 5, 'FRONT OF THE ARM', 'font-weight="bold"'));
  parts.push(`<path d="M ${ox - 4} ${by0 - 4} L ${ox} ${by0 - 10} L ${ox + 4} ${by0 - 4} Z" fill="#000"/>`);
  parts.push(svgText(bx0 + 2, by1 + 8, 3.4, 'dock side', 'text-anchor="start" fill="#555"'));
  parts.push(svgText(bx1 - 2, by1 + 8, 3.4, 'right side', 'text-anchor="end" fill="#555"'));
  for (const m of BASE_STICKERS.markers) {
    const [cx, cy] = P(m.x, m.y);
    const w = s + 2 * pad;                     // the cut sticker
    parts.push(`<rect x="${cx - w / 2}" y="${cy - w / 2}" width="${w}" height="${w}" fill="none" stroke="#000" stroke-width="0.4" stroke-dasharray="1.5 1"/>`);
    parts.push(svgText(cx, cy + 1.5, 4, `sticker ${m.id}`));
  }
  parts.push(svgText(105, by1 + 18, 3.6, 'The base\'s top seen from above, actual size: push each sticker into its corner (dashed),'));
  parts.push(svgText(105, by1 + 23, 3.6, 'edges flush with the base\'s edges, the small arrow on it towards the arm\'s front.'));
  // the stickers to cut out
  BASE_STICKERS.markers.forEach((m, i) => {
    const x0 = 55 + i * 70, y0 = 30;
    parts.push(`<rect x="${x0 - pad}" y="${y0 - pad}" width="${s + 2 * pad}" height="${s + 2 * pad}" fill="none" stroke="#999" stroke-width="0.25" stroke-dasharray="2 1"/>`);
    parts.push(...markerRects(dict, m.id, x0, y0, s));
    parts.push(`<path d="M ${x0 + s / 2 - 1.2} ${y0 - 0.4} L ${x0 + s / 2} ${y0 - 1.8} L ${x0 + s / 2 + 1.2} ${y0 - 0.4} Z" fill="#000"/>`);
    parts.push(svgText(x0 + s / 2, y0 + s + pad + 5, 3.6, `sticker ${m.id}`));
  });
  parts.push(svgText(105, 16, 5, 'RoboArm base stickers', 'font-weight="bold"'));
  parts.push(svgText(105, 22, 3.2, 'Print at 100 %. Cut along the grey lines, keeping the white border. The black square must measure ' + s + ' mm.', 'fill="#555"'));
  return `<svg xmlns="http://www.w3.org/2000/svg" width="210mm" height="297mm" viewBox="0 0 210 297">
  <rect width="210" height="297" fill="#fff"/>
  ${parts.join('\n  ')}
</svg>`;
}

/** Opens a sheet in a new window, ready to print (A4 landscape unless told otherwise). */
export function printSheet(svg, title = 'RoboArm camera sheet', size = 'A4 landscape') {
  const html = `<!DOCTYPE html><html><head><meta charset="utf-8"><title>${title}</title>
<style>@page { size: ${size}; margin: 0 } html, body { margin: 0 } svg { display: block }
@media screen { body { background: #888; padding: 1rem } svg { background: #fff; margin: auto; box-shadow: 0 2px 8px #0005 } }</style>
</head><body>${svg}<script>window.onload = () => setTimeout(() => window.print(), 300);<\/script></body></html>`;
  const url = URL.createObjectURL(new Blob([html], { type: 'text/html' }));
  const w = window.open(url, '_blank');
  setTimeout(() => URL.revokeObjectURL(url), 60000);
  return Boolean(w);
}
