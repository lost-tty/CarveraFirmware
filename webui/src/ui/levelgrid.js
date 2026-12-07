// Bed-leveling grid parser, WebGL 3D/2D overlay buffers, and numeric matrix view.
import { h } from 'preact';
import { S, update, log } from '../store.js';

let levelSeq = 0;
export function refreshLevel() {
  if (S.link !== 'up') return Promise.resolve(null);
  const seq = ++levelSeq;
  return fetch('/cmd/level')
    .then(r => { if (!r.ok) throw new Error(r.status); return r.text(); })
    .then(t => {
      if (seq !== levelSeq) return null;
      const grid = parseLevel(t);
      update(st => {
        st.level = grid;
        if (grid && grid.active) st.alPreview = false;
      }, 'level');
      return grid;
    })
    .catch(e => { log('Level refresh failed: ' + e.message); return null; });
}

export function parseLevel(text) {
  const lines = (text || '').trim().split(/\r?\n/).filter(Boolean);
  if (!lines.length || (!lines[0].startsWith('on ') && !lines[0].startsWith('paused '))) return null;
  const hdr = lines[0].split(/\s+/);
  const active = hdr[0] === 'on';
  const nx = +hdr[1], ny = +hdr[2];
  const x0 = +hdr[3], y0 = +hdr[4], w = +hdr[5], d = +hdr[6], delta = +hdr[7];
  if (!(nx >= 2 && ny >= 2) || lines.length < 1 + ny) return null;
  if (![x0, y0, w, d, delta].every(Number.isFinite)) return null;
  const z = [];
  for (let y = 0; y < ny; y++) {
    const row = lines[1 + y].trim().split(/\s+/).map(Number);
    if (row.length < nx || row.some(v => !Number.isFinite(v))) return null;
    z.push(...row.slice(0, nx));
  }
  return { active, nx, ny, x0, y0, w, d, delta, z };
}

function zRgb(t) {
  const c = Math.max(-1, Math.min(1, t));
  if (c < 0) {
    const k = c + 1; // 0 (blue) -> 1 (green)
    return [(59 + (34 - 59) * k) / 255, (130 + (197 - 130) * k) / 255, (246 + (94 - 246) * k) / 255];
  }
  const k = c; // 0 (green) -> 1 (orange-red)
  return [(34 + (239 - 34) * k) / 255, (197 + (92 - 197) * k) / 255, (94 + (48 - 94) * k) / 255];
}

function gridStats(g) {
  if (!g || !(g.nx >= 2 && g.ny >= 2 && g.z && g.z.length >= g.nx * g.ny)) return null;
  let lo = Infinity, hi = -Infinity;
  for (const v of g.z) { if (v < lo) lo = v; if (v > hi) hi = v; }
  const span = hi - lo;
  return { lo, hi, span, mid: (hi + lo) / 2, half: Math.max(span / 2, 0.005) };
}

// Build WebGL triangle & wireframe buffers (in machine coords) for 2D/3D view overlay.
// mode: 'active' | 'paused' | 'preview'
export function levelBuffers(grid, baseZ, mode = 'active') {
  const st = gridStats(grid);
  if (!st) return [new Float32Array(0), new Float32Array(0)];
  const { nx, ny, x0, y0, w, d, z } = grid;
  const { span, mid, half } = st;
  const isPrev = mode === 'preview', isPaused = mode === 'paused';
  const flat = isPrev || isPaused || span < 1e-4;
  const exag = flat ? 0 : Math.min(25, 2.5 / half);

  const pt = (ix, iy) => {
    const zv = z[ix + iy * nx];
    const t = flat ? 0 : (zv - mid) / half;
    return [x0 + (ix / (nx - 1)) * w, y0 + (iy / (ny - 1)) * d, baseZ + (zv - mid) * exag, t];
  };
  const colOf = t => isPrev ? [0.35, 0.80, 0.82]
                   : isPaused ? [0.55, 0.58, 0.64] : zRgb(t);

  const tris = [], lines = [];
  if (mode === 'active') {
    const pushV = p => {
      const c = colOf(p[3]);
      tris.push(p[0], p[1], p[2], 0, 0, 1, c[0], c[1], c[2], 0.30);
    };
    for (let iy = 0; iy < ny - 1; iy++) {
      for (let ix = 0; ix < nx - 1; ix++) {
        const a = pt(ix, iy), b = pt(ix + 1, iy), c = pt(ix + 1, iy + 1), e = pt(ix, iy + 1);
        pushV(a); pushV(b); pushV(c);
        pushV(a); pushV(c); pushV(e);
      }
    }
  }
  const edgeA = isPrev ? 0.50 : isPaused ? 0.38 : 0.95;
  const dotA = isPaused ? 0.55 : 1;
  const seg = (p, q) => {
    const cp = colOf(p[3]), cq = colOf(q[3]);
    lines.push(p[0], p[1], p[2] + 0.04, cp[0], cp[1], cp[2], edgeA,
               q[0], q[1], q[2] + 0.04, cq[0], cq[1], cq[2], edgeA);
  };
  const r = Math.min(2.0, Math.min(Math.abs(w) / (nx - 1), Math.abs(d) / (ny - 1)) * 0.16);
  for (let iy = 0; iy < ny; iy++) {
    for (let ix = 0; ix < nx; ix++) {
      const p = pt(ix, iy), cp = isPrev ? [0.95, 0.74, 0.30] : colOf(p[3]);
      if (ix + 1 < nx) seg(p, pt(ix + 1, iy));
      if (iy + 1 < ny) seg(p, pt(ix, iy + 1));
      lines.push(p[0] - r, p[1], p[2] + 0.08, cp[0], cp[1], cp[2], dotA,
                 p[0] + r, p[1], p[2] + 0.08, cp[0], cp[1], cp[2], dotA,
                 p[0], p[1] - r, p[2] + 0.08, cp[0], cp[1], cp[2], dotA,
                 p[0], p[1] + r, p[2] + 0.08, cp[0], cp[1], cp[2], dotA);
    }
  }
  return [new Float32Array(tris), new Float32Array(lines)];
}

export function previewGrid(al, offset) {
  if (!al || !(al.w > 0 && al.d > 0 && al.nx >= 2 && al.ny >= 2) ||
      !Number.isFinite(al.x) || !Number.isFinite(al.y)) return null;
  const nx = Math.min(15, Math.round(al.nx)), ny = Math.min(15, Math.round(al.ny));
  return { active: false, nx, ny, x0: offset[0] + al.x, y0: offset[1] + al.y, w: al.w, d: al.d,
           delta: 0, z: new Array(nx * ny).fill(0) };
}

// Numeric Z-offset matrix (top row = max Y, bottom row = Y0, matching 2D view).
export function LevelGrid({ grid }) {
  const st = gridStats(grid);
  if (!st) return null;
  const { nx, ny, z } = grid;
  const { span, mid, half } = st;
  const flat = span < 1e-4;
  const cells = [];
  for (let iy = ny - 1; iy >= 0; iy--) {
    for (let ix = 0; ix < nx; ix++) {
      const v = z[ix + iy * nx];
      const [r, g, b] = zRgb(flat ? 0 : (v - mid) / half);
      const bg = `rgba(${Math.round(r * 255)},${Math.round(g * 255)},${Math.round(b * 255)},.18)`;
      const txt = Math.abs(v) < 0.0005 ? '0.00' : (v > 0 ? '+' : '') + v.toFixed(2);
      cells.push(h('span', {
        key: `${ix}_${iy}`, class: 'al-cell', style: `background:${bg}`,
        title: `(${ix}, ${iy}) ${v >= 0 ? '+' : ''}${v.toFixed(3)} mm`,
      }, txt));
    }
  }
  return h('div', { class: 'al-mat', style: `grid-template-columns:repeat(${nx},minmax(34px,1fr))` },
    cells);
}
