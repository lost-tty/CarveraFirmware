// Toolpath geometry parser for 2D/3D preview: G0-G3 (I/J/K, R, P multi-turn helixes,
// G90.1/G91.1), G17-G19, G20/G21, G90/G91, G80-G89 + G98/G99 canned drill cycles.
// Skips machine-coordinate / non-motion commands (G53, G28, G30, G10, G92, G4, M496.*)
// and lines with parameters/expressions/O-words.
const ARC_MM = 0.5;
const cache = new WeakMap();

export function toolpath(lines) {
  if (!lines) return null;
  const hit = cache.get(lines);
  if (hit) return hit;
  const pts = [], cuts = [], from = [];
  const at = [0, 0, 0];
  let motion = 0, plane = 17, scale = 1, relative = false, absIjk = false, moved = false;
  let cycle = 0, retractR = false, cycleInit = 0, cycleZ = null, cycleR = null;
  const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];

  const piece = (to, cut, n) => {
    pts.push(at[0], at[1], at[2], to[0], to[1], to[2]);
    cuts.push(cut ? 1 : 0);
    from.push(n);
    for (let k = 0; k < 3; k++) {
      if (moved || cut) {
        lo[k] = Math.min(lo[k], at[k], to[k]);
        hi[k] = Math.max(hi[k], at[k], to[k]);
      } else {
        lo[k] = Math.min(lo[k], to[k]);
        hi[k] = Math.max(hi[k], to[k]);
      }
    }
    moved = true;
    at[0] = to[0];
    at[1] = to[1];
    at[2] = to[2];
  };

  for (let i = 0; i < lines.length; i++) {
    const text = lines[i].replace(/\([^)]*\)|;.*$/g, '').toUpperCase();
    if (/[#[<]|^\s*O/.test(text)) continue;
    const words = {};
    const gs = [], ms = [];
    for (const m of text.matchAll(/([A-Z])\s*([-+]?\d*\.?\d+)/g)) {
      if (m[1] === 'G') gs.push(+m[2]);
      else if (m[1] === 'M') ms.push(+m[2]);
      else words[m[1]] = +m[2];
    }
    let skip = ms.some(m => Math.floor(m) === 496);
    for (const g of gs) {
      if (g === 0 || g === 1 || g === 2 || g === 3) {
        motion = g;
        cycle = 0;
      } else if (g === 17 || g === 18 || g === 19) plane = g;
      else if (g === 20) scale = 25.4;
      else if (g === 21) scale = 1;
      else if (g === 90) relative = false;
      else if (g === 91) relative = true;
      else if (g === 90.1) absIjk = true;
      else if (g === 91.1) absIjk = false;
      else if (g === 98) retractR = false;
      else if (g === 99) retractR = true;
      else if (g === 80) {
        if (cycle && at[2] !== cycleInit) piece([at[0], at[1], cycleInit], false, i + 1);
        cycle = 0;
        cycleZ = null;
        cycleR = null;
      } else if (g >= 81 && g <= 89) {
        if (!cycle) cycleInit = at[2];
        cycle = g;
      } else if (g === 53 || g === 28 || g === 30 || g === 10 || g === 92 || g === 4) {
        skip = true;
      }
    }
    if (skip) continue;

    if (cycle >= 81 && cycle <= 89) {
      if ('Z' in words) cycleZ = relative ? at[2] + words.Z * scale : words.Z * scale;
      if ('R' in words) cycleR = relative ? at[2] + words.R * scale : words.R * scale;
      if (cycleZ == null || cycleR == null) continue;
      if (!('X' in words || 'Y' in words || 'Z' in words || 'R' in words)) continue;
      const tx = 'X' in words ? (relative ? at[0] + words.X * scale : words.X * scale) : at[0];
      const ty = 'Y' in words ? (relative ? at[1] + words.Y * scale : words.Y * scale) : at[1];
      if (at[2] !== cycleInit) piece([at[0], at[1], cycleInit], false, i + 1);
      if (tx !== at[0] || ty !== at[1]) piece([tx, ty, at[2]], false, i + 1);
      if (at[2] !== cycleR) piece([tx, ty, cycleR], false, i + 1);
      piece([tx, ty, cycleZ], true, i + 1);
      piece([tx, ty, retractR ? cycleR : cycleInit], false, i + 1);
      continue;
    }

    const hasArc = motion >= 2 && ('I' in words || 'J' in words || 'K' in words);
    if (!('X' in words || 'Y' in words || 'Z' in words) && !hasArc) continue;
    const to = at.slice();
    ['X', 'Y', 'Z'].forEach((a, k) => {
      if (a in words) to[k] = relative ? at[k] + words[a] * scale : words[a] * scale;
    });
    if (motion < 2) {
      piece(to, motion === 1, i + 1);
      continue;
    }
    arc(at, to, words, scale, motion === 2, plane, absIjk).forEach(p => piece(p, true, i + 1));
  }
  const res = { points: new Float32Array(pts), cuts: new Uint8Array(cuts),
                lines: new Uint32Array(from), lo, hi };
  cache.set(lines, res);
  return res;
}

function arc(a, b, words, scale, clockwise, plane, absIjk) {
  const [u, v, w] = plane === 17 ? [0, 1, 2] : plane === 18 ? [2, 0, 1] : [1, 2, 0];
  const off = { 0: 'I', 1: 'J', 2: 'K' };
  let cu, cv;
  if ('R' in words) {
    const r = words.R * scale;
    const du = b[u] - a[u], dv = b[v] - a[v], d = Math.hypot(du, dv);
    if (!d) return [b];
    const hgt = Math.sqrt(Math.max(0, r * r - d * d / 4)) * (clockwise === r > 0 ? -1 : 1);
    cu = a[u] + du / 2 - dv / d * hgt;
    cv = a[v] + dv / 2 + du / d * hgt;
  } else if (absIjk) {
    cu = off[u] in words ? words[off[u]] * scale : a[u];
    cv = off[v] in words ? words[off[v]] * scale : a[v];
  } else {
    cu = a[u] + (words[off[u]] || 0) * scale;
    cv = a[v] + (words[off[v]] || 0) * scale;
  }
  const r = Math.hypot(a[u] - cu, a[v] - cv);
  if (r < 1e-6) return [b];
  let t0 = Math.atan2(a[v] - cv, a[u] - cu), t1 = Math.atan2(b[v] - cv, b[u] - cu);
  let sweep = t1 - t0;
  if (clockwise && sweep >= -1e-9) sweep -= 2 * Math.PI;
  if (!clockwise && sweep <= 1e-9) sweep += 2 * Math.PI;
  const turns = Math.max(1, Math.round(words.P || 1));
  if (turns > 1) sweep += (clockwise ? -1 : 1) * (turns - 1) * 2 * Math.PI;
  const n = Math.max(1, Math.ceil(Math.max(Math.abs(sweep) * r / ARC_MM,
                                           Math.abs(sweep) / (Math.PI / 36))));
  const out = [];
  for (let k = 1; k <= n; k++) {
    const t = t0 + sweep * k / n, p = [0, 0, 0];
    p[u] = cu + r * Math.cos(t);
    p[v] = cv + r * Math.sin(t);
    p[w] = a[w] + (b[w] - a[w]) * k / n;
    out.push(p);
  }
  out[out.length - 1] = b.slice();
  return out;
}
