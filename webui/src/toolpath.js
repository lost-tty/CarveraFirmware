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
  const pts = [], cuts = [], from = [], segTools = [], segA = [];
  const lineTime = new Float32Array(lines.length + 1);
  const at = [0, 0, 0];
  let atA = 0;
  let motion = 0, plane = 17, scale = 1, relative = false, absIjk = false, moved = false;
  let g93 = false, feedMmS = 1000 / 60, seekMmS = 3000 / 60, totalS = 0, timed = true;
  let spindleOn = false, modalRpm = 0, maxRpm = 0, curTool = -1;
  let hasA = false, hasG93 = false, hasInch = false, hasLaser = false;
  let aMin = Infinity, aMax = -Infinity;
  const cutLo = [Infinity, Infinity, Infinity], cutHi = [-Infinity, -Infinity, -Infinity];
  const seenTools = new Set(), allTools = new Set(), wcsSet = new Set();
  let cycle = 0, retractR = false, cycleInit = 0, cycleZ = null, cycleR = null;
  const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];

  const piece = (to, cut, n, a0 = atA, a1 = atA) => {
    pts.push(at[0], at[1], at[2], to[0], to[1], to[2]);
    cuts.push(cut ? 1 : 0);
    from.push(n);
    segTools.push(curTool);
    segA.push(a0, a1);
    if (cut) {
      if (curTool >= 0) seenTools.add(curTool);
      for (let k = 0; k < 3; k++) {
        cutLo[k] = Math.min(cutLo[k], at[k], to[k]);
        cutHi[k] = Math.max(cutHi[k], at[k], to[k]);
      }
    }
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
    if (/[#[<]|^\s*(O|WHILE|REPEAT|SUB|CALL)\b/.test(text)) {
      timed = false;
      lineTime[i + 1] = totalS;
      continue;
    }
    const words = {};
    const gs = [], ms = [];
    for (const m of text.matchAll(/([A-Z])\s*([-+]?\d*\.?\d+)/g)) {
      if (m[1] === 'G') gs.push(+m[2]);
      else if (m[1] === 'M') ms.push(+m[2]);
      else words[m[1]] = +m[2];
    }
    if ('T' in words) {
      curTool = Math.floor(words.T);
      if (curTool >= 0) allTools.add(curTool);
    }
    let skip = ms.some(m => Math.floor(m) === 496);
    let isDwell = false, explicitG0 = false;
    for (const m of ms) {
      const mi = Math.floor(m);
      if (mi === 3 || mi === 4) {
        spindleOn = true;
        if (modalRpm > maxRpm) maxRpm = modalRpm;
      } else if (mi === 5) spindleOn = false;
      else if (mi === 6) totalS += 10;
      else if (mi === 321) hasLaser = true;
      else if (mi === 98) timed = false;
    }
    for (const g of gs) {
      if (g === 0 || g === 1 || g === 2 || g === 3) {
        motion = g;
        if (g === 0) explicitG0 = true;
        cycle = 0;
      } else if (g === 17 || g === 18 || g === 19) plane = g;
      else if (g === 20) { scale = 25.4; hasInch = true; }
      else if (g === 21) scale = 1;
      else if (g >= 54 && g <= 59) wcsSet.add(`G${Math.floor(g)}`);
      else if (g === 90) relative = false;
      else if (g === 91) relative = true;
      else if (g === 90.1) absIjk = true;
      else if (g === 91.1) absIjk = false;
      else if (g === 93) { g93 = true; hasG93 = true; }
      else if (g === 94) g93 = false;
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
      } else if (g === 4) {
        isDwell = true;
        skip = true;
      } else if (g === 53 || g === 28 || g === 30 || g === 10 || g === 52 || g === 92) {
        skip = true;
      }
    }
    if (isDwell) {
      if ('P' in words && words.P > 0) totalS += words.P;
      else if ('S' in words && words.S > 0) totalS += words.S;
      lineTime[i + 1] = totalS;
      continue;
    }
    if ('S' in words && words.S > 0) {
      modalRpm = Math.round(words.S);
      if (spindleOn && modalRpm > maxRpm) maxRpm = modalRpm;
    }
    const hasPos = ('X' in words || 'Y' in words || 'Z' in words || 'A' in words);
    if ('F' in words && words.F > 0 && !g93) {
      const fMmS = words.F * scale / 60;
      if (motion === 0 && (hasPos || explicitG0)) seekMmS = fMmS;
      else feedMmS = fMmS;
    }
    if (skip) { lineTime[i + 1] = totalS; continue; }

    if (cycle >= 81 && cycle <= 89) {
      if ('Z' in words) cycleZ = relative ? at[2] + words.Z * scale : words.Z * scale;
      if ('R' in words) cycleR = relative ? at[2] + words.R * scale : words.R * scale;
      if (cycleZ == null || cycleR == null) { lineTime[i + 1] = totalS; continue; }
      if (!('X' in words || 'Y' in words || 'Z' in words || 'R' in words)) { lineTime[i + 1] = totalS; continue; }
      const tx = 'X' in words ? (relative ? at[0] + words.X * scale : words.X * scale) : at[0];
      const ty = 'Y' in words ? (relative ? at[1] + words.Y * scale : words.Y * scale) : at[1];
      if (at[2] !== cycleInit) { totalS += Math.abs(cycleInit - at[2]) / seekMmS; piece([at[0], at[1], cycleInit], false, i + 1); }
      if (tx !== at[0] || ty !== at[1]) { totalS += Math.hypot(tx - at[0], ty - at[1]) / seekMmS; piece([tx, ty, at[2]], false, i + 1); }
      if (at[2] !== cycleR) { totalS += Math.abs(cycleR - at[2]) / seekMmS; piece([tx, ty, cycleR], false, i + 1); }
      totalS += Math.abs(cycleZ - at[2]) / feedMmS;
      piece([tx, ty, cycleZ], true, i + 1);
      const rz = retractR ? cycleR : cycleInit;
      totalS += Math.abs(rz - at[2]) / seekMmS;
      piece([tx, ty, rz], false, i + 1);
      lineTime[i + 1] = totalS;
      continue;
    }

    const hasArc = motion >= 2 && ('I' in words || 'J' in words || 'K' in words);
    if (!hasPos && !hasArc) { lineTime[i + 1] = totalS; continue; }
    const to = at.slice();
    ['X', 'Y', 'Z'].forEach((a, k) => {
      if (a in words) to[k] = relative ? at[k] + words[a] * scale : words[a] * scale;
    });
    let toA = atA;
    if ('A' in words) {
      toA = relative ? atA + words.A : words.A;
      hasA = true;
      aMin = Math.min(aMin, atA, toA);
      aMax = Math.max(aMax, atA, toA);
    }
    const da = toA - atA;
    let dist = 0;
    if (motion < 2) {
      dist = Math.hypot(to[0] - at[0], to[1] - at[1], to[2] - at[2], da * 0.35);
      if ('X' in words || 'Y' in words || 'Z' in words || 'A' in words) piece(to, motion === 1, i + 1, atA, toA);
    } else {
      const segs = arc(at, to, words, scale, motion === 2, plane, absIjk);
      let px = at[0], py = at[1], pz = at[2];
      const nSeg = segs.length;
      for (let s = 0; s < nSeg; s++) {
        const p = segs[s];
        dist += Math.hypot(p[0] - px, p[1] - py, p[2] - pz);
        px = p[0]; py = p[1]; pz = p[2];
        piece(p, true, i + 1, atA + da * s / nSeg, atA + da * (s + 1) / nSeg);
      }
      if (da) dist = Math.hypot(dist, da * 0.35);
    }
    atA = toA;
    if (motion !== 0 && g93 && 'F' in words && words.F > 0) totalS += 60 / words.F;
    else totalS += dist / (motion === 0 ? seekMmS : feedMmS);
    lineTime[i + 1] = totalS;
  }

  const toolList = [...seenTools].sort((a, b) => a - b);
  const infoTools = [...allTools].sort((a, b) => a - b);
  const flags = [];
  if (hasA) flags.push('A');
  if (hasG93) flags.push('G93');
  if (hasInch) flags.push('G20');
  if (hasLaser) flags.push('laser');
  const fmtB = (loV, hiV) => (isFinite(loV) ? `${loV.toFixed(1)}..${hiV.toFixed(1)}` : '');
  const info = {
    lines: lines.length,
    est: timed && totalS > 0.5 ? Math.round(totalS) : 0,
    tools: infoTools,
    rpm: maxRpm,
    wcs: [...wcsSet].sort().join(','),
    flags: flags.join(','),
    x: fmtB(cutLo[0], cutHi[0]),
    y: fmtB(cutLo[1], cutHi[1]),
    z: fmtB(cutLo[2], cutHi[2]),
    a: hasA ? `${Math.round(aMin)}..${Math.round(aMax)}` : '',
  };
  const res = { points: new Float32Array(pts), cuts: new Uint8Array(cuts),
                lines: new Uint32Array(from), tools: new Int8Array(segTools),
                aVals: hasA ? new Float32Array(segA) : null,
                toolList, lineTime: timed && totalS > 0.5 ? lineTime : null,
                info, lo, hi, cutLo, cutHi };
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
