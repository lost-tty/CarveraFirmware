// Browser-side 3D stock removal & pre-cut safety simulator (3-axis heightfield + 4-axis
// radial cylinder). Produces lit WebGL triangle buffers matching scene/gl.js (10 floats/vert)
// and red warning line segments for rapid-in-stock, bed gouge, and anchor collisions.
import { chuck, bedZ } from './scene/model.js';
import { rotXY } from './scene/math.js';
import { slotTool, cutterSpan, toolShape } from './tools.js';

const FALLBACK_TOOL = { type: 'end_mill', dia: 3.175 };

// Fast zero-allocation lower cutter profile offset above tip (matches cutterSpan()[0]).
function cutterLo(tool, shape, r, r2, d2) {
  if (shape === 'flat') return 0;
  if (shape === 'ball') return r - Math.sqrt(Math.max(0, r2 - d2));
  const span = cutterSpan(tool, d2);
  return span ? span[0] : 1e9;
}

const UNCUT = [0.56, 0.48, 0.36];
const CARVED = [0.84, 0.78, 0.65];
const THRU = [0.22, 0.23, 0.27];
const SIDE = [0.46, 0.39, 0.30];
const WARN_RAPID = [1.0, 0.25, 0.20];
const WARN_GOUGE = [1.0, 0.55, 0.12];

function putV(out, o, x, y, z, nx, ny, nz, c) {
  out[o] = x; out[o + 1] = y; out[o + 2] = z;
  out[o + 3] = nx; out[o + 4] = ny; out[o + 5] = nz;
  out[o + 6] = c[0]; out[o + 7] = c[1]; out[o + 8] = c[2]; out[o + 9] = 1;
}

function putQuad(out, o, p0, p1, p2, p3, nx, ny, nz, c) {
  putV(out, o, p0[0], p0[1], p0[2], nx, ny, nz, c);
  putV(out, o + 10, p1[0], p1[1], p1[2], nx, ny, nz, c);
  putV(out, o + 20, p2[0], p2[1], p2[2], nx, ny, nz, c);
  putV(out, o + 30, p0[0], p0[1], p0[2], nx, ny, nz, c);
  putV(out, o + 40, p2[0], p2[1], p2[2], nx, ny, nz, c);
  putV(out, o + 50, p3[0], p3[1], p3[2], nx, ny, nz, c);
  return o + 60;
}

function hitAnchor(x, y, z, r, boxes) {
  for (const b of boxes) {
    if (x + r > b.min[0] && x - r < b.max[0] &&
        y + r > b.min[1] && y - r < b.max[1] &&
        z < b.max[2] - 0.05 && z > b.min[2] - 10) return true;
  }
  return false;
}

function pushWarn(arr, x0, y0, z0, x1, y1, z1, c) {
  arr.push(x0, y0, z0, c[0], c[1], c[2], 1, x1, y1, z1, c[0], c[1], c[2], 1);
}

function createBlockField(block, bz) {
  const maxDim = Math.max(block.w, block.d, 1);
  const cell = Math.max(0.2, maxDim / 240);
  const nx = Math.max(8, Math.min(240, Math.round(block.w / cell)));
  const ny = Math.max(8, Math.min(240, Math.round(block.d / cell)));
  const dx = block.w / nx, dy = block.d / ny;
  const x0 = block.x, y0 = block.y;
  const botZ = bz + block.z, topZ = botZ + block.h;
  const stride = nx + 1;
  const h = new Float32Array(stride * (ny + 1));
  const nrm = new Float32Array(stride * (ny + 1) * 3);
  const out = new Float32Array((nx * ny * 2 + (nx + ny) * 4) * 30);
  const topFloats = nx * ny * 60;
  let dJ0 = 0, dJ1 = ny, ver = 0;
  const markAll = () => { dJ0 = 0; dJ1 = ny; };
  const reset = () => { h.fill(topZ); markAll(); };
  reset();

  const inStock = (x, y, z) => {
    const i = Math.round((x - x0) / dx), j = Math.round((y - y0) / dy);
    return i >= 0 && i <= nx && j >= 0 && j <= ny && z < h[j * stride + i] - 0.15;
  };

  const carveAt = (x, y, z, _a, tool, r, shape) => {
    if (z >= topZ) return;
    const r2 = r * r;
    const i0 = Math.max(0, Math.floor((x - r - x0) / dx));
    const i1 = Math.min(nx, Math.ceil((x + r - x0) / dx));
    const j0 = Math.max(0, Math.floor((y - r - y0) / dy));
    const j1 = Math.min(ny, Math.ceil((y + r - y0) / dy));
    let hit = false;
    for (let j = j0; j <= j1; j++) {
      const py = y0 + j * dy - y, py2 = py * py;
      const row = j * stride;
      for (let i = i0; i <= i1; i++) {
        const px = x0 + i * dx - x, d2 = px * px + py2;
        if (d2 > r2) continue;
        const cz = Math.max(botZ, z + cutterLo(tool, shape, r, r2, d2));
        if (cz < h[row + i]) { h[row + i] = cz; hit = true; }
      }
    }
    if (hit) {
      if (j0 - 1 < dJ0) dJ0 = Math.max(0, j0 - 1);
      if (j1 + 1 > dJ1) dJ1 = Math.min(ny, j1 + 1);
    }
  };

  const buildMesh = (force = true) => {
    if (ver && (!force || dJ0 > dJ1)) return out;
    // Update smooth normals & top-surface quads only for dirty rows [dJ0..dJ1].
    for (let j = dJ0; j <= dJ1; j++) {
      const j0 = j > 0 ? j - 1 : 0, j1 = j < ny ? j + 1 : ny;
      const invDy = 1 / ((j1 - j0) * dy);
      const r = j * stride, r0 = j0 * stride, r1 = j1 * stride;
      for (let i = 0; i <= nx; i++) {
        const i0 = i > 0 ? i - 1 : 0, i1 = i < nx ? i + 1 : nx;
        const dzdx = (h[r + i1] - h[r + i0]) / ((i1 - i0) * dx);
        const dzdy = (h[r1 + i] - h[r0 + i]) * invDy;
        const inv = 1 / Math.hypot(-dzdx, -dzdy, 1);
        const p3 = (r + i) * 3;
        nrm[p3] = -dzdx * inv; nrm[p3 + 1] = -dzdy * inv; nrm[p3 + 2] = inv;
      }
    }
    const qj0 = Math.max(0, dJ0 - 1), qj1 = Math.min(ny - 1, dJ1);
    const vtx = (o, x, y, idx, col) => {
      const p3 = idx * 3;
      putV(out, o, x, y, h[idx], nrm[p3], nrm[p3 + 1], nrm[p3 + 2], col);
    };
    for (let j = qj0; j <= qj1; j++) {
      const ya = y0 + j * dy, yb = ya + dy;
      const r0 = j * stride, r1 = r0 + stride;
      let o = j * nx * 60;
      for (let i = 0; i < nx; i++) {
        const xa = x0 + i * dx, xb = xa + dx;
        const i00 = r0 + i, i10 = i00 + 1, i01 = r1 + i, i11 = i01 + 1;
        const minZ = Math.min(h[i00], h[i10], h[i01], h[i11]);
        const col = minZ <= botZ + 0.02 ? THRU : minZ < topZ - 0.02 ? CARVED : UNCUT;
        vtx(o, xa, ya, i00, col); vtx(o + 10, xb, ya, i10, col); vtx(o + 20, xb, yb, i11, col);
        vtx(o + 30, xa, ya, i00, col); vtx(o + 40, xb, yb, i11, col); vtx(o + 50, xa, yb, i01, col);
        o += 60;
      }
    }
    // 4 outer axis-aligned walls (constant normals)
    let o = topFloats;
    const wall = (ax, ay, az1, bx, by, bz1, wnx, wny) => {
      o = putQuad(out, o, [ax, ay, botZ], [bx, by, botZ], [bx, by, bz1], [ax, ay, az1], wnx, wny, 0, SIDE);
    };
    for (let i = 0; i < nx; i++) {
      const xa = x0 + i * dx, xb = xa + dx;
      wall(xa, y0, h[i], xb, y0, h[i + 1], 0, -1);
      wall(xb, y0 + block.d, h[ny * stride + i + 1], xa, y0 + block.d, h[ny * stride + i], 0, 1);
    }
    for (let j = 0; j < ny; j++) {
      const ya = y0 + j * dy, yb = ya + dy;
      wall(x0, yb, h[(j + 1) * stride], x0, ya, h[j * stride], -1, 0);
      wall(x0 + block.w, ya, h[j * stride + nx], x0 + block.w, yb, h[(j + 1) * stride + nx], 1, 0);
    }
    dJ0 = ny + 1; dJ1 = -1;
    ver++;
    return out;
  };

  const snap = () => h.slice();
  const restore = s => { h.set(s); markAll(); };
  return { cell, reset, snap, restore, inStock, carveAt, buildMesh, version: () => ver };
}

function createRotaryField(c, round) {
  const len = Math.max(5, round.len), r0 = Math.max(1, round.dia / 2);
  const cell = Math.max(0.25, Math.cbrt((len * (2 * r0) * (2 * r0)) / 500000));
  const nx = Math.max(16, Math.ceil(len / cell));
  const ny = Math.max(16, Math.ceil((2 * r0) / cell));
  const nz = ny;
  const bits = new Uint32Array((nx * ny * nz + 31) >>> 5);
  const orig = new Uint32Array(bits.length);
  const r2Init = r0 * r0;
  let dirty = true, cachedMesh = null, ver = 0;

  for (let i = 0; i < nx; i++) {
    for (let j = 0; j < ny; j++) {
      const ly = -r0 + (j + 0.5) * cell, ly2 = ly * ly;
      const base = (i * ny + j) * nz;
      for (let k = 0; k < nz; k++) {
        const lz = -r0 + (k + 0.5) * cell;
        if (ly2 + lz * lz <= r2Init) {
          const idx = base + k;
          orig[idx >>> 5] |= 1 << (idx & 31);
        }
      }
    }
  }
  const reset = () => { bits.set(orig); dirty = true; };
  reset();

  const inStock = (x, y, z, aDeg) => {
    const i = Math.floor((x - c.x) / cell);
    if (i < 0 || i >= nx) return false;
    const my = y - c.y, mz = z - c.z;
    if (my * my + mz * mz > r2Init) return false;
    const a = (aDeg || 0) * Math.PI / 180;
    const ca = Math.cos(a), sa = Math.sin(a);
    const j = Math.floor((my * ca + mz * sa + r0) / cell);
    const k = Math.floor((-my * sa + mz * ca + r0) / cell);
    if (j < 0 || j >= ny || k < 0 || k >= nz) return false;
    const idx = (i * ny + j) * nz + k;
    return (bits[idx >>> 5] & (1 << (idx & 31))) !== 0;
  };

  const carveAt = (x, y, z, aDeg, tool, r, shape) => {
    const i0 = Math.max(0, Math.floor((x - r - c.x) / cell));
    const i1 = Math.min(nx - 1, Math.floor((x + r - c.x) / cell));
    if (i0 > i1) return;
    const dyC = y - c.y, zLo = z - c.z;
    if (zLo > r0) return;
    const a = (aDeg || 0) * Math.PI / 180;
    const ca = Math.cos(a), sa = Math.sin(a), ac = Math.abs(ca), as = Math.abs(sa);
    const zMin = Math.max(-r0 - 1, zLo), zMax = r0 + 1;
    const cz = (zMin + zMax) * 0.5, hz = (zMax - zMin) * 0.5;
    const cly = dyC * ca + cz * sa, hly = r * ac + hz * as;
    const clz = -dyC * sa + cz * ca, hlz = r * as + hz * ac;
    const j0 = Math.max(0, Math.floor((cly - hly + r0) / cell));
    const j1 = Math.min(ny - 1, Math.floor((cly + hly + r0) / cell));
    const k0 = Math.max(0, Math.floor((clz - hlz + r0) / cell));
    const k1 = Math.min(nz - 1, Math.floor((clz + hlz + r0) / cell));
    if (j0 > j1 || k0 > k1) return;
    const r2 = r * r, isThread = shape === 'thread';
    for (let i = i0; i <= i1; i++) {
      const dx = c.x + (i + 0.5) * cell - x, dx2 = dx * dx;
      if (dx2 >= r2) continue;
      for (let j = j0; j <= j1; j++) {
        const ly = -r0 + (j + 0.5) * cell;
        const base = (i * ny + j) * nz;
        for (let k = k0; k <= k1; k++) {
          const idx = base + k;
          const m = 1 << (idx & 31);
          if ((bits[idx >>> 5] & m) === 0) continue;
          const lz = -r0 + (k + 0.5) * cell;
          const py = c.y + ly * ca - lz * sa - y;
          const d2 = dx2 + py * py;
          if (d2 >= r2) continue;
          const mz = c.z + ly * sa + lz * ca;
          const span = isThread ? cutterSpan(tool, d2) : null;
          const cut = isThread ? !!(span && mz >= z + span[0] && mz <= z + span[1])
                               : mz >= z + cutterLo(tool, shape, r, r2, d2);
          if (cut) { bits[idx >>> 5] &= ~m; dirty = true; }
        }
      }
    }
  };

  let cap = 65536 * 10, out = new Float32Array(cap);
  const mask = new Uint8Array(Math.max(nx, ny) * ny);
  const buildMesh = (force = true) => {
    if (cachedMesh && (!force || !dirty)) return cachedMesh;
    let o = 0;
    const grow = need => {
      if (o + need <= cap) return;
      while (o + need > cap) cap *= 2;
      const next = new Float32Array(cap);
      next.set(out.subarray(0, o));
      out = next;
    };
    const cols = [null, UNCUT, CARVED, SIDE];
    const dims = [nx, ny, nz], strides = [ny * nz, nz, 1];
    const origW = [c.x, c.y - r0, c.z - r0];
    const pt = (ax, uAx, vAx, s, u, v) => {
      const p = [origW[0], origW[1], origW[2]];
      p[ax] += s * cell; p[uAx] += u * cell; p[vAx] += v * cell;
      return p;
    };
    // Greedy meshing across all 6 face directions using flat index strides.
    for (let ax = 0; ax < 3; ax++) {
      const uAx = (ax + 1) % 3, vAx = (ax + 2) % 3, outerCol = ax ? 1 : 3;
      const sLim = dims[ax], uLim = dims[uAx], vLim = dims[vAx];
      const sSt = strides[ax], uSt = strides[uAx], vSt = strides[vAx];
      for (const dir of [-1, 1]) {
        const dOff = dir * sSt;
        const nrm = [0, 0, 0]; nrm[ax] = dir;
        for (let s = 0; s < sLim; s++) {
          const sBase = s * sSt;
          const inBounds = s + dir >= 0 && s + dir < sLim;
          let any = false;
          for (let v = 0; v < vLim; v++) {
            const vBase = sBase + v * vSt, row = v * uLim;
            for (let u = 0; u < uLim; u++) {
              const idx = vBase + u * uSt;
              if ((bits[idx >>> 5] & (1 << (idx & 31))) === 0) { mask[row + u] = 0; continue; }
              if (inBounds) {
                const qIdx = idx + dOff;
                if ((bits[qIdx >>> 5] & (1 << (qIdx & 31))) !== 0) { mask[row + u] = 0; continue; }
                mask[row + u] = (orig[qIdx >>> 5] & (1 << (qIdx & 31))) !== 0 ? 2 : outerCol;
              } else {
                mask[row + u] = outerCol;
              }
              any = true;
            }
          }
          if (!any) continue;
          const sf = dir > 0 ? s + 1 : s;
          for (let v = 0; v < vLim; v++) {
            const row = v * uLim;
            for (let u = 0; u < uLim; ) {
              const m = mask[row + u];
              if (!m) { u++; continue; }
              let w = 1;
              while (u + w < uLim && mask[row + u + w] === m) w++;
              let h = 1;
              outer: while (v + h < vLim) {
                const r = (v + h) * uLim + u;
                for (let k = 0; k < w; k++) if (mask[r + k] !== m) break outer;
                h++;
              }
              for (let dv = 0; dv < h; dv++) mask.fill(0, (v + dv) * uLim + u, (v + dv) * uLim + u + w);
              const p0 = pt(ax, uAx, vAx, sf, u, v), p1 = pt(ax, uAx, vAx, sf, u + w, v);
              const p2 = pt(ax, uAx, vAx, sf, u + w, v + h), p3 = pt(ax, uAx, vAx, sf, u, v + h);
              grow(60);
              o = dir > 0
                ? putQuad(out, o, p0, p1, p2, p3, nrm[0], nrm[1], nrm[2], cols[m])
                : putQuad(out, o, p0, p3, p2, p1, nrm[0], nrm[1], nrm[2], cols[m]);
              u += w;
            }
          }
        }
      }
    }
    dirty = false;
    ver++;
    cachedMesh = out.subarray(0, o);
    return cachedMesh;
  };

  const snap = () => bits.slice();
  const restore = s => { bits.set(s); dirty = true; };
  return { cell, reset, snap, restore, inStock, carveAt, buildMesh, version: () => ver };
}

export function createSim(tp, hold, rackAt, offset, parts, toolsDb, rotDeg = 0, pivot = offset) {
  const rotary = hold.mount === 'rotary';
  const rDeg = rotary ? 0 : (rotDeg || 0);
  const toMcs = (x, y) => {
    if (!rDeg) return [x, y];
    const [rx, ry] = rotXY(x - pivot[0], y - pivot[1], rDeg);
    return [pivot[0] + rx, pivot[1] + ry];
  };
  const bz = bedZ(hold, rackAt);
  const scrap = Math.max(0, hold.scrap || 0);
  const bedLimit = rotary ? bz : Math.min(bz, bz + hold.block.z - scrap);
  const c = rotary ? chuck(rackAt, hold) : null;
  const field = rotary ? createRotaryField(c, hold.round) : createBlockField(hold.block, bz);
  const anchors = rotary ? [] : parts.filter(p => p.kind === 'box' && p.colour === 'anchor');
  const nSegs = tp ? tp.cuts.length : 0;
  // Machine starts at safety/clearance Z above stock (not buried at G54 Z0).
  const stockTop = rotary ? c.z + hold.round.dia * 0.5 : bz + hold.block.z + hold.block.h;
  const safeZ = Math.min(-3, Math.max(stockTop + 15, offset[2] + 15));
  let firstZSeg = nSegs;
  for (let i = 0; i < nSegs; i++) {
    if (tp.cuts[i] || Math.abs(tp.points[i * 6 + 5]) > 1e-6) { firstZSeg = i; break; }
  }
  // Build strictly monotonic per-segment cumulative timestamps (seconds) from tp.lineTime.
  const segTimes = new Float32Array(nSegs + 1);
  if (tp && nSegs > 0) {
    const lt = tp.lineTime;
    if (lt) {
      let i = 0;
      while (i < nSegs) {
        const ln = tp.lines[i];
        let j = i + 1;
        while (j < nSegs && tp.lines[j] === ln) j++;
        const t0 = segTimes[i], t1 = Math.max(t0, lt[ln] || t0), cnt = j - i;
        for (let k = 1; k <= cnt; k++) segTimes[i + k] = t0 + (t1 - t0) * (k / cnt);
        i = j;
      }
    } else {
      for (let i = 1; i <= nSegs; i++) segTimes[i] = (i / nSegs) * 20;
    }
  }
  const totalSec = segTimes[nSegs] || 0;
  const startTip = [...toMcs(offset[0], offset[1]), safeZ];
  let curSeg = 0, curFrac = 0, curA = 0, curTool = -1, curLine = 0, tip = startTip;
  let rapidHits = 0, bedHits = 0, anchorHits = 0;
  const warn = [];
  let warnBuf = new Float32Array(0), warnDirty = false;
  // Lightweight keyframe snapshots (~8 across the job) so scrubbing backward doesn't replay from 0.
  const snapEvery = Math.max(16, Math.ceil(nSegs / 8));
  const snaps = [];

  const reset = () => {
    field.reset();
    curSeg = 0; curFrac = 0; curA = 0; curTool = -1; curLine = 0; tip = startTip;
    rapidHits = 0; bedHits = 0; anchorHits = 0;
    if (warn.length) { warn.length = 0; warnDirty = true; }
  };

  const stepRange = (i, f0, f1) => {
    const p = tp.points, k = i * 6;
    const isCut = !!tp.cuts[i];
    const x0 = p[k] + offset[0], y0 = p[k + 1] + offset[1];
    const z0 = (!isCut && i <= firstZSeg) ? safeZ : p[k + 2] + offset[2];
    const x1 = p[k + 3] + offset[0], y1 = p[k + 4] + offset[1];
    const z1 = (!isCut && i < firstZSeg) ? safeZ : p[k + 5] + offset[2];
    const a0 = tp.aVals ? tp.aVals[i * 2] : 0;
    const a1 = tp.aVals ? tp.aVals[i * 2 + 1] : 0;
    const sx0 = x0 + (x1 - x0) * f0, sy0 = y0 + (y1 - y0) * f0, sz0 = z0 + (z1 - z0) * f0;
    const sx1 = x0 + (x1 - x0) * f1, sy1 = y0 + (y1 - y0) * f1, sz1 = z0 + (z1 - z0) * f1;
    const sa0 = a0 + (a1 - a0) * f0, sa1 = a0 + (a1 - a0) * f1;
    const t = tp.tools ? tp.tools[i] : 1;
    const spec = slotTool(toolsDb, t > 0 ? t : 1) || FALLBACK_TOOL;
    const r = (spec.dia > 0 ? spec.dia : 3.175) * 0.5, shape = toolShape(spec);
    const len = Math.hypot(sx1 - sx0, sy1 - sy0, sz1 - sz0, Math.abs(sa1 - sa0) * 0.3);
    const steps = Math.max(1, Math.min(200, Math.ceil(len / Math.max(field.cell * 0.55, 0.3))));

    let segRapid = false, segBed = false, segAnchor = false;
    for (let s = 0; s <= steps; s++) {
      const f = s / steps;
      const x = sx0 + (sx1 - sx0) * f, y = sy0 + (sy1 - sy0) * f, z = sz0 + (sz1 - sz0) * f;
      const a = sa0 + (sa1 - sa0) * f;
      if (!rotary && z < bedLimit - 0.05) segBed = true;
      if (!rotary && anchors.length) {
        const [mx, my] = toMcs(x, y);
        if (hitAnchor(mx, my, z, r, anchors)) segAnchor = true;
      }
      if (!isCut) {
        if (field.inStock(x, y, z, a)) segRapid = true;
      } else {
        field.carveAt(x, y, z, a, spec, r, shape);
      }
    }
    const m0 = toMcs(sx0, sy0), m1 = toMcs(sx1, sy1);
    if (segRapid) { rapidHits++; pushWarn(warn, m0[0], m0[1], sz0, m1[0], m1[1], sz1, WARN_RAPID); warnDirty = true; }
    if (segBed) { bedHits++; pushWarn(warn, m0[0], m0[1], sz0, m1[0], m1[1], sz1, WARN_GOUGE); warnDirty = true; }
    if (segAnchor) { anchorHits++; pushWarn(warn, m0[0], m0[1], sz0, m1[0], m1[1], sz1, WARN_RAPID); warnDirty = true; }
    tip = [m1[0], m1[1], sz1];
    curA = sa1; curTool = t; curLine = tp.lines[i];
  };

  const advanceTo = (target, targetFrac = 0, meshNow = true) => {
    const tgt = Math.max(0, Math.min(nSegs, Math.floor(target)));
    const frac = tgt >= nSegs ? 0 : Math.max(0, Math.min(0.9999, targetFrac));
    if (tgt < curSeg || (tgt === curSeg && frac < curFrac)) {
      let best = null;
      for (const s of snaps) if (s.seg <= tgt) best = s;
      if (best) {
        field.restore(best.data);
        curSeg = best.seg; curFrac = 0; curA = best.a; curTool = best.tool; curLine = best.line;
        tip = best.tip; rapidHits = best.rapid; bedHits = best.bed; anchorHits = best.anchor;
        if (warn.length !== best.warnLen) { warn.length = best.warnLen; warnDirty = true; }
      } else {
        reset();
      }
    }
    while (curSeg < tgt) {
      stepRange(curSeg, curFrac, 1);
      curSeg++; curFrac = 0;
      if (curSeg % snapEvery === 0 && (snaps.length === 0 || snaps[snaps.length - 1].seg < curSeg)) {
        snaps.push({
          seg: curSeg, data: field.snap(), a: curA, tool: curTool, line: curLine,
          tip, rapid: rapidHits, bed: bedHits, anchor: anchorHits, warnLen: warn.length,
        });
      }
    }
    if (curSeg < nSegs && frac > curFrac) {
      stepRange(curSeg, curFrac, frac);
      curFrac = frac;
    }
    if (warnDirty) { warnBuf = new Float32Array(warn); warnDirty = false; }
    const time = curSeg >= nSegs
      ? totalSec
      : segTimes[curSeg] + (segTimes[curSeg + 1] - segTimes[curSeg]) * curFrac;
    return {
      seg: curSeg, time, totalSec, total: nSegs, tip, a: curA, tool: curTool, line: curLine,
      counts: { rapid: rapidHits, bed: bedHits, anchor: anchorHits },
      mesh: field.buildMesh(meshNow),
      meshVer: field.version(),
      warnLines: warnBuf,
      rotaryAxis: rotary ? [c.y, c.z] : null,
    };
  };

  const advanceTime = (tSec, meshNow = true) => {
    const t = Math.max(0, Math.min(totalSec, tSec));
    if (t >= totalSec || nSegs === 0) return advanceTo(nSegs, 0, true);
    let lo = 0, hi = nSegs - 1;
    while (lo < hi) {
      const mid = (lo + hi + 1) >>> 1;
      if (segTimes[mid] <= t) lo = mid;
      else hi = mid - 1;
    }
    const dt = segTimes[lo + 1] - segTimes[lo];
    return advanceTo(lo, dt > 1e-6 ? (t - segTimes[lo]) / dt : 0, meshNow);
  };

  return { advanceTo, advanceTime, total: nSegs, totalSec };
}
