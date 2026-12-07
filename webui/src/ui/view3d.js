// Unified 2D/3D orthographic machine view: bed, workholding, stock, ATC rack, live
// spindle, loaded toolpath (cuts blue, rapids grey, done green, selected magenta, active
// gold), Z depth gauge, WCS origin marker, and click-to-go / zero / probe menu.
import { h } from 'preact';
import { useEffect, useLayoutEffect, useMemo, useRef, useState } from 'preact/hooks';
import { update, useStore } from '../store.js';
import { parseStatus, nums, activeWcs, parseDiag, fmtDur } from '../parse.js';
import { send } from '../api.js';
import { runOf, active } from '../run.js';
import { toolpath } from '../toolpath.js';
import { createSim } from '../sim.js';
import { slotTool, toolLabel, toolShape } from '../tools.js';
import { programLines } from '../programs.js';
import { machineModel, chuck, bedZ, hasRack, PLATE } from '../scene/model.js';
import { loadHeadMesh } from '../scene/head.js';
import { setup, rack, blockPlaced, heldTool, angleA, saveBedZ, probeLength } from '../setup.js';
import { renderer, solids, wireframe } from '../scene/gl.js';
import { matrices, ray, screen, rotAroundX, rotAroundZ, rotXY } from '../scene/math.js';
import { openMenu } from './menu.js';
import { ask } from './dialog.js';
import { levelBuffers, previewGrid, refreshLevel } from './levelgrid.js';

const ISO = { yaw: -35, pitch: 35 };
const CUT = [0.25, 0.72, 1.0, 1.0], CUT_DIM = [0.25, 0.72, 1.0, 0.24];
const RAPID = [0.75, 0.78, 0.85, 0.30];
const DONE = [0.22, 0.92, 0.52, 1.0], SEL = [1.0, 0.35, 0.85, 1.0];
const LINE_NOW = [1.0, 0.90, 0.20, 1.0];
const DROP = [0.22, 0.88, 0.78, 0.65], HOVER = [1.0, 0.68, 0.25, 0.85];
const BND_OK = [0.36, 0.58, 0.90], BND_WARN = [0.90, 0.43, 0.36];
const EMPTY = new Float32Array(0);
const AUX = [
  ['Vac', 'V', 'M801', 'M802', 'Vacuum (M801/M802)'],
  ['Air', 'R', 'M7', 'M9', 'Air assist (M7/M9)'],
  ['Light', 'G', 'M821', 'M822', 'Light (M821/M822)'],
];

function boundsBuffers(lo, hi, warn) {
  const c = warn ? BND_WARN : BND_OK;
  const [x0, y0, z0] = lo, [x1, y1, z1] = hi;
  const fill = solids([{ kind: 'box', min: lo, max: hi, colour: [...c, 0.14] }]);
  const ec = [...c, 0.85], e = [];
  const seg = (a, b) => e.push(a[0], a[1], a[2], ...ec, b[0], b[1], b[2], ...ec);
  const p = [
    [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
    [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
  ];
  for (let i = 0; i < 4; i++) {
    seg(p[i], p[(i + 1) % 4]);
    seg(p[i + 4], p[(i + 1) % 4 + 4]);
    seg(p[i], p[i + 4]);
  }
  return [fill, new Float32Array(e)];
}

function crossLines(x, y, z, r, gap, c, dropFrom) {
  const out = [
    x - r, y, z, ...c, x - gap, y, z, ...c,
    x + gap, y, z, ...c, x + r, y, z, ...c,
    x, y - r, z, ...c, x, y - gap, z, ...c,
    x, y + gap, z, ...c, x, y + r, z, ...c,
  ];
  if (dropFrom != null && dropFrom > z + 0.3) {
    out.push(x, y, dropFrom, c[0], c[1], c[2], c[3] * 0.55,
             x, y, z, c[0], c[1], c[2], c[3] * 0.85);
  }
  return new Float32Array(out);
}

// Revolved 3D spindle tool mesh (tip at z = -len, collet nose at z = 0) + ATC collar (Ø7.5 × 6.5 mm).
function toolMesh(spec, len, hasCollar) {
  if (!(len > 0)) return EMPTY;
  const dia = (spec && spec.dia > 0) ? spec.dia : 3.175;
  const r = Math.max(0.25, dia * 0.5);
  const sr = Math.max(r, (spec && spec.shank > 0 ? spec.shank : dia) * 0.5);
  const loc = Math.min(len, Math.max(0.5, (spec && spec.loc > 0) ? spec.loc : Math.max(6, dia * 3)));
  const shape = toolShape(spec);
  const out = [];
  const N = 16;
  const C_CUT = [0.78, 0.82, 0.88, 1], C_SHK = [0.46, 0.50, 0.56, 1], C_COL = [0.16, 0.72, 0.66, 1];

  const revolve = (pts, col) => {
    for (let s = 0; s < pts.length - 1; s++) {
      const [r0, z0] = pts[s], [r1, z1] = pts[s + 1];
      const dz = z1 - z0, dr = r1 - r0;
      const nLen = Math.hypot(dz, dr) || 1;
      const nr = dz / nLen, nz = -dr / nLen;
      for (let i = 0; i < N; i++) {
        const a0 = (i / N) * Math.PI * 2, a1 = ((i + 1) / N) * Math.PI * 2;
        const c0 = Math.cos(a0), s0 = Math.sin(a0), c1 = Math.cos(a1), s1 = Math.sin(a1);
        const p00 = [r0 * c0, r0 * s0, z0], p10 = [r0 * c1, r0 * s1, z0];
        const p11 = [r1 * c1, r1 * s1, z1], p01 = [r1 * c0, r1 * s0, z1];
        const n0 = [nr * c0, nr * s0, nz], n1 = [nr * c1, nr * s1, nz];
        for (const [p, n] of [[p00, n0], [p10, n1], [p11, n1], [p00, n0], [p11, n1], [p01, n0]]) {
          out.push(p[0], p[1], p[2], n[0], n[1], n[2], col[0], col[1], col[2], col[3]);
        }
      }
    }
  };

  // Cutting profile from tip (z = -len) upward to z = -len + loc
  const cut = [[0, -len]];
  if (shape === 'ball') {
    const hb = Math.min(r, loc);
    for (let k = 1; k <= 8; k++) {
      const a = (k / 8) * Math.PI * 0.5;
      const y = r - Math.cos(a) * r;
      if (y <= loc) cut.push([Math.sin(a) * r, -len + y]);
    }
    if (loc > hb) cut.push([r, -len + loc]);
  } else if (shape === 'cone') {
    const tipR = Math.min(r, ((spec && spec.tip) || 0) * 0.5);
    const half = (((spec && spec.angle) || 90) * 0.5) * Math.PI / 180;
    const ch = (r - tipR) / Math.max(1e-3, Math.tan(half));
    if (tipR > 0) cut.push([tipR, -len]);
    if (ch >= loc) cut.push([tipR + loc * Math.tan(half), -len + loc]);
    else cut.push([r, -len + ch], [r, -len + loc]);
  } else if (shape === 'thread') {
    const neckR = Math.min(r, ((spec && spec.neck) || dia * 0.7) * 0.5);
    const half = (((spec && spec.angle) || 60) * 0.5) * Math.PI / 180;
    const th = (r - neckR) * Math.tan(half), tip = (spec && spec.tip) || 0;
    cut.push([neckR, -len], [r, -len + th], [r, -len + th + tip], [neckR, -len + 2 * th + tip]);
    if (loc > 2 * th + tip) cut.push([neckR, -len + loc]);
  } else {
    cut.push([r, -len], [r, -len + loc]);
  }
  revolve(cut, C_CUT);

  const endR = cut[cut.length - 1][0], zLoc = -len + loc;
  if (zLoc < 0) {
    const zSh = Math.min(0, zLoc + Math.abs(sr - endR));
    revolve([[endR, zLoc], [sr, zSh], [sr, 0]], C_SHK);
  }
  if (hasCollar && len > 7) {
    const cr = 3.75; // 7.5 mm diameter, 6.5 mm height seated at collet nose
    revolve([[sr, -6.5], [cr, -6.5], [cr, 0], [sr, 0]], C_COL);
  }
  return new Float32Array(out);
}

// Carvera C1 head mesh (Spindle + Laser module) decoded from CarveraC1_Simplified.step.

function defaultCamera() {
  const r = rack();
  return hasRack(r)
    ? { target: [r.anchor1_x + 170, r.anchor1_y + 110, -150], ...ISO, scale: 0.6 }
    : { target: [0, 0, -150], ...ISO, scale: 0.6 };
}

function hitX(r, p) {
  const oy = r.origin[1] - p.at[1], oz = r.origin[2] - p.at[2];
  const a = r.dir[1] ** 2 + r.dir[2] ** 2, b = 2 * (oy * r.dir[1] + oz * r.dir[2]);
  const disc = b * b - 4 * a * (oy * oy + oz * oz - p.r * p.r);
  if (a < 1e-12 || disc < 0) return Infinity;
  const t = (-b - Math.sqrt(disc)) / (2 * a), x = r.origin[0] + r.dir[0] * t;
  return t > 0 && x >= p.at[0] && x <= p.at[0] + p.h ? t : Infinity;
}

function pick(r, parts) {
  let best = Infinity;
  for (const p of parts) {
    if (p.kind === 'xcyl') {
      best = Math.min(best, hitX(r, p));
      continue;
    }
    if (p.kind !== 'box') continue;
    let t0 = -Infinity, t1 = Infinity;
    for (let k = 0; k < 3; k++) {
      const d = r.dir[k], o = r.origin[k];
      if (Math.abs(d) < 1e-9) {
        if (o < p.min[k] || o > p.max[k]) t0 = Infinity;
        continue;
      }
      const a = (p.min[k] - o) / d, b = (p.max[k] - o) / d;
      t0 = Math.max(t0, Math.min(a, b));
      t1 = Math.min(t1, Math.max(a, b));
    }
    if (t0 <= t1 && t0 > 0 && t0 < best) best = t0;
  }
  return best < Infinity ? r.origin.map((o, k) => o + r.dir[k] * best) : null;
}

// Pre-build static WebGL buffers once per toolpath; done/cuts split and sel/here use O(log N) search.
function lowerBound(arr, target) {
  let lo = 0, hi = arr.length;
  while (lo < hi) {
    const mid = (lo + hi) >>> 1;
    if (arr[mid] < target) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

function eachSeg(tp, i, wrapA, emit) {
  const p = tp.points, k = i * 6;
  const x0 = p[k], y0 = p[k + 1], z0 = p[k + 2];
  const x1 = p[k + 3], y1 = p[k + 4], z1 = p[k + 5];
  if (!wrapA || !tp.aVals) { emit(x0, y0, z0, x1, y1, z1); return; }
  const a0 = tp.aVals[i * 2], a1 = tp.aVals[i * 2 + 1];
  const ns = Math.max(1, Math.min(72, Math.ceil(Math.abs(a1 - a0) / 5)));
  const rot = (y, z, deg) => {
    const r = -deg * Math.PI / 180, c = Math.cos(r), s = Math.sin(r);
    return [y * c - z * s, y * s + z * c];
  };
  let px = x0, [py, pz] = rot(y0, z0, a0);
  for (let s = 1; s <= ns; s++) {
    const f = s / ns, cx = x0 + (x1 - x0) * f;
    const [cy, cz] = rot(y0 + (y1 - y0) * f, z0 + (z1 - z0) * f, a0 + (a1 - a0) * f);
    emit(px, py, pz, cx, cy, cz);
    px = cx; py = cy; pz = cz;
  }
}

function buildPath(tp, hidden, activeTool, follow, multiTool, wrapA) {
  const n = tp.cuts.length, tools = tp.tools, aVals = wrapA ? tp.aVals : null;
  const filterFollow = follow && activeTool >= 0 && tp.toolList.includes(activeTool);
  const dimOthers = !filterFollow && multiTool && activeTool >= 0 && tp.toolList.includes(activeTool);
  const visible = i => {
    const t = tools ? tools[i] : -1;
    return filterFollow ? t === activeTool : !(t >= 0 && hidden[t]);
  };
  let nCut = 0, nRap = 0;
  for (let i = 0; i < n; i++) {
    if (!visible(i)) continue;
    const ns = aVals ? Math.max(1, Math.min(72, Math.ceil(Math.abs(aVals[i * 2 + 1] - aVals[i * 2]) / 5))) : 1;
    if (tp.cuts[i]) nCut += ns;
    else nRap += ns;
  }
  const rapids = new Float32Array(nRap * 14);
  const cuts = new Float32Array(nCut * 14);
  const done = new Float32Array(nCut * 14);
  const cutLines = new Uint32Array(nCut);
  let ri = 0, ci = 0, li = 0;
  const put = (dst, o, ax, ay, az, bx, by, bz, c) => {
    dst[o] = ax; dst[o + 1] = ay; dst[o + 2] = az;
    dst[o + 3] = c[0]; dst[o + 4] = c[1]; dst[o + 5] = c[2]; dst[o + 6] = c[3];
    dst[o + 7] = bx; dst[o + 8] = by; dst[o + 9] = bz;
    dst[o + 10] = c[0]; dst[o + 11] = c[1]; dst[o + 12] = c[2]; dst[o + 13] = c[3];
  };
  for (let i = 0; i < n; i++) {
    if (!visible(i)) continue;
    const isCut = !!tp.cuts[i];
    const c = isCut && dimOthers && tools && tools[i] !== activeTool ? CUT_DIM : CUT;
    eachSeg(tp, i, wrapA, (ax, ay, az, bx, by, bz) => {
      if (!isCut) {
        put(rapids, ri, ax, ay, az, bx, by, bz, RAPID);
        ri += 14;
      } else {
        put(cuts, ci, ax, ay, az, bx, by, bz, c);
        put(done, ci, ax, ay, az, bx, by, bz, DONE);
        cutLines[li++] = tp.lines[i];
        ci += 14;
      }
    });
  }
  return { rapids, cuts, done, cutLines };
}

function lineSegs(tp, line, c, wrapA) {
  if (!tp || !line) return EMPTY;
  const lines = tp.lines, start = lowerBound(lines, line);
  let end = start;
  while (end < lines.length && lines[end] === line) end++;
  if (end === start) return EMPTY;
  const out = [];
  for (let i = start; i < end; i++) {
    eachSeg(tp, i, wrapA, (ax, ay, az, bx, by, bz) =>
      out.push(ax, ay, az, c[0], c[1], c[2], c[3], bx, by, bz, c[0], c[1], c[2], c[3]));
  }
  return new Float32Array(out);
}

export function View3d() {
  const s = useStore();
  const mode = s.ui.view || '2d';
  const setMode = v => update(st => { st.ui.view = v; }, 'ui');
  const canvas = useRef(null), wrap = useRef(null), gl = useRef(null), bufs = useRef({});
  const drag = useRef(null), bedProbe = useRef(null);
  const [size, setSize] = useState({ w: 400, h: 300 });
  const [hiddenTools, setHiddenTools] = useState({});
  const [followTool, setFollowTool] = useState(false);
  const [simOn, setSimOn] = useState(false);
  const [simPlay, setSimPlay] = useState(false);
  const [simSpeed, setSimSpeed] = useState(1);
  const [simState, setSimState] = useState(null);
  const simRef = useRef(null), scrubRef = useRef({ raf: 0, tgt: 0 });
  const cam = s.ui.cam || defaultCamera();
  const setCam = c => update(st => { st.ui.cam = c; }, 'ui');
  const viewCam = mode === '2d' ? { ...cam, yaw: 0, pitch: 89.9 } : cam;

  const hold = setup(), at = rack(), bz = bedZ(hold, at);
  const tool = heldTool();
  const tp = toolpath(s.job.known ? programLines(s.job.path) : null);
  useEffect(() => { setHiddenTools({}); setSimOn(false); setSimPlay(false); }, [s.job.path, s.job.size]);
  const st = parseStatus(s.status || '');
  const alVal = st.fields.O || '';
  useEffect(() => {
    if (s.link === 'up') refreshLevel();
  }, [alVal, s.link]);
  const inch = /\bG20\b/.test(s.modal || '');
  const uScale = inch ? 25.4 : 1;
  const fmtU = mm => (mm / uScale).toFixed(inch ? 4 : 3);
  const mRaw = nums(st.fields.MPos), wRaw = nums(st.fields.WPos);
  const known = mRaw.length >= 3 && wRaw.length >= 3;
  const m = known ? mRaw.slice(0, 3).map(v => v * uScale) : [];
  const w = known ? wRaw.slice(0, 3).map(v => v * uScale) : [];
  const offline = s.link !== 'up';
  const busy = offline || active(runOf(s.job)) || st.state === 'Home';
  const diag = parseDiag(s.diag);
  const toggleAux = (onCmd, offCmd, cur) => {
    send(cur ? offCmd : onCmd);
    setTimeout(() => send('diagnose', true), 150);
  };
  const wcs = activeWcs(s.modal);
  const wcsRot = parseFloat(st.fields.R) || 0;
  const rotXYDeg = hold.mount === 'rotary' ? 0 : wcsRot;
  const L = tool.len;
  const nose = known ? [m[0], m[1], m[2]] : null;
  const tip = known ? [m[0], m[1], m[2] - L] : null;
  const [rwx, rwy] = known ? rotXY(w[0], w[1], wcsRot) : [0, 0];
  const rawOff = known ? [m[0] - rwx, m[1] - rwy, m[2] - w[2] - probeLength(at) - tool.tlo] : null;
  const g52Raw = nums(st.fields.G52);
  const g52 = g52Raw.length >= 3 ? g52Raw.slice(0, 3).map(v => v * uScale) : [0, 0, 0];
  const g52On = !!(g52[0] || g52[1] || g52[2]);
  const [rgx, rgy] = g52On ? rotXY(g52[0], g52[1], wcsRot) : [0, 0];
  const wcsOff = rawOff ? [rawOff[0] - rgx, rawOff[1] - rgy, rawOff[2] - g52[2]] : null;
  const block = blockPlaced(hold, at, wcsOff, known);
  const offset = rawOff || (hold.mount === 'rotary'
    ? (() => {
      const c = chuck(at, hold);
      return c ? [c.x - Math.min(hold.round.x0, hold.round.x1), c.y, c.z] : [0, 0, bz];
    })()
    : (block
      ? [block.x - Math.min(hold.block.x0, hold.block.x1),
         block.y - Math.min(hold.block.y0, hold.block.y1),
         bz + block.z - Math.min(hold.block.z0, hold.block.z1)]
      : [0, 0, bz]));
  const placed = { ...hold, block };
  const key = JSON.stringify([placed, at]);
  const parts = useMemo(() => machineModel(at, placed), [key]);

  const simOff = wcsOff ? [wcsOff[0] + g52[0], wcsOff[1] + g52[1], wcsOff[2] + g52[2]] : offset;
  const simPiv = wcsOff || offset;
  const offKey = `${offset[0].toFixed(2)},${offset[1].toFixed(2)},${offset[2].toFixed(2)},${rotXYDeg.toFixed(3)},${g52[0].toFixed(2)},${g52[1].toFixed(2)}`;
  useEffect(() => {
    if (!simOn || !tp || !tp.cuts.length) {
      simRef.current = null;
      setSimState(null);
      setSimPlay(false);
      return;
    }
    const eng = createSim(tp, placed, at, simOff, parts, s.tools, rotXYDeg, simPiv);
    simRef.current = eng;
    setSimState(eng.advanceTo(eng.total));
    setSimPlay(false);
  }, [simOn, tp, key, offKey, s.tools]);

  useEffect(() => {
    if (!simOn || !simPlay || !simRef.current) return;
    const eng = simRef.current;
    const totalT = Math.max(0.1, eng.totalSec);
    let tSec = simState ? simState.time : 0;
    let raf = 0, last = performance.now(), lastMesh = 0;
    const step = now => {
      const dt = Math.min(0.1, (now - last) / 1000);
      last = now;
      tSec = Math.min(totalT, tSec + dt * simSpeed);
      const meshNow = (now - lastMesh >= 80) || tSec >= totalT;
      if (meshNow) lastMesh = now;
      setSimState(eng.advanceTime(tSec, meshNow));
      if (tSec >= totalT) { setSimPlay(false); return; }
      raf = requestAnimationFrame(step);
    };
    raf = requestAnimationFrame(step);
    return () => cancelAnimationFrame(raf);
  }, [simOn, simPlay, simSpeed, tp]);

  const a = simOn && simState ? simState.a : angleA();

  // Save coordinate.bed_z from the slow-probe [PRB:x,y,z:1] result after o<probe_z> finishes.
  useEffect(() => {
    const bp = bedProbe.current;
    if (!bp || !known) return;
    if (/^(Run|Home)/.test(st.state)) { bp.sawActive = true; return; }
    if (/^Alarm/.test(st.state)) { bedProbe.current = null; return; }
    if (st.state === 'Idle' && bp.sawActive) {
      bedProbe.current = null;
      if (s.lastProbe && s.lastProbe.seq > bp.seq) {
        saveBedZ(s.lastProbe.z - probeLength(at));
      }
    }
  }, [st.state, s.lastProbe, known]);

  useEffect(() => {
    gl.current = renderer(canvas.current);
    const ro = new ResizeObserver(() => setSize({ w: wrap.current.clientWidth,
                                                   h: wrap.current.clientHeight }));
    ro.observe(wrap.current);
    return () => ro.disconnect();
  }, []);

  const r = gl.current, b = bufs.current;
  const setScene = () => {
    r.set(b.scene, solids(parts.filter(p => p.colour !== 'stock')));
    r.set(b.stock, solids(parts.filter(p => p.colour === 'stock')));
    r.set(b.wire, wireframe(parts));
    b.sceneKey = key;
  };
  if (r && !b.scene) {
    b.scene = r.buffer(EMPTY, true);
    b.stock = r.buffer(EMPTY, true);
    b.wire = r.buffer(EMPTY, false);
    b.head = r.buffer(EMPTY, true);
    loadHeadMesh(data => {
      if (gl.current && bufs.current.head) {
        gl.current.set(bufs.current.head, data);
        setSize(v => ({ ...v }));
      }
    });
    for (const k of ['tool', 'turning', 'lvlMesh', 'bndMesh', 'simMesh']) b[k] = r.buffer(EMPTY, true);
    for (const k of ['mark', 'rapids', 'cuts', 'done', 'sel', 'here', 'lvlLine', 'drop', 'hover', 'bndLine', 'simWarn'])
      b[k] = r.buffer(EMPTY, false);
    setScene();
  }
  if (r && b.sceneKey !== key) setScene();
  const activeToolN = simOn
    ? (simState && simState.tool > 0 ? simState.tool : ((tp && tp.toolList && tp.toolList[0]) || (tool.n > 0 ? tool.n : 1)))
    : tool.n;
  const activeSpec = activeToolN > 0 ? slotTool(s.tools, activeToolN) : null;
  const drawLen = simOn
    ? (activeSpec && activeSpec.oal > 18 ? activeSpec.oal - 12 : (L > 0 ? L : 26))
    : L;
  const hasCollar = activeToolN > 0;
  const toolKey = `${drawLen.toFixed(2)} ${hasCollar ? 1 : 0} ` + (activeSpec
    ? `${activeSpec.type} ${activeSpec.dia} ${activeSpec.loc} ${activeSpec.shank} ${activeSpec.angle || 0} ${activeSpec.tip || 0} ${activeSpec.neck || 0}`
    : `${tool.dia}`);
  if (r && b.toolKey !== toolKey) {
    r.set(b.tool, toolMesh(activeSpec || { dia: tool.dia, type: 'end_mill' }, drawLen, hasCollar));
    b.toolKey = toolKey;
  }
  const turnKey = hold.mount === 'rotary' ? `${a} ${key}` : '';
  if (r && b.turnKey !== turnKey) {
    const jawFloats = [], mark = [];
    if (hold.mount === 'rotary') {
      const c = chuck(at, hold), sr = hold.round.dia / 2;
      // Exact Carvera 4-jaw stepped chuck geometry from fixtures.mesh (10.4 mm wide,
      // radial tiers 10.2 / 7.7 / 7.5 mm, axial heights 13.9 / 8.9 / 3.9 mm from faceX).
      const rev = c.jawMode > 0;
      const hs = rev ? [3.9, 8.9, 13.9] : [13.9, 8.9, 3.9];
      const stepW = rev ? [7.5, 7.7, 10.2] : [10.2, 7.7, 7.5];
      const rOff = c.jawMode === 2 ? stepW[0] : c.jawMode === 3 ? stepW[0] + stepW[1] : 0;
      const baseR = Math.max(2, sr - rOff);
      const hw = 5.1, hwTip = 2.4; // 10.2 mm jaw width tapering to 4.8 mm wedge nose
      const col = [0.62, 0.65, 0.70, 1];
      const putTrap = (x0, x1, r0, r1, w0, w1, ca, sa) => {
        // Local (x, radial r, tangential t) -> world (x, c.y + r*ca - t*sa, c.z + r*sa + t*ca)
        const W = (x, rr, tt) => [x, c.y + rr * ca - tt * sa, c.z + rr * sa + tt * ca];
        const quad = (p0, p1, p2, p3, nx, nr, nt) => {
          const ny = nr * ca - nt * sa, nz = nr * sa + nt * ca;
          for (const v of [p0, p1, p2, p0, p2, p3]) {
            jawFloats.push(v[0], v[1], v[2], nx, ny, nz, col[0], col[1], col[2], col[3]);
          }
        };
        const a0 = W(x0, r0, -w0), a1 = W(x0, r1, -w1), a2 = W(x0, r1, w1), a3 = W(x0, r0, w0);
        const b0 = W(x1, r0, -w0), b1 = W(x1, r1, -w1), b2 = W(x1, r1, w1), b3 = W(x1, r0, w0);
        const dr = r1 - r0, dw = w1 - w0, sl = Math.hypot(dr, dw) || 1;
        quad(b0, b1, b2, b3, 1, 0, 0);               // +X front face
        quad(a0, a3, a2, a1, -1, 0, 0);              // -X back face
        quad(a1, a2, b2, b1, 0, 1, 0);               // +R outer face
        quad(a0, b0, b3, a3, 0, -1, 0);              // -R inner gripping face
        quad(a2, a3, b3, b2, 0, -dw / sl, dr / sl);  // +T tapered side
        quad(a0, a1, b1, b0, 0, -dw / sl, -dr / sl); // -T tapered side
      };
      for (let k = 0; k < 4; k++) {
        const ang = (a + k * 90) * Math.PI / 180;
        const ca = Math.cos(ang), sa = Math.sin(ang);
        let rr = baseR;
        for (let s = 0; s < 3; s++) {
          const w0 = !rev && s === 0 ? hwTip : hw;
          const w1 = rev && s === 2 ? hwTip : hw;
          putTrap(c.faceX, c.faceX + hs[s], rr, rr + stepW[s], w0, w1, ca, sa);
          rr += stepW[s];
        }
      }
      const ang = (90 + a) * Math.PI / 180;
      const y = c.y + sr * 1.01 * Math.cos(ang), z = c.z + sr * 1.01 * Math.sin(ang);
      mark.push(c.x, y, z, 0.9, 0.43, 0.36, 1, c.x + hold.round.len, y, z, 0.9, 0.43, 0.36, 1);
    }
    r.set(b.turning, new Float32Array(jawFloats));
    r.set(b.mark, new Float32Array(mark));
    b.turnKey = turnKey;
  }
  const doneLine = s.job.known && s.done && s.done.key === `${s.job.path} ${s.job.size}`
    ? s.done.line : 0;
  const wrapA = hold.mount === 'rotary' && !!(tp && tp.aVals);
  const toolList = tp && tp.toolList ? tp.toolList : [];
  const multiTool = toolList.length > 1;
  const toolVisKey = `${wrapA ? 1 : 0} ` + (multiTool
    ? `${followTool ? 1 : 0} ${tool.n} ${toolList.map(t => (hiddenTools[t] ? 0 : 1)).join('')}`
    : '');
  const pathKey = useRef(null), visKeyRef = useRef('');
  if (r && (pathKey.current !== tp || visKeyRef.current !== toolVisKey)) {
    if (tp) {
      const built = buildPath(tp, hiddenTools, tool.n, followTool, multiTool, wrapA);
      r.set(b.rapids, built.rapids);
      r.set(b.cuts, built.cuts);
      r.set(b.done, built.done);
      b.cutLines = built.cutLines;
    } else {
      r.set(b.rapids, EMPTY);
      r.set(b.cuts, EMPTY);
      r.set(b.done, EMPTY);
      b.cutLines = null;
    }
    pathKey.current = tp;
    visKeyRef.current = toolVisKey;
    b.line = -1;
    b.selLine = -1;
  }
  if (r && b.selLine !== s.selLine) {
    r.set(b.sel, lineSegs(tp, s.selLine, SEL, wrapA));
    b.selLine = s.selLine;
  }
  if (r && b.line !== s.job.line) {
    r.set(b.here, lineSegs(tp, s.job.line, LINE_NOW, wrapA));
    b.line = s.job.line;
  }
  const doneVerts = b.cutLines && doneLine > 0 ? lowerBound(b.cutLines, doneLine) * 2 : 0;

  const stockTopZ = hold.mount !== 'rotary' && hold.blockOn ? bz + block.z + block.h : null;
  const lvlZ = (stockTopZ != null ? stockTopZ : bz) + 0.15;
  const al = s.ui.al;
  const showPrev = !alVal && known && s.alPreview;
  const lvlMode = alVal && s.level ? 'active' : showPrev ? 'preview' : s.level ? 'paused' : '';
  const lvlKey = lvlMode === 'preview'
    ? `p ${al.x} ${al.y} ${al.w} ${al.d} ${al.nx} ${al.ny} ${offset[0].toFixed(2)} ${offset[1].toFixed(2)} ${lvlZ}`
    : lvlMode
      ? `${lvlMode} ${s.level.nx} ${s.level.ny} ${s.level.delta} ${lvlZ}`
      : '';
  if (r && (b.lvlRef !== s.level || b.lvlKey !== lvlKey)) {
    const g = lvlMode === 'preview' ? previewGrid(al, offset) : (lvlMode ? s.level : null);
    const [lm, ll] = levelBuffers(g, lvlZ, lvlMode || 'active');
    r.set(b.lvlMesh, lm);
    r.set(b.lvlLine, ll);
    b.lvlRef = s.level;
    b.lvlKey = lvlKey;
  }

  const dropHit = mode === '3d' && tip
    ? pick({ origin: [tip[0], tip[1], 1000], dir: [0, 0, -1] }, parts) : null;
  const dropZ = dropHit ? dropHit[2] : bz;
  const dropKey = mode === '3d' && tip
    ? `${tip[0].toFixed(2)} ${tip[1].toFixed(2)} ${tip[2].toFixed(2)} ${dropZ.toFixed(2)}`
    : '';
  if (r && b.dropKey !== dropKey) {
    r.set(b.drop, dropKey ? crossLines(tip[0], tip[1], dropZ + 0.15, 6, 1.5, DROP, tip[2]) : EMPTY);
    b.dropKey = dropKey;
  }
  if (r && mode !== '3d' && b.hoverOn) {
    r.set(b.hover, EMPTY);
    b.hoverOn = false;
  }

  const showBounds = !!s.ui.bounds;
  const hasBounds = tp && isFinite(tp.lo[0]);
  let bx0 = 0, bx1 = 0, by0 = 0, by1 = 0;
  if (hasBounds) {
    bx0 = by0 = Infinity; bx1 = by1 = -Infinity;
    for (const cx of [tp.lo[0], tp.hi[0]]) {
      for (const cy of [tp.lo[1], tp.hi[1]]) {
        const [rx, ry] = rotXY(cx, cy, rotXYDeg);
        const mx0 = offset[0] + rx, my0 = offset[1] + ry;
        if (mx0 < bx0) bx0 = mx0; if (mx0 > bx1) bx1 = mx0;
        if (my0 < by0) by0 = my0; if (my0 > by1) by1 = my0;
      }
    }
  }
  const px0 = at.anchor1_x + PLATE.x, py0 = at.anchor1_y + PLATE.y;
  const outOfBed = known && hasBounds && (bx0 < px0 || bx1 > px0 + PLATE.w ||
                                          by0 < py0 || by1 > py0 + PLATE.d);
  const bndKey = showBounds && hasBounds
    ? `${tp.lo.join(',')} ${tp.hi.join(',')} ${outOfBed ? 1 : 0}` : '';
  if (r && b.bndKey !== bndKey) {
    const [bm, bl] = bndKey ? boundsBuffers(tp.lo, tp.hi, outOfBed) : [EMPTY, EMPTY];
    r.set(b.bndMesh, bm);
    r.set(b.bndLine, bl);
    b.bndKey = bndKey;
  }

  const simMeshVer = simOn && simState ? simState.meshVer : 0;
  if (r && (b.simMeshVer !== simMeshVer || b.simOn !== simOn)) {
    r.set(b.simMesh, simOn && simState ? simState.mesh : EMPTY);
    b.simMeshVer = simMeshVer;
    b.simOn = simOn;
  }
  const simWarnLen = simOn && simState ? simState.warnLines.length : 0;
  if (r && (b.simWarnLen !== simWarnLen || (!simOn && b.simWarnLen))) {
    r.set(b.simWarn, simOn && simState ? simState.warnLines : EMPTY);
    b.simWarnLen = simWarnLen;
  }
  const simNose = simOn && simState && simState.tip
    ? [simState.tip[0], simState.tip[1], simState.tip[2] + drawLen] : null;
  const drawNose = simOn ? simNose : nose;

  const mx = matrices(viewCam, size.w, size.h);
  const drawFrame = () => {
    if (!r) return;
    const dpr = devicePixelRatio || 1, cv = canvas.current;
    const pw = Math.round(size.w * dpr), ph = Math.round(size.h * dpr);
    if (cv.width !== pw || cv.height !== ph) {
      cv.width = pw;
      cv.height = ph;
    }
    const pathDepth = mode === '3d';
    const rotMvp = rotXYDeg ? rotAroundZ(mx.mvp, offset[0], offset[1], rotXYDeg) : mx.mvp;
    const stockMvp = rotXYDeg && wcsOff ? rotAroundZ(mx.mvp, wcsOff[0], wcsOff[1], rotXYDeg) : rotMvp;
    const pathMvp = wrapA ? rotAroundX(mx.mvp, offset[1], offset[2], a) : rotMvp;
    const draws = [
      ...(mode === '3d' ? [{ b: b.scene }, { b: b.turning }, { b: b.mark }]
                        : [{ b: b.wire, depth: false }]),
      { b: b.lvlMesh, depth: pathDepth },
      { b: b.lvlLine, depth: pathDepth },
      { b: b.rapids, off: offset, depth: pathDepth, mvp: pathMvp },
      { b: b.done, off: offset, depth: pathDepth, first: 0, count: doneVerts, mvp: pathMvp },
      { b: b.cuts, off: offset, depth: pathDepth, first: doneVerts, mvp: pathMvp },
      { b: b.sel, off: offset, depth: false, mvp: pathMvp },
      { b: b.here, off: offset, depth: false, mvp: pathMvp },
    ];
    if (showBounds && hasBounds) {
      if (mode === '3d') draws.push({ b: b.bndMesh, off: offset, depth: true, depthWrite: false, mvp: rotMvp });
      draws.push({ b: b.bndLine, off: offset, depth: pathDepth, mvp: rotMvp });
    }
    if (mode === '3d') {
      if (simOn && simState) {
        const simMvp = simState.rotaryAxis
          ? rotAroundX(mx.mvp, simState.rotaryAxis[0], simState.rotaryAxis[1], simState.a) : stockMvp;
        draws.push({ b: b.simMesh, depth: true, mvp: simMvp });
        draws.push({ b: b.simWarn, depth: false });
      } else {
        draws.push({ b: b.stock, depth: true, depthWrite: false, mvp: stockMvp });
      }
      if (!simOn && tip) draws.push({ b: b.drop, depth: true });
      if (b.hoverOn) draws.push({ b: b.hover, depth: true });
    }
    if (drawNose && mode === '3d') draws.push({ b: b.head, off: drawNose }, { b: b.tool, off: drawNose });
    r.frame(mx.mvp, cv.width, cv.height, draws);
  };

  useLayoutEffect(drawFrame);

  const setHover = hit => {
    if (!r) return;
    if (!hit) {
      if (!b.hoverOn) return;
      r.set(b.hover, new Float32Array(0));
      b.hoverOn = false;
    } else {
      r.set(b.hover, crossLines(hit[0], hit[1], hit[2] + 0.15, 5, 1.2, HOVER, null));
      b.hoverOn = true;
    }
    drawFrame();
  };

  const local = e => {
    const rc = canvas.current.getBoundingClientRect();
    return [e.clientX - rc.left, e.clientY - rc.top];
  };
  const down = e => {
    e.currentTarget.setPointerCapture(e.pointerId);
    drag.current = { p: local(e), moved: false, pan: mode === '2d' || e.button !== 0 || e.shiftKey };
  };
  const move = e => {
    const d = drag.current;
    if (!d) {
      if (mode === '3d' && !busy) {
        const [px, py] = local(e);
        setHover(pick(ray(mx, px, py, size.w, size.h), parts));
      }
      return;
    }
    const p = local(e), dx = p[0] - d.p[0], dy = p[1] - d.p[1];
    if (Math.abs(dx) + Math.abs(dy) > 3) { d.moved = true; setHover(null); }
    if (!d.moved) return;
    d.p = p;
    if (d.pan) {
      const m0 = matrices(viewCam, size.w, size.h);
      const t = cam.target.map((v, k) => v - (m0.right[k] * dx - m0.up[k] * dy) * cam.scale);
      setCam({ ...cam, target: t });
    } else {
      setCam({ ...cam, yaw: cam.yaw + dx * 0.3,
               pitch: Math.max(-5, Math.min(89.9, cam.pitch + dy * 0.3)) });
    }
  };
  const up = e => {
    const d = drag.current;
    drag.current = null;
    if (!d || d.moved || (mode === '3d' && d.pan) || busy) return;
    const [px, py] = local(e);
    const hit = pick(ray(matrices(viewCam, size.w, size.h), px, py, size.w, size.h), parts);
    if (!hit) return;
    const here = `X${fmtU(hit[0])} Y${fmtU(hit[1])}`;
    const [wxMm, wyMm] = rotXY(hit[0] - offset[0], hit[1] - offset[1], -rotXYDeg);
    // o<z_probe> switches to G21 internally, so its args are always mm
    const probe = `o<z_probe> call [${wxMm.toFixed(3)}] [${wyMm.toFixed(3)}]`;
    const clearZ = inch ? 'G53 G0 Z[#<_clearance_z> / 25.4]' : 'G53 G0 Z#<_clearance_z>';
    const onBed = Math.abs(hit[2] - bz) < 0.25;
    const probeBed = () => {
      ask(`Probe bed Z at MX${(hit[0] / uScale).toFixed(2)} MY${(hit[1] / uScale).toFixed(2)}?`, () => {
        bedProbe.current = { sawActive: false, seq: s.lastProbe ? s.lastProbe.seq : 0 };
        send(`o<probe_z> call [${hit[0].toFixed(3)}] [${hit[1].toFixed(3)}]`);
      }, 'Probe bed Z');
    };
    const doProbe = () => {
      if (tool.n === 0) send(probe);
      else ask('Probe Z with current tool?', () => send(probe), 'Probe');
    };
    const [gxMm, gyMm] = wcsOff ? rotXY(hit[0] - wcsOff[0], hit[1] - wcsOff[1], -rotXYDeg) : [wxMm, wyMm];
    const items = [
      ['Go here', true, () => { send(clearZ); send('G53 G0 ' + here); }],
      ['Place job here', known, () => send(`G52 X${fmtU(gxMm)} Y${fmtU(gyMm)}`)],
      ['Set XY0 here', true, () => send('G10 L2 P0 ' + here)],
      ['Fetch T0 & Probe Z', known, () => send(`M495 X${wxMm.toFixed(3)} Y${wyMm.toFixed(3)} O0 F0`)],
      ['Probe Z here', known, doProbe],
    ];
    if (g52On) items.push(['Clear G52', true, () => send('G52 X0 Y0 Z0')]);
    if (onBed) items.push(['Probe bed Z here', known, probeBed]);
    openMenu(e, items, {
      hit,
      title: known ? `X ${(wxMm / uScale).toFixed(inch ? 3 : 2)}  Y ${(wyMm / uScale).toFixed(inch ? 3 : 2)}`
                   : `MX ${(hit[0] / uScale).toFixed(inch ? 3 : 2)}  MY ${(hit[1] / uScale).toFixed(inch ? 3 : 2)}`,
    });
  };
  const wheel = e => {
    e.preventDefault();
    const [px, py] = local(e);
    const m0 = matrices(viewCam, size.w, size.h);
    const k = Math.pow(1.1, e.deltaY / 100), sc = Math.max(0.005, Math.min(5, cam.scale * k));
    const ox = (px - size.w / 2) * (cam.scale - sc), oy = (size.h / 2 - py) * (cam.scale - sc);
    const t = cam.target.map((v, j) => v + m0.right[j] * ox + m0.up[j] * oy);
    setCam({ ...cam, target: t, scale: sc });
  };
  const fitBox = (x0, y0, z0, x1, y1, z1, pad = 1.25) => {
    const wMm = Math.max(10, x1 - x0), hMm = Math.max(10, y1 - y0);
    setCam({ ...cam, target: [(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2],
             scale: Math.max(wMm * pad / Math.max(1, size.w), hMm * pad / Math.max(1, size.h)) });
  };
  const fitBed = () => fitBox(
    at.anchor1_x + PLATE.x - 10, at.anchor1_y + PLATE.y - 10, bz,
    at.anchor1_x + PLATE.x + PLATE.w + 45, at.anchor1_y + PLATE.y + PLATE.d + 10, bz, 1.08,
  );
  const fitSmart = () => {
    if (hasBounds) {
      return fitBox(bx0, by0, tp.lo[2] + offset[2], bx1, by1, tp.hi[2] + offset[2], 1.35);
    }
    if (hold.mount === 'rotary') {
      const c = chuck(at, hold), sr = hold.round.dia / 2;
      return fitBox(c.x - 42, c.y - sr - 20, c.z - sr, c.x + hold.round.len + 20, c.y + sr + 20, c.z + sr);
    }
    if (hold.blockOn)
      return fitBox(block.x, block.y, bz + block.z,
                    block.x + block.w, block.y + block.d, bz + block.z + block.h);
    return fitBed();
  };

  const wcsAt = wcsOff ? screen(mx, wcsOff, size.w, size.h) : null;
  const g52At = known && g52On ? screen(mx, offset, size.w, size.h) : null;
  let wcsTf = '';
  if (wcsAt && (mode === '3d' || rotXYDeg)) {
    const [xx, xy] = rotXY(10, 0, rotXYDeg);
    const [yx, yy] = rotXY(0, 10, rotXYDeg);
    const px = screen(mx, [wcsOff[0] + xx, wcsOff[1] + xy, wcsOff[2]], size.w, size.h);
    const py = screen(mx, [wcsOff[0] + yx, wcsOff[1] + yy, wcsOff[2]], size.w, size.h);
    const k = Math.max(1e-6, Math.hypot(px[0] - wcsAt[0], px[1] - wcsAt[1]),
                             Math.hypot(py[0] - wcsAt[0], py[1] - wcsAt[1])) / 1.35;
    const a = (px[0] - wcsAt[0]) / k, b1 = (px[1] - wcsAt[1]) / k;
    const c = (py[0] - wcsAt[0]) / k, d1 = (py[1] - wcsAt[1]) / k;
    wcsTf = `transform:matrix(${a.toFixed(4)},${b1.toFixed(4)},${c.toFixed(4)},${d1.toFixed(4)},0,0)`;
  }
  const headAt = tip ? screen(mx, tip, size.w, size.h) : null;
  const pickAt = s.menu && s.menu.hit ? screen(mx, s.menu.hit, size.w, size.h) : null;
  const headCls = /^(Run|Home)/.test(st.state) ? 'run'
                : /^Alarm/.test(st.state) ? 'alarm'
                : /^(Hold|Pause)/.test(st.state) ? 'hold' : 'idle';

  // Z depth gauge (machine Z from 5 down to bz - 5)
  const zMin = bz - 5, zMax = 5;
  const zPct = z => Math.max(0, Math.min(100, ((zMax - z) / (zMax - zMin)) * 100));
  const pickZ = s.menu && s.menu.pickZ != null ? s.menu.pickZ : null;
  const onZClick = e => {
    if (e.button !== 0 || busy || !known) return;
    e.stopPropagation();
    const rc = e.currentTarget.getBoundingClientRect();
    const f = Math.max(0, Math.min(1, (e.clientY - rc.top) / Math.max(1, rc.height)));
    const mz = Math.max(bz, Math.min(0, zMax - f * (zMax - zMin)));
    const wz = mz - offset[2];
    const items = [
      ['Set Z0 here', true, () => send(`G10 L2 P0 Z${fmtU(mz + L)}`)],
      ['Go to Z here', true, () => send(`G53 G0 Z${fmtU(Math.min(0, mz + L))}`)],
    ];
    if (stockTopZ != null) {
      items.push(['Set Z0 at stock top', true, () => send(`G10 L2 P0 Z${fmtU(stockTopZ + L)}`)]);
    }
    items.push(['Set Z0 at current tip', true, () => send('G10 L20 P0 Z0')]);
    openMenu(e, items, {
      pickZ: mz,
      title: `Z ${(wz / uScale).toFixed(inch ? 3 : 2)}  (MZ ${(mz / uScale).toFixed(inch ? 3 : 2)})`,
    });
  };

  return h('div', { class: 'view3d', ref: wrap },
    h('canvas', { ref: canvas, style: `width:${size.w}px;height:${size.h}px`,
                  onPointerDown: down, onPointerMove: move, onPointerUp: up,
                  onPointerLeave: () => setHover(null), onWheel: wheel,
                  onContextMenu: e => e.preventDefault() }),

    h('div', { class: 'view-bar' },
      h('div', { class: 'view-seg' },
        h('button', { class: mode === '2d' ? 'on' : '', onClick: () => setMode('2d') }, '2D'),
        h('button', { class: mode === '3d' ? 'on' : '', onClick: () => setMode('3d') }, '3D')),
      mode === '3d' && h('button', { onClick: () => setCam({ ...cam, ...ISO }) }, 'Iso'),
      h('button', { onClick: fitSmart, title: 'Fit job' }, 'Fit'),
      h('button', { onClick: fitBed, title: 'Fit bed' }, 'Bed'),
      tp && tp.cuts.length > 0 && h('button', {
        class: simOn ? 'on' : '',
        title: '3D stock simulation',
        onClick: () => {
          if (!simOn && mode !== '3d') setMode('3d');
          setSimOn(v => !v);
        },
      }, 'Sim'),
      hasBounds && h('button', {
        class: 'bounds-pill' + (showBounds ? ' on' : '') + (outOfBed ? ' warn' : ''),
        title: `X ${tp.lo[0].toFixed(1)}..${tp.hi[0].toFixed(1)} Y ${tp.lo[1].toFixed(1)}..${tp.hi[1].toFixed(1)} Z ${tp.lo[2].toFixed(1)}..${tp.hi[2].toFixed(1)}`,
        onClick: () => update(st => { st.ui.bounds = !st.ui.bounds; }, 'ui'),
      }, `${(tp.hi[0] - tp.lo[0]).toFixed(1)}×${(tp.hi[1] - tp.lo[1]).toFixed(1)}×${(tp.hi[2] - tp.lo[2]).toFixed(1)} mm` +
         (outOfBed ? ' Out of bed' : '')),
      h('div', { class: 'view-seg view-aux' },
        AUX.map(([lab, key, onCmd, offCmd, tip]) => {
          const on = !!(diag[key] && diag[key].startsWith('1'));
          return h('button', { class: on ? 'on' : '', disabled: offline, title: tip,
                               onClick: () => toggleAux(onCmd, offCmd, on) }, lab);
        }))),

    (multiTool || (simOn && simState && (simState.counts.rapid + simState.counts.bed + simState.counts.anchor) > 0)) && h('div', { class: 'tool-bar' },
      multiTool && h('button', {
        class: followTool ? 'on' : '',
        title: 'Follow active tool',
        onClick: () => setFollowTool(v => !v),
      }, 'Auto'),
      multiTool && toolList.map(t => {
        const cur = t === tool.n;
        const vis = followTool && tool.n >= 0 && toolList.includes(tool.n) ? cur : !hiddenTools[t];
        const td = slotTool(s.tools, t);
        const tName = td ? ` — ${toolLabel(td)}` : '';
        return h('button', {
          key: t,
          class: (vis ? 'on' : '') + (cur ? ' cur' : ''),
          title: followTool ? `Show T${t}${tName} (exits Auto)` : `${vis ? 'Hide' : 'Show'} T${t}${tName}`,
          onClick: () => {
            if (followTool) {
              setFollowTool(false);
              setHiddenTools(prev => {
                const next = { ...prev };
                for (const o of toolList) next[o] = o !== t;
                return next;
              });
            } else {
              setHiddenTools(prev => ({ ...prev, [t]: !prev[t] }));
            }
          },
        }, `T${t}`);
      }),
      simOn && simState && simState.counts.rapid > 0 && h('span', {
        class: 'bounds-pill warn', title: `${simState.counts.rapid} rapid hits`,
      }, 'Rapid in stock'),
      simOn && simState && simState.counts.bed > 0 && h('span', {
        class: 'bounds-pill warn', title: `${simState.counts.bed} bed gouges`,
      }, 'Bed gouge'),
      simOn && simState && simState.counts.anchor > 0 && h('span', {
        class: 'bounds-pill warn', title: `${simState.counts.anchor} anchor hits`,
      }, 'Anchor hit')),

    wcsAt && h('div', { class: 'wcs-pin', style: `left:${wcsAt[0].toFixed(1)}px;top:${wcsAt[1].toFixed(1)}px` },
      h('span', { class: 'wcs-cross', style: wcsTf }),
      h('span', { class: 'wcs-lbl' }, wcs || 'W0')),
    g52At && h('div', { class: 'wcs-pin', style: `left:${g52At[0].toFixed(1)}px;top:${g52At[1].toFixed(1)}px` },
      h('span', { class: 'wcs-cross', style: `color:var(--orange);${wcsTf}` }),
      h('span', { class: 'wcs-lbl', style: 'color:var(--orange)' }, 'G52')),
    headAt && h('div', { class: 'head-pin ' + headCls,
                         style: `left:${headAt[0].toFixed(1)}px;top:${headAt[1].toFixed(1)}px` },
      mode === '2d' && h('span', { class: 'head-ret' }),
      h('span', { class: 'head-tag' }, `Z ${wRaw[2].toFixed(inch ? 2 : 1)}${tool.n >= 0 ? ' T' + tool.n : ''}`)),
    pickAt && h('div', { class: 'pick-pin',
                         style: `left:${pickAt[0].toFixed(1)}px;top:${pickAt[1].toFixed(1)}px` },
      h('span', { class: 'pick-cross' })),

    h('div', { class: 'zgauge', title: 'Click Z bar to set Z0 or move Z' },
      h('span', { class: 'z-cap' }, 'Z0'),
      h('div', { class: 'z-track' + (!busy && known ? ' click' : ''), onPointerDown: onZClick },
        stockTopZ != null && h('div', { class: 'z-stock', style: `top:${zPct(stockTopZ)}%;bottom:${100 - zPct(bz)}%` }),
        h('div', { class: 'z-bed', style: `top:${zPct(bz)}%` }),
        known && h('div', { class: 'z-w0', style: `top:${zPct(offset[2])}%` }),
        pickZ != null && h('div', { class: 'z-pick', style: `top:${zPct(pickZ)}%` }),
        known && h('div', { class: 'z-nose', style: `top:${zPct(m[2])}%` }),
        tip && tool.len > 0 && h('div', { class: 'z-tip ' + headCls, style: `top:${zPct(tip[2])}%` })),
      h('span', { class: 'z-cap' }, 'Bed')),

    simOn && simState && h('div', { class: 'sim-bar' },
      h('button', {
        onClick: () => {
          if (!simPlay && simState.seg >= simState.total && simRef.current) {
            setSimState(simRef.current.advanceTo(0));
          }
          setSimPlay(p => !p);
        },
      }, simPlay ? 'Pause' : 'Play'),
      h('input', {
        type: 'range', min: 0, max: Math.max(0.01, simState.totalSec), step: 'any', value: simState.time,
        onInput: e => {
          setSimPlay(false);
          const sc = scrubRef.current;
          sc.tgt = +e.target.value;
          if (!sc.raf) {
            sc.raf = requestAnimationFrame(() => {
              sc.raf = 0;
              if (simRef.current) setSimState(simRef.current.advanceTime(sc.tgt));
            });
          }
        },
      }),
      h('select', {
        title: 'Playback speed',
        value: simSpeed,
        onChange: e => setSimSpeed(+e.target.value),
      }, [0.5, 1, 2, 5, 10, 25, 50, 100].map(v => h('option', { key: v, value: v }, `${v}×`))),
      h('output', {
        class: 'dim',
        title: [simState.line && `Line ${simState.line}`, simState.tool > 0 && `T${simState.tool}`].filter(Boolean).join(', '),
      }, simState.totalSec > 0
        ? `${fmtDur(simState.time)} / ${fmtDur(simState.totalSec)}`
        : `${Math.round((simState.seg / Math.max(1, simState.total)) * 100)}%`)),

    !r && h('p', { class: 'dim nogl' }, 'WebGL unavailable.'));
}
