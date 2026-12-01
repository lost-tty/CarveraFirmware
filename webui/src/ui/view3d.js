// Unified 2D/3D orthographic machine view: bed, workholding, stock, ATC rack, live
// spindle, loaded toolpath (cuts blue, rapids grey, done green, selected magenta, active
// gold), Z depth gauge, WCS origin marker, and click-to-go / zero / probe menu.
import { h } from 'preact';
import { useEffect, useLayoutEffect, useMemo, useRef, useState } from 'preact/hooks';
import { update, useStore } from '../store.js';
import { parseStatus, nums, activeWcs } from '../parse.js';
import { send } from '../api.js';
import { runOf, active } from '../run.js';
import { toolpath } from '../toolpath.js';
import { programLines } from '../programs.js';
import { machineModel, chuck, BED_Z, PLATE } from '../scene/model.js';
import { setup, rack, blockPlaced, heldTool, angleA } from '../setup.js';
import { renderer, solids, wireframe } from '../scene/gl.js';
import { matrices, ray, screen } from '../scene/math.js';
import { openMenu } from './menu.js';

const ISO = { yaw: -35, pitch: 35 };
const CUT = [0.25, 0.72, 1.0, 1.0], RAPID = [0.75, 0.78, 0.85, 0.30];
const DONE = [0.22, 0.92, 0.52, 1.0], SEL = [1.0, 0.35, 0.85, 1.0];
const LINE_NOW = [1.0, 0.90, 0.20, 1.0];

// the head: spindle body over the nose and collet below it, built about the nose
const HEAD = [
  { kind: 'cyl', at: [0, 0, 18], r: 32, h: 120, colour: 'head' },
  { kind: 'cyl', at: [0, 0, 0], r: 12, h: 18, colour: 'metal' },
];

function defaultCamera() {
  const r = rack();
  return { target: [r.anchor1_x + 170, r.anchor1_y + 110, -150], ...ISO, scale: 0.6 };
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

// Toolpath split into Z-ordered layers: rapids < cuts < done < selected < active.
function pathLines(tp, now, doneLine, selLine) {
  const rapids = [], cuts = [], done = [], sel = [], here = [];
  const p = tp.points;
  const push = (dst, k, c) =>
    dst.push(p[k], p[k + 1], p[k + 2], c[0], c[1], c[2], c[3],
             p[k + 3], p[k + 4], p[k + 5], c[0], c[1], c[2], c[3]);
  for (let i = 0; i < tp.cuts.length; i++) {
    const k = i * 6, ln = tp.lines[i];
    if (!tp.cuts[i]) push(rapids, k, RAPID);
    else if (ln < doneLine) push(done, k, DONE);
    else push(cuts, k, CUT);
    if (selLine && ln === selLine) push(sel, k, SEL);
    if (ln === now) push(here, k, LINE_NOW);
  }
  return [new Float32Array(rapids), new Float32Array(cuts), new Float32Array(done),
          new Float32Array(sel), new Float32Array(here)];
}

export function View3d() {
  const s = useStore();
  const mode = s.ui.view || '2d';
  const setMode = v => update(st => { st.ui.view = v; }, 'ui');
  const canvas = useRef(null), wrap = useRef(null), gl = useRef(null), bufs = useRef({});
  const drag = useRef(null);
  const [size, setSize] = useState({ w: 400, h: 300 });
  const cam = s.ui.cam || defaultCamera();
  const setCam = c => update(st => { st.ui.cam = c; }, 'ui');
  const viewCam = mode === '2d' ? { ...cam, yaw: 0, pitch: 89.9 } : cam;

  const hold = setup(), at = rack();
  const block = blockPlaced(hold, at);
  const placed = { ...hold, block };
  const key = JSON.stringify([placed, at]);
  const parts = useMemo(() => machineModel(at, placed), [key]);
  const tool = heldTool(), a = angleA();
  const tp = toolpath(s.job.known ? programLines(s.job.path) : null);
  const st = parseStatus(s.status || '');
  const m = nums(st.fields.MPos), w = nums(st.fields.WPos);
  const known = m.length >= 3 && w.length >= 3;
  const busy = s.link !== 'up' || active(runOf(s.job)) || /^(Run|Home)/.test(st.state);
  const wcs = activeWcs(s.modal);
  const L = tool.len;
  const nose = known ? [m[0], m[1], m[2]] : null;
  const tip = known ? [m[0], m[1], m[2] - L] : null;
  const offset = known ? [m[0] - w[0], m[1] - w[1], m[2] - w[2] - L] : [0, 0, 0];

  useEffect(() => {
    gl.current = renderer(canvas.current);
    const ro = new ResizeObserver(() => setSize({ w: wrap.current.clientWidth,
                                                   h: wrap.current.clientHeight }));
    ro.observe(wrap.current);
    return () => ro.disconnect();
  }, []);

  const r = gl.current, b = bufs.current;
  if (r && !b.scene) {
    const empty = new Float32Array(0);
    b.scene = r.buffer(solids(parts), true);
    b.wire = r.buffer(wireframe(parts), false);
    b.sceneKey = key;
    b.tool = r.buffer(empty, true);
    b.turning = r.buffer(empty, true);
    b.mark = r.buffer(empty, false);
    b.head = r.buffer(solids(HEAD), true);
    b.rapids = r.buffer(empty, false);
    b.cuts = r.buffer(empty, false);
    b.done = r.buffer(empty, false);
    b.sel = r.buffer(empty, false);
    b.here = r.buffer(empty, false);
  }
  if (r && b.sceneKey !== key) {
    r.set(b.scene, solids(parts));
    r.set(b.wire, wireframe(parts));
    b.sceneKey = key;
  }
  const toolKey = `${tool.len} ${tool.dia}`;
  if (r && b.toolKey !== toolKey) {
    r.set(b.tool, tool.len > 0 ? solids([{ kind: 'cyl', at: [0, 0, -tool.len],
                                           r: Math.max(0.5, tool.dia / 2), h: tool.len,
                                           colour: 'tool' }]) : new Float32Array(0));
    b.toolKey = toolKey;
  }
  const turnKey = hold.mount === 'rotary' ? `${a} ${key}` : '';
  if (r && b.turnKey !== turnKey) {
    const jaws = [], mark = [];
    if (hold.mount === 'rotary') {
      const c = chuck(at), sr = hold.round.dia / 2;
      for (let k = 0; k < 3; k++) {
        const ang = (90 + a + k * 120) * Math.PI / 180;
        jaws.push({ kind: 'xcyl', at: [c.x - 4, c.y + (sr + 5) * Math.cos(ang),
                                       c.z + (sr + 5) * Math.sin(ang)], r: 5, h: 14,
                    colour: 'anchor' });
      }
      const ang = (90 + a) * Math.PI / 180;
      const y = c.y + sr * 1.01 * Math.cos(ang), z = c.z + sr * 1.01 * Math.sin(ang);
      mark.push(c.x, y, z, 0.9, 0.43, 0.36, 1, c.x + hold.round.len, y, z, 0.9, 0.43, 0.36, 1);
    }
    r.set(b.turning, solids(jaws));
    r.set(b.mark, new Float32Array(mark));
    b.turnKey = turnKey;
  }
  const doneLine = s.job.known && s.done && s.done.key === `${s.job.path} ${s.job.size}`
    ? s.done.line : 0;
  const pathKey = useRef(null);
  if (r && (pathKey.current !== tp || b.line !== s.job.line || b.doneLine !== doneLine ||
            b.selLine !== s.selLine)) {
    const empty = new Float32Array(0);
    const [rapids, cuts, done, sel, here] = tp
      ? pathLines(tp, s.job.line, doneLine, s.selLine)
      : [empty, empty, empty, empty, empty];
    if (pathKey.current !== tp) r.set(b.rapids, rapids);
    r.set(b.cuts, cuts);
    r.set(b.done, done);
    r.set(b.sel, sel);
    r.set(b.here, here);
    pathKey.current = tp;
    b.line = s.job.line;
    b.doneLine = doneLine;
    b.selLine = s.selLine;
  }

  const mx = matrices(viewCam, size.w, size.h);

  useLayoutEffect(() => {
    if (!r) return;
    const dpr = devicePixelRatio || 1, cv = canvas.current;
    const pw = Math.round(size.w * dpr), ph = Math.round(size.h * dpr);
    if (cv.width !== pw || cv.height !== ph) {
      cv.width = pw;
      cv.height = ph;
    }
    const pathDepth = mode === '3d';
    const draws = [
      ...(mode === '3d' ? [{ b: b.scene }, { b: b.turning }, { b: b.mark }]
                        : [{ b: b.wire, depth: false }]),
      { b: b.rapids, off: offset, depth: pathDepth },
      { b: b.cuts, off: offset, depth: pathDepth },
      { b: b.done, off: offset, depth: pathDepth },
      { b: b.sel, off: offset, depth: false },
      { b: b.here, off: offset, depth: false },
    ];
    if (nose && mode === '3d') draws.push({ b: b.head, off: nose }, { b: b.tool, off: nose });
    r.frame(mx.mvp, cv.width, cv.height, draws);
  });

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
    if (!d) return;
    const p = local(e), dx = p[0] - d.p[0], dy = p[1] - d.p[1];
    if (Math.abs(dx) + Math.abs(dy) > 3) d.moved = true;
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
    const here = `X${hit[0].toFixed(3)} Y${hit[1].toFixed(3)}`;
    const wx = hit[0] - offset[0], wy = hit[1] - offset[1];
    const probe = `o<z_probe> call [${wx.toFixed(3)}] [${wy.toFixed(3)}]`;
    openMenu(e, [
      ['Go here', true, () => { send('G53 G0 Z#<_clearance_z>'); send('G53 G0 ' + here); }],
      ['Set XY0 here', true, () => send('G10 L2 P0 ' + here)],
      ['Fetch T0 & Probe Z', known, () => { send('M6 T0'); send(probe); }],
      ['Probe Z here', known, () => send(probe)],
    ]);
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
    at.anchor1_x + PLATE.x - 10, at.anchor1_y + PLATE.y - 10, BED_Z,
    at.anchor1_x + PLATE.x + PLATE.w + 45, at.anchor1_y + PLATE.y + PLATE.d + 10, BED_Z, 1.08,
  );
  const fitSmart = () => {
    if (tp && isFinite(tp.lo[0])) {
      const lo = tp.lo.map((v, k) => v + offset[k]), hi = tp.hi.map((v, k) => v + offset[k]);
      return fitBox(lo[0], lo[1], lo[2], hi[0], hi[1], hi[2], 1.35);
    }
    if (hold.mount === 'rotary') {
      const c = chuck(at), sr = hold.round.dia / 2;
      return fitBox(c.x - 42, c.y - sr - 20, c.z - sr, c.x + hold.round.len + 20, c.y + sr + 20, c.z + sr);
    }
    if (hold.blockOn)
      return fitBox(block.x, block.y, BED_Z + block.z,
                    block.x + block.w, block.y + block.d, BED_Z + block.z + block.h);
    return fitBed();
  };

  // Job bounds & out-of-bed check (only when machine position is known)
  const hasBounds = tp && isFinite(tp.lo[0]);
  const bx0 = hasBounds ? tp.lo[0] + offset[0] : 0, bx1 = hasBounds ? tp.hi[0] + offset[0] : 0;
  const by0 = hasBounds ? tp.lo[1] + offset[1] : 0, by1 = hasBounds ? tp.hi[1] + offset[1] : 0;
  const px0 = at.anchor1_x + PLATE.x, py0 = at.anchor1_y + PLATE.y;
  const outOfBed = known && hasBounds && (bx0 < px0 || bx1 > px0 + PLATE.w ||
                                          by0 < py0 || by1 > py0 + PLATE.d);

  const wcsAt = known ? screen(mx, [offset[0], offset[1], BED_Z], size.w, size.h) : null;
  const headAt = tip ? screen(mx, tip, size.w, size.h) : null;
  const headCls = /^(Run|Home)/.test(st.state) ? 'run'
                : /^Alarm/.test(st.state) ? 'alarm'
                : /^(Hold|Pause)/.test(st.state) ? 'hold' : 'idle';

  // Z depth gauge (machine Z from 5 down to BED_Z - 5)
  const zMin = BED_Z - 5, zMax = 5;
  const zPct = z => Math.max(0, Math.min(100, ((zMax - z) / (zMax - zMin)) * 100));
  const stockTopZ = hold.mount !== 'rotary' && hold.blockOn ? BED_Z + block.z + block.h : null;

  return h('div', { class: 'view3d', ref: wrap },
    h('canvas', { ref: canvas, style: `width:${size.w}px;height:${size.h}px`,
                  onPointerDown: down, onPointerMove: move, onPointerUp: up, onWheel: wheel,
                  onContextMenu: e => e.preventDefault() }),

    h('div', { class: 'view-bar' },
      h('div', { class: 'view-seg' },
        h('button', { class: mode === '2d' ? 'on' : '', onClick: () => setMode('2d') }, '2D'),
        h('button', { class: mode === '3d' ? 'on' : '', onClick: () => setMode('3d') }, '3D')),
      mode === '3d' && h('button', { onClick: () => setCam({ ...cam, ...ISO }) }, 'Iso'),
      h('button', { onClick: fitSmart, title: 'Fit job or stock' }, 'Fit'),
      h('button', { onClick: fitBed, title: 'Fit machine bed' }, 'Bed'),
      hasBounds && h('span', { class: 'bounds-pill' + (outOfBed ? ' warn' : '') },
        `${(bx1 - bx0).toFixed(1)}×${(by1 - by0).toFixed(1)} mm` + (outOfBed ? ' Out of bed' : ''))),

    wcsAt && h('div', { class: 'wcs-pin', style: `left:${wcsAt[0].toFixed(1)}px;top:${wcsAt[1].toFixed(1)}px` },
      h('span', { class: 'wcs-cross' }),
      h('span', { class: 'wcs-lbl' }, wcs || 'W0')),
    headAt && h('div', { class: 'head-pin ' + headCls,
                         style: `left:${headAt[0].toFixed(1)}px;top:${headAt[1].toFixed(1)}px` },
      mode === '2d' && h('span', { class: 'head-ret' }),
      h('span', { class: 'head-tag' }, `Z ${w[2].toFixed(1)}${tool.n >= 0 ? ' T' + tool.n : ''}`)),

    h('div', { class: 'zgauge', title: 'Spindle Z height (machine coords; teal = work Z0)' },
      h('span', { class: 'z-cap' }, 'Z0'),
      h('div', { class: 'z-track' },
        stockTopZ != null && h('div', { class: 'z-stock', style: `top:${zPct(stockTopZ)}%;bottom:${100 - zPct(BED_Z)}%` }),
        h('div', { class: 'z-bed', style: `top:${zPct(BED_Z)}%` }),
        known && h('div', { class: 'z-w0', style: `top:${zPct(offset[2])}%` }),
        known && h('div', { class: 'z-nose', style: `top:${zPct(m[2])}%` }),
        tip && tool.len > 0 && h('div', { class: 'z-tip ' + headCls, style: `top:${zPct(tip[2])}%` })),
      h('span', { class: 'z-cap' }, 'Bed')),

    !r && h('p', { class: 'dim nogl' }, 'WebGL unavailable.'));
}
