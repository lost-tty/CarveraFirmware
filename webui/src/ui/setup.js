// What holds the work and what the tools are, as the view draws them: the mount at the bed's
// left end (none, an anchor, or the rotary module) and the anchors' kind; the block, its
// corner against the fitted anchor or where it was set, its size and how far above the bed;
// the round stock in the chuck; the tools' bits and lengths; and the tip's track. The block's
// and the round stock's sizes are edited and then applied, so a half-typed number does not
// move them.
import { h } from 'preact';
import { useEffect, useState } from 'preact/hooks';
import { AL_DEFAULT, S, update, useStore } from '../store.js';
import { send } from '../api.js';
import { parseStatus, nums } from '../parse.js';
import { runOf, active } from '../run.js';
import { MOUNTS, setup, setSetup, rack, anchorCorner, saveTools, heldTool } from '../setup.js';
import { chuck, MOUNT_LABELS, ATC_SLOTS, ANCHOR_TALL_MM } from '../scene/model.js';
import { rotXY } from '../scene/math.js';
import { TOOL_TYPES, toolShape, toolLabel, toolProfile, nextToolId, normalizeTools } from '../tools.js';
import { programLines } from '../programs.js';
import { toolpath } from '../toolpath.js';
import { ask, Modal } from './dialog.js';
import { openConfig } from './config.js';
import { NumInput } from './num.js';
import { LevelGrid, refreshLevel } from './levelgrid.js';

function Num({ value, onChange, step = 0.1, disabled }) {
  return h(NumInput, { step, value, disabled, onChange });
}

function wcsOriginMm(s) {
  const st = parseStatus(s.status || '');
  const mRaw = nums(st.fields.MPos), wRaw = nums(st.fields.WPos);
  if (mRaw.length < 3 || wRaw.length < 3) return null;
  const sc = /\bG20\b/.test(s.modal || '') ? 25.4 : 1;
  const L = heldTool().len;
  const [rx, ry] = rotXY(wRaw[0], wRaw[1], parseFloat(st.fields.R) || 0);
  return [
    (mRaw[0] - rx) * sc,
    (mRaw[1] - ry) * sc,
    (mRaw[2] - wRaw[2]) * sc - L,
  ];
}

function Block({ hold, s }) {
  const b = hold.block;
  const corner = anchorCorner(hold, rack());
  const offline = s.link !== 'up';
  const set = patch => setSetup({ block: { ...b, ...patch } });
  const xMin = Math.min(b.x0, b.x1), yMin = Math.min(b.y0, b.y1), zMin = Math.min(b.z0, b.z1);
  const w = Math.max(0.1, Math.abs(b.x1 - b.x0));
  const d = Math.max(0.1, Math.abs(b.y1 - b.y0));
  const hgt = Math.max(0.1, Math.abs(b.z1 - b.z0));
  const fx = -xMin / w, fy = -yMin / d, fz = -zMin / hgt;
  const setSize = (nw, nd, nh, nfx = fx, nfy = fy, nfz = fz) => set({
    x0: +(-nfx * nw).toFixed(2), x1: +((1 - nfx) * nw).toFixed(2),
    y0: +(-nfy * nd).toFixed(2), y1: +((1 - nfy) * nd).toFixed(2),
    z0: +(-nfz * nh).toFixed(2), z1: +((1 - nfz) * nh).toFixed(2),
  });
  const atDot = (tx, ty) => Math.abs(xMin + tx * w) < 0.05 && Math.abs(yMin + ty * d) < 0.05;
  const atZ = tz => Math.abs(zMin + tz * hgt) < 0.05;
  const fromJob = () => {
    const tp = toolpath(programLines(s.job.path));
    if (!tp || !isFinite(tp.cutLo[0])) return;
    const z1 = +Math.max(0, tp.cutHi[2]).toFixed(1);
    const z0 = +Math.min(tp.cutLo[2], z1 - 1).toFixed(1);
    set({ x0: +tp.cutLo[0].toFixed(1), x1: +tp.cutHi[0].toFixed(1),
          y0: +tp.cutLo[1].toFixed(1), y1: +tp.cutHi[1].toFixed(1), z0, z1 });
  };
  const zeroAnchorXY = () => {
    if (!corner) return;
    const inch = /\bG20\b/.test(s.modal || '');
    const sc = inch ? 25.4 : 1, dp = inch ? 4 : 3;
    const rot = parseFloat(parseStatus(s.status || '').fields.R) || 0;
    const cmd = `G10 L2 P0 X${((corner[0] - xMin) / sc).toFixed(dp)} Y${((corner[1] - yMin) / sc).toFixed(dp)}` +
      (Math.abs(rot) > 0.001 ? ' R0' : '');
    ask(`Zero WCS XY at ${hold.mount}${Math.abs(rot) > 0.001 ? ' (resets R0)' : ''}?\n${cmd}`,
        () => send(cmd), 'Zero XY');
  };
  return h('section', null,
    h('div', { class: 'sec-hdr' },
      h('h4', null, 'Stock (WCS)'),
      h('div', { class: 'row' },
        s.job.known && h('button', { title: 'From loaded job', onClick: fromJob }, 'From job'),
        corner && h('button', { disabled: offline, title: 'Zero WCS XY at anchor', onClick: zeroAnchorXY }, 'Zero XY'))),
    h('div', { class: 'row', style: 'justify-content:space-between;align-items:center' },
      h('label', null, h('input', { type: 'checkbox', checked: hold.blockOn,
                                    onChange: e => setSetup({ blockOn: e.target.checked }) }),
        'Show stock'),
      h('div', { class: 'row', style: 'align-items:center;gap:6px' },
        h('div', { class: 'origin9', title: 'G54 XY origin on stock' },
          [1, 0.5, 0].map(ty => [0, 0.5, 1].map(tx => h('button', {
            key: `${tx},${ty}`,
            class: atDot(tx, ty) ? 'on' : '',
            title: `${ty === 1 ? 'Back' : ty === 0 ? 'Front' : 'Mid'}-${tx === 0 ? 'Left' : tx === 1 ? 'Right' : 'Center'}`,
            onClick: () => setSize(w, d, hgt, tx, ty, fz),
          })))),
        h('div', { class: 'originz', title: 'G54 Z origin on stock' },
          [[1, 'Top'], [0.5, 'Mid'], [0, 'Bot']].map(([tz, lab]) => h('button', {
            key: lab, class: atZ(tz) ? 'on' : '',
            onClick: () => setSize(w, d, hgt, fx, fy, tz),
          }, lab))))),
    h('div', { class: 'grid' },
      h('span', null, 'Size X, Y, Z'),
      h(Num, { value: +w.toFixed(2), onChange: nw => setSize(Math.max(1, nw), d, hgt) }),
      h(Num, { value: +d.toFixed(2), onChange: nd => setSize(w, Math.max(1, nd), hgt) }),
      h(Num, { value: +hgt.toFixed(2), onChange: nh => setSize(w, d, Math.max(0.5, nh)) }),
      h('span', null, 'Scrap board'),
      h(Num, { value: hold.scrap || 0, onChange: v => setSetup({ scrap: Math.max(0, v) }) }),
      h('span', { class: 'dim' }, 'mm'),
      h('span', { class: 'dim' }, 'below stock')));
}

const JAW_MODES = ['Normal', 'Rev 1', 'Rev 2', 'Rev 3'];

function Round({ hold, s }) {
  const r = hold.round;
  const jawMode = r.jawMode || 0;
  const wcs = wcsOriginMm(s);
  const offline = s.link !== 'up';
  const set = patch => setSetup({ round: { ...r, ...patch } });
  const fromJob = () => {
    const tp = toolpath(programLines(s.job.path));
    if (!tp || !isFinite(tp.cutLo[0])) return;
    const rad = Math.max(Math.abs(tp.cutLo[2]), Math.abs(tp.cutHi[2]), 2);
    set({ x0: +tp.cutLo[0].toFixed(1), x1: +tp.cutHi[0].toFixed(1), dia: +(rad * 2).toFixed(1) });
  };
  const zeroAtChuck = () => {
    const c = chuck(rack(), hold);
    if (!c) return;
    const inch = /\bG20\b/.test(s.modal || '');
    const sc = inch ? 25.4 : 1, dp = inch ? 4 : 3;
    const L = heldTool().len;
    const x0 = Math.min(r.x0, r.x1);
    const cmd = `G10 L2 P0 X${((c.x - x0) / sc).toFixed(dp)} Y${(c.y / sc).toFixed(dp)} Z${((c.z + L) / sc).toFixed(dp)}`;
    ask(`Zero WCS at 4th-axis chuck?\n${cmd}`, () => send(cmd), 'Zero WCS');
  };
  const snapToWcs = () => {
    if (!wcs) return;
    setSetup({ bedZ: +(wcs[2] - 55).toFixed(2) });
  };
  return h('section', null,
    h('div', { class: 'sec-hdr' },
      h('h4', null, 'Rotary stock (WCS)'),
      h('div', { class: 'row' },
        s.job.known && h('button', { title: 'From loaded job', onClick: fromJob }, 'From job'),
        h('button', { disabled: offline, title: 'Zero WCS at chuck', onClick: zeroAtChuck }, 'Zero chuck'))),
    h('div', { class: 'row' },
      JAW_MODES.map((lab, m) => h('label', { key: m },
        h('input', { type: 'radio', checked: jawMode === m,
                     onChange: () => set({ jawMode: m }) }), lab))),
    h('div', { class: 'grid' },
      h('span', null, 'X min, max'),
      h(Num, { value: r.x0, onChange: x0 => set({ x0 }) }),
      h(Num, { value: r.x1, onChange: x1 => set({ x1 }) }),
      h('span', { class: 'dim' }, `${r.len.toFixed(1)} mm`),
      h('span', null, 'Diameter'),
      h(Num, { value: r.dia, onChange: dia => set({ dia: Math.max(1, dia) }) }),
      h('button', { disabled: !wcs, title: 'Match rotary axis Z to WCS', onClick: snapToWcs }, 'Snap Z'),
      h('span')));
}

function AutoLevel({ s, hold }) {
  const al = s.ui.al || AL_DEFAULT;
  const st = parseStatus(s.status || '');
  const alVal = st.fields.O || '';
  const alOn = !!alVal;
  const setAl = (fn, preview) => update(st => {
    const cur = st.ui.al || AL_DEFAULT;
    st.ui.al = typeof fn === 'function' ? fn(cur) : { ...cur, ...fn };
    if (preview !== undefined && !alOn) st.alPreview = preview;
  }, 'ui');
  const fromStock = margin => {
    const b = hold.block;
    const x0 = Math.min(b.x0, b.x1), x1 = Math.max(b.x0, b.x1);
    const y0 = Math.min(b.y0, b.y1), y1 = Math.max(b.y0, b.y1);
    const m = Math.max(0, Number.isFinite(margin) ? margin : 5);
    const w = Math.max(1, x1 - x0 - 2 * m), d = Math.max(1, y1 - y0 - 2 * m);
    const x = x0 + (x1 - x0 - w) / 2, y = y0 + (y1 - y0 - d) / 2;
    setAl(v => ({
      ...v, margin: m,
      x: +x.toFixed(1), y: +y.toFixed(1), w: +w.toFixed(1), d: +d.toFixed(1),
    }), true);
  };
  const grid = s.level;
  const alPaused = !!grid && !alOn;
  const known = nums(st.fields.MPos).length >= 3 && nums(st.fields.WPos).length >= 3;
  const offline = s.link !== 'up';
  useEffect(() => { if (S.link === 'up') refreshLevel(); }, []);
  const busy = offline || active(runOf(s.job)) || !!st.fields.H ||
               /^(Alarm|Hold|Pause|Run|Home|Jog)/.test(st.state);
  const inch = /\bG20\b/.test(s.modal || '');
  const clearGrid = () => {
    update(st => { st.level = null; }, 'level');
    send('M370');
    setTimeout(refreshLevel, 300);
  };
  return h('section', null,
    h('div', { class: 'sec-hdr' },
      h('h4', null, inch ? 'Auto-Level (mm)' : 'Auto-Level',
        h('span', { class: 'al-badge pill' + (alOn ? ' tint green' : alPaused ? ' tint orange' : '') },
          alOn ? `On Δ${alVal}mm`
               : alPaused ? `Paused Δ${grid.delta.toFixed(2)}mm` : 'Off')),
      h('div', { class: 'row' },
        h('button', {
          class: s.alPreview && !alOn ? 'on' : '',
          disabled: !known || alOn,
          title: 'Preview grid',
          onClick: () => update(st => { st.alPreview = !st.alPreview; }),
        }, 'Preview'),
        h('button', {
          title: 'Fill X, Y, W, D from stock inset by margin',
          onClick: () => fromStock(al.margin),
        }, 'From stock'),
        s.job.known && h('button', {
          title: 'Fill X, Y, W, D from loaded job',
          onClick: () => {
            const tp = toolpath(programLines(s.job.path));
            if (!tp || !isFinite(tp.lo[0])) return;
            setAl(v => ({
              ...v,
              x: +tp.lo[0].toFixed(1),
              y: +tp.lo[1].toFixed(1),
              w: +Math.max(1, tp.hi[0] - tp.lo[0]).toFixed(1),
              d: +Math.max(1, tp.hi[1] - tp.lo[1]).toFixed(1),
            }), true);
          },
        }, 'From job'))),
    grid && h('div', { class: 'al-viz' + (alPaused ? ' paused' : '') },
      h('div', { class: 'al-bar' },
        h('label', null,
          h('input', {
            type: 'checkbox', checked: alOn, disabled: busy,
            onChange: e => send(e.target.checked ? 'M373 S1' : 'M373 S0'),
          }), 'Apply compensation'),
        h('button', {
          disabled: busy, title: 'Clear grid (M370)',
          onClick: clearGrid,
        }, 'Clear')),
      h(LevelGrid, { grid })),
    h('div', { class: 'al-grid' },
      [['X', 'x', 1], ['Y', 'y', 1], ['W', 'w', 1], ['D', 'd', 1]].map(([lab, k, step]) =>
        h('label', { class: 'al-f' }, h('span', { class: 'dim' }, lab),
          h(NumInput, { step, value: al[k],
                        onChange: n => setAl(v => ({ ...v, [k]: n }), true) }))),
      h('label', { class: 'al-f' }, h('span', { class: 'dim' }, 'M'),
        h(NumInput, { step: 1, min: 0, value: al.margin ?? 5,
                      onChange: m => fromStock(m) })),
      [['NX', 'nx', 1], ['NY', 'ny', 1], ['H', 'h', 0.5]].map(([lab, k, step]) =>
        h('label', { class: 'al-f' }, h('span', { class: 'dim' }, lab),
          h(NumInput, { step, min: k === 'h' ? 0.5 : 2, max: k === 'h' ? 50 : 15,
                        value: al[k], onChange: n => setAl(v => ({ ...v, [k]: n }), true) }))),
      h('button', {
        class: 'al-go tint green', style: 'grid-column:span 4',
        disabled: busy || !(al.w > 0 && al.d > 0 && al.h > 0 && al.nx >= 2 && al.ny >= 2 && al.nx <= 15 && al.ny <= 15),
        title: 'Probe Z and leveling grid (M495)',
        onClick: () => {
          const cmd = `M495 X${al.x} Y${al.y} O0 F0 A${al.w} B${al.d} I${Math.round(al.nx)} J${Math.round(al.ny)} H${al.h}`;
          ask(`Run auto-level (${Math.round(al.nx)}x${Math.round(al.ny)} over ${al.w}x${al.d} mm)?`,
              () => send(cmd), 'Level');
        },
      }, 'Level')));
}

// Tiny 10x14 cutter silhouette for tool table rows & rack pockets.
function ToolIcon({ type }) {
  const s = toolShape({ type });
  const d = s === 'ball'
    ? 'M2.5 1h5v8.5a2.5 2.5 0 0 1-5 0z'
    : type === 'drill'
      ? 'M3 1h4v9.2L5 13 3 10.2z'
      : type === 'chamfer'
        ? 'M2 1h6v6.5L5 12.5 2 7.5z'
        : s === 'cone'
          ? 'M2.2 1h5.6v5L5 13 2.2 6z'
          : s === 'thread'
            ? 'M3.5 1h3v7.2L8.5 10.2 6.5 12.2h-3L1.5 10.2 3.5 8.2z'
            : type === 'corn_bit'
              ? 'M2.5 1h5v4.5l-.8.9.8.9-.8.9.8.9-.8.9.8.9v1.6h-5v-1.6l.8-.9-.8-.9.8-.9-.8-.9.8-.9-.8-.9z'
              : 'M2.5 1h5v11.5h-5z';
  return h('svg', { class: 't-ico', viewBox: '0 0 10 14', width: 10, height: 14 },
    h('path', { d, fill: 'currentColor' }));
}

const fmtMm = v => (Number.isFinite(v) ? String(+v.toFixed(3)) : '—');

// Precision CAD technical drawing of the selected tool in fixed pixel viewBox (never clips).
function ToolDrawing({ t }) {
  const dia = Math.max(0.1, t.dia || 3.175);
  const r = dia * 0.5;
  const sr = Math.max(0.5, (t.shank || dia) * 0.5);
  const loc = Math.max(0.5, t.loc || Math.max(6, dia * 3));
  const oal = Math.max(t.oal || 38, loc + 6);
  const shape = toolShape(t);
  // Carvera ATC collar: 12 mm shank above collar, 6.5 mm collar height
  const collarTop = 12;
  const collarH = 6.5;
  const hasCollar = oal > collarTop + collarH + 2;
  const stick = hasCollar ? +(oal - collarTop - collarH).toFixed(1) : 0;

  // Build right-half cutting profile in mm (y = 0 at tip, increasing toward shank)
  const cut = toolProfile(t, dia, loc, 14);

  // Fixed pixel canvas so typography, ticks, and margins are always razor-sharp
  const W = 168, H = 296, cx = 84;
  const topY = 16, botY = 280, drawH = botY - topY;
  const sy = drawH / oal;
  const maxR = Math.max(r, sr, hasCollar ? sr + 1.8 : sr);
  const sx = Math.min(sy, 34 / maxR);
  // Ensure micro-cutters (e.g. 0.3 mm PCB drills) stay visually legible (>= 2.2 px half-width)
  const cutSx = r * sx < 2.2 ? 2.2 / r : sx;
  const toY = yMm => botY - yMm * sy;
  const poly = (pts, xScale) => {
    const L = pts.slice().reverse().map(([x, y]) => [cx - x * xScale, toY(y)]);
    const R = pts.map(([x, y]) => [cx + x * xScale, toY(y)]);
    return [...L, ...R].map(([x, y]) => `${x.toFixed(1)},${y.toFixed(1)}`).join(' ');
  };

  const cutEndR = cut[cut.length - 1][0];
  const shY = Math.min(oal, loc + Math.abs(sr - cutEndR));
  const yTop = topY, yTip = botY, yLoc = toY(loc), ySh = toY(shY);
  const cutEndPx = cutEndR * cutSx;
  const srPx = sr * sx;
  const rPx = r * cutSx;
  const collarW = (sr + 1.8) * sx;
  const collarY = topY + collarTop * sy;
  const collarHPx = collarH * sy;
  const shankPoly = [
    [cx - cutEndPx, yLoc], [cx - srPx, ySh], [cx - srPx, yTop],
    [cx + srPx, yTop], [cx + srPx, ySh], [cx + cutEndPx, yLoc],
  ].map(([x, y]) => `${x.toFixed(1)},${y.toFixed(1)}`).join(' ');

  const bodyHalf = Math.max(srPx, rPx, hasCollar ? collarW : 0);
  const locX = Math.max(35, Math.round(cx - bodyHalf - 13));
  const oalX = Math.min(W - 35, Math.round(cx + bodyHalf + 13));
  const locMidY = Math.max(topY + 10, Math.min(botY - 6, (yLoc + yTip) * 0.5));
  const tick = (x, y, dir) => `M${x - 2.5},${y + dir * 3.5} L${x},${y} L${x + 2.5},${y + dir * 3.5}`;

  return h('figure', null,
    h('svg', { viewBox: `0 0 ${W} ${H}`, preserveAspectRatio: 'xMidYMid meet' },
      h('defs', null,
        h('linearGradient', { id: 'td-shk', x1: '0', x2: '1', y1: '0', y2: '0' },
          h('stop', { offset: '0%', 'stop-color': '#3a414f' }),
          h('stop', { offset: '35%', 'stop-color': '#5c6678' }),
          h('stop', { offset: '65%', 'stop-color': '#495262' }),
          h('stop', { offset: '100%', 'stop-color': '#323845' })),
        h('linearGradient', { id: 'td-cut', x1: '0', x2: '1', y1: '0', y2: '0' },
          h('stop', { offset: '0%', 'stop-color': '#8d99ad' }),
          h('stop', { offset: '36%', 'stop-color': '#dde5f2' }),
          h('stop', { offset: '68%', 'stop-color': '#b6c1d3' }),
          h('stop', { offset: '100%', 'stop-color': '#7c879a' })),
        h('linearGradient', { id: 'td-col', x1: '0', x2: '1', y1: '0', y2: '0' },
          h('stop', { offset: '0%', 'stop-color': '#b88322', 'stop-opacity': '.38' }),
          h('stop', { offset: '38%', 'stop-color': '#f5c762', 'stop-opacity': '.48' }),
          h('stop', { offset: '100%', 'stop-color': '#a87419', 'stop-opacity': '.34' }))),
      // Centerline
      h('line', { x1: cx, y1: 6, x2: cx, y2: H - 6, stroke: '#2c3340', 'stroke-width': 1,
                  'stroke-dasharray': '6 3 1.5 3' }),
      // Shank & cutting body
      h('polygon', { points: shankPoly, fill: 'url(#td-shk)', stroke: '#7b869a', 'stroke-width': 0.9, 'stroke-linejoin': 'round' }),
      h('polygon', { points: poly(cut, cutSx), fill: 'url(#td-cut)', stroke: '#e6edf7', 'stroke-width': 0.9, 'stroke-linejoin': 'round' }),
      // Subtle flute cut line on cutting zone
      rPx >= 4 && (yTip - yLoc) >= 16 && h('line', {
        x1: (cx - rPx * 0.42).toFixed(1), y1: (yLoc + 4).toFixed(1),
        x2: (cx + rPx * 0.42).toFixed(1), y2: (yTip - Math.min(8, (yTip - yLoc) * 0.25)).toFixed(1),
        stroke: 'rgba(26, 30, 38, .35)', 'stroke-width': 1,
      }),
      // ATC collar (12 mm from shank end, 6.5 mm tall)
      hasCollar && h('g', null,
        h('rect', {
          x: (cx - collarW).toFixed(1), y: collarY.toFixed(1),
          width: (collarW * 2).toFixed(1), height: collarHPx.toFixed(1),
          rx: 2, fill: 'url(#td-col)', stroke: '#f2bd4d', 'stroke-width': 1.1,
        }),
        h('line', {
          x1: (cx - collarW + 1).toFixed(1), y1: (collarY + collarHPx * 0.5).toFixed(1),
          x2: (cx + collarW - 1).toFixed(1), y2: (collarY + collarHPx * 0.5).toFixed(1),
          stroke: 'rgba(242, 189, 77, .35)', 'stroke-width': 0.8,
        }),
        // Datum line at collar bottom showing stickout reference
        h('line', {
          x1: (cx + collarW + 2).toFixed(1), y1: (collarY + collarHPx).toFixed(1),
          x2: oalX - 4, y2: (collarY + collarHPx).toFixed(1),
          stroke: 'rgba(242, 189, 77, .4)', 'stroke-width': 0.8, 'stroke-dasharray': '2 2',
        })),
      // LOC dimension (left, precision blue)
      h('g', { stroke: '#5c94e6', 'stroke-width': 0.9, fill: 'none' },
        h('line', { x1: (cx - rPx - 2).toFixed(1), y1: yLoc.toFixed(1), x2: locX - 3, y2: yLoc.toFixed(1), 'stroke-opacity': 0.55 }),
        h('line', { x1: (cx - rPx - 2).toFixed(1), y1: yTip.toFixed(1), x2: locX - 3, y2: yTip.toFixed(1), 'stroke-opacity': 0.55 }),
        h('line', { x1: locX, y1: yLoc.toFixed(1), x2: locX, y2: yTip.toFixed(1) }),
        (yTip - yLoc) > 10 && h('path', { d: tick(locX, yLoc, 1) }),
        (yTip - yLoc) > 10 && h('path', { d: tick(locX, yTip, -1) })),
      h('text', { x: locX - 5, y: (locMidY + 3.5).toFixed(1), 'text-anchor': 'end',
                  fill: '#7eb0f5', 'font-size': 10, 'font-family': 'var(--mono)' }, fmtMm(loc)),
      // OAL dimension (right, technical slate)
      h('g', { stroke: '#6c7687', 'stroke-width': 0.9, fill: 'none' },
        h('line', { x1: (cx + srPx + 2).toFixed(1), y1: yTop, x2: oalX + 3, y2: yTop, 'stroke-opacity': 0.55 }),
        h('line', { x1: (cx + rPx + 2).toFixed(1), y1: yTip, x2: oalX + 3, y2: yTip, 'stroke-opacity': 0.55 }),
        h('line', { x1: oalX, y1: yTop, x2: oalX, y2: yTip }),
        h('path', { d: tick(oalX, yTop, 1) }),
        h('path', { d: tick(oalX, yTip, -1) })),
      h('text', { x: oalX + 5, y: ((yTop + yTip) * 0.5 + 3.5).toFixed(1), 'text-anchor': 'start',
                  fill: '#9aa4b5', 'font-size': 10, 'font-family': 'var(--mono)' }, fmtMm(oal))),
    h('figcaption', null,
      h('span', null, `Ø${fmtMm(dia)}${shape === 'cone' && t.angle ? ` · ${t.angle}°` : ''}`),
      stick > 0 && h('span', { class: 'orange', title: 'Stickout below collar' },
        `S ${stick}`)));
}

function ToolLibraryModal({ db, pickSlot = 0, onClose }) {
  const initTool = pickSlot && db.rack[pickSlot] ? db.rack[pickSlot] : (db.library[0] ? db.library[0].id : '');
  const [selId, setSelId] = useState(initTool);
  const [targetSlot, setTargetSlot] = useState(pickSlot);
  const [q, setQ] = useState('');
  const [fType, setFType] = useState('all');
  const [fShank, setFShank] = useState('all');
  const [sort, setSort] = useState({ col: 'dia', dir: 1 });

  const slotOf = id => ATC_SLOTS.find(n => db.rack[n] === id) || 0;
  const setSlot = (slot, id) => {
    const rack = { ...db.rack };
    // Unmount this tool from any other slot first
    if (id) for (const n of ATC_SLOTS) if (rack[n] === id) rack[n] = '';
    if (ATC_SLOTS.includes(slot)) rack[slot] = id;
    saveTools({ ...db, rack });
  };

  const ql = q.trim().toLowerCase();
  const presentTypes = TOOL_TYPES.filter(([k]) => db.library.some(t => t.type === k));
  const presentShanks = [...new Set(db.library.map(t => t.shank).filter(v => v > 0))].sort((a, b) => a - b);
  const shown = db.library
    .filter(t => (fType === 'all' || t.type === fType) &&
      (fShank === 'all' || t.shank === +fShank) &&
      (!ql || `${t.name} ${t.type} ${t.dia} ${t.shank || ''}`.toLowerCase().includes(ql)))
    .slice()
    .sort((a, b) => {
      const k = sort.col;
      const d = k === 'name' ? a.name.localeCompare(b.name)
        : ((a[k] ?? -1) - (b[k] ?? -1)) || (a.dia - b.dia) || a.name.localeCompare(b.name);
      return d * sort.dir;
    });
  const toggleSort = col => setSort(s => (s.col === col ? { col, dir: -s.dir } : { col, dir: 1 }));
  const sel = db.library.find(t => t.id === selId) || shown[0] || db.library[0] || null;
  const selSlot = sel ? slotOf(sel.id) : 0;

  const upd = patch => {
    if (!sel) return;
    saveTools({
      ...db,
      library: db.library.map(t => (t.id === sel.id ? { ...t, ...patch } : t)),
    });
  };
  const addNew = () => {
    const id = nextToolId(db);
    const t = { id, name: 'New End Mill', type: 'end_mill', dia: 3.175, loc: 12, shank: 3.175 };
    saveTools({ ...db, library: [...db.library, t] });
    setQ('');
    setFType('all');
    setSelId(id);
  };
  const del = id => {
    const nextRack = { ...db.rack };
    for (let n = 1; n <= 6; n++) if (nextRack[n] === id) nextRack[n] = '';
    const nextLib = db.library.filter(t => t.id !== id);
    saveTools({ library: nextLib, rack: nextRack });
    if (selId === id) setSelId(nextLib[0] ? nextLib[0].id : '');
  };
  const importJson = () => {
    const inp = document.createElement('input');
    inp.type = 'file';
    inp.accept = '.json,application/json';
    inp.onchange = async () => {
      const f = inp.files && inp.files[0];
      if (!f) return;
      try {
        const next = normalizeTools(JSON.parse(await f.text()));
        saveTools(next);
        setQ('');
        setFType('all');
        setSelId(next.library[0] ? next.library[0].id : '');
      } catch (e) { alert('Invalid tools JSON: ' + (e.message || e)); }
    };
    inp.click();
  };
  const exportJson = () => {
    const a = document.createElement('a');
    a.href = URL.createObjectURL(new Blob([JSON.stringify(db, null, 2)], { type: 'application/json' }));
    a.download = 'tools.json';
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 1000);
  };

  const selShape = toolShape(sel);
  const isCone = sel && (selShape === 'cone' || selShape === 'thread');
  const isThread = sel && selShape === 'thread';
  const stepQty = d => upd({ qty: Math.max(0, Math.min(999, (sel.qty ?? 0) + d)) });
  const specRow = (label, ctrl, unit) => [
    h('dt', null, label),
    h('dd', null, ctrl, unit !== undefined && h('small', null, unit)),
  ];
  const colHdr = (col, label, cls = '') => h('th', { class: cls },
    h('button', {
      class: sort.col === col ? 'on' : '',
      onClick: () => toggleSort(col),
    }, label, sort.col === col && h('i', null, sort.dir > 0 ? '↑' : '↓')));

  return h(Modal, { cls: 'tl', onClose },
      h('header', null,
        h('b', null, 'Tool Table'),
        h('small', null, `${db.library.length} tools · /sd/tools.json`),
        h('button', { class: 'tint orange', onClick: addNew }, '+ New'),
        h('button', { title: 'Import tools.json', onClick: importJson }, 'Import'),
        h('button', { title: 'Export tools.json', onClick: exportJson }, 'Export'),
        h('button', { class: 'pill-x', title: 'Close (Esc)', onClick: onClose }, '×')),
      // Physical 6-pocket Carvera ATC rack strip
      h('nav', null,
        ATC_SLOTS.map(n => {
          const id = db.rack[n];
          const t = id ? db.library.find(x => x.id === id) : null;
          const active = targetSlot === n || (!targetSlot && t && sel && sel.id === t.id);
          return h('button', {
            key: n,
            class: (active ? 'on' : '') + (t ? '' : ' empty'),
            onClick: () => { setTargetSlot(n); if (t) setSelId(t.id); },
            title: t ? `${t.name} (Ø${t.dia}mm) — click to assign T${n}` : `Click to pick a tool for T${n}`,
          },
            h('div', null,
              h('em', null, `T${n}`),
              h('span', null, t ? [h(ToolIcon, { type: t.type }), `Ø${fmtMm(t.dia)}`] : 'Empty')),
            h('p', null, t ? t.name : '—'));
        })),
      h('main', null,
        // Left: filterable, sortable machinist tool table
        h('section', null,
          h('form', { onSubmit: e => e.preventDefault() },
            h('select', { value: fType, onChange: e => setFType(e.target.value) },
              h('option', { value: 'all' }, `All types (${db.library.length})`),
              presentTypes.map(([k, lab]) => h('option', { key: k, value: k },
                `${lab} (${db.library.filter(t => t.type === k).length})`))),
            presentShanks.length > 1 && h('select', { value: fShank, onChange: e => setFShank(e.target.value) },
              h('option', { value: 'all' }, 'All shanks'),
              presentShanks.map(s => h('option', { key: s, value: s }, `Ø${fmtMm(s)} shank`))),
            h('input', { type: 'search', placeholder: 'Filter by name, type, Ø, shank…',
                         value: q, onInput: e => setQ(e.target.value) })),
          h('div', null,
            h('table', null,
              h('thead', null, h('tr', null,
                h('th', null),
                colHdr('dia', 'Ø', 'r'),
                colHdr('shank', 'Shank', 'r'),
                colHdr('loc', 'LOC', 'r'),
                colHdr('name', 'Tool'),
                h('th', { class: 'c' }, 'ATC'),
                colHdr('qty', 'Qty', 'r'))),
              h('tbody', null,
                (fType === 'all' ? TOOL_TYPES : TOOL_TYPES.filter(([k]) => k === fType)).map(([tk, tlab]) => {
                  const items = shown.filter(t => t.type === tk);
                  if (!items.length) return null;
                  return [
                    fType === 'all' && h('tr', { key: 'g-' + tk, class: 'grp' },
                      h('td', { colSpan: 7 },
                        h('div', null, h(ToolIcon, { type: tk }), tlab, h('small', null, items.length)))),
                    ...items.map(t => {
                      const slot = slotOf(t.id);
                      return h('tr', {
                        key: t.id,
                        class: (sel && sel.id === t.id ? 'on' : '') + (t.qty === 0 ? ' out' : ''),
                        onClick: () => setSelId(t.id),
                        onDblClick: () => { if (targetSlot) { setSlot(targetSlot, t.id); onClose(); } },
                      },
                        h('td', null, h(ToolIcon, { type: t.type })),
                        h('td', { class: 'r' }, fmtMm(t.dia)),
                        h('td', { class: 'r dim' }, t.shank ? fmtMm(t.shank) : '—'),
                        h('td', { class: 'r dim' }, t.loc ? fmtMm(t.loc) : '—'),
                        h('td', null, h('b', null, t.name)),
                        h('td', { class: 'c' }, slot > 0 ? h('em', null, `T${slot}`) : ''),
                        h('td', { class: 'r ' + (t.qty === 0 ? 'red' : 'dim') },
                          t.qty != null ? t.qty : '—'));
                    }),
                  ];
                }))),
            !shown.length && h('p', { class: 'dim' },
              db.library.length ? 'No matching tools' : 'No tools yet — click + New or Import'))),
        // Right: blueprint drawing + precision datasheet inspector
        sel ? h('aside', null,
          h('header', null,
            h('input', { type: 'text', value: sel.name,
                         onChange: e => upd({ name: e.target.value.trim() || sel.name }) }),
            h('button', { class: 'tint red', title: 'Delete this tool', onClick: () => del(sel.id) }, 'Delete')),
          h('nav', null,
            h('h5', null, 'ATC Pocket'),
            h('div', null,
              [0, 1, 2, 3, 4, 5, 6].map(n => h('button', {
                key: n,
                class: selSlot === n ? 'on' : '',
                title: n ? `Mount in pocket T${n}` : 'Unmount from rack',
                onClick: () => setSlot(n, sel.id),
              }, n ? `T${n}` : '—')))),
          h('article', null,
            h(ToolDrawing, { t: sel }),
            h('div', null,
              h('h5', null, 'Geometry'),
              h('dl', null,
                specRow('Type', h('select', { value: sel.type,
                  onChange: e => upd({ type: e.target.value }) },
                  TOOL_TYPES.map(([v, lab]) => h('option', { key: v, value: v }, lab)))),
                specRow('Ø Cut', h(Num, { value: sel.dia, step: 0.1,
                  onChange: dia => upd({ dia: Math.max(0.1, dia) }) }), 'mm'),
                specRow('Ø Shank', h(Num, { value: sel.shank || 3.175, step: 0.1,
                  onChange: shank => upd({ shank: Math.max(1, shank) }) }), 'mm'),
                specRow('LOC', h(Num, { value: sel.loc || 12, step: 0.5,
                  onChange: loc => upd({ loc: Math.max(0.5, loc) }) }), 'mm'),
                specRow('Flutes', h(Num, { value: sel.flutes || 0, step: 1,
                  onChange: v => upd({ flutes: v > 0 ? Math.round(v) : undefined }) }), ''),
                specRow('OAL', h(Num, { value: sel.oal || 0, step: 1,
                  onChange: v => upd({ oal: v > 0 ? v : undefined }) }), 'mm'),
                isCone && specRow('Angle', h(Num, { value: sel.angle || (isThread ? 60 : 90), step: 1,
                  onChange: angle => upd({ angle: Math.max(5, Math.min(175, angle)) }) }), '°'),
                isCone && specRow('Tip flat', h(Num, { value: sel.tip || 0, step: 0.05,
                  onChange: tip => upd({ tip: Math.max(0, tip) }) }), 'mm'),
                isThread && specRow('Ø Neck', h(Num, { value: sel.neck || +(sel.dia * 0.7).toFixed(2), step: 0.1,
                  onChange: neck => upd({ neck: Math.max(0.2, neck) }) }), 'mm')))),
          h('footer', null,
            h('h5', null, 'In stock'),
            h('div', null,
              h('button', { onClick: () => stepQty(-1), disabled: !(sel.qty > 0) }, '−'),
              h('span', { class: sel.qty === 0 ? 'red' : '' },
                sel.qty != null ? sel.qty : '—'),
              h('button', { onClick: () => stepQty(1) }, '+')),
            targetSlot > 0
              ? h('button', {
                  class: 'tint orange end',
                  onClick: () => { setSlot(targetSlot, sel.id); onClose(); },
                }, selSlot === targetSlot ? `Mounted in T${targetSlot}` : `Mount in T${targetSlot}`)
              : h('button', { class: 'end', onClick: onClose }, 'Close')))
          : h('aside', null,
              h('p', { class: 'dim' },
                'Select a tool, click + New, or Import a tools.json file.'))));
}

function ToolRack({ db }) {
  const [pickSlot, setPickSlot] = useState(null); // null = closed, 0 = browse, 1..6 = pick for Tn
  const clearSlot = (e, n) => {
    e.stopPropagation();
    saveTools({ ...db, rack: { ...db.rack, [n]: '' } });
  };
  return h('section', null,
    h('div', { class: 'sec-hdr' },
      h('h4', null, 'Tools (ATC Rack)'),
      h('button', { title: 'Open tool table (/sd/tools.json)',
                    onClick: () => setPickSlot(0) },
        `Library (${db.library.length})`)),
    h('ol', { class: 'rack' },
      ATC_SLOTS.map(n => {
        const id = db.rack[n];
        const t = id ? db.library.find(x => x.id === id) : null;
        return h('li', {
          key: n,
          class: t ? '' : 'empty',
          title: t ? `${toolLabel(t)} — click to change T${n}` : `Click to assign a tool to T${n}`,
          onClick: () => setPickSlot(n),
        },
          h('em', null, `T${n}`),
          t ? h(ToolIcon, { type: t.type }) : h('span'),
          t ? h('small', null, `Ø${fmtMm(t.dia)}`) : h('span'),
          h('b', null, t ? t.name : 'Empty'),
          t && h('button', { class: 'pill-x', title: `Clear T${n}`,
                             onClick: e => clearSlot(e, n) }, '×'));
      })),
    pickSlot !== null && h(ToolLibraryModal, { db, pickSlot, onClose: () => setPickSlot(null) }));
}

export function Setup() {
  const s = useStore();
  const hold = setup();
  const anchor = hold.mount === 'anchor1' ? 0 : hold.mount === 'anchor2' ? 1 : -1;
  return h('div', { class: 'setup' },
    h('section', null,
      h('h4', null, 'Workholding'),
      h('div', { class: 'row' }, MOUNTS.map(m => h('label', null,
        h('input', { type: 'radio', checked: hold.mount === m,
                     onChange: () => setSetup({ mount: m }) }), MOUNT_LABELS[m]))),
      anchor >= 0 && h('label', null, h('input', {
        type: 'checkbox', checked: hold.tall[anchor],
        onChange: e => {
          const tall = hold.tall.slice();
          tall[anchor] = e.target.checked;
          setSetup({ tall });
        } }), `${ANCHOR_TALL_MM} mm tall`)),
    hold.mount === 'rotary' ? h(Round, { hold, s }) : h(Block, { hold, s }),
    h(ToolRack, { db: s.tools }),
    hold.mount !== 'rotary' && h(AutoLevel, { s, hold }),
    h('section', null,
      h('div', { class: 'sec-hdr' },
        h('h4', null, 'Machine'),
        h('button', { onClick: openConfig }, 'Config…'))));
}
