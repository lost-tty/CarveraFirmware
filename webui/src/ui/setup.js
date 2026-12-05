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
import { chuck, bedZ } from '../scene/model.js';
import { TOOL_TYPES, toolShape, toolLabel, nextToolId, normalizeTools } from '../tools.js';
import { programLines } from '../programs.js';
import { toolpath } from '../toolpath.js';
import { ask } from './dialog.js';
import { NumInput } from './num.js';
import { LevelGrid, refreshLevel } from './levelgrid.js';

const LABEL = { none: 'None', anchor1: 'Anchor 1', anchor2: 'Anchor 2', rotary: '4th axis' };

function Num({ value, onChange, step = 0.1, disabled }) {
  return h(NumInput, { step, value, disabled, onChange });
}

function wcsOriginMm(s) {
  const st = parseStatus(s.status || '');
  const mRaw = nums(st.fields.MPos), wRaw = nums(st.fields.WPos);
  if (mRaw.length < 3 || wRaw.length < 3) return null;
  const sc = /\bG20\b/.test(s.modal || '') ? 25.4 : 1;
  const L = heldTool().len;
  return [
    (mRaw[0] - wRaw[0]) * sc,
    (mRaw[1] - wRaw[1]) * sc,
    (mRaw[2] - wRaw[2]) * sc - L,
  ];
}

function Block({ hold, s }) {
  const b = hold.block;
  const corner = anchorCorner(hold, rack());
  const offline = s.link !== 'up';
  const set = patch => setSetup({ block: { ...b, ...patch } });
  const w = Math.abs(b.x1 - b.x0), d = Math.abs(b.y1 - b.y0), hgt = Math.abs(b.z1 - b.z0);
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
    const x0 = Math.min(b.x0, b.x1), y0 = Math.min(b.y0, b.y1);
    const cmd = `G10 L2 P0 X${((corner[0] - x0) / sc).toFixed(dp)} Y${((corner[1] - y0) / sc).toFixed(dp)}`;
    ask(`Zero active WCS XY so stock min corner sits at ${hold.mount}?\n${cmd}`, () => send(cmd), 'Zero XY');
  };
  return h('section', null,
    h('div', { class: 'sec-hdr' },
      h('h4', null, 'Stock (WCS)'),
      h('div', { class: 'row' },
        s.job.known && h('button', { title: 'Set stock WCS bounds from loaded job toolpath',
                                     onClick: fromJob }, 'From job'),
        corner && h('button', { disabled: offline,
                                title: 'Zero active WCS XY so stock min corner rests against anchor (Z untouched)',
                                onClick: zeroAnchorXY }, 'Zero XY'))),
    h('label', null, h('input', { type: 'checkbox', checked: hold.blockOn,
                                  onChange: e => setSetup({ blockOn: e.target.checked }) }),
      'Show stock'),
    h('div', { class: 'grid' },
      h('span', null, 'X min, max'),
      h(Num, { value: b.x0, onChange: x0 => set({ x0 }) }),
      h(Num, { value: b.x1, onChange: x1 => set({ x1 }) }),
      h('span', { class: 'dim' }, `${w.toFixed(1)} mm`),
      h('span', null, 'Y min, max'),
      h(Num, { value: b.y0, onChange: y0 => set({ y0 }) }),
      h(Num, { value: b.y1, onChange: y1 => set({ y1 }) }),
      h('span', { class: 'dim' }, `${d.toFixed(1)} mm`),
      h('span', null, 'Z min, max'),
      h(Num, { value: b.z0, onChange: z0 => set({ z0 }) }),
      h(Num, { value: b.z1, onChange: z1 => set({ z1 }) }),
      h('span', { class: 'dim' }, `${hgt.toFixed(1)} mm`)));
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
    ask(`Zero active WCS to 4th-axis chuck (X min at chuck face, YZ on axis)?\n${cmd}`, () => send(cmd), 'Zero WCS');
  };
  const snapToWcs = () => {
    if (!wcs) return;
    setSetup({ bedZ: +(wcs[2] - 55).toFixed(2) });
  };
  return h('section', null,
    h('div', { class: 'sec-hdr' },
      h('h4', null, 'Rotary stock (WCS)'),
      h('div', { class: 'row' },
        s.job.known && h('button', { title: 'Set X bounds and diameter from loaded job toolpath',
                                     onClick: fromJob }, 'From job'),
        h('button', { disabled: offline,
                      title: 'Zero active WCS to calibrated 4th-axis chuck & rotary axis',
                      onClick: zeroAtChuck }, 'Zero chuck'))),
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
      h('button', { disabled: !wcs, title: 'Snap virtual bedZ so rotary axis Z matches current WCS (machine unchanged)',
                    onClick: snapToWcs }, 'Snap Z'),
      h('span')));
}

function AutoLevel({ s }) {
  const al = s.ui.al || AL_DEFAULT;
  const st = parseStatus(s.status || '');
  const alVal = st.fields.O || '';
  const alOn = !!alVal;
  const setAl = (fn, preview) => update(st => {
    const cur = st.ui.al || AL_DEFAULT;
    st.ui.al = typeof fn === 'function' ? fn(cur) : { ...cur, ...fn };
    if (preview !== undefined && !alOn) st.alPreview = preview;
  }, 'ui');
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
        h('span', { class: 'al-badge' + (alOn ? ' on' : alPaused ? ' warn' : '') },
          alOn ? `On Δ${alVal}mm`
               : alPaused ? `Paused Δ${grid.delta.toFixed(2)}mm` : 'Off')),
      h('div', { class: 'row' },
        h('button', {
          class: s.alPreview && !alOn ? 'on' : '',
          disabled: !known || alOn,
          title: 'Preview probe points on 2D/3D view before leveling',
          onClick: () => update(st => { st.alPreview = !st.alPreview; }),
        }, 'Preview'),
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
          disabled: busy, title: 'Clear and erase leveling grid (M370)',
          onClick: clearGrid,
        }, 'Clear')),
      h(LevelGrid, { grid })),
    h('div', { class: 'al-grid' },
      [['X', 'x', 1], ['Y', 'y', 1], ['W', 'w', 1], ['D', 'd', 1]].map(([lab, k, step]) =>
        h('label', { class: 'al-f' }, h('span', { class: 'dim' }, lab),
          h(NumInput, { step, value: al[k],
                        onChange: n => setAl(v => ({ ...v, [k]: n }), true) }))),
      [['NX', 'nx', 1], ['NY', 'ny', 1], ['H', 'h', 0.5]].map(([lab, k, step]) =>
        h('label', { class: 'al-f' }, h('span', { class: 'dim' }, lab),
          h(NumInput, { step, min: k === 'h' ? 0.5 : 2, max: k === 'h' ? 50 : 15,
                        value: al[k], onChange: n => setAl(v => ({ ...v, [k]: n }), true) }))),
      h('button', {
        class: 'al-go',
        disabled: busy || !(al.w > 0 && al.d > 0 && al.h > 0 && al.nx >= 2 && al.ny >= 2 && al.nx <= 15 && al.ny <= 15),
        title: 'Fetch T0, probe Z at (X, Y), and probe leveling grid (M495)',
        onClick: () => {
          const cmd = `M495 X${al.x} Y${al.y} O0 F0 A${al.w} B${al.d} I${Math.round(al.nx)} J${Math.round(al.ny)} H${al.h}`;
          ask(`Run auto-level (${Math.round(al.nx)}x${Math.round(al.ny)} over ${al.w}x${al.d} mm)?`,
              () => send(cmd), 'Level');
        },
      }, 'Level')));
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
                     onChange: () => setSetup({ mount: m }) }), LABEL[m]))),
      anchor >= 0 && h('label', null, h('input', {
        type: 'checkbox', checked: hold.tall[anchor],
        onChange: e => {
          const tall = hold.tall.slice();
          tall[anchor] = e.target.checked;
          setSetup({ tall });
        } }), '15 mm tall')),
    hold.mount === 'rotary' ? h(Round, { hold }) : h(Block, { hold }),
    hold.mount !== 'rotary' && h(AutoLevel, { s }));
}
