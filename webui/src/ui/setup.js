// What holds the work and what the tools are, as the view draws them: the mount at the bed's
// left end (none, an anchor, or the rotary module) and the anchors' kind; the block, its
// corner against the fitted anchor or where it was set, its size and how far above the bed;
// the round stock in the chuck; the tools' bits and lengths; and the tip's track. The block's
// and the round stock's sizes are edited and then applied, so a half-typed number does not
// move them.
import { h } from 'preact';
import { useEffect } from 'preact/hooks';
import { AL_DEFAULT, S, update, useStore } from '../store.js';
import { send } from '../api.js';
import { parseStatus, nums } from '../parse.js';
import { runOf, active } from '../run.js';
import { MOUNTS, setup, setSetup, rack, anchorCorner } from '../setup.js';
import { programLines } from '../programs.js';
import { toolpath } from '../toolpath.js';
import { ask } from './dialog.js';
import { NumInput } from './num.js';
import { LevelGrid, refreshLevel } from './levelgrid.js';

const LABEL = { none: 'None', anchor1: 'Anchor 1', anchor2: 'Anchor 2', rotary: '4th axis' };

function Num({ value, onChange, step = 0.1, disabled }) {
  return h(NumInput, { step, value, disabled, onChange });
}

function Block({ hold }) {
  const b = hold.block;
  const corner = anchorCorner(hold, rack());
  const at = corner ? { ...b, x: corner[0], y: corner[1] } : b;
  const set = patch => setSetup({ block: { ...b, ...patch } });
  return h('section', null,
    h('h4', null, 'Stock'),
    h('label', null, h('input', { type: 'checkbox', checked: hold.blockOn,
                                  onChange: e => setSetup({ blockOn: e.target.checked }) }),
      'Show stock'),
    h('div', { class: 'grid' },
      h('span', null, 'Corner X Y'),
      h(Num, { value: at.x, disabled: !!corner, onChange: x => set({ x }) }),
      h(Num, { value: at.y, disabled: !!corner, onChange: y => set({ y }) }),
      h('span', { class: 'dim' }, corner ? 'at ' + hold.mount : ''),
      h('span', null, 'Size W D H'),
      h(Num, { value: b.w, onChange: w => set({ w: Math.max(1, w) }) }),
      h(Num, { value: b.d, onChange: d => set({ d: Math.max(1, d) }) }),
      h(Num, { value: b.h, onChange: v => set({ h: Math.max(1, v) }) }),
      h('span', null, 'Z offset'),
      h(Num, { value: b.z, onChange: z => set({ z: Math.max(0, z) }) }),
      h('button', { onClick: () => set({ z: 0 }) }, 'Flush'), h('span')));
}

const JAW_MODES = ['Normal', 'Rev 1', 'Rev 2', 'Rev 3'];

function Round({ hold }) {
  const r = hold.round;
  const jawMode = r.jawMode || 0;
  const set = patch => setSetup({ round: { ...r, ...patch } });
  return h('section', null,
    h('h4', null, 'Rotary stock'),
    h('div', { class: 'row' },
      JAW_MODES.map((lab, m) => h('label', { key: m },
        h('input', { type: 'radio', checked: jawMode === m,
                     onChange: () => set({ jawMode: m }) }), lab))),
    h('div', { class: 'grid' },
      h('span', null, 'Dia, length'),
      h(Num, { value: r.dia, onChange: dia => set({ dia: Math.max(1, dia) }) }),
      h(Num, { value: r.len, onChange: len => set({ len: Math.max(1, len) }) }),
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
