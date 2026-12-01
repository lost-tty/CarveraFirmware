// What holds the work and what the tools are, as the view draws them: the mount at the bed's
// left end (none, an anchor, or the rotary module) and the anchors' kind; the block, its
// corner against the fitted anchor or where it was set, its size and how far above the bed;
// the round stock in the chuck; the tools' bits and lengths; and the tip's track. The block's
// and the round stock's sizes are edited and then applied, so a half-typed number does not
// move them.
import { h } from 'preact';
import { useStore } from '../store.js';
import { MOUNTS, setup, setSetup, rack, anchorCorner } from '../setup.js';

const LABEL = { none: 'None', anchor1: 'Anchor 1', anchor2: 'Anchor 2', rotary: '4th axis' };

function Num({ value, onChange, step = 0.1, disabled }) {
  return h('input', { class: 'num', type: 'number', step, value, disabled,
                      onChange: e => onChange(parseFloat(e.target.value) || 0) });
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

function Round({ hold }) {
  const r = hold.round;
  const set = patch => setSetup({ round: { ...r, ...patch } });
  return h('section', null,
    h('h4', null, 'Rotary stock'),
    h('div', { class: 'grid' },
      h('span', null, 'Dia, length'),
      h(Num, { value: r.dia, onChange: dia => set({ dia: Math.max(1, dia) }) }),
      h(Num, { value: r.len, onChange: len => set({ len: Math.max(1, len) }) }),
      h('span')));
}

export function Setup() {
  useStore();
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
    hold.mount === 'rotary' ? h(Round, { hold }) : h(Block, { hold }));
}
