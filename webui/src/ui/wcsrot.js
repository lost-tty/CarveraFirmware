// Focused modal for setting or 2-point probing WCS XY rotation (G10 L2 P0 R / o<angle_probe>).
import { h } from 'preact';
import { useEffect, useState } from 'preact/hooks';
import { update, useStore } from '../store.js';
import { send } from '../api.js';
import { parseStatus, nums, activeWcs } from '../parse.js';
import { runOf, active } from '../run.js';
import { heldTool } from '../setup.js';
import { ask, Modal } from './dialog.js';
import { NumInput } from './num.js';

export function openWcsRot(mode = 'rot') {
  update(s => { s.wcsRotOpen = mode; });
}

const close = () => update(s => { s.wcsRotOpen = ''; });

const EDGES = [
  [0, -1, 'Back ↓'],
  [1, 1, 'Left →'],
  [1, -1, '← Right'],
  [0, 1, '↑ Front'],
];

export function WcsRotModal() {
  const s = useStore();
  const st = parseStatus(s.status || '');
  const wcs = activeWcs(s.modal) || 'WCS';
  const curRot = parseFloat(st.fields.R) || 0;
  const g52Cur = nums(st.fields.G52);
  const g52On = g52Cur.length >= 3 && (g52Cur[0] || g52Cur[1] || g52Cur[2]);
  const [g52, setG52] = useState([0, 0, 0]);
  const [deg, setDeg] = useState(curRot);
  const [edgeId, setEdgeId] = useState(3);
  const [span, setSpan] = useState(20);

  useEffect(() => {
    if (!s.wcsRotOpen) return;
    setDeg(+curRot.toFixed(3));
    setG52(g52Cur.length >= 3 ? g52Cur.slice(0, 3).map(v => +v.toFixed(3)) : [0, 0, 0]);
  }, [s.wcsRotOpen]);
  if (!s.wcsRotOpen) return null;

  const busy = s.link !== 'up' || active(runOf(s.job)) || !!st.fields.H || /^(Alarm|Hold|Pause|Run|Home)/.test(st.state);
  const [ax, d] = EDGES[edgeId];
  const tool = heldTool();

  const applyG52 = v => { send(`G52 X${+v[0] || 0} Y${+v[1] || 0} Z${+v[2] || 0}`); close(); };
  const applyDeg = v => { send(`G10 L2 P0 R${+v || 0}`); close(); };
  const probeEdge = e => {
    const run = any => { send(`o<angle_probe> call [${ax}] [${d}] [${(+span || 20).toFixed(2)}] [${any}]`); close(); };
    if (tool.n === 0 || e.shiftKey) run(e.shiftKey ? 1 : 0);
    else ask('Probe edge angle?', () => run(1), 'Probe');
  };
  const btn = i => h('button', { class: edgeId === i ? 'on' : '', onClick: () => setEdgeId(i) }, EDGES[i][2]);

  const pos = (+span || 20) >= 0, h0 = ax === 0;
  const p1 = h0 ? [pos ? 38 : 82, d > 0 ? 68 : 8] : [d > 0 ? 12 : 108, pos ? 50 : 26];
  const p2 = h0 ? [pos ? 82 : 38, p1[1]] : [p1[0], pos ? 26 : 50];
  const t1 = h0 ? [p1[0], d > 0 ? 58 : 18] : [d > 0 ? 24 : 96, p1[1]];
  const t2 = h0 ? [p2[0], t1[1]] : [t1[0], p2[1]];
  const pt = (p, t, c, n) => [
    h('line', { x1: p[0], y1: p[1], x2: t[0], y2: t[1], stroke: c, 'stroke-width': 1.5 }),
    h('circle', { cx: t[0], cy: t[1], r: 3, fill: c }),
    h('text', { x: p[0] + (h0 ? 0 : d > 0 ? -7 : 7), y: p[1] + (h0 ? d > 0 ? 7 : -2 : 3),
                'text-anchor': 'middle', fill: c, 'font-size': 9 }, n),
  ];
  const diagram = h('svg', { viewBox: '0 0 120 76', width: 120, height: 76 },
    h('rect', { x: 24, y: 18, width: 72, height: 40, rx: 2, fill: 'none', stroke: 'var(--grid)', 'stroke-dasharray': '3 2' }),
    h('line', { x1: p1[0], y1: p1[1], x2: p2[0], y2: p2[1], stroke: 'var(--dim)', 'stroke-dasharray': '2 2' }),
    pt(p1, t1, 'var(--orange)', '1'), pt(p2, t2, 'var(--teal)', '2'),
    h('text', { x: 60, y: 41, 'text-anchor': 'middle', fill: 'var(--dim)', 'font-size': 10 }, 'Stock'));

  const isG52 = s.wcsRotOpen === 'g52';
  return h(Modal, { onClose: close },
    h('div', { class: 'sec-hdr' },
      h('h4', null, isG52 ? 'G52 Local Shift' : `${wcs} Rotation`),
      h('button', { class: 'pill-x', onClick: close }, '×')),
    isG52 ? h('div', { class: 'row' },
      ['X', 'Y', 'Z'].map((a, i) => [a, h(NumInput, { step: 1, value: g52[i], onChange: v => setG52(p => p.map((x, j) => (j === i ? v : x))) })]),
      h('button', { class: 'act', disabled: busy, onClick: () => applyG52(g52) }, 'Set'),
      h('button', { disabled: busy || !g52On, onClick: () => applyG52([0, 0, 0]) }, 'Clear'))
    : [
      h('div', { class: 'row' },
        h('span', { class: 'dim' }, 'Angle'),
        h(NumInput, { min: -180, max: 180, step: 0.5, value: deg, onChange: setDeg }),
        h('span', { class: 'dim' }, '°'),
        h('button', { disabled: busy, onClick: () => applyDeg(deg) }, 'Set'),
        h('button', { disabled: busy || Math.abs(curRot) <= 0.001, onClick: () => applyDeg(0) }, '0°')),
      h('hr'),
      h('div', { class: 'edge-pick' },
        h('span'), btn(0), h('span'),
        btn(1), h('figure', null, diagram), btn(2),
        h('span'), btn(3), h('span')),
      h('div', { class: 'row' },
        h('span', { class: 'dim' }, 'Step'),
        h(NumInput, { min: -150, max: 150, step: 5, value: span, onChange: setSpan }),
        h('span', { class: 'dim' }, 'mm'),
        h('button', { class: 'act', style: 'margin-left:auto', disabled: busy, onClick: probeEdge }, 'Probe edge'))]);
}
