// Operator Control tab: quick actions (Home, Safe Z, Go XY0, Zero XY), deadman-leased
// jog pad, WCS selector (G54-G59), ATC tool changer (T0-T6 + Calibrate), and Spindle/Aux.
import { h } from 'preact';
import { useEffect, useRef, useState } from 'preact/hooks';
import { S, update, useStore } from '../store.js';
import { send } from '../api.js';
import { parseStatus, nums, activeWcs, parseDiag } from '../parse.js';
import { runOf, active } from '../run.js';
import { heldTool } from '../setup.js';
import { programLines } from '../programs.js';
import { toolpath } from '../toolpath.js';
import { ask } from './dialog.js';

const STEPS = [0.01, 0.1, 1, 10, 50];
const WCS_LIST = ['G54', 'G55', 'G56', 'G57', 'G58', 'G59'];

function Key({ label, axis, dir, cls, disabled }) {
  const timer = useRef(0);
  const jog = S.ui.jog;
  const rate = () => (jog.rate / 100).toFixed(2);
  const stop = () => {
    if (!timer.current) return;
    clearInterval(timer.current);
    timer.current = 0;
    send('$J -s');
  };
  useEffect(() => {
    addEventListener('blur', stop);
    return () => {
      removeEventListener('blur', stop);
      stop();
    };
  }, []);
  const down = e => {
    if (disabled) return;
    if (jog.stepping) {
      const step = STEPS[jog.step] ?? 1;
      send(`$J ${axis}${(dir * step).toFixed(3)} F${rate()}`);
      return;
    }
    if (timer.current) return;
    e.currentTarget.setPointerCapture(e.pointerId);
    const line = `$J -c ${axis}${dir.toFixed(3)} F${rate()}`;
    send(line);
    timer.current = setInterval(() => send(line, true), 100);  // 100 ms lease renewal (< 300 ms FW timeout)
  };
  return h('button', { class: 'key ' + (cls || ''), disabled, onPointerDown: down,
                       onPointerUp: stop, onPointerCancel: stop, onLostPointerCapture: stop }, label);
}

export function Jog() {
  const s = useStore();
  const jog = s.ui.jog;
  const [rpm, setRpm] = useState(8000);
  const [al, setAl] = useState({ x: 0, y: 0, w: 50, d: 40, nx: 5, ny: 4, h: 2 });
  const set = patch => update(st => Object.assign(st.ui.jog, patch), 'ui');

  const st = parseStatus(s.status || '');
  const m = nums(st.fields.MPos), w = nums(st.fields.WPos);
  const known = m.length >= 3 && w.length >= 3;
  const running = /^(Run|Home)/.test(st.state);
  const offline = s.link !== 'up';
  const busy = offline || active(runOf(s.job)) || running;
  const rotary = (s.setup.mount || '') === 'rotary' || (m.length > 3 && Math.abs(m[3]) > 0.001);
  const wcs = activeWcs(s.modal);
  const tool = heldTool();
  const unit = /\bG20\b/.test(s.modal || '') ? 'in' : 'mm';

  const sv = nums(st.fields.S);
  const spindleOn = (sv[0] || 0) > 50 || /\bM[34]\b/.test(s.modal || '');

  const diag = parseDiag(s.diag);
  const vacOn = diag.V ? diag.V.startsWith('1') : false;
  const lightOn = diag.G ? diag.G.startsWith('1') : false;
  const airOn = diag.R ? diag.R.startsWith('1') : false;

  const toggleAux = (onCmd, offCmd, cur) => {
    send(cur ? offCmd : onCmd);
    setTimeout(() => send('diagnose', true), 150);
  };

  const probeZ = () => {
    if (!known) return;
    const go = () => send(`o<z_probe> call [${w[0].toFixed(3)}] [${w[1].toFixed(3)}]`);
    if (tool.n === 0) go();
    else ask('Probe Z with current tool?', go, 'Probe');
  };

  return h('div', { class: 'jog' },
    h('div', { class: 'qbar' },
      h('button', { disabled: busy, title: 'Home ($H)', onClick: () => send('$H') }, 'Home'),
      h('button', { disabled: busy, title: 'Clearance position (G28)',
                    onClick: () => send('G28') }, 'Safety'),
      h('button', { disabled: busy, title: 'Work X0 Y0 (M496.2)',
                    onClick: () => send('M496.2') }, 'Go XY0'),
      h('button', { disabled: busy, title: 'Zero work X and Y',
                    onClick: () => ask('Zero work X and Y here?',
                                       () => send('G10 L20 P0 X0 Y0'), 'Zero XY') }, 'Zero XY'),
      h('button', { disabled: busy || !known, title: 'Probe Z at current XY',
                    onClick: probeZ }, 'Probe Z')),

    h('section', { class: 'csec' },
      h('div', { class: 'row' },
        h('label', null, h('input', { type: 'radio', checked: !jog.stepping,
                                      onChange: () => set({ stepping: false }) }), 'Hold'),
        h('label', null, h('input', { type: 'radio', checked: jog.stepping,
                                      onChange: () => set({ stepping: true }) }), 'Step'),
        h('span', { class: 'steps' + (jog.stepping ? '' : ' off') },
          STEPS.map((v, i) => h('button', { class: i === jog.step ? 'on' : '',
                                            onClick: () => set({ step: i }) }, String(v))),
          h('span', { class: 'dim' }, unit))),
      h('label', { class: 'rate' },
        h('input', { type: 'range', min: 2, max: 100, value: jog.rate,
                     onInput: e => set({ rate: +e.target.value }) }),
        `Speed ${jog.rate}%`),
      h('div', { class: 'pad' },
        h('div', { class: 'cross' },
          h('span'), h(Key, { label: 'Y+', axis: 'Y', dir: 1, disabled: busy }), h('span'),
          h(Key, { label: 'X-', axis: 'X', dir: -1, disabled: busy }),
          h('button', { class: 'key stop', disabled: offline, onClick: () => send('$J -s') }, 'Stop'),
          h(Key, { label: 'X+', axis: 'X', dir: 1, disabled: busy }),
          h('span'), h(Key, { label: 'Y-', axis: 'Y', dir: -1, disabled: busy }), h('span')),
        h('div', { class: 'column' },
          h(Key, { label: 'Z+', axis: 'Z', dir: 1, cls: 'tall', disabled: busy }),
          h(Key, { label: 'Z-', axis: 'Z', dir: -1, cls: 'tall', disabled: busy })),
        rotary && h('div', { class: 'column' },
          h(Key, { label: 'A+', axis: 'A', dir: 1, cls: 'tall', disabled: busy }),
          h(Key, { label: 'A-', axis: 'A', dir: -1, cls: 'tall', disabled: busy })))),

    h('section', { class: 'csec' },
      h('h4', null, 'Work Offset (WCS)'),
      h('div', { class: 'seg6' },
        WCS_LIST.map(g => h('button', {
          class: wcs === g ? 'on' : '', disabled: busy,
          onClick: () => send(g),
        }, g)))),

    h('section', { class: 'csec' },
      h('div', { class: 'sec-hdr' },
        h('h4', null, 'Tools (ATC)'),
        h('div', { class: 'row' },
          h('button', { disabled: busy || tool.n < 0, title: 'Drop active tool (M6 T-1)',
                        onClick: () => send('M6 T-1') }, 'Drop'),
          h('button', { disabled: busy, title: 'Calibrate tool length (M491)',
                        onClick: () => send('M491') }, 'Calibrate'))),
      h('div', { class: 'atc-grid' },
        [0, 1, 2, 3, 4, 5, 6].map(n => h('button', {
          class: 'atc-btn' + (tool.n === n ? ' on' : ''), disabled: busy,
          title: n === 0 ? 'Load probe (M6 T0)' : `Load tool ${n} (M6 T${n})`,
          onClick: () => send(`M6 T${n}`),
        }, `T${n}`)))),

    h('section', { class: 'csec' },
      h('h4', null, 'Spindle & Aux'),
      h('div', { class: 'row sp-row' },
        h('input', { class: 'num sp-rpm', type: 'number', min: 1000, max: 15000, step: 500,
                     value: rpm, onInput: e => setRpm(+e.target.value || 0) }),
        h('span', { class: 'dim' }, 'rpm'),
        h('button', { class: spindleOn ? 'on' : '', disabled: busy || rpm < 100,
                      onClick: () => send(`M3 S${Math.round(rpm)}`) }, 'Spindle On'),
        h('button', { disabled: offline, onClick: () => send('M5') }, 'Off')),
      h('div', { class: 'aux-row' },
        h('button', { class: vacOn ? 'on' : '', disabled: offline,
                      onClick: () => toggleAux('M801', 'M802', vacOn) }, 'Vacuum'),
        h('button', { class: lightOn ? 'on' : '', disabled: offline,
                      onClick: () => toggleAux('M821', 'M822', lightOn) }, 'Light'),
        h('button', { class: airOn ? 'on' : '', disabled: offline,
                      onClick: () => toggleAux('M7', 'M9', airOn) }, 'Air'))),

    h('section', { class: 'csec' },
      h('div', { class: 'sec-hdr' },
        h('h4', null, 'Auto-Level'),
        h('div', { class: 'row' },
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
              }));
            },
          }, 'From job'),
          h('button', {
            class: st.fields.O ? 'on' : '', disabled: busy,
            title: 'Clear active leveling grid (M370)',
            onClick: () => send('M370'),
          }, 'Clear'))),
      h('div', { class: 'al-grid' },
        [['X', 'x', 1], ['Y', 'y', 1], ['W', 'w', 1], ['D', 'd', 1]].map(([lab, k, step]) =>
          h('label', { class: 'al-f' }, h('span', { class: 'dim' }, lab),
            h('input', { class: 'num', type: 'number', step, value: al[k],
                         onChange: e => setAl(v => ({ ...v, [k]: parseFloat(e.target.value) || 0 })) }))),
        [['NX', 'nx', 1], ['NY', 'ny', 1], ['H', 'h', 0.5]].map(([lab, k, step]) =>
          h('label', { class: 'al-f' }, h('span', { class: 'dim' }, lab),
            h('input', { class: 'num', type: 'number', step, min: k === 'h' ? 0.5 : 2,
                         max: k === 'h' ? 50 : 15, value: al[k],
                         onChange: e => setAl(v => ({ ...v, [k]: parseFloat(e.target.value) || 0 })) }))),
        h('button', {
          class: 'al-go',
          disabled: busy || al.w <= 0 || al.d <= 0 || al.nx < 2 || al.ny < 2,
          title: 'Fetch T0, probe Z at (X, Y), and probe leveling grid (M495)',
          onClick: () => {
            const cmd = `M495 X${al.x} Y${al.y} O0 F0 A${al.w} B${al.d} I${Math.round(al.nx)} J${Math.round(al.ny)} H${al.h}`;
            ask(`Run auto-level (${Math.round(al.nx)}x${Math.round(al.ny)} over ${al.w}x${al.d} mm)?`,
                () => send(cmd), 'Level');
          },
        }, 'Level'))));
}
