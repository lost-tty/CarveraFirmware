// Operator Control tab: quick actions (Home, Safe Z, Go XY0, Zero XY), deadman-leased
// jog pad, WCS selector (G54-G59), ATC tool changer (T0-T6 + Calibrate), and Spindle/Aux.
import { h } from 'preact';
import { useEffect, useRef, useState } from 'preact/hooks';
import { S, update, useStore } from '../store.js';
import { send } from '../api.js';
import { machineState, haltInfo } from '../parse.js';
import { runOf, active } from '../run.js';
import { heldTool, setup, rack, anchorCorner } from '../setup.js';
import { ATC_SLOTS, MOUNT_LABELS, SPINDLE_RPM } from '../scene/model.js';
import { slotTool, toolLabel } from '../tools.js';
import { ask } from './dialog.js';
import { openMenu } from './menu.js';
import { openWcsRot } from './wcsrot.js';
import { NumInput } from './num.js';

const STEPS = [0.01, 0.1, 1, 10, 50];
const WCS_LIST = ['G54', 'G55', 'G56', 'G57', 'G58', 'G59'];

const stopJog = () => send('$J -s');

function Key({ label, axis, dir, cls, disabled }) {
  const timer = useRef(0);
  const jog = S.ui.jog;
  const rate = () => (Math.min(jog.rate, 50) / 100).toFixed(2);
  const stop = () => {
    if (!timer.current) return;
    clearInterval(timer.current);
    timer.current = 0;
    stopJog();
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
  const clamp = s.clamp;
  const set = patch => update(st => Object.assign(st.ui.jog, patch), 'ui');

  const { st, m, w, known, uScale, fmtU, wcs, wcsRot, offline, alarm, held, paused, spindleOn } = machineState(s);
  const jr = runOf(s.job);
  const halt = st.fields.H;
  const busy = offline || active(jr) || alarm || held || paused || /^(Run|Home)/.test(st.state);
  const homeDisabled = offline || active(jr) || /^(Home|Run|Jog)/.test(st.state);
  const needsHome = !!(halt && haltInfo(halt).action === 'home') || (!halt && /^Alarm/.test(st.state));
  const doHome = () => (needsHome
    ? send('$H')
    : ask('Re-home all axes ($H)?', () => send('$H'), 'Home All'));
  const rotary = s.setup.mount === 'rotary' || (m.length > 3 && Math.abs(m[3]) > 0.001);
  const tool = heldTool();

  const probeZ = () => {
    if (!known) return;
    const go = () => send(`o<z_probe> call [${(w[0] * uScale).toFixed(3)}] [${(w[1] * uScale).toFixed(3)}]`);
    if (tool.n === 0) go();
    else ask('Probe Z with current tool?', go, 'Probe');
  };

  const hold = setup();
  const anchor = anchorCorner(hold, rack());
  const anchorName = MOUNT_LABELS[hold.mount] || 'Anchor';
  const xy0Anchor = () => {
    if (!anchor) return;
    ask(`Zero ${wcs || 'WCS'} XY at ${anchorName}?`,
        () => send(`G10 L2 P0 X${fmtU(anchor[0])} Y${fmtU(anchor[1])}`), 'Set XY0');
  };

  const setLoaded = n => ask(
    n < 0 ? 'Clear loaded tool without moving (M493.2 T-1)?'
      : `Set active tool to T${n} without moving (M493.2 T${n})?\nCalibrate TLO (M491) if the bit changed.`,
    () => send(`M493.2 T${n}`), `Set T${n}`);

  return h('div', { class: 'jog' },
    h('div', { class: 'qbar' },
      h('button', { class: needsHome ? 'tint orange' : '', disabled: homeDisabled,
                    title: 'Home ($H)', onClick: doHome }, 'Home'),
      h('button', { disabled: busy, title: 'Clearance (G28)',
                    onClick: () => send('G28') }, 'Safety'),
      h('button', { disabled: busy, title: 'Work XY0 (M496.2)',
                    onClick: () => send('M496.2') }, 'Go XY0'),
      h('button', { disabled: busy, title: 'Zero XY',
                    onClick: () => ask('Zero XY here?', () => send('G10 L20 P0 X0 Y0'), 'Zero XY') }, 'Zero XY'),
      anchor && h('button', { disabled: busy, title: `Zero XY at ${anchorName}`,
                              onClick: xy0Anchor }, `XY0 ${anchorName}`),
      h('button', { disabled: busy || !known, title: 'Probe Z',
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
          h('span', { class: 'dim' }, 'mm'))),
      h('label', { class: 'rate' },
        h('input', { type: 'range', min: 2, max: 50, value: Math.min(jog.rate, 50),
                     onInput: e => set({ rate: +e.target.value }) }),
        `Speed ${Math.min(jog.rate, 50)}%`),
      h('div', { class: 'pad' },
        h('div', { class: 'cross' },
          h('span'), h(Key, { label: 'Y+', axis: 'Y', dir: 1, disabled: busy }), h('span'),
          h(Key, { label: 'X-', axis: 'X', dir: -1, disabled: busy }),
          h('button', { class: 'key tint red', disabled: offline, onClick: stopJog }, 'Stop'),
          h(Key, { label: 'X+', axis: 'X', dir: 1, disabled: busy }),
          h('span'), h(Key, { label: 'Y-', axis: 'Y', dir: -1, disabled: busy }), h('span')),
        h('div', null,
          h(Key, { label: 'Z+', axis: 'Z', dir: 1, cls: 'tall', disabled: busy }),
          h(Key, { label: 'Z-', axis: 'Z', dir: -1, cls: 'tall', disabled: busy })),
        rotary && h('div', null,
          h(Key, { label: 'A+', axis: 'A', dir: 1, cls: 'tall', disabled: busy }),
          h(Key, { label: 'A-', axis: 'A', dir: -1, cls: 'tall', disabled: busy })))),

    h('section', { class: 'csec' },
      h('div', { class: 'sec-hdr' },
        h('h4', null, 'Work Offset (WCS)'),
        h('div', { class: 'row' },
          h('button', {
            class: st.fields.G52 ? 'on' : '', disabled: busy,
            onClick: () => openWcsRot('g52'),
          }, 'G52'),
          h('button', {
            class: Math.abs(wcsRot) > 0.001 ? 'on' : '', disabled: busy,
            onClick: () => openWcsRot('rot'),
          }, Math.abs(wcsRot) > 0.001 ? `R ${wcsRot > 0 ? '+' : ''}${wcsRot.toFixed(2)}°` : 'Rotate'))),
      h('div', { class: 'seg6' },
        WCS_LIST.map(g => h('button', {
          class: wcs === g ? 'on' : '', disabled: busy,
          onClick: () => send(g),
        }, g)))),

    h('section', { class: 'csec' },
      h('div', { class: 'sec-hdr' },
        h('h4', null, 'Tools (ATC)',
          clamp && h('span', {
            class: 'al-badge pill' + (clamp === 'clamped' ? ' tint green' : clamp === 'loosed' ? ' tint orange' : ''),
          }, clamp === 'clamped' ? 'Clamped' : clamp === 'loosed' ? 'Unclamped' : 'Unhomed')),
        h('div', { class: 'row' },
          h('button', {
            disabled: busy, title: 'Set loaded tool without moving (M493.2)',
            onClick: e => openMenu(e, [-1, 0, ...ATC_SLOTS].map(n => {
              const td = n > 0 ? slotTool(s.tools, n) : null;
              const lbl = (tool.n === n ? '• ' : '') + (n < 0 ? 'Empty (T-1)' : n === 0 ? 'T0 — Probe'
                : td ? `T${n} — ${toolLabel(td)}` : `T${n}`);
              return [lbl, true, () => setLoaded(n)];
            }), { title: 'Set loaded (M493.2)' }),
          }, 'Set'),
          h('button', { disabled: busy || tool.n < 0, title: 'Drop (M6 T-1)',
                        onClick: () => send('M6 T-1') }, 'Drop'),
          h('button', { disabled: busy, title: 'Calibrate TLO (M491)',
                        onClick: () => (tool.n < 0
                          ? ask('Tool unknown. Calibrate (M491)?', () => send('M491'), 'Calibrate')
                          : send('M491')) }, 'Calibrate'))),
      h('div', { class: 'atc-grid' },
        [0, ...ATC_SLOTS].map(n => {
          const td = n > 0 ? slotTool(s.tools, n) : null;
          const tip = (n === 0 ? 'Load probe (M6 T0)'
            : td ? `Load T${n} — ${toolLabel(td)} (M6 T${n})` : `Load tool ${n} (M6 T${n})`)
            + ' · Right-click: set without moving';
          return h('button', {
            class: 'atc-btn' + (tool.n === n ? ' on' : ''), disabled: busy,
            title: tip, onClick: () => send(`M6 T${n}`),
            onContextMenu: e => !busy && openMenu(e, [
              [`Load T${n} (M6 T${n})`, true, () => send(`M6 T${n}`)],
              [`Set as loaded (M493.2 T${n})`, true, () => setLoaded(n)],
            ]),
          }, `T${n}`);
        })),
      h('div', { class: 'atc-clamp' },
        h('button', {
          class: clamp === 'clamped' ? 'on' : '',
          disabled: busy || spindleOn,
          title: 'Clamp spindle collet (M490.1)',
          onClick: () => send('M490.1'),
        }, 'Clamp'),
        h('button', {
          class: clamp === 'loosed' ? 'tint orange' : '',
          disabled: busy || spindleOn,
          title: 'Unclamp spindle collet (M490.2)',
          onClick: () => ask('Unclamp collet (M490.2)? Hold tool!', () => send('M490.2'), 'Unclamp'),
        }, 'Unclamp'))),

    h('section', { class: 'csec' },
      h('h4', null, 'Spindle'),
      h('div', { class: 'row sp-row' },
        h(NumInput, { cls: 'sp-rpm', ...SPINDLE_RPM,
                      value: rpm, onChange: setRpm }),
        h('span', { class: 'dim' }, 'rpm'),
        h('button', { class: spindleOn ? 'on' : '', disabled: busy || rpm < 100,
                      onClick: () => send(`M3 S${Math.round(rpm)}`) }, 'Spindle On'),
        h('button', { disabled: offline, onClick: () => send('M5') }, 'Off'))));
}
