// Operator HUD: machine state, permanent CNC operator panel (Cycle Start, Feed Hold,
// Suspend, Stop, E-STOP), decoded alarm banner with recovery action, WPos-first DRO with
// inline editing and per-axis zeroing, live feed/spindle overrides, and modal chips.
import { h } from 'preact';
import { useEffect, useRef, useState } from 'preact/hooks';
import { update, useStore } from '../store.js';
import { parseStatus, nums, haltInfo, activeWcs, evalDro, fmtTime, fmtDur } from '../parse.js';
import { send, realtime } from '../api.js';
import { RUN, runOf, active } from '../run.js';
import { toolpath } from '../toolpath.js';
import { programLines } from '../programs.js';
import { slotTool, toolLabel } from '../tools.js';
import { openWcsRot } from './wcsrot.js';

export function stateClass(state) {
  if (/^(Run|Home)/.test(state)) return 'green';
  if (/^Alarm/.test(state)) return 'red';
  if (/^(Hold|Pause)/.test(state)) return 'orange';
  return '';
}

function clampPct(p, min = 10, max = 200) {
  return Math.max(min, Math.min(max, Math.round(p / 10) * 10));
}

function setAxisCmd(a, v) {
  const n = Math.abs(v) < 1e-6 ? '0' : v.toFixed(4).replace(/\.?0+$/, '');
  return a === 'A' ? `G92 A${n}` : `G10 L20 P0 ${a}${n}`;
}

function Dro({ st, locked, rotary, wcs, unit }) {
  const [edit, setEdit] = useState(null); // { axis, text, base, bad }
  const inRef = useRef(null);
  const m = nums(st.fields.MPos);
  const w = nums(st.fields.WPos);

  useEffect(() => {
    if (locked && edit) setEdit(null);
  }, [locked]);
  useEffect(() => {
    if (edit && inRef.current) {
      inRef.current.focus();
      inRef.current.select();
    }
  }, [edit && edit.axis]);

  if (m.length < 3) return null;
  const showA = rotary || (m.length > 3 && Math.abs(m[3]) > 0.001);
  const axes = showA ? ['X', 'Y', 'Z', 'A'] : ['X', 'Y', 'Z'];

  const start = (a, i) => {
    if (locked || !Number.isFinite(w[i])) return;
    setEdit({ axis: a, text: w[i].toFixed(3), base: w[i], bad: false });
  };
  const commit = () => {
    if (!edit) return;
    const v = evalDro(edit.text, edit.base);
    if (!Number.isFinite(v)) {
      setEdit(e => (e ? { ...e, bad: true } : null));
      return;
    }
    send(setAxisCmd(edit.axis, v));
    setEdit(null);
  };
  const onKey = e => {
    e.stopPropagation();
    if (e.key === 'Enter') { e.preventDefault(); commit(); }
    else if (e.key === 'Escape') { e.preventDefault(); setEdit(null); }
  };

  return h('div', { class: 'dro' },
    h('div', { class: 'dro-row dro-hdr' },
      h('span'), h('span', null, wcs || 'WCS'), h('span', null, 'MCS'), h('span')),
    axes.map((a, i) => {
      const editing = edit && edit.axis === a;
      const tip = a === 'A' ? 'Click to set A (G92)' : `Click to set ${wcs || 'WCS'} ${a} (${unit}, /2 to center)`;
      return h('div', { key: a, class: 'dro-row' },
        h('span', { class: 'dro-ax' }, a),
        editing
          ? h('input', {
              ref: inRef, type: 'text', inputMode: 'decimal',
              class: 'dro-in' + (edit.bad ? ' bad' : ''),
              value: edit.text,
              onInput: e => setEdit(ed => (ed ? { ...ed, text: e.target.value, bad: false } : null)),
              onKeyDown: onKey,
              onBlur: () => setEdit(null),
            })
          : h('span', {
              class: 'dro-w' + (!locked && Number.isFinite(w[i]) ? ' ed' : ''),
              title: !locked && Number.isFinite(w[i]) ? tip : '',
              onClick: () => start(a, i),
            }, Number.isFinite(w[i]) ? w[i].toFixed(3) : '-'),
        h('span', { class: 'dro-m', title: 'Machine position' }, m[i].toFixed(1)),
        editing
          ? h('button', {
              class: 'dro-z tint green', title: 'Apply (Enter)',
              onPointerDown: e => e.preventDefault(),
              onClick: commit,
            }, '↵')
          : h('button', {
              class: 'dro-z', disabled: locked,
              title: a === 'A' ? 'Zero A (G92 A0)' : `Zero work ${a} (G10 L20 P0 ${a}0)`,
              onClick: () => send(setAxisCmd(a, 0)),
            }, a + '0'));
    }));
}

function OverrideRow({ label, val, unit, mcode, min = 10, max = 200, disabled, lamp, extra }) {
  const cur = val[0] || 0, target = val[1] || 0, pct = val.length > 2 ? Math.round(val[2]) : 100;
  const set = p => send(`${mcode} S${clampPct(p, min, max)}`);
  return h('div', { class: 'ov-card' },
    h('div', { class: 'ov-top' },
      h('span', { class: 'ov-lab' }, lamp, label),
      h('span', { class: 'ov-val', title: `${cur.toFixed(0)} / ${target.toFixed(0)} ${unit}` },
        `${cur.toFixed(0)}`, h('span', { class: 'dim' }, `/${target.toFixed(0)}`))),
    h('div', { class: 'ov-btns' },
      h('button', { disabled, onClick: () => set(pct - 10) }, '-'),
      h('button', { disabled, class: pct !== 100 ? 'on' : '', onClick: () => set(100) }, `${pct}%`),
      h('button', { disabled, onClick: () => set(pct + 10) }, '+')),
    extra);
}

function TempSpark({ hist, warnT, maxT, cur }) {
  const v = hist.length ? hist : (Number.isFinite(cur) ? [cur] : []);
  if (!v.length) return null;
  const now = Number.isFinite(cur) ? cur : v[v.length - 1];
  const hi = Math.max(maxT + 4, ...v), lo = Math.min(20, ...v);
  const y = t => (20 - ((t - lo) / Math.max(1, hi - lo)) * 18).toFixed(1);
  const pts = v.map((t, i) => `${v.length > 1 ? (i * 100 / (v.length - 1)).toFixed(0) : 100},${y(t)}`).join(' ');
  const col = now >= maxT ? 'var(--red)' : now >= warnT ? 'var(--orange)' : 'var(--teal)';
  return h('div', { class: 'ov-top', title: `Spindle ${now.toFixed(1)} / ${maxT}°C`, style: 'gap:6px;margin-top:3px' },
    h('svg', { viewBox: '0 0 100 22', preserveAspectRatio: 'none', style: 'flex:1;height:18px' },
      h('line', { x1: 0, y1: y(maxT), x2: 100, y2: y(maxT), stroke: 'var(--red)', 'stroke-opacity': '.4', 'stroke-dasharray': '2 2' }),
      v.length > 1 && h('polyline', { fill: 'none', stroke: col, 'stroke-width': 1.5, 'vector-effect': 'non-scaling-stroke', points: pts })),
    h('span', { class: 'ov-val', style: `color:${col}` }, `${now.toFixed(0)}°C`));
}

export function Hud() {
  const s = useStore();
  const st = parseStatus(s.status || '');
  const halt = st.fields.H;
  const alarm = /^Alarm/.test(st.state) || !!halt;
  const held = /^Hold/.test(st.state);
  const paused = /^Pause/.test(st.state);
  const offline = s.link !== 'up';
  const j = s.job;
  const jr = runOf(j);
  const feedHeld = held || jr === RUN.HELD;
  const suspended = paused || jr === RUN.SUSPENDED;
  const running = /^(Run|Jog)/.test(st.state);
  const moving = running || st.state === 'Home';
  const droLocked = offline || active(jr) || alarm || feedHeld || suspended || moving;
  const rotary = (s.setup.mount || '') === 'rotary';
  const info = halt ? haltInfo(halt) : null;
  const inch = /\bG20\b/.test(s.modal || '');
  const g93 = /\bG93\b/.test(s.modal || '');
  const feedUnit = inch ? 'in/m' : 'mm/m';

  const fv = nums(st.fields.F);
  const fPct = (fv.length > 2 && fv[2] > 0 ? fv[2] : 100) / 100;
  const sv = nums(st.fields.S);
  const sCur = sv[0] || 0, sTarget = sv[1] || 0, sPct = sv.length > 2 ? sv[2] : 100;
  const sEff = sTarget * sPct / 100;
  const sOn = sCur > 50 || /\bM[34]\b/.test(s.modal || '');
  const sAt = sEff > 0 && Math.abs(sCur - sEff) < 0.1 * sEff;
  const spindleLamp = h('span', { class: 'lamp ' + (sOn ? (sAt ? 'green' : 'orange') : '') });

  const tParts = (st.fields.T || '').split(',');
  const wcs = activeWcs(s.modal);
  const wcsRot = parseFloat(st.fields.R) || 0;
  const pathMode = (/\b(G64(?:\s+P[0-9.]+(?:e[+-]?[0-9]+)?)?|G61)\b/i.exec(s.modal || '') || [])[1] || '';
  const wp = st.fields.W;
  const al = st.fields.O;

  const tp = j.known ? toolpath(programLines(j.path)) : null;
  const est = tp && tp.lineTime && tp.info.est > 0 ? tp.info.est : 0;
  const doneS = est ? (tp.lineTime[Math.min(j.line || 0, tp.lineTime.length - 1)] || 0) : 0;
  const jPct = active(jr) ? (est ? Math.min(100, doneS * 100 / est) : (s.percent || 0))
             : jr === RUN.FINISHED ? 100 : 0;
  const jRem = est && active(jr) ? Math.max(0, Math.round((est - doneS) / Math.max(0.05, fPct))) : 0;
  const jWord = jr === RUN.FINISHED ? ['Finished', 'green']
              : jr === RUN.STOPPED ? ['Stopped', 'orange']
              : !j.known ? ['No job', 'dim'] : null;
  const jName = j.known ? (j.path || '').split('/').pop() : '';
  const jTime = !j.known ? ''
              : active(jr) ? (jRem > 0 ? `${fmtTime(j.secs)} / -${fmtDur(jRem)}` : fmtTime(j.secs))
              : j.secs > 0 ? fmtTime(j.secs)
              : est > 0 ? `~${fmtDur(est)}` : '';
  const jTimeTip = active(jr) && jRem > 0 ? 'Elapsed / estimated remaining'
                 : est > 0 && !j.secs ? 'Estimated runtime' : 'Elapsed job time';
  const canUnload = [RUN.READY, RUN.FINISHED, RUN.STOPPED, RUN.HALTED].includes(jr);
  const startOn = !offline && !alarm && ((canUnload && !moving) || feedHeld || suspended);
  const holdOn = !offline && !alarm && !feedHeld && !suspended && (jr === RUN.RUNNING || running);
  const suspOn = !offline && !alarm && !suspended && (jr === RUN.RUNNING || jr === RUN.HELD);
  const stopOn = !offline && (active(jr) || feedHeld || suspended || running ||
                              (j.stack && j.stack.length > 0));
  const onStart = () => (suspended ? send('resume')
                       : feedHeld ? realtime('~', 'Cycle Start') : send('play'));
  const pauseText = (() => {
    const m = (s.msg || '').match(/^((?:Install|Remove) T)(\d+)\b(.*)$/i);
    if (!m) return s.msg || 'Paused';
    const tn = +m[2], t = slotTool(s.tools, tn) || (s.tools.tools || []).find(x => x.id === tn);
    return t ? `${m[1]}${tn} — ${toolLabel(t)}${m[3]}` : s.msg;
  })();

  return h('div', { class: 'hud' + (offline ? ' stale' : '') },
    h('div', { class: 'hud-top' },
      !offline
        ? h('span', { class: 'badge tint ' + stateClass(st.state) }, st.state || '...')
        : h('span', { class: 'badge' }, 'Offline'),
      h('div', { class: 'hud-job' + (j.known ? ' on' : ''),
                 title: j.known ? j.path : '',
                 onClick: () => j.known && update(st => { st.ui.tab = 'job'; }, 'ui') },
        jPct > 0 && h('div', {
          class: 'hud-jfill' + (jr === RUN.HELD || jr === RUN.SUSPENDED ? ' held' : ''),
          style: `width:${jPct}%`,
        }),
        jWord && h('span', { class: 'hud-jstate ' + jWord[1] }, jWord[0]),
        jName && h('span', { class: 'hud-jname' }, jName),
        jTime && h('span', { class: 'hud-jtime', title: jTimeTip }, jTime),
        active(jr) && h('span', { class: 'hud-jpct' }, `${jPct.toFixed(0)}%`),
        canUnload && h('button', {
          class: 'pill-x', disabled: offline, title: 'Unload job (job unload)',
          onClick: e => { e.stopPropagation(); send('job unload'); },
        }, '×')),
      alarm && !info &&
        h('button', { class: 'ctl tint orange', disabled: offline, title: 'Unlock alarm ($X)',
                      onClick: () => send('$X') }, 'Unlock'),
      h('button', { class: 'ctl estop', disabled: offline, title: 'Soft E-Stop (^X)',
                    onClick: () => realtime('\x18', 'E-STOP (^X)') }, 'E-STOP')),

    info && h('div', { class: 'halt' },
      h('span', null, info.text),
      h('div', { class: 'row' },
        info.action === 'home' && h('button', { disabled: offline, onClick: () => send('$H') }, 'Home'),
        h('button', { disabled: offline, title: 'Unlock alarm ($X)', onClick: () => send('$X') }, 'Unlock'))),

    !info && paused && h('div', { class: 'halt warn' },
      h('span', null, pauseText),
      h('div', { class: 'row' },
        h('button', { class: 'tint green', disabled: offline, onClick: () => send('resume') }, 'Resume'),
        h('button', { class: 'tint red', disabled: offline, onClick: () => send('abort') }, 'Stop'))),

    !info && !paused && s.err && h('div', { class: 'halt warn' },
      h('span', null, s.err),
      h('button', { class: 'pill-x', title: 'Dismiss',
                    onClick: () => update(st => { st.err = ''; }) }, '×')),

    (wcs || Math.abs(wcsRot) > 0.001 || st.fields.G52 || pathMode || inch || g93 || tParts[0] || wp || al || held) && h('div', { class: 'hud-chips' },
      wcs && h('span', { class: 'tag g' }, wcs),
      st.fields.G52 && h('button', {
        class: 'tag m', disabled: droLocked, title: `G52 ${st.fields.G52}`,
        onClick: () => openWcsRot('g52'),
      }, 'G52'),
      Math.abs(wcsRot) > 0.001 && h('button', {
        class: 'tag m', disabled: droLocked,
        title: `WCS XY rotation ${wcsRot.toFixed(3)}°`,
        onClick: () => openWcsRot('rot'),
      }, `R ${wcsRot > 0 ? '+' : ''}${wcsRot.toFixed(2)}°`),
      pathMode && h('span', {
        class: pathMode.startsWith('G64') ? 'tag g' : 'tag',
        title: pathMode.startsWith('G64') ? 'Path blending (G64)' : 'Exact path (G61)',
      }, pathMode),
      inch && h('span', { class: 'tag g', title: 'Inch mode (G20)' }, 'G20'),
      g93 && h('span', { class: 'tag g', title: 'Inverse-time feed mode (G93)' }, 'G93'),
      tParts[0] && h('span', {
        class: 'tag t',
        title: (() => { const td = slotTool(s.tools, +tParts[0]); return td ? toolLabel(td) : ''; })(),
      }, `T${tParts[0]}` + (tParts[1] ? ` TLO ${(+tParts[1]).toFixed(2)}` : '')),
      wp && h('span', { class: 'tag', title: 'Probe battery' }, `Probe ${wp}V`),
      al && h('span', {
        class: 'tag g', style: 'cursor:pointer', title: 'Auto-level active',
        onClick: () => update(st => { st.ui.tab = 'setup'; }, 'ui'),
      }, `AL ${al}`),
      held && h('span', { class: 'tag m' }, 'Held')),

    h('div', { class: 'hud-grid' },
      h(Dro, { st, locked: droLocked, rotary, wcs, unit: inch ? 'in' : 'mm' }),
      h('div', { class: 'ov-box' },
        st.fields.F && h(OverrideRow, { label: 'Feed', val: fv, unit: feedUnit, mcode: 'M220',
                                        min: 10, max: 500, disabled: offline }),
        st.fields.S && h(OverrideRow, {
          label: 'Spindle', val: sv, unit: 'rpm', mcode: 'M223',
          min: 50, disabled: offline, lamp: spindleLamp,
          extra: h(TempSpark, { hist: s.tempHist, warnT: s.tempWarn, maxT: s.tempMax, cur: sv.length >= 5 ? sv[4] : NaN }),
        }))),

    h('div', { class: 'op-panel' },
      h('button', {
        class: 'tint green', disabled: !startOn, onClick: onStart,
        title: suspended ? 'Resume' : feedHeld ? 'Resume (~)' : 'Start (play)',
      }, 'Cycle Start'),
      h('button', {
        class: 'tint orange', disabled: !holdOn, title: 'Feed hold (!)',
        onClick: () => realtime('!', 'Feed hold'),
      }, 'Feed Hold'),
      h('button', {
        class: 'op-susp', disabled: !suspOn, title: 'Suspend',
        onClick: () => send('suspend'),
      }, 'Suspend'),
      h('button', {
        class: 'tint red', disabled: !stopOn, title: 'Abort',
        onClick: () => send('abort'),
      }, 'Stop')));
}
