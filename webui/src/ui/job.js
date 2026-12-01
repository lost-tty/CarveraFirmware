// The job: its state, Start, Pause, Resume and Stop, stepping a line at a time, and the
// program with the executing line marked by what the firmware says of it and the lines read
// ahead dotted. While a macro runs, each frame that called it around the line it waits at,
// the innermost one filling the rest. The buttons keep their places and are only greyed.
import { h } from 'preact';
import { useEffect, useLayoutEffect, useMemo, useRef, useState } from 'preact/hooks';
import { update, useStore } from '../store.js';
import { send, realtime } from '../api.js';
import { RUN, runOf, active } from '../run.js';
import { pieces } from '../gcode.js';
import { toolpath } from '../toolpath.js';
import { programLines, refusedTimes, again } from '../programs.js';
import { ask } from './dialog.js';
import { openMenu } from './menu.js';

const ROW = 20;

const baseName = p => (p || '').split('/').pop();

function clock(s) {
  const t = Math.floor(s || 0);
  const two = n => String(n).padStart(2, '0');
  return `${two(Math.floor(t / 3600))}:${two(Math.floor(t / 60) % 60)}:${two(t % 60)}`;
}

function word(r, j) {
  switch (r) {
  case RUN.NONE: return ['No job', 'dim'];
  case RUN.READY: return ['Ready', ''];
  case RUN.RUNNING: return ['Running', 'green'];
  case RUN.HELD: return ['Paused', 'orange'];
  case RUN.SUSPENDED: return ['Suspended', 'orange'];
  case RUN.FINISHED: return ['Finished', 'green'];
  case RUN.STOPPED: return [`Stopped at line ${j.line}`, 'orange'];
  default: return [`Alarm at line ${j.line}`, 'red'];
  }
}

// the view keeps the executing line in sight until scrolled by hand; Start and its button
// turn that on again
let following = true;

function Controls({ r, stepping, offline }) {
  const [showStep, setShowStep] = useState(false);
  const b = (label, on, act, tip, cls) => h('button', { disabled: offline || !on, title: tip,
                                                        class: cls, onClick: act }, label);
  const may = r === RUN.READY || active(r);
  const openStep = showStep || stepping;
  return h('div', { class: 'controls' },
    h('div', { class: 'four' },
      b('Start', [RUN.READY, RUN.FINISHED, RUN.STOPPED, RUN.HALTED].includes(r), () => {
        send('play');
        following = true;
      }, 'Start job', 'ctl green'),
      b('Pause', r === RUN.RUNNING || r === RUN.HELD, () => send('suspend'), 'Suspend job'),
      b('Resume', r === RUN.HELD || r === RUN.SUSPENDED,
        () => (r === RUN.HELD ? realtime('~', 'Resume') : send('resume')), 'Resume job'),
      b('Stop', active(r), () => ask('Stop job and abort?', () => send('abort'), 'Stop'),
        'Abort job')),
    openStep
      ? h('div', { class: 'three' + (stepping ? ' stepping' : '') },
          b('Step', may, () => send('step'), 'Next line (into sub)'),
          b('Over', may, () => send('step over'), 'Next line (over sub)'),
          b('Out', may, () => send('step out'), 'Finish current sub'))
      : h('button', { class: 'step-toggle', onClick: () => setShowStep(true) }, 'Single-step'));
}

// A line: its marker (breakpoint / active), its number and its words.
function Row({ n, text, here, ahead, caller, r, top, bp, sel, onSel, onBp }) {
  let mark = null;
  if (here && (caller || r === RUN.RUNNING)) mark = h('i', { class: 'm-run' + (caller ? ' dim' :
                                                                               '') });
  else if (here && (r === RUN.HELD || r === RUN.SUSPENDED)) mark = h('i', { class: 'm-pause' });
  else if (here && [RUN.FINISHED, RUN.STOPPED, RUN.HALTED].includes(r))
    mark = h('i', { class: 'm-end' + (r === RUN.HALTED ? ' red' : '') });
  else if (bp) mark = h('i', { class: 'm-bp' });
  else if (ahead) mark = h('i', { class: 'm-ahead' });
  return h('div', {
    class: 'line' + (here ? (caller ? ' caller' : ' here') : '') +
           (sel ? ' sel' : '') + (ahead ? ' ahead' : ''),
    style: top != null ? `top:${top}px` : '',
    onClick: onSel ? () => onSel(n) : undefined,
  },
    h('span', { class: 'gut' + (onBp ? ' bp-hit' : ''), title: onBp ? 'Toggle breakpoint' : '',
                onClick: onBp ? e => { e.stopPropagation(); onBp(n); } : undefined },
      bp && here && h('i', { class: 'm-bp' }), mark),
    h('span', { class: 'no' + (onBp ? ' bp-hit' : ''), title: onBp ? 'Toggle breakpoint' : '',
                onClick: onBp ? e => { e.stopPropagation(); onBp(n); } : undefined }, n),
    h('span', { class: 'code' },
      text == null ? '' : pieces(text).map(([t, k]) => h('span', { class: 'k-' + k }, t))));
}

function Waiting({ path }) {
  if (refusedTimes(path) >= 3)
    return h('p', { class: 'dim' }, `Failed to load ${baseName(path)}. `,
             h('button', { onClick: () => again(path) }, 'Retry'));
  return h('p', { class: 'dim' }, `Loading ${baseName(path)}…`);
}

// A frame that called the one below it: its heading, and its line with four either side.
function Caller({ path, more, line }) {
  const lines = programLines(path);
  const around = 4;
  let rows = null;
  if (lines) {
    const to = Math.min(lines.length, Math.max(line + around, 2 * around + 1));
    const from = Math.max(1, to - 2 * around);
    rows = [];
    for (let n = from; n <= to; n++)
      rows.push(h(Row, { n, text: lines[n - 1], here: n === line, caller: true }));
  }
  return h('div', { class: 'frame' },
    h('div', { class: 'fhead' }, baseName(path), h('span', { class: 'dim' }, more)),
    rows || h(Waiting, { path }));
}

function Program({ path, title, line, read, choosable, r, bps, selLine, offline }) {
  const lines = programLines(path);
  const box = useRef(null);
  const [view, setView] = useState({ top: 0, h: 400 });
  const [, redraw] = useState(0);
  const bpSet = useMemo(() => new Set(bps || []), [bps]);
  useLayoutEffect(() => {
    const el = box.current;
    if (!el || !following || !line) return;
    const rows = el.clientHeight / ROW;
    el.scrollTop = Math.max(0, (line - 1 - Math.floor(rows / 3)) * ROW);
  }, [line, lines, following]);
  useEffect(() => {
    const el = box.current;
    if (!el) return;
    const ro = new ResizeObserver(() => setView({ top: el.scrollTop, h: el.clientHeight }));
    ro.observe(el);
    return () => ro.disconnect();
  }, [!!lines]);
  if (!lines) return h(Waiting, { path });

  const byHand = () => {
    if (following) {
      following = false;
      redraw(n => n + 1);
    }
  };
  const onSel = choosable ? n => update(st => { st.selLine = st.selLine === n ? 0 : n; }) : null;
  const onBp = choosable && !offline ? n => send('break ' + n) : null;
  const first = Math.max(0, Math.floor(view.top / ROW) - 5);
  const last = Math.min(lines.length, Math.ceil((view.top + view.h) / ROW) + 5);
  const rows = [];
  for (let i = first; i < last; i++) {
    const n = i + 1;
    rows.push(h(Row, { n, text: lines[i], here: n === line, top: i * ROW, r,
                       ahead: active(r) && n > line && n <= read,
                       bp: choosable && bpSet.has(n), sel: choosable && selLine === n,
                       onSel, onBp }));
  }
  const mayJump = choosable && !offline && (r === RUN.SUSPENDED || !active(r));
  const menu = e => {
    const el = e.target.closest('.line');
    if (!el || !choosable) return;
    const n = +el.querySelector('.no').textContent;
    const items = [];
    if (!offline) items.push([bpSet.has(n) ? 'Remove breakpoint' : 'Set breakpoint', true,
                              () => send('break ' + n)]);
    if (mayJump) items.push([r === RUN.SUSPENDED ? 'Continue from here' : 'Start here', true,
      () => ask([`Jump to line ${n}?`,
                 'Earlier tool, spindle, WCS, and feed lines are skipped.'], () => {
        send('goto ' + n);
        following = true;
      }, 'Set')]);
    if (items.length) openMenu(e, items);
  };
  return h('div', { class: 'program' },
    h('div', { class: 'phdr' },
      h('span', { class: choosable ? 'dim' : 'orange' }, title),
      h('div', { class: 'row' },
        choosable && bpSet.size > 0 && h('button', {
          disabled: offline, onClick: () => send('break clear'),
        }, `Clear BPs (${bpSet.size})`),
        h('button', { class: following ? 'on' : '', title: 'Follow active line',
                      onClick: () => { following = !following; redraw(n => n + 1); } },
          'Follow'))),
    h('div', { class: 'lines', ref: box, onWheel: byHand, onContextMenu: menu,
               onScroll: e => setView({ top: e.currentTarget.scrollTop,
                                        h: e.currentTarget.clientHeight }),
               onPointerDown: e => { if (e.offsetX > e.currentTarget.clientWidth) byHand(); } },
      h('div', { style: `height:${lines.length * ROW}px;position:relative` }, rows)));
}

export function Job() {
  const s = useStore();
  const j = s.job;
  const r = runOf(j);
  const [w, cls] = word(r, j);
  const stack = j.stack || [];
  let body = null;
  if (!stack.length) {
    if (j.known) body = h(Program, { path: j.path, title: baseName(j.path), line: j.line,
                                     read: j.read, choosable: true, r, bps: j.bps,
                                     selLine: s.selLine, offline: s.link !== 'up' });
  } else {
    const inner = stack[stack.length - 1];
    body = [
      j.known && h(Caller, { path: j.path, line: j.line,
                             more: `line ${j.line}   ${s.percent || 0}%   ${clock(j.secs)}` }),
      ...stack.slice(0, -1).map(f => h(Caller, { path: f.path, more: f.args, line: f.line })),
      h(Program, { path: inner.path, line: inner.line, read: inner.line, choosable: false, r,
                   title: `macro ${baseName(inner.path)}${inner.args ? '   ' + inner.args
                                                                     : ''}` }),
    ];
  }
  const tp = toolpath(j.known ? programLines(j.path) : null);
  const bounds = tp && isFinite(tp.lo[0])
    ? `X ${tp.lo[0].toFixed(1)}..${tp.hi[0].toFixed(1)}  Y ${tp.lo[1].toFixed(1)}..${tp.hi[1].toFixed(1)}  Z ${tp.lo[2].toFixed(1)}..${tp.hi[2].toFixed(1)}`
    : null;
  const percent = active(r) ? s.percent || 0 : r === RUN.FINISHED ? 100 : 0;
  const eta = active(r) && percent >= 2 && j.secs > 0
    ? clock(j.secs * (100 - percent) / percent) : null;
  return h('div', { class: 'job' },
    h('div', { class: 'row' },
      h('span', { class: cls }, w),
      j.known && h('span', null, baseName(j.path)),
      j.known && active(r) && h('span', { class: 'dim' },
        clock(j.secs) + (eta ? ` / -${eta}` : ''))),
    bounds && h('div', { class: 'job-bounds' }, bounds),
    j.known && h('div', { class: 'bar' },
      h('div', { style: `width:${percent}%` }),
      active(r) && h('span', null, `line ${j.line}   ${percent.toFixed(0)}%`)),
    h(Controls, { r, stepping: j.stepping, offline: s.link !== 'up' }),
    h('div', { class: 'frames' }, body));
}
