// Program tab: live G-code and macro call-stack viewer with executing line, read-ahead
// markers, breakpoints, jump-to-line, and Single Block stepping. Transport controls live
// permanently in the HUD operator panel.
import { h } from 'preact';
import { useEffect, useLayoutEffect, useMemo, useRef, useState } from 'preact/hooks';
import { update, useStore } from '../store.js';
import { send } from '../api.js';
import { RUN, runOf, active } from '../run.js';
import { fmtDur } from '../parse.js';
import { pieces } from '../gcode.js';
import { programLines, refusedTimes, again } from '../programs.js';
import { toolpath } from '../toolpath.js';
import { slotTool, toolLabel } from '../tools.js';
import { ask } from './dialog.js';
import { openMenu } from './menu.js';

const ROW = 18;

const baseName = p => (p || '').split('/').pop();

function fmtSize(bytes) {
  if (!bytes || bytes < 0) return '';
  if (bytes < 1024) return `${bytes} B`;
  if (bytes < 1024 * 1024) return `${(bytes / 1024).toFixed(1)} KB`;
  return `${(bytes / (1024 * 1024)).toFixed(2)} MB`;
}

function parseRange(r) {
  if (!r) return null;
  const [loS, hiS] = r.split('..');
  const lo = +loS, hi = +hiS;
  if (isNaN(lo) || isNaN(hi)) return null;
  return { lo, hi, span: Math.abs(hi - lo) };
}

function JobInfoModal({ path, size, info, toolsDb, onClose }) {
  useEffect(() => {
    const onKey = e => { if (e.key === 'Escape') onClose(); };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [onClose]);

  const flagList = info.flags ? info.flags.split(',').filter(Boolean) : [];
  const wcsList = info.wcs ? info.wcs.split(',').filter(Boolean) : [];
  const axes = [
    ['X', parseRange(info.x), 'mm'],
    ['Y', parseRange(info.y), 'mm'],
    ['Z', parseRange(info.z), 'mm'],
    ['A', parseRange(info.a), '°'],
  ].filter(([, r]) => r);

  return h('div', { class: 'veil', onClick: onClose },
    h('div', { class: 'dialog info-dlg', onClick: e => e.stopPropagation() },
      h('div', { class: 'info-hdr' },
        h('span', { class: 'info-title', title: path }, baseName(path)),
        h('button', { class: 'pill-x', title: 'Close (Esc)', onClick: onClose }, '×')),
      h('div', { class: 'info-path' }, path),
      h('div', { class: 'info-grid' },
        h('span', { class: 'info-k' }, 'Estimated'),
        h('span', { class: 'info-v' }, info.est > 0 ? `~${fmtDur(info.est)}` : '—'),
        h('span', { class: 'info-k' }, 'Size'),
        h('span', { class: 'info-v' },
          [fmtSize(size), info.lines > 0 ? `${info.lines} lines` : '']
            .filter(Boolean).join(' · ') || '—'),
        h('span', { class: 'info-k' }, 'Tools'),
        h('span', { class: 'info-v info-tags' },
          info.tools && info.tools.length > 0
            ? info.tools.map(t => {
                const td = slotTool(toolsDb, t);
                return h('span', { key: 't' + t, class: 'tag t',
                                   title: td ? toolLabel(td) : '' }, `T${t}`);
              })
            : h('span', { class: 'dim' }, 'None (current)')),
        info.rpm > 0 && h('span', { class: 'info-k' }, 'Max RPM'),
        info.rpm > 0 && h('span', { class: 'info-v' }, String(info.rpm)),
        (wcsList.length > 0 || flagList.length > 0) && h('span', { class: 'info-k' }, 'Modes'),
        (wcsList.length > 0 || flagList.length > 0) && h('span', { class: 'info-v info-tags' },
          wcsList.map(w => h('span', { key: w, class: 'tag g' }, w)),
          flagList.map(f => h('span', { key: f, class: f === 'laser' ? 'tag m' : 'tag g' },
            f === 'A' ? '4-Axis' : f === 'laser' ? 'Laser' : f)))),
      axes.length > 0 && h('div', { class: 'info-sec' },
        h('div', { class: 'info-sec-t' }, 'Cutting Bounds'),
        h('table', { class: 'info-tbl' },
          h('thead', null, h('tr', null,
            h('th', null, 'Axis'), h('th', null, 'Min'), h('th', null, 'Max'), h('th', null, 'Span'))),
          h('tbody', null, axes.map(([ax, r, u]) => {
            const dec = u === '°' ? 0 : 1;
            const spanTxt = u === '°' && r.span >= 720
              ? `${(r.span / 360).toFixed(1)} rev`
              : `${r.span.toFixed(dec)} ${u}`;
            return h('tr', { key: ax },
              h('td', { class: 'ax' }, ax),
              h('td', null, `${r.lo.toFixed(dec)} ${u}`),
              h('td', null, `${r.hi.toFixed(dec)} ${u}`),
              h('td', { class: 'dim' }, spanTxt));
          })))),
      h('div', { class: 'row' },
        h('button', { onClick: onClose }, 'Close'))));
}

function JobMetaBar({ info, onOpen }) {
  const rx = parseRange(info.x), ry = parseRange(info.y), rz = parseRange(info.z);
  const items = [];
  if (info.est > 0) items.push(`~${fmtDur(info.est)}`);
  if (info.tools && info.tools.length) items.push(info.tools.map(t => `T${t}`).join(','));
  if (info.rpm > 0) items.push(`${info.rpm} RPM`);
  if (rx && ry && rz) {
    items.push(`${rx.span.toFixed(0)}x${ry.span.toFixed(0)}x${rz.span.toFixed(0)} mm`);
  }
  if (!items.length && info.lines > 0) items.push(`${info.lines} lines`);
  if (!items.length) return null;
  return h('div', { class: 'pmeta', role: 'button', title: 'Show full job info', onClick: onOpen },
    h('span', { class: 'pmeta-txt' }, items.join('  /  ')),
    h('span', { class: 'pmeta-more' }, 'Info'));
}

// the view keeps the executing line in sight until scrolled by hand; Follow turns it back on
let following = true;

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

// A caller frame in the call stack: collapsed to a 1-line clickable row by default,
// expanding on click to show its arguments and a 5-line context window.
function Caller({ path, more, line }) {
  const [open, setOpen] = useState(false);
  const lines = programLines(path);
  const args = (more || '').trim();
  const nArgs = args ? args.split(/\s+/).length : 0;
  const callText = lines && lines[line - 1] ? lines[line - 1].trim() : '';
  const around = 2;
  let rows = null;
  if (open && lines) {
    const to = Math.min(lines.length, Math.max(line + around, 2 * around + 1));
    const from = Math.max(1, to - 2 * around);
    rows = [];
    for (let n = from; n <= to; n++)
      rows.push(h(Row, { n, text: lines[n - 1], here: n === line, caller: true }));
  }
  return h('div', { class: 'frame',
                    style: lines ? `--nw:${Math.max(2, String(lines.length).length)}ch` : '' },
    h('div', { class: 'fhead', onClick: () => setOpen(v => !v) },
      h('span', { class: 'fchev' }, open ? '▾' : '▸'),
      h('span', { class: 'floc', title: path }, baseName(path), h('b', null, `:${line}`)),
      !open && callText && h('span', { class: 'fcall' }, callText),
      nArgs > 0 && h('span', { class: 'farg-pill', title: args }, `${nArgs} args`)),
    open && args && h('div', { class: 'fargs' }, args),
    open && h('div', { class: 'fbody' }, rows || h(Waiting, { path })));
}

function Program({ path, name, size, macro, args, line, read, choosable, caller, r, bps, selLine,
                   offline, stepping, showStep, onToggleStep, toolsDb }) {
  const lines = programLines(path);
  const box = useRef(null);
  const [view, setView] = useState({ top: 0, h: 400 });
  const [showInfo, setShowInfo] = useState(false);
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
    rows.push(h(Row, { key: n, n, text: lines[i], here: n === line, caller, top: i * ROW, r,
                       ahead: active(r) && n > line && n <= read,
                       bp: choosable && bpSet.has(n), sel: choosable && selLine === n,
                       onSel, onBp }));
  }
  const mayJump = choosable && !offline && (r === RUN.READY || r === RUN.SUSPENDED);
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
  const mayStep = !offline && (r === RUN.READY || active(r));
  const canUnload = !macro && !caller && [RUN.READY, RUN.FINISHED, RUN.STOPPED, RUN.HALTED].includes(r);
  const openStep = !caller && (showStep || stepping);
  const argText = (args || '').trim();
  const tp = !macro ? toolpath(lines) : null;
  const info = tp ? tp.info : null;
  return h('div', { class: 'program' + (caller ? ' main-open' : '') },
    h('div', { class: 'phdr' },
      h('div', { class: 'ptitle' },
        macro && h('span', { class: 'mbadge' }, 'MACRO'),
        h('span', { class: 'pname', title: path }, name)),
      h('div', { class: 'pctl' },
        canUnload && h('button', {
          disabled: offline, title: 'Unload job',
          onClick: () => send('job unload'),
        }, 'Unload'),
        !caller && h('button', { class: openStep ? 'on' : '', title: 'Step controls',
                                 onClick: onToggleStep }, 'Step'),
        choosable && bpSet.size > 0 && h('button', {
          disabled: offline, title: 'Clear all breakpoints',
          onClick: () => send('break clear'),
        }, `BPs (${bpSet.size})`),
        h('button', { class: following ? 'on' : '', title: 'Follow active line',
                      onClick: () => { following = !following; redraw(n => n + 1); } },
          'Follow'))),
    info && !caller && h(JobMetaBar, { info, onOpen: () => setShowInfo(true) }),
    showInfo && info && h(JobInfoModal, { path, size, info, toolsDb, onClose: () => setShowInfo(false) }),
    argText && h('div', { class: 'pargs', title: argText }, argText),
    openStep && h('div', { class: 'step-row' + (stepping ? ' stepping' : '') },
      h('button', { disabled: !mayStep, title: 'Next line (into sub)',
                    onClick: () => send('step') }, 'Step'),
      h('button', { disabled: !mayStep, title: 'Next line (over sub)',
                    onClick: () => send('step over') }, 'Over'),
      h('button', { disabled: !mayStep, title: 'Finish current sub',
                    onClick: () => send('step out') }, 'Out')),
    h('div', { class: 'lines', ref: box, onWheel: byHand, onContextMenu: menu,
               style: `--nw:${Math.max(2, String(lines.length).length)}ch`,
               onScroll: e => setView({ top: e.currentTarget.scrollTop,
                                        h: e.currentTarget.clientHeight }),
               onPointerDown: e => { if (e.offsetX > e.currentTarget.clientWidth) byHand(); } },
      h('div', { style: `height:${lines.length * ROW}px;position:relative` }, rows)));
}

export function Job() {
  const s = useStore();
  const [showStep, setShowStep] = useState(false);
  const toggleStep = () => setShowStep(v => !v);
  const j = s.job;
  const r = runOf(j);
  const offline = s.link !== 'up';
  const stack = j.stack || [];
  if (!j.known && !stack.length) {
    return h('div', { class: 'job' }, h('p', { class: 'dim empty-prog' }, 'No program loaded.'));
  }
  const main = j.known && h(Program, {
    key: 'main', path: j.path, name: baseName(j.path), size: j.size, line: j.line, read: j.read,
    choosable: true, caller: stack.length > 0, r, bps: j.bps, selLine: s.selLine,
    offline, stepping: j.stepping, showStep, onToggleStep: toggleStep, toolsDb: s.tools,
  });
  let sub = null;
  if (stack.length) {
    const inner = stack[stack.length - 1];
    const callers = stack.slice(0, -1).map((f, idx) =>
      h(Caller, { key: idx, path: f.path, more: f.args, line: f.line }));
    const pane = [
      callers.length > 0 && h('div', { class: 'stack' }, callers),
      h(Program, { key: 'sub', path: inner.path, name: baseName(inner.path), macro: true,
                   args: inner.args, line: inner.line, read: inner.line, choosable: false, r,
                   offline, stepping: j.stepping, showStep, onToggleStep: toggleStep }),
    ];
    sub = main ? h('div', { class: 'sub-pane' }, pane) : pane;
  }
  return h('div', { class: 'job' }, h('div', { class: 'frames' }, main, sub));
}
