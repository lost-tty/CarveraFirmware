// Operator HUD: machine state, safety controls (Hold, Resume, Unlock, E-STOP),
// decoded alarm banner with recovery action, WPos-first DRO with per-axis zeroing,
// live feed/spindle overrides, and tool/WCS/probe indicators.
import { h } from 'preact';
import { update, useStore } from '../store.js';
import { parseStatus, nums, haltInfo, activeWcs } from '../parse.js';
import { send, realtime } from '../api.js';
import { RUN, runOf, active } from '../run.js';

export function stateClass(state) {
  if (/^(Run|Home)/.test(state)) return 'green';
  if (/^Alarm/.test(state)) return 'red';
  if (/^(Hold|Pause)/.test(state)) return 'orange';
  return '';
}

function clampPct(p, min = 10) {
  return Math.max(min, Math.min(200, Math.round(p / 10) * 10));
}

function Dro({ st, busy, rotary }) {
  const m = nums(st.fields.MPos);
  const w = nums(st.fields.WPos);
  if (m.length < 3) return null;
  const showA = rotary || (m.length > 3 && Math.abs(m[3]) > 0.001);
  const axes = showA ? ['X', 'Y', 'Z', 'A'] : ['X', 'Y', 'Z'];
  return h('div', { class: 'dro' },
    axes.map((a, i) => h('div', { class: 'dro-row' },
      h('span', { class: 'dro-ax' }, a),
      h('span', { class: 'dro-w' }, w[i] != null ? w[i].toFixed(3) : '-'),
      h('span', { class: 'dro-m', title: 'Machine position' }, m[i].toFixed(1)),
      h('button', {
        class: 'dro-z', disabled: busy, title: `Zero work ${a} (G10 L20 P0 ${a}0)`,
        onClick: () => send(`G10 L20 P0 ${a}0`),
      }, a + '0'))));
}

function OverrideRow({ label, val, unit, mcode, min = 10, disabled, lamp }) {
  const cur = val[0] || 0, target = val[1] || 0, pct = val.length > 2 ? Math.round(val[2]) : 100;
  const set = p => send(`${mcode} S${clampPct(p, min)}`);
  return h('div', { class: 'ov-card' },
    h('div', { class: 'ov-top' },
      h('span', { class: 'ov-lab' }, lamp, label),
      h('span', { class: 'ov-val', title: `${cur.toFixed(0)} / ${target.toFixed(0)} ${unit}` },
        `${cur.toFixed(0)}`, h('span', { class: 'dim' }, `/${target.toFixed(0)}`))),
    h('div', { class: 'ov-btns' },
      h('button', { disabled, onClick: () => set(pct - 10), title: '-10%' }, '-'),
      h('button', { disabled, class: pct !== 100 ? 'on' : '', onClick: () => set(100), title: 'Reset 100%' },
        `${pct}%`),
      h('button', { disabled, onClick: () => set(pct + 10), title: '+10%' }, '+')));
}

export function Hud() {
  const s = useStore();
  const st = parseStatus(s.status || '');
  const halt = st.fields.H;
  const alarm = /^Alarm/.test(st.state) || !!halt;
  const held = /^(Hold|Pause)/.test(st.state);
  const running = /^(Run|Home)/.test(st.state);
  const offline = s.link !== 'up';
  const busy = offline || active(runOf(s.job)) || running;
  const rotary = (s.setup.mount || '') === 'rotary';
  const info = halt ? haltInfo(halt) : null;
  const feedUnit = /\bG20\b/.test(s.modal || '') ? 'in/m' : 'mm/m';

  const fv = nums(st.fields.F);
  const sv = nums(st.fields.S);
  const sCur = sv[0] || 0, sTarget = sv[1] || 0, sPct = sv.length > 2 ? sv[2] : 100;
  const sEff = sTarget * sPct / 100;
  const sOn = sCur > 50 || /\bM[34]\b/.test(s.modal || '');
  const sAt = sEff > 0 && Math.abs(sCur - sEff) < 0.1 * sEff;
  const spindleLamp = h('span', { class: 'lamp ' + (sOn ? (sAt ? 'green' : 'orange') : '') });

  const tParts = (st.fields.T || '').split(',');
  const wcs = activeWcs(s.modal);
  const wp = st.fields.W;
  const al = st.fields.O;

  const j = s.job;
  const jr = runOf(j);
  const jPct = active(jr) ? (s.percent || 0) : jr === RUN.FINISHED ? 100 : 0;
  const jWord = jr === RUN.RUNNING ? ['Running', 'green']
              : jr === RUN.HELD ? ['Paused', 'orange']
              : jr === RUN.SUSPENDED ? ['Suspended', 'orange']
              : jr === RUN.FINISHED ? ['Finished', 'green']
              : jr === RUN.STOPPED ? ['Stopped', 'orange']
              : jr === RUN.HALTED ? ['Alarm', 'red']
              : jr === RUN.READY ? ['Ready', ''] : ['No job', 'dim'];
  const jName = j.known ? (j.path || '').split('/').pop() : '';

  return h('div', { class: 'hud' + (offline ? ' stale' : '') },
    h('div', { class: 'row hud-top' },
      !offline
        ? h('span', { class: 'badge ' + stateClass(st.state) }, st.state || '...')
        : h('span', { class: 'badge' }, 'Offline'),
      h('button', { class: 'ctl orange', disabled: offline, title: 'Feed hold (!)',
                    onClick: () => realtime('!', 'Feed hold') }, 'Hold'),
      h('button', { class: 'ctl green', disabled: offline, title: 'Cycle resume (~)',
                    onClick: () => realtime('~', 'Resume') }, 'Resume'),
      alarm && h('button', { class: 'ctl orange', disabled: offline, title: 'Unlock alarm ($X)',
                             onClick: () => send('$X') }, 'Unlock'),
      h('button', { class: 'ctl estop', disabled: offline, title: 'Soft E-Stop (^X)',
                    onClick: () => realtime('\x18', 'E-STOP (^X)') }, 'E-STOP')),

    info && h('div', { class: 'halt' },
      h('span', null, info.text),
      info.action === 'unlock' && h('button', { disabled: offline, onClick: () => send('$X') }, 'Unlock'),
      info.action === 'home' && h('button', { disabled: offline, onClick: () => send('$H') }, 'Home')),

    h('div', { class: 'hud-grid' },
      h(Dro, { st, busy, rotary }),
      h('div', { class: 'ov-box' },
        st.fields.F && h(OverrideRow, { label: 'Feed', val: fv, unit: feedUnit, mcode: 'M220',
                                        min: 10, disabled: offline }),
        st.fields.S && h(OverrideRow, { label: 'Spindle', val: sv, unit: 'rpm', mcode: 'M223',
                                        min: 50, disabled: offline, lamp: spindleLamp }))),

    h('div', { class: 'hud-chips' },
      wcs && h('span', { class: 'tag g' }, wcs),
      tParts[0] && h('span', { class: 'tag t' },
        `T${tParts[0]}` + (tParts[1] ? ` TLO ${(+tParts[1]).toFixed(2)}` : '')),
      wp && h('span', { class: 'tag', title: 'Wireless probe battery' }, `Probe ${wp}V`),
      al && h('span', { class: 'tag g', title: 'Auto-leveling active' }, `AL ${al}`),
      held && h('span', { class: 'tag m' }, 'Held')),

    h('div', { class: 'hud-job' + (j.known ? ' on' : ''),
               title: j.known ? j.path : '',
               onClick: () => j.known && update(st => { st.ui.tab = 'job'; }, 'ui') },
      jPct > 0 && h('div', { class: 'hud-jfill', style: `width:${jPct}%` }),
      h('span', { class: 'hud-jstate ' + jWord[1] }, jWord[0]),
      jName && h('span', { class: 'hud-jname' }, jName),
      active(jr) && h('span', { class: 'hud-jpct' }, `${jPct.toFixed(0)}%`)));
}
