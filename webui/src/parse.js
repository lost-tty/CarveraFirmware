// Machine state helpers and formatters. Nothing here touches the page.

// What a move typed now would do, from the modal state: the work offset, the motion mode,
// absolute or relative; inches, non-XY plane, and inverse-time feed only when set.
export function promptWords(modal) {
  if (!modal) return '';
  const parts = [];
  if (modal.wcs) parts.push(modal.wcs);
  if (modal.m != null) parts.push('G' + modal.m);
  if (modal.d === 90 || modal.d === 91) parts.push('G' + modal.d);
  if (modal.pl === 18 || modal.pl === 19) parts.push('G' + modal.pl);
  if (modal.u === 20) parts.push('G20');
  if (modal.fm === 93) parts.push('G93');
  return parts.join(' ');
}

// Firmware HALT_REASON (src/modules/robot/MachineTask.h)
const HALT_TEXT = {
  1: ['Manual stop', 'unlock'],
  2: ['Home failed', 'home'],
  3: ['Probe failed', 'unlock'],
  4: ['Calibrate failed', 'unlock'],
  5: ['ATC home failed', 'unlock'],
  6: ['Invalid tool', 'unlock'],
  7: ['ATC: no tool', 'unlock'],
  8: ['ATC: tool in spindle', 'unlock'],
  9: ['Spindle overheated', 'unlock'],
  10: ['Soft limit', 'unlock'],
  11: ['Cover open', 'unlock'],
  12: ['Probe invalid', 'unlock'],
  13: ['E-Stop', 'unlock'],
  15: ['Not homed', 'home'],
  16: ['Script error', 'unlock'],
  21: ['Hard limit (reset)', 'reset'],
  22: ['X motor error (reset)', 'reset'],
  23: ['Y motor error (reset)', 'reset'],
  24: ['Z motor error (reset)', 'reset'],
  25: ['Spindle stall (reset)', 'reset'],
  26: ['SD card error (reset)', 'reset'],
  41: ['Spindle alarm (power cycle)', 'power'],
};

export function haltInfo(code) {
  const n = parseInt(code, 10);
  const hit = HALT_TEXT[n];
  return hit ? { text: hit[0], action: hit[1] }
             : { text: `Alarm #${code}`, action: n > 20 ? 'reset' : 'unlock' };
}

export function machineState(s) {
  const st = s.status || {};
  const modal = s.modal || {};
  const state = st.s || '';
  const m = Array.isArray(st.m) ? st.m : [];
  const w = Array.isArray(st.w) ? st.w : [];
  const known = m.length >= 3 && w.length >= 3;
  const inch = modal.u === 20;
  const uScale = inch ? 25.4 : 1;
  const fmtU = mm => (mm / uScale).toFixed(inch ? 4 : 3);
  const wcs = modal.wcs || '';
  const wcsRot = st.r || 0;
  const offline = s.link !== 'up';
  const alarm = state.startsWith('Alarm') || !!st.h;
  const held = state.startsWith('Hold');
  const paused = state.startsWith('Pause');
  const running = state === 'Run', homing = state === 'Home', jogging = state === 'Jog';
  const moving = running || homing || jogging;
  const spindleOn = ((st.sp && st.sp[0]) || 0) > 50 || modal.sp === 3 || modal.sp === 4;
  return { st, modal, state, m, w, known, inch, uScale, fmtU, wcs, wcsRot, offline,
           alarm, held, paused, running, homing, jogging, moving, spindleOn };
}

// DRO inline coordinate expression: plain number (-3.175), leading / or * (/2, *2), or a op b
export function evalDro(text, base) {
  const s = (text || '').trim();
  if (!s) return NaN;
  if (/^[+-]?(?:\d+\.?\d*|\.\d+)$/.test(s)) return parseFloat(s);
  let m = s.match(/^([*/])\s*([+-]?(?:\d+\.?\d*|\.\d+))$/);
  if (m) {
    const rhs = parseFloat(m[2]);
    return m[1] === '/' ? (rhs === 0 ? NaN : base / rhs) : base * rhs;
  }
  m = s.match(/^([+-]?(?:\d+\.?\d*|\.\d+))\s*([+\-*/])\s*([+-]?(?:\d+\.?\d*|\.\d+))$/);
  if (m) {
    const a = parseFloat(m[1]), b = parseFloat(m[3]);
    if (m[2] === '+') return a + b;
    if (m[2] === '-') return a - b;
    if (m[2] === '*') return a * b;
    return b === 0 ? NaN : a / b;
  }
  return NaN;
}

const pad2 = v => String(v).padStart(2, '0');
function hms(secs, round) {
  const n = Math.max(0, round ? Math.round(secs || 0) : Math.floor(secs || 0));
  return [Math.floor(n / 3600), Math.floor((n % 3600) / 60), n % 60];
}

export function fmtTime(secs) {
  const [hh, mm, ss] = hms(secs, false);
  return hh > 0 ? `${hh}:${pad2(mm)}:${pad2(ss)}` : `${mm}:${pad2(ss)}`;
}

export function fmtDur(secs) {
  const [hh, mm, ss] = hms(secs, true);
  if (hh > 0) return `${hh}h ${pad2(mm)}m`;
  if (mm > 0) return `${mm}m ${pad2(ss)}s`;
  return `${ss}s`;
}

export function fmtSize(n) {
  if (!Number.isFinite(n) || n < 0) return '';
  if (n < 1000) return `${n} B`;
  if (n < 1e6) return `${(n / 1e3).toFixed(1)} kB`;
  return `${(n / 1e6).toFixed(1)} MB`;
}

export const baseName = p => (p || '').split('/').pop();
