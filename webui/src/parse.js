// The machine's texts as the page needs them: the status report, the job's heads, the modal
// state, a directory listing. Nothing here touches the page.

function parseKv(parts) {
  const out = {};
  for (const p of parts) {
    const c = p.indexOf(':');
    if (c > 0) out[p.slice(0, c)] = p.slice(c + 1);
  }
  return out;
}

// "<Idle|MPos:1,2,3|WPos:...|F:...>": the state and the fields by name
let lastStatusText = null, lastStatusVal = null;
export function parseStatus(text) {
  if (text === lastStatusText) return lastStatusVal;
  const parts = (text || '').replace(/^</, '').replace(/>\s*$/, '').split('|');
  lastStatusText = text;
  lastStatusVal = { state: parts[0] || '', fields: parseKv(parts.slice(1)) };
  return lastStatusVal;
}

export const nums = v => (v || '').split(',').map(Number);

// "<role> <phase> <outcome> <flags> <line> <read> <secs> <stamp> <path>" a head for each frame
// the machine is in, the file's first; "args <name=value> ..." after a head is its frame's;
// "none" with neither.
export function parseJob(text) {
  const job = { known: false, stack: [], args: '', bps: [] };
  let args = null;
  for (const l of text.split('\n')) {
    const line = l.replace(/\r$/, '');
    if (line.startsWith('args ')) {
      if (args) args.args = line.slice(5);
      continue;
    }
    if (line.startsWith('bp ')) {
      job.bps = line.slice(3).trim().split(/\s+/).map(Number).filter(n => n > 0);
      continue;
    }
    const m = line.match(/^(\S+) (\S+) (\S+) (\S+) (\d+) (\d+) (\d+) (\S+) ?(.*)$/);
    if (!m) continue;
    const [, role, phase, outcome, flags, n, read, secs, stamp, path] = m;
    if (role === 'script') {
      args = { path, phase, line: +n, args: '' };
      job.stack.push(args);
      continue;
    }
    if (role !== 'file') continue;
    Object.assign(job, { known: true, phase, outcome, line: +n, read: +read, secs: +secs,
                         size: parseInt(stamp, 16), path, stepping: flags === 'single' });
    args = job;
  }
  return job;
}

// What a move typed now would do, from the modal state: the work offset, the motion mode,
// absolute or relative; inches and a plane other than XY only when set.
export function promptWords(modal) {
  let wcs = '', motion = '', distance = '', extra = '';
  for (const w of modal.replace(/^\[|\]$/g, '').split(' ')) {
    if (w.length < 2 || w[0] !== 'G') continue;
    const n = parseFloat(w.slice(1));
    if (n >= 54 && n < 60) wcs = w;
    else if (n < 4 || (n >= 38 && n < 39) || (n >= 80 && n < 90)) motion = w;
    else if (n === 90 || n === 91) distance = w;
    else if (n === 20 || n === 18 || n === 19) extra += ' ' + w;
  }
  return [wcs, motion, distance].filter(Boolean).join(' ') + extra;
}

// GET /fs/<dir>/: a line an entry, "type<TAB>size<TAB>time<TAB>name", the type d or f, the
// time ISO 8601 without a zone; the name is the rest, spaces and all.
export function parseListing(text) {
  const out = [];
  for (const l of text.split('\n')) {
    const a = l.indexOf('\t'), b = l.indexOf('\t', a + 1), c = l.indexOf('\t', b + 1);
    if (a < 0 || b < 0 || c < 0) continue;
    out.push({ dir: l.slice(0, a) === 'd', size: +l.slice(a + 1, b), time: l.slice(b + 1, c),
               name: l.slice(c + 1) });
  }
  return out;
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

export const activeWcs = modal => ((modal || '').match(/\bG5[4-9](?:\.[1-3])?\b/) || [''])[0];

export function parseDiag(text) {
  return parseKv((text || '').replace(/^\{/, '').replace(/\}\s*$/, '').split('|'));
}

export function machineState(s) {
  const st = parseStatus(s.status || '');
  const modal = s.modal || '';
  const m = nums(st.fields.MPos), w = nums(st.fields.WPos);
  const known = m.length >= 3 && w.length >= 3;
  const inch = /\bG20\b/.test(modal);
  const uScale = inch ? 25.4 : 1;
  const fmtU = mm => (mm / uScale).toFixed(inch ? 4 : 3);
  const wcs = activeWcs(modal);
  const wcsRot = parseFloat(st.fields.R) || 0;
  const offline = s.link !== 'up';
  const alarm = /^Alarm/.test(st.state) || !!st.fields.H;
  const held = /^Hold/.test(st.state);
  const paused = /^Pause/.test(st.state);
  const spindleOn = (nums(st.fields.S)[0] || 0) > 50 || /\bM[34]\b/.test(modal);
  return { st, m, w, known, inch, uScale, fmtU, wcs, wcsRot, offline, alarm, held, paused, spindleOn };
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
