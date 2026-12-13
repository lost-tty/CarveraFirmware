// What the page knows, of the machine and of itself, in one object. Whatever a reload or the
// machine's restart should not take away is kept in localStorage: the layout and the tab,
// the console's log and history, the jog's settings, the setup, the machine's last status,
// job and modal state (shown as stale until the machine speaks again), the programs read.
import { useEffect, useState } from 'preact/hooks';
import { normalizeTools } from './tools.js';

const PREFIX = 'carvera.';
const LOG_PERSIST = 500;

function load(key, fallback) {
  try {
    const v = JSON.parse(localStorage.getItem(PREFIX + key));
    return v == null ? fallback : v;
  } catch (e) {
    return fallback;
  }
}

// a key written half a second after its last change, and at once when the page goes
const dirty = new Set();
let flushing = 0;
function flush() {
  flushing = 0;
  for (const key of dirty) {
    try {
      const val = key === 'log' ? S.log.slice(-LOG_PERSIST) : S[key];
      localStorage.setItem(PREFIX + key, JSON.stringify(val));
    } catch (e) {
      // full: the programs give way first
      if (key !== 'programs' && S.programs) {
        S.programs = {};
        localStorage.removeItem(PREFIX + 'programs');
      }
    }
  }
  dirty.clear();
}
addEventListener('pagehide', flush);

export const AL_DEFAULT = { x: 0, y: 0, w: 50, d: 40, nx: 5, ny: 4, h: 2, margin: 5 };

const savedUi = load('ui', {});
const savedJob = load('job', {});

const loadObj = key => {
  const v = load(key, null);
  return v && typeof v === 'object' ? v : null;
};

export const S = {
  link: 'connecting',                 // connecting, up, down
  status: loadObj('status'),          // parsed status JSON object or null
  level: load('level', null),         // active bed-leveling grid (synced from GET /api/level)
  alPreview: false,                   // ephemeral pre-leveling probe grid overlay
  modal: loadObj('modal'),            // parsed modal JSON object or null
  clamp: '',                          // "clamped" | "loosed" | "unhomed" (pushed by atc frame)
  diag: null,                         // parsed diag JSON object or null
  tempHist: [],                       // 5-min spindle temp history (C, 15 s cadence)
  tempWarn: 51,                       // firmware spindle warning threshold (C)
  tempMax: 60,                        // firmware spindle max_temp (C)
  err: '',                            // latest firmware error: refusal (cleared on dismiss or next command)
  msg: '',                            // latest operator prompt/message shown during <Pause>
  job: {
    known: false,
    ...savedJob,
    stack: Array.isArray(savedJob.stack) ? savedJob.stack : [],
    bps: Array.isArray(savedJob.bps) ? savedJob.bps : [],
  },
  done: load('done', { key: '', line: 0 }),
  selLine: 0,
  log: load('log', []),
  history: load('history', []),
  programs: load('programs', {}),
  setup: load('setup', {}),
  rack: load('rack', {}),
  tools: normalizeTools(load('tools', null)),
  ui: {
    tab: 'jog', view: '2d',
    ...savedUi,
    jog: { rate: 25, step: 2, stepping: false, ...(savedUi.jog || {}) },
    al: { ...AL_DEFAULT, ...(savedUi.al || {}) },
  },
};

const listeners = new Set();
let queued = false;

// Changes S through `fn`, keeps the named keys, and redraws once on the next frame.
export function update(fn, ...keep) {
  fn(S);
  for (const k of keep) dirty.add(k);
  if (keep.length && !flushing) flushing = setTimeout(flush, 500);
  if (queued) return;
  queued = true;
  requestAnimationFrame(() => {
    queued = false;
    for (const l of listeners) l();
  });
}

// A component's view of S: drawn again whenever S changes.
export function useStore() {
  const [, tick] = useState(0);
  useEffect(() => {
    const l = () => tick(n => n + 1);
    listeners.add(l);
    return () => listeners.delete(l);
  }, []);
  return S;
}

export function log(line) {
  update(s => { s.log.push(line); }, 'log');
}
