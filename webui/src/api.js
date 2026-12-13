// The firmware's web routes (webserver.md): one event stream that carries everything the
// machine says, typed as its frames are, and posts for what the page says. The stream
// reconnects by itself while the machine is away; the page keeps what it had.
import { S, update, log } from './store.js';

const parseJson = s => {
  try { return JSON.parse(s); } catch { return null; }
};

const STALE_MS = 3000;            // no word for this long while up: the machine is gone

let heard = 0;
let lastTempAt = 0;
let lastKeepoutGen = null, koBusy = false;
let ws = null;
const ups = [];

// `fn` each time the machine is there again
export const whenUp = fn => ups.push(fn);

function up() {
  if (S.link === 'up') return;
  update(s => { s.link = 'up'; s.err = ''; s.msg = ''; });
  ups.forEach(fn => fn());
}

function down() {
  update(s => { s.link = 'down'; s.err = ''; s.msg = ''; });
}

function heads(text) {
  const raw = parseJson(text);
  if (!raw) return;
  const job = { known: false, args: '', bps: [], stack: [], ...raw };
  const loadedWanted = S.wantJob && job.known && job.path === S.wantJob && job.phase === 'loaded';
  update(s => {
    const was = s.job;
    s.job = job;
    if (loadedWanted) {
      s.wantJob = '';
      s.ui.tab = 'job';
    }
    const key = job.known ? `${job.path} ${job.size}` : '';
    const wasActive = was.phase === 'run' || was.phase === 'hold' || was.phase === 'pause';
    if (key !== s.done.key) {
      s.done = { key, line: job.outcome === 'done' ? 1e9 : (job.line || 0) };
    } else if (job.outcome === 'done') {
      s.done = { key, line: 1e9 };
    } else if (job.phase === 'run' && !wasActive) {
      s.done = { key, line: job.line || 0 };
    } else if (job.line > s.done.line) {
      s.done = { key, line: job.line };
    }
  }, ...(loadedWanted ? ['job', 'done', 'ui'] : ['job', 'done']));
}

function dispatchEvent(type, d) {
  heard = Date.now();
  up();
  if (type === 'status') {
    const st = parseJson(d);
    if (!st) return;
    const pct = st.p ? st.p[1] : null;
    const temp = st.sp && st.sp.length >= 5 ? st.sp[4] : NaN;
    const now = Date.now();
    const pushTemp = Number.isFinite(temp) && (S.tempHist.length === 0 || now - lastTempAt >= 15000);
    if (pushTemp) lastTempAt = now;
    const prevState = (S.status && S.status.s) || '';
    const curState = st.s || '';
    const wasAlarm = prevState.startsWith('Alarm');
    const isAlarm = curState.startsWith('Alarm');
    const isPaused = curState.startsWith('Pause');
    const isJog = curState === 'Jog';
    const koGen = st.k;
    if (koGen !== undefined && koGen !== lastKeepoutGen && !koBusy) {
      if (lastKeepoutGen === null) {
        lastKeepoutGen = koGen;
      } else {
        koBusy = true;
        askKeepout().then(ok => { if (ok) lastKeepoutGen = koGen; }).finally(() => { koBusy = false; });
      }
    }
    update(s => {
      s.status = st;
      if (pct != null && !isNaN(pct)) s.percent = pct;
      if (pushTemp) {
        s.tempHist = [...s.tempHist.slice(-19), temp];
      }
      if (wasAlarm !== isAlarm) s.err = '';
      if (!isPaused && !isJog && s.msg) s.msg = '';
    }, 'status');
  } else if (type === 'modal') {
    const m = parseJson(d);
    if (m) update(s => { s.modal = m; }, 'modal');
  } else if (type === 'atc') {
    const a = parseJson(d);
    if (a && a.clamp) update(s => { s.clamp = a.clamp; });
  } else if (type === 'msg') {
    update(s => { s.msg = d.trim(); });
  } else if (type === 'job') {
    heads(d);
  } else if (type === 'probe') {
    const pr = parseJson(d);
    if (pr) update(s => { s.lastProbe = pr; });
  } else if (type === 'err') {
    update(s => { s.err = d; s.wantJob = ''; });
  } else if (type === 'info') {
    for (const l of d.split('\n')) {
      const line = l.endsWith('\r') ? l.slice(0, -1) : l;
      if (line) log(line);
    }
  } else if (type === 'lost') {
    const n = parseInt(d, 10);
    if (n > 0) log(`[dropped ${n} console chunk${n === 1 ? '' : 's'}]`);
  } else if (type === 'diag') {
    const dg = parseJson(d);
    if (dg) update(s => { s.diag = dg; });
  }
}

export function connect() {
  const proto = location.protocol === 'https:' ? 'wss://' : 'ws://';
  let retry = 0;
  function open() {
    const sock = new WebSocket(`${proto}${location.host}/ws`);
    ws = sock;
    sock.onopen = () => {
      heard = Date.now();
      up();
    };
    sock.onmessage = e => {
      const s = String(e.data);
      const nl = s.indexOf('\n');
      if (nl < 0) return;
      dispatchEvent(s.slice(0, nl), s.slice(nl + 1));
    };
    sock.onclose = () => {
      if (ws === sock) ws = null;
      down();
      if (!retry) retry = setTimeout(() => { retry = 0; open(); }, 1000);
    };
    sock.onerror = () => sock.close();
  }
  open();
  // the machine pushes at least once a second while watched
  setInterval(() => {
    if (S.link === 'up' && Date.now() - heard > STALE_MS) {
      down();
      if (ws && ws.readyState === WebSocket.OPEN) ws.close();
    }
  }, 1000);
}

export async function req(url, opts, want = 200) {
  const r = await fetch(url, opts);
  if (want ? r.status === want : r.ok) return r;
  throw new Error(r.status === 409 ? 'In use' : `${r.status}`);
}

export function askKeepout() {
  return req('/api/keepout').then(r => r.json())
    .then(ko => {
      update(s => { s.keepout = ko; }, 'keepout');
      return true;
    })
    .catch(e => { log('Keepout query failed: ' + e.message); return false; });
}

export function askTemp() {
  return req('/api/temp').then(r => r.json())
    .then(t => {
      if (!Number.isFinite(t.warn) || !Number.isFinite(t.max) || t.max <= 0) return;
      lastTempAt = Date.now();
      update(s => {
        s.tempWarn = t.warn;
        s.tempMax = t.max;
        if (Array.isArray(t.hist)) s.tempHist = t.hist.filter(Number.isFinite).slice(-20);
      });
    })
    .catch(e => log('Temp history failed: ' + e.message));
}

function tx(payload, fallbackMsg) {
  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(payload);
    return Promise.resolve();
  }
  return req('/cmd', { method: 'POST', body: payload }, 0).catch(() => log(fallbackMsg));
}

// A console line, as typed: its output comes back on the stream. `shown` is what the log
// says of it, when the line itself carries the shell's stand-ins.
export function send(line, quiet, shown = line) {
  if (!quiet) {
    if (S.err) update(s => { s.err = ''; });
    log('> ' + shown);
  }
  return tx(line, 'Disconnected: ' + line);
}

// The realtime characters act at once: ? ! ~ and ^X
export function realtime(ch, words) {
  log(words);
  return tx(ch, 'Disconnected');
}

// The machine's files under /fs by their own paths ("/sd/gcodes/part.nc", "/macros/"): a
// file's text, a folder's entries, one written, one removed. 409: the file is being played.
const fs = path => '/fs' + path.split('/').map(encodeURIComponent).join('/');

export const fetchFile = (path, signal) => req(fs(path), signal ? { signal } : undefined).then(r => r.text());
export const listDir = dir => req(fs(dir === '/' ? '/' : dir + '/')).then(r => r.json());

function xhrUpload(method, url, body, progress) {
  return new Promise((resolve, reject) => {
    const x = new XMLHttpRequest();
    x.open(method, url);
    x.upload.onprogress = e => progress && e.lengthComputable && progress(e.loaded / e.total);
    x.onload = () => (x.status === 200 || x.status === 201 ? resolve()
                      : reject(new Error(x.status === 409 ? 'In use' : `${x.status}`)));
    x.onerror = () => reject(new Error('Disconnected'));
    x.send(body);
  });
}

export const putFile = (path, body, progress) => xhrUpload('PUT', fs(path), body, progress);
export const postUpdate = (body, progress) => xhrUpload('POST', '/update', body, progress);

// A setting of the machine's config by its key: its value; 404 when there is no such key.
const cfg = key => '/config/' + encodeURIComponent(key);

export const listConfig = () => req('/config').then(r => r.json());
export const setConfig = (key, value) => req(cfg(key), { method: 'PUT', body: String(value) });
export const resetConfig = key => req(cfg(key), { method: 'DELETE' });

// A file's address for the browser to save it.
export const fileUrl = path => fs(path);

// A path as one word of a shell command: the shell splits at spaces and knows no quotes, so
// MakeraStudio's stand-ins go for the characters it would take apart or act on.
export const shellArg = s => s.replace(/ /g, '\x01').replace(/\?/g, '\x02')
  .replace(/\*/g, '\x03').replace(/!/g, '\x04').replace(/~/g, '\x05');

export const deleteFile = path => req(fs(path), { method: 'DELETE' }).then(() => {});
export const makeDir = path => req(fs(path + '/'), { method: 'PUT' }, 201).then(() => {});
export const moveFile = (from, to) => req(fs(from), { method: 'POST', body: to }).then(() => {});
