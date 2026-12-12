// The firmware's web routes (webserver.md): one event stream that carries everything the
// machine says, typed as its frames are, and posts for what the page says. The stream
// reconnects by itself while the machine is away; the page keeps what it had.
import { S, update, log } from './store.js';
import { parseJob, parseStatus } from './parse.js';

const STALE_MS = 3000;            // no word for this long while up: the machine is gone

let heard = 0;
let lastTempAt = 0;
let ws = null;
const ups = [];

// `fn` each time the machine is there again
export const whenUp = fn => ups.push(fn);

function up() {
  if (S.link === 'up') return;
  update(s => { s.link = 'up'; s.err = ''; s.msg = ''; });
  ups.forEach(fn => fn());
}

function heads(text) {
  const job = parseJob(text);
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
    const parsed = parseStatus(d);
    const p = parsed.fields.P;
    const pct = p ? +p.split(',')[1] : null;
    const sv = (parsed.fields.S || '').split(',');
    const temp = sv.length >= 5 ? parseFloat(sv[4]) : NaN;
    const now = Date.now();
    const pushTemp = Number.isFinite(temp) && (S.tempHist.length === 0 || now - lastTempAt >= 15000);
    if (pushTemp) lastTempAt = now;
    const prevState = parseStatus(S.status || '').state;
    const wasAlarm = /^Alarm/.test(prevState);
    const isAlarm = /^Alarm/.test(parsed.state);
    const isPaused = /^Pause/.test(parsed.state);
    const isJog = /^Jog/.test(parsed.state);
    update(s => {
      s.status = d;
      if (pct != null && !isNaN(pct)) s.percent = pct;
      if (pushTemp) {
        s.tempHist = [...s.tempHist.slice(-19), temp];
      }
      if (wasAlarm !== isAlarm) s.err = '';
      if (!isPaused && !isJog && s.msg) s.msg = '';
    }, 'status');
  } else if (type === 'modal') {
    const changed = !!S.modal && S.modal !== d;
    update(s => { s.modal = d; }, 'modal');
    if (changed) askKeepout();
  } else if (type === 'atc') {
    const m = d.match(/\bclamp\s+(clamped|loosed|unhomed)\b/);
    if (m) update(s => { s.clamp = m[1]; });
  } else if (type === 'msg') {
    update(s => { s.msg = d.trim(); });
  } else if (type === 'job') {
    heads(d);
  } else if (type === 'info') {
    for (const l of d.split('\n')) {
      const line = l.replace(/\r$/, '');
      if (!line) continue;
      log(line);
      const prb = line.match(/^\[PRB:([-.\d]+),([-.\d]+),([-.\d]+):1\]/);
      if (prb) update(s => { s.lastProbe = { x: +prb[1], y: +prb[2], z: +prb[3], seq: (s.lastProbe ? s.lastProbe.seq : 0) + 1 }; });
      if (/^error:/i.test(line)) update(s => { s.err = line.replace(/^error:\s*/i, ''); s.wantJob = ''; });
    }
  } else if (type === 'lost') {
    const n = parseInt(d, 10);
    if (n > 0) log(`[dropped ${n} console chunk${n === 1 ? '' : 's'}]`);
  } else if (type === 'diag') {
    update(s => { s.diag = d; });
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
      update(s => { s.link = 'down'; s.err = ''; s.msg = ''; });
      if (!retry) retry = setTimeout(() => { retry = 0; open(); }, 1000);
    };
    sock.onerror = () => sock.close();
  }
  open();
  // the machine pushes at least once a second while watched
  setInterval(() => {
    if (S.link === 'up' && Date.now() - heard > STALE_MS) {
      update(s => { s.link = 'down'; s.err = ''; s.msg = ''; });
      if (ws && ws.readyState === WebSocket.OPEN) ws.close();
    }
  }, 1000);
}

export function askKeepout() {
  return fetch('/cmd/get?keepout')
    .then(r => { if (!r.ok) throw new Error(r.status); return r.text(); })
    .then(t => {
      let enabled = true, reach = 0;
      const zones = [];
      for (const raw of t.split('\n')) {
        const line = raw.replace(/\r$/, '');
        const hm = line.match(/^\[G22:(\d+),reach:([^\]]+)\]$/);
        if (hm) { enabled = hm[1] !== '0'; reach = parseFloat(hm[2]) || 0; continue; }
        const zm = line.match(/^\[G22\.([1-4]):([^\]]+)\]$/);
        if (!zm) continue;
        const n = zm[2].split(',').map(parseFloat);
        zones.push({
          n: +zm[1],
          x_min: Number.isFinite(n[0]) ? n[0] : undefined,
          x_max: Number.isFinite(n[1]) ? n[1] : undefined,
          y_min: Number.isFinite(n[2]) ? n[2] : undefined,
          y_max: Number.isFinite(n[3]) ? n[3] : undefined,
          z_min: Number.isFinite(n[4]) ? n[4] : undefined,
          z_max: Number.isFinite(n[5]) ? n[5] : undefined,
        });
      }
      update(s => { s.keepout = { enabled, reach, zones }; }, 'keepout');
    })
    .catch(e => log('Keepout query failed: ' + e.message));
}

export function askTemp() {
  return fetch('/cmd/get?temp%20history')
    .then(r => { if (!r.ok) throw new Error(r.status); return r.text(); })
    .then(t => {
      const [, w, m, list] = t.trim().split(/\s+/);
      const warn = +w, max = +m;
      if (!Number.isFinite(warn) || !Number.isFinite(max)) return;
      lastTempAt = Date.now();
      update(s => {
        s.tempWarn = warn;
        s.tempMax = max;
        if (list) s.tempHist = list.split(',').map(Number).filter(Number.isFinite).slice(-20);
      });
    })
    .catch(e => log('Temp history failed: ' + e.message));
}

function post(path, body) {
  return fetch(path, { method: 'POST', body }).then(r => {
    if (!r.ok) throw new Error(r.status);
    return r;
  });
}

// A console line, as typed: its output comes back on the stream. `shown` is what the log
// says of it, when the line itself carries the shell's stand-ins.
export function send(line, quiet, shown = line) {
  if (!quiet) {
    if (S.err) update(s => { s.err = ''; });
    log('> ' + shown);
  }
  if (/^\s*G2[23]\b/i.test(line)) setTimeout(askKeepout, 250);
  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(line);
    return Promise.resolve();
  }
  return post('/cmd', line).catch(() => log('Disconnected: ' + line));
}

// The realtime characters act at once: ? ! ~ and ^X
export function realtime(ch, words) {
  log(words);
  if (/^\s*G2[23]\b/i.test(line)) setTimeout(askKeepout, 250);
  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(ch);
    return Promise.resolve();
  }
  return post('/cmd', ch).catch(() => log('Disconnected'));
}

// The machine's files under /fs by their own paths ("/sd/gcodes/part.nc", "/macros/"): a
// file's text, a folder's entries, one written, one removed. 409: the file is being played.
const fs = path => '/fs' + path.split('/').map(encodeURIComponent).join('/');

async function asked(r, want) {
  if (r.status === want) return r;
  throw new Error(r.status === 409 ? 'In use' : `${r.status}`);
}

export async function fetchFile(path, signal) {
  return (await asked(await fetch(fs(path), signal ? { signal } : undefined), 200)).text();
}

export async function listDir(dir) {
  return (await asked(await fetch(fs(dir === '/' ? '/' : dir + '/')), 200)).text();
}

// A file written, its progress told as a share of its bytes; XMLHttpRequest, since fetch
// says nothing while a body goes out.
export function putFile(path, body, progress) {
  return new Promise((resolve, reject) => {
    const x = new XMLHttpRequest();
    x.open('PUT', fs(path));
    x.upload.onprogress = e => progress && e.lengthComputable && progress(e.loaded / e.total);
    x.onload = () => (x.status === 201 ? resolve()
                      : reject(new Error(x.status === 409 ? 'In use' : `${x.status}`)));
    x.onerror = () => reject(new Error('Disconnected'));
    x.send(body);
  });
}

// A setting of the machine's config by its key: its value; 404 when there is no such key.
const cfg = key => '/config/' + encodeURIComponent(key);

export async function listConfig() {
  return (await asked(await fetch('/config'), 200)).text();
}

export async function getConfig(key) {
  return (await asked(await fetch(cfg(key)), 200)).text().then(t => t.trim());
}

export async function setConfig(key, value) {
  await asked(await fetch(cfg(key), { method: 'PUT', body: String(value) }), 200);
}

export async function resetConfig(key) {
  await asked(await fetch(cfg(key), { method: 'DELETE' }), 200);
}

// A file's address for the browser to save it.
export const fileUrl = path => fs(path);

// A path as one word of a shell command: the shell splits at spaces and knows no quotes, so
// MakeraStudio's stand-ins go for the characters it would take apart or act on.
export const shellArg = s => s.replace(/ /g, '\x01').replace(/\?/g, '\x02')
  .replace(/\*/g, '\x03').replace(/!/g, '\x04').replace(/~/g, '\x05');

export async function deleteFile(path) {
  await asked(await fetch(fs(path), { method: 'DELETE' }), 200);
}

export async function makeDir(path) {
  await asked(await fetch(fs(path + '/'), { method: 'PUT' }), 201);
}

export async function moveFile(from, to) {
  await asked(await fetch(fs(from), { method: 'POST', body: to }), 200);
}
