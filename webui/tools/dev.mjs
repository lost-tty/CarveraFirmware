// For building the page before the firmware serves it: the routes of webserver.md on the
// host, played over the console a machine (or the simulator) offers on its port 2222, in
// Makera frames as MakeraStudio speaks them. The page cannot tell the difference.
//
//   node tools/dev.mjs [--machine 127.0.0.1:2222] [--port 8080]
//
// Or, against firmware that serves the routes itself but not yet the page, only the page from
// here and everything else passed through as it is:
//
//   node tools/dev.mjs --http 127.0.0.1:8000 [--port 8080]
//
// The page from dist/web, gzipped as the firmware sends it. /fs/...: a file by the console's
// file transfer (tools/transfer.mjs), a folder's entries by "ls -s", a delete by "rm".
// /config/...: by "config get", "config set", "config reset" and "config list".
import { createServer, request } from 'http';
import { connect } from 'net';
import { readFileSync, existsSync } from 'fs';
import { encode, Unframer, T } from './frame.mjs';
import { download, upload } from './transfer.mjs';

const arg = (name, fallback) => {
  const i = process.argv.indexOf(name);
  return i > 0 ? process.argv[i + 1] : fallback;
};
const [HOST, MPORT] = arg('--machine', '127.0.0.1:2222').split(':');
const PORT = +arg('--port', 8080);
const HTTP = arg('--http', '');

const EVENT = { [T.STATUS]: 'status', [T.INFO]: 'info', [T.LOAD_INFO]: 'load',
                [T.LOAD_FINISH]: 'load-end', [T.LOAD_ERROR]: 'load-error', [T.JOB]: 'job',
                [T.MODAL]: 'modal', [T.ATC]: 'atc', [T.MSG]: 'msg', [T.DIAG]: 'diag' };
const REALTIME = new Set(['?', '!', '~', '*', '\x18']);

// the web console: one session that watches, its output to every event stream
const listeners = new Set();
let session = null;
function open() {
  if (HTTP) return;
  const sock = connect(+MPORT, HOST);
  const un = new Unframer((type, payload) => {
    const name = EVENT[type];
    if (!name) return;
    const data = payload.toString('latin1').replace(/\r/g, '').replace(/\n$/, '');
    const rec = `event: ${name}\n` + data.split('\n').map(l => `data: ${l}\n`).join('') + '\n';
    for (const res of listeners) res.write(rec);
  });
  sock.on('connect', () => {
    session = sock;
    sock.write(encode(T.CTRL_MULTI, 'watch on'));
    console.log(`[dev] the machine at ${HOST}:${MPORT} is there`);
  });
  sock.on('data', d => un.push(d));
  sock.on('error', () => {});
  sock.on('close', () => {
    if (session === sock) console.log('[dev] the machine is gone; trying again');
    session = null;
    for (const res of listeners) res.end();      // the page sees the stream drop
    listeners.clear();
    setTimeout(open, 1000);
  });
}
open();

function line(text) {
  if (text.length === 1 && REALTIME.has(text)) return encode(T.CTRL_SINGLE, text);
  return encode(T.CTRL_MULTI, text);
}

// A command's output on a session of its own, done once it falls silent: {status, body,
// frames}, the status by its first frame as the firmware's /cmd/<name> decides it.
function command(text) {
  return new Promise(resolve => {
    const sock = connect(+MPORT, HOST);
    const out = [], frames = [];
    let status = 0, quiet = 0;
    const finish = () => {
      clearTimeout(quiet);
      sock.destroy();
      resolve({ status: status || 200, body: Buffer.concat(out), frames });
    };
    const un = new Unframer((type, payload) => {
      if (type === T.STATUS || type === T.JOB || type === T.MODAL || type === T.ATC || type === T.MSG) return;
      if (!status) status = type === T.LOAD_ERROR ? 404
                          : payload.toString('latin1').startsWith('error:') ? 400 : 200;
      out.push(payload);
      frames.push({ type, payload });
      clearTimeout(quiet);
      quiet = setTimeout(finish, 300);
    });
    sock.on('connect', () => {
      sock.write(encode(T.CTRL_MULTI, text));
      quiet = setTimeout(finish, 3000);
    });
    sock.on('data', d => un.push(d));
    sock.on('error', () => resolve({ status: 503, body: Buffer.alloc(0), frames: [] }));
  });
}

const reply = (res, status, body = '', type = 'text/plain') => {
  res.writeHead(status, { 'Content-Type': type, 'Cache-Control': 'no-cache' });
  res.end(body);
};

// "ls -s" has "name[/] size yyyymmddhhmmss" a line in its LOAD_INFO frames, its month counted
// from 0, and ends with a LOAD_FINISH that is no entry; GET /fs/<dir>/ has
// "type<TAB>size<TAB>ISO time<TAB>name"
function tabbed(frames) {
  const iso = s => {
    const n = i => s.slice(i, i + 2);
    const month = String(+s.slice(4, 6) + 1).padStart(2, '0');
    return `${s.slice(0, 4)}-${month}-${n(6)}T${n(8)}:${n(10)}:${n(12)}`;
  };
  const text = Buffer.concat(frames.filter(f => f.type === T.LOAD_INFO).map(f => f.payload));
  return text.toString('latin1').split('\n').map(l => l.replace(/\r$/, ''))
    .map(l => l.match(/^(.*?)(\/?) (\d+) (\d{14})$/)).filter(Boolean)
    .map(m => [m[2] ? 'd' : 'f', m[3], iso(m[4]), m[1]].join('\t') + '\n').join('');
}

function files(req, res, path) {
  if (req.method === 'GET' && path.endsWith('/')) {
    const dir = path.length > 1 ? path.slice(0, -1) : '/';
    command('ls -s ' + dir).then(r => (r.status === 200 ? reply(res, 200, tabbed(r.frames))
                                                        : reply(res, 404, r.body)));
  } else if (req.method === 'GET') {
    download(HOST, +MPORT, path).then(data => reply(res, 200, data, 'application/octet-stream'),
                                      e => reply(res, 404, e.message));
  } else if (req.method === 'PUT') {
    const body = [];
    req.on('data', d => body.push(d));
    req.on('end', () => upload(HOST, +MPORT, path, Buffer.concat(body))
      .then(() => reply(res, 201), e => reply(res, 500, e.message)));
  } else if (req.method === 'DELETE') {
    command('rm ' + path).then(r => reply(res, r.status, r.body));
  } else {
    reply(res, 405);
  }
}

const TYPES = { html: 'text/html', js: 'text/javascript', css: 'text/css' };

// A request to the firmware's own routes, its answer streamed back as it comes: only the
// headers the firmware reads go on, and when the page goes, so does the connection, since the
// firmware has a few peers and would keep a stream nobody reads.
const PASSED = ['accept', 'content-length', 'content-type', 'if-none-match', 'expect'];

function pass(req, res) {
  const [host, port] = HTTP.split(':');
  const headers = { Connection: 'close' };
  for (const k of PASSED) if (req.headers[k] != null) headers[k] = req.headers[k];
  const out = request({ host, port: +port || 80, path: req.url, method: req.method, headers },
                      r => {
    res.writeHead(r.statusCode, r.headers);
    r.pipe(res);
  });
  out.on('error', e => res.headersSent ? res.end() : reply(res, 502, e.message));
  res.on('close', () => out.destroy());
  req.pipe(out);
}

// GET /config/<key>: "value\n", 404 for no such key; PUT: the body as the value, 400 refused;
// DELETE: back to the compiled default; GET /config/?prefix=: "key = value" a line
function settings(req, res, key, url) {
  const run = text => command(text).then(r => {
    const out = r.body.toString('latin1');
    return { out, bad: r.status !== 200 || /^error|not in config|could not/m.test(out) };
  });
  if (req.method === 'GET' && !key) {
    run('config list ' + (url.searchParams.get('prefix') || '')).then(r => reply(res, 200, r.out));
  } else if (req.method === 'GET') {
    run('config get ' + key).then(r => {
      const m = r.out.match(/^\S+ = (.*?)(?: \(default: .*\))?\r?$/m);
      reply(res, m && !r.bad ? 200 : 404, m ? m[1] + '\n' : '');
    });
  } else if (req.method === 'PUT') {
    const body = [];
    req.on('data', d => body.push(d));
    req.on('end', () => {
      const value = Buffer.concat(body).toString('latin1').trim();
      if (!value) return reply(res, 400);
      run(`config set ${key} ${value}`).then(r => reply(res, r.bad ? 400 : 200));
    });
  } else if (req.method === 'DELETE') {
    run('config reset ' + key).then(r => reply(res, r.bad ? 404 : 200));
  } else {
    reply(res, 405);
  }
}

createServer((req, res) => {
  const url = new URL(req.url, 'http://x');
  const path = decodeURIComponent(url.pathname);
  if (HTTP && /^\/(events|cmd|fs|config)(\/|$)/.test(path)) return pass(req, res);
  if (path.startsWith('/config/')) return settings(req, res, path.slice(8), url);
  if (path === '/events' && req.method === 'GET') {
    if (!session) {
      res.writeHead(503, { 'Retry-After': '1' });
      return res.end();
    }
    res.writeHead(200, { 'Content-Type': 'text/event-stream', 'Cache-Control': 'no-cache' });
    res.write('retry: 1000\n\n');
    listeners.add(res);
    req.on('close', () => listeners.delete(res));
    return;
  }
  // help reads, so it is a GET, what to help with as the query
  if (path === '/cmd/help' && req.method === 'GET') {
    const what = decodeURIComponent(url.search.slice(1));
    command('help' + (what ? ' ' + what : '')).then(r => reply(res, r.status, r.body));
    return;
  }
  if (path.startsWith('/cmd')) {
    if (req.method !== 'POST') {
      res.writeHead(405);
      return res.end();
    }
    const body = [];
    req.on('data', d => body.push(d));
    req.on('end', () => {
      const text = Buffer.concat(body).toString('latin1');
      if (path === '/cmd') {
        if (!session) {
          res.writeHead(503, { 'Retry-After': '1' });
          return res.end();
        }
        session.write(line(text));
        res.writeHead(202);
        return res.end();
      }
      command(path.slice(5) + (text ? ' ' + text : '')).then(r => reply(res, r.status, r.body));
    });
    return;
  }
  if (path.startsWith('/fs/')) return files(req, res, path.slice(3));
  const name = path === '/' ? 'index.html' : path.slice(1);
  const file = `dist/web/${name}.gz`;
  if (!/^[\w.-]+$/.test(name) || !existsSync(file)) {
    res.writeHead(404);
    return res.end();
  }
  res.writeHead(200, { 'Content-Type': TYPES[name.split('.').pop()] || 'application/octet-stream',
                       'Content-Encoding': 'gzip', 'Cache-Control': 'no-cache' });
  res.end(readFileSync(file));
}).listen(PORT, () => console.log(`[dev] http://localhost:${PORT}` +
                                  (HTTP ? `, the machine's routes from ${HTTP}` : '')));
