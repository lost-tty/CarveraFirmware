// A card file to and from the machine over its console, as MakeraStudio and upload.py move
// them (sim/main/FrameLink.cpp): each on a session of its own.
//
// Download: "download <path>"; the firmware hashes the file and sends FILE_MD5, the page
// answers FILE_VIEW, the firmware the packet count; each FILE_DATA asked for by its number
// comes back with it; FILE_END both ways, then "Info: Download success".
// Upload: FILE_START "upload <path>" and FILE_MD5 of the data; the firmware asks for the
// packet count and size (FILE_VIEW) and then, by number, for windows of packets; "Info:
// upload success" or "Upload failed for file" ends it.
import { connect } from 'net';
import { createHash } from 'crypto';
import { encode, Unframer, T } from './frame.mjs';

const PACKET = 8192, WINDOW = 4;      // upload.py's
const QUIET_MS = 60000;               // the firmware hashes a large file before answering

const seq = n => Buffer.from([n >>> 24, n >> 16 & 255, n >> 8 & 255, n & 255]);
const be32 = (p, at) => (p[at] << 24 | p[at + 1] << 16 | p[at + 2] << 8 | p[at + 3]) >>> 0;

function session(host, port, onFrame) {
  return new Promise((resolve, reject) => {
    const sock = connect(port, host);
    let timer = 0;
    const done = (err, value) => {
      clearTimeout(timer);
      sock.destroy();
      if (err) reject(err);
      else resolve(value);
    };
    const quiet = () => {
      clearTimeout(timer);
      timer = setTimeout(() => done(new Error('the machine stopped answering')), QUIET_MS);
    };
    const un = new Unframer((type, payload) => {
      quiet();
      onFrame(type, payload, b => sock.write(b), done);
    });
    sock.on('connect', () => {
      quiet();
      onFrame(null, null, b => sock.write(b), done);
    });
    sock.on('data', d => un.push(d));
    sock.on('error', e => done(e));
  });
}

export function download(host, port, path) {
  const parts = [];
  let total = 0, next = 1;
  return session(host, port, (type, p, write, done) => {
    if (type === null) return write(encode(T.CTRL_MULTI, 'download ' + path));
    if (type === T.FILE_CAN) return done(new Error('the firmware would not send ' + path));
    if (type === T.FILE_MD5) return write(encode(T.FILE_VIEW, 'ok\r\n'));
    if (type === T.FILE_VIEW && p.length >= 6) {
      total = be32(p, 0);
      return write(total ? encode(T.FILE_DATA, seq(1)) : encode(T.FILE_END, 'ok\r\n'));
    }
    if (type === T.FILE_DATA && p.length >= 4 && be32(p, 0) === next) {
      parts.push(p.subarray(4));
      return write(next++ === total ? encode(T.FILE_END, 'ok\r\n')
                                    : encode(T.FILE_DATA, seq(next)));
    }
    if (type === T.INFO && p.toString('latin1').startsWith('Info: Download success'))
      done(null, Buffer.concat(parts));
  });
}

export function upload(host, port, path, data) {
  const total = Math.ceil(data.length / PACKET);
  const md5 = createHash('md5').update(data).digest('hex');
  let sent = 0, asked = 0;
  const packet = n => encode(T.FILE_DATA,
                            Buffer.concat([seq(n), data.subarray((n - 1) * PACKET, n * PACKET)]));
  return session(host, port, (type, p, write, done) => {
    if (type === null) {
      write(encode(T.FILE_START, 'upload ' + path));
      return write(encode(T.FILE_MD5, md5));
    }
    if (type === T.FILE_CAN) return done(new Error('the firmware refused ' + path));
    if (type === T.FILE_MD5) return write(encode(T.FILE_MD5, md5));
    if (type === T.FILE_VIEW) {
      const view = Buffer.concat([seq(total), Buffer.from([PACKET >> 8, PACKET & 255])]);
      return write(encode(T.FILE_VIEW, view));
    }
    if (type === T.FILE_DATA && p.length >= 4) {
      const n = be32(p, 0);
      if (n <= asked) sent = n - 1;      // asked again: from there again
      asked = n;
      while (sent < Math.min(n + WINDOW - 1, total)) write(packet(++sent));
      return;
    }
    const text = type === T.INFO ? p.toString('latin1') : '';
    if (text.startsWith('Info: upload success')) done(null);
    else if (text.startsWith('Upload failed for file')) done(new Error(text.trim()));
  });
}
