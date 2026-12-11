// src/libs/Frame.h's frames, as sim/main/FrameCodec.h has them: 86 68, length (type,
// payload, CRC), type, payload, CRC16-CCITT over length, type and payload, 55 AA.
export const T = { STATUS: 0x81, DIAG: 0x82, LOAD_INFO: 0x83, LOAD_FINISH: 0x84,
                   LOAD_ERROR: 0x85, JOB: 0x86, MODAL: 0x87, ATC: 0x88, MSG: 0x89, INFO: 0x90,
                   CTRL_SINGLE: 0xA1, CTRL_MULTI: 0xA2, FILE_START: 0xB0, FILE_MD5: 0xB1,
                   FILE_VIEW: 0xB2, FILE_DATA: 0xB3, FILE_END: 0xB4, FILE_CAN: 0xB5, FILE_RETRY: 0xB6 };

const MOST = 16384;          // a frame's length at most: a transfer's packet is 8 KiB and more

export function crc16(b) {
  let c = 0;
  for (const x of b) {
    c ^= x << 8;
    for (let i = 0; i < 8; i++) c = c & 0x8000 ? ((c << 1) ^ 0x1021) & 0xffff : (c << 1) & 0xffff;
  }
  return c;
}

// payload: bytes, or text taken byte for byte
export function encode(type, payload) {
  const p = Buffer.isBuffer(payload) ? payload : Buffer.from(payload, 'latin1');
  const len = p.length + 3;
  const body = Buffer.concat([Buffer.from([len >> 8, len & 0xff, type]), p]);
  const c = crc16(body);
  return Buffer.concat([Buffer.from([0x86, 0x68]), body, Buffer.from([c >> 8, c & 0xff, 0x55,
                                                                        0xaa])]);
}

// The frames in what arrives, each to `take` as (type, payload); a broken one is skipped.
export class Unframer {
  constructor(take) {
    this.take = take;
    this.buf = Buffer.alloc(0);
  }

  push(data) {
    this.buf = Buffer.concat([this.buf, data]);
    for (;;) {
      const at = this.buf.indexOf(Buffer.from([0x86, 0x68]));
      if (at < 0) {
        this.buf = this.buf.subarray(Math.max(0, this.buf.length - 1));
        return;
      }
      this.buf = this.buf.subarray(at);
      if (this.buf.length < 5) return;
      const len = this.buf[2] << 8 | this.buf[3];
      if (len < 3 || len > MOST) {
        this.buf = this.buf.subarray(2);
        continue;
      }
      if (this.buf.length < len + 6) return;
      const f = this.buf;
      const ok = crc16(f.subarray(2, 2 + len)) === (f[len + 2] << 8 | f[len + 3]) &&
                 f[len + 4] === 0x55 && f[len + 5] === 0xaa;
      if (ok) this.take(f[4], Buffer.from(f.subarray(5, 2 + len)));
      this.buf = this.buf.subarray(len + 6);
    }
  }
}
