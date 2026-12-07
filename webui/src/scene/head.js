// Decodes the Carvera C1 Spindle+Laser head mesh served as raw binary /head.bin
// (packed in web.cpio as head.bin.gz: 1B nv, nv int8 x, nv int8 y, nv uint8 z, uint8 tri indices).
let cached = null;

function decodeHead(buf, col = [0.42, 0.45, 0.50, 1]) {
  const u8 = new Uint8Array(buf);
  const i8 = new Int8Array(buf);
  const nv = u8[0];
  const ox = 1, oy = 1 + nv, oz = 1 + nv * 2, oi = 1 + nv * 3;
  const nTris = ((u8.length - oi) / 3) | 0;
  const out = new Float32Array(nTris * 30);
  let o = 0;
  const put = (x, y, z, nx, ny, nz) => {
    out[o++] = x; out[o++] = y; out[o++] = z;
    out[o++] = nx; out[o++] = ny; out[o++] = nz;
    out[o++] = col[0]; out[o++] = col[1]; out[o++] = col[2]; out[o++] = col[3];
  };
  for (let t = 0; t < nTris; t++) {
    const a = u8[oi + t * 3], b = u8[oi + t * 3 + 1], c = u8[oi + t * 3 + 2];
    const ax = i8[ox + a], ay = i8[oy + a], az = u8[oz + a];
    const bx = i8[ox + b], by = i8[oy + b], bz = u8[oz + b];
    const cx = i8[ox + c], cy = i8[oy + c], cz = u8[oz + c];
    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const inv = 1 / (Math.hypot(nx, ny, nz) || 1);
    nx *= inv; ny *= inv; nz *= inv;
    put(ax, ay, az, nx, ny, nz);
    put(bx, by, bz, nx, ny, nz);
    put(cx, cy, cz, nx, ny, nz);
  }
  return out;
}

export function loadHeadMesh(cb) {
  if (cached) { cb(cached); return; }
  fetch('/head.bin')
    .then(r => { if (!r.ok) throw new Error(r.status); return r.arrayBuffer(); })
    .then(buf => { cached = decodeHead(buf); cb(cached); })
    .catch(e => console.warn('head.bin load failed:', e));
}
