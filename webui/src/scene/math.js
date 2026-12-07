// What the view needs of 4x4 matrices, column-major as WebGL takes them, and the camera: an
// orthographic view turned about a target, `scale` mm to a pixel. Machine coordinates, Z up.

export function multiply(a, b) {
  const o = new Float32Array(16);
  for (let c = 0; c < 4; c++)
    for (let r = 0; r < 4; r++) {
      let v = 0;
      for (let k = 0; k < 4; k++) v += a[k * 4 + r] * b[c * 4 + k];
      o[c * 4 + r] = v;
    }
  return o;
}

export function apply(m, p, w = 1) {
  const o = [0, 0, 0, 0];
  for (let r = 0; r < 4; r++)
    o[r] = m[r] * p[0] + m[4 + r] * p[1] + m[8 + r] * p[2] + m[12 + r] * w;
  return o;
}

export function rotXY(x, y, deg) {
  if (!deg) return [x, y];
  const r = deg * Math.PI / 180, c = Math.cos(r), s = Math.sin(r);
  return [x * c - y * s, x * s + y * c];
}

export function rotAroundZ(mvp, ox, oy, deg) {
  if (!deg) return mvp;
  const r = deg * Math.PI / 180, c = Math.cos(r), s = Math.sin(r);
  const m = new Float32Array([
    c, s, 0, 0,
    -s, c, 0, 0,
    0, 0, 1, 0,
    ox - ox * c + oy * s, oy - ox * s - oy * c, 0, 1,
  ]);
  return multiply(mvp, m);
}

export function rotAroundX(mvp, ay, az, deg) {
  if (!deg) return mvp;
  const r = deg * Math.PI / 180, c = Math.cos(r), s = Math.sin(r);
  const m = new Float32Array([
    1, 0, 0, 0,
    0, c, s, 0,
    0, -s, c, 0,
    0, ay - ay * c + az * s, az - ay * s - az * c, 1,
  ]);
  return multiply(mvp, m);
}

const DEPTH = 4000;           // mm from the near plane to the far one

// The camera's matrices for a w by h pixel view: the view (world to eye) and the projection.
// yaw turns about Z from looking along +Y, pitch tilts down from level, both in degrees.
export function matrices(cam, w, h) {
  const ry = cam.yaw * Math.PI / 180, rp = cam.pitch * Math.PI / 180;
  // the eye's axes in machine coordinates
  const fwd = [Math.sin(ry) * Math.cos(rp), Math.cos(ry) * Math.cos(rp), -Math.sin(rp)];
  const right = [Math.cos(ry), -Math.sin(ry), 0];
  const up = [right[1] * fwd[2] - right[2] * fwd[1], right[2] * fwd[0] - right[0] * fwd[2],
              right[0] * fwd[1] - right[1] * fwd[0]];
  const t = cam.target;
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const view = new Float32Array([right[0], up[0], -fwd[0], 0, right[1], up[1], -fwd[1], 0,
                                 right[2], up[2], -fwd[2], 0, -dot(right, t), -dot(up, t),
                                 dot(fwd, t) - DEPTH / 2, 1]);
  const sx = 2 / (w * cam.scale), sy = 2 / (h * cam.scale), sz = -2 / DEPTH;
  const proj = new Float32Array([sx, 0, 0, 0, 0, sy, 0, 0, 0, 0, sz, 0, 0, 0, -1, 1]);
  return { view, proj, mvp: multiply(proj, view), fwd, right, up, target: t, scale: cam.scale };
}

// The ray under pixel (px, py) from the top left: where it starts in front and its direction.
export function ray(m, px, py, w, h) {
  const dx = (px - w / 2) * m.scale, dy = (h / 2 - py) * m.scale;
  const origin = [0, 1, 2].map(i => m.target[i] + m.right[i] * dx + m.up[i] * dy - m.fwd[i] * (DEPTH / 2));
  return { origin, dir: m.fwd };
}

// A point in machine coordinates to pixels from the top left.
export function screen(m, p, w, h) {
  const c = apply(m.mvp, p);
  return [(c[0] / c[3] + 1) / 2 * w, (1 - c[1] / c[3]) / 2 * h];
}
