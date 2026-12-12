// Standalone 2D/3D G-code toolpath preview mounted on the shared WebGL viewport.
import { h } from 'preact';
import { useEffect, useRef, useState } from 'preact/hooks';
import { useViewport } from '../scene/viewport.js';
import { boxLines } from '../scene/gl.js';
import { screen } from '../scene/math.js';

const CUT = [0.25, 0.72, 1, 1], RAPID = [0.75, 0.78, 0.85, 0.32];
const BOX = [0.36, 0.58, 0.90, 0.45];
const AX = [[1, 0.42, 0.46, 1], [0.46, 0.82, 0.48, 1], [0.40, 0.68, 1, 1]];

function buildBuffers(r, tp) {
  const { points: p, cuts } = tp;
  const cutArr = [], rapArr = [];
  for (let i = 0; i < cuts.length; i++) {
    const k = i * 6, dst = cuts[i] ? cutArr : rapArr, c = cuts[i] ? CUT : RAPID;
    dst.push(p[k], p[k + 1], p[k + 2], ...c, p[k + 3], p[k + 4], p[k + 5], ...c);
  }
  const [x0, y0] = tp.lo, [x1, y1] = tp.hi;
  const e = [...boxLines(tp.lo, tp.hi, BOX)];
  const seg = (a, b, c) => e.push(a[0], a[1], a[2], ...c, b[0], b[1], b[2], ...c);
  // Marked work-origin anchor at (0, 0, 0): RGB triad + amber ring
  const L = Math.max(4, Math.min(25, Math.max(x1 - x0, y1 - y0) * 0.12));
  seg([0, 0, 0], [L, 0, 0], AX[0]);
  seg([0, 0, 0], [0, L, 0], AX[1]);
  seg([0, 0, 0], [0, 0, L], AX[2]);
  const aCol = [0.95, 0.76, 0.35, 1], R = L * 0.28, N = 16;
  for (let i = 0; i < N; i++) {
    const a0 = i / N * Math.PI * 2, a1 = (i + 1) / N * Math.PI * 2;
    seg([R * Math.cos(a0), R * Math.sin(a0), 0], [R * Math.cos(a1), R * Math.sin(a1), 0], aCol);
  }
  return {
    rapids: r.buffer(new Float32Array(rapArr), false),
    cuts: r.buffer(new Float32Array(cutArr), false),
    guides: r.buffer(new Float32Array(e), false),
  };
}

export function PathView({ tp }) {
  const [mode, setMode] = useState('3d');
  const bufRef = useRef(null);
  const vp = useViewport({ initial: { target: [0, 0, 0], yaw: -35, pitch: 35, scale: 0.5 }, mode });

  useEffect(() => {
    if (vp.gl.current && tp) bufRef.current = buildBuffers(vp.gl.current, tp);
  }, [tp, vp.gl.current]);

  useEffect(() => {
    if (!tp || !vp.size.w || !vp.size.h) return;
    vp.fitBox(
      Math.min(tp.lo[0], 0), Math.min(tp.lo[1], 0), Math.min(tp.lo[2], 0),
      Math.max(tp.hi[0], 0), Math.max(tp.hi[1], 0), Math.max(tp.hi[2], 0),
      mode === '3d' ? 1.45 : 1.18,
    );
  }, [tp, mode, vp.size.w > 0]);

  useEffect(() => {
    const b = bufRef.current;
    if (b) vp.draw([{ b: b.guides }, { b: b.rapids }, { b: b.cuts }]);
  }, [vp.cam, mode, vp.size.w, vp.size.h, tp]);

  const orig = screen(vp.mx, [0, 0, 0], vp.size.w, vp.size.h);

  return h('div', { class: 'pv-3d', ref: vp.wrap },
    h('canvas', { ref: vp.canvas, class: 'pv-canvas', ...vp.bind }),
    orig && h('span', { class: 'pv-orig', style: `left:${orig[0]}px;top:${orig[1]}px` }, '0,0'),
    h('div', { class: 'view-seg pv-mode' },
      h('button', { class: mode === '2d' ? 'on' : '', onClick: () => setMode('2d') }, '2D'),
      h('button', { class: mode === '3d' ? 'on' : '', onClick: () => setMode('3d') }, '3D')),
    h('span', { class: 'pv-dims' },
      `X [${tp.lo[0].toFixed(1)}, ${tp.hi[0].toFixed(1)}]  Y [${tp.lo[1].toFixed(1)}, ${tp.hi[1].toFixed(1)}]  Z [${tp.lo[2].toFixed(1)}, ${tp.hi[2].toFixed(1)}]`));
}
