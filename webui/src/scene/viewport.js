// Reusable orthographic 2D/3D WebGL viewport: owns renderer lifecycle, ResizeObserver,
// DPR sizing, camera state (controlled or local), orbit/pan/cursor-zoom, and fitBox().
import { useEffect, useRef, useState } from 'preact/hooks';
import { renderer } from './gl.js';
import { matrices } from './math.js';

export function useViewport({ cam: extCam, setCam: extSet, initial, mode, onHover, onClick }) {
  const wrap = useRef(null), canvas = useRef(null), gl = useRef(null), drag = useRef(null);
  const [size, setSize] = useState({ w: 400, h: 300 });
  const [ownCam, setOwnCam] = useState(initial);
  const cam = extCam || ownCam;
  const setCam = extSet || setOwnCam;

  useEffect(() => {
    const cv = canvas.current, el = wrap.current || cv;
    if (!cv || !el) return;
    const r = renderer(cv);
    gl.current = r;
    const ro = new ResizeObserver(() => setSize({ w: el.clientWidth, h: el.clientHeight }));
    ro.observe(el);
    setSize({ w: el.clientWidth, h: el.clientHeight });
    return () => { ro.disconnect(); r && r.destroy(); gl.current = null; };
  }, []);

  const viewCam = mode === '2d' ? { ...cam, yaw: 0, pitch: 89.9 } : cam;
  const mx = matrices(viewCam, size.w, size.h);

  const draw = draws => {
    const r = gl.current, cv = canvas.current;
    if (!r || !cv || !size.w || !size.h) return;
    const dpr = devicePixelRatio || 1;
    const pw = Math.round(size.w * dpr), ph = Math.round(size.h * dpr);
    if (cv.width !== pw || cv.height !== ph) { cv.width = pw; cv.height = ph; }
    r.frame(mx.mvp, pw, ph, draws);
  };

  const fitBox = (x0, y0, z0, x1, y1, z1, pad = 1.25) => {
    const wMm = Math.max(10, x1 - x0), hMm = Math.max(10, y1 - y0);
    setCam({
      ...cam,
      target: [(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2],
      scale: Math.max(wMm * pad / Math.max(1, size.w), hMm * pad / Math.max(1, size.h)),
    });
  };

  const local = e => {
    const rc = canvas.current.getBoundingClientRect();
    return [e.clientX - rc.left, e.clientY - rc.top];
  };

  const bind = {
    onPointerDown: e => {
      e.currentTarget.setPointerCapture(e.pointerId);
      drag.current = { p: local(e), moved: false, pan: mode === '2d' || e.button !== 0 || e.shiftKey };
    },
    onPointerMove: e => {
      const d = drag.current;
      if (!d) {
        if (onHover) { const [px, py] = local(e); onHover(px, py); }
        return;
      }
      const p = local(e), dx = p[0] - d.p[0], dy = p[1] - d.p[1];
      if (Math.abs(dx) + Math.abs(dy) > 3) { d.moved = true; if (onHover) onHover(null); }
      if (!d.moved) return;
      d.p = p;
      if (d.pan) {
        const m0 = matrices(viewCam, size.w, size.h);
        const t = cam.target.map((v, k) => v - (m0.right[k] * dx - m0.up[k] * dy) * cam.scale);
        setCam({ ...cam, target: t });
      } else {
        setCam({ ...cam, yaw: cam.yaw + dx * 0.3,
                 pitch: Math.max(-5, Math.min(89.9, cam.pitch + dy * 0.3)) });
      }
    },
    onPointerUp: e => {
      const d = drag.current;
      drag.current = null;
      if (!d || d.moved || (mode === '3d' && d.pan) || !onClick) return;
      const [px, py] = local(e);
      onClick(e, px, py);
    },
    onWheel: e => {
      e.preventDefault();
      const [px, py] = local(e);
      const m0 = matrices(viewCam, size.w, size.h);
      const k = Math.pow(1.1, e.deltaY / 100), sc = Math.max(0.005, Math.min(5, cam.scale * k));
      const ox = (px - size.w / 2) * (cam.scale - sc), oy = (size.h / 2 - py) * (cam.scale - sc);
      const t = cam.target.map((v, j) => v + m0.right[j] * ox + m0.up[j] * oy);
      setCam({ ...cam, target: t, scale: sc });
    },
    onContextMenu: e => e.preventDefault(),
  };

  return { wrap, canvas, gl, size, cam, setCam, viewCam, mx, fitBox, draw, bind };
}
