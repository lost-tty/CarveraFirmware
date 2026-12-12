// Virtualized line list shared by the file preview and live program viewer.
import { h } from 'preact';
import { useEffect, useLayoutEffect, useRef, useState } from 'preact/hooks';
import { pieces } from '../gcode.js';

export const ROW = 18;

export const codeSpans = text =>
  pieces(text).map(([t, k]) => h('span', { class: 'k-' + k }, t));

export function CodeLines({
  lines, isCode = true, scrollToLine, renderRow, onWheel, onContextMenu, onPointerDown,
}) {
  const box = useRef(null);
  const [view, setView] = useState({ top: 0, h: 420 });

  useLayoutEffect(() => {
    const el = box.current;
    if (!el || !scrollToLine) return;
    const rows = el.clientHeight / ROW;
    el.scrollTop = Math.max(0, (scrollToLine - 1 - Math.floor(rows / 3)) * ROW);
  }, [scrollToLine, lines]);

  useEffect(() => {
    const el = box.current;
    if (!el) return;
    const ro = new ResizeObserver(() => setView({ top: el.scrollTop, h: el.clientHeight }));
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  const first = Math.max(0, Math.floor(view.top / ROW) - 5);
  const last = Math.min(lines.length, Math.ceil((view.top + view.h) / ROW) + 5);
  const rows = [];
  for (let i = first; i < last; i++) {
    const top = i * ROW;
    if (renderRow) {
      rows.push(renderRow(i, lines[i], top));
    } else {
      rows.push(h('div', { key: i, class: 'line', style: `top:${top}px` },
        h('span', { class: 'no' }, i + 1),
        h('span', { class: 'code' }, isCode ? codeSpans(lines[i]) : lines[i])));
    }
  }

  return h('div', {
    class: 'lines', ref: box,
    style: `--nw:${Math.max(2, String(lines.length).length)}ch`,
    onScroll: e => setView({ top: e.currentTarget.scrollTop, h: e.currentTarget.clientHeight }),
    onWheel, onContextMenu, onPointerDown,
  }, h('div', { style: `height:${lines.length * ROW}px;position:relative` }, rows));
}
