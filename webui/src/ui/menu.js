// A menu where the pointer was, its entries a label, whether it applies, and what it does;
// a click anywhere else closes it.
import { h } from 'preact';
import { update, useStore } from '../store.js';

export function openMenu(e, items, meta) {
  e.preventDefault();
  update(s => { s.menu = { x: e.clientX, y: e.clientY, items, ...meta }; });
}

const close = () => update(s => { s.menu = null; });

export function Menu() {
  const s = useStore();
  const m = s.menu;
  if (!m) return null;
  const w = 224, hEst = (m.items.length + (m.title ? 1 : 0)) * 32 + 12;
  const flipLeft = m.pickZ != null || m.x + 14 + w > innerWidth - 8;
  const rawX = flipLeft ? m.x - w - (m.pickZ != null ? 18 : 14) : m.x + (m.hit ? 14 : 0);
  const rawY = m.y + (m.hit ? 14 : 0);
  const x = Math.max(8, Math.min(rawX, Math.max(8, innerWidth - w - 8)));
  const y = Math.max(8, Math.min(rawY, Math.max(8, innerHeight - hEst - 8)));
  return h('div', { class: 'veil clear', onPointerDown: close, onContextMenu: e => {
    e.preventDefault();
    close();
  } },
    h('div', { class: 'menu', style: `left:${x}px;top:${y}px`,
               onPointerDown: e => e.stopPropagation() },
      m.title && h('div', { class: 'menu-hdr' }, m.title),
      m.items.map(([label, on, act]) => h('button', {
        disabled: !on, onClick: () => { close(); act(); },
      }, label))));
}
