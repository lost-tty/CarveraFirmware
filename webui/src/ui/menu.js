// A menu where the pointer was, its entries a label, whether it applies, and what it does;
// a click anywhere else closes it.
import { h } from 'preact';
import { update, useStore } from '../store.js';

export function openMenu(e, items) {
  e.preventDefault();
  update(s => { s.menu = { x: e.clientX, y: e.clientY, items }; });
}

const close = () => update(s => { s.menu = null; });

export function Menu() {
  const s = useStore();
  const m = s.menu;
  if (!m) return null;
  return h('div', { class: 'veil clear', onPointerDown: close, onContextMenu: e => {
    e.preventDefault();
    close();
  } },
    h('div', { class: 'menu', style: `left:${m.x}px;top:${m.y}px`,
               onPointerDown: e => e.stopPropagation() },
      m.items.map(([label, on, act]) => h('button', {
        disabled: !on, onClick: () => { close(); act(); },
      }, label))));
}
