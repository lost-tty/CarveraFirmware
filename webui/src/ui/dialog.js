// Shared modal backdrop + Esc-to-close wrapper, plus the confirmation dialog.
import { h } from 'preact';
import { useEffect, useRef } from 'preact/hooks';
import { update, useStore } from '../store.js';

export function Modal({ cls, onClose, children }) {
  const ref = useRef(onClose);
  ref.current = onClose;
  useEffect(() => {
    const onKey = e => { if (e.key === 'Escape') { e.stopPropagation(); ref.current(); } };
    document.addEventListener('keydown', onKey);
    return () => document.removeEventListener('keydown', onKey);
  }, []);
  return h('div', { class: 'veil', onPointerDown: onClose },
    h('div', { class: cls ? 'dialog ' + cls : 'dialog', onPointerDown: e => e.stopPropagation() },
      children));
}

export function ask(words, act, label) {
  update(s => { s.asking = { words, act, label }; });
}

const close = () => update(s => { s.asking = null; });

export function Dialog() {
  const s = useStore();
  const a = s.asking;
  if (!a) return null;
  return h(Modal, { onClose: close },
    [].concat(a.words).map(w => h('p', null, w)),
    h('div', { class: 'row' },
      h('button', { class: 'tint orange', onClick: () => { close(); a.act(); } }, a.label),
      h('button', { onClick: close }, 'Cancel')));
}
