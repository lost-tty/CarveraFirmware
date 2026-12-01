// A question over the page, answered or dismissed: its words and its buttons, the first the
// one that acts. One at a time.
import { h } from 'preact';
import { update, useStore } from '../store.js';

export function ask(words, act, label) {
  update(s => { s.asking = { words, act, label }; });
}

const close = () => update(s => { s.asking = null; });

export function Dialog() {
  const s = useStore();
  const a = s.asking;
  if (!a) return null;
  return h('div', { class: 'veil', onClick: close },
    h('div', { class: 'dialog', onClick: e => e.stopPropagation() },
      [].concat(a.words).map(w => h('p', null, w)),
      h('div', { class: 'row' },
        h('button', { class: 'act', onClick: () => { close(); a.act(); } }, a.label),
        h('button', { onClick: close }, 'Cancel'))));
}
