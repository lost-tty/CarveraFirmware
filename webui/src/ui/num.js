// Numeric input that keeps a local text draft while focused so 5 Hz status re-renders
// never overwrite mid-keystroke edits (or snap an empty field to 0 while backspacing).
import { h } from 'preact';
import { useState } from 'preact/hooks';

export function NumInput({ value, onChange, cls = '', ...rest }) {
  const [draft, setDraft] = useState(null);
  return h('input', {
    ...rest,
    class: ('num ' + cls).trim(),
    type: 'number',
    value: draft !== null ? draft : value,
    onFocus: e => setDraft(e.target.value),
    onInput: e => {
      if (document.activeElement === e.target) setDraft(e.target.value);
      const n = parseFloat(e.target.value);
      if (Number.isFinite(n)) onChange(n);
    },
    onBlur: e => {
      const n = parseFloat(e.target.value);
      if (Number.isFinite(n)) onChange(n);
      setDraft(null);
    },
  });
}
