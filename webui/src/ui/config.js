// Simple config editor modal backed by GET /config, PUT /config/<key>, DELETE /config/<key>.
import { h } from 'preact';
import { useEffect, useRef, useState } from 'preact/hooks';
import { update, useStore, log } from '../store.js';
import { listConfig, setConfig, resetConfig } from '../api.js';
import { Modal } from './dialog.js';

export const openConfig = () => update(s => { s.configOpen = true; });
const close = () => update(s => { s.configOpen = false; });

function ConfigRow({ item, rev, onSave, onReset }) {
  const [val, setVal] = useState(item.v);
  const [busy, setBusy] = useState(false);
  useEffect(() => { setVal(item.v); }, [item.v, rev]);

  const dirty = val !== item.v;
  const run = async fn => {
    if (busy) return;
    setBusy(true);
    try { await fn(); } finally { setBusy(false); }
  };
  const save = () => dirty && run(() => onSave(item, val));
  const onKey = e => {
    if (e.key === 'Enter') { e.preventDefault(); save(); }
    else if (e.key === 'Escape' && dirty) { e.stopPropagation(); setVal(item.v); }
  };

  return h('div', null,
    h('span', {
      class: item.d != null ? 'orange' : '',
      title: item.d != null ? `${item.k} (default: ${item.d})` : item.k,
    }, item.k, item.d != null && h('span', { class: 'dim' }, ` (default: ${item.d})`)),
    h('input', {
      type: 'text', value: val, readOnly: busy,
      onInput: e => setVal(e.target.value), onKeyDown: onKey,
    }),
    dirty
      ? h('button', { class: 'tint orange', disabled: busy, onClick: save, title: 'Save (Enter)' }, 'Save')
      : item.d != null
        ? h('button', { disabled: busy, onClick: () => run(() => onReset(item.k)), title: `Reset to ${item.d}` }, 'Reset')
        : h('span'));
}

export function ConfigModal() {
  const s = useStore();
  const [items, setItems] = useState([]);
  const [rev, setRev] = useState(0);
  const [filter, setFilter] = useState('');
  const [onlyMod, setOnlyMod] = useState(false);
  const [loading, setLoading] = useState(false);
  const [err, setErr] = useState('');
  const seq = useRef(0);

  const reload = async () => {
    const id = ++seq.current;
    setLoading(true);
    setErr('');
    try {
      const next = await listConfig();
      if (id !== seq.current) return;
      setItems(next);
      setRev(r => r + 1);
    } catch (e) {
      if (id === seq.current) setErr('Failed to load config: ' + e.message);
    } finally {
      if (id === seq.current) setLoading(false);
    }
  };

  useEffect(() => {
    if (s.configOpen) reload();
  }, [s.configOpen]);

  if (!s.configOpen) return null;

  const q = filter.trim().toLowerCase();
  const shown = items.filter(it =>
    (!onlyMod || it.d != null) && (!q || it.k.toLowerCase().includes(q) || it.v.toLowerCase().includes(q)));

  const apply = async (action, label) => {
    setErr('');
    try {
      await action();
      log(label);
      await reload();
    } catch (e) {
      setErr(`${label}: ${e.message}`);
    }
  };

  const onSave = (item, value) => {
    if (value === '') {
      if (item.d != null) return apply(() => resetConfig(item.k), `config reset ${item.k}`);
      setErr(`${item.k}: value cannot be empty`);
      return;
    }
    return apply(() => setConfig(item.k, value), `config set ${item.k} = ${value}`);
  };
  const onReset = key => apply(() => resetConfig(key), `config reset ${key}`);

  return h(Modal, { cls: 'preview', onClose: close },
    h('header', null,
      h('b', null, 'Config'),
      h('input', {
        type: 'search', placeholder: 'Filter keys…', value: filter,
        onInput: e => setFilter(e.target.value),
      }),
      h('label', null,
        h('input', { type: 'checkbox', checked: onlyMod, onChange: e => setOnlyMod(e.target.checked) }),
        ' Modified'),
      h('small', null, `${shown.length}/${items.length}`),
      h('button', { disabled: loading, onClick: reload }, 'Reload'),
      h('button', { class: 'pill-x', title: 'Close', onClick: close }, '×')),
    err && h('header', { class: 'red' }, err),
    h('main', { class: 'list' },
      loading && !items.length
        ? h('p', { class: 'dim' }, 'Loading…')
        : shown.length === 0
          ? h('p', { class: 'dim' }, 'No matching keys')
          : shown.map((item, i) => h(ConfigRow, { key: item.k + ':' + i, item, rev, onSave, onReset }))));
}
