// Simple config editor modal backed by GET /config, PUT /config/<key>, DELETE /config/<key>.
import { h } from 'preact';
import { useEffect, useRef, useState } from 'preact/hooks';
import { update, useStore, log } from '../store.js';
import { listConfig, setConfig, resetConfig } from '../api.js';
import { Modal } from './dialog.js';

export const openConfig = () => update(s => { s.configOpen = true; });
const close = () => update(s => { s.configOpen = false; });

function parseList(text) {
  const out = [];
  for (const raw of text.split('\n')) {
    const line = raw.replace(/\r$/, '');
    if (/^error:/i.test(line)) throw new Error(line.slice(6).trim() || line);
    const m = line.match(/^(\S+) = (.*)$/);
    if (!m) continue;
    let value = m[2], dflt = null;
    const d = value.match(/^(.*) \(default: (.*)\)$/);
    if (d) { value = d[1]; dflt = d[2]; }
    out.push({ key: m[1], value, dflt });
  }
  return out;
}

function ConfigRow({ item, rev, onSave, onReset }) {
  const [val, setVal] = useState(item.value);
  const [busy, setBusy] = useState(false);
  useEffect(() => { setVal(item.value); }, [item.value, rev]);

  const dirty = val !== item.value;
  const run = async fn => {
    if (busy) return;
    setBusy(true);
    try { await fn(); } finally { setBusy(false); }
  };
  const save = () => dirty && run(() => onSave(item, val));
  const onKey = e => {
    if (e.key === 'Enter') { e.preventDefault(); save(); }
    else if (e.key === 'Escape' && dirty) { e.stopPropagation(); setVal(item.value); }
  };

  return h('div', null,
    h('span', {
      class: item.dflt != null ? 'orange' : '',
      title: item.dflt != null ? `${item.key} (default: ${item.dflt})` : item.key,
    }, item.key, item.dflt != null && h('span', { class: 'dim' }, ` (default: ${item.dflt})`)),
    h('input', {
      type: 'text', value: val, readOnly: busy,
      onInput: e => setVal(e.target.value), onKeyDown: onKey,
    }),
    dirty
      ? h('button', { class: 'tint orange', disabled: busy, onClick: save, title: 'Save (Enter)' }, 'Save')
      : item.dflt != null
        ? h('button', { disabled: busy, onClick: () => run(() => onReset(item.key)), title: `Reset to ${item.dflt}` }, 'Reset')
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
      const next = parseList(await listConfig());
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
    (!onlyMod || it.dflt != null) && (!q || it.key.toLowerCase().includes(q) || it.value.toLowerCase().includes(q)));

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
      if (item.dflt != null) return apply(() => resetConfig(item.key), `config reset ${item.key}`);
      setErr(`${item.key}: value cannot be empty`);
      return;
    }
    return apply(() => setConfig(item.key, value), `config set ${item.key} = ${value}`);
  };
  const onReset = key => apply(() => resetConfig(key), `config reset ${key}`);

  return h(Modal, { cls: 'preview', onClose: close },
    h('div', { class: 'pv-hdr' },
      h('b', null, 'Config'),
      h('input', {
        type: 'search', placeholder: 'Filter keys…', value: filter,
        onInput: e => setFilter(e.target.value),
      }),
      h('label', null,
        h('input', { type: 'checkbox', checked: onlyMod, onChange: e => setOnlyMod(e.target.checked) }),
        ' Modified'),
      h('span', { class: 'pv-meta dim' }, `${shown.length}/${items.length}`),
      h('button', { disabled: loading, onClick: reload }, 'Reload'),
      h('button', { class: 'pill-x', title: 'Close', onClick: close }, '×')),
    err && h('div', { class: 'pv-hdr red' }, err),
    h('div', { class: 'pv-body list' },
      loading && !items.length
        ? h('p', { class: 'dim' }, 'Loading…')
        : shown.length === 0
          ? h('p', { class: 'dim' }, 'No matching keys')
          : shown.map((item, i) => h(ConfigRow, { key: item.key + ':' + i, item, rev, onSave, onReset }))));
}
