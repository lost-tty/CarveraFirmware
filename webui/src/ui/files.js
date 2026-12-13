// The machine's files: the card, the built-in macros, and the mounts above them. A path to
// click back along, a filter, the entries by name, size or date with folders first, the job
// marked. A click opens a folder and selects a file; the list's foot, always as high, has
// the selection and what can be done with it, greyed when it does not apply; a right click
// has the same. Files dropped on the
// list, or chosen with `upload`, go into the folder shown, each with its progress. Arrows
// move, Enter opens a folder, Backspace goes up, Delete deletes, F2 renames. No new job while
// one runs.
import { h } from 'preact';
import { useEffect, useMemo, useRef, useState } from 'preact/hooks';
import { S, update, useStore, log } from '../store.js';
import { send, listDir, fetchFile, deleteFile, makeDir, moveFile, fileUrl, shellArg } from '../api.js';
import { fmtSize } from '../parse.js';
import { runOf, active } from '../run.js';
import { toolpath } from '../toolpath.js';
import { PathView } from './pathview.js';
import { CodeLines } from './codelines.js';
import { ask, Modal } from './dialog.js';
import { openMenu } from './menu.js';

const join = (dir, name) => (dir === '/' ? '' : dir) + '/' + name;
const parent = dir => dir.slice(0, dir.lastIndexOf('/')) || '/';
export const PROGRAM = /\.(nc|ngc|gcode|gc|tap|cnc)$/i;

// the machine's local time as it wrote it: today's as the time, this year's as the day
function when(iso) {
  const d = new Date(iso), now = new Date();
  if (!iso || isNaN(d)) return '';
  if (d.toDateString() === now.toDateString())
    return d.toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' });
  if (d.getFullYear() === now.getFullYear())
    return d.toLocaleDateString([], { day: 'numeric', month: 'short' });
  return iso.slice(0, 10);
}

const ICON = {
  dir: 'M2 5h7l2 2h11v13H2z',
  program: 'M6 2h9l5 5v15H6zm8 1v5h5M9 12h8M9 15h8M9 18h5',
  file: 'M6 2h9l5 5v15H6zm8 1v5h5',
};
const icon = kind => h('svg', { class: 'ficon ' + kind, viewBox: '0 0 24 24' },
                       h('path', { d: ICON[kind] }));

export function setJob(path) {
  S.wantJob = path;
  send('job load ' + shellArg(path), false, 'job load ' + path);
}

function sorted(files, sort) {
  const by = { name: (a, b) => a.name.localeCompare(b.name, undefined, { numeric: true }),
               size: (a, b) => a.size - b.size, time: (a, b) => a.time.localeCompare(b.time) };
  const k = by[sort.key] || by.name;
  return [...files].sort((a, b) => (b.dir - a.dir) || k(a, b) * (sort.up ? 1 : -1));
}

// the name in place: a rename, or a new folder's
function NameInput({ editing, setEditing, commit }) {
  const ref = useRef(null);
  useEffect(() => {
    ref.current.focus();
    const dot = editing.value.lastIndexOf('.');
    ref.current.setSelectionRange(0, dot > 0 ? dot : editing.value.length);
  }, []);
  return h('input', { class: 'fname', ref, value: editing.value,
                      onInput: e => setEditing({ ...editing, value: e.target.value }),
                      onBlur: commit,
                      onKeyDown: e => {
                        e.stopPropagation();
                        if (e.key === 'Enter') e.target.blur();
                        if (e.key === 'Escape') setEditing(null);
                      } });
}

// Shared action buttons for the file list footer and the preview modal
function FileActions({ f, offline, busy, loaded, dirShown, onPreview, onJob, onDownload, onRename, onRemove, onClose }) {
  const file = f && !f.dir;
  const isCode = !!(file && PROGRAM.test(f.name));
  const b = (label, on, fn, cls) =>
    h('button', { class: cls, disabled: !on, onClick: fn }, label);
  const act = fn => () => { if (onClose) onClose(); fn(); };
  return [
    b('Set as job', isCode && !busy, act(onJob), 'tint green'),
    onPreview && b('Preview', file && !offline, onPreview),
    b('Download', file && !offline, onDownload),
    b('Rename', f && !loaded && !offline && dirShown !== '/', act(onRename)),
    b('Delete', file && !loaded && !offline, act(onRemove)),
    onClose && b('Close', true, onClose, 'end'),
  ];
}

// the list's foot: the selection and what it is on one line, what can be done with it on
// the next; without one, the folder in sum
function Details({ f, multi, offline, busy, loaded, dirShown, all, act = {} }) {
  const sum = xs => xs.reduce((n, e) => n + e.size, 0);
  const isMulti = multi.length > 1;
  return h('footer', null,
    isMulti
      ? h('p', null, h('b', null, `${multi.length} files selected`),
          h('span', { class: 'dim' }, fmtSize(sum(multi))))
      : f ? h('p', null, h('b', null, f.name),
              h('span', { class: 'dim' }, f.dir ? 'folder' : fmtSize(f.size)),
              h('span', { class: 'dim' }, f.time.replace('T', ' ').slice(0, 16)))
          : h('p', { class: 'dim' },
              `${all.length} ${all.length === 1 ? 'entry' : 'entries'}, ${fmtSize(sum(all))}`),
    h('div', null,
      isMulti
        ? [h('button', { class: 'tint red', disabled: offline || !act.deletableCount, onClick: act.removeMany },
             `Delete ${act.deletableCount}`),
           h('button', { onClick: act.selectAll }, 'Select all'),
           h('button', { onClick: act.clearSel }, 'Clear')]
        : h(FileActions, { f, offline, busy, loaded, dirShown,
                           onPreview: act.preview, onJob: act.job, onDownload: act.download,
                           onRename: act.rename, onRemove: act.remove })));
}

const BINARY = /\.(bin|img|zip|gz|png|jpe?g|gif|pdf|ico|woff2?)$/i;
const MAX_PREVIEW = 2 * 1024 * 1024;

function Preview({ f, path, dirShown, offline, busy, loaded, onClose, onJob, onDownload, onRename, onRemove }) {
  const s = useStore();
  const [state, setState] = useState({ loading: true, lines: null, error: '' });
  const isCode = PROGRAM.test(f.name);
  const blocked = offline ? 'Machine offline'
                : BINARY.test(f.name) ? 'Binary file (use Download to inspect)'
                : f.size > MAX_PREVIEW ? `File too large to preview (${fmtSize(f.size)})` : '';

  useEffect(() => {
    if (blocked) {
      setState({ loading: false, lines: null, error: blocked });
      return;
    }
    const ac = new AbortController();
    setState({ loading: true, lines: null, error: '' });
    fetchFile(path, ac.signal).then(
      text => {
        if (ac.signal.aborted) return;
        if (text.includes('\0')) setState({ loading: false, lines: null, error: 'Binary file' });
        else setState({ loading: false, lines: text.split(/\r?\n/), error: '' });
      },
      err => { if (!ac.signal.aborted) setState({ loading: false, lines: null, error: err.message }); },
    );
    return () => ac.abort();
  }, [path, blocked]);

  const lines = state.lines;
  const tp = useMemo(() => (isCode && lines ? toolpath(lines) : null), [isCode, lines]);
  const hasPath = !!(tp && isFinite(tp.lo[0]));
  const tab = s.ui.pvTab === 'path' && hasPath ? 'path' : 'code';
  const setTab = v => update(st => { st.ui.pvTab = v; }, 'ui');
  const dims = hasPath
    ? `${(tp.hi[0] - tp.lo[0]).toFixed(1)}×${(tp.hi[1] - tp.lo[1]).toFixed(1)}×${(tp.hi[2] - tp.lo[2]).toFixed(1)} mm`
    : '';

  return h(Modal, { cls: 'preview', onClose },
    h('header', null,
      h('span', { class: 'pname', title: path }, f.name),
      hasPath && h('div', { class: 'view-seg' },
        h('button', { class: tab === 'code' ? 'on' : '', onClick: () => setTab('code') }, 'Code'),
        h('button', { class: tab === 'path' ? 'on' : '', onClick: () => setTab('path') }, 'Path')),
      h('small', null, [fmtSize(f.size), lines && `${lines.length} lines`, dims].filter(Boolean).join(', ')),
      h('button', { class: 'pill-x', title: 'Close (Esc)', onClick: onClose }, '×')),
    h('main', null,
      state.loading && h('p', { class: 'dim empty-prog' }, 'Loading…'),
      state.error && h('p', { class: (blocked ? 'dim' : 'red') + ' empty-prog' },
        blocked ? state.error : `Failed to load: ${state.error}`),
      lines && tab === 'path' && hasPath && h(PathView, { tp }),
      lines && tab === 'code' && h(CodeLines, { lines, isCode })),
    h('footer', null,
      h(FileActions, { f, offline, busy, loaded, dirShown, onJob, onDownload, onRename, onRemove, onClose })));
}

export function Files() {
  const s = useStore();
  const dir = s.ui.dir || '/sd/gcodes';
  const sort = s.ui.sort || { key: 'name', up: true };
  const [files, setFiles] = useState(null);
  const [filter, setFilter] = useState('');
  const [picked, setPicked] = useState(() => new Set());
  const [editing, setEditing] = useState(null);     // {name, value}; name '' for a new folder
  const [preview, setPreview] = useState(null);     // file entry being previewed
  const picker = useRef(null), list = useRef(null), anchor = useRef('');
  const setSel = name => { anchor.current = name; setPicked(name ? new Set([name]) : new Set()); };
  const offline = s.link !== 'up';
  const busy = offline || active(runOf(s.job));
  const writable = dir.startsWith('/sd');

  const go = d => {
    update(st => { st.ui.dir = d; }, 'ui');
    setSel('');
    setFilter('');
  };
  const refresh = () => {
    listDir(dir).then(setFiles, e => setFiles({ error: e.message }));
  };
  useEffect(() => {
    setFiles(null);
    refresh();
  }, [dir, s.link === 'up']);
  useEffect(() => {
    const onChanged = e => { if (!e.detail || e.detail === dir) refresh(); };
    addEventListener('carvera-files-changed', onChanged);
    return () => removeEventListener('carvera-files-changed', onChanged);
  }, [dir]);

  const shown = files && !files.error
    ? sorted(files, sort).filter(f => f.name.toLowerCase().includes(filter.toLowerCase())) : [];
  const multi = shown.filter(f => !f.dir && picked.has(f.name));
  const chosen = multi.length === 1 ? multi[0] : (picked.size === 1 ? shown.find(f => picked.has(f.name)) : null);
  const pathOf = f => join(dir, f.name);
  const loaded = f => s.job.known && s.job.path === pathOf(f);
  const inUse = f => loaded(f) && s.job.phase !== 'idle';

  const open = f => go(pathOf(f));
  const removeFiles = list => {
    if (!list.length) return;
    const msg = list.length === 1 ? `Delete ${pathOf(list[0])}?` : `Delete ${list.length} files in ${dir}?`;
    ask(msg, async () => {
      for (const f of list) {
        try {
          await deleteFile(pathOf(f));
          log('deleted ' + pathOf(f));
        } catch (e) {
          log(`${pathOf(f)} not deleted: ${e.message}`);
        }
      }
      setSel('');
      refresh();
    }, 'delete');
  };
  const remove = f => removeFiles([f]);
  const deletable = multi.filter(f => !inUse(f));
  const removeMany = () => removeFiles(deletable);
  const selectAll = () => setPicked(new Set(shown.filter(f => !f.dir).map(f => f.name)));
  const clickEntry = (e, f) => {
    if (f.dir) { open(f); return; }
    if (e.shiftKey && anchor.current) {
      const a = shown.findIndex(x => x.name === anchor.current);
      const b = shown.indexOf(f);
      if (a >= 0 && b >= 0) {
        const next = (e.metaKey || e.ctrlKey) ? new Set(picked) : new Set();
        for (let i = Math.min(a, b); i <= Math.max(a, b); i++) {
          if (!shown[i].dir) next.add(shown[i].name);
        }
        setPicked(next);
        return;
      }
    }
    if (e.metaKey || e.ctrlKey) {
      const next = new Set(picked);
      if (next.has(f.name)) next.delete(f.name);
      else next.add(f.name);
      anchor.current = f.name;
      setPicked(next);
      return;
    }
    setSel(f.name);
  };
  const rename = f => setEditing({ name: f.name, value: f.name });

  // a rename by "mv", a new folder by "mkdir"
  const commit = async () => {
    const e = editing;
    setEditing(null);
    const name = e && e.value.trim();
    if (!name || name === e.name || name.includes('/')) return;
    try {
      if (e.name) {
        await moveFile(join(dir, e.name), join(dir, name));
        log(`renamed ${join(dir, e.name)} to ${name}`);
      } else {
        await makeDir(join(dir, name));
        log('made ' + join(dir, name));
      }
      setSel(name);
    } catch (err) {
      log(`${name}: ${err.message}`);
    }
    refresh();
  };

  const key = e => {
    if (editing || preview) return;
    const i = shown.indexOf(chosen);
    if (e.key === 'ArrowDown' || e.key === 'ArrowUp') {
      e.preventDefault();
      const to = Math.max(0, Math.min(shown.length - 1, i + (e.key === 'ArrowDown' ? 1 : -1)));
      if (shown[to]) setSel(shown[to].name);
    } else if (e.key === 'Enter' && chosen) {
      if (chosen.dir) open(chosen);
      else setPreview(chosen);
    } else if (e.key === 'Backspace' && dir !== '/') {
      e.preventDefault();
      go(parent(dir));
    } else if ((e.metaKey || e.ctrlKey) && e.key.toLowerCase() === 'a') {
      e.preventDefault();
      selectAll();
    } else if (e.key === 'Escape' && picked.size > 1) {
      setSel('');
    } else if (e.key === 'Delete' && multi.length > 1) {
      removeMany();
    } else if (e.key === 'Delete' && chosen && !chosen.dir && !inUse(chosen)) {
      remove(chosen);
    } else if (e.key === 'F2' && chosen && dir !== '/' && !inUse(chosen)) {
      e.preventDefault();
      rename(chosen);
    }
  };
  useEffect(() => {
    if (picked.size !== 1) return;
    const el = list.current && list.current.querySelector('.entry.sel');
    if (el) el.scrollIntoView({ block: 'nearest' });
  }, [picked]);

  const menu = (e, f) => {
    setSel(f.name);
    openMenu(e, f.dir
      ? [['open', true, () => open(f)], ['rename…', dir !== '/', () => rename(f)]]
      : [['preview', true, () => setPreview(f)],
         ['set as job', !busy, () => setJob(pathOf(f))],
         ['download', true, () => location.assign(fileUrl(pathOf(f)))],
         ['rename…', !inUse(f), () => rename(f)],
         ['delete…', !inUse(f), () => remove(f)]]);
  };

  // the path, a step a click
  const crumbs = [h('button', { class: dir === '/' ? 'here' : '', onClick: () => go('/') }, '/')];
  dir.split('/').filter(Boolean).forEach((part, i, all) => {
    const to = '/' + all.slice(0, i + 1).join('/');
    if (i) crumbs.push(h('span', { class: 'dim' }, '›'));
    crumbs.push(h('button', { class: to === dir ? 'here' : '', onClick: () => go(to) }, part));
  });

  const head = (k, label) => h('button', {
    class: 'col ' + k + (sort.key === k ? ' on' : ''),
    onClick: () => update(st => {
      st.ui.sort = { key: k, up: sort.key === k ? !sort.up : true };
    }, 'ui'),
  }, label, sort.key === k ? (sort.up ? ' ▲' : ' ▼') : '');

  const entry = f => {
    const kind = f.dir ? 'dir' : PROGRAM.test(f.name) ? 'program' : 'file';
    const name = editing && editing.name === f.name
      ? h(NameInput, { editing, setEditing, commit })
      : h('span', { class: 'fname' }, f.name, loaded(f) && h('span', { class: 'jobmark pill tint green' }, 'job'));
    const cls = 'entry' + (picked.has(f.name) ? ' sel' : '') + (loaded(f) ? ' loaded' : '');
    return h('div', { class: cls, onClick: e => clickEntry(e, f),
                      onDblClick: () => (!f.dir && !editing && setPreview(f)),
                      onContextMenu: e => menu(e, f) },
      icon(kind), name,
      h('span', { class: 'fsize' }, f.dir ? '' : fmtSize(f.size)),
      h('span', { class: 'ftime' }, when(f.time)));
  };

  let body;
  if (files == null) body = h('p', { class: 'dim' }, 'Loading...');
  else if (files.error) body = h('p', { class: 'dim' }, `Error: ${files.error}`);
  else if (!shown.length) body = h('p', { class: 'dim' }, filter ? 'No matches' : 'Empty');
  else body = shown.map(entry);

  const act = {
    ...(chosen ? {
      preview: () => setPreview(chosen),
      job: () => setJob(pathOf(chosen)),
      download: () => location.assign(fileUrl(pathOf(chosen))),
      rename: () => rename(chosen),
      remove: () => remove(chosen),
    } : {}),
    removeMany,
    deletableCount: deletable.length,
    selectAll,
    clearSel: () => setSel(''),
  };

  return h('div', { class: 'files' },
    h('header', null,
      h('nav', null, crumbs),
      h('button', { disabled: offline || !writable, onClick: () => setEditing({ name: '', value: '' }) },
        'New folder'),
      h('button', { title: 'Upload files', disabled: offline || !writable,
                    onClick: () => picker.current.click() }, 'Upload'),
      h('button', { title: 'Refresh', onClick: refresh }, '⟳'),
      h('input', { type: 'file', multiple: true, hidden: true, ref: picker,
                   onChange: e => {
                     dispatchEvent(new CustomEvent('carvera-upload', {
                       detail: { files: [...e.target.files], dir },
                     }));
                     e.target.value = '';
                   } })),
    h('input', { type: 'search', placeholder: 'Filter', value: filter,
                 onInput: e => setFilter(e.target.value),
                 onKeyDown: e => e.key === 'Escape' && setFilter('') }),
    h('div', { class: 'fcols' }, h('span'), head('name', 'Name'), head('size', 'Size'),
      head('time', 'Modified')),
    h('div', { class: 'fbox' },
      h('div', { class: 'flist', ref: list, tabIndex: 0, onKeyDown: key },
        editing && !editing.name && h('div', { class: 'entry sel' }, icon('dir'),
                                      h(NameInput, { editing, setEditing, commit })),
        body),
      h(Details, { f: chosen, multi, offline, busy, dirShown: dir, all: shown,
                   loaded: chosen && inUse(chosen), act })),
    preview && h(Preview, {
      f: preview, path: pathOf(preview), dirShown: dir, offline, busy, loaded: inUse(preview),
      onClose: () => setPreview(null),
      onJob: () => setJob(pathOf(preview)),
      onDownload: () => location.assign(fileUrl(pathOf(preview))),
      onRename: () => { setSel(preview.name); rename(preview); },
      onRemove: () => remove(preview),
    }));
}
