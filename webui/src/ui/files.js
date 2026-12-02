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
import { update, useStore, log } from '../store.js';
import { send, listDir, fetchFile, putFile, deleteFile, makeDir, moveFile, fileUrl, shellArg } from '../api.js';
import { parseListing } from '../parse.js';
import { runOf, active } from '../run.js';
import { pieces } from '../gcode.js';
import { toolpath } from '../toolpath.js';
import { ask } from './dialog.js';
import { openMenu } from './menu.js';

const join = (dir, name) => (dir === '/' ? '' : dir) + '/' + name;
const parent = dir => dir.slice(0, dir.lastIndexOf('/')) || '/';
export const PROGRAM = /\.(nc|ngc|gcode|gc|tap|cnc)$/i;

function size(n) {
  if (n < 1000) return `${n} B`;
  if (n < 1e6) return `${(n / 1e3).toFixed(1)} kB`;
  return `${(n / 1e6).toFixed(1)} MB`;
}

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
  send('job load ' + shellArg(path), false, 'job load ' + path);
  update(s => { s.ui.tab = 'job'; }, 'ui');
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
  const act = fn => () => { if (onClose) onClose(); if (fn) fn(); };
  return [
    b('Set as job', isCode && !busy, act(onJob), 'op-start'),
    onPreview && b('Preview', file && !offline, onPreview),
    b('Download', file && !offline, onDownload),
    b('Rename', f && !loaded && !offline && dirShown !== '/', act(onRename)),
    b('Delete', file && !loaded && !offline, act(onRemove)),
    onClose && b('Close', true, onClose, 'pv-close'),
  ];
}

// the list's foot: the selection and what it is on one line, what can be done with it on
// the next; without one, the folder in sum
function Details({ f, offline, busy, loaded, dirShown, all, act = {} }) {
  const total = all.reduce((n, e) => n + e.size, 0);
  return h('div', { class: 'details' },
    f ? h('div', { class: 'dline' }, h('span', { class: 'dname' }, f.name),
          h('span', { class: 'dim' }, f.dir ? 'folder' : size(f.size)),
          h('span', { class: 'dim' }, f.time.replace('T', ' ').slice(0, 16)))
      : h('div', { class: 'dline dim' },
          `${all.length} ${all.length === 1 ? 'entry' : 'entries'}, ${size(total)}`),
    h('div', { class: 'dbtns' },
      h(FileActions, { f, offline, busy, loaded, dirShown,
                       onPreview: act.preview, onJob: act.job, onDownload: act.download,
                       onRename: act.rename, onRemove: act.remove })));
}

const ROW = 18;
const BINARY = /\.(bin|img|zip|gz|png|jpe?g|gif|pdf|ico|woff2?)$/i;
const MAX_PREVIEW = 2 * 1024 * 1024;

function Preview({ f, path, dirShown, offline, busy, loaded, onClose, onJob, onDownload, onRename, onRemove }) {
  const [state, setState] = useState({ loading: true, lines: null, error: '' });
  const [view, setView] = useState({ top: 0, h: 420 });
  const box = useRef(null), closeRef = useRef(onClose);
  closeRef.current = onClose;
  const isCode = PROGRAM.test(f.name);
  const blocked = offline ? 'Machine offline'
                : BINARY.test(f.name) ? 'Binary file (use Download to inspect)'
                : f.size > MAX_PREVIEW ? `File too large to preview (${size(f.size)})` : '';

  useEffect(() => {
    const onKey = e => { if (e.key === 'Escape') { e.stopPropagation(); closeRef.current(); } };
    addEventListener('keydown', onKey, true);
    if (blocked) {
      setState({ loading: false, lines: null, error: blocked });
      return () => removeEventListener('keydown', onKey, true);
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
    return () => { ac.abort(); removeEventListener('keydown', onKey, true); };
  }, [path, blocked]);

  useEffect(() => {
    const el = box.current;
    if (!el) return;
    const ro = new ResizeObserver(() => setView({ top: el.scrollTop, h: el.clientHeight }));
    ro.observe(el);
    return () => ro.disconnect();
  }, [!!state.lines]);

  const lines = state.lines;
  const tp = useMemo(() => (isCode && lines ? toolpath(lines) : null), [isCode, lines]);
  const dims = tp && isFinite(tp.lo[0])
    ? `${(tp.hi[0] - tp.lo[0]).toFixed(1)}×${(tp.hi[1] - tp.lo[1]).toFixed(1)}×${(tp.hi[2] - tp.lo[2]).toFixed(1)} mm`
    : '';
  const rows = [];
  if (lines) {
    const first = Math.max(0, Math.floor(view.top / ROW) - 5);
    const last = Math.min(lines.length, Math.ceil((view.top + view.h) / ROW) + 5);
    for (let i = first; i < last; i++) {
      const text = lines[i];
      rows.push(h('div', { key: i, class: 'line', style: `top:${i * ROW}px` },
        h('span', { class: 'no' }, i + 1),
        h('span', { class: 'code' }, isCode
          ? pieces(text).map(([t, k]) => h('span', { class: 'k-' + k }, t))
          : text)));
    }
  }

  return h('div', { class: 'veil', onPointerDown: onClose },
    h('div', { class: 'dialog preview', onPointerDown: e => e.stopPropagation() },
      h('div', { class: 'pv-hdr' },
        h('span', { class: 'pname', title: path }, f.name),
        h('span', { class: 'dim pv-meta' },
          [size(f.size), lines && `${lines.length} lines`, dims].filter(Boolean).join(', ')),
        h('button', { class: 'pill-x', title: 'Close (Esc)', onClick: onClose }, '×')),
      h('div', { class: 'pv-body' },
        state.loading && h('p', { class: 'dim empty-prog' }, 'Loading…'),
        state.error && h('p', { class: (blocked ? 'dim' : 'red') + ' empty-prog' },
          blocked ? state.error : `Failed to load: ${state.error}`),
        lines && h('div', {
          class: 'lines', ref: box,
          style: `--nw:${Math.max(2, String(lines.length).length)}ch`,
          onScroll: e => setView({ top: e.currentTarget.scrollTop, h: e.currentTarget.clientHeight }),
        }, h('div', { style: `height:${lines.length * ROW}px;position:relative` }, rows))),
      h('div', { class: 'pv-foot' },
        h(FileActions, { f, offline, busy, loaded, dirShown, onJob, onDownload, onRename, onRemove, onClose }))));
}

function Uploads({ uploads, dismiss }) {
  return h('div', { class: 'uploads' }, uploads.map(u => h('div', { class: 'upload' },
    h('span', null, u.name),
    u.error ? h('span', { class: 'red' }, u.error, h('button', { onClick: () => dismiss(u) }, '×'))
            : h('div', { class: 'bar' }, h('div', { style: `width:${u.part * 100}%` })))));
}

export function Files() {
  const s = useStore();
  const dir = s.ui.dir || '/sd/gcodes';
  const sort = s.ui.sort || { key: 'name', up: true };
  const [files, setFiles] = useState(null);
  const [filter, setFilter] = useState('');
  const [sel, setSel] = useState('');
  const [editing, setEditing] = useState(null);     // {name, value}; name '' for a new folder
  const [uploads, setUploads] = useState([]);       // {name, part, error}
  const [over, setOver] = useState(false);
  const [preview, setPreview] = useState(null);     // file entry being previewed
  const picker = useRef(null), list = useRef(null);
  const offline = s.link !== 'up';
  const busy = offline || active(runOf(s.job));
  const writable = dir.startsWith('/sd');

  const go = d => {
    update(st => { st.ui.dir = d; }, 'ui');
    setSel('');
    setFilter('');
  };
  const refresh = () => {
    listDir(dir).then(t => setFiles(parseListing(t)), e => setFiles({ error: e.message }));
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
  const chosen = shown.find(f => f.name === sel);
  const pathOf = f => join(dir, f.name);
  const loaded = f => s.job.known && s.job.path === pathOf(f);

  const open = f => go(pathOf(f));
  const remove = f => ask(`Delete ${pathOf(f)}?`, () => deleteFile(pathOf(f)).then(() => {
    log('deleted ' + pathOf(f));
    setSel('');
    refresh();
  }, e => log(`${pathOf(f)} not deleted: ${e.message}`)), 'delete');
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

  const upload = async chosenFiles => {
    const todo = [...chosenFiles].map(f => ({ file: f, name: f.name, part: 0 }));
    setUploads(u => [...u, ...todo]);
    for (const u of todo) {
      try {
        await putFile(join(dir, u.name), u.file, part => {
          u.part = part;
          setUploads(x => [...x]);
        });
        log('uploaded ' + join(dir, u.name));
        setUploads(x => x.filter(y => y !== u));
      } catch (err) {
        u.error = err.message;
        setUploads(x => [...x]);
      }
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
    } else if (e.key === 'Delete' && chosen && !chosen.dir && !loaded(chosen)) {
      remove(chosen);
    } else if (e.key === 'F2' && chosen && dir !== '/') {
      e.preventDefault();
      rename(chosen);
    }
  };
  useEffect(() => {
    const el = list.current && list.current.querySelector('.entry.sel');
    if (el) el.scrollIntoView({ block: 'nearest' });
  }, [sel]);

  const menu = (e, f) => {
    setSel(f.name);
    openMenu(e, f.dir
      ? [['open', true, () => open(f)], ['rename…', dir !== '/', () => rename(f)]]
      : [['preview', true, () => setPreview(f)],
         ['set as job', !busy, () => setJob(pathOf(f))],
         ['download', true, () => location.assign(fileUrl(pathOf(f)))],
         ['rename…', !loaded(f), () => rename(f)],
         ['delete…', !loaded(f), () => remove(f)]]);
  };

  // the path, a step a click
  const crumbs = [h('button', { class: 'crumb' + (dir === '/' ? ' here' : ''),
                                onClick: () => go('/') }, '/')];
  dir.split('/').filter(Boolean).forEach((part, i, all) => {
    const to = '/' + all.slice(0, i + 1).join('/');
    if (i) crumbs.push(h('span', { class: 'dim' }, '›'));
    crumbs.push(h('button', { class: 'crumb' + (to === dir ? ' here' : ''),
                              onClick: () => go(to) }, part));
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
      : h('span', { class: 'fname' }, f.name, loaded(f) && h('span', { class: 'jobmark' }, 'job'));
    const cls = 'entry' + (f.name === sel ? ' sel' : '') + (loaded(f) ? ' loaded' : '');
    return h('div', { class: cls, onClick: () => (f.dir ? open(f) : setSel(f.name)),
                      onDblClick: () => (!f.dir && !editing && setPreview(f)),
                      onContextMenu: e => menu(e, f) },
      icon(kind), name,
      h('span', { class: 'fsize' }, f.dir ? '' : size(f.size)),
      h('span', { class: 'ftime' }, when(f.time)));
  };

  const drop = e => {
    e.preventDefault();
    setOver(false);
    if (!offline && writable && e.dataTransfer.files.length) upload(e.dataTransfer.files);
  };
  const dragOver = e => {
    e.preventDefault();
    setOver(!offline && writable);
  };

  let body;
  if (files == null) body = h('p', { class: 'dim' }, 'Loading...');
  else if (files.error) body = h('p', { class: 'dim' }, `Error: ${files.error}`);
  else if (!shown.length) body = h('p', { class: 'dim' }, filter ? 'No matches' : 'Empty');
  else body = shown.map(entry);

  const act = !chosen ? {} : {
    preview: () => setPreview(chosen),
    job: () => setJob(pathOf(chosen)),
    download: () => location.assign(fileUrl(pathOf(chosen))),
    rename: () => rename(chosen),
    remove: () => remove(chosen),
  };
  const dismiss = u => setUploads(x => x.filter(y => y !== u));

  return h('div', { class: 'files' },
    h('div', { class: 'ftools' },
      h('div', { class: 'crumbs' }, crumbs),
      h('button', { disabled: dir === '/', onClick: () => setEditing({ name: '', value: '' }) },
        'New folder'),
      h('button', { title: 'Upload files', disabled: dir === '/',
                    onClick: () => picker.current.click() }, 'Upload'),
      h('button', { title: 'Refresh', onClick: refresh }, '⟳'),
      h('input', { type: 'file', multiple: true, hidden: true, ref: picker,
                   onChange: e => {
                     upload(e.target.files);
                     e.target.value = '';
                   } })),
    h('input', { class: 'filter', placeholder: 'Filter', value: filter,
                 onInput: e => setFilter(e.target.value),
                 onKeyDown: e => e.key === 'Escape' && setFilter('') }),
    h('div', { class: 'fcols' }, h('span'), head('name', 'Name'), head('size', 'Size'),
      head('time', 'Modified')),
    h('div', { class: 'fbox' + (over ? ' over' : '') },
      h('div', { class: 'flist', ref: list, tabIndex: 0, onKeyDown: key,
                 onDragOver: dragOver, onDragLeave: () => setOver(false), onDrop: drop },
        editing && !editing.name && h('div', { class: 'entry sel' }, icon('dir'),
                                      h(NameInput, { editing, setEditing, commit })),
        body,
        over && h('div', { class: 'dropnote' }, `drop to upload into ${dir}`)),
      uploads.length > 0 && h(Uploads, { uploads, dismiss }),
      h(Details, { f: chosen, offline, busy, dirShown: dir, all: shown,
                   loaded: chosen && loaded(chosen), act })),
    preview && h(Preview, {
      f: preview, path: pathOf(preview), dirShown: dir, offline, busy, loaded: loaded(preview),
      onClose: () => setPreview(null),
      onJob: () => setJob(pathOf(preview)),
      onDownload: () => location.assign(fileUrl(pathOf(preview))),
      onRename: () => { setSel(preview.name); rename(preview); },
      onRemove: () => remove(preview),
    }));
}
