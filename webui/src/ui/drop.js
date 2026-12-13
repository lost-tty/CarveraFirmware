// Global file drag-and-drop upload bar docked at the bottom of the sidebar.
import { h } from 'preact';
import { useEffect, useRef, useState } from 'preact/hooks';
import { S, useStore, log } from '../store.js';
import { putFile, postUpdate } from '../api.js';
import { runOf, active } from '../run.js';
import { PROGRAM, setJob } from './files.js';

export function DropUpload() {
  const s = useStore();
  const [over, setOver] = useState(false);
  const [card, setCard] = useState(null);
  const depth = useRef(0);
  const st = useRef({ q: [], busy: false, done: 0, total: 0, u: null, err: [] });
  const busy = s.link !== 'up' || active(runOf(s.job));
  const lastJob = useRef(s.job.known ? s.job.path : '');
  const dismiss = () => setCard(null);

  useEffect(() => {
    const cur = s.job.known ? s.job.path : '';
    if (cur && cur !== lastJob.current && !st.current.busy) dismiss();
    lastJob.current = cur;
  }, [s.job.known, s.job.path]);

  useEffect(() => {
    if (!card || card.busy || card.err.length) return;
    const u = card.total === 1 && card.u;
    if (u && (u.fw || (u.gcode && busy))) return;
    const id = setTimeout(dismiss, u && u.gcode ? 8000 : 4000);
    return () => clearTimeout(id);
  }, [card, busy]);

  const enqueue = async (files, curDir, fw = false) => {
    if (!files.length) return;
    const b = st.current;
    const base = (curDir || S.ui.dir || '').startsWith('/sd') ? (curDir || S.ui.dir) : '/sd/gcodes';
    const todo = files.map(file => {
      const dir = fw || file.name.toLowerCase() === 'web.cpio' ? '/sd' : base;
      return {
        file, name: file.name, dir, path: fw ? '/sd/firmware.bin' : `${dir}/${file.name}`,
        gcode: !fw && PROGRAM.test(file.name), fw,
      };
    });
    if (!b.busy) Object.assign(b, { done: 0, total: todo.length, u: null, err: [] });
    else b.total += todo.length;
    b.q.push(...todo);
    if (b.busy) return;

    b.busy = true;
    const dirs = new Set();
    const snap = part => setCard({ ...b, part, err: b.err.slice() });
    try {
      while (b.q.length) {
        const u = b.u = b.q.shift();
        snap(0);
        try {
          if (u.fw) await postUpdate(u.file, snap);
          else await putFile(u.path, u.file, snap);
          b.done++;
          dirs.add(u.dir);
          log('uploaded ' + u.path);
        } catch (err) {
          b.err.push(`${u.name}: ${err.message}`);
        }
      }
    } finally {
      b.busy = false;
      for (const dir of dirs) dispatchEvent(new CustomEvent('carvera-files-changed', { detail: dir }));
      snap(1);
    }
  };

  useEffect(() => {
    const ok = e => S.link === 'up' && e.dataTransfer && [...e.dataTransfer.types].includes('Files');
    const evs = [
      ['dragenter', e => { if (ok(e)) { depth.current++; setOver(true); } }],
      ['dragover',  e => { if (ok(e)) { e.preventDefault(); e.dataTransfer.dropEffect = 'copy'; setOver(true); } }],
      ['dragleave', e => { if (ok(e) && !(depth.current = Math.max(0, depth.current - 1))) setOver(false); }],
      ['drop', e => {
        depth.current = 0; setOver(false);
        if (!ok(e)) return;
        e.preventDefault();
        const dt = e.dataTransfer;
        const files = dt.items && dt.items.length
          ? [...dt.items].filter(i => i.kind === 'file' && !i.webkitGetAsEntry?.()?.isDirectory).map(i => i.getAsFile()).filter(Boolean)
          : [...(dt.files || [])];
        enqueue(files);
      }],
      ['carvera-upload', e => { if (S.link === 'up' && e.detail) enqueue(e.detail.files || [], e.detail.dir, !!e.detail.fw); }],
    ];
    for (const [k, f] of evs) addEventListener(k, f);
    return () => { for (const [k, f] of evs) removeEventListener(k, f); };
  }, []);

  if (!over && !card) return null;

  const u = card && card.u;
  const single = card && card.total === 1 && u;
  const title = !card ? ''
    : card.busy ? (card.total > 1 ? `(${card.done + 1}/${card.total}) ${u.name}` : u.name)
    : single ? u.name : `Uploaded ${card.done}/${card.total} files`;

  return h('div', { class: card ? 'drop-bar' : '' },
    over && h('div', { class: 'drop-veil' }, h('span', { class: 'menu' }, `Upload to ${s.ui.dir || '/sd/gcodes'}`)),
    card && [
      h('div', { class: 'dt-row' },
        h('span', { class: 'pname', title: u ? u.path : title }, title),
        !card.busy && !card.err.length && single && u.gcode && h('button', {
          class: 'tint green', disabled: busy,
          onClick: () => { setJob(u.path); dismiss(); },
        }, 'Set as job'),
        !card.busy && h('button', { class: 'pill-x', onClick: dismiss }, '×')),
      card.busy
        ? h('div', { class: 'bar' }, h('div', { style: `width:${card.part * 100}%` }))
        : card.err.length
          ? h('span', { class: 'red dt-sub' }, card.err.join(' · '))
          : h('span', { class: 'green dt-sub' },
              single && u.fw ? 'Uploaded (reset to flash)' : `Uploaded to ${u ? u.dir : '/sd'}`)]);
}
