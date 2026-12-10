// Global file drag-and-drop upload overlay: routes uploads into the open folder, except
// firmware.bin which always goes to /sd, draining uploads serially.
import { h } from 'preact';
import { useEffect, useRef, useState } from 'preact/hooks';
import { S, useStore, log } from '../store.js';
import { putFile } from '../api.js';
import { runOf, active } from '../run.js';
import { PROGRAM, setJob } from './files.js';

const FW_FILE = /^firmware\.bin$/i;

export function targetDir(name, curDir) {
  if (FW_FILE.test(name)) return '/sd';
  return curDir && curDir.startsWith('/sd') ? curDir : '/sd/gcodes';
}

function droppedFiles(dt) {
  if (dt.items && dt.items.length) {
    const out = [];
    for (const it of dt.items) {
      if (it.kind !== 'file') continue;
      const entry = it.webkitGetAsEntry && it.webkitGetAsEntry();
      if (entry && entry.isDirectory) continue;
      const f = it.getAsFile();
      if (f) out.push(f);
    }
    return out;
  }
  return [...(dt.files || [])];
}

export function DropUpload() {
  const s = useStore();
  const [over, setOver] = useState(false);
  const [items, setItems] = useState([]); // { id, name, dir, path, part, done, error, gcode, fw }
  const depth = useRef(0);
  const nextId = useRef(1);
  const queue = useRef([]);
  const draining = useRef(false);
  const busy = s.link !== 'up' || active(runOf(s.job));
  const lastJob = useRef(s.job.known ? s.job.path : '');

  useEffect(() => {
    const cur = s.job.known ? s.job.path : '';
    if (cur && cur !== lastJob.current) {
      setItems(xs => xs.filter(x => !(x.done && x.gcode)));
    }
    lastJob.current = cur;
  }, [s.job.known, s.job.path]);

  const dismiss = id => setItems(xs => xs.filter(x => x.id !== id));

  const drain = async () => {
    if (draining.current) return;
    draining.current = true;
    const dirs = new Set();
    try {
      while (queue.current.length) {
        const u = queue.current.shift();
        try {
          await putFile(u.path, u.file, part => {
            u.part = part;
            setItems(xs => [...xs]);
          });
          u.done = true;
          u.part = 1;
          dirs.add(u.dir);
          log('uploaded ' + u.path);
          setItems(xs => [...xs]);
          if (!u.gcode && !u.fw) setTimeout(() => dismiss(u.id), 2500);
        } catch (err) {
          u.error = err.message;
          setItems(xs => [...xs]);
        }
      }
    } finally {
      draining.current = false;
      for (const dir of dirs) dispatchEvent(new CustomEvent('carvera-files-changed', { detail: dir }));
    }
  };

  const enqueue = (files, curDir) => {
    if (!files.length) return;
    const todo = files.map(file => {
      const dir = targetDir(file.name, curDir || S.ui.dir);
      return {
        id: nextId.current++, file, name: file.name, dir, path: `${dir}/${file.name}`,
        part: 0, done: false, error: '',
        gcode: PROGRAM.test(file.name), fw: /^firmware\.bin$/i.test(file.name),
      };
    });
    setItems(xs => [...xs, ...todo]);
    queue.current.push(...todo);
    drain();
  };

  useEffect(() => {
    const hasFiles = e => e.dataTransfer && [...e.dataTransfer.types].includes('Files');
    const onEnter = e => {
      if (!hasFiles(e) || S.link !== 'up') return;
      depth.current++;
      setOver(true);
    };
    const onOver = e => {
      if (!hasFiles(e) || S.link !== 'up') return;
      e.preventDefault();
      e.dataTransfer.dropEffect = 'copy';
      setOver(true);
    };
    const onLeave = e => {
      if (!hasFiles(e)) return;
      depth.current = Math.max(0, depth.current - 1);
      if (depth.current === 0) setOver(false);
    };
    const onDrop = e => {
      depth.current = 0;
      setOver(false);
      if (!hasFiles(e) || S.link !== 'up') return;
      e.preventDefault();
      enqueue(droppedFiles(e.dataTransfer));
    };
    const onUpload = e => {
      if (S.link !== 'up' || !e.detail) return;
      enqueue(e.detail.files || [], e.detail.dir);
    };
    addEventListener('dragenter', onEnter);
    addEventListener('dragover', onOver);
    addEventListener('dragleave', onLeave);
    addEventListener('drop', onDrop);
    addEventListener('carvera-upload', onUpload);
    return () => {
      removeEventListener('dragenter', onEnter);
      removeEventListener('dragover', onOver);
      removeEventListener('dragleave', onLeave);
      removeEventListener('drop', onDrop);
      removeEventListener('carvera-upload', onUpload);
    };
  }, []);

  if (!over && !items.length) return null;

  return h('div', null,
    over && h('div', { class: 'drop-veil' }),
    items.length > 0 && h('div', { class: 'drop-toasts' },
      items.map(u => h('div', { key: u.id, class: 'drop-toast' },
        h('div', { class: 'dt-row' },
          h('span', { class: 'pname', title: u.path }, u.path),
          u.done && u.gcode && h('button', {
            class: 'tint green', disabled: busy,
            onClick: () => setJob(u.path),
          }, 'Set as job'),
          h('button', { class: 'pill-x', onClick: () => dismiss(u.id) }, '×')),
        u.error ? h('span', { class: 'red dt-sub' }, u.error)
                : u.done ? h('span', { class: 'green dt-sub' },
                    u.fw ? 'Uploaded (reset to flash)' : 'Uploaded')
                         : h('div', { class: 'bar' }, h('div', { style: `width:${u.part * 100}%` }))))));
}
