// Global file drag-and-drop upload overlay: routes G-code to /sd/gcodes and firmware.bin /
// config.txt to /sd from anywhere in the UI, draining uploads serially.
import { h } from 'preact';
import { useEffect, useRef, useState } from 'preact/hooks';
import { S, useStore, log } from '../store.js';
import { putFile } from '../api.js';
import { runOf, active } from '../run.js';
import { PROGRAM, setJob } from './files.js';

const ROOT_FILE = /^(firmware\.bin|config\.txt)$/i;

export function targetDir(name, curDir) {
  if (ROOT_FILE.test(name)) return '/sd';
  if (PROGRAM.test(name)) return '/sd/gcodes';
  return curDir && curDir.startsWith('/sd') ? curDir : '/sd';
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

  const enqueue = files => {
    if (!files.length) return;
    const todo = files.map(file => {
      const dir = targetDir(file.name, S.ui.dir);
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
    const inList = e => e.target && e.target.closest && e.target.closest('.flist');
    const onEnter = e => {
      if (!hasFiles(e) || S.link !== 'up') return;
      depth.current++;
      setOver(!inList(e));
    };
    const onOver = e => {
      if (!hasFiles(e) || S.link !== 'up') return;
      if (inList(e)) { setOver(false); return; }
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
      if (!hasFiles(e) || S.link !== 'up' || inList(e)) return;
      e.preventDefault();
      enqueue(droppedFiles(e.dataTransfer));
    };
    addEventListener('dragenter', onEnter);
    addEventListener('dragover', onOver);
    addEventListener('dragleave', onLeave);
    addEventListener('drop', onDrop);
    return () => {
      removeEventListener('dragenter', onEnter);
      removeEventListener('dragover', onOver);
      removeEventListener('dragleave', onLeave);
      removeEventListener('drop', onDrop);
    };
  }, []);

  if (!over && !items.length) return null;

  return h('div', null,
    over && h('div', { class: 'drop-veil' },
      h('div', { class: 'drop-box' },
        h('strong', null, 'Drop files to upload'),
        h('span', { class: 'dim' }, 'G-code to /sd/gcodes, firmware.bin to /sd'))),
    items.length > 0 && h('div', { class: 'drop-toasts' },
      items.map(u => h('div', { key: u.id, class: 'drop-toast' },
        h('div', { class: 'dt-row' },
          h('span', { class: 'pname', title: u.path }, u.path),
          u.done && u.gcode && h('button', {
            class: 'op-start', disabled: busy,
            onClick: () => { setJob(u.path); dismiss(u.id); },
          }, 'Set as job'),
          h('button', { class: 'pill-x', onClick: () => dismiss(u.id) }, '×')),
        u.error ? h('span', { class: 'red dt-sub' }, u.error)
                : u.done ? h('span', { class: 'green dt-sub' },
                    u.fw ? 'Uploaded (reset to flash)' : 'Uploaded')
                         : h('div', { class: 'bar' }, h('div', { style: `width:${u.part * 100}%` }))))));
}
