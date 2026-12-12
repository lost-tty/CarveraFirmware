// Opaque 1-line MDI bar docked below the 2D/3D stage, with an expandable opaque log drawer.
// Press '/' when nothing is focused to jump to MDI; Enter sends; Up/Down walks history.
import { h } from 'preact';
import { useEffect, useLayoutEffect, useRef, useState } from 'preact/hooks';
import { S, update, useStore } from '../store.js';
import { promptWords, parseDiag, nums } from '../parse.js';
import { send } from '../api.js';

const HISTORY_KEEP = 200;

function IoPane({ diag, link }) {
  useEffect(() => {
    if (link !== 'up') return;
    send('diagnose', true);
    const id = setInterval(() => send('diagnose', true), 200);
    return () => clearInterval(id);
  }, [link]);

  const d = parseDiag(diag);
  const e = nums(d.E), p = nums(d.P), a = nums(d.A), estop = nums(d.I);
  const v = nums(d.V), f = nums(d.F), g = nums(d.G), r = nums(d.R), c = nums(d.C), t = nums(d.T);
  const sp = nums(d.S);

  const led = (label, on, warn) => h('span', { class: 'io-led' + (on ? (warn ? ' warn' : ' on') : '') },
    h('i'), label);

  return h('div', { class: 'io-pane' },
    h('div', { class: 'io-row' },
      h('span', { class: 'io-lbl' }, 'Inputs'),
      led('Probe', !!p[0]),
      led('TLS', !!p[1]),
      led('X Lim', !!e[0], true),
      led('Y Lim', !!e[1], true),
      led('Z Lim', !!e[2], true),
      led('A Lim', !!e[3], true),
      led('Cover', !!e[5], true),
      led('ATC Home', !!a[0]),
      led('ATC Tool', !!a[1]),
      led('E-Stop', !!estop[0], true)),
    h('div', { class: 'io-row' },
      h('span', { class: 'io-lbl' }, 'Outputs'),
      led(sp[0] ? `Spindle ${sp[1] || 0}` : 'Spindle', !!sp[0]),
      led(v[0] ? `Vacuum ${v[1] || 0}%` : 'Vacuum', !!v[0]),
      led('Air', !!r[0]),
      led('Light', !!g[0]),
      led(f[0] ? `Fan ${f[1] || 0}%` : 'Fan', !!f[0]),
      led('Charger', !!c[0]),
      led('TLS Pwr', !!t[0])));
}

export function Console() {
  const s = useStore();
  const [text, setText] = useState('');
  const [pos, setPos] = useState(-1);
  const [open, setOpen] = useState(false);
  const [io, setIo] = useState(false);
  const logRef = useRef(null), inRef = useRef(null), atEnd = useRef(true), rendered = useRef(0);

  useEffect(() => {
    const onKey = e => {
      if (e.metaKey || e.ctrlKey || e.altKey) return;
      const a = document.activeElement;
      if (e.key === 'Tab') {
        if (a === inRef.current) return;
        e.preventDefault();
        inRef.current && inRef.current.focus();
        return;
      }
      if (e.key !== '/') return;
      if (a && (a.tagName === 'INPUT' || a.tagName === 'TEXTAREA' || a.tagName === 'SELECT')) return;
      e.preventDefault();
      inRef.current && inRef.current.focus();
    };
    addEventListener('keydown', onKey);
    return () => removeEventListener('keydown', onKey);
  }, []);

  useLayoutEffect(() => {
    const el = logRef.current;
    if (!el || !open) { rendered.current = 0; return; }
    if (!rendered.current || s.log.length < rendered.current) {
      el.textContent = s.log.join('\n');
      if (!rendered.current) atEnd.current = true;
    } else if (s.log.length > rendered.current) {
      const chunk = (rendered.current ? '\n' : '') + s.log.slice(rendered.current).join('\n');
      if (el.firstChild) el.firstChild.appendData(chunk);
      else el.textContent = chunk;
    }
    rendered.current = s.log.length;
    if (atEnd.current) el.scrollTop = el.scrollHeight;
  }, [s.log.length, open]);

  const scrolled = e => {
    const el = e.currentTarget;
    atEnd.current = el.scrollHeight - el.scrollTop - el.clientHeight < 16;
  };

  const submit = () => {
    const line = text.trim();
    if (!line) return;
    send(line);
    update(st => {
      st.history.push(line);
      if (st.history.length > HISTORY_KEEP) st.history.splice(0, st.history.length - HISTORY_KEEP);
    }, 'history');
    setText('');
    setPos(-1);
    atEnd.current = true;
  };

  const key = e => {
    if (e.key === 'Enter') {
      e.preventDefault();
      submit();
    } else if (e.key === 'Escape') {
      e.currentTarget.blur();
      setOpen(false);
    } else if (e.key === 'Tab') {
      e.preventDefault();
      setOpen(o => !o);
    } else if (e.key === 'ArrowUp' || e.key === 'ArrowDown') {
      const hist = S.history;
      if (!hist.length) return;
      e.preventDefault();
      let p = pos;
      if (e.key === 'ArrowUp') p = p < 0 ? hist.length - 1 : Math.max(0, p - 1);
      else p = p >= 0 && p + 1 < hist.length ? p + 1 : -1;
      setPos(p);
      setText(p >= 0 ? hist[p] : '');
    }
  };

  const prompt = promptWords(s.modal || '');
  const last = s.log.length ? s.log[s.log.length - 1] : '';

  return h('div', { class: 'mdi' },
    io && h(IoPane, { diag: s.diag, link: s.link }),
    open && h('div', { class: 'mdi-drawer' },
      h('div', { class: 'mdi-dhead' },
        h('span', null, 'Log'),
        h('button', { onClick: () => { atEnd.current = true; update(st => { st.log = []; }, 'log'); } }, 'Clear')),
      h('pre', { class: 'log', ref: logRef, onScroll: scrolled })),
    h('div', { class: 'mdi-bar' },
      prompt && h('span', { class: 'prompt', title: 'Modal state' }, prompt),
      h('span', { class: 'dim' }, '>'),
      h('input', {
        ref: inRef, class: 'mdi-in', type: 'text', value: text, spellcheck: false,
        placeholder: 'MDI',
        onInput: e => setText(e.target.value), onKeyDown: key,
      }),
      h('button', { class: 'mdi-send', onClick: submit, disabled: !text.trim() }, 'Send'),
      h('button', { class: 'mdi-logbtn' + (open ? ' on' : ''), onClick: () => setOpen(o => !o),
                    title: last || 'Toggle console log' },
        last && !open && h('span', { class: 'mdi-last' + (/^error:/i.test(last) ? ' red' : '') }, last),
        h('span', null, open ? 'Log ▼' : 'Log ▲')),
      h('button', { class: 'mdi-iobtn' + (io ? ' on' : ''), onClick: () => setIo(v => !v),
                    title: 'Live I/O monitor' }, 'I/O')));
}
