// Opaque 1-line MDI bar docked below the 2D/3D stage, with an expandable opaque log drawer.
// Press '/' when nothing is focused to jump to MDI; Enter sends; Up/Down walks history.
import { h } from 'preact';
import { useEffect, useLayoutEffect, useRef, useState } from 'preact/hooks';
import { S, update, useStore } from '../store.js';
import { promptWords } from '../parse.js';
import { send } from '../api.js';

const HISTORY_KEEP = 200;

export function Console() {
  const s = useStore();
  const [text, setText] = useState('');
  const [pos, setPos] = useState(-1);
  const [open, setOpen] = useState(false);
  const logRef = useRef(null), inRef = useRef(null), atEnd = useRef(true);

  useEffect(() => {
    const onKey = e => {
      if (e.key !== '/' || e.metaKey || e.ctrlKey || e.altKey) return;
      const a = document.activeElement;
      if (a && (a.tagName === 'INPUT' || a.tagName === 'TEXTAREA' || a.tagName === 'SELECT')) return;
      e.preventDefault();
      inRef.current && inRef.current.focus();
    };
    addEventListener('keydown', onKey);
    return () => removeEventListener('keydown', onKey);
  }, []);

  useLayoutEffect(() => {
    const el = logRef.current;
    if (el && open && atEnd.current) el.scrollTop = el.scrollHeight;
  }, [s.log.length, open]);

  const scrolled = e => {
    const el = e.currentTarget;
    atEnd.current = el.scrollHeight - el.scrollTop - el.clientHeight < 4;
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

  return h('div', { class: 'mdi' + (open ? ' open' : '') },
    open && h('div', { class: 'mdi-drawer' },
      h('div', { class: 'mdi-dhead' },
        h('span', null, 'Log'),
        h('button', { onClick: () => update(st => { st.log = []; }, 'log') }, 'Clear')),
      h('pre', { class: 'log', ref: logRef, onScroll: scrolled }, s.log.join('\n'))),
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
        last && !open && h('span', { class: 'mdi-last' }, last),
        h('span', null, open ? 'Log ▼' : 'Log ▲'))));
}
