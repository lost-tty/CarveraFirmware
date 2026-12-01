// The texts the job view shows: the job's file when it is loaded, a macro's when it first
// runs, fetched from the card one at a time and kept by path and size, so a reload or the
// machine's restart finds them again. A file the firmware will not send is asked for three
// times, two seconds apart.
import { S, update } from './store.js';
import { fetchFile } from './api.js';

const KEEP_BYTES = 2e6;            // of programs in the page's storage, the oldest go first

const lines = {};                  // by path: the split text of what is kept
const refused = {};                // by path: how often the firmware would not send it
const queue = [];
let fetching = '', retryAt = 0;

export function programLines(path) {
  if (lines[path]) return lines[path];
  const kept = Object.values(S.programs).find(p => p.path === path);
  if (!kept) return null;
  return (lines[path] = kept.text.split('\n').map(l => l.replace(/\r$/, '')));
}

export const refusedTimes = path => refused[path] || 0;

export function again(path) {
  delete refused[path];
  want(path);
}

function want(path) {
  if (!programLines(path) && fetching !== path && !queue.includes(path)) queue.push(path);
}

function keep(path, size, text) {
  update(s => {
    for (const k of Object.keys(s.programs))
      if (s.programs[k].path === path) delete s.programs[k];
    s.programs[`${path} ${size}`] = { path, text, at: Date.now() };
    let total = 0;
    const byAge = Object.entries(s.programs).sort((a, b) => b[1].at - a[1].at);
    for (const [k, p] of byAge) {
      total += p.text.length;
      if (total > KEEP_BYTES && k !== `${path} ${size}`) delete s.programs[k];
    }
  }, 'programs');
}

let jobKey = '';

// Once a frame, or whenever the job's heads change.
export function tick() {
  const j = S.job;
  const key = j.known ? `${j.path} ${j.size}` : '';
  if (key !== jobKey) {
    jobKey = key;
    // the same path with another size is another file
    if (j.known && !S.programs[key]) {
      delete lines[j.path];
      delete refused[j.path];
      queue.unshift(j.path);
    }
  }
  for (const l of j.stack || [])
    if (!refused[l.path] || refused[l.path] < 3) want(l.path);
  if (fetching || !queue.length || S.link !== 'up' || Date.now() < retryAt) return;
  const path = (fetching = queue.shift());
  const size = j.known && j.path === path ? j.size : 0;
  fetchFile(path).then(text => {
    fetching = '';
    delete lines[path];
    keep(path, size, text);
  }, () => {
    fetching = '';
    if ((refused[path] = (refused[path] || 0) + 1) < 3) {
      queue.push(path);
      retryAt = Date.now() + 2000;
    }
    update(() => {});
  });
}
