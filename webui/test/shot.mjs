// The built page in a headless browser against a machine played back from a few events, no
// server: a picture of each tab in shots/. Run it outside the sandbox:
//   node test/shot.mjs [width height]
import { chromium } from 'playwright';
import { readFileSync, mkdirSync } from 'fs';

const [w, h] = [+(process.argv[2] || 1400), +(process.argv[3] || 820)];
const program = readFileSync('gcode/bracket_v3.nc', 'latin1');
const ev = (name, data) => `event: ${name}\n` + data.split('\n').map(l => `data: ${l}\n`).join('') +
                           '\n';
const events = 'retry: 60000\n\n' +
  ev('status', '<Run|MPos:-152.105,-80.105,-3.000,0.000,0.000|WPos:-27.105,-27.105,0.000,0.000,' +
     '0.000|F:5657.0,6000.0,100.0|S:9800.0,10000.0,100.0,0,40.0|T:1,0.000>') +
  ev('modal', '[G1 G54 G17 G21 G90 G94 M3 M9 T1 F6000.0000 S10000.0000]') +
  ev('job', `file run - - 42 50 125 ${program.length.toString(16)} /sd/gcodes/bracket_v3.nc`) +
  ev('info', 'Smoothie Running @100MHz\nversion = dev\nok');
const replies = {
  '/cmd/progress': 'file: /sd/gcodes/bracket_v3.nc, 37 % complete, elapsed time: 00:02:05',
  '/fs/sd/gcodes/': 'f\t4689\t2026-10-08T11:30:00\tbracket_v3.nc\n' +
                    'f\t849\t2026-10-08T11:30:00\tname_tag.nc\n' +
                    'd\t0\t2026-10-08T11:30:00\told\n',
  '/fs/sd/gcodes/bracket_v3.nc': program,
};

mkdirSync('shots', { recursive: true });
const b = await chromium.launch();
const p = await b.newPage({ viewport: { width: w, height: h } });
p.on('console', m => console.log('[page]', m.text()));
p.on('pageerror', e => console.log('[page error]', e.message));
await p.route('http://machine.test/**', r => {
  const path = decodeURIComponent(new URL(r.request().url()).pathname);
  if (path === '/events')
    return r.fulfill({ body: events, contentType: 'text/event-stream' });
  if (path === '/cmd') return r.fulfill({ status: 202, body: '' });
  if (path in replies) return r.fulfill({ body: replies[path] });
  if (path.startsWith('/cmd/') || path.startsWith('/fs/')) return r.fulfill({ status: 404 });
  const name = path === '/' ? 'index.html' : path.slice(1);
  const type = { html: 'text/html', js: 'text/javascript', css: 'text/css' }[name.split('.').pop()];
  try {
    return r.fulfill({ body: readFileSync('dist/' + name), contentType: type });
  } catch (e) {
    return r.fulfill({ status: 404 });
  }
});
// the machine's stream stays open: an EventSource that plays the events back and keeps quiet
await p.addInitScript(({ text, size }) => {
  window.EventSource = class {
    constructor() {
      this.on = {};
      setTimeout(() => {
        if (this.onopen) this.onopen();
        for (const rec of text.split('\n\n')) {
          const name = (rec.match(/^event: (.*)$/m) || [])[1];
          const data = [...rec.matchAll(/^data: (.*)$/gm)].map(m => m[1]).join('\n');
          if (name && this.on[name]) this.on[name].forEach(f => f({ data }));
        }
        // then a cut: round a 20 mm circle at 1200 mm/min, a line of the job each 0.5 s
        const t0 = Date.now();
        const emit = (name, data) => (this.on[name] || []).forEach(f => f({ data }));
        setInterval(() => {
          const t = (Date.now() - t0) / 1000, a = t * 1200 / 60 / 20;
          const x = -152.105 + 20 * Math.cos(a), y = -80.105 + 20 * Math.sin(a);
          const z = -3 - Math.min(1, t / 4);
          emit('status', `<Run|MPos:${x.toFixed(3)},${y.toFixed(3)},${z.toFixed(3)},0.000,` +
               `0.000|WPos:${(x + 125).toFixed(3)},${(y + 53).toFixed(3)},${(z + 3).toFixed(3)},` +
               `0.000,0.000|F:1200.0,1200.0,100.0|S:9800.0,10000.0,100.0,0,40.0|T:1,0.000>`);
        }, 40);
        setInterval(() => {
          const line = 42 + Math.floor((Date.now() - t0) / 500);
          emit('job', `file run - - ${line} ${line + 8} 125 ${size} ` +
                      '/sd/gcodes/bracket_v3.nc');
        }, 500);
      }, 50);
    }
    addEventListener(name, f) {
      (this.on[name] = this.on[name] || []).push(e => {
        if (name === 'status') this.last = e.data;
        f(e);
      });
    }
  };
}, { text: events, size: program.length.toString(16) });
await p.goto('http://machine.test/');
await p.waitForTimeout(4000);
// the view with the program and the track, then the ring over a point clicked on the bed
await p.click('.rail button[title=job]');
await p.waitForTimeout(500);
await p.screenshot({ path: 'shots/view.png' });
const view = await p.locator('.view3d canvas').boundingBox();
await p.mouse.click(view.x + view.width / 2, view.y + view.height * 0.35);
await p.waitForTimeout(300);
await p.screenshot({ path: 'shots/ring.png' });
await p.keyboard.press('Escape');
console.log('shots/view.png, shots/ring.png');
for (const tab of ['jog', 'job', 'files', 'setup']) {
  await p.click(`.rail button[title=${tab}]`);
  await p.waitForTimeout(800);
  await p.screenshot({ path: `shots/${tab}.png` });
  console.log(`shots/${tab}.png`);
}
// the rotary module with its round stock, the tool in the spindle under the nose
await p.click('text=4th axis');
await p.waitForTimeout(500);
await p.screenshot({ path: 'shots/rotary.png' });
console.log('shots/rotary.png');
// the axes over the whole view, then X alone
await p.click('.panel:nth-child(2) .pbtns button:last-child');
await p.waitForTimeout(500);
await p.screenshot({ path: 'shots/axes-full.png' });
const box = await p.locator('.panel:nth-child(2) canvas').boundingBox();
await p.mouse.click(box.x + 12, box.y + 20);
await p.waitForTimeout(500);
await p.screenshot({ path: 'shots/axes-x.png' });
console.log('shots/axes-full.png, shots/axes-x.png');
await b.close();
