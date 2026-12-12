// The page, its script and its style, each gzipped on its own and packed as a cpio "newc"
// archive the firmware links into flash (webserver.md): it finds `index.html.gz` for
// `/index.html` and sends the bytes as they are, with Content-Encoding: gzip.
import { build } from 'esbuild';
import { execFileSync } from 'child_process';
import { mkdirSync, readFileSync, writeFileSync } from 'fs';

const BUDGET = 64 * 1024;          // the flash the archive may take

mkdirSync('dist/web', { recursive: true });
await build({
  entryPoints: ['src/main.js'], bundle: true, minify: true, format: 'iife', target: 'es2020',
  legalComments: 'none', outfile: 'dist/app.js',
});
await build({
  entryPoints: ['src/style.css'], bundle: true, minify: true, outfile: 'dist/app.css',
});
const css = readFileSync('dist/app.css', 'utf8').trim();
const js = readFileSync('dist/app.js', 'utf8').trim().replace(/<\/script/gi, '<\\/script');
const html = readFileSync('src/index.html', 'utf8')
  .replace(/\n\s*/g, '')
  .replace('/*CSS*/', () => css)
  .replace('/*JS*/', () => js);
writeFileSync('dist/index.html', html);

const files = ['index.html'];
const entries = files.map(name => {
  const gz = execFileSync('zopfli', ['--gzip', '-c', `dist/${name}`]);
  writeFileSync(`dist/web/${name}.gz`, gz);
  return { name: `${name}.gz`, data: gz };
});

// newc: "070701", thirteen 8-digit hex fields, the name with its NUL, data, each padded to 4
const pad = n => Buffer.alloc((4 - (n % 4)) % 4);
const hex = v => v.toString(16).padStart(8, '0');
const parts = [];
const mtime = Math.floor(Date.now() / 1000);
let ino = 1;
for (const e of [...entries, { name: 'TRAILER!!!', data: Buffer.alloc(0) }]) {
  const name = Buffer.from(e.name + '\0');
  const mode = e.name === 'TRAILER!!!' ? 0 : 0o100644;
  const head = '070701' + [ino++, mode, 0, 0, 1, e.name === 'TRAILER!!!' ? 0 : mtime, e.data.length, 0, 0, 0, 0, name.length, 0]
    .map(hex).join('');
  parts.push(Buffer.from(head), name, pad(110 + name.length), e.data, pad(e.data.length));
}
const cpio = Buffer.concat(parts);
writeFileSync('dist/web.cpio', cpio);

for (const e of entries)
  console.log(`${e.name.padEnd(16)} ${String(e.data.length).padStart(6)} B`);
console.log(`web.cpio         ${String(cpio.length).padStart(6)} B, ` +
            `${(cpio.length / BUDGET * 100).toFixed(0)}% of ${BUDGET / 1024} KiB`);
if (cpio.length > BUDGET) {
  console.error('over budget');
  process.exit(1);
}
