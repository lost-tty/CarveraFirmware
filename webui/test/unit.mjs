// What can be checked without a browser: the frames against the simulator's codec, the
// parsers against the machine's texts, and the archive the build packs.
import { execFileSync } from 'child_process';
import { existsSync, readFileSync, writeFileSync, mkdtempSync } from 'fs';
import { gunzipSync } from 'zlib';
import { tmpdir } from 'os';
import { encode, Unframer, T } from '../tools/frame.mjs';
import { parseStatus, parseJob, promptWords, parseListing,
         haltInfo, activeWcs, parseDiag, evalDro, fmtTime, fmtDur } from '../src/parse.js';
import { pieces } from '../src/gcode.js';
import { toolpath } from '../src/toolpath.js';
import { matrices, ray, screen, rotAroundX, rotAroundZ, rotXY, apply } from '../src/scene/math.js';
import { machineModel, chuck, bedZ } from '../src/scene/model.js';
const RACK = { anchor1_x: -358.245, anchor1_y: -234.955, toolrack_offset_x: 355.06,
               toolrack_offset_y: -0.075, toolrack_z: -112.6, anchor2_offset_x: 90,
               anchor2_offset_y: 45, rotation_offset_y: 37.53, bed_z: -160.6 };
import { createSim } from '../src/sim.js';
import { normalizeTools, slotTool, toolLabel, nextToolId, cutterSpan } from '../src/tools.js';

let failed = 0;
const check = (ok, what) => {
  if (!ok) {
    failed++;
    console.log('FAIL', what);
  }
};

// a frame as the simulator's C++ encodes it, byte for byte (skipped when sim/ is absent)
if (existsSync('../sim/main/FrameCodec.h')) {
  const dir = mkdtempSync(tmpdir() + '/frame');
  writeFileSync(`${dir}/f.cpp`, `#include "FrameCodec.h"
int main()
{
    std::string f = frame::encode(0xA2, "watch on");
    fwrite(f.data(), 1, f.size(), stdout);
}`);
  execFileSync('c++', ['-std=c++17', '-I../sim/main', `${dir}/f.cpp`, '-o', `${dir}/f`]);
  const cpp = execFileSync(`${dir}/f`);
  check(Buffer.compare(cpp, encode(T.CTRL_MULTI, 'watch on')) === 0, 'encode matches C++');
}

// frames split anywhere and with noise between them come out whole
const got = [];
const un = new Unframer((t, p) => got.push([t, p.toString()]));
const stream = Buffer.concat([Buffer.from('xx'), encode(T.INFO, 'ok\n'),
                             encode(T.STATUS, '<Idle>')]);
for (const b of stream) un.push(Buffer.from([b]));
check(got.length === 2 && got[0][1] === 'ok\n' && got[1][0] === T.STATUS, 'unframe');

const st = parseStatus('<Run|MPos:-1.000,-2.500,-3.000,0.000,0.000|F:600.0,1200.0,100.0|T:1,-3.5>');
check(st.state === 'Run' && st.fields.MPos.startsWith('-1.000') && st.fields.T === '1,-3.5',
      'status');

const job = parseJob('file run - - 42 50 12 1a2b /sd/gcodes/part.nc\nargs depth=2\n' +
                     'script run - - 3 3 0 0 /sd/macros/m6.ngc\nbp 12 42\n');
check(job.known && job.phase === 'run' && job.line === 42 && job.size === 0x1a2b &&
      job.path === '/sd/gcodes/part.nc' && job.args === 'depth=2' &&
      job.stack.length === 1 && job.stack[0].line === 3 &&
      job.bps.join() === '12,42', 'job heads');
check(!parseJob('none\n').known, 'no job');

check(promptWords('[G1 G54 G17 G21 G90 G94 M5 T1 F600 S0]') === 'G54 G1 G90', 'prompt');
check(promptWords('[G0 G55 G18 G20 G91]') === 'G55 G0 G91 G18 G20', 'prompt extras');

const ls = parseListing('d\t0\t2026-10-07T22:39:04\tgcodes\n' +
                        'f\t24434\t2026-10-07T22:39:04\tconfig.txt\n' +
                        'f\t1048604\t2026-10-07T22:39:04\tdemo 1mb.nc\n');
check(ls.length === 3 && ls[0].dir && ls[0].name === 'gcodes' && !ls[1].dir &&
      ls[1].size === 24434 && ls[2].name === 'demo 1mb.nc' &&
      ls[2].time === '2026-10-07T22:39:04', 'listing');

check(haltInfo('11').text === 'Cover open' && haltInfo('11').action === 'unlock', 'halt decode');
check(haltInfo('21').action === 'reset' && haltInfo('15').action === 'home', 'halt actions');
check(activeWcs('[G1 G55 G17 G90]') === 'G55' && activeWcs('[G0 G90]') === '', 'active wcs');
check(parseDiag('{S:1,8000|V:1,100|G:0}').V === '1,100', 'diag parse');
check(evalDro('-3.175', 50) === -3.175 && evalDro('/2', 50) === 25 && evalDro('*2', 12.5) === 25 &&
      Math.abs(evalDro('50-3.175', 0) - 46.825) < 1e-6 && evalDro('25.4+0.1', 0) === 25.5 &&
      Number.isNaN(evalDro('/0', 10)) && Number.isNaN(evalDro('abc', 10)), 'dro eval');

const kinds = t => pieces(t).filter(([, k]) => k !== 'text').map(([w, k]) => `${w}:${k}`).join(' ');
check(kinds('G1 X10 Y-2.5 F600 (cut)') === 'G1:g X10:axis Y-2.5:axis F600:feed (cut):comment',
      'gcode words');
check(kinds('o100 while [#1 LT 3]') === 'o100:lineno while:m [:punc #1:param LT:op ]:punc',
      'gcode o-word and expression');
check(kinds('#<zprobe> = EXISTS[#<o>]') === '#<zprobe>:param EXISTS:op [:punc #<o>:param ]:punc',
      'gcode multi-letter op');
check(kinds('o<atc_change> call [0]') === 'o<atc_change>:sub call:m [:punc ]:punc',
      'gcode named sub');
check(kinds('M6 T2 ; change') === 'M6:m T2:tool ; change:comment', 'gcode tool');
check(pieces('G1 X1').map(([w]) => w).join('') === 'G1 X1', 'gcode pieces cover the line');

// a program's moves: lines, relative and inch moves, an arc by R and a full circle by I
const near = (a, b) => Math.abs(a - b) < 1e-3;
const end = tp => Array.from(tp.points.slice(-3));
let tp = toolpath(['G21 G90', 'G0 X10 Y5 (to the start)', 'G1 Z-1 F100', 'G91 X2', 'G90',
                   '#1 = 3', 'G1 X[#1]']);
check(tp.cuts.length === 3 && tp.cuts[0] === 0 && tp.cuts[1] === 1 && tp.lines[2] === 4 &&
      end(tp).join() === '12,5,-1', 'straight moves');
tp = toolpath(['G20 G0 X1 Y0']);
check(near(end(tp)[0], 25.4), 'inches');
tp = toolpath(['G0 X0 Y0', 'G2 X10 Y10 R10']);
const mid = tp.points.length / 2 - (tp.points.length / 2) % 3;
check(near(end(tp)[0], 10) && near(end(tp)[1], 10) &&
      tp.points.every((v, k) => k % 3 !== 0 || v >= -1e-3) &&
      near(Math.hypot(tp.points[mid] - 10, tp.points[mid + 1]), 10), 'arc by R');
tp = toolpath(['G0 X5 Y0', 'G2 X5 Y0 I-5 J0']);
const within = (a, b) => Math.abs(a - b) < 0.01;   // the pieces' corners, not the circle
check(within(tp.hi[0], 5) && within(tp.lo[0], -5) && within(tp.hi[1], 5) &&
      within(tp.lo[1], -5), 'full circle');
tp = toolpath(['G53 G0 Z-5', 'o100 sub', 'G1 X1']);
check(tp.cuts.length === 1 && tp.points[2] === 0, 'machine moves and subs left out');
tp = toolpath(['G0 X0 Y0 Z3', 'G98', 'G83 X10 Y20 Z-2 R1 Q0.5 F100', 'X15 Y20', 'G80']);
check(tp.cuts.filter(Boolean).length === 2 && near(end(tp)[2], 3) && near(tp.lo[2], -2),
      'canned drill cycle G83 + modal hole + G98 retract');
tp = toolpath(['G0 X5 Y5 Z2', 'G10 L20 P0 X0 Y0', 'G92 Z0', 'M496.5 X1 Y1']);
check(tp.cuts.length === 1 && near(end(tp)[0], 5), 'non-motion G10/G92/M496 skipped');
tp = toolpath(['G0 X5 Y0 Z0', 'G3 X5 Y0 I-5 J0 Z-3 P3']);
check(tp.cuts.length >= 200 && near(end(tp)[2], -3), 'multi-turn helix P3');

// browser-side runtime estimation, lineTime table, tool tracking, and metadata
tp = toolpath([
  'G21 G90 G54',
  'M6 T1',
  'M3 S12000',
  'G0 X0 Y0 Z5',
  'G1 X60 Y0 F600',
  'G4 P2',
  'M6 T2',
  'G93',
  'G1 X60 Y10 A90 F2',
  'G94',
  'M5',
]);
// M6 T1 (+10s) + G0 (5mm/50=0.1s) + G1 60mm @ 10mm/s (6s) + G4 P2 (2s) + M6 T2 (+10s) + G93 F2 (30s) = 58.1s
check(tp.toolList.join() === '1,2' && tp.info.tools.join() === '1,2', 'toolpath tools');
check(tp.info.rpm === 12000 && tp.info.wcs === 'G54' && tp.info.flags === 'A,G93', 'toolpath info');
check(tp.info.est === 58 && tp.lineTime && near(tp.lineTime[5], 16.1) && near(tp.lineTime[9], 58.1),
      'toolpath lineTime and est');
check(tp.info.x === '0.0..60.0' && tp.info.y === '0.0..10.0' && tp.info.a === '0..90', 'toolpath bounds');
tp = toolpath(['o100 while [#1 LT 2]', 'G1 X10 F600', 'o100 endwhile']);
check(tp.lineTime === null && tp.info.est === 0, 'loop disables runtime estimate');

// the camera: its target in the middle of the view, the ray through the middle through it
const cam = { target: [-200, -100, -150], yaw: -35, pitch: 35, scale: 0.5 };
const mx = matrices(cam, 800, 600);
const c = screen(mx, cam.target, 800, 600);
check(near(c[0], 400) && near(c[1], 300), 'target in the middle');
const r = ray(mx, 400, 300, 800, 600);
const back = cam.target.map((v, k) => v - r.origin[k]);
const along = back[0] * r.dir[0] + back[1] * r.dir[1] + back[2] * r.dir[2];
check(Math.hypot(...back.map((v, k) => v - r.dir[k] * along)) < 1e-2, 'ray through the target');
const side = screen(mx, [cam.target[0] + 50 * mx.right[0], cam.target[1] + 50 * mx.right[1],
                         cam.target[2]], 800, 600);
check(near(side[0], 500) && near(side[1], 300), 'scale: 50 mm right is 100 px right');
const id4 = new Float32Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
const rot90 = apply(rotAroundX(id4, 10, 20, 90), [5, 10, 30]);
check(near(rot90[0], 5) && near(rot90[1], 0) && near(rot90[2], 20), 'rotAroundX 90 deg around (10,20)');

// the model: the block at anchor2's corner, a tall anchor, the round stock in the chuck
const block = { x: RACK.anchor1_x + 90, y: RACK.anchor1_y + 45, w: 100, d: 80, h: 30, z: 0 };
let parts = machineModel(RACK, { mount: 'anchor2', tall: [false, true], blockOn: true, block });
const stock = parts.find(p => p.colour === 'stock');
check(stock && near(stock.min[0], RACK.anchor1_x + 90) && near(stock.max[2] - stock.min[2], 30),
      'block on the bed');
const arms = parts.filter(p => p.colour === 'anchor');
check(arms.length === 2 && near(arms[0].max[2], -160.6 + 3.18 + 15) &&
      near(arms[0].max[0], RACK.anchor1_x + 90), 'the tall anchor2');
parts = machineModel(RACK, { mount: 'rotary', round: { dia: 24, len: 90 }, block });
const round = parts.find(p => p.kind === 'xcyl' && p.colour === 'stock');
const axis = chuck(RACK);
check(!parts.some(p => p.kind === 'box' && p.colour === 'stock') && round && round.r === 12 &&
      near(round.at[0], axis.x) && near(round.at[1], axis.y) && near(round.at[2], axis.z),
      'the round stock in the chuck, no block');

check(fmtTime(0) === '0:00' && fmtTime(-5) === '0:00' && fmtTime(65.9) === '1:05' &&
      fmtTime(3661) === '1:01:01', 'fmtTime');
check(fmtDur(45) === '45s' && fmtDur(80) === '1m 20s' && fmtDur(3600) === '1h 00m' &&
      fmtDur(4080) === '1h 08m', 'fmtDur');
check(near(bedZ({}, RACK), -160.6) && near(bedZ({ bedZ: -158.2 }, RACK), -158.2) &&
      near(chuck(RACK, { bedZ: -158.2 }).z, -158.2 + 3.18 + 51.82), 'bedZ override');
check(chuck(RACK, { round: { jawMode: 1 } }).jawMode === 1 &&
      near(chuck(RACK, { round: { jawMode: 1 } }).faceX, chuck(RACK, {}).faceX) &&
      near(chuck(RACK, { round: { jawMode: 3 } }).x, chuck(RACK, {}).faceX + 8.9),
      'reversed chuck jaw steps 1..3 keep chuck face fixed');

// tool library + ATC rack slot assignment (/sd/tools.json)
const defDb = normalizeTools(null);
check(defDb.library.length === 0 && slotTool(defDb, 1) === null && slotTool(defDb, 6) === null,
      'default tool library starts empty');
const customDb = normalizeTools({
  library: [{ id: 'a', name: '4mm Endmill', shape: 'flat', dia: 4 }, { id: 'bad', name: '', dia: -1 }],
  rack: { 1: 'a', 2: 'missing' },
});
check(customDb.library.length === 1 && slotTool(customDb, 1).name === '4mm Endmill' &&
      slotTool(customDb, 1).loc === 12 && slotTool(customDb, 1).shank === 4 &&
      slotTool(customDb, 2) === null && toolLabel(slotTool(customDb, 1)) === '4mm Endmill (4mm)' &&
      nextToolId(customDb) === 't1', 'normalizeTools filters invalid entries and preserves geometry');
const eng = { shape: 'cone', dia: 3.175, angle: 60, tip: 0.1 };
const tm5 = { shape: 'thread', dia: 4, angle: 60, tip: 0.1, neck: 3.0 };
check(cutterSpan({ shape: 'flat', dia: 4 }, 1)[0] === 0 &&
      near(cutterSpan({ shape: 'ball', dia: 4 }, 0)[0], 0) &&
      near(cutterSpan(eng, 0)[0], 0) && cutterSpan(eng, 0.5 * 0.5)[0] > 0.7 &&
      cutterSpan(tm5, 1.8 * 1.8)[1] < Infinity && cutterSpan({ shape: 'flat', dia: 4 }, 9) === null,
      'cutterSpan matches flat, ball, cone/engraver, and thread mill geometry');
const extDb = normalizeTools({
  meta: { units: 'mm' },
  tools: [
    { name: 'Two-Flute Ball Nose', type: 'ball_nose', quantity: 3,
      geometry: { diameterMm: 6, shankDiameterMm: 6, fluteLengthMm: 18, flutes: 2, lengthToCollarMm: 31.8, overallLengthMm: 50 } },
    { name: 'Engraving', type: 'engraving', quantity: 0,
      geometry: { shankDiameterMm: 3.175, angleDeg: 30, tipDiameterMm: 0.3, overallLengthMm: 38 } },
    { name: 'Thread Milling M4', type: 'thread_mill',
      geometry: { diameterMm: 3.15, shankDiameterMm: 3.175, fluteLengthMm: 12, angleDeg: 60, pitchMm: 0.7 } },
    { name: 'Drill Bit', type: 'drill',
      geometry: { diameterMm: 2, shankDiameterMm: 3.175, fluteLengthMm: 12 } },
  ],
});
check(extDb.library.length === 4 &&
      extDb.library[0].type === 'ball_nose' &&
      extDb.library[0].oal === 50 && extDb.library[0].flutes === 2 && extDb.library[0].qty === 3 &&
      extDb.library[1].type === 'engraving' && near(extDb.library[1].dia, 3.175) &&
      extDb.library[1].angle === 30 && near(extDb.library[1].tip, 0.3) && extDb.library[1].qty === 0 &&
      extDb.library[2].type === 'thread_mill' && near(extDb.library[2].tip, 0.0875) &&
      extDb.library[3].type === 'drill' && extDb.library[3].angle === 118,
      'normalizeTools imports external { meta, tools } geometry schema');

// 3D stock removal simulator (3-axis heightfield + rapid-in-stock warning + 4-axis rotary voxels)
const simTp = toolpath(['G90', 'T1 M6', 'G0 X5 Y5 Z12', 'G1 Z5 F300', 'G1 X25 Y5 F300', 'G0 X5 Y15 Z5']);
const simHold = { mount: 'none', tall: [false, false], blockOn: true,
                  block: { x: 0, y: 0, z: 0, w: 40, d: 30, h: 10 }, round: { dia: 30, len: 60 } };
const simDb = normalizeTools({ library: [{ id: 't1', name: 'Flat', type: 'end_mill', dia: 3.175 }], rack: { 1: 't1' } });
const simRes = createSim(simTp, simHold, RACK, [0, 0, -160.6], [], simDb).advanceTo(simTp.cuts.length);
check(simRes.mesh.length > 0 && simRes.counts.rapid >= 1 && simRes.counts.bed === 0,
      '3-axis sim carves stock and flags rapid-in-stock collision');
const rotTp = toolpath(['G90', 'T1 M6', 'G0 X10 Y0 Z20 A0', 'G1 Z10 F300', 'G1 A90 F300']);
const rotHold = { mount: 'rotary', tall: [false, false], blockOn: false,
                  block: { x: 0, y: 0, z: 0, w: 40, d: 30, h: 10 }, round: { dia: 30, len: 40, jawMode: 0 } };
const rotC = chuck(RACK, rotHold);
const rotRes = createSim(rotTp, rotHold, RACK, [rotC.x, rotC.y, rotC.z], [], simDb).advanceTo(rotTp.cuts.length);
check(rotRes.mesh.length > 0 && near(rotRes.a, 90), '4-axis rotary voxel sim carves and tracks A');

// WCS XY rotation math and rotated 3-axis sim tip + anchor collision
const [rx90, ry90] = rotXY(10, 0, 90);
check(near(rx90, 0) && near(ry90, 10), 'rotXY rotates +X by +90° CCW to +Y');
const rz90 = apply(rotAroundZ(id4, 100, 50, 90), [110, 50, -5]);
check(near(rz90[0], 100) && near(rz90[1], 60) && near(rz90[2], -5), 'rotAroundZ pivots around (ox, oy)');
const rotAnchor = [{ kind: 'box', colour: 'anchor', min: [95, 65, -165], max: [105, 80, -145] }];
const rotSimTp = toolpath(['G90', 'T1 M6', 'G0 X20 Y0 Z12', 'G1 Z5 F300']);
const rotSim0 = createSim(rotSimTp, simHold, RACK, [100, 50, -160.6], rotAnchor, simDb, 0).advanceTo(rotSimTp.cuts.length);
const rotSim90 = createSim(rotSimTp, simHold, RACK, [100, 50, -160.6], rotAnchor, simDb, 90).advanceTo(rotSimTp.cuts.length);
check(near(rotSim90.tip[0], 100) && near(rotSim90.tip[1], 70) &&
      rotSim0.counts.anchor === 0 && rotSim90.counts.anchor >= 1,
      'rotated 3-axis sim transforms tip and anchor checks into MCS');
const g52Tp = toolpath(['G90', 'G52 X30 Y20', 'G0 X5 Y0 Z12', 'G1 Z5 F300']);
check(g52Tp.cuts.length === 2 && near(g52Tp.hi[0], 5), 'toolpath skips non-motion G52');
const g52Sim = createSim(g52Tp, simHold, RACK, [130, 70, -160.6], [], simDb, 90, [100, 50, -160.6]).advanceTo(g52Tp.cuts.length);
check(near(g52Sim.tip[0], 80) && near(g52Sim.tip[1], 85), 'sim rotates G52-shifted tip around G54 pivot');

// the archive: each entry gunzips to the built file
const cpio = readFileSync('dist/web.cpio');
const names = [];
for (let at = 0; ;) {
  check(cpio.toString('latin1', at, at + 6) === '070701', 'cpio magic');
  const field = i => parseInt(cpio.toString('latin1', at + 6 + i * 8, at + 14 + i * 8), 16);
  const size = field(6), namesize = field(11);
  const name = cpio.toString('latin1', at + 110, at + 110 + namesize - 1);
  if (name === 'TRAILER!!!') break;
  const data = at + ((110 + namesize + 3) & ~3);
  const plain = gunzipSync(cpio.subarray(data, data + size));
  check(Buffer.compare(plain, readFileSync('dist/' + name.replace(/\.gz$/, ''))) === 0, name);
  names.push(name);
  at = (data + size + 3) & ~3;
}
check(names.join() === 'index.html.gz,app.js.gz,app.css.gz,head.bin.gz', 'cpio entries');

console.log(failed ? `${failed} failed` : 'OK');
process.exit(failed ? 1 : 0);
