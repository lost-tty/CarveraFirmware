// The machine as the user sets it up, as the simulator has it (sim/main/Workholding.h): what
// is fitted at the bed's left end (one of the anchors the block rests against, or the rotary
// module, whose round stock takes the block's place), the block, the round stock, the tools
// T1..T6 with their bits and lengths; and where the machine's config puts the anchors, the
// rack and the chuck, asked of it at each connection.
import { S, update, log } from './store.js';
import { getConfig, setConfig, fetchFile, putFile } from './api.js';
import { parseStatus, nums } from './parse.js';
import { hasRack, bedZ, probeLength } from './scene/model.js';
export { hasRack, probeLength };
import { TOOLS_PATH, normalizeTools, slotTool, toolShape } from './tools.js';

export const MOUNTS = ['none', 'anchor1', 'anchor2', 'rotary'];

const DEF_BLOCK = { x0: 0, x1: 100, y0: 0, y1: 80, z0: -12, z1: 0 };
const DEF_ROUND = { dia: 24, x0: 0, x1: 90, len: 90, jawMode: 0 };

const DEFAULTS = {
  mount: 'none', tall: [false, false], blockOn: true, scrap: 0,
  block: DEF_BLOCK,
  round: DEF_ROUND,
};

export function blockWcs(b) {
  if (b && Number.isFinite(b.x0) && Number.isFinite(b.x1) &&
      Number.isFinite(b.y0) && Number.isFinite(b.y1) &&
      Number.isFinite(b.z0) && Number.isFinite(b.z1)) return b;
  if (b && b.w > 0 && b.d > 0 && b.h > 0) {
    return { x0: 0, x1: b.w, y0: 0, y1: b.d, z0: -b.h, z1: 0 };
  }
  return DEF_BLOCK;
}

export function roundWcs(r) {
  if (!r || typeof r !== 'object') return DEF_ROUND;
  const dia = Math.max(1, Number.isFinite(r.dia) ? r.dia : 24);
  const jawMode = r.jawMode || 0;
  const x0 = Number.isFinite(r.x0) ? r.x0 : 0;
  const x1 = Number.isFinite(r.x1) ? r.x1 : (r.len > 0 ? x0 + r.len : 90);
  return { dia, x0, x1, len: Math.max(5, Math.abs(x1 - x0)), jawMode };
}

export function setup() {
  const s = { ...DEFAULTS, ...S.setup };
  s.block = blockWcs(s.block);
  s.round = roundWcs(s.round);
  if (!Number.isFinite(s.bedZ) && Number.isFinite(S.rack && S.rack.bed_z)) {
    s.bedZ = S.rack.bed_z;
  }
  return s;
}

export function setSetup(patch) {
  update(s => { s.setup = { ...setup(), ...patch }; }, 'setup');
}

// the rack, the anchors and the chuck where the machine's config puts them
export const rack = () => S.rack || {};

const KEYS = ['anchor1_x', 'anchor1_y', 'anchor2_offset_x', 'anchor2_offset_y',
              'toolrack_offset_x', 'toolrack_offset_y', 'toolrack_z',
              'rotation_offset_y', 'bed_z'];

const reportErr = (what, e) => {
  const msg = `${what}: ${e.message}`;
  log('error:' + msg);
  update(s => { s.err = msg; });
};

export function saveBedZ(z) {
  const v = +z.toFixed(2);
  update(s => {
    s.rack = { ...s.rack, bed_z: v };
    if (s.setup && 'bedZ' in s.setup) {
      const next = { ...s.setup };
      delete next.bedZ;
      s.setup = next;
    }
  }, 'setup');
  if (S.link === 'up') setConfig('coordinate.bed_z', v).catch(e => reportErr('Save bed_z failed', e));
}

export async function askRack() {
  const got = {};
  for (const k of KEYS) {
    try {
      const v = parseFloat(await getConfig('coordinate.' + k));
      if (Number.isFinite(v)) got[k] = v;
    } catch (e) {
      if (e.message !== '404') log(`Config coordinate.${k} failed: ${e.message}`);
    }
  }
  update(s => { s.rack = got; }, 'rack');
}

let toolSaveTimer = 0;

export async function askTools() {
  try {
    const text = await fetchFile(TOOLS_PATH);
    const db = normalizeTools(JSON.parse(text));
    update(s => { s.tools = db; }, 'tools');
  } catch (e) {
    if (e.message !== '404') reportErr('Load tools.json failed', e);
  }
}

export function saveTools(db) {
  const clean = normalizeTools(db);
  update(s => { s.tools = clean; }, 'tools');
  clearTimeout(toolSaveTimer);
  toolSaveTimer = setTimeout(() => {
    if (S.link !== 'up') return;
    putFile(TOOLS_PATH, JSON.stringify(clean, null, 2))
      .catch(e => reportErr('Save tools.json failed', e));
  }, 400);
}

// The fitted anchor's inside corner; null without one.
export function anchorCorner(h, r) {
  if (!hasRack(r) || (h.mount !== 'anchor1' && h.mount !== 'anchor2')) return null;
  const two = h.mount === 'anchor2';
  return [r.anchor1_x + (two ? (r.anchor2_offset_x || 0) : 0),
          r.anchor1_y + (two ? (r.anchor2_offset_y || 0) : 0)];
}

// Place the WCS-defined blank in machine coordinates {x, y, z (above bedZ), w, d, h}.
// When WCS offset is known, stock is locked to active G54 (Heidenhain BLK FORM style);
// offline, it rests at the anchor (or default bed corner) flush on the bed.
export function blockPlaced(h, r, offset = null, known = false) {
  const b = blockWcs(h.block);
  const x0 = Math.min(b.x0, b.x1), x1 = Math.max(b.x0, b.x1);
  const y0 = Math.min(b.y0, b.y1), y1 = Math.max(b.y0, b.y1);
  const z0 = Math.min(b.z0, b.z1), z1 = Math.max(b.z0, b.z1);
  const w = Math.max(1, x1 - x0), d = Math.max(1, y1 - y0), hgt = Math.max(0.5, z1 - z0);
  if (known && offset) {
    return { x: offset[0] + x0, y: offset[1] + y0, z: offset[2] + z0 - bedZ(h, r), w, d, h: hgt };
  }
  if (!hasRack(r)) return null;
  const c = anchorCorner(h, r);
  const scrap = Math.max(0, h.scrap || 0);
  return { x: c ? c[0] : r.anchor1_x + 20, y: c ? c[1] : r.anchor1_y + 20, z: scrap, w, d, h: hgt };
}

// Active tool from status T:n,tlo; length derived from probe length + firmware TLO.
export function heldTool() {
  const t = parseStatus(S.status || '').fields.T;
  if (!t) return { n: -1, len: 0, dia: 0, tlo: 0 };
  const parts = t.split(',');
  const n = parseInt(parts[0], 10);
  const tlo = parts.length > 1 ? parseFloat(parts[1]) : NaN;
  const tloVal = isFinite(tlo) ? tlo : 0;
  if (isNaN(n) || n < 0) return { n: -1, len: 0, dia: 0, tlo: tloVal };
  const base = probeLength(rack());
  if (n === 0) return { n, len: base, dia: 2, tlo: tloVal };
  const spec = slotTool(S.tools, n);
  const fallback = spec && spec.oal > 12 ? spec.oal - 12 : base;
  return { n, len: isFinite(tlo) ? Math.max(5, base + tlo) : fallback,
           dia: spec ? spec.dia : 3.175, shape: spec ? toolShape(spec) : 'flat',
           name: spec ? spec.name : '', tlo: tloVal };
}

// The A axis's angle, as the status says it.
export const angleA = () => nums(parseStatus(S.status || '').fields.MPos)[3] || 0;
