// The machine as the user sets it up, as the simulator has it (sim/main/Workholding.h): what
// is fitted at the bed's left end (one of the anchors the block rests against, or the rotary
// module, whose round stock takes the block's place), the block, the round stock, the tools
// T1..T6 with their bits and lengths; and where the machine's config puts the anchors, the
// rack and the chuck, asked of it at each connection.
import { S, update } from './store.js';
import { getConfig } from './api.js';
import { parseStatus, nums } from './parse.js';
import { RACK } from './scene/model.js';

export const MOUNTS = ['none', 'anchor1', 'anchor2', 'rotary'];

const DEFAULTS = {
  mount: 'none', tall: [false, false], blockOn: true,
  block: { x: -250, y: -140, w: 100, d: 80, h: 30, z: 0 },
  round: { dia: 24, len: 90, jawMode: 0 },
};

export function setup() {
  return { ...DEFAULTS, ...S.setup };
}

export function setSetup(patch) {
  update(s => { s.setup = { ...setup(), ...patch }; }, 'setup');
}

// the rack, the anchors and the chuck where the machine's config puts them
export const rack = () => ({ ...RACK, ...S.rack });

const KEYS = ['anchor1_x', 'anchor1_y', 'anchor2_offset_x', 'anchor2_offset_y',
              'toolrack_offset_x', 'toolrack_offset_y', 'toolrack_z'];

export async function askRack() {
  const got = {};
  for (const k of KEYS) {
    try {
      got[k] = parseFloat(await getConfig('coordinate.' + k));
    } catch (e) {
      // not in this config: the default stands
    }
  }
  update(s => { s.rack = got; }, 'rack');
}

// The fitted anchor's inside corner; null without one.
export function anchorCorner(h, r) {
  if (h.mount !== 'anchor1' && h.mount !== 'anchor2') return null;
  const two = h.mount === 'anchor2';
  return [r.anchor1_x + (two ? r.anchor2_offset_x : 0),
          r.anchor1_y + (two ? r.anchor2_offset_y : 0)];
}

// The block as it sits: its corner against the fitted anchor's, else where it was set.
export function blockPlaced(h, r) {
  const c = anchorCorner(h, r);
  return c ? { ...h.block, x: c[0], y: c[1] } : h.block;
}

// The probe's length below the nose, from where the rack seats it (sim/main/SimBoard.h).
export const probeLength = r => r.toolrack_z - (-160.6 + 3.18 + 8.16);

// Active tool from status T:n,tlo; length derived from probe length + firmware TLO.
export function heldTool() {
  const t = parseStatus(S.status || '').fields.T;
  if (!t) return { n: -1, len: 0, dia: 0 };
  const parts = t.split(',');
  const n = parseInt(parts[0], 10);
  if (isNaN(n) || n < 0) return { n: -1, len: 0, dia: 0 };
  const base = probeLength(rack());
  if (n === 0) return { n, len: base, dia: 2 };
  const tlo = parts.length > 1 ? parseFloat(parts[1]) : NaN;
  return { n, len: isFinite(tlo) ? Math.max(5, base + tlo) : 30, dia: 3.175 };
}

// The A axis's angle, as the status says it.
export const angleA = () => nums(parseStatus(S.status || '').fields.MPos)[3] || 0;
