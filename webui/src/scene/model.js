// Machine geometry in machine coordinates (bare spindle nose Z), from Carvera C1 CAD
// (sim/main/SimBoard.h). Machine-specific coordinates (anchor1, rack, rotary, bed_z)
// always come from the machine's config.
const ABOVE_BED = 3.18;                 // the model's Z 0 over the bed
const RACK_BELOW_SEAT = 44.82;          // model Z 0 below toolrack_z on the ATC frame
const PROBE_LEN = 36.7;                 // Carvera wireless touch probe length below spindle nose
export const hasRack = r => !!(r && Number.isFinite(r.anchor1_x) && Number.isFinite(r.anchor1_y) &&
                               Number.isFinite(r.toolrack_z) && Number.isFinite(r.bed_z) &&
                               Number.isFinite(r.rotation_offset_y));
export const PLATE = { x: -15, y: -15, w: 357, d: 240, t: 18 };     // the MDF, from anchor1
const HOLE_R = 2.75;
const GRID = { x: 125, y: 30, n: 5, pitch: 45 };              // from the plate's corner
// the fixture holes from the plate's corner, in half millimetres
const FIXTURE = [15, 170, 15, 192, 21, 240, 21, 330, 21, 420, 24, 90, 60, 15, 80, 105, 80, 150,
                 80, 240, 80, 330, 80, 420, 90, 24, 160, 60, 160, 150, 160, 240, 160, 330, 160,
                 400, 170, 15, 192, 15, 195, 260, 195, 282, 204, 180, 240, 105, 250, 21, 270,
                 114, 350, 105, 372, 105, 430, 21, 520, 21, 647, 105, 684, 60, 684, 150, 684,
                 240, 684, 330, 684, 420];
// the rack's parts from slot 6, tops above the model's Z 0
const RACK_PARTS = [
  { x0: -14, x1: 14, y0: -15, y1: 222.4, top: 33.76, colour: 'frame' },   // housing
  { x0: -11, x1: 11, y0: -11, y1: 161, top: 43.66, colour: 'metal' },     // tool holders
  { x0: -26, x1: -14, y0: -13, y1: 223, top: 52.66, colour: 'frame' },    // chip guard
  { x0: -4, x1: 4, y0: 176, y1: 184, top: 41.66, colour: 'metal' },       // the setter's cap
  { x0: -9, x1: 9, y0: 201, y1: 219, top: 28.66, colour: 'metal' },       // probe holder
];
// an anchor's L from its inside corner: the arm along Y, the arm along X
const ANCHOR_ARMS = [{ x0: -15, x1: 0, y0: -15, y1: 85 }, { x0: -15, x1: 85, y0: -15, y1: 0 }];

// 4th-axis chuck & housings from fixtures.mesh (relative to anchor1_x, anchor1_y, bedZ).
const CHUCK_Z = 51.82, CHUCK_SEAT = 27;

export const bedZ = (hold, rack) => (hold && Number.isFinite(hold.bedZ) ? hold.bedZ
  : (rack && Number.isFinite(rack.bed_z) ? rack.bed_z : 0));

// The rotary module's axis, fixed chuck face, and stock seat X in machine coordinates.
// jawMode: 0 = normal, 1..3 = reversed jaw clamped on step 1 (deepest) .. step 3 (outer).
// Real jaw step axial protrusions from faceX are 3.9 / 8.9 / 13.9 mm.
const REV_STEP_X = [0, 0, 3.9, 8.9];
export function chuck(rack, hold) {
  if (!hasRack(rack)) return null;
  const jawMode = (hold && hold.round && hold.round.jawMode) || 0;
  const faceX = rack.anchor1_x + CHUCK_SEAT;
  return { x: faceX + (REV_STEP_X[jawMode] || 0), faceX, y: rack.anchor1_y + rack.rotation_offset_y,
           z: bedZ(hold, rack) + ABOVE_BED + CHUCK_Z, jawMode };
}

// The parts: boxes {kind, min, max, colour}, cylinders standing up {kind: 'cyl', at (bottom
// centre), r, h} or lying along X {kind: 'xcyl', at (the near end's centre), r, h}, and the
// holes as discs on the bed. `hold` is the setup: the mount, the anchors' kinds, the block
// and the round stock.
export function machineModel(rack, hold = { mount: 'none' }) {
  if (!hasRack(rack)) return [];
  const bz = bedZ(hold, rack);
  const ax = rack.anchor1_x, ay = rack.anchor1_y, z0 = bz + ABOVE_BED;
  const parts = [];
  const box = (x0, y0, zlo, x1, y1, zhi, colour) =>
    parts.push({ kind: 'box', min: [x0, y0, zlo], max: [x1, y1, zhi], colour });

  const px = ax + PLATE.x, py = ay + PLATE.y;
  box(px, py, bz - PLATE.t, px + PLATE.w, py + PLATE.d, bz, 'mdf');
  const holes = [];
  for (let i = 0; i < GRID.n; i++)
    for (let j = 0; j < GRID.n; j++)
      holes.push([px + GRID.x + i * GRID.pitch, py + GRID.y + j * GRID.pitch]);
  for (let i = 0; i < FIXTURE.length; i += 2)
    holes.push([px + FIXTURE[i] / 2, py + FIXTURE[i + 1] / 2]);
  for (const [x, y] of holes)
    parts.push({ kind: 'disc', at: [x, y, bz + 0.05], r: HOLE_R, colour: 'hole' });

  const anchor = hold.mount === 'anchor1' ? 1 : hold.mount === 'anchor2' ? 2 : 0;
  if (anchor) {
    const cx = ax + (anchor === 2 ? rack.anchor2_offset_x : 0);
    const cy = ay + (anchor === 2 ? rack.anchor2_offset_y : 0);
    const top = z0 + ((hold.tall || [])[anchor - 1] ? 15 : 0);
    for (const a of ANCHOR_ARMS) box(cx + a.x0, cy + a.y0, bz, cx + a.x1, cy + a.y1, top,
                                     'anchor');
  }
  if (hold.mount !== 'rotary' && hold.blockOn !== false && hold.block) {
    const b = hold.block, bottom = bz + b.z;
    const scrap = Math.max(0, hold.scrap || 0);
    if (scrap > 0 && bottom > bz + 0.05) {
      box(b.x, b.y, Math.max(bz, bottom - scrap), b.x + b.w, b.y + b.d, bottom, 'mdf');
    }
    box(b.x, b.y, bottom, b.x + b.w, b.y + b.d, bottom + b.h, 'stock');
  }
  if (hold.mount === 'rotary') {
    const c = chuck(rack, hold), len = hold.round ? hold.round.len : 90;
    const end = c.x + len;
    // Exact CAD housing extents from CarveraC1 fixtures.mesh (base plate, harmonic drive,
    // 48.4 mm chuck + 52 mm scroll ring, tailstock + live center).
    box(ax - 59, ay - 15, bz, Math.max(ax + 332, end + 94), ay + 87.5, bz + 12, 'frame');
    box(ax - 102, ay - 12.5, bz + 8.5, ax + 0.5, ay + 87.5, bz + 78.5, 'frame');
    parts.push({ kind: 'xcyl', at: [ax - 6, c.y, c.z], r: 24.2, h: 33, colour: 'metal' });
    parts.push({ kind: 'xcyl', at: [ax + 0.5, c.y, c.z], r: 26, h: 14, colour: 'metal' });
    box(end + 18, ay - 12.5, bz + 8.5, end + 94, ay + 87.5, bz + 78.5, 'frame');
    parts.push({ kind: 'xcyl', at: [end, c.y, c.z], r: 8, h: 18, colour: 'metal' });
    if (hold.round)
      parts.push({ kind: 'xcyl', at: [c.x, c.y, c.z], r: hold.round.dia / 2, h: hold.round.len,
                   colour: 'stock' });
  }

  // the rack: bolted to the frame (anchored to toolrack_z, independent of wasteboard bed_z)
  const sx = ax + rack.toolrack_offset_x, sy = ay + rack.toolrack_offset_y;
  const rackZ0 = rack.toolrack_z - RACK_BELOW_SEAT;
  for (const p of RACK_PARTS) box(sx + p.x0, sy + p.y0, rackZ0 - ABOVE_BED, sx + p.x1, sy + p.y1,
                                  rackZ0 + p.top, p.colour);
  return parts;
}

export const probeLength = () => PROBE_LEN;
