// The machine as boxes and cylinders, in machine coordinates as the bare nose has them (a
// point is where the nose stands when it touches it), from what the simulator measured in
// the detailed model (sim/main/SimBoard.h): the model's origin is anchor1's inside corner,
// 3.18 mm above the MDF bed's top, X right, Y back, Z up. Where the config puts anchor1 and
// the rack moves them; without it, the simulator's defaults.

export const RACK = { anchor1_x: -358.245, anchor1_y: -234.955, toolrack_offset_x: 355.06,
                      toolrack_offset_y: -0.075, toolrack_z: -112.6, anchor2_offset_x: 90,
                      anchor2_offset_y: 45 };

const BED_TOP = -160.6;                 // the MDF's top as the nose's machine Z
const ABOVE_BED = 3.18;                 // the model's Z 0 over it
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

// The rotary module from the simulator's model: the chuck's axis along X, (y, z) from the
// model's origin, and its face where a stock pushed in between the jaws starts; the body,
// jaws, tailstock and base plate are drawn to the eye, not measured.
const CHUCK_AXIS = [37.53, 51.82], CHUCK_SEAT = 27, CHUCK_R = 38, CHUCK_LEN = 42;

export const bedZ = hold => (hold && Number.isFinite(hold.bedZ) ? hold.bedZ : BED_TOP);

// The rotary module's axis, fixed chuck face, and stock seat X in machine coordinates.
// jawMode: 0 = normal, 1..3 = reversed jaw clamped on step 1 (deepest) .. step 3 (outer).
export function chuck(rack, hold) {
  const jawMode = (hold && hold.round && hold.round.jawMode) || 0;
  const faceX = rack.anchor1_x + CHUCK_SEAT;
  const stepX = jawMode >= 2 ? (jawMode - 1) * 5 : 0;
  return { x: faceX + stepX, faceX, y: rack.anchor1_y + CHUCK_AXIS[0],
           z: bedZ(hold) + ABOVE_BED + CHUCK_AXIS[1], jawMode };
}

// The parts: boxes {kind, min, max, colour}, cylinders standing up {kind: 'cyl', at (bottom
// centre), r, h} or lying along X {kind: 'xcyl', at (the near end's centre), r, h}, and the
// holes as discs on the bed. `hold` is the setup: the mount, the anchors' kinds, the block
// and the round stock.
export function machineModel(rack = RACK, hold = { mount: 'none' }) {
  const bz = bedZ(hold);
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
    box(b.x, b.y, bottom, b.x + b.w, b.y + b.d, bottom + b.h, 'stock');
  }
  if (hold.mount === 'rotary') {
    const c = chuck(rack, hold), len = hold.round ? hold.round.len : 90;
    const end = c.x + len;
    // the base plate along the axis, the chuck's body behind its fixed face, the tailstock past
    // the stock's end, its centre on the axis
    box(c.faceX - CHUCK_LEN - 20, c.y - 45, bz, end + 60, c.y + 45, bz + 12, 'frame');
    parts.push({ kind: 'xcyl', at: [c.faceX - CHUCK_LEN, c.y, c.z], r: CHUCK_R, h: CHUCK_LEN,
                 colour: 'metal' });
    box(c.faceX - CHUCK_LEN - 20, c.y - 30, bz + 12, c.faceX - CHUCK_LEN, c.y + 30,
        c.z + CHUCK_R * 0.6, 'frame');
    box(end + 15, c.y - 22, bz + 12, end + 55, c.y + 22, c.z + 18, 'frame');
    parts.push({ kind: 'xcyl', at: [end + 5, c.y, c.z], r: 6, h: 10, colour: 'metal' });
    if (hold.round)
      parts.push({ kind: 'xcyl', at: [c.x, c.y, c.z], r: hold.round.dia / 2, h: hold.round.len,
                   colour: 'stock' });
  }

  // the rack: at slot 6, from the config
  const sx = ax + rack.toolrack_offset_x, sy = ay + rack.toolrack_offset_y;
  for (const p of RACK_PARTS) box(sx + p.x0, sy + p.y0, bz, sx + p.x1, sy + p.y1,
                                  z0 + p.top, p.colour);
  return parts;
}

export const BED_Z = BED_TOP;
