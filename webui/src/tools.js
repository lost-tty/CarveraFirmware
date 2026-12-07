// Pure tool library & ATC rack slot model (persisted on the machine at /sd/tools.json).
// Stores tool type & complete cutter geometry for simulation.
export const TOOLS_PATH = '/sd/tools.json';

export const TOOL_TYPES = [
  ['end_mill', 'End Mill', 'flat'],
  ['ball_nose', 'Ball Nose', 'ball'],
  ['drill', 'Drill', 'cone'],
  ['corn_bit', 'Corn Bit', 'flat'],
  ['engraving', 'Engraving', 'cone'],
  ['chamfer', 'Chamfer', 'cone'],
  ['thread_mill', 'Thread Mill', 'thread'],
  ['specialty', 'Specialty', 'flat'],
];

const TYPE_TO_SHAPE = Object.fromEntries(TOOL_TYPES.map(([k, , s]) => [k, s]));
const LEGACY = { flat: 'end_mill', ball: 'ball_nose', cone: 'engraving', v_bit: 'engraving', thread: 'thread_mill' };

export function toolShape(t) {
  if (!t) return 'flat';
  if (TYPE_TO_SHAPE[t.type]) return TYPE_TO_SHAPE[t.type];
  return /^(flat|ball|cone|thread)$/.test(t.shape) ? t.shape : 'flat';
}

const clamp = (v, lo, hi, fb = 0) => (Number.isFinite(+v) ? Math.max(lo, Math.min(hi, +(+v).toFixed(4))) : fb);

function normType(rawType, rawShape) {
  const k = String(rawType || '').toLowerCase();
  return TYPE_TO_SHAPE[k] ? k : LEGACY[k] || LEGACY[String(rawShape || '').toLowerCase()] || 'end_mill';
}

function fromExternalTool(t, idx) {
  if (!t || typeof t !== 'object') return null;
  const g = t.geometry && typeof t.geometry === 'object' ? t.geometry : t;
  const type = normType(t.type, t.shape);
  const dia = Number(g.diameterMm || g.shankDiameterMm || g.tipDiameterMm || 0);
  let name = String(t.name || '').trim();
  if (TYPE_TO_SHAPE[type] === 'cone' && g.angleDeg && name && !name.includes('°')) {
    name += ` ${g.angleDeg}°${g.tipDiameterMm ? '×' + g.tipDiameterMm : ''}`;
  }
  return {
    id: String(t.id || ('t' + (idx + 1))), name, type, dia,
    loc: g.fluteLengthMm, shank: g.shankDiameterMm || dia,
    angle: g.angleDeg,
    tip: g.tipDiameterMm > 0 ? g.tipDiameterMm : (type === 'thread_mill' && g.pitchMm > 0 ? g.pitchMm * 0.125 : 0),
    neck: g.neckDiameterMm, oal: g.overallLengthMm, flutes: g.flutes,
    qty: t.quantity,
  };
}

export function normalizeTools(raw) {
  const srcList = raw && typeof raw === 'object'
    ? (Array.isArray(raw.library) ? raw.library
      : Array.isArray(raw.tools) ? raw.tools.map(fromExternalTool) : [])
    : [];
  const library = [];
  const ids = new Set();
  for (const t of srcList) {
    if (!t || typeof t !== 'object') continue;
    const id = String(t.id || '').trim();
    const name = String(t.name || '').trim();
    const dia = Number(t.dia);
    if (!id || !name || ids.has(id) || !Number.isFinite(dia) || dia <= 0) continue;
    ids.add(id);
    const type = normType(t.type, t.shape);
    const shape = TYPE_TO_SHAPE[type];
    const d = clamp(dia, 0.1, 25, 3.175);
    const entry = {
      id, name: name.slice(0, 48), type, dia: d,
      loc: clamp(t.loc > 0 ? t.loc : Math.max(6, d * 3), 0.5, 80, 12),
      shank: clamp(t.shank > 0 ? t.shank : (d > 3.5 ? d : 3.175), 1, 25, 3.175),
    };
    if (shape === 'cone' || shape === 'thread') {
      const defAng = type === 'drill' ? 118 : type === 'thread_mill' ? 60 : 90;
      entry.angle = clamp(t.angle > 0 ? t.angle : defAng, 5, 175, defAng);
      const tip = clamp(t.tip, 0, d);
      if (tip > 0) entry.tip = tip;
    }
    if (shape === 'thread') entry.neck = clamp(t.neck > 0 ? t.neck : d * 0.7, 0.2, d, d * 0.7);
    if (t.oal > 0) entry.oal = clamp(t.oal, 10, 120);
    if (t.flutes > 0) entry.flutes = clamp(Math.round(t.flutes), 1, 12);
    if (t.qty != null && Number.isFinite(+t.qty) && +t.qty >= 0) entry.qty = clamp(Math.round(t.qty), 0, 999);
    library.push(entry);
  }
  const rack = {};
  const srcRack = raw && raw.rack && typeof raw.rack === 'object' ? raw.rack : {};
  for (let n = 1; n <= 6; n++) {
    const id = String(srcRack[n] || '');
    rack[n] = ids.has(id) ? id : '';
  }
  return { library, rack };
}

export const slotTool = (db, n) => {
  const id = db && db.rack ? db.rack[n] : '';
  return id && db.library ? db.library.find(t => t.id === id) || null : null;
};

export const toolLabel = t => (t ? `${t.name} (${t.dia}mm)` : '');

export function nextToolId(db) {
  const used = new Set((db && db.library ? db.library : []).map(t => t.id));
  for (let i = 1; i < 1000; i++) if (!used.has('t' + i)) return 't' + i;
  return 't' + Date.now();
}

// Cutter bottom height above tip at squared radial distance d2 (mirrors sim/main/StockField.cpp).
// Returns [lo, hi] above tip, or null outside the cutter radius.
export function cutterSpan(t, d2) {
  const r = (t && t.dia > 0 ? t.dia : 3.175) * 0.5;
  if (d2 > r * r) return null;
  const shape = toolShape(t);
  if (shape === 'flat') return [0, Infinity];
  if (shape === 'ball') return [r - Math.sqrt(Math.max(0, r * r - d2)), Infinity];
  const d = Math.sqrt(d2);
  const tanA = Math.tan(((t.angle || (shape === 'thread' ? 60 : 90)) * 0.5) * Math.PI / 180);
  const tipR = (t.tip || 0) * 0.5;
  if (shape === 'cone') return [d <= tipR ? 0 : (d - tipR) / Math.max(1e-4, tanA), Infinity];
  // thread mill: neck goes to Infinity, V-tooth occupies band outside neck
  const neckR = (t.neck || r * 1.4) * 0.5;
  if (d <= neckR) return [0, Infinity];
  const crest = (r - d) * tanA;
  const toothH = (r - neckR) * tanA;
  return [toothH - crest, toothH + (t.tip || 0) + crest];
}

// Right-half cutting profile [[r, y], ...] from tip (y = 0) to flute top (y = loc).
export function toolProfile(spec, dia, loc, segs = 10) {
  const r = dia * 0.5, shape = toolShape(spec), cut = [[0, 0]];
  if (shape === 'ball') {
    const hb = Math.min(r, loc);
    for (let k = 1; k <= segs; k++) {
      const a = (k / segs) * Math.PI * 0.5, y = r - Math.cos(a) * r;
      if (y <= loc) cut.push([Math.sin(a) * r, y]);
    }
    if (loc > hb) cut.push([r, loc]);
  } else if (shape === 'cone') {
    const tipR = Math.min(r, ((spec && spec.tip) || 0) * 0.5);
    const tanH = Math.max(1e-3, Math.tan((((spec && spec.angle) || 90) * 0.5) * Math.PI / 180));
    const ch = (r - tipR) / tanH;
    if (tipR > 0) cut.push([tipR, 0]);
    if (ch >= loc) cut.push([tipR + loc * tanH, loc]);
    else cut.push([r, ch], [r, loc]);
  } else if (shape === 'thread') {
    const neckR = Math.min(r, ((spec && spec.neck) || dia * 0.7) * 0.5);
    const th = (r - neckR) * Math.tan((((spec && spec.angle) || 60) * 0.5) * Math.PI / 180);
    const tip = (spec && spec.tip) || 0;
    cut.push([neckR, 0], [r, th], [r, th + tip], [neckR, 2 * th + tip]);
    if (loc > 2 * th + tip) cut.push([neckR, loc]);
  } else {
    cut.push([r, 0], [r, loc]);
  }
  return cut;
}
