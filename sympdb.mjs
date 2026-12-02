// Symmetry-reduced phase-1 PDB, ported from Pandayboy's six-view solver
// (pand-symmetry.ts / pand-sym-pruning.ts), adapted to this kit's Kociemba tables.
// Idea: the phase-1 state (flip, slice, twist) is grouped into 16-symmetry
// equivalence classes on (flip, slice). A BFS over (class, twist) builds a
// pattern database `dist` giving a much stronger phase-1 lower bound than
// dist1 = max(sliceFlip, sliceTwist), because it captures the JOINT
// (flip, slice, twist) constraint. The search itself still walks raw states;
// only the pruning bound is strengthened.
//
// Slice ordering: Pandayboy indexes slices by maskIndex (order masks appear
// when scanning 0..4095); this kit indexes slices by FRtoBR/24. The two
// orderings differ, so we build conversion tables empirically (set FRtoBR
// and read which edge positions hold slice edges) and keep the PDB in
// Pandayboy (maskIndex) ordering, converting at the boundary.
//
// NOTE: this module takes the kit tables as parameters (no import of
// twophase.mjs) to avoid a circular import; the caller passes them after
// initTables().

import { Cube } from './cube.mjs';

const FACES = 'URFDLB';
const NORMALS = [[0,1,0],[1,0,0],[0,0,1],[0,-1,0],[-1,0,0],[0,0,-1]];
const CORNERS = ['URF','UFL','ULB','UBR','DFR','DLF','DBL','DRB'];
const EDGES = ['UR','UF','UL','UB','DR','DF','DL','DB','FR','FL','BL','BR'];

function orientation(a, base) {
  let v = 0;
  for (let i = 0; i < a.length - 1; i++) v = v * base + a[i];
  return v;
}
function decodeOrientation(r, base, n, out) {
  let sum = 0;
  for (let i = n - 2; i >= 0; i--) { const v = r % base; out[i] = v; sum += v; r = (r / base) | 0; }
  out[n - 1] = (base - (sum % base)) % base;
  return out;
}

// masks: all 12-bit masks with exactly 4 bits set, in increasing mask order.
const MASKS = [];
const MASK_INDEX = new Uint16Array(4096);
for (let mask = 0; mask < 4096; mask++) {
  let bits = 0;
  for (let v = mask; v; v &= v - 1) bits++;
  if (bits === 4) { MASK_INDEX[mask] = MASKS.length; MASKS.push(mask); }
}
const SLICE_GOAL = MASK_INDEX[3840]; // slice edges in positions 8,9,10,11

// 16 symmetry frames (D4h), derived from cube geometry. Same labeling as kit.
const FRAMES = [];
for (let fy = 0; fy < 2; fy++) for (let fx = 0; fx < 2; fx++) for (let turns = 0; turns < 4; turns++) {
  const transform = (v) => {
    let x = fx ? -v[0] : v[0], z = v[2];
    for (let k = 0; k < turns; k++) { const old = x; x = z; z = -old; }
    return [x, fy ? -v[1] : v[1], z];
  };
  const faceMap = Uint8Array.from(NORMALS, (v) => {
    const a = transform(v);
    return NORMALS.findIndex((n) => n.every((x, k) => x === a[k]));
  });
  const mapPieces = (labels) => Uint8Array.from(labels, (label) => {
    const key = [...label].map((f) => FACES[faceMap[FACES.indexOf(f)]]).sort().join('');
    return labels.findIndex((x) => [...x].sort().join('') === key);
  });
  FRAMES.push({ faces: faceMap, cp: mapPieces(CORNERS), ep: mapPieces(EDGES), sign: fx === fy ? 1 : -1, swap: faceMap[2] === 1 || faceMap[2] === 4 });
}

function buildSymmetryActions() {
  const twist = new Uint16Array(16 * 2187), flip = new Uint16Array(16 * 2048);
  const slice = new Uint16Array(16 * 495), correction = new Uint16Array(16 * 495), inverse = new Uint8Array(16);
  const a = new Uint8Array(12), b = new Uint8Array(12), cornerA = new Uint8Array(8), cornerB = new Uint8Array(8);
  for (let sym = 0; sym < 16; sym++) {
    const frame = FRAMES[sym];
    const inv = FRAMES.findIndex((other) => [...frame.faces].every((_, f) => other.faces[frame.faces[f]] === f));
    if (inv < 0) throw new Error('Incomplete symmetry group');
    inverse[sym] = inv;
    for (let co = 0; co < 2187; co++) {
      decodeOrientation(co, 3, 8, cornerA);
      for (let i = 0; i < 8; i++) cornerB[frame.cp[i]] = frame.sign === 1 ? cornerA[i] : (3 - cornerA[i]) % 3;
      twist[sym * 2187 + co] = orientation(cornerB, 3);
    }
    for (let eo = 0; eo < 2048; eo++) {
      decodeOrientation(eo, 2, 12, a);
      for (let i = 0; i < 12; i++) b[frame.ep[i]] = a[i];
      flip[sym * 2048 + eo] = orientation(b, 2);
    }
    for (let mi = 0; mi < 495; mi++) {
      let mask = 0;
      for (let i = 0; i < 12; i++) {
        const member = (MASKS[mi] >>> i) & 1;
        if (member) mask |= 1 << frame.ep[i];
        b[frame.ep[i]] = frame.swap ? (member ^ +(i >= 8)) : 0;
      }
      slice[sym * 495 + mi] = MASK_INDEX[mask];
      correction[sym * 495 + mi] = orientation(b, 2);
    }
  }
  return { twist, flip, slice, correction, inverse };
}

function mapFlipSlice(raw, sym, a) {
  const eo = (raw / 495) | 0, mi = raw % 495;
  const flipped = a.flip[sym * 2048 + eo] ^ a.correction[sym * 495 + mi];
  return flipped * 495 + a.slice[sym * 495 + mi];
}

function buildFlipSliceClasses(actions) {
  const classOf = new Uint16Array(2048 * 495), toSym = new Uint8Array(2048 * 495);
  const reps = [], stabilizers = [];
  classOf.fill(65535);
  for (let raw = 0; raw < classOf.length; raw++) {
    if (classOf[raw] !== 65535) continue;
    const id = reps.length;
    if (id >= 65535) throw new Error('Too many flip-slice classes');
    reps.push(raw);
    let fixed = 0;
    for (let sym = 0; sym < 16; sym++) {
      const moved = mapFlipSlice(raw, sym, actions);
      if (moved === raw) fixed |= 1 << sym;
      if (classOf[moved] === 65535) { classOf[moved] = id; toSym[moved] = actions.inverse[sym]; }
      else if (classOf[moved] !== id) throw new Error('Symmetry orbits overlap');
    }
    stabilizers.push(fixed);
  }
  return { classOf, toSym, reps: Uint32Array.from(reps), stabilizers: Uint16Array.from(stabilizers) };
}

// Build kit-slice <-> maskIndex-slice conversion empirically via COORD.FRtoBR.
function buildSliceConversion(COORDS) {
  const kitToPand = new Uint16Array(495), pandToKit = new Uint16Array(495);
  const c = new Cube();
  for (let kitMi = 0; kitMi < 495; kitMi++) {
    COORDS.FRtoBR.set(c, kitMi * 24); // perm 0
    let mask = 0;
    for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) mask |= 1 << i;
    const pandMi = MASK_INDEX[mask];
    kitToPand[kitMi] = pandMi;
    pandToKit[pandMi] = kitMi;
  }
  return { kitToPand, pandToKit };
}

// Slice move table in maskIndex ordering, derived from kit T.FRtoBR.
function buildSliceMoveTable(TABLES, kitToPand, pandToKit) {
  const sl = new Uint16Array(495 * 18);
  for (let pandMi = 0; pandMi < 495; pandMi++) {
    const kitMi = pandToKit[pandMi];
    for (let m = 0; m < 18; m++) {
      const nextKit = (TABLES.FRtoBR[(kitMi * 24) * 18 + m] / 24) | 0;
      sl[pandMi * 18 + m] = kitToPand[nextKit];
    }
  }
  return sl;
}

function buildSymPruning(twistMove, flipMove, sliceMove, depth = 8, capacity = 1000000) {
  if (depth < 1 || depth > 9 || capacity < 1) throw new Error('Invalid reduced PDB capacity or depth');
  const actions = buildSymmetryActions(), classes = buildFlipSliceClasses(actions), count = classes.reps.length;
  const nextFS = new Uint32Array(count * 18);
  for (let id = 0; id < count; id++) {
    const raw = classes.reps[id], fi = ((raw / 495) | 0) * 18, si = (raw % 495) * 18;
    for (let m = 0; m < 18; m++) {
      const rawNext = flipMove[fi + m] * 495 + sliceMove[si + m];
      nextFS[id * 18 + m] = classes.classOf[rawNext] * 16 + classes.toSym[rawNext];
    }
  }
  const dist = new Uint8Array(count * 2187), queue = new Uint32Array(capacity);
  dist.fill(depth + 1);
  let head = 0, tail = 0, created = 0, states = 0;
  function assign(index, value) {
    if (dist[index] <= value) return;
    if (value < depth) {
      if (tail === queue.length) throw new Error('Reduced PDB queue capacity exceeded');
      queue[tail++] = index;
    }
    dist[index] = value; created++; states++;
  }
  function admit(id, co, value) {
    const base = id * 2187, mask = classes.stabilizers[id];
    if (mask === 1) { assign(base + co, value); return; }
    for (let sym = 0; sym < 16; sym++) if (mask & (1 << sym)) assign(base + actions.twist[sym * 2187 + co], value);
  }
  admit(classes.classOf[SLICE_GOAL], 0, 0);
  const levels = [created];
  for (let layer = 0; layer < depth; layer++) {
    const end = tail, value = layer + 1;
    created = 0;
    while (head < end) {
      const index = queue[head++], id = (index / 2187) | 0, co = index % 2187, base = id * 18, ti = co * 18;
      for (let m = 0; m < 18; m++) {
        const hop = nextFS[base + m], nextId = hop >>> 4, nextCo = actions.twist[(hop & 15) * 2187 + twistMove[ti + m]];
        if (classes.stabilizers[nextId] === 1) {
          const next = nextId * 2187 + nextCo;
          if (dist[next] > value) {
            if (value < depth) {
              if (tail === queue.length) throw new Error('Reduced PDB queue capacity exceeded');
              queue[tail++] = next;
            }
            dist[next] = value; created++; states++;
          }
        } else admit(nextId, nextCo, value);
      }
    }
    levels.push(created);
  }
  return { dist, classes, actions, depth, levels, states, queued: tail, transition: nextFS, count };
}

export function symDistance(co, eo, kitMi, p) {
  const cs = p.classSym[eo * 495 + kitMi];
  const twist = p.actions.twist[(cs & 15) * 2187 + co];
  return p.dist[(cs >>> 4) * 2187 + twist];
}

// Precompute (class, sym) for every (flip, kitSlice) so symDistance is 3
// lookups instead of 5. Built once per PDB.
function buildClassSym(p) {
  const cs = new Uint32Array(2048 * 495);
  for (let eo = 0; eo < 2048; eo++) {
    for (let kitMi = 0; kitMi < 495; kitMi++) {
      const raw = eo * 495 + p.kitToPand[kitMi];
      cs[eo * 495 + kitMi] = p.classes.classOf[raw] * 16 + p.classes.toSym[raw];
    }
  }
  return cs;
}

let CACHE = null;
export function buildSymPDB(TABLES, COORDS, depth = 8) {
  if (CACHE && CACHE.depth === depth) return CACHE;
  const conv = buildSliceConversion(COORDS);
  const sliceMove = buildSliceMoveTable(TABLES, conv.kitToPand, conv.pandToKit);
  const p = buildSymPruning(TABLES.twist, TABLES.flip, sliceMove, depth, depth === 9 ? 9000000 : 1000000);
  p.kitToPand = conv.kitToPand;
  p.pandToKit = conv.pandToKit;
  p.sliceMove = sliceMove;
  p.classSym = buildClassSym(p);
  CACHE = p;
  return p;
}
export function getSymPDB() { return CACHE; }
