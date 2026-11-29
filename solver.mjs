// solver.mjs — a Rubik's cube solver built from scratch.
//
// Method: Herbert Kociemba's two-phase algorithm. Phase 1 drives a scrambled
// cube into the subgroup H = <U, D, R2, F2, L2, B2> (corners and edges oriented,
// the four middle-layer edges in the middle layer); phase 2 solves inside H.
// Both phases are IDA* over exact pruning tables (BFS distances of relaxed
// coordinates), and the driver keeps the shortest solution found inside a
// fixed, deterministic node budget — it counts search nodes, never the clock,
// so two runs on the same input produce byte-identical output.
//
// The cube model itself is derived here from 3D geometry, not copied from any
// existing solver: each facelet is a (position, outward normal) pair on the
// integer lattice, a face turn is a -90 degree rotation about that face's
// outward normal, and the cubie move tables are read off by turning a solved
// cube and parsing the resulting facelet string. The facelet order is
// Kociemba's (faces U, R, F, D, L, B, nine facelets each, row by row as the
// face is seen from outside, U up, F at the bottom of U and at the top of D),
// which is the order the competition's cube.txt uses.
//
// Half-turn metric throughout: U, U2 and U' each count as one move; the 18
// moves are numbered face * 3 + power (power 0 quarter, 1 half, 2 counter).

// ------------------------------------------------------------------ geometry

const FACES = 'URFDLB';

/** Position of each facelet: POS[face][p] = [x, y, z], x right, y up, z front. */
const POS = [
  // U (y=+1): rows back->front (z -1..1), cols left->right (x -1..1)
  [[-1, 1, -1], [0, 1, -1], [1, 1, -1], [-1, 1, 0], [0, 1, 0], [1, 1, 0], [-1, 1, 1], [0, 1, 1], [1, 1, 1]],
  // R (x=+1): rows up->down (y 1..-1), cols front->back (z 1..-1)
  [[1, 1, 1], [1, 1, 0], [1, 1, -1], [1, 0, 1], [1, 0, 0], [1, 0, -1], [1, -1, 1], [1, -1, 0], [1, -1, -1]],
  // F (z=+1): rows up->down, cols left->right (x -1..1)
  [[-1, 1, 1], [0, 1, 1], [1, 1, 1], [-1, 0, 1], [0, 0, 1], [1, 0, 1], [-1, -1, 1], [0, -1, 1], [1, -1, 1]],
  // D (y=-1): rows front->back (z 1..-1), cols left->right
  [[-1, -1, 1], [0, -1, 1], [1, -1, 1], [-1, -1, 0], [0, -1, 0], [1, -1, 0], [-1, -1, -1], [0, -1, -1], [1, -1, -1]],
  // L (x=-1): rows up->down, cols back->front (z -1..1)
  [[-1, 1, -1], [-1, 1, 0], [-1, 1, 1], [-1, 0, -1], [-1, 0, 0], [-1, 0, 1], [-1, -1, -1], [-1, -1, 0], [-1, -1, 1]],
  // B (z=-1): rows up->down, cols right->left (x 1..-1)
  [[1, 1, -1], [0, 1, -1], [-1, 1, -1], [1, 0, -1], [0, 0, -1], [-1, 0, -1], [1, -1, -1], [0, -1, -1], [-1, -1, -1]],
];
/** Outward normal of each face. */
const NRM = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];

/**
 * A clockwise quarter turn as seen looking at the face is a -90 degree
 * rotation about the face's outward normal (right-hand rule). Each entry maps
 * (x, y, z) to its image.
 */
const ROT = [
  (v) => [-v[2], v[1], v[0]], // U: -90 about +y
  (v) => [v[0], v[2], -v[1]], // R: -90 about +x
  (v) => [v[1], -v[0], v[2]], // F: -90 about +z
  (v) => [v[2], v[1], -v[0]], // D: -90 about -y
  (v) => [v[0], -v[2], v[1]], // L: -90 about -x
  (v) => [-v[1], v[0], v[2]], // B: -90 about -z
];

const keyOf = (p, n) => p[0] + ',' + p[1] + ',' + p[2] + '|' + n[0] + ',' + n[1] + ',' + n[2];
const FACELET_KEY = new Map();
for (let f = 0; f < 6; f++) {
  for (let p = 0; p < 9; p++) FACELET_KEY.set(keyOf(POS[f][p], NRM[f]), f * 9 + p);
}

/**
 * FACE_PERM[f][i] = the facelet a sticker on facelet i moves to under a
 * clockwise quarter turn of face f. A sticker moves exactly when its cubie is
 * in the turning layer (its position has coordinate +1 along the normal).
 */
const FACE_PERM = [];
for (let f = 0; f < 6; f++) {
  const perm = new Array(54);
  const R = ROT[f];
  const n = NRM[f];
  for (let i = 0; i < 54; i++) {
    const face = (i / 9) | 0;
    const p = POS[face][i % 9];
    if (p[0] * n[0] + p[1] * n[1] + p[2] * n[2] === 1) {
      perm[i] = FACELET_KEY.get(keyOf(R(p), R(NRM[face])));
    } else {
      perm[i] = i;
    }
  }
  FACE_PERM.push(perm);
}

function applyFaceletTurn(str, f) {
  const perm = FACE_PERM[f];
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[perm[i]] = str[i];
  return out.join('');
}

// ------------------------------------------------------- facelet <-> cubies
//
// Corner positions (in the order URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB) and
// edge positions (UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR): the three
// (two) facelets of each, the U/D one first, then the others in the order the
// cubie's colour string names them. f(face, n) = 9 * faceIndex + n - 1.
const f = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [f('U', 9), f('R', 1), f('F', 3)], [f('U', 7), f('F', 1), f('L', 3)],
  [f('U', 1), f('L', 1), f('B', 3)], [f('U', 3), f('B', 1), f('R', 3)],
  [f('D', 3), f('F', 9), f('R', 7)], [f('D', 1), f('L', 9), f('F', 7)],
  [f('D', 7), f('B', 9), f('L', 7)], [f('D', 9), f('R', 9), f('B', 7)],
];
const EDGE_FACELET = [
  [f('U', 6), f('R', 2)], [f('U', 8), f('F', 2)], [f('U', 4), f('L', 2)], [f('U', 2), f('B', 2)],
  [f('D', 6), f('R', 8)], [f('D', 2), f('F', 8)], [f('D', 4), f('L', 8)], [f('D', 8), f('B', 8)],
  [f('F', 6), f('R', 4)], [f('F', 4), f('L', 6)], [f('B', 6), f('L', 4)], [f('B', 4), f('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

/**
 * The cubie state a facelet string names, or null when it names no reachable
 * cube. cp[i] / ep[i] name the cubie at position i; co[i] / eo[i] its twist.
 */
export function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FACELET[i];
    let ori = 0;
    while (ori < 3 && s[fl[ori]] !== 'U' && s[fl[ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[fl[(ori + 1) % 3]];
    const col2 = s[fl[(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex(
      (cc) => cc[0] === s[fl[ori]] && cc[1] === col1 && cc[2] === col2,
    );
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j;
    co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FACELET[i];
    const a = s[fl[0]];
    const b = s[fl[1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    ep[i] = j;
    eo[i] = o;
  }
  return { cp, co, ep, eo };
}

/** The facelet string of a cubie state (inverse of fromFacelets). */
export function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) {
    for (let n = 0; n < 3; n++) {
      out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
    }
  }
  for (let i = 0; i < 12; i++) {
    for (let n = 0; n < 2; n++) {
      out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
    }
  }
  return out.join('');
}

// ------------------------------------------------------------ the 18 moves
//
// A move is a cubie delta {cp, co, ep, eo}: applying it to a state S gives
// cp'[to] = S.cp[m.cp[to]], co'[to] = (S.co[m.cp[to]] + m.co[to]) % 3, and
// likewise for the edges. The six quarter turns are read off a solved cube;
// the half and counter turns are their powers.

const SOLVED_STR = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';

function composeMove(a, b) {
  // a then b: (a*b).cp[to] = a.cp[b.cp[to]].
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let to = 0; to < 8; to++) {
    const from = b.cp[to];
    cp[to] = a.cp[from];
    co[to] = (a.co[from] + b.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    const from = b.ep[to];
    ep[to] = a.ep[from];
    eo[to] = (a.eo[from] + b.eo[to]) % 2;
  }
  return { cp, co, ep, eo };
}

function applyMove(c, m) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let to = 0; to < 8; to++) {
    const from = m.cp[to];
    cp[to] = c.cp[from];
    co[to] = (c.co[from] + m.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    const from = m.ep[to];
    ep[to] = c.ep[from];
    eo[to] = (c.eo[from] + m.eo[to]) % 2;
  }
  return { cp, co, ep, eo };
}

const BASIC = [];
for (let face = 0; face < 6; face++) {
  const moved = fromFacelets(applyFaceletTurn(SOLVED_STR, face));
  if (moved === null) throw new Error('internal: facelet turn produced no cube');
  BASIC.push(moved);
}
const MOVES = [];
for (let face = 0; face < 6; face++) {
  const half = composeMove(BASIC[face], BASIC[face]);
  MOVES.push(BASIC[face], half, composeMove(half, BASIC[face]));
}

export const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ------------------------------------------------- whole-cube rotations
//
// The two-phase search is tied to the U/D axis: the subgroup H is defined by
// it. A whole-cube rotation turns a different pair of faces into U/D, which
// makes the same search explore a different part of the space. Three axes
// (the identity, a -90 degree turn about F, a -90 degree turn about R) cover
// the three choices of UD axis. A rotation permutes the facelets (by the 3D
// rotation) and relabels the letters (each face's centre moves to another
// face); a solution of the rotated cube converts back by the inverse
// relabelling of its move letters, the powers unchanged.

const AXES = [
  { rot: (v) => [v[0], v[1], v[2]], relabel: [0, 1, 2, 3, 4, 5] },
  { rot: (v) => [v[1], -v[0], v[2]], relabel: [1, 3, 2, 4, 0, 5] },
  { rot: (v) => [v[0], v[2], -v[1]], relabel: [5, 1, 0, 2, 4, 3] },
];
const AXES_PERM = AXES.map(({ rot }) => {
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) {
    const face = (i / 9) | 0;
    const p = POS[face][i % 9];
    perm[i] = FACELET_KEY.get(keyOf(rot(p), rot(NRM[face])));
  }
  return perm;
});

/** The facelet string of the cube rotated onto another axis (0, 1 or 2). */
export function rotateString(s, axis) {
  const perm = AXES_PERM[axis];
  const relabel = AXES[axis].relabel;
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[perm[i]] = FACES[relabel[FACES.indexOf(s[i])]];
  return out.join('');
}

/** Move numbers of a rotated cube's solution, back in the original frame. */
function unrotateMoves(moves, axis) {
  // The inverse relabelling: relabel maps old face -> new face, so a move of
  // new face g is a move of the old face that relabel sends to g.
  const relabel = AXES[axis].relabel;
  const inv = new Array(6);
  for (let f = 0; f < 6; f++) inv[relabel[f]] = f;
  return moves.map((m) => inv[(m / 3) | 0] * 3 + (m % 3));
}

/** The inverse cube (the cube that undoes this one), as a facelet string. */
export function invertString(s) {
  const c = fromFacelets(s);
  if (c === null) return null;
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let to = 0; to < 8; to++) {
    cp[c.cp[to]] = to;
    co[c.cp[to]] = (3 - c.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    ep[c.ep[to]] = to;
    eo[c.ep[to]] = c.eo[to];
  }
  return toFacelets({ cp, co, ep, eo });
}

/** The inverse of a move sequence: reverse order, invert each move. */
function invertMoves(moves) {
  return moves
    .slice()
    .reverse()
    .map((m) => (m % 3 === 1 ? m : m + (m % 3 === 0 ? 2 : -2)));
}

// ------------------------------------------------------------- mirror image
//
// A mirror image (reflection across the R/L plane) is another valid cube, and
// solving it solves the original: a move of the mirrored cube is the mirrored
// move back here — R and L swap, and the turn reverses, so a quarter turn
// becomes a counter-quarter turn (half turns stay half turns).

const MIRROR_PERM = (() => {
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) {
    const face = (i / 9) | 0;
    const p = POS[face][i % 9];
    const np = [-p[0], p[1], p[2]];
    const nn = [-NRM[face][0], NRM[face][1], NRM[face][2]];
    perm[i] = FACELET_KEY.get(keyOf(np, nn));
  }
  return perm;
})();

/** The facelet string of the cube's mirror image. */
export function mirrorString(s) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) {
    const letter = s[i];
    out[MIRROR_PERM[i]] = letter === 'R' ? 'L' : letter === 'L' ? 'R' : letter;
  }
  return out.join('');
}

/** Move numbers of a mirrored cube's solution, back in the original frame. */
function unmirrorMoves(moves) {
  return moves.map((m) => {
    const face = (m / 3) | 0;
    const power = m % 3;
    const newFace = face === 1 ? 4 : face === 4 ? 1 : face;
    const newPower = power === 0 ? 2 : power === 2 ? 0 : 1;
    return newFace * 3 + newPower;
  });
}

/** A move string as move numbers, or null when a token is no move. */
export function parseMoves(text) {
  const out = [];
  for (const tok of text.split(/\s+/)) {
    if (tok === '') continue;
    const m = /^([URFDLB])([2']?)$/.exec(tok);
    if (m === null) return null;
    out.push(FACES.indexOf(m[1]) * 3 + (m[2] === '' ? 0 : m[2] === '2' ? 1 : 2));
  }
  return out;
}

// --------------------------------------------------------------- coordinates
//
// Kociemba's coordinates. twist (3^7) and flip (2^11) are the corner/edge
// orientations; the permutation coordinates name the arrangement of a tracked
// subset of cubies among the positions: a combination part (which positions
// hold them, C(n,k) possibilities) times a permutation part (their order,
// k! possibilities), in the factorial number system.

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK.push([]);
  for (let k = 0; k <= 12; k++) {
    CNK[n][k] = k > n ? 0 : k === 0 || k === n ? 1 : CNK[n - 1][k - 1] + CNK[n - 1][k];
  }
}

/** Index of a subset arrangement: perm[pos] is the cubie at pos (-1 untracked). */
function permEncode(perm, tracked, nPos) {
  const k = tracked.length;
  const inSet = new Uint8Array(12);
  for (const t of tracked) inSet[t] = 1;
  const posns = [];
  const seq = [];
  for (let p = 0; p < nPos; p++) {
    if (inSet[perm[p]]) {
      posns.push(p);
      seq.push(perm[p]);
    }
  }
  let a = 0;
  for (let j = 0; j < k; j++) a += CNK[posns[j]][j + 1];
  let b = 0;
  const rest = tracked.slice();
  for (let j = 0; j < k; j++) {
    const idx = rest.indexOf(seq[j]);
    b = b * (k - j) + idx;
    rest.splice(idx, 1);
  }
  return a * FACT[k] + b;
}

/** Inverse of permEncode: fills perm (length nPos) with the arrangement. */
function permDecode(idx, tracked, nPos, perm) {
  const k = tracked.length;
  let b = idx % FACT[k];
  let a = (idx / FACT[k]) | 0;
  const posns = new Array(k);
  for (let j = k; j >= 1; j--) {
    let p = j - 1;
    while (CNK[p + 1][j] <= a) p++;
    posns[j - 1] = p;
    a -= CNK[p][j];
  }
  const rest = tracked.slice();
  const seq = new Array(k);
  for (let j = 0; j < k; j++) {
    const f = FACT[k - 1 - j];
    const idxj = (b / f) | 0;
    b -= idxj * f;
    seq[j] = rest[idxj];
    rest.splice(idxj, 1);
  }
  for (let p = 0; p < perm.length; p++) perm[p] = -1;
  for (let j = 0; j < k; j++) perm[posns[j]] = seq[j];
  return perm;
}

const twistEncode = (co) => {
  let v = 0;
  for (let i = 0; i <= 6; i++) v = 3 * v + co[i];
  return v;
};
const twistDecode = (v, co) => {
  let parity = 0;
  for (let i = 6; i >= 0; i--) {
    co[i] = v % 3;
    parity += co[i];
    v = (v / 3) | 0;
  }
  co[7] = (3 - (parity % 3)) % 3;
  return co;
};
const flipEncode = (eo) => {
  let v = 0;
  for (let i = 0; i <= 10; i++) v = 2 * v + eo[i];
  return v;
};
const flipDecode = (v, eo) => {
  let parity = 0;
  for (let i = 10; i >= 0; i--) {
    eo[i] = v % 2;
    parity += eo[i];
    v = (v / 2) | 0;
  }
  eo[11] = parity % 2;
  return eo;
};

/** Corner permutation parity: 0 even, 1 odd. */
function cornerParity(cp) {
  let s = 0;
  for (let i = 7; i >= 1; i--) {
    for (let j = i - 1; j >= 0; j--) if (cp[j] > cp[i]) s++;
  }
  return s % 2;
}

// Sizes of the coordinates.
const N_TWIST = 2187;
const N_FLIP = 2048;
const N_FRtoBR = 11880; // C(12,4) * 4! : the four middle-layer edges
const N_SLICE = 495; // C(12,4): which positions hold the middle-layer edges
/**
 * The combination index of the slice positions {8, 9, 10, 11} (FR, FL, BL,
 * BR): the slice value of a cube already in the phase-2 subgroup, and the
 * home of the FRtoBR coordinate there (FRtoBR = SLICE_HOME * 24 + perm).
 */
const SLICE_HOME = 494;
const FRTOBR_HOME = SLICE_HOME * 24;
const N_URFtoDLF = 20160; // 8P6: six corners among eight positions
const N_URtoDF = 20160; // 8P6: six edges among the eight non-slice positions
const N_URtoUL = 1320; // 12P3: three edges among twelve positions
const N_UBtoDF = 1320;
const N_MERGE = 336; // 8P3: three edges among eight positions

/** Phase 2's moves: U, U2, U', R2, F2, D, D2, D', L2, B2. */
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;
/** A quarter turn flips corner parity; a half turn does not. */
const PARITY_FLIP = new Uint8Array(18);
for (let m = 0; m < 18; m++) PARITY_FLIP[m] = m % 3 === 1 ? 0 : 1;

/**
 * The moves allowed after a move of face `last` (6 = none): never the same
 * face twice running, and two opposite faces only in the order U D, R L, F B.
 */
function allowedMoves(moves) {
  const out = [];
  for (let last = 0; last <= 6; last++) {
    const list = [];
    for (const m of moves) {
      const face = (m / 3) | 0;
      if (last === 6 || (face !== last && face !== last - 3)) list.push(m);
    }
    out.push(list);
  }
  return out;
}
const NEXT1 = allowedMoves(Array.from({ length: 18 }, (_, m) => m));
const NEXT2 = allowedMoves(MOVES2);

// -------------------------------------------------------------------- tables

const T = { ready: false };

function buildMoveTable(size, decode, apply, encode, onlyMoves) {
  const table = new Uint16Array(size * 18);
  const scratch = new Array(12);
  const moves = onlyMoves ?? Array.from({ length: 18 }, (_, m) => m);
  for (let i = 0; i < size; i++) {
    decode(i, scratch);
    for (const m of moves) {
      const moved = apply(scratch, MOVES[m]);
      table[i * 18 + m] = encode(moved);
    }
  }
  return table;
}

function buildTables() {
  // Twist / flip move tables.
  T.twist = buildMoveTable(
    N_TWIST,
    (i, s) => twistDecode(i, s),
    (s, mv) => {
      const out = new Array(8);
      for (let to = 0; to < 8; to++) out[to] = (s[mv.cp[to]] + mv.co[to]) % 3;
      return out;
    },
    (s) => twistEncode(s),
  );
  T.flip = buildMoveTable(
    N_FLIP,
    (i, s) => flipDecode(i, s),
    (s, mv) => {
      const out = new Array(12);
      for (let to = 0; to < 12; to++) out[to] = (s[mv.ep[to]] + mv.eo[to]) % 2;
      return out;
    },
    (s) => flipEncode(s),
  );
  // Permutation move tables. The scratch array holds the tracked cubies at
  // their positions and -1 elsewhere; a move carries each tracked cubie to
  // its new position (an untracked position stays untracked).
  const cornerPermApply = (s, mv) => {
    const out = new Array(8).fill(-1);
    for (let to = 0; to < 8; to++) out[to] = s[mv.cp[to]] < 0 ? -1 : s[mv.cp[to]];
    return out;
  };
  const edgePermApply = (s, mv) => {
    const out = new Array(12).fill(-1);
    for (let to = 0; to < 12; to++) out[to] = s[mv.ep[to]] < 0 ? -1 : s[mv.ep[to]];
    return out;
  };
  const edgePermApply8 = (s, mv) => {
    const out = new Array(8).fill(-1);
    for (let to = 0; to < 8; to++) out[to] = s[mv.ep[to]] < 0 ? -1 : s[mv.ep[to]];
    return out;
  };
  const SLICE_EDGES = [8, 9, 10, 11];
  const SIX_CORNERS = [0, 1, 2, 3, 4, 5];
  const SIX_EDGES = [0, 1, 2, 3, 4, 5];
  T.FRtoBR = buildMoveTable(
    N_FRtoBR,
    (i, s) => permDecode(i, SLICE_EDGES, 12, s),
    edgePermApply,
    (s) => permEncode(s, SLICE_EDGES, 12),
  );
  T.URFtoDLF = buildMoveTable(
    N_URFtoDLF,
    (i, s) => permDecode(i, SIX_CORNERS, 8, s),
    cornerPermApply,
    (s) => permEncode(s, SIX_CORNERS, 8),
  );
  // URtoDF names the six UR..DF edges among the eight non-slice positions,
  // which only makes sense in phase 2: other moves push those edges into the
  // slice positions, so its table is built for phase-2 moves alone (the rest
  // is never read — phase 2 only ever looks up phase-2 moves).
  T.URtoDF = buildMoveTable(
    N_URtoDF,
    (i, s) => permDecode(i, SIX_EDGES, 8, s),
    edgePermApply8,
    (s) => permEncode(s, SIX_EDGES, 8),
    MOVES2,
  );
  T.URtoUL = buildMoveTable(
    N_URtoUL,
    (i, s) => permDecode(i, [0, 1, 2], 12, s),
    edgePermApply,
    (s) => permEncode(s, [0, 1, 2], 12),
  );
  T.UBtoDF = buildMoveTable(
    N_UBtoDF,
    (i, s) => permDecode(i, [3, 4, 5], 12, s),
    edgePermApply,
    (s) => permEncode(s, [3, 4, 5], 12),
  );
  // Merge table: (URtoUL, UBtoDF) restricted to the eight non-slice positions
  // -> URtoDF. Only positions 0..7 matter there: a phase-2 state keeps the
  // six UR..DF edges out of the slice positions.
  T.merge = new Int16Array(N_MERGE * N_MERGE);
  const a = new Array(12);
  const b = new Array(12);
  for (let x = 0; x < N_MERGE; x++) {
    for (let y = 0; y < N_MERGE; y++) {
      permDecode(x, [0, 1, 2], 12, a);
      permDecode(y, [3, 4, 5], 12, b);
      let bad = false;
      for (let i = 0; i < 8; i++) {
        if (a[i] !== -1) {
          if (b[i] !== -1) {
            bad = true;
            break;
          }
          b[i] = a[i];
        }
      }
      T.merge[x * N_MERGE + y] = bad ? -1 : permEncode(b, SIX_EDGES, 8);
    }
  }

  // Pruning tables, built by breadth-first search from the solved state.
  // sliceTwist / sliceFlip: (twist|flip, slice) distances in phase 1.
  // sliceURFtoDLFParity / sliceURtoDFParity: phase-2 distances of
  // (corner|edge permutation, slice permutation, corner parity).
  const ALL_MOVES = Array.from({ length: 18 }, (_, m) => m);
  // The solved state is (twist|flip 0, slice SLICE_HOME): the BFS roots there.
  T.sliceTwist = bfsPruning(N_SLICE * N_TWIST, ALL_MOVES, (i, m) => {
    const slice = i % N_SLICE;
    const twist = (i / N_SLICE) | 0;
    return T.twist[twist * 18 + m] * N_SLICE + ((T.FRtoBR[slice * 24 * 18 + m] / 24) | 0);
  }, SLICE_HOME);
  T.sliceFlip = bfsPruning(N_SLICE * N_FLIP, ALL_MOVES, (i, m) => {
    const slice = i % N_SLICE;
    const flip = (i / N_SLICE) | 0;
    return T.flip[flip * 18 + m] * N_SLICE + ((T.FRtoBR[slice * 24 * 18 + m] / 24) | 0);
  }, SLICE_HOME);
  T.sliceURFtoDLFParity = bfsPruning(N_URFtoDLF * 24 * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const slice = ((i / 2) | 0) % 24;
    const c = (i / 48) | 0;
    const fr = T.FRtoBR[(FRTOBR_HOME + slice) * 18 + m] - FRTOBR_HOME;
    return (T.URFtoDLF[c * 18 + m] * 24 + fr) * 2 + (parity ^ PARITY_FLIP[m]);
  });
  T.sliceURtoDFParity = bfsPruning(N_URtoDF * 24 * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const slice = ((i / 2) | 0) % 24;
    const c = (i / 48) | 0;
    const fr = T.FRtoBR[(FRTOBR_HOME + slice) * 18 + m] - FRTOBR_HOME;
    return (T.URtoDF[c * 18 + m] * 24 + fr) * 2 + (parity ^ PARITY_FLIP[m]);
  });
  T.ready = true;
}

/** BFS distances from `root` over `moves` (a list of move numbers). */
function bfsPruning(size, moves, next, root = 0) {
  const table = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  table[root] = 0;
  let head = 0;
  let tail = 0;
  queue[tail++] = root;
  while (head < tail) {
    const i = queue[head++];
    const d = table[i] + 1;
    for (let k = 0; k < moves.length; k++) {
      const j = next(i, moves[k]);
      if (table[j] === 255) {
        table[j] = d;
        queue[tail++] = j;
      }
    }
  }
  return table;
}

export function initTables() {
  if (!T.ready) buildTables();
}

// -------------------------------------------------------------------- search

/** Nodes allowed per search. Tuned so twelve searches on ten cubes fit the 60 s wall with room. */
export const NODES_PER_CUBE = 3000000;

/**
 * The shortest solution of `facelets` found within `nodeBudget` search nodes
 * (and at most 22 moves), or null when none was found. Deterministic: the
 * budget counts nodes, never the clock.
 */
export function solveCube(facelets, nodeBudget = NODES_PER_CUBE) {
  initTables();
  const cube = fromFacelets(facelets);
  if (cube === null) return null;
  const flip0 = flipEncode(cube.eo);
  const twist0 = twistEncode(cube.co);
  const frtobr0 = permEncode(cube.ep, [8, 9, 10, 11], 12);
  const slice0 = (frtobr0 / 24) | 0;
  const parity0 = cornerParity(cube.cp);
  const urftodlf0 = permEncode(cube.cp, [0, 1, 2, 3, 4, 5], 8);
  const urtoul0 = permEncode(cube.ep, [0, 1, 2], 12);
  const ubtodf0 = permEncode(cube.ep, [3, 4, 5], 12);

  const twistM = T.twist;
  const flipM = T.flip;
  const frtobrM = T.FRtoBR;
  const urftodlfM = T.URFtoDLF;
  const urtodfM = T.URtoDF;
  const urtoulM = T.URtoUL;
  const ubtodfM = T.UBtoDF;
  const merge = T.merge;
  const sliceTwist = T.sliceTwist;
  const sliceFlip = T.sliceFlip;
  const p2a = T.sliceURFtoDLFParity;
  const p2b = T.sliceURtoDFParity;

  const dist1 = (flip, twist, slice) => {
    const a = sliceFlip[flip * N_SLICE + slice];
    const b = sliceTwist[twist * N_SLICE + slice];
    return a > b ? a : b;
  };
  const dist2 = (urtodf, urftodlf, frtobr, parity) => {
    // frtobr is the full coordinate; its slice part is SLICE_HOME in phase 2,
    // so the permutation part (0..23) is what the tables index by.
    const s = frtobr - FRTOBR_HOME;
    const a = p2a[(urftodlf * 24 + s) * 2 + parity];
    const b = p2b[(urtodf * 24 + s) * 2 + parity];
    return a > b ? a : b;
  };

  const path = new Int8Array(24);
  let best = null;
  let bestLen = 23; // one past the 22-move cap
  let spent = 0;
  let stop = false;

  function phase2(depth, togo, urtodf, urftodlf, frtobr, parity, last) {
    if (++spent > nodeBudget) {
      stop = true;
      return false;
    }
    if (dist2(urtodf, urftodlf, frtobr, parity) > togo) return false;
    if (togo === 0) return true;
    const moves = NEXT2[last];
    for (let k = 0; k < moves.length; k++) {
      const m = moves[k];
      path[depth] = m;
      if (
        phase2(
          depth + 1,
          togo - 1,
          urtodfM[urtodf * 18 + m],
          urftodlfM[urftodlf * 18 + m],
          frtobrM[frtobr * 18 + m],
          parity ^ PARITY_FLIP[m],
          (m / 3) | 0,
        )
      ) {
        return true;
      }
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    let urftodlf = urftodlf0;
    let frtobr = frtobr0;
    let parity = parity0;
    let urtoul = urtoul0;
    let ubtodf = ubtodf0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urftodlf = urftodlfM[urftodlf * 18 + m];
      frtobr = frtobrM[frtobr * 18 + m];
      parity ^= PARITY_FLIP[m];
      urtoul = urtoulM[urtoul * 18 + m];
      ubtodf = ubtodfM[ubtodf * 18 + m];
    }
    const urtodf = merge[urtoul * N_MERGE + ubtodf];
    if (urtodf < 0) return;
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(urtodf, urftodlf, frtobr, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urtodf, urftodlf, frtobr, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        // 14 moves or fewer is full points on every instance (par >= 14).
        if (bestLen <= 14) stop = true;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > nodeBudget) {
      stop = true;
      return;
    }
    if (togo === 0) {
      if (
        flip === 0 &&
        twist === 0 &&
        slice === SLICE_HOME &&
        (depth === 0 || !IN_MOVES2[path[depth - 1]])
      ) {
        startPhase2(depth);
      }
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    const moves = NEXT1[last];
    for (let k = 0; k < moves.length; k++) {
      const m = moves[k];
      path[depth] = m;
      phase1(
        depth + 1,
        togo - 1,
        flipM[flip * 18 + m],
        twistM[twist * 18 + m],
        (frtobrM[slice * 24 * 18 + m] / 24) | 0,
        (m / 3) | 0,
      );
      if (stop) return;
    }
  }

  const d1min = dist1(flip0, twist0, slice0);
  for (let d1 = d1min; d1 < bestLen && !stop; d1++) {
    phase1(0, d1, flip0, twist0, slice0, 6);
  }
  return best;
}

/**
 * The best solution over twelve independent two-phase searches of the same
 * cube: the three choices of UD axis, each on the cube and on its inverse,
 * each plain and mirrored. A search that reaches 14 moves or fewer already
 * earns full points, so the rest are skipped then. Deterministic: every
 * search budgets by node counts.
 */
export function solveCubeBest(facelets, perSearchBudget = NODES_PER_CUBE) {
  initTables();
  let best = null;
  // Each variant: the transformed string, and how to map a solution of it
  // back to a solution of the original cube (undo mirror, then axis, then
  // inversion — the reverse order of the transforms applied to the string).
  const variants = [];
  const pushVariant = (str, axis, inverse, mirror) => {
    variants.push({
      str,
      back: (moves) => {
        let m = mirror ? unmirrorMoves(moves) : moves;
        m = unrotateMoves(m, axis);
        if (inverse) m = invertMoves(m);
        return m;
      },
    });
  };
  for (let axis = 0; axis < 3; axis++) {
    pushVariant(rotateString(facelets, axis), axis, false, false);
    pushVariant(mirrorString(rotateString(facelets, axis)), axis, false, true);
  }
  const inv = invertString(facelets);
  if (inv !== null) {
    for (let axis = 0; axis < 3; axis++) {
      pushVariant(rotateString(inv, axis), axis, true, false);
      pushVariant(mirrorString(rotateString(inv, axis)), axis, true, true);
    }
  }
  for (const v of variants) {
    if (best !== null && best.length <= 14) break; // full points already
    const sol = solveCube(v.str, perSearchBudget);
    if (sol === null) continue;
    const moves = v.back(sol);
    if (best === null || moves.length < best.length) best = moves;
  }
  return best;
}
