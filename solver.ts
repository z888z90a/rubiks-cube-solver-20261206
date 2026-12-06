// Kociemba two-phase Rubik's Cube solver, written from scratch for
// rubiks-cube-solver-01-run-20261206. Pure TypeScript, no dependencies, no
// I/O, no clock reads, no randomness: every budget is a node count, so two
// runs on the same set write the same bytes.
//
// Design (differs from the previous round's solver in structure throughout):
// - The six quarter turns are defined as 4-cycles of cubie positions with an
//   orientation delta per landing position; the 18 moves are composed from
//   them, so no move table is written out by hand.
// - Phase 1 searches coordinate space only (corner twist, edge flip, E-slice
//   mask). When a prefix reaches the subgroup G1, the phase-2 coordinates
//   are recovered by replaying that prefix on the start cube with an
//   in-place flat-array applicator.
// - Pruning tables are stored slice-major (slice outermost) and built by a
//   level-by-level frontier BFS, with unreachable pairs filled by the max of
//   the one-coordinate distances (still an admissible lower bound).
// - Phase-1 moves are tried in order of increasing child lower bound at
//   shallow depths, where the choice of the first moves decides which large
//   subtree the search dives into; deeper levels keep a fixed move order.
// - The solver secures a 20-move solution first, then spends its budget
//   trying for 19 and for 18, and only falls back to 21/22 when nothing
//   shorter was found. When no 20-move solution exists with a phase-1 depth
//   up to 12, it retries at depth 13 before falling back. A search that
//   exhausts its space proves no shorter solution exists there, so the
//   19/18 attempts are skipped when the space they would cover is already
//   proven empty.

export const MOVE_NAMES = [
  'U', 'U2', "U'", 'R', 'R2', "R'", 'F', 'F2', "F'",
  'D', 'D2', "D'", 'L', 'L2', "L'", 'B', 'B2', "B'",
];
// Phase-2 moves: the subgroup G1 generators (quarter turns of U/D, half turns
// of R/L/F/B), as indices into MOVE_NAMES.
export const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
const OPP = [3, 4, 5, 0, 1, 2]; // opposite face of U, R, F, D, L, B

// ---------------------------------------------------------------------------
// Quarter turns as cycles.
//
// Corner positions: 0 URF, 1 UFL, 2 ULB, 3 UBR, 4 DFR, 5 DLF, 6 DBL, 7 DRB.
// Edge positions:   0 UR, 1 UF, 2 UL, 3 UB, 4 DR, 5 DF, 6 DL, 7 DB,
//                   8 FR, 9 FL, 10 BL, 11 BR.
// A cycle [p0, p1, p2, p3] sends the cubie at p0 to p1, p1 to p2, p2 to p3
// and p3 to p0 (clockwise as seen looking at the face). The orientation
// arrays give, for each cycle position in order, the orientation change the
// cubie landing there picks up (corner twist mod 3, edge flip mod 2).
// ---------------------------------------------------------------------------
interface QuarterTurn {
  corners: number[]; // 4-cycle of corner positions
  cornerOri: number[]; // twist delta per landing position
  edges: number[]; // 4-cycle of edge positions
  edgeOri: number[]; // flip delta per landing position
}

const QUARTER_TURNS: QuarterTurn[] = [
  { corners: [0, 1, 2, 3], cornerOri: [0, 0, 0, 0], edges: [0, 1, 2, 3], edgeOri: [0, 0, 0, 0] }, // U
  { corners: [0, 3, 7, 4], cornerOri: [2, 1, 2, 1], edges: [0, 11, 4, 8], edgeOri: [0, 0, 0, 0] }, // R
  { corners: [0, 4, 5, 1], cornerOri: [1, 2, 1, 2], edges: [1, 8, 5, 9], edgeOri: [1, 1, 1, 1] }, // F
  { corners: [4, 7, 6, 5], cornerOri: [0, 0, 0, 0], edges: [4, 7, 6, 5], edgeOri: [0, 0, 0, 0] }, // D
  { corners: [1, 5, 6, 2], cornerOri: [1, 2, 1, 2], edges: [2, 9, 6, 10], edgeOri: [0, 0, 0, 0] }, // L
  { corners: [2, 6, 7, 3], cornerOri: [1, 2, 1, 2], edges: [3, 10, 7, 11], edgeOri: [1, 1, 1, 1] }, // B
];

interface CubieTransform {
  cp: number[]; // cp[to] = source position of the corner landing at `to`
  co: number[]; // twist added at `to`
  ep: number[]; // ep[to] = source position of the edge landing at `to`
  eo: number[]; // flip added at `to`
}

function identityTransform(): CubieTransform {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7],
    co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

// The transform of one quarter turn, from its cycles.
function quarterTransform(q: QuarterTurn): CubieTransform {
  const t = identityTransform();
  for (let i = 0; i < 4; i++) {
    const from = q.corners[i];
    const to = q.corners[(i + 1) % 4];
    t.cp[to] = from;
    // The orientation delta belongs to the landing position `to`, which is
    // cycle position (i + 1) % 4, not to the position the cubie came from.
    t.co[to] = q.cornerOri[(i + 1) % 4];
  }
  for (let i = 0; i < 4; i++) {
    const from = q.edges[i];
    const to = q.edges[(i + 1) % 4];
    t.ep[to] = from;
    t.eo[to] = q.edgeOri[(i + 1) % 4];
  }
  return t;
}

// Compose: apply `a`, then `b`. new[to] = a[b[to]] with orientations added.
function compose(a: CubieTransform, b: CubieTransform): CubieTransform {
  const cp = new Array<number>(8);
  const co = new Array<number>(8);
  const ep = new Array<number>(12);
  const eo = new Array<number>(12);
  for (let to = 0; to < 8; to++) {
    cp[to] = a.cp[b.cp[to]];
    co[to] = (a.co[b.cp[to]] + b.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    ep[to] = a.ep[b.ep[to]];
    eo[to] = (a.eo[b.ep[to]] + b.eo[to]) % 2;
  }
  return { cp, co, ep, eo };
}

// The 18 moves as flat cubie tables, move m = face * 3 + power where power 0
// is a quarter turn, 1 a half turn, 2 a counter-quarter turn.
const CP18: number[] = new Array<number>(18 * 8);
const CO18: number[] = new Array<number>(18 * 8);
const EP18: number[] = new Array<number>(18 * 12);
const EO18: number[] = new Array<number>(18 * 12);
for (let face = 0; face < 6; face++) {
  const q = quarterTransform(QUARTER_TURNS[face]);
  let acc = identityTransform();
  for (let power = 0; power < 3; power++) {
    acc = compose(acc, q);
    const m = face * 3 + power;
    for (let to = 0; to < 8; to++) {
      CP18[m * 8 + to] = acc.cp[to];
      CO18[m * 8 + to] = acc.co[to];
    }
    for (let to = 0; to < 12; to++) {
      EP18[m * 12 + to] = acc.ep[to];
      EO18[m * 12 + to] = acc.eo[to];
    }
  }
}

// ---------------------------------------------------------------------------
// Facelets.
// The 54-letter string lists faces U, R, F, D, L, B, nine facelets each, row
// by row as seen from outside with U up. Corner and edge facelet positions
// follow the net: URF sits on U9/R1/F3, and so on.
// ---------------------------------------------------------------------------
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];
const CORNER_BY_COLOR = new Map<string, number>(CORNER_COLOR.map((c, i) => [c, i]));
const EDGE_BY_COLOR = new Map<string, number>(EDGE_COLOR.map((c, i) => [c, i]));

export interface CubeState {
  cp: number[]; // corner permutation: cubie at each position
  co: number[]; // corner orientation per position
  ep: number[]; // edge permutation
  eo: number[]; // edge orientation per position
}

/** The cube a 54-letter facelet string names, or null when it names no cube. */
export function parseFacelets(s: string): CubeState | null {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let f = 0; f < 6; f++) if (s[9 * f + 4] !== 'URFDLB'[f]) return null;
  const cp = new Array<number>(8);
  const co = new Array<number>(8);
  const ep = new Array<number>(12);
  const eo = new Array<number>(12);
  const seenC = new Set<number>();
  for (let i = 0; i < 8; i++) {
    const tri = CORNER_FACELET[i];
    let ori = -1;
    for (let k = 0; k < 3; k++) {
      const ch = s[tri[k]];
      if (ch === 'U' || ch === 'D') { ori = k; break; }
    }
    if (ori < 0) return null;
    const key = s[tri[ori]] + s[tri[(ori + 1) % 3]] + s[tri[(ori + 2) % 3]];
    const cubie = CORNER_BY_COLOR.get(key);
    if (cubie === undefined || seenC.has(cubie)) return null;
    seenC.add(cubie);
    cp[i] = cubie;
    co[i] = ori;
  }
  const seenE = new Set<number>();
  for (let i = 0; i < 12; i++) {
    const pair = EDGE_FACELET[i];
    const a = s[pair[0]];
    const b = s[pair[1]];
    let cubie = EDGE_BY_COLOR.get(a + b);
    let ori = 0;
    if (cubie === undefined) {
      cubie = EDGE_BY_COLOR.get(b + a);
      ori = 1;
    }
    if (cubie === undefined || seenE.has(cubie)) return null;
    seenE.add(cubie);
    ep[i] = cubie;
    eo[i] = ori;
  }
  const cube = { cp, co, ep, eo };
  if (toFacelets(cube) !== s) return null;
  return cube;
}

/** The facelet string of a cubie cube. */
export function toFacelets(c: CubeState): string {
  const out = new Array<string>(54);
  for (let f = 0; f < 6; f++) out[9 * f + 4] = 'URFDLB'[f];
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

// ---------------------------------------------------------------------------
// Coordinates. Factorial number system for permutations; base-3 corner
// twist (first seven corners; the eighth follows from the twist sum) and
// base-2 edge flip (first eleven edges); E-slice mask indexed by rank among
// the 495 four-bit masks of twelve bits.
// ---------------------------------------------------------------------------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 479001600, 6227020800];

function permIndex(p: ArrayLike<number>): number {
  const n = p.length;
  let idx = 0;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) smaller++;
    idx += smaller * FACT[n - 1 - i];
  }
  return idx;
}

function permFromIndex(idx: number, n: number, out: number[]): void {
  const avail: number[] = [];
  for (let i = 0; i < n; i++) avail.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const q = (idx / f) | 0;
    idx -= q * f;
    out[i] = avail[q];
    avail.splice(q, 1);
  }
}

function twistOf(co: ArrayLike<number>): number {
  let t = 0;
  for (let i = 0; i < 7; i++) t = 3 * t + co[i];
  return t;
}

function twistToCo(twist: number, co: number[]): void {
  let sum = 0;
  for (let i = 6; i >= 0; i--) {
    co[i] = twist % 3;
    sum += co[i];
    twist = (twist / 3) | 0;
  }
  co[7] = (3 - (sum % 3)) % 3;
}

function flipOf(eo: ArrayLike<number>): number {
  let f = 0;
  for (let i = 0; i < 11; i++) f = 2 * f + eo[i];
  return f;
}

function flipToEo(flip: number, eo: number[]): void {
  let sum = 0;
  for (let i = 10; i >= 0; i--) {
    eo[i] = flip % 2;
    sum += eo[i];
    flip = (flip / 2) | 0;
  }
  eo[11] = sum % 2;
}

// Rank of a 12-bit mask with four bits set, among all such masks. Rank 0 is
// the solved mask (the four E-slice edges in slots 8..11); the rest follow
// in increasing numeric order. Rank 0 must be the solved state: the pruning
// tables measure distance from index 0, and phase 1 tests slice == 0 for
// "in the subgroup G1".
const SOLVED_SLICE_MASK = (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11);
const SLICE_RANK = new Int16Array(4096).fill(-1);
const SLICE_MASK: number[] = new Array<number>(495);
{
  SLICE_RANK[SOLVED_SLICE_MASK] = 0;
  SLICE_MASK[0] = SOLVED_SLICE_MASK;
  let rank = 1;
  for (let mask = 0; mask < 4096; mask++) {
    let bits = 0;
    for (let b = 0; b < 12; b++) if (mask & (1 << b)) bits++;
    if (bits === 4 && mask !== SOLVED_SLICE_MASK) {
      SLICE_RANK[mask] = rank;
      SLICE_MASK[rank] = mask;
      rank++;
    }
  }
}

function sliceOf(ep: ArrayLike<number>): number {
  let mask = 0;
  for (let slot = 0; slot < 12; slot++) if (ep[slot] >= 8) mask |= 1 << slot;
  return SLICE_RANK[mask];
}

// ---------------------------------------------------------------------------
// Coordinate move tables. Each table maps (coordinate, move) to the
// coordinate after the move; phase-2 tables cover the ten G1 moves only.
// ---------------------------------------------------------------------------
function buildTwistMove(): Uint16Array {
  const t = new Uint16Array(2187 * 18);
  const co = new Array<number>(8);
  const next = new Array<number>(8);
  for (let v = 0; v < 2187; v++) {
    twistToCo(v, co);
    for (let m = 0; m < 18; m++) {
      for (let to = 0; to < 8; to++) next[to] = (co[CP18[m * 8 + to]] + CO18[m * 8 + to]) % 3;
      t[v * 18 + m] = twistOf(next);
    }
  }
  return t;
}

function buildFlipMove(): Uint16Array {
  const t = new Uint16Array(2048 * 18);
  const eo = new Array<number>(12);
  const next = new Array<number>(12);
  for (let v = 0; v < 2048; v++) {
    flipToEo(v, eo);
    for (let m = 0; m < 18; m++) {
      for (let to = 0; to < 12; to++) next[to] = (eo[EP18[m * 12 + to]] + EO18[m * 12 + to]) % 2;
      t[v * 18 + m] = flipOf(next);
    }
  }
  return t;
}

function buildSliceMove(): Uint16Array {
  const t = new Uint16Array(495 * 18);
  for (let v = 0; v < 495; v++) {
    const mask = SLICE_MASK[v];
    for (let m = 0; m < 18; m++) {
      let next = 0;
      for (let to = 0; to < 12; to++) if (mask & (1 << EP18[m * 12 + to])) next |= 1 << to;
      t[v * 18 + m] = SLICE_RANK[next];
    }
  }
  return t;
}

function buildCpMove(): Uint16Array {
  const t = new Uint16Array(40320 * 10);
  const p = new Array<number>(8);
  const next = new Array<number>(8);
  for (let v = 0; v < 40320; v++) {
    permFromIndex(v, 8, p);
    for (let j = 0; j < 10; j++) {
      const m = P2_MOVES[j];
      for (let to = 0; to < 8; to++) next[to] = p[CP18[m * 8 + to]];
      t[v * 10 + j] = permIndex(next);
    }
  }
  return t;
}

// U/D edge permutation (edges 0..7) under the ten G1 moves. A G1 move keeps
// the U/D edges inside slots 0..7, so this coordinate is well defined.
function buildEpMove(): Uint16Array {
  const t = new Uint16Array(40320 * 10);
  const p = new Array<number>(8);
  const next = new Array<number>(8);
  for (let v = 0; v < 40320; v++) {
    permFromIndex(v, 8, p);
    for (let j = 0; j < 10; j++) {
      const m = P2_MOVES[j];
      for (let to = 0; to < 8; to++) next[to] = p[EP18[m * 12 + to]];
      t[v * 10 + j] = permIndex(next);
    }
  }
  return t;
}

// E-slice edge permutation (edges 8..11, stored minus 8) under the G1 moves.
function buildSpMove(): Uint8Array {
  const t = new Uint8Array(24 * 10);
  const p = new Array<number>(4);
  const next = new Array<number>(4);
  for (let v = 0; v < 24; v++) {
    permFromIndex(v, 4, p);
    for (let j = 0; j < 10; j++) {
      const m = P2_MOVES[j];
      for (let to = 0; to < 4; to++) next[to] = p[EP18[m * 12 + 8 + to] - 8];
      t[v * 10 + j] = permIndex(next);
    }
  }
  return t;
}

// ---------------------------------------------------------------------------
// Pruning tables: breadth-first distances in two-coordinate product graphs,
// stored slice-major (index = second * sizeFirst + first). Built level by
// level from the solved pair; pairs the moves never reach keep -1 here and
// are filled afterwards with the max of the one-coordinate distances, which
// stays an admissible lower bound.
// ---------------------------------------------------------------------------
function bfsPair(
  moveFirst: Uint16Array | Uint8Array,
  sizeFirst: number,
  moveSecond: Uint16Array | Uint8Array,
  sizeSecond: number,
  nMoves: number,
): Int8Array {
  const size = sizeFirst * sizeSecond;
  const dist = new Int8Array(size).fill(-1);
  dist[0] = 0;
  let frontier: number[] = [0];
  let depth = 0;
  while (frontier.length > 0) {
    depth++;
    const next: number[] = [];
    for (const s of frontier) {
      const first = s % sizeFirst;
      const second = (s / sizeFirst) | 0;
      const baseFirst = first * nMoves;
      const baseSecond = second * nMoves;
      for (let m = 0; m < nMoves; m++) {
        const ns = moveSecond[baseSecond + m] * sizeFirst + moveFirst[baseFirst + m];
        if (dist[ns] === -1) {
          dist[ns] = depth;
          next.push(ns);
        }
      }
    }
    frontier = next;
  }
  return dist;
}

function bfsSingle(move: Uint16Array | Uint8Array, size: number, nMoves: number): Int8Array {
  const dist = new Int8Array(size).fill(-1);
  dist[0] = 0;
  let frontier: number[] = [0];
  let depth = 0;
  while (frontier.length > 0) {
    depth++;
    const next: number[] = [];
    for (const s of frontier) {
      const base = s * nMoves;
      for (let m = 0; m < nMoves; m++) {
        const ns = move[base + m];
        if (dist[ns] === -1) {
          dist[ns] = depth;
          next.push(ns);
        }
      }
    }
    frontier = next;
  }
  return dist;
}

// Fill unreachable pairs with max(one-coordinate distances).
function fillUnreached(
  pair: Int8Array,
  sizeFirst: number,
  sizeSecond: number,
  depthFirst: Int8Array,
  depthSecond: Int8Array,
): void {
  for (let s = 0; s < pair.length; s++) {
    if (pair[s] === -1) {
      const first = s % sizeFirst;
      const second = (s / sizeFirst) | 0;
      pair[s] = Math.max(depthFirst[first], depthSecond[second]);
    }
  }
}

interface Tables {
  twistMove: Uint16Array;
  flipMove: Uint16Array;
  sliceMove: Uint16Array;
  cpMove: Uint16Array;
  epMove: Uint16Array;
  spMove: Uint8Array;
  // Phase-1 lower bounds, slice-major: [slice * 2187 + twist], [slice * 2048 + flip].
  p1TwistSlice: Int8Array;
  p1FlipSlice: Int8Array;
  // Phase-2 lower bounds, slice-perm-major: [sp * 40320 + cp], [sp * 40320 + ep].
  p2CornerSlice: Int8Array;
  p2EdgeSlice: Int8Array;
}

let TABLES: Tables | null = null;

function buildTables(): Tables {
  const twistMove = buildTwistMove();
  const flipMove = buildFlipMove();
  const sliceMove = buildSliceMove();
  const cpMove = buildCpMove();
  const epMove = buildEpMove();
  const spMove = buildSpMove();
  const dTwist = bfsSingle(twistMove, 2187, 18);
  const dFlip = bfsSingle(flipMove, 2048, 18);
  const dSlice = bfsSingle(sliceMove, 495, 18);
  const dCp = bfsSingle(cpMove, 40320, 10);
  const dEp = bfsSingle(epMove, 40320, 10);
  const dSp = bfsSingle(spMove, 24, 10);
  const p1TwistSlice = bfsPair(twistMove, 2187, sliceMove, 495, 18);
  fillUnreached(p1TwistSlice, 2187, 495, dTwist, dSlice);
  const p1FlipSlice = bfsPair(flipMove, 2048, sliceMove, 495, 18);
  fillUnreached(p1FlipSlice, 2048, 495, dFlip, dSlice);
  const p2CornerSlice = bfsPair(cpMove, 40320, spMove, 24, 10);
  fillUnreached(p2CornerSlice, 40320, 24, dCp, dSp);
  const p2EdgeSlice = bfsPair(epMove, 40320, spMove, 24, 10);
  fillUnreached(p2EdgeSlice, 40320, 24, dEp, dSp);
  return {
    twistMove, flipMove, sliceMove, cpMove, epMove, spMove,
    p1TwistSlice, p1FlipSlice, p2CornerSlice, p2EdgeSlice,
  };
}

function getTables(): Tables {
  if (TABLES === null) TABLES = buildTables();
  return TABLES;
}

// ---------------------------------------------------------------------------
// Search. Iterative deepening over the total length: secure a 20-move
// solution, then try for 19 and 18, and only fall back to 21/22 when nothing
// shorter was found. Every budget is a node count, so the search is fully
// deterministic: the same cube always yields the same moves.
// ---------------------------------------------------------------------------
const BUDGET_EXCEEDED = Symbol('budget-exceeded');

export interface SolverCaps {
  cap20: number;
  cap19: number;
  cap18: number;
  cap20d13: number; // phase-1 depth 13 retry for a 20-move solution
  cap21: number;
  cap22: number;
}

export const DEFAULT_CAPS: SolverCaps = {
  cap20: 20000000,
  cap19: 40000000,
  cap18: 15000000,
  cap20d13: 15000000,
  cap21: 10000000,
  cap22: 10000000,
};

// Phase-1 depths tried per total, in this order: the usual depths first
// (leaving the largest phase-2 budget), then the shallow ones.
const D1_ORDER_12 = [10, 11, 12, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0];
// Depth 13 alone: only used as a fallback for a 20-move solution, where the
// phase-2 budget is small (7) and a deep phase-1 prefix can still pay off.
const D1_ORDER_13 = [13];

// Phase-1 moves are sorted by child lower bound while depth is below this.
const ORDER_DEPTH = 5;

export interface SolveResult {
  moves: number[];
  nodes: number;
}

export function createSolver() {
  const T = getTables();
  // Hoist the tables into locals: the search does millions of lookups, and
  // a property load per lookup (twistMove[...]) is measurable there.
  const twistMove = T.twistMove;
  const flipMove = T.flipMove;
  const sliceMove = T.sliceMove;
  const cpMove = T.cpMove;
  const epMove = T.epMove;
  const spMove = T.spMove;
  const p1TwistSlice = T.p1TwistSlice;
  const p1FlipSlice = T.p1FlipSlice;
  const p2CornerSlice = T.p2CornerSlice;
  const p2EdgeSlice = T.p2EdgeSlice;
  const path = new Int8Array(24);
  // Candidate move scratch (phase 1), one row of 18 per search depth: the
  // recursion reuses these, so a shared single row would be clobbered by a
  // child call while its parent still iterates it.
  const candM = new Int8Array(24 * 18);
  const candLb = new Int8Array(24 * 18);
  const candTw = new Int16Array(24 * 18);
  const candFl = new Int16Array(24 * 18);
  const candSl = new Int16Array(24 * 18);
  // Replay scratch: flat cubie arrays for recovering phase-2 coordinates.
  const rCp = new Int8Array(8);
  const rCo = new Int8Array(8);
  const rEp = new Int8Array(12);
  const rEo = new Int8Array(12);
  const tCp = new Int8Array(8);
  const tCo = new Int8Array(8);
  const tEp = new Int8Array(12);
  const tEo = new Int8Array(12);

  let nodes = 0;
  let budget = 0;
  let totalMax = 0;
  let foundLen = -1;
  let startTwist = 0;
  let startFlip = 0;
  let startSlice = 0;
  let startCp: number[] = [];
  let startCo: number[] = [];
  let startEp: number[] = [];
  let startEo: number[] = [];

  function applyToReplay(m: number): void {
    const b8 = m * 8;
    const b12 = m * 12;
    for (let to = 0; to < 8; to++) {
      tCp[to] = rCp[CP18[b8 + to]];
      tCo[to] = (rCo[CP18[b8 + to]] + CO18[b8 + to]) % 3;
    }
    for (let to = 0; to < 12; to++) {
      tEp[to] = rEp[EP18[b12 + to]];
      tEo[to] = (rEo[EP18[b12 + to]] + EO18[b12 + to]) % 2;
    }
    rCp.set(tCp);
    rCo.set(tCo);
    rEp.set(tEp);
    rEo.set(tEo);
  }

  // Replays the phase-1 prefix on the start cube and reads off the phase-2
  // coordinates. Inside G1 the U/D edges occupy slots 0..7 and the E-slice
  // edges slots 8..11, so both permutations are well defined there.
  function replayPhase2(depth: number): { cp: number; ep: number; sp: number } {
    rCp.set(startCp);
    rCo.set(startCo);
    rEp.set(startEp);
    rEo.set(startEo);
    for (let i = 0; i < depth; i++) applyToReplay(path[i]);
    const sp4 = [rEp[8] - 8, rEp[9] - 8, rEp[10] - 8, rEp[11] - 8];
    return {
      cp: permIndex(rCp),
      ep: permIndex(rEp.subarray(0, 8)),
      sp: permIndex(sp4),
    };
  }

  function phase2(depth: number, maxD2: number, base: number, cp: number, ep: number, sp: number): boolean {
    nodes++;
    if (nodes > budget) throw BUDGET_EXCEEDED;
    if (cp === 0 && ep === 0 && sp === 0) {
      foundLen = base + depth;
      return true;
    }
    if (depth === maxD2) return false;
    const lb = Math.max(p2CornerSlice[sp * 40320 + cp], p2EdgeSlice[sp * 40320 + ep]);
    if (depth + lb > maxD2) return false;
    const at = base + depth;
    const lastFace = at > 0 ? (path[at - 1] / 3) | 0 : -1;
    const prevFace = at > 1 ? (path[at - 2] / 3) | 0 : -1;
    for (let j = 0; j < 10; j++) {
      const m = P2_MOVES[j];
      const f = (m / 3) | 0;
      if (f === lastFace) continue;
      if (at >= 2 && f === prevFace && lastFace === OPP[f]) continue;
      path[at] = m;
      if (
        phase2(
          depth + 1,
          maxD2,
          base,
          cpMove[cp * 10 + j],
          epMove[ep * 10 + j],
          spMove[sp * 10 + j],
        )
      ) {
        return true;
      }
    }
    return false;
  }

  function phase1(
    depth: number,
    maxD1: number,
    tw: number,
    fl: number,
    sl: number,
    lastFace: number,
    prevFace: number,
  ): boolean {
    nodes++;
    if (nodes > budget) throw BUDGET_EXCEEDED;
    if (depth === maxD1) {
      if (tw === 0 && fl === 0 && sl === 0) {
        const coords = replayPhase2(depth);
        if (phase2(0, totalMax - depth, depth, coords.cp, coords.ep, coords.sp)) return true;
      }
      return false;
    }
    const lb = Math.max(p1TwistSlice[sl * 2187 + tw], p1FlipSlice[sl * 2048 + fl]);
    if (depth + lb > maxD1) return false;
    // Gather the moves that can still reach G1 in time, with the child
    // coordinates and lower bound each. Shallow levels sort them by bound
    // so the search dives into the most promising subtree first; deeper
    // levels keep the fixed move order to stay fast.
    const row = depth * 18;
    let n = 0;
    for (let m = 0; m < 18; m++) {
      const f = (m / 3) | 0;
      if (f === lastFace) continue;
      if (depth >= 2 && f === prevFace && lastFace === OPP[f]) continue;
      const ntw = twistMove[tw * 18 + m];
      const nfl = flipMove[fl * 18 + m];
      const nsl = sliceMove[sl * 18 + m];
      const childLb = Math.max(p1TwistSlice[nsl * 2187 + ntw], p1FlipSlice[nsl * 2048 + nfl]);
      if (depth + 1 + childLb > maxD1) continue;
      candM[row + n] = m;
      candLb[row + n] = childLb;
      candTw[row + n] = ntw;
      candFl[row + n] = nfl;
      candSl[row + n] = nsl;
      n++;
    }
    if (depth < ORDER_DEPTH) {
      for (let i = 1; i < n; i++) {
        const m0 = candM[row + i];
        const l0 = candLb[row + i];
        const t0 = candTw[row + i];
        const f0 = candFl[row + i];
        const s0 = candSl[row + i];
        let j = i - 1;
        while (j >= 0 && candLb[row + j] > l0) {
          candM[row + j + 1] = candM[row + j];
          candLb[row + j + 1] = candLb[row + j];
          candTw[row + j + 1] = candTw[row + j];
          candFl[row + j + 1] = candFl[row + j];
          candSl[row + j + 1] = candSl[row + j];
          j--;
        }
        candM[row + j + 1] = m0;
        candLb[row + j + 1] = l0;
        candTw[row + j + 1] = t0;
        candFl[row + j + 1] = f0;
        candSl[row + j + 1] = s0;
      }
    }
    for (let i = 0; i < n; i++) {
      path[depth] = candM[row + i];
      if (
        phase1(depth + 1, maxD1, candTw[row + i], candFl[row + i], candSl[row + i], (candM[row + i] / 3) | 0, lastFace)
      ) {
        return true;
      }
    }
    return false;
  }

  // One bounded search for a solution of total length at most `total`,
  // trying the given phase-1 depths in order. Sets `lastExhausted` true when
  // the whole space was covered (no solution exists there), false when the
  // node budget cut the search short.
  let lastExhausted = false;

  function searchTotal(total: number, cap: number, d1order: number[]): number[] | null {
    totalMax = total;
    budget = nodes + cap;
    foundLen = -1;
    lastExhausted = false;
    try {
      for (const d1 of d1order) {
        if (d1 > total) continue;
        if (phase1(0, d1, startTwist, startFlip, startSlice, -1, -1)) {
          return Array.from(path.slice(0, foundLen));
        }
      }
      lastExhausted = true;
    } catch (e) {
      if (e !== BUDGET_EXCEEDED) throw e;
    }
    return null;
  }

  function solve(cube: CubeState, caps: SolverCaps = DEFAULT_CAPS): SolveResult | null {
    startTwist = twistOf(cube.co);
    startFlip = flipOf(cube.eo);
    startSlice = sliceOf(cube.ep);
    startCp = cube.cp.slice();
    startCo = cube.co.slice();
    startEp = cube.ep.slice();
    startEo = cube.eo.slice();
    nodes = 0;
    // Secure a 20-move solution. If none exists with a phase-1 depth up to
    // 12, no 19 or 18 exists there either (either would be a solution of
    // length at most 20 in the same space), so skip straight to the fallback.
    const r20 = searchTotal(20, caps.cap20, D1_ORDER_12);
    if (r20 !== null) {
      let best: number[] = r20;
      const r19 = searchTotal(19, caps.cap19, D1_ORDER_12);
      if (r19 !== null) best = r19;
      // An 18-move solution is a solution of length at most 19, so it can
      // only exist when the 19-search found one or ran out of budget; when
      // the 19-search exhausted the space, the 18-search would exhaust it too.
      if (r19 !== null || !lastExhausted) {
        const r18 = searchTotal(18, caps.cap18, D1_ORDER_12);
        if (r18 !== null) best = r18;
      }
      return { moves: best, nodes };
    }
    if (lastExhausted) {
      // No 20-move solution with phase-1 depth up to 12: retry at depth 13,
      // where the phase-2 budget is small but a deep prefix can still work.
      const r20d13 = searchTotal(20, caps.cap20d13, D1_ORDER_13);
      if (r20d13 !== null) return { moves: r20d13, nodes };
    }
    const r21 = searchTotal(21, caps.cap21, D1_ORDER_12);
    if (r21 !== null) return { moves: r21, nodes };
    const r22 = searchTotal(22, caps.cap22, D1_ORDER_12);
    if (r22 !== null) return { moves: r22, nodes };
    return null;
  }

  return { solve };
}

export type Solver = ReturnType<typeof createSolver>;
