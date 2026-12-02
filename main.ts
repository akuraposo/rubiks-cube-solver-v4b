// Rubik's Cube solver — approach B (v4b): PDB-guided two-phase IDA*.
//
// Method (written from scratch for this entry; the two-phase structure is
// Kociemba's public algorithm and the coordinates are its standard ones):
//   Phase 1 drives the cube into G1 = <U, D, R2, L2, F2, B2> with IDA*
//   over pattern-database pruning tables built at startup by BFS: slice+twist,
//   slice+flip and twist+flip (the heuristic is the max of the three).
//   Phase 2 solves inside G1 with IDA* over the two classic pruning tables
//   (slice x corner-6-perm x parity, slice x edge-6-perm x parity), the max of
//   which is the heuristic. (Full-perm tables were tried and dropped: (CP,
//   slice) is isomorphic to (URF, slice, parity), so they add nothing.)
//   On top of the classic search:
//     - the same cube is solved under THREE whole-cube orientations (the U/D,
//       F/B and R/L axes as phase 1's axis) and the shortest solution kept:
//       a random scramble has no preferred axis, so the axis that happens to
//       admit the shortest phase 1 wins.
//     - a transposition table in phase 2 that stores, per state, the largest
//       "moves left" of a fully explored failed visit, together with a
//       verification key for the state, so a revisit with no more moves left
//       is pruned soundly. Phase 2 checks for a solved cube at EVERY node, so
//       a completed visit proves there is no solution within that many moves.
//       Phase 1 has NO transposition table on purpose: its search is bounded
//       by an absolute depth, so a visit with more moves left does not cover
//       a visit with fewer — pruning across depths there silently drops
//       solutions.
//     - a deterministic NODE budget (never the wall clock) with adaptive
//       rollover: cubes that finish early hand their unused nodes to later
//       cubes (and, inside one cube, an orientation that finishes early hands
//       its unused nodes to the next orientation), so two runs on one set
//       write byte-identical output.
//   If the main search ever fails to answer a cube, a plain two-phase
//   fallback (ascending phase-1 depths, generous depth cap) answers it, so no
//   cube is ever left without a solution.
//
// One program answers all 10 cubes of a set in one run:
//   MAKEFUN_INPUT_DIR=/input  MAKEFUN_OUTPUT_DIR=/output  node main.ts
// Node 22, standard library only, no network at runtime, no wall clock, no
// randomness. All tables are built at startup from the move definitions; the
// repository ships source only.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ------------------------------------------------------------------ tuning
const CFG = {
  // Node budget for the whole set (10 cubes). Calibrated so a local run
  // stays well inside the 60 s wall budget; see README.
  totalNodes: 480_000_000,
  // Per-cube node cap for the first (fallback) search: find any solution.
  firstNodes: 2_000_000,
  // Deepest phase-1 depth the search enumerates.
  d1Max: 16,
  // Deepest phase-2 depth attempted in the improvement pass.
  d2MaxImprove: 14,
  // Deepest phase-2 depth attempted in the first-solution pass.
  d2MaxFirst: 22,
  // Order phase-2 candidates by their heuristic (best first). Ablation flag.
  orderPhase2: false,
  // How many whole-cube orientations to try (1 = U/D axis only, 3 = all).
  // Ablation flag.
  orientations: 3,
  // Phase-1 depth order: ascending. The cheap shallow depths are enumerated
  // first, so a good solution is found early and tightens the best-length
  // cap before the expensive deep enumerations run. (Middle-out was tried
  // and scored lower — see README.)
  d1Order: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16],
};

// ------------------------------------------------------------------ cube
// Faces U, R, F, D, L, B. Corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB;
// edges UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR. A move is
// face * 3 + power (0 quarter, 1 half, 2 counter-quarter), HTM.
// The six quarter turns below are the kit's published cubie model
// (generator/subject/cube.mjs, ported from cubejs): `p[to]` is the cubie that
// moves INTO position `to`, `o[to]` the orientation it gains there.
const FACES = 'URFDLB';
const BASIC_CP = [
  [3, 0, 1, 2, 4, 5, 6, 7],
  [4, 1, 2, 0, 7, 5, 6, 3],
  [1, 5, 2, 3, 0, 4, 6, 7],
  [0, 1, 2, 3, 5, 6, 7, 4],
  [0, 2, 6, 3, 4, 1, 5, 7],
  [0, 1, 3, 7, 4, 5, 2, 6],
];
const BASIC_CO = [
  [0, 0, 0, 0, 0, 0, 0, 0],
  [2, 0, 0, 1, 1, 0, 0, 2],
  [1, 2, 0, 0, 2, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 2, 0, 0, 2, 1, 0],
  [0, 0, 1, 2, 0, 0, 2, 1],
];
const BASIC_EP = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11],
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0],
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11],
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11],
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11],
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7],
];
const BASIC_EO = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
];

export type Cub = { cp: Int8Array; co: Int8Array; ep: Int8Array; eo: Int8Array };

export function solvedCube(): Cub {
  return {
    cp: Int8Array.from([0, 1, 2, 3, 4, 5, 6, 7]),
    co: new Int8Array(8),
    ep: Int8Array.from([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]),
    eo: new Int8Array(12),
  };
}

function cornerMul(c: Cub, face: number): void {
  const cp = c.cp, co = c.co, p = BASIC_CP[face], o = BASIC_CO[face];
  const ncp = new Int8Array(8), nco = new Int8Array(8);
  for (let i = 0; i < 8; i++) { ncp[i] = cp[p[i]]; nco[i] = (co[p[i]] + o[i]) % 3; }
  c.cp = ncp; c.co = nco;
}
function edgeMul(c: Cub, face: number): void {
  const ep = c.ep, eo = c.eo, p = BASIC_EP[face], o = BASIC_EO[face];
  const nep = new Int8Array(12), neo = new Int8Array(12);
  for (let i = 0; i < 12; i++) { nep[i] = ep[p[i]]; neo[i] = (eo[p[i]] + o[i]) % 2; }
  c.ep = nep; c.eo = neo;
}
export function applyMove(c: Cub, m: number): void {
  const face = (m / 3) | 0;
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) { cornerMul(c, face); edgeMul(c, face); }
}

// Allocation-free turns, for the phase-1 replays (tens of thousands per
// cube): the allocating version above would spend the search's time in the
// garbage collector.
const TMP_CP = new Int8Array(8), TMP_CO = new Int8Array(8);
const TMP_EP = new Int8Array(12), TMP_EO = new Int8Array(12);
export function applyMoveInPlace(c: Cub, m: number): void {
  const face = (m / 3) | 0;
  const times = (m % 3) + 1;
  const cp = c.cp, co = c.co, ep = c.ep, eo = c.eo;
  const p = BASIC_CP[face], o = BASIC_CO[face], q = BASIC_EP[face], r = BASIC_EO[face];
  for (let k = 0; k < times; k++) {
    for (let i = 0; i < 8; i++) { TMP_CP[i] = cp[p[i]]; TMP_CO[i] = (co[p[i]] + o[i]) % 3; }
    for (let i = 0; i < 8; i++) { cp[i] = TMP_CP[i]; co[i] = TMP_CO[i]; }
    for (let i = 0; i < 12; i++) { TMP_EP[i] = ep[q[i]]; TMP_EO[i] = (eo[q[i]] + r[i]) % 2; }
    for (let i = 0; i < 12; i++) { ep[i] = TMP_EP[i]; eo[i] = TMP_EO[i]; }
  }
}
export function isSolved(c: Cub): boolean {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// Facelet string (Kociemba order: faces U, R, F, D, L, B) -> cubie cube.
function faceIdx(face: string, n: number): number {
  return 9 * FACES.indexOf(face) + n - 1;
}
export const CORNER_FACELET = [
  [faceIdx('U', 9), faceIdx('R', 1), faceIdx('F', 3)],
  [faceIdx('U', 7), faceIdx('F', 1), faceIdx('L', 3)],
  [faceIdx('U', 1), faceIdx('L', 1), faceIdx('B', 3)],
  [faceIdx('U', 3), faceIdx('B', 1), faceIdx('R', 3)],
  [faceIdx('D', 3), faceIdx('F', 9), faceIdx('R', 7)],
  [faceIdx('D', 1), faceIdx('L', 9), faceIdx('F', 7)],
  [faceIdx('D', 7), faceIdx('B', 9), faceIdx('L', 7)],
  [faceIdx('D', 9), faceIdx('R', 9), faceIdx('B', 7)],
];
export const EDGE_FACELET = [
  [faceIdx('U', 6), faceIdx('R', 2)],
  [faceIdx('U', 8), faceIdx('F', 2)],
  [faceIdx('U', 4), faceIdx('L', 2)],
  [faceIdx('U', 2), faceIdx('B', 2)],
  [faceIdx('D', 6), faceIdx('R', 8)],
  [faceIdx('D', 2), faceIdx('F', 8)],
  [faceIdx('D', 4), faceIdx('L', 8)],
  [faceIdx('D', 8), faceIdx('B', 8)],
  [faceIdx('F', 6), faceIdx('R', 4)],
  [faceIdx('F', 4), faceIdx('L', 6)],
  [faceIdx('B', 6), faceIdx('L', 4)],
  [faceIdx('B', 4), faceIdx('R', 6)],
];
export const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
export const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

export function fromFacelets(s: string): Cub | null {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCube();
  const seenC = new Set<number>();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex(
      (cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2,
    );
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set<number>();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j;
    c.eo[i] = o;
  }
  return c;
}

export function toFacelets(c: Cub): string {
  const out = new Array<string>(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}

export const moveName = (m: number): string => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ------------------------------------------------------------------ combinatorics
function cnk(n: number, k: number): number {
  if (n < k || k < 0) return 0;
  if (k > n / 2) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i !== n - k; i--, j++) { s *= i; s /= j; }
  return s;
}
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040];
// Positions p0<...<p(k-1) of k chosen items among n -> combinadic index.
export function combRank(pos: number[]): number {
  let a = 0;
  for (let i = 0; i < pos.length; i++) a += cnk(pos[i], i + 1);
  return a;
}
// Combinadic index -> sorted positions (standard unranking).
export function combUnrank(a: number, n: number, k: number): number[] {
  const pos = new Array<number>(k);
  let x = k - 1;
  for (let j = n - 1; j >= 0 && x >= 0; j--) {
    const c = cnk(j, x + 1);
    if (a - c >= 0) { pos[x] = j; a -= c; x--; }
  }
  return pos;
}
// Lehmer code of a permutation of 0..k-1 (in position order).
export function lehmerRank(arr: ArrayLike<number>): number {
  let b = 0;
  let used = 0;
  for (let i = 0; i < arr.length; i++) {
    // count unused values smaller than arr[i]
    let smaller = arr[i];
    for (let v = 0; v < arr[i]; v++) if (used & (1 << v)) smaller--;
    b = b * (arr.length - i) + smaller;
    used |= 1 << arr[i];
  }
  return b;
}
export function lehmerUnrank(b: number, k: number): number[] {
  const avail: number[] = [];
  for (let i = 0; i < k; i++) avail.push(i);
  const out = new Array<number>(k);
  for (let i = 0; i < k; i++) {
    const f = FACT[k - 1 - i];
    const q = (b / f) | 0;
    b %= f;
    out[i] = avail.splice(q, 1)[0];
  }
  return out;
}

// Permutation index of a subset of cubies: combination of their positions
// times the Lehmer code of their relative order. `perm` is cp (length 8) or
// ep (length 12); the subset is [start..end]. `fromEnd` counts positions
// from the far end (used for the FR..BR slice coordinate, so that 0 is the
// solved slice). Only the permutation part is indexed; orientations are
// separate coordinates.
export function permGet(perm: Int8Array, start: number, end: number, fromEnd: boolean): number {
  const k = end - start + 1;
  const n = perm.length;
  const pos: number[] = [];
  const order: number[] = [];
  if (fromEnd) {
    for (let j = n - 1; j >= 0; j--) {
      if (start <= perm[j] && perm[j] <= end) { pos.push(j); order.push(perm[j] - start); }
    }
    // pos is descending; combinadic from the end uses n-1-j ascending.
    let a = 0;
    for (let i = 0; i < pos.length; i++) a += cnk(n - 1 - pos[i], i + 1);
    order.reverse();
    return a * FACT[k] + lehmerRank(order);
  }
  for (let j = 0; j < n; j++) {
    if (start <= perm[j] && perm[j] <= end) { pos.push(j); order.push(perm[j] - start); }
  }
  return combRank(pos) * FACT[k] + lehmerRank(order);
}
export function permSet(perm: Int8Array, start: number, end: number, fromEnd: boolean, index: number): void {
  const k = end - start + 1;
  const n = perm.length;
  const b = index % FACT[k];
  const a = (index / FACT[k]) | 0;
  const order = lehmerUnrank(b, k);
  for (let i = 0; i < n; i++) perm[i] = -1;
  if (fromEnd) {
    // Positions from the end: unrank combinadic over (n-1-j).
    const rev: number[] = [];
    let aa = a, x = k - 1;
    for (let j = 0; j < n && x >= 0; j++) {
      const c = cnk(n - 1 - j, x + 1);
      if (aa - c >= 0) { rev.push(j); aa -= c; x--; }
    }
    // rev is ascending in j; order[] is the ascending-j sequence.
    for (let i = 0; i < k; i++) perm[rev[i]] = start + order[i];
  } else {
    const pos = combUnrank(a, n, k);
    for (let i = 0; i < k; i++) perm[pos[i]] = start + order[i];
  }
}

// Coordinates.
export function twistGet(co: Int8Array): number {
  let v = 0;
  for (let i = 0; i < 7; i++) v = 3 * v + co[i];
  return v;
}
export function twistSet(co: Int8Array, v: number): void {
  let parity = 0;
  for (let i = 6; i >= 0; i--) { co[i] = v % 3; parity += co[i]; v = (v / 3) | 0; }
  co[7] = (3 - (parity % 3)) % 3;
}
export function flipGet(eo: Int8Array): number {
  let v = 0;
  for (let i = 0; i < 11; i++) v = 2 * v + eo[i];
  return v;
}
export function flipSet(eo: Int8Array, v: number): void {
  let parity = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = v % 2; parity += eo[i]; v = (v / 2) | 0; }
  eo[11] = (2 - (parity % 2)) % 2;
}
// FR..BR (slice edges 8..11): position combinadic (from the end) * 24 +
// order Lehmer. Counting from the end makes 0 the solved slice.
export function frToBrGet(ep: Int8Array): number {
  return permGet(ep, 8, 11, true);
}
export function frToBrSet(ep: Int8Array, v: number): void {
  permSet(ep, 8, 11, true, v);
}
export function urfToDlfGet(cp: Int8Array): number {
  return permGet(cp, 0, 5, false);
}
export function urfToDlfSet(cp: Int8Array, v: number): void {
  permSet(cp, 0, 5, false, v);
}
// UR..DF (edges 0..5). Only meaningful inside G1, where its range is
// exactly [0, 20160).
export function urToDfGet(ep: Int8Array): number {
  return permGet(ep, 0, 5, false);
}
export function urToDfSet(ep: Int8Array, v: number): void {
  permSet(ep, 0, 5, false, v);
}
export function cornerParity(cp: Int8Array): number {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (cp[j] > cp[i]) s++;
  return s % 2;
}

// ------------------------------------------------------------------ tables
const N_TWIST = 2187;
const N_FLIP = 2048;
const N_FRTOBR = 11880;
const N_SLICE1 = 495;
const N_SLICE2 = 24;
const N_URFTODLF = 20160;
const N_URTODF = 20160;
const N_PARITY = 2;

// Phase 2 moves: U, U2, U', R2, F2, D, D2, D', L2, B2.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

// Allowed next moves after a move of face `last` (6 = none): never the same
// face twice running; opposite faces only in the order U D, R L, F B.
function nextMoves(last: number, phase2: boolean): number[] {
  const out: number[] = [];
  const cand = phase2 ? MOVES2 : [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
  for (const m of cand) {
    const f = (m / 3) | 0;
    if (last === 6 || (f !== last && f !== last - 3)) out.push(m);
  }
  return out;
}
const NEXT1: number[][] = [];
const NEXT2: number[][] = [];
for (let last = 0; last < 7; last++) {
  NEXT1.push(nextMoves(last, false));
  NEXT2.push(nextMoves(last, true));
}

export type Tables = {
  twist: Int32Array; flip: Int32Array; frToBr: Int32Array;
  urfToDlf: Int32Array; urToDf: Int32Array;
  sliceMove: Int32Array;
  sliceTwist: Uint8Array; sliceFlip: Uint8Array; twistFlip: Uint8Array;
  sliceUrf: Uint8Array; sliceUr: Uint8Array;
};

// Move table for one coordinate: table[i * 18 + m] = coordinate after move m.
// `set`/`get` work on a cubie cube; `corners` picks the corner or edge turn.
// The cube a set() builds need not be a physically valid cube (its parity may
// be off): the coordinate algebra is still consistent, which is all a move
// table needs.
function buildMoveTable(
  size: number,
  set: (c: Cub, v: number) => void,
  get: (c: Cub) => number,
  corners: boolean,
): Int32Array {
  const table = new Int32Array(size * 18).fill(-1);
  const cube = solvedCube();
  const apply = corners ? cornerMul : edgeMul;
  for (let i = 0; i < size; i++) {
    set(cube, i);
    for (let j = 0; j < 6; j++) {
      for (let k = 0; k < 3; k++) {
        apply(cube, j);
        table[i * 18 + j * 3 + k] = get(cube);
      }
      apply(cube, j);
    }
  }
  return table;
}

// BFS pruning tables. Each is a fully inline loop (the transition is computed
// in the loop body, not through a per-transition closure: the twist+flip
// table alone expands 4.5M states x 18 moves, and a closure call per
// transition doubles its build time). `table[next] = depth`, each state
// expanded once from a queue, starting at the solved state 0.
function bfsTable(size: number): { table: Uint8Array; queue: Int32Array } {
  const table = new Uint8Array(size).fill(255);
  table[0] = 0;
  return { table, queue: new Int32Array(size) };
}

export function buildTables(): Tables {
  const twist = buildMoveTable(N_TWIST, (c, v) => twistSet(c.co, v), (c) => twistGet(c.co), true);
  const flip = buildMoveTable(N_FLIP, (c, v) => flipSet(c.eo, v), (c) => flipGet(c.eo), false);
  const frToBr = buildMoveTable(N_FRTOBR, (c, v) => frToBrSet(c.ep, v), (c) => frToBrGet(c.ep), false);
  const urfToDlf = buildMoveTable(N_URFTODLF, (c, v) => urfToDlfSet(c.cp, v), (c) => urfToDlfGet(c.cp), true);
  const urToDf = buildMoveTable(N_URTODF, (c, v) => urToDfSet(c.ep, v), (c) => urToDfGet(c.ep), false);

  // Slice after a move, from the FRtoBR representative with permutation 0:
  // where the slice edges sit after a move depends only on where they sat.
  const sliceMove = new Int32Array(N_SLICE1 * 18);
  for (let s = 0; s < N_SLICE1; s++) {
    for (let m = 0; m < 18; m++) sliceMove[s * 18 + m] = (frToBr[s * 24 * 18 + m] / 24) | 0;
  }

  // Phase-1 PDBs, index twist * 495 + slice / flip * 495 + slice /
  // twist * 2048 + flip. The row bases are hoisted out of the inner loop.
  const sliceTwist = (() => {
    const { table, queue } = bfsTable(N_SLICE1 * N_TWIST);
    let head = 0, tail = 0;
    queue[tail++] = 0;
    while (head < tail) {
      const i = queue[head++];
      const d = table[i];
      const slice = i % N_SLICE1;
      const twB = ((i / N_SLICE1) | 0) * 18, slB = slice * 18;
      for (let m = 0; m < 18; m++) {
        const j = twist[twB + m] * N_SLICE1 + sliceMove[slB + m];
        if (table[j] === 255) { table[j] = d + 1; queue[tail++] = j; }
      }
    }
    return table;
  })();
  const sliceFlip = (() => {
    const { table, queue } = bfsTable(N_SLICE1 * N_FLIP);
    let head = 0, tail = 0;
    queue[tail++] = 0;
    while (head < tail) {
      const i = queue[head++];
      const d = table[i];
      const slice = i % N_SLICE1;
      const flB = ((i / N_SLICE1) | 0) * 18, slB = slice * 18;
      for (let m = 0; m < 18; m++) {
        const j = flip[flB + m] * N_SLICE1 + sliceMove[slB + m];
        if (table[j] === 255) { table[j] = d + 1; queue[tail++] = j; }
      }
    }
    return table;
  })();
  const twistFlip = (() => {
    const { table, queue } = bfsTable(N_TWIST * N_FLIP);
    let head = 0, tail = 0;
    queue[tail++] = 0;
    while (head < tail) {
      const i = queue[head++];
      const d = table[i];
      const twB = ((i / N_FLIP) | 0) * 18, flB = (i % N_FLIP) * 18;
      for (let m = 0; m < 18; m++) {
        const j = twist[twB + m] * N_FLIP + flip[flB + m];
        if (table[j] === 255) { table[j] = d + 1; queue[tail++] = j; }
      }
    }
    return table;
  })();
  // Phase-2 PDBs, index (coord * 24 + slicePerm) * 2 + parity. In G1 the
  // slice edges never leave the slice, so frToBr restricted to 0..23 is the
  // slice-order move table.
  const sliceUrf = (() => {
    const { table, queue } = bfsTable(N_SLICE2 * N_URFTODLF * N_PARITY);
    let head = 0, tail = 0;
    queue[tail++] = 0;
    while (head < tail) {
      const i = queue[head++];
      const d = table[i];
      const parity = i % 2;
      const slice = ((i / 2) | 0) % N_SLICE2;
      const cB = ((i / 2 / N_SLICE2) | 0) * 18, slB = slice * 18;
      for (let k = 0; k < 10; k++) {
        const m = MOVES2[k];
        const j = (urfToDlf[cB + m] * N_SLICE2 + (frToBr[slB + m] % 24)) * 2 + (parity ^ (m % 3 === 1 ? 0 : 1));
        if (table[j] === 255) { table[j] = d + 1; queue[tail++] = j; }
      }
    }
    return table;
  })();
  const sliceUr = (() => {
    const { table, queue } = bfsTable(N_SLICE2 * N_URTODF * N_PARITY);
    let head = 0, tail = 0;
    queue[tail++] = 0;
    while (head < tail) {
      const i = queue[head++];
      const d = table[i];
      const parity = i % 2;
      const slice = ((i / 2) | 0) % N_SLICE2;
      const cB = ((i / 2 / N_SLICE2) | 0) * 18, slB = slice * 18;
      for (let k = 0; k < 10; k++) {
        const m = MOVES2[k];
        const j = (urToDf[cB + m] * N_SLICE2 + (frToBr[slB + m] % 24)) * 2 + (parity ^ (m % 3 === 1 ? 0 : 1));
        if (table[j] === 255) { table[j] = d + 1; queue[tail++] = j; }
      }
    }
    return table;
  })();
  return { twist, flip, frToBr, urfToDlf, urToDf, sliceMove, sliceTwist, sliceFlip, twistFlip, sliceUrf, sliceUr };
}

// ------------------------------------------------------------------ orientations
// A whole-cube rotation is a map `map` from old faces to new faces (the face
// that ends up where the new face is). Two non-trivial ones, derived here
// from the facelet geometry, so that the three phase-1 axes are U/D, F/B
// and R/L:
//   A (about the R-L axis): U->F, F->D, D->B, B->U, R->R, L->L
//   B (about the F-B axis): U->L, L->D, D->R, R->U, F->F, B->B
// `map` is an array indexed by old face (U=0, R=1, F=2, D=3, L=4, B=5).
const ROT_MAPS = [
  [2, 1, 3, 5, 4, 0], // A
  [4, 0, 2, 1, 3, 5], // B
];

function invertMap(map: number[]): number[] {
  const inv = new Array<number>(6);
  for (let f = 0; f < 6; f++) inv[map[f]] = f;
  return inv;
}

// The facelet permutation of a rotation, derived from the cubie geometry:
// a facelet at corner position P on face f moves to the facelet at the
// position whose face set is map(P's faces), on face map(f). `perm[i]` is
// the old facelet index that ends up at new index i, so the rotated string
// is new[i] = sigma(old[perm[i]]).
function rotationPerm(map: number[]): Int32Array {
  const dest = new Int32Array(54).fill(-1);
  const sortedSet = (faces: string): string => faces.split('').sort().join('');
  const mappedSet = (faces: string): string => faces.split('').map((ch) => FACES[map[FACES.indexOf(ch)]]).sort().join('');
  const findCorner = (set: string): number => CORNER_COLOR.findIndex((cc) => sortedSet(cc) === set);
  const findEdge = (set: string): number => EDGE_COLOR.findIndex((ec) => sortedSet(ec) === set);
  for (let p = 0; p < 8; p++) {
    const p2 = findCorner(mappedSet(CORNER_COLOR[p]));
    for (let k = 0; k < 3; k++) {
      const f = FACES.indexOf(CORNER_COLOR[p][k]);
      const k2 = CORNER_COLOR[p2].indexOf(FACES[map[f]]);
      dest[CORNER_FACELET[p][k]] = CORNER_FACELET[p2][k2];
    }
  }
  for (let p = 0; p < 12; p++) {
    const p2 = findEdge(mappedSet(EDGE_COLOR[p]));
    for (let k = 0; k < 2; k++) {
      const f = FACES.indexOf(EDGE_COLOR[p][k]);
      const k2 = EDGE_COLOR[p2].indexOf(FACES[map[f]]);
      dest[EDGE_FACELET[p][k]] = EDGE_FACELET[p2][k2];
    }
  }
  for (let f = 0; f < 6; f++) dest[9 * f + 4] = 9 * map[f] + 4;
  const perm = new Int32Array(54);
  for (let j = 0; j < 54; j++) perm[dest[j]] = j;
  return perm;
}

export type Orientation = {
  // perm/sigma: rotated facelet string from the original one.
  perm: Int32Array; sigma: number[];
  // invFace: a move on face f of the rotated cube is a move on face
  // invFace[f] of the original cube (same power).
  invFace: number[];
};

export function buildOrientations(): Orientation[] {
  const out: Orientation[] = [{ perm: Int32Array.from({ length: 54 }, (_, i) => i), sigma: [0, 1, 2, 3, 4, 5], invFace: [0, 1, 2, 3, 4, 5] }];
  for (const map of ROT_MAPS) {
    out.push({ perm: rotationPerm(map), sigma: map, invFace: invertMap(map) });
  }
  return out;
}

export function orientFacelets(s: string, o: Orientation): string {
  const out = new Array<string>(54);
  for (let i = 0; i < 54; i++) out[i] = FACES[o.sigma[FACES.indexOf(s[o.perm[i]])]];
  return out.join('');
}

export function mapMovesBack(moves: number[], o: Orientation): number[] {
  return moves.map((m) => o.invFace[(m / 3) | 0] * 3 + (m % 3));
}

// ------------------------------------------------------------------ search
// Transposition table for phase 2: direct-mapped over 2^20 slots. Each slot
// stores the largest "moves left" of a fully explored failed visit of a
// state, plus a verification key (A, B) for that state, so a hash collision
// can never prune the wrong state. A state revisited with no more moves left
// than a completed earlier visit is pruned.
const TT_BITS = 20;
const TT_SIZE = 1 << TT_BITS;
const TT_MASK = TT_SIZE - 1;

export class Searcher {
  t: Tables;
  path = new Int8Array(64);
  best: number[] | null = null;
  bestLen = 23;
  spent = 0;
  spent1 = 0; // phase-1 nodes (instrumentation)
  spent2 = 0; // phase-2 nodes (instrumentation)
  p2calls = 0; // startPhase2 calls (instrumentation)
  budget = 0;
  stop = false;
  first = false;
  d2Max = CFG.d2MaxImprove;
  flip0 = 0; twist0 = 0; slice0 = 0;
  startCube: Cub = solvedCube();
  ttA: Int32Array = new Int32Array(TT_SIZE).fill(-1);
  ttB: Int32Array = new Int32Array(TT_SIZE).fill(-1);
  ttV: Int8Array = new Int8Array(TT_SIZE).fill(-1);
  // Phase-2 candidate scratch, one row per search depth (ordered branch).
  cM = new Int8Array(64 * 10);
  cH = new Int8Array(64 * 10);
  cUrt = new Int32Array(64 * 10);
  cUrf = new Int32Array(64 * 10);
  cFr = new Int32Array(64 * 10);
  cPa = new Int8Array(64 * 10);

  constructor(t: Tables) {
    this.t = t;
  }

  // Phase-1 heuristic: max of the three PDBs. The twist+flip lookup is
  // skipped when the slice tables already exceed the remaining depth.
  dist1(flip: number, twist: number, slice: number, togo: number): number {
    const a = this.t.sliceFlip[N_SLICE1 * flip + slice];
    const b = this.t.sliceTwist[N_SLICE1 * twist + slice];
    const m = a > b ? a : b;
    if (m > togo) return m;
    const c = this.t.twistFlip[N_FLIP * twist + flip];
    return c > m ? c : m;
  }
  // Phase-2 heuristic: max of the two classic PDBs (slice x corner-6-perm x
  // parity, slice x edge-6-perm x parity). (Full-perm PDBs were tried and
  // dropped: (CP, slice) is isomorphic to (URF, slice, parity), so they add
  // nothing — see README.)
  dist2(urToDf: number, urfToDlf: number, slicePerm: number, parity: number): number {
    const t = this.t;
    const a = t.sliceUr[(urToDf * N_SLICE2 + slicePerm) * 2 + parity];
    const b = t.sliceUrf[(urfToDlf * N_SLICE2 + slicePerm) * 2 + parity];
    return a > b ? a : b;
  }

  private ttSlot(urToDf: number, urfToDlf: number, slicePerm: number, parity: number, last: number): number {
    // (urToDf, urfToDlf, slicePerm, parity) determines the whole G1 state:
    // the 6-corner/6-edge coordinates plus parity fix the remaining two
    // cubies of each kind, and orientations are 0 in G1. `last` matters for
    // which moves are legal next, so it joins the key.
    let h = (urToDf * 20160 + urfToDlf) | 0;
    h = Math.imul(h ^ (slicePerm * 2654435761), 2246822519);
    h ^= (parity * 97) ^ (last * 131);
    h ^= h >>> 13;
    return h & TT_MASK;
  }

  // Phase 2: solve the G1 state within `togo` moves. `depth` is the absolute
  // depth in path[]. Returns the absolute depth at which the cube is solved,
  // or -1. The solved state is checked at EVERY node, so a solution shorter
  // than `togo` is found too — and a completed visit then proves there is no
  // solution within `togo` moves, which is what makes the transposition
  // table sound.
  private phase2(
    depth: number, togo: number,
    urToDf: number, urfToDlf: number, slicePerm: number, parity: number,
    last: number,
  ): number {
    if (++this.spent > this.budget) { this.stop = true; return -1; }
    this.spent2++;
    if (urToDf === 0 && urfToDlf === 0 && slicePerm === 0) return depth;
    if (togo === 0) return -1;
    const t = this.t;
    const h = this.dist2(urToDf, urfToDlf, slicePerm, parity);
    if (h > togo) return -1;
    const keyA = urToDf * 20160 + urfToDlf;
    const keyB = slicePerm * 16 + parity * 8 + last;
    const slot = this.ttSlot(urToDf, urfToDlf, slicePerm, parity, last);
    if (this.ttA[slot] === keyA && this.ttB[slot] === keyB && this.ttV[slot] >= togo) return -1;
    if (CFG.orderPhase2) {
      // Candidates ordered by heuristic (best first); ties keep the fixed
      // move order. Costs one extra heuristic lookup per candidate.
      const cand = NEXT2[last];
      const row = depth * 10;
      let n = 0;
      for (let k = 0; k < cand.length; k++) {
        const m = cand[k];
        const urt2 = t.urToDf[urToDf * 18 + m];
        const urf2 = t.urfToDlf[urfToDlf * 18 + m];
        const fr2 = t.frToBr[slicePerm * 18 + m];
        const pa2 = parity ^ (m % 3 === 1 ? 0 : 1);
        const hh = this.dist2(urt2, urf2, fr2, pa2);
        if (hh > togo - 1) continue;
        let j = n;
        while (j > 0 && this.cH[row + j - 1] > hh) {
          this.cM[row + j] = this.cM[row + j - 1]; this.cH[row + j] = this.cH[row + j - 1];
          this.cUrt[row + j] = this.cUrt[row + j - 1]; this.cUrf[row + j] = this.cUrf[row + j - 1];
          this.cFr[row + j] = this.cFr[row + j - 1]; this.cPa[row + j] = this.cPa[row + j - 1];
          j--;
        }
        this.cM[row + j] = m; this.cH[row + j] = hh;
        this.cUrt[row + j] = urt2; this.cUrf[row + j] = urf2;
        this.cFr[row + j] = fr2; this.cPa[row + j] = pa2;
        n++;
      }
      for (let k = 0; k < n; k++) {
        const m = this.cM[row + k];
        this.path[depth] = m;
        const found = this.phase2(
          depth + 1, togo - 1,
          this.cUrt[row + k], this.cUrf[row + k],
          this.cFr[row + k], this.cPa[row + k], (m / 3) | 0,
        );
        if (found >= 0) return found;
        if (this.stop) return -1;
      }
    } else {
      const cand = NEXT2[last];
      for (let k = 0; k < cand.length; k++) {
        const m = cand[k];
        this.path[depth] = m;
        const found = this.phase2(
          depth + 1, togo - 1,
          t.urToDf[urToDf * 18 + m],
          t.urfToDlf[urfToDlf * 18 + m],
          t.frToBr[slicePerm * 18 + m],
          parity ^ (m % 3 === 1 ? 0 : 1),
          (m / 3) | 0,
        );
        if (found >= 0) return found;
        if (this.stop) return -1;
      }
    }
    if (!this.stop) {
      if (this.ttA[slot] !== keyA || this.ttB[slot] !== keyB || togo > this.ttV[slot]) {
        this.ttA[slot] = keyA;
        this.ttB[slot] = keyB;
        this.ttV[slot] = togo;
      }
    }
    return -1;
  }

  // Enter phase 2 from a phase-1 solution of length d1: replay the path on
  // the start cube, read the G1 coordinates, and try increasing phase-2
  // depths while the total stays under bestLen.
  private startPhase2(d1: number): void {
    this.p2calls++;
    const cube: Cub = {
      cp: this.startCube.cp.slice(), co: this.startCube.co.slice(),
      ep: this.startCube.ep.slice(), eo: this.startCube.eo.slice(),
    };
    for (let i = 0; i < d1; i++) applyMoveInPlace(cube, this.path[i]);
    const urfToDlf = urfToDlfGet(cube.cp);
    const frToBr = frToBrGet(cube.ep);
    const urToDf = urToDfGet(cube.ep);
    const parity = cornerParity(cube.cp);
    const last = d1 === 0 ? 6 : (this.path[d1 - 1] / 3) | 0;
    const d2min = this.dist2(urToDf, urfToDlf, frToBr % 24, parity);
    const d2cap = Math.min(this.d2Max, this.bestLen - 1 - d1);
    for (let d2 = d2min; d2 <= d2cap; d2++) {
      const found = this.phase2(d1, d2, urToDf, urfToDlf, frToBr % 24, parity, last);
      if (found >= 0) {
        this.best = Array.from(this.path.subarray(0, found));
        this.bestLen = found;
        if (this.first) this.stop = true;
        return;
      }
      if (this.stop) return;
    }
  }

  // Phase 1: enumerate states at exactly `togo` more moves that land in G1.
  // No transposition table here (see the header note): the search is bounded
  // by an absolute depth, so cross-depth pruning is unsound.
  private phase1(depth: number, togo: number, flip: number, twist: number, slice: number, last: number): void {
    if (++this.spent > this.budget) { this.stop = true; return; }
    this.spent1++;
    if (togo === 0) {
      if (this.dist1(flip, twist, slice, 0) === 0 && (depth === 0 || !IN_MOVES2[this.path[depth - 1]])) {
        this.startPhase2(depth);
      }
      return;
    }
    if (this.dist1(flip, twist, slice, togo) > togo) return;
    const cand = NEXT1[last];
    const t = this.t;
    for (let k = 0; k < cand.length; k++) {
      const m = cand[k];
      this.path[depth] = m;
      this.phase1(
        depth + 1, togo - 1,
        t.flip[flip * 18 + m],
        t.twist[twist * 18 + m],
        t.sliceMove[slice * 18 + m],
        (m / 3) | 0,
      );
      if (this.stop) return;
    }
  }

  // Solve one cube in one orientation. `maxLen` caps the total length
  // accepted; `nodes` is this call's node budget. Returns the best move list
  // found (or null). `d1Order` lists the phase-1 depths to enumerate.
  solve(cube: Cub, maxLen: number, nodes: number, first: boolean, d2Max: number, d1Order: number[]): number[] | null {
    this.d2Max = d2Max;
    this.startCube = cube;
    this.flip0 = flipGet(cube.eo);
    this.twist0 = twistGet(cube.co);
    this.slice0 = (frToBrGet(cube.ep) / 24) | 0;
    this.best = null;
    this.bestLen = maxLen + 1;
    this.spent = 0;
    this.spent1 = 0;
    this.spent2 = 0;
    this.p2calls = 0;
    this.budget = nodes;
    this.stop = false;
    this.first = first;
    this.ttA.fill(-1);
    this.ttB.fill(-1);
    this.ttV.fill(-1);
    for (const d1 of d1Order) {
      if (this.stop) break;
      // Skip (do not break: the order is not ascending, so a later depth
      // may still fit) depths that cannot beat the best solution so far.
      if (d1 >= this.bestLen) continue;
      this.phase1(0, d1, this.flip0, this.twist0, this.slice0, 6);
    }
    return this.best;
  }

  // Plain two-phase fallback: ascending phase-1 depths, generous depth cap,
  // first solution wins. Used only when the main search answers nothing.
  fallback(cube: Cub, nodes: number): number[] | null {
    const ascending: number[] = [];
    for (let d = 0; d <= CFG.d1Max; d++) ascending.push(d);
    return this.solve(cube, 22, nodes, true, CFG.d2MaxFirst, ascending);
  }
}

// ------------------------------------------------------------------ driver
const tables = buildTables();
const orientations = buildOrientations();
const searcher = new Searcher(tables);

const INPUT = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

function solveCubeAllOrientations(facelets: string, cubeBudget: number): { moves: number[] | null; spent: number } {
  let best: number[] | null = null;
  let bestLen = 23;
  let spentTotal = 0;
  let extra = 0; // unspent nodes roll forward to the next orientation
  const nOr = CFG.orientations;
  const perOrient = Math.floor(cubeBudget / nOr);
  for (let o = 0; o < nOr; o++) {
    const ob = perOrient + extra;
    if (ob <= 0) break;
    const s = o === 0 ? facelets : orientFacelets(facelets, orientations[o]);
    const cube = fromFacelets(s);
    if (cube === null) throw new Error(`oriented cube names no cube (orientation ${o})`);
    let spent = 0;
    // Pass 1: a first solution, fast (fallback guarantee).
    let found = searcher.solve(cube, Math.min(bestLen - 1, 22), Math.min(CFG.firstNodes, ob), true, CFG.d2MaxFirst, CFG.d1Order);
    spent += searcher.spent;
    // If pass 1 found nothing, retry once with the whole orientation budget.
    if (found === null && spent < ob) {
      const ascending: number[] = [];
      for (let d = 0; d <= CFG.d1Max; d++) ascending.push(d);
      found = searcher.solve(cube, Math.min(bestLen - 1, 22), ob - spent, true, CFG.d2MaxFirst, ascending);
      spent += searcher.spent;
    }
    // Pass 2: ONE improvement call with the remaining orientation budget.
    // A single call keeps improving internally as bestLen shrinks; chunking
    // it would re-explore the same nodes from scratch each time.
    if (found !== null && found.length > 16 && spent < ob) {
      const improved = searcher.solve(cube, found.length - 1, ob - spent, false, CFG.d2MaxImprove, CFG.d1Order);
      spent += searcher.spent;
      if (improved !== null && improved.length < found.length) found = improved;
    }
    extra = ob - spent;
    spentTotal += spent;
    if (found !== null && found.length < bestLen) {
      best = o === 0 ? found : mapMovesBack(found, orientations[o]);
      bestLen = found.length;
    }
    // A 16-move solution is already at (or under) par for most cubes; the
    // remaining orientations can still beat it, so keep going.
    if (bestLen <= 14) break; // cannot do better than par's floor in practice
  }
  return { moves: best, spent: spentTotal };
}

function main(): void {
  const ids = readdirSync(INPUT).sort();
  const baseNodes = Math.floor(CFG.totalNodes / ids.length);
  let pool = 0; // unused nodes handed forward to later cubes
  const report: string[] = [];
  for (let ci = 0; ci < ids.length; ci++) {
    const id = ids[ci];
    const facelets = readFileSync(join(INPUT, id, 'cube.txt'), 'utf8').trim();
    const cube = fromFacelets(facelets);
    if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
    const remaining = ids.length - ci;
    // This cube may spend its base share plus an even split of the pool.
    let budget = baseNodes + Math.floor(pool / remaining);
    // Hard cap so one cube cannot eat the whole set.
    budget = Math.min(budget, baseNodes * 3);
    pool -= Math.min(pool, Math.max(0, budget - baseNodes));
    let { moves, spent } = solveCubeAllOrientations(facelets, budget);
    // Fallback: if the main search answered nothing, a plain two-phase run
    // with a generous budget (a 19-20 move answer beats no answer).
    if (moves === null) {
      const fb = searcher.fallback(cube, Math.min(50_000_000, baseNodes * 2));
      spent += searcher.spent;
      if (fb !== null) moves = fb;
    }
    // Unspent nodes roll into the pool for later cubes.
    if (spent < budget) pool += budget - spent;
    const list = moves ?? [];
    // Safety: verify locally before writing (never write an unsolved answer).
    const check: Cub = {
      cp: cube.cp.slice(), co: cube.co.slice(), ep: cube.ep.slice(), eo: cube.eo.slice(),
    };
    for (const m of list) applyMove(check, m);
    const ok = list.length > 0 && isSolved(check);
    const out = ok ? list.map(moveName).join(' ') : '';
    mkdirSync(join(OUTPUT, id), { recursive: true });
    writeFileSync(join(OUTPUT, id, 'solution.txt'), out + '\n');
    report.push(`${id}: ${ok ? list.length + ' moves' : 'UNSOLVED'} (${spent} nodes, p1=${searcher.spent1} p2=${searcher.spent2} p2calls=${searcher.p2calls})`);
  }
  if (process.env.MAKEFUN_DEBUG) {
    console.error(report.join('\n'));
  }
}

// Run the driver only when this file is the program being run (not when a
// test imports its pieces).
const isMain = process.argv[1] !== undefined && /(^|\/)main\.ts$/.test(process.argv[1]);
if (isMain) main();
