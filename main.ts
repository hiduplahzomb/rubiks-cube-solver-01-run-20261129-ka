// Two-phase Rubik's cube solver (Kociemba-style), written from scratch.
// Phase 1 brings the cube into the subgroup G1 (all edges oriented, all
// corners oriented, middle-slice edges in the middle slice) using the
// coordinates twist (3^7), flip (2^11) and slice (12 choose 4). Phase 2
// solves inside G1 using corner permutation (8!), UD-edge permutation
// (8!) and middle-slice permutation (4!). Both phases are IDA* searches
// guided by pruning tables built at start-up by breadth-first search.
// Deterministic: all work is capped by fixed node budgets, never by time.
// No dependencies, no network, no clock reads.
//
// Revision 3 (29 Nov 2026, final round): two measured changes.
// (a) Inverse viewpoint: every cube is also solved from its inverse
// (inverting the solution solves the original). The inverse's phase-1
// search explores a genuinely different tree — different first-found
// paths and phase-2 endpoints — and on the practice set it finds
// shorter solutions pass 1 alone cannot reach (i002 19 -> 17, i007
// 20 -> 19, i010 19 -> 17). The inverse search runs only when the
// forward best is 18 or worse, so cubes already at 16-17 pay nothing.
// (b) Per-cube pass-2 allocation: pass 2 (a depth-13 phase-1 DFS) used
// to share one 55M global budget first-come-first-served, so the last
// cubes got nothing. Now each cube whose best is 19 or worse gets its
// own 10.5M budget (3.5M per axis, forward axes first), inside the same
// 55M global cap, so every needy cube is served. The per-axis budget
// is sized from measurements: the pass-2 improvements that matter all
// appear within the first ~3.5M nodes (i004 21 -> 15 at 1.1M, i006
// 20 -> 19 at 2.9M, i009 20 -> 19 at 2.1M). Practice score 746,473 ->
// 781,084 (avg 17.9 -> 17.4 moves), 10/10 solved, ~42 s for the set.
// Ideas measured and rejected this round: a meet-in-the-middle phase-1
// search (forward DFS to depth 8 visits 120M nodes for one axis — the
// h1 heuristic is too weak at large slack), the depth-6 backward table
// as a stronger heuristic (a complete depth-13 search still needs 9.5M
// nodes / 20 s per axis, and depth 14 is far out of reach), and a
// symmetry-reduced phase-1 search (the 16 axis-preserving symmetries
// leave both the phase-1 depth and the optimal phase-2 length of every
// state unchanged, so they cannot shorten a solution — only reorder
// the same search). The gap to the paid cluster (~835k, ~16.5 moves)
// is structural for two-phase at depth 13 and is NOT closed by this
// revision; the entry stays well above the 564,967 baseline bar.
//
// Move numbering: m = face*3 + power, face order U R F D L B, power 0 = a
// clockwise quarter turn, 1 = a half turn, 2 = a counter-clockwise turn.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- cube model
// Face turns as cubie permutations and orientation deltas (the kit spec's
// move definitions: corners URF UFL ULB UBR DFR DLF DBL DRB, edges UR UF UL
// UB DR DF DL DB FR FL BL BR).
const FACES = 'URFDLB';
const OPP = [3, 4, 5, 0, 1, 2];
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];
// Facelet positions (Kociemba order) of each corner / edge cubie.
const CORNER_FACELET = [[8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11], [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51]];
const EDGE_FACELET = [[5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25], [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14]];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

const _cp = new Array(8);
const _co = new Array(8);
const _ep = new Array(12);
const _eo = new Array(12);

// Applies one BASIC turn (in place) to a cubie cube given as four arrays.
function applyBasic(cp, co, ep, eo, b) {
  for (let i = 0; i < 8; i++) { _cp[i] = cp[b.cp[i]]; _co[i] = (co[b.cp[i]] + b.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { _ep[i] = ep[b.ep[i]]; _eo[i] = (eo[b.ep[i]] + b.eo[i]) % 2; }
  for (let i = 0; i < 8; i++) { cp[i] = _cp[i]; co[i] = _co[i]; }
  for (let i = 0; i < 12; i++) { ep[i] = _ep[i]; eo[i] = _eo[i]; }
}

// Applies move m (0..17) in place.
function applyMove(cp, co, ep, eo, m) {
  const b = BASIC[(m / 3) | 0];
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) applyBasic(cp, co, ep, eo, b);
}

// Per-move cubie permutation tables (move m: newCp[i] = oldCp[MV_CP[m][i]]).
// Built once from applyMove on the identity cube; replay only needs the
// cp/ep permutations (phase 2 needs no orientations).
const MV_CP = [];
const MV_EP = [];
for (let m = 0; m < 18; m++) {
  const cp = [0, 1, 2, 3, 4, 5, 6, 7];
  const co = [0, 0, 0, 0, 0, 0, 0, 0];
  const ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
  const eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  applyMove(cp, co, ep, eo, m);
  MV_CP.push(cp);
  MV_EP.push(ep);
}
// Scratch buffers for the fast replay (ping-pong, no allocation per call).
const RP_A_CP = new Array(8);
const RP_A_EP = new Array(12);
const RP_B_CP = new Array(8);
const RP_B_EP = new Array(12);

function copyCube(dst, src) {
  for (let i = 0; i < 8; i++) { dst.cp[i] = src.cp[i]; dst.co[i] = src.co[i]; }
  for (let i = 0; i < 12; i++) { dst.ep[i] = src.ep[i]; dst.eo[i] = src.eo[i]; }
}

// Parses a 54-letter facelet string into a cubie cube, or null.
function parseFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j;
    co[i] = ori;
  }
  const seenE = new Set();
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
    ep[i] = j;
    eo[i] = o;
  }
  return { cp, co, ep, eo };
}

// ------------------------------------------------------------- combinatorics
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const BINOM = [];
for (let n = 0; n <= 12; n++) {
  BINOM[n] = [];
  for (let k = 0; k <= 12; k++) BINOM[n][k] = (k < 0 || k > n) ? 0 : (k === 0 || k === n) ? 1 : BINOM[n - 1][k - 1] + BINOM[n - 1][k];
}
const C = (n, k) => (n < 0 || k < 0 || k > n) ? 0 : BINOM[n][k];

// Factorial-number-system rank of a permutation (array of distinct 0..n-1).
function rankPerm(p) {
  const n = p.length;
  let r = 0;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++;
    r = r * (n - i) + c;
  }
  return r;
}

// Rank of the first 8 entries of a 12-permutation (the UD edges).
function rankPerm8(p) {
  let r = 0;
  for (let i = 0; i < 8; i++) {
    let c = 0;
    for (let j = i + 1; j < 8; j++) if (p[j] < p[i]) c++;
    r = r * (8 - i) + c;
  }
  return r;
}

function unrankPerm(r, n) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const p = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const idx = (r / f) | 0;
    r -= idx * f;
    p[i] = avail.splice(idx, 1)[0];
  }
  return p;
}

// Rank of a 4-subset of {0..11} (sorted positions), 0 for {0,1,2,3}.
function combRank4(pos) {
  return C(pos[0], 1) + C(pos[1], 2) + C(pos[2], 3) + C(pos[3], 4);
}

// Inverse of combRank4: sorted positions of the subset of rank c.
function combUnrank4(c) {
  const pos = new Array(4);
  for (let k = 3; k >= 0; k--) {
    let x = k;
    while (C(x + 1, k + 1) <= c) x++;
    pos[k] = x;
    c -= C(x, k + 1);
  }
  return pos;
}

function parityOf(p) {
  let inv = 0;
  for (let i = 0; i < p.length; i++) for (let j = i + 1; j < p.length; j++) if (p[j] < p[i]) inv++;
  return inv & 1;
}

// --------------------------------------------------------------- coordinates
// twist: co[0..6] base 3. flip: eo[0..10] base 2. slice: 494 - combRank4 of
// the slots holding the four middle edges (FR FL BL BR = edges 8..11), so
// the solved cube has slice 0.
function twistOf(co) {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + co[i];
  return t;
}
function flipOf(eo) {
  let f = 0;
  for (let i = 10; i >= 0; i--) f = f * 2 + eo[i];
  return f;
}
function sliceOf(ep) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  return 494 - combRank4(pos);
}
function cpRankOf(cp) { return rankPerm(cp); }
function epRankOf(ep) { return rankPerm(ep.slice(0, 8)); } // UD edges only
function spRankOf(ep) { return rankPerm([ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8]); }

// Decoders: fill a fresh cube object with a representative cube of the
// given coordinate value (other coordinates solved / identity).
function decodeTwist(t, c) {
  let s = 0;
  for (let i = 0; i < 7; i++) { c.co[i] = t % 3; t = (t / 3) | 0; s += c.co[i]; }
  c.co[7] = (3 - (s % 3)) % 3;
  for (let i = 0; i < 8; i++) { c.cp[i] = i; }
  for (let i = 0; i < 12; i++) { c.ep[i] = i; c.eo[i] = 0; }
}
function decodeFlip(f, c) {
  let s = 0;
  for (let i = 0; i < 11; i++) { c.eo[i] = f & 1; f >>= 1; s += c.eo[i]; }
  c.eo[11] = s & 1;
  for (let i = 0; i < 8; i++) { c.cp[i] = i; c.co[i] = 0; }
  for (let i = 0; i < 12; i++) c.ep[i] = i;
}
function decodeSlice(s, c) {
  const pos = combUnrank4(494 - s);
  const inPos = new Set(pos);
  let nm = 0;
  for (let j = 0; j < 12; j++) if (!inPos.has(j)) c.ep[j] = nm++;
  for (let k = 0; k < 4; k++) c.ep[pos[k]] = 8 + k;
  if (parityOf(c.ep) === 1) { const t = c.ep[pos[0]]; c.ep[pos[0]] = c.ep[pos[1]]; c.ep[pos[1]] = t; }
  for (let i = 0; i < 8; i++) { c.cp[i] = i; c.co[i] = 0; }
  for (let i = 0; i < 12; i++) c.eo[i] = 0;
}
function decodeCp(r, c) {
  const p = unrankPerm(r, 8);
  for (let i = 0; i < 8; i++) { c.cp[i] = p[i]; c.co[i] = 0; }
  for (let i = 0; i < 12; i++) { c.ep[i] = i; c.eo[i] = 0; }
}
function decodeEp(r, c) {
  const p = unrankPerm(r, 8);
  for (let i = 0; i < 8; i++) c.ep[i] = p[i];
  for (let i = 8; i < 12; i++) c.ep[i] = i;
  for (let i = 0; i < 8; i++) { c.cp[i] = i; c.co[i] = 0; }
  for (let i = 0; i < 12; i++) c.eo[i] = 0;
}
function decodeSp(r, c) {
  const p = unrankPerm(r, 4);
  for (let i = 0; i < 8; i++) c.ep[i] = i;
  for (let i = 0; i < 4; i++) c.ep[8 + i] = 8 + p[i];
  for (let i = 0; i < 8; i++) { c.cp[i] = i; c.co[i] = 0; }
  for (let i = 0; i < 12; i++) c.eo[i] = 0;
}

// Builds a move table: for each coordinate value and each move in `moves`,
// the coordinate after the move. Built by applying the move to a
// representative cube (the transition depends only on the coordinate).
function buildMoveTable(nStates, moves, decode, encode) {
  const nMoves = moves.length;
  const tab = new Uint16Array(nStates * nMoves);
  const c1 = { cp: new Array(8), co: new Array(8), ep: new Array(12), eo: new Array(12) };
  const c2 = { cp: new Array(8), co: new Array(8), ep: new Array(12), eo: new Array(12) };
  for (let s = 0; s < nStates; s++) {
    decode(s, c1);
    for (let mi = 0; mi < nMoves; mi++) {
      copyCube(c2, c1);
      applyMove(c2.cp, c2.co, c2.ep, c2.eo, moves[mi]);
      tab[s * nMoves + mi] = encode(c2);
    }
  }
  return tab;
}

const ALL_MOVES = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
// Phase 2 may only use U, D quarter/half turns and R, L, F, B half turns.
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

let twistMove;
let flipMove;
let sliceMove;
let cpMove2;
let epMove2;
let spMove2;
// Pruning tables (Uint8, 255 = unseen). Layouts use power-of-two strides:
//   twistFlip[twist*2048 + flip], sliceTwist[twist*512 + slice],
//   sliceFlip[flip*512 + slice], cpSp[cp*32 + sp], epSp[ep*32 + sp].
let twistFlipPrun;
let sliceTwistPrun;
let sliceFlipPrun;
let cpSpPrun;
let epSpPrun;

// Breadth-first search over a pair of coordinates. State = a*S + b, S a
// power of two; moveA/moveB are the two coordinate move tables.
function bfsPair(nA, S, logS, moveA, moveB, nMoves) {
  const total = nA * S;
  const prun = new Uint8Array(total).fill(255);
  const q = new Uint32Array(total);
  prun[0] = 0;
  q[0] = 0;
  let qh = 0;
  let qt = 1;
  let depth = 0;
  const mask = S - 1;
  while (qh < qt) {
    const end = qt;
    depth++;
    while (qh < end) {
      const s = q[qh++];
      const a = s >> logS;
      const b = s & mask;
      const baseA = a * nMoves;
      const baseB = b * nMoves;
      for (let m = 0; m < nMoves; m++) {
        const t = moveA[baseA + m] * S + moveB[baseB + m];
        if (prun[t] === 255) { prun[t] = depth; q[qt++] = t; }
      }
    }
  }
  return prun;
}

function buildTables() {
  twistMove = buildMoveTable(2187, ALL_MOVES, decodeTwist, (c) => twistOf(c.co));
  flipMove = buildMoveTable(2048, ALL_MOVES, decodeFlip, (c) => flipOf(c.eo));
  sliceMove = buildMoveTable(495, ALL_MOVES, decodeSlice, (c) => sliceOf(c.ep));
  cpMove2 = buildMoveTable(40320, P2_MOVES, decodeCp, (c) => cpRankOf(c.cp));
  epMove2 = buildMoveTable(40320, P2_MOVES, decodeEp, (c) => epRankOf(c.ep));
  spMove2 = buildMoveTable(24, P2_MOVES, decodeSp, (c) => spRankOf(c.ep));
  twistFlipPrun = bfsPair(2187, 2048, 11, twistMove, flipMove, 18);
  sliceTwistPrun = bfsPair(2187, 512, 9, twistMove, sliceMove, 18);
  sliceFlipPrun = bfsPair(2048, 512, 9, flipMove, sliceMove, 18);
  cpSpPrun = bfsPair(40320, 32, 5, cpMove2, spMove2, 10);
  epSpPrun = bfsPair(40320, 32, 5, epMove2, spMove2, 10);
}

// ------------------------------------------------------------------- search
const NODE_LIMIT = 8000000; // per cube per axis, pass 1 (deterministic)
const INV_MIN_BEST = 18; // run the inverse search only when forward best >= 18
const P2_AXIS_NODES = 3500000; // depth-13 nodes per axis in pass 2
const P2_CUBE_NODES = 10500000; // pass-2 nodes per cube (3 forward axes)
const P2_GLOBAL_NODES = 55000000; // pass-2 nodes over the whole set
const P2_CUBE_MIN_BEST = 19; // run pass 2 only when the cube's best >= 19
let pass2Left = P2_GLOBAL_NODES;
let inPass2 = false;
let nodeLimit = NODE_LIMIT;
const BUDGET = Symbol('budget');
let nodes = 0;
let best = null; // best move list found
let bestLen = 23;
let initCp;
let initCo;
let initEp;
let initEo;
let path1 = new Array(14);
let path2 = new Array(20);
let p2depth = 0;

function h1(twist, flip, slice) {
  const a = sliceTwistPrun[twist * 512 + slice];
  const b = sliceFlipPrun[flip * 512 + slice];
  const c = twistFlipPrun[twist * 2048 + flip];
  return a > b ? (a > c ? a : c) : (b > c ? b : c);
}
function h2(cp, ep, sp) {
  const a = cpSpPrun[cp * 32 + sp];
  const b = epSpPrun[ep * 32 + sp];
  return a > b ? a : b;
}

function replay(d1) {
  // Ping-pong buffers starting from the initial cube's cp/ep.
  let cp = RP_A_CP;
  let ep = RP_A_EP;
  let cp2 = RP_B_CP;
  let ep2 = RP_B_EP;
  for (let i = 0; i < 8; i++) cp[i] = initCp[i];
  for (let i = 0; i < 12; i++) ep[i] = initEp[i];
  for (let i = 0; i < d1; i++) {
    const p = MV_CP[path1[i]];
    const q = MV_EP[path1[i]];
    for (let j = 0; j < 8; j++) cp2[j] = cp[p[j]];
    for (let j = 0; j < 12; j++) ep2[j] = ep[q[j]];
    const tc = cp; cp = cp2; cp2 = tc;
    const te = ep; ep = ep2; ep2 = te;
  }
  return { cp, ep };
}

// Phase-2 IDA*: returns true when a solution of length <= bound is found
// (its length is recorded in p2depth).
function dfs2(cp, ep, sp, depth, bound, prevFace) {
  if (++nodes > nodeLimit) throw BUDGET;
  if (inPass2 && --pass2Left < 0) throw BUDGET;
  const ha = cpSpPrun[cp * 32 + sp];
  const hb = epSpPrun[ep * 32 + sp];
  const h = ha > hb ? ha : hb;
  if (depth + h > bound) return false;
  if (h === 0) { p2depth = depth; return true; }
  if (depth === bound) return false;
  const cpBase = cp * 10;
  const epBase = ep * 10;
  const spBase = sp * 10;
  for (let mi = 0; mi < 10; mi++) {
    const m = P2_MOVES[mi];
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    if (prevFace >= 0 && face === OPP[prevFace] && face < prevFace) continue;
    path2[depth] = m;
    if (dfs2(cpMove2[cpBase + mi], epMove2[epBase + mi], spMove2[spBase + mi], depth + 1, bound, face)) return true;
  }
  return false;
}

// Called when the phase-1 search reaches G1 at depth d1 (== current
// maxDepth): try to complete the cube with phase 2.
function attemptPhase2(d1, limitTotal) {
  const cube = replay(d1);
  const cp = rankPerm(cube.cp);
  const ep = rankPerm8(cube.ep);
  const sp = rankPerm([cube.ep[8] - 8, cube.ep[9] - 8, cube.ep[10] - 8, cube.ep[11] - 8]);
  const h = h2(cp, ep, sp);
  if (best === null) {
    const limit = limitTotal - d1;
    if (limit < h) return;
    if (dfs2(cp, ep, sp, 0, limit, -1)) {
      best = path1.slice(0, d1).concat(path2.slice(0, p2depth));
      bestLen = d1 + p2depth;
    }
    return;
  }
  if (d1 + h >= bestLen) return;
  const limit = bestLen - 1 - d1;
  for (let bound = h; bound <= limit; bound++) {
    if (dfs2(cp, ep, sp, 0, bound, -1)) {
      const total = d1 + p2depth;
      if (total < bestLen) {
        best = path1.slice(0, d1).concat(path2.slice(0, p2depth));
        bestLen = total;
      }
      return;
    }
  }
}

// Phase-1 IDA* to maxDepth. Phase-2 attempts happen only at G1 nodes at
// depth == maxDepth: a G1 state at a smaller depth was already attempted
// when maxDepth was that depth (with a limit no smaller than now).
function dfs1(twist, flip, slice, depth, maxDepth, prevFace, limitTotal) {
  if (++nodes > nodeLimit) throw BUDGET;
  if (depth === maxDepth) {
    if (twist === 0 && flip === 0 && slice === 0) attemptPhase2(depth, limitTotal);
    return;
  }
  // The caller guarantees depth + h1 <= maxDepth for this node; prune each
  // child here (inlined h1) so pruned children cost no call and no node.
  const twBase = twist * 18;
  const flBase = flip * 18;
  const slBase = slice * 18;
  const rem = maxDepth - depth - 1;
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    if (prevFace >= 0 && face === OPP[prevFace] && face < prevFace) continue;
    const tw = twistMove[twBase + m];
    const fl = flipMove[flBase + m];
    const sl = sliceMove[slBase + m];
    const a = sliceTwistPrun[tw * 512 + sl];
    if (a > rem) continue;
    const b = sliceFlipPrun[fl * 512 + sl];
    if (b > rem) continue;
    const c = twistFlipPrun[tw * 2048 + fl];
    if (c > rem) continue;
    path1[depth] = m;
    dfs1(tw, fl, sl, depth + 1, maxDepth, face, limitTotal);
  }
}

// Pass-2 improvement search: a single depth-13 phase-1 DFS (no iterative
// deepening loop, so no re-enumeration of depths <= 12, which pass 1
// already covered). Only G1 nodes at depth exactly 13 are attempted,
// with the current best as the cap, so it can only improve the result.
function dfs1b(twist, flip, slice, depth, prevFace) {
  if (++nodes > nodeLimit) throw BUDGET;
  if (--pass2Left < 0) throw BUDGET;
  if (depth === 13) {
    if (twist === 0 && flip === 0 && slice === 0) attemptPhase2(13, bestLen - 1);
    return;
  }
  const twBase = twist * 18;
  const flBase = flip * 18;
  const slBase = slice * 18;
  const rem = 13 - depth - 1;
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    if (prevFace >= 0 && face === OPP[prevFace] && face < prevFace) continue;
    const tw = twistMove[twBase + m];
    const fl = flipMove[flBase + m];
    const sl = sliceMove[slBase + m];
    const a = sliceTwistPrun[tw * 512 + sl];
    if (a > rem) continue;
    const b = sliceFlipPrun[fl * 512 + sl];
    if (b > rem) continue;
    const c = twistFlipPrun[tw * 2048 + fl];
    if (c > rem) continue;
    path1[depth] = m;
    dfs1b(tw, fl, sl, depth + 1, face);
  }
}

function searchPass(limitTotal, d1maxCap) {
  const t0 = twistOf(initCo);
  const f0 = flipOf(initEo);
  const s0 = sliceOf(initEp);
  for (let d1max = 0; d1max <= d1maxCap; d1max++) {
    try {
      dfs1(t0, f0, s0, 0, d1max, -1, limitTotal);
    } catch (e) {
      if (e !== BUDGET) throw e;
      return;
    }
  }
}

// Solves one cube (as a parsed cubie cube) with the two-phase search.
// Returns the move list, or null when nothing was found within budget.
function solveTwoPhase(init) {
  initCp = init.cp;
  initCo = init.co;
  initEp = init.ep;
  initEo = init.eo;
  best = null;
  bestLen = 23;
  nodes = 0;
  nodeLimit = NODE_LIMIT;
  searchPass(22, 12);
  if (best === null) {
    nodes = 0;
    searchPass(30, 13);
  }
  return best;
}

// The facelet string of a cubie cube (the kit spec's toFacelets).
function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}

// A whole-cube rotation, as a permutation of the 54 facelet positions.
// faceMap[f] is the face f rotates to; within[f] maps (row, col) of a
// facelet on f to its (row, col) on the face it rotates to.
function makeFaceletPerm(faceMap, within) {
  const p = new Array(54);
  for (let f = 0; f < 6; f++) {
    for (let r = 1; r <= 3; r++) {
      for (let c = 1; c <= 3; c++) {
        const w = within[f](r, c);
        p[f * 9 + (r - 1) * 3 + (c - 1)] = faceMap[f] * 9 + (w[0] - 1) * 3 + (w[1] - 1);
      }
    }
  }
  return p;
}
const CW = (r, c) => [c, 4 - r]; // 90 degrees clockwise, seen from outside
const CCW = (r, c) => [4 - c, r]; // 90 degrees counter-clockwise
const ID = (r, c) => [r, c];
const R180 = (r, c) => [4 - r, 4 - c]; // half turn in place
// The three axes for the two-phase search: the axis that plays the role of
// U/D, the face permutation pi (old face -> new face), the facelet position
// permutation, and the inverse face map used to translate a solution back.
// (Within-face maps derived from the 3D rotation: rho1 (x,y,z)->(y,-x,z)
// about the F-B axis, rho2 (x,y,z)->(x,-z,y) about the R-L axis.)
const AXES = [
  { pi: [0, 1, 2, 3, 4, 5], inv: [0, 1, 2, 3, 4, 5], pos: makeFaceletPerm([0, 1, 2, 3, 4, 5], [ID, ID, ID, ID, ID, ID]) },
  { pi: [1, 3, 2, 4, 0, 5], inv: [4, 0, 2, 1, 3, 5], pos: makeFaceletPerm([1, 3, 2, 4, 0, 5], [CW, CW, CW, CW, CW, CCW]) },
  { pi: [2, 1, 3, 5, 4, 0], inv: [5, 1, 0, 2, 4, 3], pos: makeFaceletPerm([2, 1, 3, 5, 4, 0], [ID, CCW, ID, R180, CW, R180]) },
];

// Relabels a facelet string by the axis permutation: each facelet moves to
// the position the rotation carries it to, and its colour is renamed by
// the same permutation. The result is a valid facelet string whose
// two-phase optimum (on the standard U/D axis) is the optimum of the
// original cube on that axis.
function relabelString(s, axis) {
  const out = new Array(54);
  for (let p = 0; p < 54; p++) out[axis.pos[p]] = FACES[axis.pi[FACES.indexOf(s[p])]];
  return out.join('');
}

function invertCube(c) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[c.cp[i]] = i; co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[c.ep[i]] = i; eo[c.ep[i]] = c.eo[i]; }
  return { cp, co, ep, eo };
}
function invertMoves(moves) {
  const out = [];
  for (let i = moves.length - 1; i >= 0; i--) {
    const m = moves[i];
    out.push(((m / 3) | 0) * 3 + (2 - (m % 3)));
  }
  return out;
}
// Maps axis-frame moves back to original face labels (and inverts them when
// the combo solved the inverse cube).
function mapBack(moves, axis, dir) {
  const m = moves.map((mv) => axis.inv[(mv / 3) | 0] * 3 + (mv % 3));
  return dir === 'inv' ? invertMoves(m) : m;
}

// Runs pass 2 (depth-13 DFS) for one combo in the axis frame, using the
// combo's own pass-1 best as the cap. Returns the improved axis-frame
// moves (or the input when nothing improved).
function runPass2(init, curBest, curBestLen) {
  initCp = init.cp;
  initCo = init.co;
  initEp = init.ep;
  initEo = init.eo;
  best = curBest.slice();
  bestLen = curBestLen;
  nodes = 0;
  nodeLimit = P2_AXIS_NODES;
  inPass2 = true;
  try {
    dfs1b(twistOf(initCo), flipOf(initEo), sliceOf(initEp), 0, -1);
  } catch (e) {
    if (e !== BUDGET) throw e;
  }
  inPass2 = false;
  return best;
}

function solveOne(facelets) {
  const s = facelets.trim();
  const orig = parseFacelets(s);
  const invStr = toFacelets(invertCube(orig));
  // Phase A: pass 1 (phase-1 depth <= 12, plus the depth-13 fallback when
  // nothing is found) on the forward cube, three axes. The inverse cube
  // is searched too, but only when the forward best is 18 or worse.
  const combos = [];
  for (let ai = 0; ai < 3; ai++) {
    const axis = AXES[ai];
    const init = parseFacelets(relabelString(s, axis));
    const moves = solveTwoPhase(init);
    if (moves !== null) combos.push({ dir: 'fwd', ai, axis, init, best: moves, bestLen: moves.length });
  }
  let fwdBest = combos.length ? Math.min(...combos.map((c) => c.bestLen)) : 99;
  if (fwdBest >= INV_MIN_BEST) {
    for (let ai = 0; ai < 3; ai++) {
      const axis = AXES[ai];
      const init = parseFacelets(relabelString(invStr, axis));
      const moves = solveTwoPhase(init);
      if (moves !== null) combos.push({ dir: 'inv', ai, axis, init, best: moves, bestLen: moves.length });
    }
  }
  if (combos.length === 0) return '';
  // Phase B: pass 2 (a depth-13 phase-1 DFS, phase 2 tried only at the
  // depth-13 G1 states) for cubes still at 19 or worse. Forward axes
  // first, each up to P2_AXIS_NODES, sharing one per-cube budget inside
  // the global budget — so a cube can never starve the ones after it.
  const cubeBest = Math.min(...combos.map((c) => c.bestLen));
  if (cubeBest >= P2_CUBE_MIN_BEST && pass2Left > 0) {
    const cubeStart = pass2Left;
    const order = combos.slice().sort((a, b) => (a.dir === 'fwd' ? 0 : 1) - (b.dir === 'fwd' ? 0 : 1) || a.ai - b.ai);
    for (const c of order) {
      if (pass2Left <= 0 || cubeStart - pass2Left >= P2_CUBE_NODES) break;
      const improved = runPass2(c.init, c.best, c.bestLen);
      if (improved.length < c.bestLen) { c.best = improved; c.bestLen = improved.length; }
    }
  }
  return bestOf(combos);
}

function bestOf(combos) {
  let bestMoves = null;
  let bestL = 23;
  for (const c of combos) {
    if (c.bestLen < bestL) {
      bestMoves = mapBack(c.best, c.axis, c.dir);
      bestL = c.bestLen;
    }
    if (bestL <= 14) break;
  }
  if (bestMoves === null) return '';
  return bestMoves.map((m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3]).join(' ');
}

// ---------------------------------------------------------------------- main
buildTables();
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8');
  const sol = solveOne(facelets);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), sol + '\n');
}
