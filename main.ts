// Two-phase cube solver: coordinates and pruning tables are generated from the cubie model at startup.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';
const FACE_INDEX = { U: 0, R: 1, F: 2, D: 3, L: 4, B: 5 };
const f = (face, n) => 9 * FACE_INDEX[face] + n - 1;

// Facelet triples/pairs in Kociemba order. The first entry of a corner triple is its U/D facelet;
// the first entry of an edge pair is the facelet used for edge orientation.
const CORNER_FACELETS = [
  [f('U', 9), f('R', 1), f('F', 3)], [f('U', 7), f('F', 1), f('L', 3)],
  [f('U', 1), f('L', 1), f('B', 3)], [f('U', 3), f('B', 1), f('R', 3)],
  [f('D', 3), f('F', 9), f('R', 7)], [f('D', 1), f('L', 9), f('F', 7)],
  [f('D', 7), f('B', 9), f('L', 7)], [f('D', 9), f('R', 9), f('B', 7)],
];
const EDGE_FACELETS = [
  [f('U', 6), f('R', 2)], [f('U', 8), f('F', 2)], [f('U', 4), f('L', 2)], [f('U', 2), f('B', 2)],
  [f('D', 6), f('R', 8)], [f('D', 2), f('F', 8)], [f('D', 4), f('L', 8)], [f('D', 8), f('B', 8)],
  [f('F', 6), f('R', 4)], [f('F', 4), f('L', 6)], [f('B', 6), f('L', 4)], [f('B', 4), f('R', 6)],
];
const CORNER_COLORS = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLORS = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// Cubie positions in (x = R, y = U, z = F) coordinates, in the same corner/edge order as above.
const CORNER_POS = [[1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1], [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1]];
const EDGE_POS = [[1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1], [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1], [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1]];
const XP = 0, XN = 1, YP = 2, YN = 3, ZP = 4, ZN = 5;
const AXIS_VEC = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];
const CORNER_AXES = [
  [YP, XP, ZP], [YP, ZP, XN], [YP, XN, ZN], [YP, ZN, XP],
  [YN, ZP, XP], [YN, XN, ZP], [YN, ZN, XN], [YN, XP, ZN],
];
const EDGE_AXES = [
  [YP, XP], [YP, ZP], [YP, XN], [YP, ZN], [YN, XP], [YN, ZP],
  [YN, XN], [YN, ZN], [ZP, XP], [ZP, XN], [ZN, XN], [ZN, XP],
];
// Clockwise quarter turns, seen from outside the named face, as coordinate rotations.
const FACE_DEFS = [
  { axis: 1, layer: 1, rot: (p) => [-p[2], p[1], p[0]] },   // U
  { axis: 0, layer: 1, rot: (p) => [p[0], p[2], -p[1]] },   // R
  { axis: 2, layer: 1, rot: (p) => [p[1], -p[0], p[2]] },   // F
  { axis: 1, layer: -1, rot: (p) => [p[2], p[1], -p[0]] },  // D
  { axis: 0, layer: -1, rot: (p) => [p[0], -p[2], p[1]] },  // L
  { axis: 2, layer: -1, rot: (p) => [-p[1], p[0], p[2]] },  // B
];
const posKey = (p) => p.join(',');
const cornerIndexByPos = new Map(CORNER_POS.map((p, i) => [posKey(p), i]));
const edgeIndexByPos = new Map(EDGE_POS.map((p, i) => [posKey(p), i]));
const axisIdByVec = new Map(AXIS_VEC.map((p, i) => [posKey(p), i]));

function identityTransform() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function compose(a, b) { // apply a, then b
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let to = 0; to < 8; to++) { const mid = b.cp[to]; cp[to] = a.cp[mid]; co[to] = (a.co[mid] + b.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { const mid = b.ep[to]; ep[to] = a.ep[mid]; eo[to] = (a.eo[mid] + b.eo[to]) % 2; }
  return { cp, co, ep, eo };
}
function basicTransform(face) {
  const def = FACE_DEFS[face];
  const t = identityTransform();
  for (let from = 0; from < 8; from++) {
    const pos = CORNER_POS[from];
    if (pos[def.axis] !== def.layer) continue;
    const to = cornerIndexByPos.get(posKey(def.rot(pos)));
    t.cp[to] = from;
    const rotatedAxis = axisIdByVec.get(posKey(def.rot(AXIS_VEC[CORNER_AXES[from][0]])));
    t.co[to] = CORNER_AXES[to].indexOf(rotatedAxis);
  }
  for (let from = 0; from < 12; from++) {
    const pos = EDGE_POS[from];
    if (pos[def.axis] !== def.layer) continue;
    const to = edgeIndexByPos.get(posKey(def.rot(pos)));
    t.ep[to] = from;
    const rotatedAxis = axisIdByVec.get(posKey(def.rot(AXIS_VEC[EDGE_AXES[from][0]])));
    t.eo[to] = rotatedAxis === EDGE_AXES[to][0] ? 0 : 1;
  }
  return t;
}
const MOVES = [];
const MOVE_NAMES = [];
for (let face = 0; face < 6; face++) {
  const b = basicTransform(face);
  const b2 = compose(b, b);
  MOVES.push(b, b2, compose(b2, b));
  MOVE_NAMES.push(FACES[face], FACES[face] + '2', FACES[face] + "'");
}
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // U,U2,U',D,D2,D',R2,L2,F2,B2
const FACE_AXIS = [0, 1, 2, 0, 1, 2];
const moveFace = (m) => (m / 3) | 0;

function applyMove(state, move) {
  const t = MOVES[move];
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let to = 0; to < 8; to++) { const from = t.cp[to]; cp[to] = state.cp[from]; co[to] = (state.co[from] + t.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { const from = t.ep[to]; ep[to] = state.ep[from]; eo[to] = (state.eo[from] + t.eo[to]) % 2; }
  return { cp, co, ep, eo };
}
function parseCube(text) {
  const s = text.trim();
  if (!/^[URFDLB]{54}$/.test(s)) return null;
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FACELETS[i];
    let ori = 0;
    while (ori < 3 && s[fl[ori]] !== 'U' && s[fl[ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const colors = s[fl[ori]] + s[fl[(ori + 1) % 3]] + s[fl[(ori + 2) % 3]];
    const j = CORNER_COLORS.indexOf(colors);
    if (j < 0) return null;
    cp[i] = j; co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FACELETS[i];
    let j = EDGE_COLORS.indexOf(s[fl[0]] + s[fl[1]]);
    let o = 0;
    if (j < 0) { j = EDGE_COLORS.indexOf(s[fl[1]] + s[fl[0]]); o = 1; }
    if (j < 0) return null;
    ep[i] = j; eo[i] = o;
  }
  return { cp, co, ep, eo };
}
function isSolvedState(st) {
  for (let i = 0; i < 8; i++) if (st.cp[i] !== i || st.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (st.ep[i] !== i || st.eo[i] !== 0) return false;
  return true;
}

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const C = Array.from({ length: 13 }, () => new Array(13).fill(0));
for (let n = 0; n < 13; n++) { C[n][0] = 1; C[n][n] = 1; for (let k = 1; k < n; k++) C[n][k] = C[n - 1][k - 1] + C[n - 1][k]; }
function permRank(p) {
  let rank = 0;
  for (let i = 0; i < p.length; i++) {
    let smaller = 0;
    for (let j = i + 1; j < p.length; j++) if (p[j] < p[i]) smaller++;
    rank += smaller * FACT[p.length - 1 - i];
  }
  return rank;
}
function permUnrank(rank, n) {
  const elems = Array.from({ length: n }, (_, i) => i);
  const p = [];
  for (let i = n - 1; i >= 0; i--) {
    const idx = Math.floor(rank / FACT[i]);
    rank -= idx * FACT[i];
    p.push(elems.splice(idx, 1)[0]);
  }
  return p;
}
function twistEncode(co) { let x = 0; for (let i = 0; i < 7; i++) x = x * 3 + co[i]; return x; }
function twistDecode(x) {
  const co = new Array(8); let sum = 0;
  for (let i = 6; i >= 0; i--) { co[i] = x % 3; sum += co[i]; x = (x / 3) | 0; }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}
function flipEncode(eo) { let x = 0; for (let i = 0; i < 11; i++) x = (x << 1) | eo[i]; return x; }
function flipDecode(x) {
  const eo = new Array(12); let sum = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = x & 1; sum += eo[i]; x >>= 1; }
  eo[11] = sum & 1;
  return eo;
}
function sliceEncode(ep) { // positions of the eight U/D edges as an 8-combination; solved = 0
  let rank = 0, idx = 0;
  for (let i = 0; i < 12; i++) if (ep[i] < 8) { rank += C[i][idx + 1]; idx++; }
  return rank;
}
function sliceDecode(rank) {
  const pos = new Array(8); let r = rank;
  for (let i = 7; i >= 0; i--) {
    let p = i;
    while (p < 11 && C[p + 1][i + 1] <= r) p++;
    pos[i] = p; r -= C[p][i + 1];
  }
  const ep = new Array(12); const isUD = new Array(12).fill(false);
  pos.forEach((p, i) => { ep[p] = i; isUD[p] = true; });
  let s = 8;
  for (let i = 0; i < 12; i++) if (!isUD[i]) ep[i] = s++;
  return ep;
}

// Move tables.
const twistMove = new Int16Array(2187 * 18);
for (let x = 0; x < 2187; x++) {
  const co = twistDecode(x);
  for (let m = 0; m < 18; m++) {
    const t = MOVES[m]; const nco = new Array(8);
    for (let to = 0; to < 8; to++) nco[to] = (co[t.cp[to]] + t.co[to]) % 3;
    twistMove[x * 18 + m] = twistEncode(nco);
  }
}
const flipMove = new Int16Array(2048 * 18);
for (let x = 0; x < 2048; x++) {
  const eo = flipDecode(x);
  for (let m = 0; m < 18; m++) {
    const t = MOVES[m]; const neo = new Array(12);
    for (let to = 0; to < 12; to++) neo[to] = eo[t.ep[to]] ^ t.eo[to];
    flipMove[x * 18 + m] = flipEncode(neo);
  }
}
const sliceMove = new Int16Array(495 * 18);
for (let x = 0; x < 495; x++) {
  const ep = sliceDecode(x);
  for (let m = 0; m < 18; m++) {
    const t = MOVES[m]; const nep = new Array(12);
    for (let to = 0; to < 12; to++) nep[to] = ep[t.ep[to]];
    sliceMove[x * 18 + m] = sliceEncode(nep);
  }
}
const cornerMoveP2 = new Int32Array(40320 * 10);
for (let x = 0; x < 40320; x++) {
  const cp = permUnrank(x, 8);
  for (let pm = 0; pm < 10; pm++) {
    const t = MOVES[P2_MOVES[pm]]; const ncp = new Array(8);
    for (let to = 0; to < 8; to++) ncp[to] = cp[t.cp[to]];
    cornerMoveP2[x * 10 + pm] = permRank(ncp);
  }
}
const edgeMoveP2 = new Int32Array(40320 * 10);
for (let x = 0; x < 40320; x++) {
  const ep = permUnrank(x, 8).concat([8, 9, 10, 11]);
  for (let pm = 0; pm < 10; pm++) {
    const t = MOVES[P2_MOVES[pm]]; const nep = new Array(12);
    for (let to = 0; to < 12; to++) nep[to] = ep[t.ep[to]];
    edgeMoveP2[x * 10 + pm] = permRank(nep.slice(0, 8));
  }
}
const slicePermMove = new Int16Array(24 * 10);
for (let x = 0; x < 24; x++) {
  const perm = permUnrank(x, 4);
  const ep = [0, 1, 2, 3, 4, 5, 6, 7, 8 + perm[0], 8 + perm[1], 8 + perm[2], 8 + perm[3]];
  for (let pm = 0; pm < 10; pm++) {
    const t = MOVES[P2_MOVES[pm]]; const nep = new Array(12);
    for (let to = 0; to < 12; to++) nep[to] = ep[t.ep[to]];
    slicePermMove[x * 10 + pm] = permRank(nep.slice(8).map((v) => v - 8));
  }
}
const cornerMove18 = new Int32Array(40320 * 18);
for (let x = 0; x < 40320; x++) {
  const cp = permUnrank(x, 8);
  for (let m = 0; m < 18; m++) {
    const t = MOVES[m]; const ncp = new Array(8);
    for (let to = 0; to < 8; to++) ncp[to] = cp[t.cp[to]];
    cornerMove18[x * 18 + m] = permRank(ncp);
  }
}
// Projection tables for two 6-edge subsets: positions + permutation of the subset edges.
function buildEdgeSubTables(sub) {
  const subIdx = new Int16Array(12).fill(-1);
  sub.forEach((e, i) => { subIdx[e] = i; });
  const others = [];
  for (let e = 0; e < 12; e++) if (subIdx[e] < 0) others.push(e);
  const comboByMask = new Int32Array(4096).fill(-1);
  const posByCombo = [];
  for (let mask = 0; mask < 4096; mask++) {
    let bits = 0;
    for (let i = 0; i < 12; i++) if ((mask >> i) & 1) bits++;
    if (bits !== 6) continue;
    let rank = 0, idx = 0;
    const pos = [];
    for (let i = 0; i < 12; i++) if ((mask >> i) & 1) { rank += C[i][idx + 1]; idx++; pos.push(i); }
    comboByMask[mask] = rank;
    posByCombo[rank] = pos;
  }
  const permByRank = [];
  for (let r = 0; r < 720; r++) permByRank[r] = permUnrank(r, 6);
  const seq = [0, 0, 0, 0, 0, 0];
  function encode(ep) {
    let mask = 0;
    let k = 0;
    for (let i = 0; i < 12; i++) { const s = subIdx[ep[i]]; if (s >= 0) { mask |= 1 << i; seq[k++] = s; } }
    let pr = 0;
    for (let i = 0; i < 6; i++) { let smaller = 0; for (let j = i + 1; j < 6; j++) if (seq[j] < seq[i]) smaller++; pr += smaller * FACT[5 - i]; }
    return comboByMask[mask] * 720 + pr;
  }
  const size = 924 * 720;
  const move = new Int32Array(size * 18);
  const ep = new Array(12);
  const nep = new Array(12);
  const isPos = new Int8Array(12);
  for (let coord = 0; coord < size; coord++) {
    const pos = posByCombo[(coord / 720) | 0];
    const perm = permByRank[coord % 720];
    for (let k = 0; k < 6; k++) { ep[pos[k]] = sub[perm[k]]; isPos[pos[k]] = 1; }
    let o = 0;
    for (let i = 0; i < 12; i++) if (!isPos[i]) ep[i] = others[o++];
    for (let k = 0; k < 6; k++) isPos[pos[k]] = 0;
    for (let m = 0; m < 18; m++) {
      const t = MOVES[m];
      for (let to = 0; to < 12; to++) nep[to] = ep[t.ep[to]];
      move[coord * 18 + m] = encode(nep);
    }
  }
  return { move, encode };
}
const edgeSubA = buildEdgeSubTables([0, 1, 2, 3, 4, 5]);
const edgeSubB = buildEdgeSubTables([6, 7, 8, 9, 10, 11]);
const edgeMoveA = edgeSubA.move;
const edgeMoveB = edgeSubB.move;

// Pruning tables by breadth-first search from the solved coordinates.
function bfsPrune(size, expand) {
  const table = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  let head = 0, tail = 0;
  table[0] = 0; queue[tail++] = 0;
  while (head < tail) {
    const node = queue[head++];
    const d = table[node] + 1;
    expand(node, (next) => { if (table[next] === 255) { table[next] = d; queue[tail++] = next; } });
  }
  return table;
}
function bfsPruneFrom(size, source, expand) {
  const table = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  let head = 0, tail = 0;
  table[source] = 0; queue[tail++] = source;
  while (head < tail) {
    const node = queue[head++];
    const d = table[node] + 1;
    expand(node, (next) => { if (table[next] === 255) { table[next] = d; queue[tail++] = next; } });
  }
  return table;
}
const twistSlicePrune = bfsPrune(2187 * 495, (node, emit) => {
  const twist = (node / 495) | 0, slice = node - twist * 495;
  for (let m = 0; m < 18; m++) emit(twistMove[twist * 18 + m] * 495 + sliceMove[slice * 18 + m]);
});
const flipSlicePrune = bfsPrune(2048 * 495, (node, emit) => {
  const flip = (node / 495) | 0, slice = node - flip * 495;
  for (let m = 0; m < 18; m++) emit(flipMove[flip * 18 + m] * 495 + sliceMove[slice * 18 + m]);
});
const twistFlipPrune = bfsPrune(2187 * 2048, (node, emit) => {
  const twist = (node / 2048) | 0, flip = node - twist * 2048;
  for (let m = 0; m < 18; m++) emit(twistMove[twist * 18 + m] * 2048 + flipMove[flip * 18 + m]);
});
const cornerSlicePrune = bfsPrune(40320 * 24, (node, emit) => {
  const corner = (node / 24) | 0, sp = node - corner * 24;
  for (let pm = 0; pm < 10; pm++) emit(cornerMoveP2[corner * 10 + pm] * 24 + slicePermMove[sp * 10 + pm]);
});
const edgeSlicePrune = bfsPrune(40320 * 24, (node, emit) => {
  const edge = (node / 24) | 0, sp = node - edge * 24;
  for (let pm = 0; pm < 10; pm++) emit(edgeMoveP2[edge * 10 + pm] * 24 + slicePermMove[sp * 10 + pm]);
});
const cornerPrune = bfsPrune(40320, (node, emit) => {
  for (let m = 0; m < 18; m++) emit(cornerMove18[node * 18 + m]);
});
const edgePruneA = bfsPruneFrom(924 * 720, edgeSubA.encode([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]), (node, emit) => {
  for (let m = 0; m < 18; m++) emit(edgeMoveA[node * 18 + m]);
});
const edgePruneB = bfsPruneFrom(924 * 720, edgeSubB.encode([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]), (node, emit) => {
  for (let m = 0; m < 18; m++) emit(edgeMoveB[node * 18 + m]);
});
function phase1H(twist, flip, slice) {
  const a = twistSlicePrune[twist * 495 + slice];
  const b = flipSlicePrune[flip * 495 + slice];
  const c = twistFlipPrune[twist * 2048 + flip];
  return Math.max(a, b, c);
}
function phase2H(corner, edge, sp) {
  const a = cornerSlicePrune[corner * 24 + sp];
  const b = edgeSlicePrune[edge * 24 + sp];
  return a > b ? a : b;
}
function allowed(face, prevFace) {
  if (face === prevFace) return false;
  if (prevFace >= 0 && FACE_AXIS[face] === FACE_AXIS[prevFace] && face < prevFace) return false;
  return true;
}
const ALLOWED_MOVES = [];
for (let pf = -1; pf < 6; pf++) {
  const list = [];
  for (let m = 0; m < 18; m++) if (allowed(moveFace(m), pf)) list.push(m);
  ALLOWED_MOVES.push(list);
}

function phase2Solve(corner, edge, sp, maxDepth, budget) {
  const h0 = phase2H(corner, edge, sp);
  if (h0 > maxDepth) return null;
  const path = [];
  const failed = new Set();
  let nodes = 0;
  function dfs(c, e, s, remaining, prevFace) {
    if (++nodes > budget) return false;
    const h = phase2H(c, e, s);
    if (h > remaining) return false;
    if (h === 0) return true;
    if (remaining === 0) return false;
    const key = (((c * 40320 + e) * 24 + s) * 21 + remaining) * 7 + (prevFace + 1);
    if (failed.has(key)) return false;
    const children = [];
    for (let pm = 0; pm < 10; pm++) {
      const move = P2_MOVES[pm];
      const face = moveFace(move);
      if (!allowed(face, prevFace)) continue;
      const nc = cornerMoveP2[c * 10 + pm];
      const ne = edgeMoveP2[e * 10 + pm];
      const ns = slicePermMove[s * 10 + pm];
      const nh = phase2H(nc, ne, ns);
      if (nh <= remaining - 1) children.push({ pm, move, face, nc, ne, ns, nh });
    }
    children.sort((a, b) => (a.nh - b.nh) || (a.pm - b.pm));
    for (const child of children) {
      path.push(child.move);
      if (dfs(child.nc, child.ne, child.ns, remaining - 1, child.face)) return true;
      path.pop();
      if (nodes > budget) return false;
    }
    failed.add(key);
    return false;
  }
  for (let depth = h0; depth <= maxDepth; depth++) {
    path.length = 0;
    if (dfs(corner, edge, sp, depth, -1)) return path.slice();
    if (nodes > budget) return null;
  }
  return null;
}

function collectPhase1(state, twist, flip, slice, d1, maxTotal, limit, budget) {
  const candidates = [];
  const seen = new Set();
  const path = [];
  let nodes = 0;
  const corner0 = permRank(state.cp);
  const edgeA0 = edgeSubA.encode(state.ep);
  const edgeB0 = edgeSubB.encode(state.ep);
  // Scratch buffers, one block per depth, so the search allocates nothing per node.
  const bufM = new Int16Array(18 * 18);
  const bufKey = new Int16Array(18 * 18);
  const epA = new Int16Array(12);
  const epB = new Int16Array(12);
  function dfs(tw, fl, sl, corner, edgeA, edgeB, depth, prevFace) {
    if (candidates.length >= limit || nodes > budget) return;
    nodes++;
    const remaining = d1 - depth;
    const h = phase1H(tw, fl, sl);
    if (h > remaining) return;
    // Any completion needs at least these projection distances in further moves.
    if (depth + cornerPrune[corner] > maxTotal) return;
    if (depth + edgePruneA[edgeA] > maxTotal) return;
    if (depth + edgePruneB[edgeB] > maxTotal) return;
    if (depth === d1) {
      if (h === 0) {
        for (let i = 0; i < 12; i++) epA[i] = state.ep[i];
        let src = epA, dst = epB;
        for (const mv of path) {
          const t = MOVES[mv];
          for (let to = 0; to < 12; to++) dst[to] = src[t.ep[to]];
          const tmp = src; src = dst; dst = tmp;
        }
        let edge = 0;
        for (let i = 0; i < 8; i++) {
          let smaller = 0;
          for (let j = i + 1; j < 8; j++) if (src[j] < src[i]) smaller++;
          edge += smaller * FACT[7 - i];
        }
        let sp = 0;
        for (let i = 0; i < 4; i++) {
          let smaller = 0;
          for (let j = i + 1; j < 4; j++) if (src[8 + j] < src[8 + i]) smaller++;
          sp += smaller * FACT[3 - i];
        }
        const h2 = phase2H(corner, edge, sp);
        if (d1 + h2 < maxTotal) {
          const key = (corner * 40320 + edge) * 24 + sp;
          if (!seen.has(key)) { seen.add(key); candidates.push({ path: path.slice(), coords: { corner, edge, sp }, h2 }); }
        }
      }
      return;
    }
    const base = depth * 18;
    let count = 0;
    for (const m of ALLOWED_MOVES[prevFace + 1]) {
      const nco = cornerMove18[corner * 18 + m];
      if (depth + 1 + cornerPrune[nco] > maxTotal) continue;
      const nea = edgeMoveA[edgeA * 18 + m];
      if (depth + 1 + edgePruneA[nea] > maxTotal) continue;
      const neb = edgeMoveB[edgeB * 18 + m];
      if (depth + 1 + edgePruneB[neb] > maxTotal) continue;
      const nh = phase1H(twistMove[tw * 18 + m], flipMove[fl * 18 + m], sliceMove[sl * 18 + m]);
      if (nh > remaining - 1) continue;
      bufM[base + count++] = m;
    }
    for (let i = 0; i < count; i++) {
      const m = bufM[base + i];
      path.push(m);
      dfs(twistMove[tw * 18 + m], flipMove[fl * 18 + m], sliceMove[sl * 18 + m], cornerMove18[corner * 18 + m], edgeMoveA[edgeA * 18 + m], edgeMoveB[edgeB * 18 + m], depth + 1, moveFace(m));
      path.pop();
      if (candidates.length >= limit || nodes > budget) return;
    }
  }
  dfs(twist, flip, slice, corner0, edgeA0, edgeB0, 0, -1);
  collectPhase1.lastNodes = nodes;
  return candidates;
}
function searchImprovement(state, twist, flip, slice, T, budget) {
  const path = [];
  let nodes = 0;
  let result = null;
  let attempts = 0;
  const corner0 = permRank(state.cp);
  const edgeA0 = edgeSubA.encode(state.ep);
  const edgeB0 = edgeSubB.encode(state.ep);
  const bufM = new Int16Array(32 * 18);
  const bufKey = new Int16Array(32 * 18);
  const epA = new Int16Array(12);
  const epB = new Int16Array(12);
  const tried = new Map();
  function tryPhase2(corner, depth) {
    for (let i = 0; i < 12; i++) epA[i] = state.ep[i];
    let src = epA, dst = epB;
    for (const mv of path) {
      const t = MOVES[mv];
      for (let to = 0; to < 12; to++) dst[to] = src[t.ep[to]];
      const tmp = src; src = dst; dst = tmp;
    }
    let edge = 0;
    for (let i = 0; i < 8; i++) {
      let smaller = 0;
      for (let j = i + 1; j < 8; j++) if (src[j] < src[i]) smaller++;
      edge += smaller * FACT[7 - i];
    }
    let sp = 0;
    for (let i = 0; i < 4; i++) {
      let smaller = 0;
      for (let j = i + 1; j < 4; j++) if (src[8 + j] < src[8 + i]) smaller++;
      sp += smaller * FACT[3 - i];
    }
    const h2 = phase2H(corner, edge, sp);
    if (depth + h2 > T) return false;
    const key = (corner * 40320 + edge) * 24 + sp;
    const prev = tried.get(key);
    if (prev !== undefined && prev <= depth) return false;
    tried.set(key, depth);
    if (++attempts > 100000) return false;
    const p2 = phase2Solve(corner, edge, sp, T - depth, PHASE2_NODE_BUDGET);
    if (p2) { result = simplify(path.concat(p2)); return true; }
    return false;
  }
  function dfs(tw, fl, sl, corner, edgeA, edgeB, depth, prevFace) {
    if (result || nodes > budget) return;
    nodes++;
    const h = phase1H(tw, fl, sl);
    if (depth + h > T) return;
    if (depth + cornerPrune[corner] > T) return;
    if (depth + edgePruneA[edgeA] > T) return;
    if (depth + edgePruneB[edgeB] > T) return;
    if (h === 0 && tryPhase2(corner, depth)) return;
    if (depth === T) return;
    const base = depth * 18;
    let count = 0;
    for (const m of ALLOWED_MOVES[prevFace + 1]) {
      const nco = cornerMove18[corner * 18 + m];
      if (depth + 1 + cornerPrune[nco] > T) continue;
      const nea = edgeMoveA[edgeA * 18 + m];
      if (depth + 1 + edgePruneA[nea] > T) continue;
      const neb = edgeMoveB[edgeB * 18 + m];
      if (depth + 1 + edgePruneB[neb] > T) continue;
      const nh = phase1H(twistMove[tw * 18 + m], flipMove[fl * 18 + m], sliceMove[sl * 18 + m]);
      if (depth + 1 + nh > T) continue;
      const key = nh + Math.max(cornerPrune[nco], edgePruneA[nea], edgePruneB[neb]);
      let i = count++;
      while (i > 0 && (bufKey[base + i - 1] > key || (bufKey[base + i - 1] === key && bufM[base + i - 1] > m))) {
        bufM[base + i] = bufM[base + i - 1];
        bufKey[base + i] = bufKey[base + i - 1];
        i--;
      }
      bufM[base + i] = m;
      bufKey[base + i] = key;
    }
    for (let i = 0; i < count; i++) {
      const m = bufM[base + i];
      path.push(m);
      dfs(twistMove[tw * 18 + m], flipMove[fl * 18 + m], sliceMove[sl * 18 + m], cornerMove18[corner * 18 + m], edgeMoveA[edgeA * 18 + m], edgeMoveB[edgeB * 18 + m], depth + 1, moveFace(m));
      path.pop();
      if (result || nodes > budget) return;
    }
  }
  dfs(twist, flip, slice, corner0, edgeA0, edgeB0, 0, -1);
  searchImprovement.lastNodes = nodes;
  searchImprovement.exhausted = nodes > budget;
  return result;
}
function phase2CoordsAfter(state, path) {
  // Phase-2 coordinates depend only on the corner and edge permutations.
  let cp = state.cp.slice();
  let ep = state.ep.slice();
  let tcp = new Array(8);
  let tep = new Array(12);
  for (const move of path) {
    const t = MOVES[move];
    for (let to = 0; to < 8; to++) tcp[to] = cp[t.cp[to]];
    for (let to = 0; to < 12; to++) tep[to] = ep[t.ep[to]];
    const oldCp = cp; cp = tcp; tcp = oldCp;
    const oldEp = ep; ep = tep; tep = oldEp;
  }
  return {
    corner: permRank(cp),
    edge: permRank(ep.slice(0, 8)),
    sp: permRank(ep.slice(8).map((v) => v - 8)),
  };
}
function comparePaths(a, b) {
  for (let i = 0; i < Math.min(a.length, b.length); i++) if (a[i] !== b[i]) return a[i] - b[i];
  return a.length - b.length;
}
function simplify(moves) {
  const out = [];
  for (const move of moves) {
    const face = moveFace(move);
    const exp = (move % 3) + 1;
    if (out.length > 0 && moveFace(out[out.length - 1]) === face) {
      const top = out.pop();
      const sum = (((top % 3) + 1) + exp) % 4;
      if (sum !== 0) out.push(face * 3 + (sum - 1));
    } else {
      out.push(move);
    }
  }
  return out;
}
function invertMove(m) { return ((m / 3) | 0) * 3 + (2 - (m % 3)); }
function windowShorter(windowMoves, nodeBudget) {
  let tw = 0, fl = 0, sl = 0, corner = 0, ea = 0, eb = 0;
  for (const m of windowMoves) {
    tw = twistMove[tw * 18 + m];
    fl = flipMove[fl * 18 + m];
    sl = sliceMove[sl * 18 + m];
    corner = cornerMove18[corner * 18 + m];
    ea = edgeMoveA[ea * 18 + m];
    eb = edgeMoveB[eb * 18 + m];
  }
  const w = windowMoves.length;
  const h0 = Math.max(phase1H(tw, fl, sl), cornerPrune[corner], edgePruneA[ea], edgePruneB[eb]);
  let nodes = 0;
  const path = [];
  function dfs(ctw, cfl, csl, ccorner, cea, ceb, depth, bound, prevFace) {
    if (++nodes > nodeBudget) return false;
    const h = Math.max(phase1H(ctw, cfl, csl), cornerPrune[ccorner], edgePruneA[cea], edgePruneB[ceb]);
    if (h === 0) return true;
    if (depth + h > bound) return false;
    for (let pass = 0; pass < 2; pass++) {
      for (let m = 0; m < 18; m++) {
        const face = moveFace(m);
        if (!allowed(face, prevFace)) continue;
        const ntw = twistMove[ctw * 18 + m];
        const nfl = flipMove[cfl * 18 + m];
        const nsl = sliceMove[csl * 18 + m];
        const ncorner = cornerMove18[ccorner * 18 + m];
        const nea = edgeMoveA[cea * 18 + m];
        const neb = edgeMoveB[ceb * 18 + m];
        const nh = Math.max(phase1H(ntw, nfl, nsl), cornerPrune[ncorner], edgePruneA[nea], edgePruneB[neb]);
        if (depth + 1 + nh > bound) continue;
        if ((pass === 0) !== (nh < h)) continue;
        path.push(m);
        if (dfs(ntw, nfl, nsl, ncorner, nea, neb, depth + 1, bound, face)) return true;
        path.pop();
        if (nodes > nodeBudget) return false;
      }
    }
    return false;
  }
  for (let bound = h0; bound <= w - 1; bound++) {
    path.length = 0;
    if (dfs(tw, fl, sl, corner, ea, eb, 0, bound, -1)) {
      windowShorter.lastNodes = nodes;
      const rep = [];
      for (let i = path.length - 1; i >= 0; i--) rep.push(invertMove(path[i]));
      return rep;
    }
    if (nodes > nodeBudget) break;
  }
  windowShorter.lastNodes = nodes;
  return null;
}
function shortenSolution(moves, totalBudget) {
  let cur = simplify(moves.slice());
  let budgetLeft = totalBudget;
  let improved = true;
  while (improved && budgetLeft > 0) {
    improved = false;
    outer: for (let i = 0; i < cur.length; i++) {
      const maxW = Math.min(9, cur.length - i);
      for (let w = maxW; w >= 4; w--) {
        const rep = windowShorter(cur.slice(i, i + w), Math.min(200000, budgetLeft));
        budgetLeft -= windowShorter.lastNodes;
        if (rep && rep.length < w) {
          cur = simplify(cur.slice(0, i).concat(rep, cur.slice(i + w)));
          improved = true;
          break outer;
        }
        if (budgetLeft <= 0) break outer;
      }
    }
  }
  return cur;
}

const PHASE1_EXTRA = 8;
const PHASE1_NODE_BUDGET = 2150000;
const PHASE1_TOTAL_BUDGET = 2900000;
const PHASE2_NODE_BUDGET = 400000;
const INITIAL_PHASE2_BUDGET = 3000000;

function solveCube(state) {
  if (isSolvedState(state)) return [];
  const twist = twistEncode(state.co);
  const flip = flipEncode(state.eo);
  const slice = sliceEncode(state.ep);
  const h1 = phase1H(twist, flip, slice);
  let best = null;
  let bestLen = Infinity;

  // First a guaranteed valid solution: shortest phase 1 found, then optimal phase 2 for it.
  for (let d1 = h1; d1 <= 12 && best === null; d1++) {
    const first = collectPhase1(state, twist, flip, slice, d1, Infinity, 1, 2000000);
    if (first.length === 0) continue;
    const coords = first[0].coords;
    const p2 = phase2Solve(coords.corner, coords.edge, coords.sp, 20, INITIAL_PHASE2_BUDGET);
    if (p2) {
      best = simplify(first[0].path.concat(p2));
      bestLen = best.length;
    }
  }
  if (best === null) return [];

  // Improvement: search phase-1 prefixes up to the phase-1 diameter, keep distinct subgroup
  // states, and try the ones whose phase-2 lower bound can still beat the incumbent first.
  const maxD1 = Math.min(bestLen - 1, h1 + PHASE1_EXTRA, 14);
  let phase1NodesLeft = PHASE1_TOTAL_BUDGET;
  for (let d1 = h1; d1 <= maxD1; d1++) {
    if (d1 >= bestLen) break;
    if (phase1NodesLeft <= 0) break;
    const scored = collectPhase1(state, twist, flip, slice, d1, bestLen, Infinity, Math.min(PHASE1_NODE_BUDGET, phase1NodesLeft));
    phase1NodesLeft -= collectPhase1.lastNodes;
    scored.sort((a, b) => (a.h2 - b.h2) || comparePaths(a.path, b.path));
    for (const cand of scored) {
      if (d1 + cand.h2 >= bestLen) break;
      // Allow a phase-2 length equal to the remaining gap: simplify() can still win a move
      // when the last phase-1 turn and first phase-2 turn share a face.
      const p2 = phase2Solve(cand.coords.corner, cand.coords.edge, cand.coords.sp, bestLen - d1, PHASE2_NODE_BUDGET);
      if (p2) {
        const total = simplify(cand.path.concat(p2));
        if (total.length < bestLen) { best = total; bestLen = total.length; }
      }
    }
  }
  return best;
}

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
for (const id of readdirSync(I).sort()) {
  const cube = parseCube(readFileSync(join(I, id, 'cube.txt'), 'utf8'));
  mkdirSync(join(O, id), { recursive: true });
  const moves = cube === null ? [] : solveCube(cube);
  writeFileSync(join(O, id, 'solution.txt'), moves.map((m) => MOVE_NAMES[m]).join(' ') + '\n');
}
