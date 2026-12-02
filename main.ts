// Rubik's Cube solver: Kociemba two-phase search written from scratch.
// Cubie model and move tables are derived at startup from 3D geometry
// (cubie positions and layer rotations), coordinates and pruning tables
// are built by BFS, and each cube is solved by enumerating phase-1
// solutions in increasing length, solving phase 2 optimally for each,
// under a deterministic node budget (no wall clock anywhere).
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------- geometry ----------
// Faces: 0=U 1=R 2=F 3=D 4=L 5=B. Axes: 0=x (R/L), 1=y (U/D), 2=z (F/B).
const FACES = 'URFDLB';
const FNORM = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
// Corner positions URF UFL ULB UBR DFR DLF DBL DRB; edge positions
// UR UF UL UB DR DF DL DB FR FL BL BR (Kociemba naming).
const CPOS = [[1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1], [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1]];
const EPOS = [[1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1], [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1], [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1]];

// Facelet index -> cubie position + outward normal. Faces in order
// U,R,F,D,L,B, nine each, row by row as seen from outside (U up for
// side faces, F at the bottom of U's picture and the top of D's).
function faceletPN(idx) {
  const f = (idx / 9) | 0, r = ((idx % 9) / 3) | 0, c = idx % 3;
  if (f === 0) return [[c - 1, 1, r - 1], [0, 1, 0]];
  if (f === 1) return [[1, 1 - r, 1 - c], [1, 0, 0]];
  if (f === 2) return [[c - 1, 1 - r, 1], [0, 0, 1]];
  if (f === 3) return [[c - 1, -1, 1 - r], [0, -1, 0]];
  if (f === 4) return [[-1, 1 - r, c - 1], [-1, 0, 0]];
  return [[1 - c, 1 - r, -1], [0, 0, -1]];
}

// Clockwise quarter turn of a face (seen looking at that face),
// as a rotation of coordinates; layer = coordinate along the axis.
const FAXIS = [1, 0, 2, 1, 0, 2];
function rotCW(f, v) {
  const x = v[0], y = v[1], z = v[2];
  if (f === 0) return [-z, y, x];
  if (f === 1) return [x, z, -y];
  if (f === 2) return [y, -x, z];
  if (f === 3) return [z, y, -x];
  if (f === 4) return [x, -z, y];
  return [-y, x, z];
}

const key3 = (p, n) => p[0] + ',' + p[1] + ',' + p[2] + '|' + n[0] + ',' + n[1] + ',' + n[2];
const faceOfNormal = (n) => FACES[FNORM.findIndex((m) => m[0] === n[0] && m[1] === n[1] && m[2] === n[2])];

// Cubie colour sets, keyed by sorted colour letters.
const CMAP = new Map(), EMAP = new Map();
for (let j = 0; j < 8; j++) {
  const q = CPOS[j], cs = [];
  for (let a = 0; a < 3; a++) { const n = [0, 0, 0]; n[a] = q[a]; cs.push(faceOfNormal(n)); }
  CMAP.set(cs.sort().join(''), j);
}
for (let j = 0; j < 12; j++) {
  const q = EPOS[j], cs = [];
  for (let a = 0; a < 3; a++) if (q[a] !== 0) { const n = [0, 0, 0]; n[a] = q[a]; cs.push(faceOfNormal(n)); }
  EMAP.set(cs.sort().join(''), j);
}

// Clockwise order of a corner's three face normals seen from outside,
// starting with the U/D normal. (a x b) . d < 0 means a->b is clockwise
// viewed from the tip of the outward diagonal d.
function cornerOrder(p) {
  const yN = [0, p[1], 0], xN = [p[0], 0, 0], zN = [0, 0, p[2]];
  const cx = yN[1] * xN[2] - yN[2] * xN[1], cy = yN[2] * xN[0] - yN[0] * xN[2], cz = yN[0] * xN[1] - yN[1] * xN[0];
  return (cx * p[0] + cy * p[1] + cz * p[2] < 0) ? [yN, xN, zN] : [yN, zN, xN];
}
const CORDER = CPOS.map(cornerOrder);
const sameV = (a, b) => a[0] === b[0] && a[1] === b[1] && a[2] === b[2];

// Stickers: list of {p, n, c}. Derive cubie state {cp, co, ep, eo}.
// co: index of the U/D-coloured sticker in the corner's clockwise
// normal order (0 = on the U/D face). eo: 0 when the cubie's primary
// sticker (U/D colour for UD edges, F/B colour for slice edges) lies
// on the position's primary axis (y for UD positions, z for slice).
function deriveCubie(stickers) {
  const m = new Map();
  for (const s of stickers) m.set(key3(s.p, s.n), s.c);
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const p = CPOS[i], cols = [];
    let udN = null;
    for (let a = 0; a < 3; a++) {
      const n = [0, 0, 0]; n[a] = p[a];
      const c = m.get(key3(p, n));
      if (c === undefined) return null;
      cols.push(c);
      if (c === 'U' || c === 'D') udN = n;
    }
    const j = CMAP.get(cols.sort().join(''));
    if (j === undefined || udN === null) return null;
    cp[i] = j;
    co[i] = CORDER[i].findIndex((n) => sameV(n, udN));
  }
  for (let i = 0; i < 12; i++) {
    const p = EPOS[i], cols = [], ns = [];
    for (let a = 0; a < 3; a++) if (p[a] !== 0) {
      const n = [0, 0, 0]; n[a] = p[a];
      const c = m.get(key3(p, n));
      if (c === undefined) return null;
      cols.push(c); ns.push(n);
    }
    const j = EMAP.get(cols.slice().sort().join(''));
    if (j === undefined) return null;
    ep[i] = j;
    const q = EPOS[j];
    const pc = q[1] !== 0 ? (q[1] === 1 ? 'U' : 'D') : (q[2] === 1 ? 'F' : 'B');
    const pa = p[1] !== 0 ? 1 : 2;
    eo[i] = ns[cols.indexOf(pc)][pa] !== 0 ? 0 : 1;
  }
  return { cp, co, ep, eo };
}

function solvedStickers() {
  const out = [];
  for (let idx = 0; idx < 54; idx++) {
    const pn = faceletPN(idx);
    out.push({ p: pn[0], n: pn[1], c: faceOfNormal(pn[1]) });
  }
  return out;
}

function parseFacelets(s) {
  const t = String(s).replace(/\s+/g, '');
  if (!/^[URFDLB]{54}$/.test(t)) return null;
  const stickers = [];
  for (let idx = 0; idx < 54; idx++) {
    const pn = faceletPN(idx);
    stickers.push({ p: pn[0], n: pn[1], c: t[idx] });
  }
  const cubie = deriveCubie(stickers);
  if (cubie === null || !validCubie(cubie)) return null;
  return cubie;
}

function permParity(p) {
  let inv = 0;
  for (let i = 0; i < p.length; i++) for (let j = i + 1; j < p.length; j++) if (p[j] < p[i]) inv++;
  return inv & 1;
}
function validCubie(c) {
  const seen = new Set(c.cp); if (seen.size !== 8) return false;
  const seenE = new Set(c.ep); if (seenE.size !== 12) return false;
  let so = 0; for (const v of c.co) so += v; if (so % 3 !== 0) return false;
  let se = 0; for (const v of c.eo) se += v; if (se % 2 !== 0) return false;
  return permParity(c.cp) === permParity(c.ep);
}
function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// ---------- move tables ----------
// Move m: face = m/3 (U,R,F,D,L,B), power m%3: 0=CW, 1=half, 2=CCW.
function basicMove(f) {
  const layerVal = f < 3 ? 1 : -1, ax = FAXIS[f];
  const stickers = solvedStickers().map((s) => s.p[ax] === layerVal
    ? { p: rotCW(f, s.p), n: rotCW(f, s.n), c: s.c } : s);
  return deriveCubie(stickers);
}
function compose(A, B) { // apply A, then B
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let to = 0; to < 8; to++) { cp[to] = A.cp[B.cp[to]]; co[to] = (A.co[B.cp[to]] + B.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { ep[to] = A.ep[B.ep[to]]; eo[to] = (A.eo[B.ep[to]] + B.eo[to]) & 1; }
  return { cp, co, ep, eo };
}
const IDENT = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
const MOVES = [];
for (let f = 0; f < 6; f++) {
  const b = basicMove(f);
  MOVES.push(b, compose(b, b), compose(compose(b, b), b));
}
function applyMove(c, M) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let to = 0; to < 8; to++) { cp[to] = c.cp[M.cp[to]]; co[to] = (c.co[M.cp[to]] + M.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { ep[to] = c.ep[M.ep[to]]; eo[to] = (c.eo[M.ep[to]] + M.eo[to]) & 1; }
  return { cp, co, ep, eo };
}
function applyMoves(c, moves) {
  let s = c;
  for (const m of moves) s = applyMove(s, MOVES[m]);
  return s;
}

// ---------- coordinates ----------
const BINOM = [];
for (let n = 0; n < 13; n++) { BINOM.push([]); for (let k = 0; k < 5; k++) BINOM[n].push(k === 0 ? 1 : n === 0 ? 0 : BINOM[n - 1][k - 1] + BINOM[n - 1][k]); }
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

function twistOf(co) { let t = 0; for (let i = 6; i >= 0; i--) t = t * 3 + co[i]; return t; }
function coFromTwist(t) {
  const co = new Array(8); let s = 0;
  for (let i = 0; i < 7; i++) { co[i] = t % 3; s += co[i]; t = (t / 3) | 0; }
  co[7] = (3 - (s % 3)) % 3; return co;
}
function flipOf(eo) { let t = 0; for (let i = 10; i >= 0; i--) t = t * 2 + eo[i]; return t; }
function eoFromFlip(t) {
  const eo = new Array(12); let s = 0;
  for (let i = 0; i < 11; i++) { eo[i] = t & 1; s += eo[i]; t >>= 1; }
  eo[11] = s & 1; return eo;
}
const SLICE_GOAL = BINOM[8][1] + BINOM[9][2] + BINOM[10][3] + BINOM[11][4]; // 494
function sliceOf(ep) {
  const pos = [];
  for (let p = 0; p < 12; p++) if (ep[p] >= 8) pos.push(p);
  return BINOM[pos[0]][1] + BINOM[pos[1]][2] + BINOM[pos[2]][3] + BINOM[pos[3]][4];
}
function epFromSlice(coord) {
  const pos = [0, 0, 0, 0]; let hi = 11;
  for (let k = 4; k >= 1; k--) {
    let n = hi;
    while (BINOM[n][k] > coord) n--;
    pos[k - 1] = n; coord -= BINOM[n][k]; hi = n - 1;
  }
  const ep = new Array(12); let u = 0, s = 0;
  for (let p = 0; p < 12; p++) ep[p] = (s < 4 && pos[s] === p) ? 8 + (s++) : (u++);
  return ep;
}
function permCoord(p) {
  const n = p.length; let c = 0;
  for (let i = 0; i < n; i++) { let cnt = 0; for (let j = i + 1; j < n; j++) if (p[j] < p[i]) cnt++; c += cnt * FACT[n - 1 - i]; }
  return c;
}
function permFromCoord(c, n) {
  const avail = []; for (let i = 0; i < n; i++) avail.push(i);
  const p = new Array(n);
  for (let i = 0; i < n; i++) { const f = FACT[n - 1 - i], idx = (c / f) | 0; c -= idx * f; p[i] = avail.splice(idx, 1)[0]; }
  return p;
}

// Phase-2 moves: U U2 U' D D2 D' R2 L2 F2 B2 (move numbers).
const P2 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// Coordinate move tables.
const twistMove = new Int32Array(2187 * 18), flipMove = new Int32Array(2048 * 18), sliceMove = new Int32Array(495 * 18);
const cornerMove = new Int32Array(40320 * 10), udEdgeMove = new Int32Array(40320 * 10), slicePermMove = new Int32Array(24 * 10);
for (let t = 0; t < 2187; t++) {
  const st = { cp: IDENT.cp, co: coFromTwist(t), ep: IDENT.ep, eo: IDENT.eo };
  for (let m = 0; m < 18; m++) twistMove[t * 18 + m] = twistOf(applyMove(st, MOVES[m]).co);
}
for (let t = 0; t < 2048; t++) {
  const st = { cp: IDENT.cp, co: IDENT.co, ep: IDENT.ep, eo: eoFromFlip(t) };
  for (let m = 0; m < 18; m++) flipMove[t * 18 + m] = flipOf(applyMove(st, MOVES[m]).eo);
}
for (let t = 0; t < 495; t++) {
  const st = { cp: IDENT.cp, co: IDENT.co, ep: epFromSlice(t), eo: IDENT.eo };
  for (let m = 0; m < 18; m++) sliceMove[t * 18 + m] = sliceOf(applyMove(st, MOVES[m]).ep);
}
for (let t = 0; t < 40320; t++) {
  const st = { cp: permFromCoord(t, 8), co: IDENT.co, ep: IDENT.ep, eo: IDENT.eo };
  for (let k = 0; k < 10; k++) cornerMove[t * 10 + k] = permCoord(applyMove(st, MOVES[P2[k]]).cp);
}
for (let t = 0; t < 40320; t++) {
  const ep = permFromCoord(t, 8).concat([8, 9, 10, 11]);
  const st = { cp: IDENT.cp, co: IDENT.co, ep, eo: IDENT.eo };
  for (let k = 0; k < 10; k++) udEdgeMove[t * 10 + k] = permCoord(applyMove(st, MOVES[P2[k]]).ep.slice(0, 8));
}
for (let t = 0; t < 24; t++) {
  const ep = [0, 1, 2, 3, 4, 5, 6, 7].concat(permFromCoord(t, 4).map((v) => v + 8));
  const st = { cp: IDENT.cp, co: IDENT.co, ep, eo: IDENT.eo };
  for (let k = 0; k < 10; k++) slicePermMove[t * 10 + k] = permCoord(applyMove(st, MOVES[P2[k]]).ep.slice(8).map((v) => v - 8));
}

// ---------- pruning tables (BFS) ----------
function bfs2(nA, nB, goalA, goalB, moveA, moveB, nMoves) {
  const size = nA * nB, dist = new Uint8Array(size).fill(255);
  const q = new Int32Array(size); let head = 0, tail = 0;
  const g = goalA * nB + goalB; dist[g] = 0; q[tail++] = g;
  while (head < tail) {
    const cur = q[head++], a = (cur / nB) | 0, b = cur % nB, d = dist[cur] + 1;
    for (let m = 0; m < nMoves; m++) {
      const ni = moveA[a * nMoves + m] * nB + moveB[b * nMoves + m];
      if (dist[ni] === 255) { dist[ni] = d; q[tail++] = ni; }
    }
  }
  return dist;
}
const pruneST = bfs2(495, 2187, SLICE_GOAL, 0, sliceMove, twistMove, 18);
const pruneSF = bfs2(495, 2048, SLICE_GOAL, 0, sliceMove, flipMove, 18);
const pruneTF = bfs2(2187, 2048, 0, 0, twistMove, flipMove, 18);
const pruneCS = bfs2(40320, 24, 0, 0, cornerMove, slicePermMove, 10);
const pruneES = bfs2(40320, 24, 0, 0, udEdgeMove, slicePermMove, 10);

const h1Of = (tw, fl, sl) => Math.max(pruneST[sl * 2187 + tw], pruneSF[sl * 2048 + fl], pruneTF[tw * 2048 + fl]);
const h1Exceeds = (tw, fl, sl, rem) => pruneST[sl * 2187 + tw] > rem || pruneSF[sl * 2048 + fl] > rem || pruneTF[tw * 2048 + fl] > rem;
const h2Of = (cpC, ueC, spC) => Math.max(pruneCS[cpC * 24 + spC], pruneES[ueC * 24 + spC]);

// Allowed next moves given previous axis/face (canonical pruning:
// never the same face twice; opposite faces only in increasing order).
function allowedMoves(moveList, prevAxis, prevFace) {
  return moveList.filter((m) => {
    const f = (m / 3) | 0;
    return !(f % 3 === prevAxis && f <= prevFace);
  });
}
const ALL18 = []; for (let m = 0; m < 18; m++) ALL18.push(m);
const allow1 = [], allow2 = [];
for (let pa = -1; pa < 3; pa++) for (let pf = -1; pf < 6; pf++) {
  allow1.push(allowedMoves(ALL18, pa, pf));
  allow2.push(allowedMoves(P2, pa, pf));
}
const allowIdx = (pa, pf) => (pa + 1) * 7 + (pf + 1);
const P2K = {}; P2.forEach((m, k) => P2K[m] = k);
const allow2k = allow2.map((l) => l.map((m) => P2K[m]));

// ---------- move-sequence simplification ----------
function simplify(moves) {
  const q = moves.map((m) => [((m / 3) | 0), (m % 3) + 1]);
  let changed = true;
  while (changed) {
    changed = false;
    for (let i = 0; i + 1 < q.length; i++) {
      if (q[i][0] === q[i + 1][0]) {
        const s = (q[i][1] + q[i + 1][1]) % 4;
        if (s === 0) q.splice(i, 2); else q.splice(i, 2, [q[i][0], s]);
        changed = true; break;
      }
      if (i + 2 < q.length && q[i][0] === q[i + 2][0] && q[i][0] % 3 === q[i + 1][0] % 3 && q[i][0] !== q[i + 1][0]) {
        const s = (q[i][1] + q[i + 2][1]) % 4;
        const mid = q[i + 1];
        if (s === 0) q.splice(i, 3, mid); else q.splice(i, 3, mid, [q[i][0], s]);
        changed = true; break;
      }
    }
  }
  return q.map(([f, p]) => f * 3 + (p - 1));
}

// ---------- search ----------
let nodes = 0, nodeLimit = Infinity, aborted = false;
const p2Cache = new Map(), p2Fail = new Map(), p2Trans = new Map();

function dfs2(cpC, ueC, spC, rem, pa, pf, path, len) {
  if (cpC === 0 && ueC === 0 && spC === 0) return path.slice(0, len);
  if (rem === 0) return null;
  if (++nodes > nodeLimit) { aborted = true; return null; }
  if (h2Of(cpC, ueC, spC) > rem) return null;
  const ai = allowIdx(pa, pf);
  const tkey = ((cpC * 40320 + ueC) * 24 + spC) * 21 + ai;
  const seenFail = p2Trans.get(tkey);
  if (seenFail !== undefined && seenFail >= rem) return null;
  const list = allow2[ai], klist = allow2k[ai];
  const cb = cpC * 10, ub = ueC * 10, sb = spC * 10;
  const cand = [];
  for (let i = 0; i < list.length; i++) {
    const m = list[i], k = klist[i];
    const ncp = cornerMove[cb + k], nue = udEdgeMove[ub + k], nsp = slicePermMove[sb + k];
    const hh = h2Of(ncp, nue, nsp);
    if (hh <= rem - 1) cand.push([hh, m, ncp, nue, nsp]);
  }
  cand.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  for (const [, m, ncp, nue, nsp] of cand) {
    path[len] = m;
    const r = dfs2(ncp, nue, nsp, rem - 1, ((m / 3) | 0) % 3, (m / 3) | 0, path, len + 1);
    if (r !== null) return r;
    if (aborted) return null;
  }
  if (p2Trans.size > 3000000) p2Trans.clear();
  p2Trans.set(tkey, rem);
  return null;
}

// Optimal phase-2 solution for the given coordinates, if its length
// is at most cap; null otherwise. Results are cached across calls.
function solvePhase2(cpC, ueC, spC, cap) {
  const key = (cpC * 40320 + ueC) * 24 + spC;
  const hit = p2Cache.get(key);
  if (hit !== undefined) return hit.length <= cap ? hit : null;
  const fc = p2Fail.get(key);
  if (fc !== undefined && fc >= cap) return null;
  const h = h2Of(cpC, ueC, spC);
  if (h > cap) { if (p2Fail.size > 1000000) p2Fail.clear(); p2Fail.set(key, Math.max(cap, fc || 0)); return null; }
  const path = new Array(24);
  for (let d = h; d <= cap; d++) {
    const r = dfs2(cpC, ueC, spC, d, -1, -1, path, 0);
    if (r !== null) { if (p2Cache.size > 1000000) p2Cache.clear(); p2Cache.set(key, r); return r; }
    if (aborted) return null;
  }
  if (p2Fail.size > 1000000) p2Fail.clear();
  p2Fail.set(key, cap);
  return null;
}

function phase2Coords(c) {
  return [permCoord(c.cp), permCoord(c.ep.slice(0, 8)), permCoord(c.ep.slice(8).map((v) => v - 8))];
}

// Phase-2 coordinates after a phase-1 sequence, applying only the
// permutation parts of the moves (orientations are already solved at
// a phase-1 endpoint, so they are not needed here).
function phase2CoordsAfter(cubie, p1) {
  let cp = cubie.cp.slice(), ep = cubie.ep.slice();
  for (const m of p1) {
    const M = MOVES[m];
    const ncp = new Array(8), nep = new Array(12);
    for (let to = 0; to < 8; to++) ncp[to] = cp[M.cp[to]];
    for (let to = 0; to < 12; to++) nep[to] = ep[M.ep[to]];
    cp = ncp; ep = nep;
  }
  return [permCoord(cp), permCoord(ep.slice(0, 8)), permCoord(ep.slice(8).map((v) => v - 8))];
}

// First phase-1 solution (shortest length), or null.
function dfs1First(tw, fl, sl, rem, pa, pf, path, len) {
  if (tw === 0 && fl === 0 && sl === SLICE_GOAL) return path.slice(0, len);
  if (rem === 0) return null;
  if (++nodes > nodeLimit) { aborted = true; return null; }
  if (h1Exceeds(tw, fl, sl, rem)) return null;
  const list = allow1[allowIdx(pa, pf)];
  const tb = tw * 18, fb = fl * 18, sb = sl * 18;
  const cand = [];
  for (let i = 0; i < list.length; i++) {
    const m = list[i];
    const ntw = twistMove[tb + m], nfl = flipMove[fb + m], nsl = sliceMove[sb + m];
    const hh = h1Of(ntw, nfl, nsl);
    if (hh <= rem - 1) cand.push([hh, m, ntw, nfl, nsl]);
  }
  cand.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  for (const [, m, ntw, nfl, nsl] of cand) {
    path[len] = m;
    const r = dfs1First(ntw, nfl, nsl, rem - 1, ((m / 3) | 0) % 3, (m / 3) | 0, path, len + 1);
    if (r !== null) return r;
    if (aborted) return null;
  }
  return null;
}

function quickSolve(cubie) {
  const tw = twistOf(cubie.co), fl = flipOf(cubie.eo), sl = sliceOf(cubie.ep);
  const path = new Array(16);
  for (let d = h1Of(tw, fl, sl); d <= 12; d++) {
    const p1 = dfs1First(tw, fl, sl, d, -1, -1, path, 0);
    if (p1 !== null) {
      const c2 = applyMoves(cubie, p1);
      const pc = phase2Coords(c2);
      const p2 = solvePhase2(pc[0], pc[1], pc[2], 24);
      if (p2 !== null) return simplify(p1.concat(p2));
      return null;
    }
    if (aborted) return null;
  }
  return null;
}

// Enumerate phase-1 solutions of exactly d1 moves (first subgroup
// visit at the end); onGoal(pathMoves) is called for each.
function dfs1Enum(tw, fl, sl, rem, pa, pf, path, len, onGoal) {
  if (tw === 0 && fl === 0 && sl === SLICE_GOAL) {
    // First subgroup entry ends phase 1; longer phase-1 paths that pass
    // through the subgroup are covered by the shorter length.
    if (rem === 0) onGoal(path.slice(0, len));
    return;
  }
  if (rem === 0) return;
  if (++nodes > nodeLimit) { aborted = true; return; }
  if (h1Exceeds(tw, fl, sl, rem)) return;
  const list = allow1[allowIdx(pa, pf)];
  const tb = tw * 18, fb = fl * 18, sb = sl * 18;
  for (let i = 0; i < list.length; i++) {
    const m = list[i];
    path[len] = m;
    dfs1Enum(twistMove[tb + m], flipMove[fb + m], sliceMove[sb + m], rem - 1, ((m / 3) | 0) % 3, (m / 3) | 0, path, len + 1, onGoal);
    if (aborted) return;
  }
}

// Improve `best` (current best total length) for this cubie frame.
function improve(cubie, best, bestSol, d1Start = 0, d1Max = 12) {
  const tw = twistOf(cubie.co), fl = flipOf(cubie.eo), sl = sliceOf(cubie.ep);
  const h1 = h1Of(tw, fl, sl);
  const path = new Array(20);
  for (let d1 = Math.max(h1, d1Start); d1 <= d1Max && d1 < best && !aborted; d1++) {
    // Endpoints bucketed by their phase-2 lower bound, lowest first, so
    // the most promising endpoints are solved before the budget goes.
    let buckets = Array.from({ length: 32 }, () => []);
    let pending = 0;
    const flush = () => {
      for (let h2 = 0; h2 < buckets.length; h2++) {
        // Boundary simplification can save a move or two; allow for it.
        if (d1 + h2 - 2 >= best) break;
        for (const [p1, pc] of buckets[h2]) {
          if (aborted) break;
          const p2 = solvePhase2(pc[0], pc[1], pc[2], best - d1 + 1);
          if (p2 === null) continue;
          const combined = simplify(p1.concat(p2));
          if (combined.length < best) { best = combined.length; bestSol = combined; }
        }
        if (aborted) break;
      }
      buckets = Array.from({ length: 32 }, () => []);
      pending = 0;
    };
    dfs1Enum(tw, fl, sl, d1, -1, -1, path, 0, (p1) => {
      const pc = phase2CoordsAfter(cubie, p1);
      const h2 = h2Of(pc[0], pc[1], pc[2]);
      if (d1 + h2 - 2 >= best) return;
      buckets[h2].push([p1, pc]);
      if (++pending >= 3000) flush();
    });
    flush();
  }
  return { best, bestSol };
}

const NODE_BUDGET = 75000000;

function inverseCubie(c) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) cp[c.cp[i]] = i;
  for (let to = 0; to < 8; to++) co[to] = (3 - c.co[cp[to]]) % 3;
  for (let i = 0; i < 12; i++) ep[c.ep[i]] = i;
  for (let to = 0; to < 12; to++) eo[to] = c.eo[ep[to]];
  return { cp, co, ep, eo };
}
function invertMoves(ms) {
  return ms.slice().reverse().map((m) => ((m / 3) | 0) * 3 + (m % 3 === 1 ? 1 : 2 - (m % 3)));
}
function cubieToStickers(c) {
  const out = [];
  for (let i = 0; i < 8; i++) {
    const j = c.cp[i];
    for (let k = 0; k < 3; k++) out.push({ p: CPOS[i], n: CORDER[i][(c.co[i] + k) % 3], c: faceOfNormal(CORDER[j][k]) });
  }
  for (let i = 0; i < 12; i++) {
    const p = EPOS[i], j = c.ep[i], q = EPOS[j];
    const pa = p[1] !== 0 ? 1 : 2;
    const pn = [0, 0, 0]; pn[pa] = p[pa];
    const oa = pa === 1 ? (p[0] !== 0 ? 0 : 2) : 0;
    const on = [0, 0, 0]; on[oa] = p[oa];
    const pc = q[1] !== 0 ? (q[1] === 1 ? 'U' : 'D') : (q[2] === 1 ? 'F' : 'B');
    const cols = [];
    for (let a = 0; a < 3; a++) if (q[a] !== 0) { const n = [0, 0, 0]; n[a] = q[a]; cols.push(faceOfNormal(n)); }
    const other = cols[0] === pc ? cols[1] : cols[0];
    if (c.eo[i] === 0) { out.push({ p, n: pn, c: pc }, { p, n: on, c: other }); }
    else { out.push({ p, n: on, c: pc }, { p, n: pn, c: other }); }
  }
  return out;
}
// Whole-cube rotations taking the U/D axis to the R/L and F/B axes:
// solving a rotated cube searches a different two-phase decomposition.
const ROTS = [
  (v) => [v[1], -v[0], v[2]],
  (v) => [v[0], v[2], -v[1]],
];
function rotateCubie(c, rot) {
  const fmap = {};
  for (let f = 0; f < 6; f++) fmap[FACES[f]] = faceOfNormal(rot(FNORM[f]));
  const stickers = cubieToStickers(c).map((s) => ({ p: rot(s.p), n: rot(s.n), c: fmap[s.c] }));
  const invFace = {};
  for (let f = 0; f < 6; f++) invFace[fmap[FACES[f]]] = f;
  return { cubie: deriveCubie(stickers), mapBack: (ms) => ms.map((m) => invFace[FACES[(m / 3) | 0]] * 3 + (m % 3)) };
}
function solveFrame(cubie, budget, best, d1Start = 0, d1Max = 12) {
  nodes = 0; nodeLimit = budget; aborted = false;
  let bestSol = null;
  if (best === Infinity) {
    const q = quickSolve(cubie);
    if (q === null) return { best, bestSol, used: nodes };
    best = q.length; bestSol = q;
  }
  const r = improve(cubie, best, bestSol, d1Start, d1Max);
  return { best: r.best, bestSol: r.bestSol, used: nodes };
}
function solveCube(cubie) {
  if (isSolved(cubie)) return [];
  let best = Infinity, bestSol = null;
  const frames = [];
  frames.push({ c: cubie, map: (ms) => ms, w: 4 });
  frames.push({ c: inverseCubie(cubie), map: invertMoves, w: 2 });
  for (const rot of ROTS) {
    const r = rotateCubie(cubie, rot);
    frames.push({ c: r.cubie, map: r.mapBack, w: 1.2 });
    frames.push({ c: inverseCubie(r.cubie), map: (ms) => r.mapBack(invertMoves(ms)), w: 1.2 });
  }
  let pool = NODE_BUDGET;
  for (let i = 0; i < frames.length && pool > 0 && best > 14; i++) {
    let wsum = 0; for (let j = i; j < frames.length; j++) wsum += frames[j].w;
    const budget = Math.floor(pool * frames[i].w / wsum);
    const r = solveFrame(frames[i].c, budget, best);
    pool -= r.used;
    if (r.bestSol !== null) {
      const mapped = simplify(frames[i].map(r.bestSol));
      if (mapped.length < best && isSolved(applyMoves(cubie, mapped))) { best = mapped.length; bestSol = mapped; }
    }
  }
  if (bestSol === null || !isSolved(applyMoves(cubie, bestSol))) {
    // Fallback: unbounded quick solve (should not happen).
    nodes = 0; nodeLimit = Infinity; aborted = false;
    const s2 = quickSolve(cubie);
    return s2 !== null && isSolved(applyMoves(cubie, s2)) ? s2 : [];
  }
  return bestSol;
}

const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------- I/O ----------
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
for (const id of readdirSync(I).sort()) {
  let text;
  try { text = readFileSync(join(I, id, 'cube.txt'), 'utf8'); } catch { continue; }
  const cubie = parseFacelets(text);
  const sol = cubie === null ? [] : solveCube(cubie);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), sol.map(moveName).join(' ') + '\n');
}
