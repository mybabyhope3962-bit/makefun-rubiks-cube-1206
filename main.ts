// Rubik's Cube solver: Kociemba-style two-phase search written from scratch.
//
// Model: the 54 facelets are placed in 3D (position + outward normal). A face
// turn is a geometric rotation of one layer, which yields the facelet
// permutations; cubie permutations/orientations are extracted from those.
// Phase 1 drives (corner twist, edge flip, UD-slice occupancy) to the
// subgroup G1 = <U,D,R2,F2,L2,B2>; phase 2 solves inside G1. Both phases use
// depth-first search over coordinate move tables with BFS pruning tables
// generated at start-up. Phase-1 solutions are enumerated level by level in
// order of increasing length; the G1 endpoints of a level are collected and
// tried in order of increasing phase-2 lower bound, each with a bounded
// phase-2 search, which steadily shortens the answer. The search runs in six
// frames (three choices of UD axis, each for the cube and its inverse) under
// a fixed node budget, so the output is fully deterministic: no clock, no
// randomness, work is budgeted by node count only.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- facelets
const FACES = 'URFDLB';
// Facelet geometry: for face f, facelet (r,c) has position/normal below.
// Layout follows Kociemba's net (U up for R,F,L,B; F at the bottom of U's
// picture and at the top of D's).
const fPos = [];
const fNor = [];
{
  const defs = [
    (r, c) => [[c - 1, 1, r - 1], [0, 1, 0]],   // U: rows z=-1..1, cols x=-1..1
    (r, c) => [[1, 1 - r, 1 - c], [1, 0, 0]],   // R: rows y=1..-1, cols z=1..-1
    (r, c) => [[c - 1, 1 - r, 1], [0, 0, 1]],   // F: rows y=1..-1, cols x=-1..1
    (r, c) => [[c - 1, -1, 1 - r], [0, -1, 0]], // D: rows z=1..-1, cols x=-1..1
    (r, c) => [[-1, 1 - r, c - 1], [-1, 0, 0]], // L: rows y=1..-1, cols z=-1..1
    (r, c) => [[1 - c, 1 - r, -1], [0, 0, -1]], // B: rows y=1..-1, cols x=1..-1
  ];
  for (let f = 0; f < 6; f++)
    for (let r = 0; r < 3; r++)
      for (let c = 0; c < 3; c++) {
        const [p, n] = defs[f](r, c);
        fPos.push(p);
        fNor.push(n);
      }
}
const fIndex = new Map();
for (let i = 0; i < 54; i++) fIndex.set(fPos[i].join(',') + '|' + fNor[i].join(','), i);

// Rotate vector v by 90 degrees about axis a (0=x,1=y,2=z); dir=+1 right-hand
// rule positive, dir=-1 negative.
function rotVec(v, a, dir) {
  const [x, y, z] = v;
  if (a === 0) return dir > 0 ? [x, -z, y] : [x, z, -y];
  if (a === 1) return dir > 0 ? [z, y, -x] : [-z, y, x];
  return dir > 0 ? [-y, x, z] : [y, -x, z];
}
const faceAxis = [1, 0, 2, 1, 0, 2];
const faceSign = [1, 1, 1, -1, -1, -1];
// Permutation rotating layer pos[axis]==sign by dir quarter turns, `times`
// times; perm[src] = dest. sign=0 rotates every facelet (whole cube).
function rotPerm(axis, sign, dir, times) {
  const perm = new Int32Array(54);
  for (let i = 0; i < 54; i++) {
    let p = fPos[i];
    let n = fNor[i];
    if (sign === 0 || p[axis] === sign) {
      for (let k = 0; k < times; k++) {
        p = rotVec(p, axis, dir);
        n = rotVec(n, axis, dir);
      }
    }
    perm[i] = fIndex.get(p.join(',') + '|' + n.join(','));
  }
  return perm;
}
function applyPerm(colors, perm) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[perm[i]] = colors[i];
  return out;
}

// Move m = face*3 + power (0 clockwise, 1 half, 2 counter-clockwise).
// Clockwise seen from outside = -90 deg about the outward normal.
const movePerms = [];
for (let f = 0; f < 6; f++)
  for (let p = 0; p < 3; p++) movePerms.push(rotPerm(faceAxis[f], faceSign[f], -faceSign[f], p + 1));

// ------------------------------------------------------------------ cubies
const fl = (face, n) => 9 * FACES.indexOf(face) + n - 1;
// Corner positions URF,UFL,ULB,UBR,DFR,DLF,DBL,DRB; facelets cyclic from U/D.
const CORNER_FL = [
  [fl('U', 9), fl('R', 1), fl('F', 3)], [fl('U', 7), fl('F', 1), fl('L', 3)],
  [fl('U', 1), fl('L', 1), fl('B', 3)], [fl('U', 3), fl('B', 1), fl('R', 3)],
  [fl('D', 3), fl('F', 9), fl('R', 7)], [fl('D', 1), fl('L', 9), fl('F', 7)],
  [fl('D', 7), fl('B', 9), fl('L', 7)], [fl('D', 9), fl('R', 9), fl('B', 7)],
];
// Edge positions UR,UF,UL,UB,DR,DF,DL,DB,FR,FL,BL,BR; first facelet primary.
const EDGE_FL = [
  [fl('U', 6), fl('R', 2)], [fl('U', 8), fl('F', 2)], [fl('U', 4), fl('L', 2)], [fl('U', 2), fl('B', 2)],
  [fl('D', 6), fl('R', 8)], [fl('D', 2), fl('F', 8)], [fl('D', 4), fl('L', 8)], [fl('D', 8), fl('B', 8)],
  [fl('F', 6), fl('R', 4)], [fl('F', 4), fl('L', 6)], [fl('B', 6), fl('L', 4)], [fl('B', 4), fl('R', 6)],
];
const CORNER_COL = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COL = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];
const cornerId = new Map();
CORNER_COL.forEach((s, i) => {
  for (let k = 0; k < 3; k++) cornerId.set(s[k] + s[(k + 1) % 3] + s[(k + 2) % 3], i);
});
const edgeId = new Map();
EDGE_COL.forEach((s, i) => edgeId.set(s, i));

function cubieFromColors(col) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const t = CORNER_FL[i];
    let o = 0;
    while (col[t[o]] !== 'U' && col[t[o]] !== 'D') o++;
    cp[i] = cornerId.get(col[t[o]] + col[t[(o + 1) % 3]] + col[t[(o + 2) % 3]]);
    co[i] = o;
  }
  for (let i = 0; i < 12; i++) {
    const a = col[EDGE_FL[i][0]], b = col[EDGE_FL[i][1]];
    const j = edgeId.get(a + b);
    if (j !== undefined) { ep[i] = j; eo[i] = 0; }
    else { ep[i] = edgeId.get(b + a); eo[i] = 1; }
  }
  return { cp, co, ep, eo };
}
function colorsFromCubie(c) {
  const out = new Array(54);
  for (let f = 0; f < 6; f++) out[9 * f + 4] = FACES[f];
  for (let i = 0; i < 8; i++)
    for (let n = 0; n < 3; n++) out[CORNER_FL[i][(n + c.co[i]) % 3]] = CORNER_COL[c.cp[i]][n];
  for (let i = 0; i < 12; i++)
    for (let n = 0; n < 2; n++) out[EDGE_FL[i][(n + c.eo[i]) % 2]] = EDGE_COL[c.ep[i]][n];
  return out;
}
const solvedColors = [];
for (let f = 0; f < 6; f++) for (let k = 0; k < 9; k++) solvedColors.push(FACES[f]);

// Cubie move tables in flat typed arrays: applying move m to state c gives
// cp'[i] = cp[MCcp[m*8+i]], co'[i] = (co[MCcp[m*8+i]] + MCco[m*8+i]) % 3, ...
const MCcp = new Int32Array(18 * 8), MCco = new Int32Array(18 * 8);
const MCep = new Int32Array(18 * 12), MCeo = new Int32Array(18 * 12);
movePerms.forEach((p, m) => {
  const c = cubieFromColors(applyPerm(solvedColors, p));
  for (let i = 0; i < 8; i++) { MCcp[m * 8 + i] = c.cp[i]; MCco[m * 8 + i] = c.co[i]; }
  for (let i = 0; i < 12; i++) { MCep[m * 12 + i] = c.ep[i]; MCeo[m * 12 + i] = c.eo[i]; }
});
function applyMoveArr(cp, co, ep, eo, m, ncp, nco, nep, neo) {
  const cb = m * 8, eb = m * 12;
  for (let i = 0; i < 8; i++) { const s = MCcp[cb + i]; ncp[i] = cp[s]; nco[i] = (co[s] + MCco[cb + i]) % 3; }
  for (let i = 0; i < 12; i++) { const s = MCep[eb + i]; nep[i] = ep[s]; neo[i] = (eo[s] + MCeo[eb + i]) & 1; }
}
function cubieArrays(c) {
  return [Int32Array.from(c.cp), Int32Array.from(c.co), Int32Array.from(c.ep), Int32Array.from(c.eo)];
}
function isSolvedArr(cp, co, ep, eo) {
  for (let i = 0; i < 8; i++) if (cp[i] !== i || co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (ep[i] !== i || eo[i] !== 0) return false;
  return true;
}
function inverseCubie(c) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[c.cp[i]] = i; co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[c.ep[i]] = i; eo[c.ep[i]] = c.eo[i]; }
  return { cp, co, ep, eo };
}

// ------------------------------------------------------------- coordinates
const POW3 = [1, 3, 9, 27, 81, 243, 729];
function twistOf(co) { let t = 0; for (let i = 0; i < 7; i++) t += co[i] * POW3[i]; return t; }
function flipOf(eo) { let t = 0; for (let i = 0; i < 11; i++) t += eo[i] << i; return t; }
const BINOM = [];
for (let n = 0; n <= 12; n++) { BINOM.push(new Array(13).fill(0)); BINOM[n][0] = 1; for (let k = 1; k <= n; k++) BINOM[n][k] = BINOM[n - 1][k - 1] + BINOM[n - 1][k]; }
function sliceOf(ep) {
  let a = -1, b = -1, c = -1, d = -1;
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) { a = b; b = c; c = d; d = i; }
  return BINOM[d][4] + BINOM[c][3] + BINOM[b][2] + BINOM[a][1];
}
const SLICE_SOLVED = 494;
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
function rankArr(arr, off, n) {
  let r = 0;
  for (let i = 0; i < n; i++) {
    let cnt = 0;
    const v = arr[off + i];
    for (let j = i + 1; j < n; j++) if (arr[off + j] < v) cnt++;
    r += cnt * FACT[n - 1 - i];
  }
  return r;
}
function permUnrank(r, n) {
  const p = new Array(n);
  const used = new Array(n).fill(false);
  for (let i = 0; i < n; i++) {
    let k = (r / FACT[n - 1 - i]) | 0;
    r -= k * FACT[n - 1 - i];
    for (let v = 0; v < n; v++) if (!used[v]) { if (k === 0) { p[i] = v; used[v] = true; break; } k--; }
  }
  return p;
}
function slicePositions(rank) {
  const pos = [];
  let r = rank;
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (BINOM[p + 1][k] <= r) p++;
    pos.push(p);
    r -= BINOM[p][k];
  }
  return pos.reverse();
}

const P2MOVES = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16]; // U U2 U' D D2 D' R2 F2 L2 B2
const P2FACE = P2MOVES.map((m) => (m / 3) | 0);
// Allowed phase-2 move indices by previous face (-1 encoded as 6).
const P2ALLOWED = [];
for (let pf = 0; pf < 7; pf++) {
  const list = [];
  for (let mi = 0; mi < 10; mi++) {
    const f = P2FACE[mi];
    if (pf < 6 && f === pf) continue;
    if (pf < 6 && (f % 3) === (pf % 3) && f < 3) continue;
    list.push(mi);
  }
  P2ALLOWED.push(Int32Array.from(list));
}
// Allowed phase-1 moves by previous face (-1 encoded as 6).
const P1ALLOWED = [];
for (let pf = 0; pf < 7; pf++) {
  const list = [];
  for (let m = 0; m < 18; m++) {
    const f = (m / 3) | 0;
    if (pf < 6 && f === pf) continue;
    if (pf < 6 && (f % 3) === (pf % 3) && f < 3) continue;
    list.push(m);
  }
  P1ALLOWED.push(Int32Array.from(list));
}

const twistMove = new Uint16Array(2187 * 18);
const flipMove = new Uint16Array(2048 * 18);
const sliceMove = new Uint16Array(495 * 18);
const cpMove = new Uint16Array(40320 * 10);
const epMove = new Uint16Array(40320 * 10);
const spMove = new Uint16Array(24 * 10);
{
  const cp = new Int32Array(8), co = new Int32Array(8), ep = new Int32Array(12), eo = new Int32Array(12);
  const ncp = new Int32Array(8), nco = new Int32Array(8), nep = new Int32Array(12), neo = new Int32Array(12);
  const ident = () => {
    for (let i = 0; i < 8; i++) { cp[i] = i; co[i] = 0; }
    for (let i = 0; i < 12; i++) { ep[i] = i; eo[i] = 0; }
  };
  const spTmp = new Int32Array(4);
  for (let t = 0; t < 2187; t++) {
    ident(); let x = t, sum = 0;
    for (let i = 0; i < 7; i++) { co[i] = x % 3; sum += co[i]; x = (x / 3) | 0; }
    co[7] = (3 - (sum % 3)) % 3;
    for (let m = 0; m < 18; m++) { applyMoveArr(cp, co, ep, eo, m, ncp, nco, nep, neo); twistMove[t * 18 + m] = twistOf(nco); }
  }
  for (let t = 0; t < 2048; t++) {
    ident(); let sum = 0;
    for (let i = 0; i < 11; i++) { eo[i] = (t >> i) & 1; sum += eo[i]; }
    eo[11] = sum & 1;
    for (let m = 0; m < 18; m++) { applyMoveArr(cp, co, ep, eo, m, ncp, nco, nep, neo); flipMove[t * 18 + m] = flipOf(neo); }
  }
  for (let t = 0; t < 495; t++) {
    ident();
    const pos = slicePositions(t);
    const inSlice = new Set(pos);
    let s = 8, u = 0;
    for (let i = 0; i < 12; i++) ep[i] = inSlice.has(i) ? s++ : u++;
    for (let m = 0; m < 18; m++) { applyMoveArr(cp, co, ep, eo, m, ncp, nco, nep, neo); sliceMove[t * 18 + m] = sliceOf(nep); }
  }
  for (let t = 0; t < 40320; t++) {
    ident(); const p = permUnrank(t, 8);
    for (let i = 0; i < 8; i++) cp[i] = p[i];
    for (let mi = 0; mi < 10; mi++) { applyMoveArr(cp, co, ep, eo, P2MOVES[mi], ncp, nco, nep, neo); cpMove[t * 10 + mi] = rankArr(ncp, 0, 8); }
  }
  for (let t = 0; t < 40320; t++) {
    ident(); const p = permUnrank(t, 8);
    for (let i = 0; i < 8; i++) ep[i] = p[i];
    for (let mi = 0; mi < 10; mi++) { applyMoveArr(cp, co, ep, eo, P2MOVES[mi], ncp, nco, nep, neo); epMove[t * 10 + mi] = rankArr(nep, 0, 8); }
  }
  for (let t = 0; t < 24; t++) {
    ident(); const p = permUnrank(t, 4);
    for (let i = 0; i < 4; i++) ep[8 + i] = p[i] + 8;
    for (let mi = 0; mi < 10; mi++) {
      applyMoveArr(cp, co, ep, eo, P2MOVES[mi], ncp, nco, nep, neo);
      for (let i = 0; i < 4; i++) spTmp[i] = nep[8 + i] - 8;
      spMove[t * 10 + mi] = rankArr(spTmp, 0, 4);
    }
  }
}

// ---------------------------------------------------------- pruning tables
function bfsPrune(nA, nB, moveA, moveB, nMoves, startA, startB) {
  const dist = new Uint8Array(nA * nB).fill(255);
  const q = new Int32Array(nA * nB);
  let qh = 0, qt = 0;
  const s = startA * nB + startB;
  dist[s] = 0; q[qt++] = s;
  while (qh < qt) {
    const cur = q[qh++];
    const d = dist[cur] + 1;
    const a = (cur / nB) | 0, b = cur - a * nB;
    const ab = a * nMoves, bb = b * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const ni = moveA[ab + m] * nB + moveB[bb + m];
      if (dist[ni] === 255) { dist[ni] = d; q[qt++] = ni; }
    }
  }
  return dist;
}
const pruneTS = bfsPrune(2187, 495, twistMove, sliceMove, 18, 0, SLICE_SOLVED);
const pruneFS = bfsPrune(2048, 495, flipMove, sliceMove, 18, 0, SLICE_SOLVED);
const pruneTF = bfsPrune(2187, 2048, twistMove, flipMove, 18, 0, 0);
const pruneCPSP = bfsPrune(40320, 24, cpMove, spMove, 10, 0, 0);
const pruneEPSP = bfsPrune(40320, 24, epMove, spMove, 10, 0, 0);

// Phase-2 pattern database: exact phase-2 distances for every G1 state
// within PDB_R moves of solved, in an open-addressing hash table keyed by
// (cornerPerm * 40320 + edgePerm, slicePerm). Each entry also stores a
// phase-2 move that steps one move closer to solved, so a phase-2 search
// that reaches the ball can finish by walking the stored moves.
const PDB_R = 8;
const PDB_BITS = 24;
const PDB_SIZE = 1 << PDB_BITS;
const PDB_MASK = PDB_SIZE - 1;
const pdbKey = new Int32Array(PDB_SIZE).fill(-1);
const pdbSp = new Uint8Array(PDB_SIZE);
const pdbDist = new Uint8Array(PDB_SIZE);
const pdbMove = new Uint8Array(PDB_SIZE);
const P2INV = [2, 1, 0, 5, 4, 3, 6, 7, 8, 9]; // inverse of each P2MOVES entry
function pdbSlot(keyA, sp) {
  let h = (Math.imul(keyA, 2654435761) ^ Math.imul(sp + 1, 40503)) & PDB_MASK;
  while (true) {
    const k = pdbKey[h];
    if (k === -1 || (k === keyA && pdbSp[h] === sp)) return h;
    h = (h + 1) & PDB_MASK;
  }
}
{
  let frontierA = new Int32Array(1024);
  let frontierSp = new Uint8Array(1024);
  let fCount = 0;
  const pushF = (a, sp) => {
    if (fCount === frontierA.length) {
      const na = new Int32Array(frontierA.length * 2); na.set(frontierA); frontierA = na;
      const ns = new Uint8Array(frontierSp.length * 2); ns.set(frontierSp); frontierSp = ns;
    }
    frontierA[fCount] = a; frontierSp[fCount] = sp; fCount++;
  };
  const s0 = pdbSlot(0, 0);
  pdbKey[s0] = 0; pdbSp[s0] = 0; pdbDist[s0] = 0;
  pushF(0, 0);
  for (let d = 1; d <= PDB_R; d++) {
    const curA = frontierA, curSp = frontierSp, curN = fCount;
    frontierA = new Int32Array(Math.max(1024, curN * 4));
    frontierSp = new Uint8Array(Math.max(1024, curN * 4));
    fCount = 0;
    for (let i = 0; i < curN; i++) {
      const keyA = curA[i], sp = curSp[i];
      const cp = (keyA / 40320) | 0, ep = keyA - cp * 40320;
      const cpb = cp * 10, epb = ep * 10, spb = sp * 10;
      for (let mi = 0; mi < 10; mi++) {
        const ncp = cpMove[cpb + mi], nep = epMove[epb + mi], nsp = spMove[spb + mi];
        const nKeyA = ncp * 40320 + nep;
        const slot = pdbSlot(nKeyA, nsp);
        if (pdbKey[slot] === -1) {
          pdbKey[slot] = nKeyA; pdbSp[slot] = nsp; pdbDist[slot] = d; pdbMove[slot] = P2INV[mi];
          pushF(nKeyA, nsp);
        }
      }
    }
  }
}
// Exact phase-2 distance of (cp,ep,sp) when inside the ball, else -1.
function pdbLookup(cp, ep, sp) {
  const slot = pdbSlot(cp * 40320 + ep, sp);
  return pdbKey[slot] === -1 ? -1 : pdbDist[slot];
}

// ------------------------------------------------------------------- frames
// Rotation frames: identity, RL axis -> UD (rotate about z by +90), FB axis
// -> UD (rotate about x by -90). frameFaceMap[r][f'] = original face turned
// by a move on face f' of the rotated cube.
const frameRots = [null, rotPerm(2, 0, 1, 1), rotPerm(0, 0, -1, 1)];
const frameFaceMap = frameRots.map((perm) => {
  const map = new Array(6);
  for (let f = 0; f < 6; f++) {
    if (!perm) { map[f] = f; continue; }
    const center = 9 * f + 4;
    let src = -1;
    for (let i = 0; i < 54; i++) if (perm[i] === center) { src = i; break; }
    map[f] = (src / 9) | 0;
  }
  return map;
});

// ------------------------------------------------------------------- search
let budget = 0;       // nodes left for the current cube
let bestLen = 99;     // best total length found (original frame)
let bestSeq = null;   // best move sequence (original frame)
const p1seq = new Int32Array(32);
const p2seq = new Int32Array(32);
let frameArr = null;  // cubie arrays of the current frame
let frameFace = null; // face map of the current frame
let frameInv = false; // current frame solves the inverse cube
let origArr = null;
let found2 = -1;      // depth at which dfs2 last found the solved state

const A = [new Int32Array(8), new Int32Array(8), new Int32Array(12), new Int32Array(12)];
const B = [new Int32Array(8), new Int32Array(8), new Int32Array(12), new Int32Array(12)];

// Apply seq[0..len-1] to cubie arrays src; returns the scratch set holding
// the result (A or B).
function applySeq(src, seq, len) {
  let cur = A, nxt = B;
  cur[0].set(src[0]); cur[1].set(src[1]); cur[2].set(src[2]); cur[3].set(src[3]);
  for (let i = 0; i < len; i++) {
    applyMoveArr(cur[0], cur[1], cur[2], cur[3], seq[i], nxt[0], nxt[1], nxt[2], nxt[3]);
    const t = cur; cur = nxt; nxt = t;
  }
  return cur;
}

// Merge adjacent turns of the same face (looking past commuting
// opposite-face turns), shortening the sequence where possible.
function simplifySeq(seq) {
  const out = [];
  for (const m of seq) {
    const f = (m / 3) | 0;
    let q = (m % 3) + 1; // quarter turns: 1, 2 or 3
    // find a same-face turn to merge with, scanning past opposite-face turns
    let idx = out.length - 1;
    while (idx >= 0 && ((out[idx] / 3) | 0) % 3 === f % 3 && ((out[idx] / 3) | 0) !== f) idx--;
    if (idx >= 0 && ((out[idx] / 3) | 0) === f) {
      q = (q + (out[idx] % 3) + 1) % 4;
      out.splice(idx, 1);
      if (q === 0) continue;
      out.push(f * 3 + (q - 1));
    } else {
      out.push(m);
    }
  }
  return out;
}

function acceptSolution(len1, len2) {
  const raw = [];
  for (let i = 0; i < len1; i++) raw.push(frameFace[(p1seq[i] / 3) | 0] * 3 + (p1seq[i] % 3));
  for (let i = 0; i < len2; i++) raw.push(frameFace[(p2seq[i] / 3) | 0] * 3 + (p2seq[i] % 3));
  if (frameInv) {
    raw.reverse();
    for (let i = 0; i < raw.length; i++) raw[i] = ((raw[i] / 3) | 0) * 3 + (2 - (raw[i] % 3));
  }
  const seq = simplifySeq(raw);
  if (seq.length >= bestLen) return;
  const end = applySeq(origArr, seq, seq.length);
  if (!isSolvedArr(end[0], end[1], end[2], end[3])) return;
  bestLen = seq.length;
  bestSeq = seq;
}

// Per-depth candidate buffers for phase 2 (counting sort by child heuristic).
const MAXD = 32;
const c2mi = [], c2h = [], c2cp = [], c2ep = [], c2sp = [], c2ord = [];
for (let d = 0; d < MAXD; d++) {
  c2mi.push(new Int32Array(10)); c2h.push(new Int32Array(10));
  c2cp.push(new Int32Array(10)); c2ep.push(new Int32Array(10)); c2sp.push(new Int32Array(10));
  c2ord.push(new Int32Array(10));
}
const buckets2 = new Int32Array(64);
// Walk the PDB's stored moves from (cp,ep,sp) to solved, writing them into
// p2seq from `depth` on. Returns the total length.
function pdbFinish(cp, ep, sp, depth) {
  let d = depth;
  while (cp !== 0 || ep !== 0 || sp !== 0) {
    const slot = pdbSlot(cp * 40320 + ep, sp);
    const mi = pdbMove[slot];
    p2seq[d++] = P2MOVES[mi];
    cp = cpMove[cp * 10 + mi]; ep = epMove[ep * 10 + mi]; sp = spMove[sp * 10 + mi];
  }
  return d;
}
function dfs2(cp, ep, sp, pd, depth, lim, prevFace) {
  if (--budget < 0) return false;
  if (pd >= 0) {
    if (depth + pd > lim) return false;
    found2 = pdbFinish(cp, ep, sp, depth);
    return true;
  }
  if (depth + PDB_R + 1 > lim) return false;
  const d1 = depth + 1;
  const miA = c2mi[depth], hA = c2h[depth], cpA = c2cp[depth], epA = c2ep[depth], spA = c2sp[depth], ordA = c2ord[depth];
  let nc = 0;
  let maxH = 0;
  const cpb = cp * 10, epb = ep * 10, spb = sp * 10;
  const allowed = P2ALLOWED[prevFace < 0 ? 6 : prevFace];
  for (let ai = 0; ai < allowed.length; ai++) {
    const mi = allowed[ai];
    const ncp = cpMove[cpb + mi], nep = epMove[epb + mi], nsp = spMove[spb + mi];
    const npd = pdbLookup(ncp, nep, nsp);
    let h;
    if (npd >= 0) h = npd;
    else {
      const h1v = pruneCPSP[ncp * 24 + nsp], h2v = pruneEPSP[nep * 24 + nsp];
      h = h1v > h2v ? h1v : h2v;
      if (h < PDB_R + 1) h = PDB_R + 1;
    }
    if (d1 + h > lim) continue;
    miA[nc] = mi; hA[nc] = h; cpA[nc] = ncp; epA[nc] = nep; spA[nc] = nsp;
    if (h > maxH) maxH = h;
    nc++;
  }
  // counting sort candidate indices by h
  buckets2.fill(0, 0, maxH + 1);
  for (let k = 0; k < nc; k++) buckets2[hA[k]]++;
  let s = 0;
  for (let b = 0; b <= maxH; b++) { const t = buckets2[b]; buckets2[b] = s; s += t; }
  for (let k = 0; k < nc; k++) ordA[buckets2[hA[k]]++] = k;
  for (let oi = 0; oi < nc; oi++) {
    const k = ordA[oi];
    p2seq[depth] = P2MOVES[miA[k]];
    if (dfs2(cpA[k], epA[k], spA[k], hA[k] <= PDB_R ? hA[k] : -1, d1, lim, P2FACE[miA[k]])) return true;
    if (budget < 0) return false;
  }
  return false;
}
const P2CAP = 20000;
// Phase-2 IDA* bounded by maxLen with a per-endpoint node cap: endpoints
// whose optimality proof would eat the whole budget are abandoned, and the
// search moves on to the next endpoint. Returns the optimal length found,
// or -1.
function phase2Search(cp0, ep0, sp0, maxLen) {
  const pd = pdbLookup(cp0, ep0, sp0);
  if (pd >= 0) {
    if (pd > maxLen) return -1;
    return pdbFinish(cp0, ep0, sp0, 0);
  }
  const h1v = pruneCPSP[cp0 * 24 + sp0], h2v = pruneEPSP[ep0 * 24 + sp0];
  let h = h1v > h2v ? h1v : h2v;
  if (h < PDB_R + 1) h = PDB_R + 1;
  if (h > maxLen) return -1;
  const capStart = budget;
  for (let lim = h; lim <= maxLen; lim++) {
    if (dfs2(cp0, ep0, sp0, -1, 0, lim, -1)) return found2;
    if (budget < 0 || capStart - budget > P2CAP) return -1;
  }
  return -1;
}

// Endpoint pool for one phase-1 level: sequences, phase-2 coords, h2 values.
const EPMAX = 262144;
const epSeqPool = new Int32Array(EPMAX * 32);
const epCoord = new Int32Array(EPMAX * 3);
const epH2 = new Uint8Array(EPMAX);
let epCount = 0;
let epDepth = 0;
const spTmp = new Int32Array(4);

function collectEndpoint(depth) {
  const end = applySeq(frameArr, p1seq, depth);
  const cp = rankArr(end[0], 0, 8);
  const ep = rankArr(end[2], 0, 8);
  for (let i = 0; i < 4; i++) spTmp[i] = end[2][8 + i] - 8;
  const sp = rankArr(spTmp, 0, 4);
  const pd = pdbLookup(cp, ep, sp);
  let h;
  if (pd >= 0) h = pd;
  else {
    const h1v = pruneCPSP[cp * 24 + sp], h2v = pruneEPSP[ep * 24 + sp];
    h = h1v > h2v ? h1v : h2v;
    if (h < PDB_R + 1) h = PDB_R + 1;
  }
  if (depth + h >= bestLen) return;
  if (epCount >= EPMAX) processEndpoints();
  const base = epCount * 32;
  for (let i = 0; i < depth; i++) epSeqPool[base + i] = p1seq[i];
  epCoord[epCount * 3] = cp; epCoord[epCount * 3 + 1] = ep; epCoord[epCount * 3 + 2] = sp;
  epH2[epCount] = h;
  epCount++;
}
// Try collected endpoints in order of increasing h2 (counting sort).
function processEndpoints() {
  if (epCount === 0) return;
  const buckets = new Int32Array(64);
  for (let i = 0; i < epCount; i++) buckets[epH2[i]]++;
  let sum = 0;
  for (let b = 0; b < 64; b++) { const t = buckets[b]; buckets[b] = sum; sum += t; }
  const order = new Int32Array(epCount);
  for (let i = 0; i < epCount; i++) order[buckets[epH2[i]]++] = i;
  for (let oi = 0; oi < epCount; oi++) {
    const i = order[oi];
    if (epDepth + epH2[i] >= bestLen) break; // sorted: later ones are no better
    const maxLen2 = bestLen - 1 - epDepth;
    const len2 = phase2Search(epCoord[i * 3], epCoord[i * 3 + 1], epCoord[i * 3 + 2], maxLen2);
    if (len2 >= 0) {
      const base = i * 32;
      for (let k = 0; k < epDepth; k++) p1seq[k] = epSeqPool[base + k];
      acceptSolution(epDepth, len2);
    }
  }
  epCount = 0;
}

// Phase-1 search as an explicit-stack DFS so a level can pause when the
// node budget runs out and resume later without re-exploring. Each frame
// owns its stack and per-depth candidate buffers. G1 states are endpoints:
// phase-1 moves are not expanded past G1 (first-arrival endpoints only, as
// in Kociemba's algorithm); longer phase-1 solutions come from deeper
// levels.
function startLevel(fr, limit) {
  fr.level = limit;
  fr.sp = 1;
  fr.stTw[0] = fr.tw; fr.stFl[0] = fr.flp; fr.stSl[0] = fr.sl;
  fr.stH[0] = fr.h0; fr.stPf[0] = -1; fr.stNc[0] = -1; fr.stK[0] = 0;
}
// Run the frame's current level until it completes (returns true) or the
// budget is spent (returns false, stack preserved for the next call).
function runLevel(fr) {
  const limit = fr.level;
  const stTw = fr.stTw, stFl = fr.stFl, stSl = fr.stSl, stH = fr.stH;
  const stPf = fr.stPf, stNc = fr.stNc, stK = fr.stK;
  while (fr.sp > 0) {
    const depth = fr.sp - 1;
    if (stNc[depth] < 0) {
      if (--budget < 0) return false;
      const h = stH[depth];
      if (h === 0) {
        if (depth === limit) collectEndpoint(depth);
        fr.sp--;
        continue;
      }
      if (depth === limit) { fr.sp--; continue; }
      const d1 = depth + 1;
      const mA = fr.bufM[depth], hA = fr.bufH[depth], twA = fr.bufTw[depth], flA = fr.bufFl[depth], slA = fr.bufSl[depth];
      let nc = 0;
      const twb = stTw[depth] * 18, flb = stFl[depth] * 18, slb = stSl[depth] * 18;
      const allowed = P1ALLOWED[stPf[depth] < 0 ? 6 : stPf[depth]];
      for (let ai = 0; ai < allowed.length; ai++) {
        const m = allowed[ai];
        const ntw = twistMove[twb + m], nfl = flipMove[flb + m], nsl = sliceMove[slb + m];
        let nh = pruneTS[ntw * 495 + nsl];
        const nhf = pruneFS[nfl * 495 + nsl]; if (nhf > nh) nh = nhf;
        const nht = pruneTF[ntw * 2048 + nfl]; if (nht > nh) nh = nht;
        if (d1 + nh > limit) continue;
        mA[nc] = m; hA[nc] = nh; twA[nc] = ntw; flA[nc] = nfl; slA[nc] = nsl;
        nc++;
      }
      stNc[depth] = nc;
      stK[depth] = 0;
    }
    if (stK[depth] < stNc[depth]) {
      const k = stK[depth]++;
      const m = fr.bufM[depth][k];
      p1seq[depth] = m;
      const nd = depth + 1;
      stTw[nd] = fr.bufTw[depth][k]; stFl[nd] = fr.bufFl[depth][k]; stSl[nd] = fr.bufSl[depth][k];
      stH[nd] = fr.bufH[depth][k]; stPf[nd] = (m / 3) | 0; stNc[nd] = -1; stK[nd] = 0;
      fr.sp++;
    } else {
      fr.sp--;
    }
  }
  return true;
}

// A resumable solver for one cube: run(budget) advances the six frames'
// phase-1 levels round-robin until the node budget is spent or every frame
// is exhausted. State persists across run() calls so the main loop can
// share one node budget over the whole set.
function makeSolver(colors) {
  const orig = cubieFromColors(colors);
  const myOrigArr = cubieArrays(orig);
  const solved = isSolvedArr(myOrigArr[0], myOrigArr[1], myOrigArr[2], myOrigArr[3]);
  const inv = inverseCubie(orig);
  const frames = [];
  for (let r = 0; r < 3; r++) {
    const perm = frameRots[r];
    const rot = (cub) => (perm ? cubieFromColors(applyPerm(colorsFromCubie(cub), perm)) : cub);
    frames.push({ arr: cubieArrays(rot(orig)), faceMap: frameFaceMap[r], inv: false, nextLimit: -1, done: false });
    frames.push({ arr: cubieArrays(rot(inv)), faceMap: frameFaceMap[r], inv: true, nextLimit: -1, done: false });
  }
  for (const fr of frames) {
    fr.tw = twistOf(fr.arr[1]); fr.flp = flipOf(fr.arr[3]); fr.sl = sliceOf(fr.arr[2]);
    let h = pruneTS[fr.tw * 495 + fr.sl];
    const hf = pruneFS[fr.flp * 495 + fr.sl]; if (hf > h) h = hf;
    const ht = pruneTF[fr.tw * 2048 + fr.flp]; if (ht > h) h = ht;
    fr.nextLimit = h;
    fr.h0 = h;
    fr.sp = 0;
    fr.level = -1;
    fr.stTw = new Int32Array(MAXD); fr.stFl = new Int32Array(MAXD); fr.stSl = new Int32Array(MAXD);
    fr.stH = new Int32Array(MAXD); fr.stPf = new Int32Array(MAXD);
    fr.stNc = new Int32Array(MAXD); fr.stK = new Int32Array(MAXD);
    fr.bufM = []; fr.bufH = []; fr.bufTw = []; fr.bufFl = []; fr.bufSl = [];
    for (let d = 0; d < MAXD; d++) {
      fr.bufM.push(new Int32Array(18)); fr.bufH.push(new Int32Array(18));
      fr.bufTw.push(new Int32Array(18)); fr.bufFl.push(new Int32Array(18)); fr.bufSl.push(new Int32Array(18));
    }
  }
  const solver = {
    bestLen: solved ? 0 : 99,
    bestSeq: solved ? [] : null,
    done: solved,
    run(nodes) {
      if (solver.done) return;
      origArr = myOrigArr;
      bestLen = solver.bestLen;
      bestSeq = solver.bestSeq;
      budget = nodes;
      let active = true;
      while (active && budget > 0 && bestLen > 14) {
        active = false;
        for (const fr of frames) {
          if (fr.done || budget <= 0 || bestLen <= 14) continue;
          if (fr.sp === 0) {
            if (fr.nextLimit >= bestLen) { fr.done = true; continue; }
            startLevel(fr, fr.nextLimit);
          }
          active = true;
          frameArr = fr.arr; frameFace = fr.faceMap; frameInv = fr.inv;
          epDepth = fr.level;
          const complete = runLevel(fr);
          processEndpoints();
          if (complete) {
            fr.nextLimit++;
            if (fr.nextLimit >= bestLen) fr.done = true;
          }
        }
      }
      solver.bestLen = bestLen;
      solver.bestSeq = bestSeq;
      solver.done = bestLen <= 14 || frames.every((fr) => fr.done);
    },
    finish() {
      if (solver.bestSeq !== null) return solver.bestSeq;
      // Fallback: plain first solution in the identity frame, no budget cap.
      origArr = myOrigArr;
      bestLen = 99;
      bestSeq = null;
      budget = Number.MAX_SAFE_INTEGER;
      const fr = frames[0];
      frameArr = fr.arr; frameFace = fr.faceMap; frameInv = false;
      let limit = fr.h0;
      while (bestSeq === null) {
        epDepth = limit;
        epCount = 0;
        startLevel(fr, limit);
        runLevel(fr);
        processEndpoints();
        limit++;
      }
      solver.bestLen = bestLen;
      solver.bestSeq = bestSeq;
      return bestSeq ?? [];
    },
  };
  return solver;
}

// --------------------------------------------------------------------- main
const IN_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
// One node budget for the whole set: a first pass gives every cube an equal
// share, then the remainder goes in chunks to the cubes whose best solution
// is currently longest.
const TOTAL_NODES = 34000000;
const FIRST_PASS_NODES = 2600000;
const CHUNK_NODES = 1500000;
const ids = readdirSync(IN_DIR).sort();
const solvers = ids.map((id) => makeSolver(readFileSync(join(IN_DIR, id, 'cube.txt'), 'utf8').trim().split('')));
let spent = 0;
for (const s of solvers) { s.run(FIRST_PASS_NODES); spent += FIRST_PASS_NODES; }
while (spent < TOTAL_NODES) {
  let pick = -1;
  for (let i = 0; i < solvers.length; i++) {
    if (solvers[i].done) continue;
    if (pick < 0 || solvers[i].bestLen > solvers[pick].bestLen) pick = i;
  }
  if (pick < 0) break;
  solvers[pick].run(CHUNK_NODES);
  spent += CHUNK_NODES;
}
ids.forEach((id, i) => {
  const seq = solvers[i].finish();
  const dir = join(OUT_DIR, id);
  mkdirSync(dir, { recursive: true });
  writeFileSync(join(dir, 'solution.txt'), seq.map(moveName).join(' ') + '\n');
});
