// Hybrid A* (Dolgov et al. 2008) for a car-like robot: continuous (x, y, θ) states, discretised
// into cell × 72 heading bins for the closed set; arc motion primitives forward and reverse;
// heuristic = max(Euclidean, obstacle-aware 2D Dijkstra cost-to-goal).
import { Heap } from './planners.js';

const NTH = 72, TWO_PI = Math.PI * 2;
export const CAR = { R: 3.2, step: 1.6 }; // min turning radius (cells ≈ 0.8 m), arc length per primitive

export function dijkstraField(g, gx, gy) {
  const W = g.w, N = g.w * g.h, d = new Float32Array(N).fill(Infinity), h = new Heap();
  const s = gy * W + gx; d[s] = 0; h.push(0, s);
  const D = [[1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1], [1, 1, Math.SQRT2], [1, -1, Math.SQRT2], [-1, 1, Math.SQRT2], [-1, -1, Math.SQRT2]];
  while (h.size) {
    const k = h.peekKey(), u = h.pop(); if (k > d[u]) continue;
    const x = u % W, y = (u / W) | 0;
    for (const [dx, dy, c] of D) { const nx = x + dx, ny = y + dy; if (g.get(nx, ny)) continue; if (dx && dy && (g.get(x + dx, y) || g.get(x, y + dy))) continue; const v = ny * W + nx; if (d[u] + c < d[v]) { d[v] = d[u] + c; h.push(d[v], v); } }
  }
  return d;
}

export function hybridAstar(g, start, goal, opts = {}) {
  const t0 = performance.now();
  const W = g.w, R = opts.R ?? CAR.R, L = opts.step ?? CAR.step, allowReverse = opts.reverse ?? true;
  const gx = Math.floor(goal[0]), gy = Math.floor(goal[1]);
  const hField = dijkstraField(g, gx, gy);
  const th0 = opts.heading ?? Math.atan2(goal[1] - start[1], goal[0] - start[0]);
  const kappas = [-1 / R, -0.5 / R, 0, 0.5 / R, 1 / R];
  const prims = []; for (const k of kappas) { prims.push([k, 1]); if (allowReverse) prims.push([k, -1]); }
  // node storage
  const X = [], Y = [], T = [], G = [], P = [], K = [], Dir = [];
  const closed = new Uint8Array(g.w * g.h * NTH);
  const key = (x, y, t) => ((Math.floor(y) * W + Math.floor(x)) * NTH) + (((Math.round(t / TWO_PI * NTH) % NTH) + NTH) % NTH);
  const heur = (x, y) => { const c = hField[Math.floor(y) * W + Math.floor(x)]; return Math.max(Math.hypot(goal[0] - x, goal[1] - y), c === Infinity ? 1e9 : c * 0.95); };
  const free = (x, y) => !g.get(Math.floor(x), Math.floor(y));
  const open = new Heap();
  X.push(start[0]); Y.push(start[1]); T.push(th0); G.push(0); P.push(-1); K.push(0); Dir.push(1);
  open.push(heur(start[0], start[1]), 0);
  const cells = [], edges = [], seenCell = new Uint8Array(g.w * g.h); let found = -1, expanded = 0; const maxExp = opts.maxExpand ?? 40000;
  while (open.size && expanded < maxExp) {
    const n = open.pop(); const ck = key(X[n], Y[n], T[n]);
    if (closed[ck]) continue; closed[ck] = 1; expanded++;
    const cell = Math.floor(Y[n]) * W + Math.floor(X[n]); if (!seenCell[cell]) { seenCell[cell] = 1; cells.push(cell); }
    if (Math.hypot(X[n] - goal[0], Y[n] - goal[1]) < 1.3) { found = n; break; }
    for (const [k, dir] of prims) {
      // integrate the arc in 4 sub-steps, collision-checking each
      let x = X[n], y = Y[n], t = T[n], ok = true; const sub = 4, ds = L / sub;
      for (let s = 0; s < sub; s++) {
        if (k === 0) { x += Math.cos(t) * ds * dir; y += Math.sin(t) * ds * dir; }
        else { const nt = t + k * ds * dir; x += (Math.sin(nt) - Math.sin(t)) / k; y += (Math.cos(t) - Math.cos(nt)) / k; t = nt; }
        if (!free(x, y)) { ok = false; break; }
      }
      if (!ok) continue;
      const nk = key(x, y, t); if (closed[nk]) continue;
      let c = L * (dir < 0 ? 2.0 : 1) + Math.abs(k - K[n]) * R * 0.4 + (dir !== Dir[n] ? 4 : 0) + Math.abs(k) * R * 0.05;
      const id = X.length; X.push(x); Y.push(y); T.push(t); G.push(G[n] + c); P.push(n); K.push(k); Dir.push(dir);
      edges.push(X[n], Y[n], x, y);
      open.push(G[id] + heur(x, y) * 1.05, id);
    }
  }
  const path = [], headings = [], dirs = [];
  if (found >= 0) {
    let n = found; while (n >= 0) { path.push([X[n], Y[n]]); headings.push(T[n]); dirs.push(Dir[n]); n = P[n]; }
    path.reverse(); headings.reverse(); dirs.reverse();
    path.push([goal[0], goal[1]]); headings.push(headings.at(-1)); dirs.push(dirs.at(-1));
  }
  const cusps = dirs.reduce((a, d, i) => a + (i > 1 && d !== dirs[i - 1] ? 1 : 0), 0);
  return { ok: found >= 0, path, headings, dirs, cusps, cells, edges, expanded, ms: performance.now() - t0 };
}
