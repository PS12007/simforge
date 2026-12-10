// Path planners. Every planner: (grid, start, goal, opts) -> result
// result = { ok, path:[[x,y],...] (continuous, cell centres), cells:[idx...] expansion order,
//            edges:[x1,y1,x2,y2,...] tree edges, expanded, ms }
import { rng , TERRAIN_K } from './grid.js';
import { qlearn } from './rl.js';
import { hybridAstar } from './hybrid.js';
import { jps } from './jps.js';
import { visgraph } from './visgraph.js';

const SQ2 = Math.SQRT2;
const DIRS = [[1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1], [1, 1, SQ2], [1, -1, SQ2], [-1, 1, SQ2], [-1, -1, SQ2]];

export class Heap {
  constructor() { this.k = []; this.v = []; }
  get size() { return this.k.length; }
  push(key, val) {
    const k = this.k, v = this.v; let i = k.length; k.push(key); v.push(val);
    while (i > 0) { const p = (i - 1) >> 1; if (k[p] <= key) break; k[i] = k[p]; v[i] = v[p]; i = p; }
    k[i] = key; v[i] = val;
  }
  peekKey() { return this.k[0]; }
  pop() {
    const k = this.k, v = this.v, top = v[0], lk = k.pop(), lv = v.pop(), n = k.length;
    if (n) {
      let i = 0;
      for (;;) {
        let c = 2 * i + 1; if (c >= n) break;
        if (c + 1 < n && k[c + 1] < k[c]) c++;
        if (k[c] >= lk) break;
        k[i] = k[c]; v[i] = v[c]; i = c;
      }
      k[i] = lk; v[i] = lv;
    }
    return top;
  }
}

export const octile = (ax, ay, bx, by) => { const dx = Math.abs(ax - bx), dy = Math.abs(ay - by); return Math.max(dx, dy) + (SQ2 - 1) * Math.min(dx, dy); };

// Neighbour iteration with no corner cutting.
function* nbrs(g, x, y) {
  for (const [dx, dy, c] of DIRS) {
    const nx = x + dx, ny = y + dy;
    if (g.get(nx, ny)) continue;
    if (dx && dy && (g.get(x + dx, y) || g.get(x, y + dy))) continue;
    yield [nx, ny, c];
  }
}

function snapFree(g, p) {
  let [x, y] = [Math.floor(p[0]), Math.floor(p[1])];
  if (!g.get(x, y)) return [x, y];
  for (let r = 1; r < 6; r++) for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) if (!g.get(x + dx, y + dy)) return [x + dx, y + dy];
  return [x, y];
}

// Generic best-first grid search. mode: 'astar' | 'dijkstra' | 'greedy' | 'theta'
function gridSearch(g, start, goal, mode, opts = {}) {
  const t0 = performance.now();
  const [sx, sy] = snapFree(g, start), [gx, gy] = snapFree(g, goal);
  const N = g.w * g.h, w = g.w;
  const gs = new Float64Array(N).fill(Infinity), par = new Int32Array(N).fill(-1), closed = new Uint8Array(N);
  const wgt = opts.weight ?? 1, ter = g.t && g.t.some(v => v);
  const h = (x, y) => mode === 'dijkstra' ? 0 : octile(x, y, gx, gy) * (mode === 'greedy' ? 1 : wgt);
  const s = sy * w + sx, goalI = gy * w + gx;
  const open = new Heap(); gs[s] = 0; par[s] = s; open.push(h(sx, sy), s);
  const cells = []; let expanded = 0;
  const cx = i => i % w + 0.5, cy = i => ((i / w) | 0) + 0.5;
  while (open.size) {
    const u = open.pop();
    if (closed[u]) continue;
    closed[u] = 1; expanded++; cells.push(u);
    if (u === goalI) break;
    if (expanded > (opts.maxExpand || 200000)) break;
    const ux = u % w, uy = (u / w) | 0;
    for (const [nx, ny, c] of nbrs(g, ux, uy)) {
      const v = ny * w + nx; if (closed[v]) continue;
      if (mode === 'theta') {
        const p = par[u];
        if (p !== u && g.lineFree(cx(p), cy(p), nx + 0.5, ny + 0.5)) {
          const ng = gs[p] + (ter ? segCost(g, cx(p), cy(p), nx + 0.5, ny + 0.5) : Math.hypot(cx(p) - nx - 0.5, cy(p) - ny - 0.5));
          if (ng < gs[v]) { gs[v] = ng; par[v] = p; open.push(ng + h(nx, ny), v); }
          if (!ter) continue; // with terrain a straight shot is not automatically cheapest: also try the grid edge

        }
      }
      const ng = (mode === 'greedy' ? 0 : gs[u]) + (ter ? c * (TK[g.t[u]] + TK[g.t[v]]) / 2 : c);
      if (mode === 'greedy' ? gs[v] === Infinity : ng < gs[v]) { gs[v] = ng; par[v] = u; open.push((mode === 'greedy' ? 0 : ng) + h(nx, ny), v); }
    }
  }
  const ok = closed[goalI] === 1;
  const path = [];
  if (ok) { let i = goalI; while (true) { path.push([cx(i), cy(i)]); if (par[i] === i) break; i = par[i]; } path.reverse(); }
  return { ok, path, cells, edges: [], expanded, ms: performance.now() - t0 };
}

export const astar = (g, s, t, o) => gridSearch(g, s, t, 'astar', o);
export const dijkstra = (g, s, t, o) => gridSearch(g, s, t, 'dijkstra', o);
export const greedy = (g, s, t, o) => gridSearch(g, s, t, 'greedy', o);
export const thetastar = (g, s, t, o) => gridSearch(g, s, t, 'theta', o);
export const wastar = (g, s, t, o) => gridSearch(g, s, t, 'astar', { ...o, weight: (o && o.weight) || 2.5 });

// Breadth-first wavefront (4-connected) — the textbook baseline.
export function bfs(g, start, goal) {
  const t0 = performance.now(); const w = g.w;
  const [sx, sy] = snapFree(g, start), [gx, gy] = snapFree(g, goal);
  const par = new Int32Array(g.w * g.h).fill(-1), q = new Int32Array(g.w * g.h);
  const s = sy * w + sx, gi = gy * w + gx; let qh = 0, qt = 0; q[qt++] = s; par[s] = s;
  const cells = [];
  while (qh < qt) {
    const u = q[qh++]; cells.push(u); if (u === gi) break;
    const x = u % w, y = (u / w) | 0;
    for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
      const nx = x + dx, ny = y + dy; if (g.get(nx, ny)) continue; const v = ny * w + nx;
      if (par[v] < 0) { par[v] = u; q[qt++] = v; }
    }
  }
  const ok = par[gi] >= 0, path = [];
  if (ok) { let i = gi; while (true) { path.push([i % w + 0.5, ((i / w) | 0) + 0.5]); if (par[i] === i) break; i = par[i]; } path.reverse(); }
  return { ok, path, cells, edges: [], expanded: cells.length, ms: performance.now() - t0 };
}

// ── Sampling planners ─────────────────────────────────────────────
function sampleFree(g, r) {
  for (let k = 0; k < 200; k++) { const x = 1 + r() * (g.w - 2), y = 1 + r() * (g.h - 2); if (!g.get(Math.floor(x), Math.floor(y))) return [x, y]; }
  return [g.w / 2, g.h / 2];
}
// Bridge test (Hsu et al. 2003): two blocked endpoints whose free midpoint lies in a narrow gap.
// Half the samples come from the bridge test when opts.bridge is on, half stay uniform.
function sampleBridge(g, r) {
  for (let k = 0; k < 60; k++) {
    const x1 = 1 + r() * (g.w - 2), y1 = 1 + r() * (g.h - 2);
    if (!g.get(Math.floor(x1), Math.floor(y1))) continue;
    const a = r() * Math.PI * 2, d = 1.5 + Math.abs(gauss(r)) * 2.5, x2 = x1 + Math.cos(a) * d, y2 = y1 + Math.sin(a) * d;
    if (!g.get(Math.floor(x2), Math.floor(y2))) continue;
    const mx = (x1 + x2) / 2, my = (y1 + y2) / 2;
    if (!g.get(Math.floor(mx), Math.floor(my))) return [mx, my];
  }
  return sampleFree(g, r);
}
const gauss = r => Math.sqrt(-2 * Math.log(r() || 1e-9)) * Math.cos(2 * Math.PI * r());
const sampler = opts => opts.bridge ? (g, r) => (r() < 0.5 ? sampleBridge(g, r) : sampleFree(g, r)) : sampleFree;

class SpatialHash {
  constructor(cell = 4) { this.cell = cell; this.m = new Map(); }
  key(x, y) { return (Math.floor(x / this.cell) << 16) | Math.floor(y / this.cell); }
  add(i, x, y) { const k = this.key(x, y); let a = this.m.get(k); if (!a) this.m.set(k, a = []); a.push(i); }
  near(x, y, r, out = []) {
    out.length = 0; const c = this.cell, R = Math.ceil(r / c);
    const bx = Math.floor(x / c), by = Math.floor(y / c);
    for (let j = by - R; j <= by + R; j++) for (let i = bx - R; i <= bx + R; i++) { const a = this.m.get((i << 16) | j); if (a) for (const v of a) out.push(v); }
    return out;
  }
}

function nearestIdx(xs, ys, n, hash, x, y) {
  let best = -1, bd = Infinity;
  for (let r = 4; best < 0 || r < 200; r *= 2) {
    for (const i of hash.near(x, y, r)) { const d = (xs[i] - x) ** 2 + (ys[i] - y) ** 2; if (d < bd) { bd = d; best = i; } }
    if (best >= 0 && Math.sqrt(bd) <= r) break;
    if (r > 256) break;
  }
  if (best < 0) for (let i = 0; i < n; i++) { const d = (xs[i] - x) ** 2 + (ys[i] - y) ** 2; if (d < bd) { bd = d; best = i; } }
  return best;
}

function rrtCore(g, start, goal, opts, star) {
  const t0 = performance.now();
  const r = rng(opts.seed ?? 1), step = opts.step ?? 3, maxIt = opts.iters ?? (star ? 4000 : 6000), bias = opts.goalBias ?? 0.08;
  const xs = [start[0]], ys = [start[1]], par = [-1], cost = [0], kids = [[]];
  const hash = new SpatialHash(4); hash.add(0, start[0], start[1]);
  const edges = []; let goalNode = -1, it = 0; const tmp = [];
  const gamma = opts.rewire ?? 7, sample = sampler(opts);
  for (; it < maxIt; it++) {
    const [qx, qy] = r() < bias ? goal : sample(g, r);
    const ni = nearestIdx(xs, ys, xs.length, hash, qx, qy);
    let dx = qx - xs[ni], dy = qy - ys[ni]; const d = Math.hypot(dx, dy) || 1;
    const k = Math.min(1, step / d); const nx = xs[ni] + dx * k, ny = ys[ni] + dy * k;
    if (!g.lineFree(xs[ni], ys[ni], nx, ny)) continue;
    let bp = ni, bc = cost[ni] + Math.hypot(nx - xs[ni], ny - ys[ni]);
    const id = xs.length;
    if (star) {
      const rad = Math.min(gamma, gamma * Math.sqrt(Math.log(id + 1) / (id + 1)) * 4);
      for (const j of hash.near(nx, ny, rad, tmp)) {
        const dj = Math.hypot(xs[j] - nx, ys[j] - ny); if (dj > rad) continue;
        const c = cost[j] + dj; if (c < bc && g.lineFree(xs[j], ys[j], nx, ny)) { bc = c; bp = j; }
      }
      xs.push(nx); ys.push(ny); par.push(bp); cost.push(bc); kids.push([]); kids[bp].push(id); hash.add(id, nx, ny);
      for (const j of hash.near(nx, ny, rad, tmp)) {
        if (j === bp || j === id) continue;
        const dj = Math.hypot(xs[j] - nx, ys[j] - ny); if (dj > rad) continue;
        if (bc + dj < cost[j] - 1e-9 && g.lineFree(xs[j], ys[j], nx, ny)) {
          const delta = cost[j] - (bc + dj); const ok = kids[par[j]]; ok.splice(ok.indexOf(j), 1); kids[id].push(j); par[j] = id; cost[j] = bc + dj;
          propagate(j, delta);
          edges.push(nx, ny, xs[j], ys[j]);
        }
      }
    } else { xs.push(nx); ys.push(ny); par.push(bp); cost.push(bc); kids.push([]); kids[bp].push(id); hash.add(id, nx, ny); }
    edges.push(xs[bp], ys[bp], nx, ny);
    if (Math.hypot(nx - goal[0], ny - goal[1]) < step && g.lineFree(nx, ny, goal[0], goal[1])) {
      const c = bc + Math.hypot(nx - goal[0], ny - goal[1]);
      if (goalNode < 0 || c < cost[goalNode]) {
        if (goalNode < 0) { goalNode = xs.length; xs.push(goal[0]); ys.push(goal[1]); par.push(id); cost.push(c); kids.push([]); kids[id].push(goalNode); }
        else { const ok = kids[par[goalNode]]; ok.splice(ok.indexOf(goalNode), 1); kids[id].push(goalNode); par[goalNode] = id; cost[goalNode] = c; }
      }
      if (!star) break;
    }
  }
  function propagate(root, delta) { // RRT* cost update for descendants (lazy: O(n) scan, bounded)
    const stack = [...kids[root]];
    while (stack.length) { const p = stack.pop(); cost[p] -= delta; for (const c of kids[p]) stack.push(c); }
  }
  // refresh goal cost through parents (rewires may have improved it)
  const path = [];
  if (goalNode >= 0) { let i = goalNode; while (i >= 0) { path.push([xs[i], ys[i]]); i = par[i]; } path.reverse(); }
  return { ok: goalNode >= 0, path, cells: [], edges, expanded: xs.length, ms: performance.now() - t0, iters: it };
}
export const rrt = (g, s, t, o = {}) => rrtCore(g, s, t, o, false);
export const rrtstar = (g, s, t, o = {}) => rrtCore(g, s, t, o, true);

// RRT-Connect: two trees growing toward each other.
export function rrtconnect(g, start, goal, opts = {}) {
  const t0 = performance.now(); const r = rng(opts.seed ?? 1), step = opts.step ?? 3, maxIt = opts.iters ?? 5000;
  const T = [mk(start), mk(goal)]; const edges = [];
  function mk(p) { const h = new SpatialHash(4); h.add(0, p[0], p[1]); return { xs: [p[0]], ys: [p[1]], par: [-1], hash: h }; }
  function extend(t, qx, qy) {
    const ni = nearestIdx(t.xs, t.ys, t.xs.length, t.hash, qx, qy);
    const dx = qx - t.xs[ni], dy = qy - t.ys[ni], d = Math.hypot(dx, dy);
    if (d < 1e-6) return { s: 'reached', i: ni };
    const k = Math.min(1, step / d), nx = t.xs[ni] + dx * k, ny = t.ys[ni] + dy * k;
    if (!g.lineFree(t.xs[ni], t.ys[ni], nx, ny)) return { s: 'trapped' };
    const id = t.xs.length; t.xs.push(nx); t.ys.push(ny); t.par.push(ni); t.hash.add(id, nx, ny);
    edges.push(t.xs[ni], t.ys[ni], nx, ny);
    return { s: k === 1 ? 'reached' : 'advanced', i: id };
  }
  let a = 0, it = 0, meet = null; const sample = sampler(opts);
  for (; it < maxIt && !meet; it++) {
    const [qx, qy] = sample(g, r);
    const e = extend(T[a], qx, qy);
    if (e.s !== 'trapped') {
      const tx = T[a].xs[e.i], ty = T[a].ys[e.i]; let c;
      do { c = extend(T[1 - a], tx, ty); } while (c.s === 'advanced');
      if (c.s === 'reached') meet = a === 0 ? [e.i, c.i] : [c.i, e.i];
    }
    a = 1 - a;
  }
  const path = [];
  if (meet) {
    let i = meet[0]; while (i >= 0) { path.push([T[0].xs[i], T[0].ys[i]]); i = T[0].par[i]; } path.reverse();
    i = meet[1]; while (i >= 0) { path.push([T[1].xs[i], T[1].ys[i]]); i = T[1].par[i]; }
  }
  return { ok: !!meet, path, cells: [], edges, expanded: T[0].xs.length + T[1].xs.length, ms: performance.now() - t0 };
}

// Probabilistic roadmap: sample, connect k-nearest, A* over the roadmap.
export function prm(g, start, goal, opts = {}) {
  const t0 = performance.now(); const r = rng(opts.seed ?? 1), N = opts.samples ?? 700, K = opts.k ?? 10;
  const xs = [start[0], goal[0]], ys = [start[1], goal[1]];
  const sample = sampler(opts);
  for (let i = 0; i < N; i++) { const [x, y] = sample(g, r); xs.push(x); ys.push(y); }
  const n = xs.length, adj = Array.from({ length: n }, () => []), edges = [];
  const hash = new SpatialHash(6); for (let i = 0; i < n; i++) hash.add(i, xs[i], ys[i]);
  const tmp = [];
  for (let i = 0; i < n; i++) {
    const cand = hash.near(xs[i], ys[i], 14, tmp).filter(j => j !== i).map(j => [j, Math.hypot(xs[j] - xs[i], ys[j] - ys[i])]).sort((a, b) => a[1] - b[1]).slice(0, K);
    for (const [j, d] of cand) {
      if (j < i && adj[i].some(e => e[0] === j)) continue;
      if (g.lineFree(xs[i], ys[i], xs[j], ys[j])) { adj[i].push([j, d]); adj[j].push([i, d]); edges.push(xs[i], ys[i], xs[j], ys[j]); }
    }
  }
  const gs = new Float64Array(n).fill(Infinity), par = new Int32Array(n).fill(-1), h = new Heap();
  gs[0] = 0; h.push(0, 0); let expanded = 0;
  while (h.size) {
    const u = h.pop(); expanded++; if (u === 1) break;
    for (const [v, d] of adj[u]) { const ng = gs[u] + d; if (ng < gs[v]) { gs[v] = ng; par[v] = u; h.push(ng + Math.hypot(xs[v] - xs[1], ys[v] - ys[1]), v); } }
  }
  const path = []; const ok = gs[1] < Infinity;
  if (ok) { let i = 1; while (i >= 0) { path.push([xs[i], ys[i]]); i = par[i]; } path.reverse(); }
  return { ok, path, cells: [], edges, expanded: n, ms: performance.now() - t0 };
}

// ── Harmonic potential field (Connolly, Burns & Weiss 1990) ────
// Solve Laplace's equation ∇²ψ = 0 on free space with ψ = 0 on walls and ψ = 1 at the goal (SOR).
// A harmonic function has no local extrema inside the domain, so plain hill-climbing on ψ always
// reaches the goal: the potential field without its traps. ψ is solved as 1 − φ so that values far
// from the goal decay towards 0 (fine in float64) instead of crowding against 1.
export function harmonic(g, start, goal, opts = {}) {
  const t0 = performance.now(), W = g.w, H = g.h, N = W * H, psi = new Float64Array(N), free = new Uint8Array(N);
  const gi = Math.floor(goal[1]) * W + Math.floor(goal[0]), si = Math.floor(start[1]) * W + Math.floor(start[0]);
  for (let y = 1; y < H - 1; y++) for (let x = 1; x < W - 1; x++) if (g.c[y * W + x] === 0) free[y * W + x] = 1;
  for (const i of [si, gi]) if (g.c[i] !== 1) free[i] = 1; // start/goal may sit in the inflation margin
  if (!free[gi] || !free[si]) return { ok: false, path: [], cells: [], edges: [], expanded: 0, ms: performance.now() - t0 };
  free[gi] = 0; psi[gi] = 1;
  const idx = []; for (let i = 0; i < N; i++) if (free[i]) idx.push(i);
  // Gauss–Seidel from ψ = 0 (no over-relaxation): the iterates rise monotonically, so they stay positive
  // and subharmonic (each cell ≤ its neighbours' mean). A subharmonic field has no strict interior
  // maximum either, so the climb is safe even before full convergence. Sweeps alternate direction to
  // carry the value round corners faster.
  const maxIt = opts.iters ?? 2500; let it = 0;
  for (; it < maxIt; it++) {
    let worst = 0;
    const fwd = !(it & 1);
    for (let k = fwd ? 0 : idx.length - 1; fwd ? k < idx.length : k >= 0; k += fwd ? 1 : -1) {
      const i = idx[k], v = (psi[i - 1] + psi[i + 1] + psi[i - W] + psi[i + W]) * 0.25, r = (v - psi[i]) / Math.max(v, 1e-300);
      psi[i] = v; if (r > worst) worst = r;
    }
    if (worst < 1e-4 && it > 50) break;
  }
  // hill-climb ψ over the 8-neighbourhood, no corner cutting
  const path = [[si % W + .5, (si / W | 0) + .5]], seen = new Set([si]); let cur = si, ok = false;
  for (let step = 0; step < N; step++) {
    if (cur === gi) { ok = true; break; }
    const x = cur % W, y = cur / W | 0; let best = -1, bv = psi[cur];
    for (let oy = -1; oy <= 1; oy++) for (let ox = -1; ox <= 1; ox++) {
      if (!ox && !oy) continue; const j = cur + oy * W + ox;
      if (j !== gi && !free[j]) continue;
      if (ox && oy && (g.c[cur + ox] !== 0 || g.c[cur + oy * W] !== 0)) continue;
      if (psi[j] > bv || (j === gi)) { bv = j === gi ? Infinity : psi[j]; best = j; }
    }
    if (best < 0 || seen.has(best)) break; // flat (float underflow) or no ascent
    seen.add(best); cur = best; path.push([cur % W + .5, (cur / W | 0) + .5]);
  }
  if (ok) path[path.length - 1] = [goal[0], goal[1]];
  path[0] = [start[0], start[1]];
  // animate as the field's level sets: cells in order of decreasing ψ, i.e. a wave flowing out of the goal
  const cells = idx.slice().sort((a, b) => psi[b] - psi[a]);
  return { ok, path, cells, edges: [], expanded: idx.length, iters: it, psi, gi, ms: performance.now() - t0 };
}

// ── D* Lite (Koenig & Likhachev 2002), 8-connected, incremental ────
export class DStarLite {
  constructor(g, start, goal) {
    this.g = g; const w = g.w, N = g.w * g.h; this.w = w;
    [this.sx, this.sy] = snapFree(g, start); [this.gx, this.gy] = snapFree(g, goal);
    this.G = new Float64Array(N).fill(Infinity); this.RHS = new Float64Array(N).fill(Infinity);
    this.k1 = new Float64Array(N); this.k2 = new Float64Array(N); this.inOpen = new Uint8Array(N);
    this.U = new Heap(); this.km = 0; this.expanded = 0; this.cells = [];
    const gi = this.gy * w + this.gx; this.RHS[gi] = 0; this.insert(gi);
    this.lastS = [this.sx, this.sy];
  }
  h(i) { return octile(i % this.w, (i / this.w) | 0, this.sx, this.sy); }
  key(i) { const m = Math.min(this.G[i], this.RHS[i]); return [m + this.h(i) + this.km, m]; }
  insert(i) { const [a, b] = this.key(i); this.k1[i] = a; this.k2[i] = b; this.inOpen[i] = 1; this.U.push(a * 1e6 + b, i); }
  cost(u, v) {
    const w = this.w, ux = u % w, uy = (u / w) | 0, vx = v % w, vy = (v / w) | 0, g = this.g;
    if (g.get(ux, uy) || g.get(vx, vy)) return Infinity;
    if (ux !== vx && uy !== vy) { if (g.get(vx, uy) || g.get(ux, vy)) return Infinity; return SQ2; }
    return 1;
  }
  *adj(u) { const w = this.w, x = u % w, y = (u / w) | 0; for (const [dx, dy] of DIRS) { const nx = x + dx, ny = y + dy; if (this.g.inside(nx, ny)) yield ny * w + nx; } }
  update(u) {
    const gi = this.gy * this.w + this.gx;
    if (u !== gi) { let m = Infinity; for (const s of this.adj(u)) { const c = this.cost(u, s) + this.G[s]; if (c < m) m = c; } this.RHS[u] = m; }
    this.inOpen[u] = 0;
    if (this.G[u] !== this.RHS[u]) this.insert(u);
  }
  topKey() {
    while (this.U.size) { const i = this.U.v[0]; const k = this.U.k[0]; if (this.inOpen[i] && k === this.k1[i] * 1e6 + this.k2[i]) return k; this.U.pop(); }
    return Infinity;
  }
  compute(limit = 400000) {
    const t0 = performance.now(); const si = this.sy * this.w + this.sx; let n = 0;
    for (;;) {
      const tk = this.topKey(); const [a, b] = this.key(si);
      if (!(tk < a * 1e6 + b || this.RHS[si] !== this.G[si])) break;
      if (tk === Infinity || ++n > limit) break;
      const u = this.U.pop(); this.inOpen[u] = 0; this.expanded++; this.cells.push(u);
      const kold = tk, [n1, n2] = this.key(u), knew = n1 * 1e6 + n2;
      if (kold < knew) this.insert(u);
      else if (this.G[u] > this.RHS[u]) { this.G[u] = this.RHS[u]; for (const s of this.adj(u)) this.update(s); }
      else { this.G[u] = Infinity; this.update(u); for (const s of this.adj(u)) this.update(s); }
    }
    return performance.now() - t0;
  }
  moveStart(x, y) {
    const nx = Math.floor(x), ny = Math.floor(y);
    if (nx === this.sx && ny === this.sy) return;
    this.km += octile(this.lastS[0], this.lastS[1], nx, ny); this.sx = nx; this.sy = ny; this.lastS = [nx, ny];
  }
  changed(idxs) { for (const u of idxs) { this.update(u); for (const s of this.adj(u)) this.update(s); } }
  path(max = 5000) {
    const w = this.w; let u = this.sy * w + this.sx; const out = [[this.sx + 0.5, this.sy + 0.5]];
    const gi = this.gy * w + this.gx;
    if (this.G[u] === Infinity) return null;
    for (let k = 0; k < max && u !== gi; k++) {
      let best = -1, bc = Infinity;
      for (const s of this.adj(u)) { const c = this.cost(u, s) + this.G[s]; if (c < bc) { bc = c; best = s; } }
      if (best < 0 || bc === Infinity) return null;
      u = best; out.push([u % w + 0.5, ((u / w) | 0) + 0.5]);
    }
    return out;
  }
}
export function dstarlite(g, s, t) {
  const t0 = performance.now(); const d = new DStarLite(g, s, t); d.compute(); const p = d.path();
  return { ok: !!p, path: p || [], cells: d.cells, edges: [], expanded: d.expanded, ms: performance.now() - t0 };
}

// ── Registry ──────────────────────────────────────────────────────
export const PLANNERS = [
  { id: 'astar', name: 'A*', fam: 'grid', fn: astar, color: '#0ea5e9', blurb: 'Best-first on f = g + h with the octile heuristic. Optimal on the 8-grid, and terrain-aware: mud and grass cost more per metre.' },
  { id: 'dijkstra', name: 'Dijkstra', fam: 'grid', fn: dijkstra, color: '#1c5d99', blurb: 'Uniform-cost search, no heuristic. Optimal, explores a disc.' },
  { id: 'bfs', name: 'BFS', fam: 'grid', fn: bfs, color: '#6b7280', blurb: '4-connected breadth-first wavefront. Fewest steps, not shortest metres.' },
  { id: 'greedy', name: 'Greedy BFS', fam: 'grid', fn: greedy, color: '#8b5cf6', blurb: 'Follows h only. Fast, often far from optimal, falls into traps.' },
  { id: 'wastar', name: 'Weighted A*', fam: 'grid', fn: wastar, color: '#be185d', blurb: 'A* with the heuristic inflated by ε. Trades optimality for speed, with a guarantee: the path is never more than ε × the optimum.' },
  { id: 'jps', name: 'JPS', fam: 'grid', fn: (g, s, t) => jps(g, s, t), color: '#0e7490', blurb: 'Jump Point Search: A* that slides along straight and diagonal lines and only stops at jump points, where a wall forces a turn. Same optimal path as A*, far fewer heap pushes on open ground.' },
  { id: 'vis', name: 'Vis-graph', fam: 'geometric', fn: (g, s, t) => visgraph(g, s, t), color: '#8b5cf6', blurb: 'Visibility graph: nodes at every wall-hugging cell, edges wherever there is line of sight, then A* over that graph. The shortest paths here: shorter than Theta* on every map we tested, at 2–80 ms.' },
  { id: 'theta', name: 'Theta*', fam: 'grid', fn: thetastar, color: '#2f855a', blurb: 'Any-angle A*: parents skip ahead by line of sight. Taut paths.' },
  { id: 'dstar', name: 'D* Lite', fam: 'incremental', fn: dstarlite, color: '#6b46c1', blurb: 'Searches goal→start and repairs locally when the map changes.' },
  { id: 'rrt', name: 'RRT', fam: 'sampling', fn: rrt, color: '#c53030', blurb: 'Rapidly-exploring random tree. Finds a path fast; jagged, not optimal.' },
  { id: 'rrtstar', name: 'RRT*', fam: 'sampling', fn: rrtstar, color: '#285e61', blurb: 'RRT plus choose-parent and rewiring. Asymptotically optimal.' },
  { id: 'rrtc', name: 'RRT-Connect', fam: 'sampling', fn: rrtconnect, color: '#be185d', blurb: 'Two trees grow greedily toward each other. Very fast in clutter.' },
  { id: 'hybrid', name: 'Hybrid A*', fam: 'kinematic', fn: hybridAstar, color: '#0f766e', blurb: 'A* over (x, y, θ) with car-like arcs (min turn radius 0.8 m), forward and reverse. Paths a real car can drive, including three-point turns.' },
  { id: 'qlearn', name: 'Q-learning', fam: 'learning', fn: qlearn, color: '#b83280', blurb: 'Tabular RL agent trained from scratch on this map (1,500 episodes, potential-based shaping), then follows its greedy policy. Replay shows the learned value map V(s) and policy arrows.' },
  { id: 'harmonic', name: 'Harmonic field', fam: 'field', fn: harmonic, color: '#14b8a6', blurb: 'Solves Laplace’s equation over free space (walls 1, goal 0) by Gauss–Seidel sweeps, then rolls downhill. Harmonic functions have no local minima, so unlike a plain potential field it cannot get trapped; routes stay centred in corridors. “Expanded” is the number of free cells solved.' },
  { id: 'prm', name: 'PRM', fam: 'sampling', fn: prm, color: '#2c5282', blurb: 'Build a roadmap of random free samples, then search it.' },
];
export const plannerById = id => PLANNERS.find(p => p.id === id);

// ── Metrics ───────────────────────────────────────────────────────
// default sampling budgets (tree iterations, or roadmap samples for PRM) and a scaled-options helper
export const SAMPLING_BUDGET = { rrt: 6000, rrtstar: 4000, rrtc: 5000, prm: 700 };
export const budgetOpts = (id, k) => SAMPLING_BUDGET[id] ? (id === 'prm' ? { samples: Math.round(SAMPLING_BUDGET[id] * k) } : { iters: Math.round(SAMPLING_BUDGET[id] * k) }) : {};

// terrain-weighted cost of a polyline: ∫ k(x) ds (equals length on plain floor)
const TK = TERRAIN_K;
export function segCost(g, x0, y0, x1, y1) {
  const L = Math.hypot(x1 - x0, y1 - y0), n = Math.max(1, Math.ceil(L * 3)); let c = 0;
  for (let i = 0; i < n; i++) { const t = (i + 0.5) / n, x = Math.floor(x0 + (x1 - x0) * t), y = Math.floor(y0 + (y1 - y0) * t); c += (g.inside(x, y) ? TK[g.t[y * g.w + x]] || 1 : 1); }
  return c * L / n;
}
export function pathCost(g, p) { let c = 0; for (let i = 1; i < p.length; i++) c += segCost(g, p[i - 1][0], p[i - 1][1], p[i][0], p[i][1]); return c; }
export function pathLength(p) { let L = 0; for (let i = 1; i < p.length; i++) L += Math.hypot(p[i][0] - p[i - 1][0], p[i][1] - p[i - 1][1]); return L; }
export function pathTurning(p) {
  let T = 0;
  for (let i = 2; i < p.length; i++) {
    const a = Math.atan2(p[i - 1][1] - p[i - 2][1], p[i - 1][0] - p[i - 2][0]), b = Math.atan2(p[i][1] - p[i - 1][1], p[i][0] - p[i - 1][0]);
    let d = Math.abs(b - a); if (d > Math.PI) d = 2 * Math.PI - d; T += d;
  }
  return T;
}
// Clearance: min distance (cells) from path samples to an occupied cell in the raw map.
export function pathClearance(raw, p) {
  let m = Infinity;
  for (let i = 1; i < p.length; i++) {
    const L = Math.hypot(p[i][0] - p[i - 1][0], p[i][1] - p[i - 1][1]), n = Math.max(1, Math.ceil(L * 2));
    for (let k = 0; k <= n; k++) {
      const x = p[i - 1][0] + (p[i][0] - p[i - 1][0]) * k / n, y = p[i - 1][1] + (p[i][1] - p[i - 1][1]) * k / n;
      m = Math.min(m, distToObstacle(raw, x, y, 6));
    }
  }
  return m;
}
function distToObstacle(g, x, y, R) {
  let best = R; const cx = Math.floor(x), cy = Math.floor(y);
  for (let dy = -R; dy <= R; dy++) for (let dx = -R; dx <= R; dx++) {
    if (g.c[(cy + dy) * g.w + cx + dx] !== 1 && g.inside(cx + dx, cy + dy)) continue;
    const qx = Math.max(cx + dx, Math.min(x, cx + dx + 1)), qy = Math.max(cy + dy, Math.min(y, cy + dy + 1));
    best = Math.min(best, Math.hypot(qx - x, qy - y));
  }
  return best;
}
// Shortcut smoothing (post-processing), deterministic.
export function smoothPath(g, p) {
  if (p.length < 3) return p.slice();
  const out = [p[0]]; let i = 0;
  while (i < p.length - 1) { let j = p.length - 1; while (j > i + 1 && !g.lineFree(p[i][0], p[i][1], p[j][0], p[j][1])) j--; out.push(p[j]); i = j; }
  return out;
}
