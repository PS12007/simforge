// Multi-agent path finding (MAPF) on the inflated grid.
// Time is discrete: each step a robot moves to one of its 8 neighbours (no corner cutting) or waits.
// Two robots conflict when their centres are within Chebyshev distance 1 at the same step
// (robots are ~1.8 cells wide). Methods:
//   independent  : each robot runs plain A* and ignores the others (the baseline: collisions)
//   prioritized  : robots plan one at a time with space-time A*, avoiding everything already
//                  reserved by higher-priority robots (Silver 2005, "cooperative A*" style).
//                  Longest trip first; on failure, retry with shuffled priorities.
import { rng } from './grid.js';
import { Heap } from './planners.js';

const D8 = [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]];
export const FLEET_COLORS = ['#0284c7', '#1f4e8c', '#2f7d4f', '#8b5cf6', '#7c3aed', '#0e7490', '#b83280', '#4a5563', '#be185d', '#2c5282'];

function moves(g, x, y) {
  const out = [[x, y]];
  for (const [dx, dy] of D8) {
    const nx = x + dx, ny = y + dy;
    if (g.get(nx, ny)) continue;
    if (dx && dy && (g.get(x + dx, y) || g.get(x, y + dy))) continue;
    out.push([nx, ny]);
  }
  return out;
}

// unit-cost BFS distance (in steps) from a cell to every free cell
export function bfsSteps(g, [gx, gy]) {
  const W = g.w, d = new Int32Array(W * g.h).fill(-1), q = [gy * W + gx]; d[q[0]] = 0;
  for (let h = 0; h < q.length; h++) {
    const i = q[h], x = i % W, y = (i / W) | 0;
    for (const [nx, ny] of moves(g, x, y)) { const j = ny * W + nx; if (d[j] < 0) { d[j] = d[i] + 1; q.push(j); } }
  }
  return d;
}

// start/goal tasks inside the largest connected free region, spaced so robots don't start or end touching
export function makeTasks(g, n, seed, kind = 'random') {
  const W = g.w, H = g.h, r = rng(seed * 7919 + n);
  // largest component
  const comp = new Int32Array(W * H).fill(-1); let best = -1, bestN = 0, id = 0;
  for (let i = 0; i < W * H; i++) {
    if (g.c[i] || comp[i] >= 0) continue;
    const q = [i]; comp[i] = id;
    for (let h = 0; h < q.length; h++) for (const [nx, ny] of moves(g, q[h] % W, (q[h] / W) | 0)) { const j = ny * W + nx; if (comp[j] < 0) { comp[j] = id; q.push(j); } }
    if (q.length > bestN) { bestN = q.length; best = id; } id++;
  }
  const free = []; for (let i = 0; i < W * H; i++) if (comp[i] === best) free.push(i);
  const pick = (taken, pred) => {
    for (let k = 0; k < 4000; k++) {
      const i = free[Math.floor(r() * free.length)], x = i % W, y = (i / W) | 0;
      if (pred && !pred(x)) continue;
      if (taken.every(([tx, ty]) => Math.max(Math.abs(tx - x), Math.abs(ty - y)) >= 4)) { taken.push([x, y]); return [x, y]; }
    }
    return null;
  };
  const S = [], G = [], tasks = [];
  for (let k = 0; k < n; k++) {
    let s, t;
    if (kind === 'cross') { const left = k % 2 === 0; s = pick(S, x => left ? x < W * 0.3 : x > W * 0.7); t = pick(G, x => left ? x > W * 0.7 : x < W * 0.3); }
    else { s = pick(S); t = pick(G, x => !s || Math.abs(x - s[0]) > 8 || true); }
    if (!s || !t) break;
    tasks.push({ s, t });
  }
  return tasks;
}

// Reservation table: occupied[t] = Set of cells with a robot centre at step t; parked[cell] = step from which a robot sits there forever
class Reservations {
  constructor(W) { this.W = W; this.at = []; this.parked = new Map(); this.last = new Map(); }
  add(path) {
    const W = this.W;
    path.forEach(([x, y], t) => { (this.at[t] || (this.at[t] = new Set())).add(y * W + x); const c = y * W + x; this.last.set(c, Math.max(this.last.get(c) ?? -1, t)); });
    const [gx, gy] = path[path.length - 1], gc = gy * W + gx;
    this.parked.set(gc, Math.min(this.parked.get(gc) ?? Infinity, path.length - 1));
  }
  // is there a robot centre within Chebyshev 1 of (x,y) at step t?
  blocked(x, y, t) {
    const W = this.W, s = this.at[t];
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      const c = (y + dy) * W + x + dx;
      if (s && s.has(c)) return true;
      const p = this.parked.get(c); if (p !== undefined && p <= t) return true;
    }
    return false;
  }
  // latest step at which anyone passes within Chebyshev 1 of (x,y)
  lastNear(x, y) {
    const W = this.W; let m = -1;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const v = this.last.get((y + dy) * W + x + dx); if (v !== undefined && v > m) m = v; }
    return m;
  }
}

// space-time A*: returns a list of cells, one per step, or null
function stAstar(g, s, t, h, res, T = 500, budget = 200000) {
  const W = g.w, NC = W * g.h, key = (c, k) => k * NC + c;
  if (res && res.blocked(s[0], s[1], 0)) { /* start already crowded: allowed, robots start apart */ }
  const lastNear = res ? res.lastNear(t[0], t[1]) : -1;
  const open = new Heap(), par = new Map(), seen = new Set();
  const s0 = s[1] * W + s[0]; open.push(h[s0], key(s0, 0)); seen.add(key(s0, 0));
  let pops = 0;
  while (open.size && pops < budget) {
    const k = open.pop(); pops++;
    const step = Math.floor(k / NC), c = k - step * NC, x = c % W, y = (c / W) | 0;
    if (x === t[0] && y === t[1] && step > lastNear) {
      const path = []; let q = k; while (q !== undefined) { const st = Math.floor(q / NC), cc = q - st * NC; path.push([cc % W, (cc / W) | 0]); q = par.get(q); }
      return { path: path.reverse(), pops };
    }
    if (step >= T) continue;
    for (const [nx, ny] of moves(g, x, y)) {
      const nc = ny * W + nx, nk = key(nc, step + 1);
      if (seen.has(nk) || h[nc] < 0) continue;
      // vertex conflict at the next step, and swap/pass-through conflict at the current one
      if (res && (res.blocked(nx, ny, step + 1) || (nc !== c && res.blocked(nx, ny, step)))) continue;
      seen.add(nk); par.set(nk, k); open.push(step + 1 + h[nc], nk);
    }
  }
  return { path: null, pops };
}

export function countConflicts(paths) {
  const T = Math.max(...paths.map(p => p.length)), at = (p, t) => p[Math.min(t, p.length - 1)];
  let n = 0; const where = [];
  for (let t = 0; t < T; t++) for (let i = 0; i < paths.length; i++) for (let j = i + 1; j < paths.length; j++) {
    const a = at(paths[i], t), b = at(paths[j], t);
    if (Math.max(Math.abs(a[0] - b[0]), Math.abs(a[1] - b[1])) <= 1) { n++; if (where.length < 400) where.push([t, i, j]); }
  }
  return { n, where };
}

const stats = (paths, t0, extra) => {
  const ok = paths.every(Boolean);
  const c = ok ? countConflicts(paths) : { n: 0, where: [] };
  return { ok, paths, makespan: ok ? Math.max(...paths.map(p => p.length - 1)) : null, soc: ok ? paths.reduce((s, p) => s + p.length - 1, 0) : null, conflicts: c.n, where: c.where, ms: performance.now() - t0, ...extra };
};

export function solveIndependent(g, tasks) {
  const t0 = performance.now();
  const paths = tasks.map(({ s, t }) => { const h = bfsSteps(g, t); return h[s[1] * g.w + s[0]] < 0 ? null : stAstar(g, s, t, h, null).path; });
  return stats(paths, t0, { method: 'independent' });
}

export function solvePrioritized(g, tasks, seed = 1, restarts = 8) {
  const t0 = performance.now(), r = rng(seed), hs = tasks.map(({ t }) => bfsSteps(g, t));
  let order = tasks.map((_, i) => i).sort((a, b) => hs[b][tasks[b].s[1] * g.w + tasks[b].s[0]] - hs[a][tasks[a].s[1] * g.w + tasks[a].s[0]]);
  let pops = 0;
  for (let attempt = 0; attempt <= restarts; attempt++) {
    const res = new Reservations(g.w), paths = new Array(tasks.length).fill(null); let failed = -1;
    for (const i of order) {
      const out = stAstar(g, tasks[i].s, tasks[i].t, hs[i], res); pops += out.pops;
      if (!out.path) { failed = i; break; }
      paths[i] = out.path; res.add(out.path);
    }
    if (failed < 0) return stats(paths, t0, { method: 'prioritized', attempts: attempt + 1, pops });
    // the robot that failed goes first next time; the rest are shuffled
    order = [failed, ...order.filter(i => i !== failed).sort(() => r() - 0.5)];
  }
  return { ...stats(tasks.map(() => null), t0, { method: 'prioritized', attempts: restarts + 1, pops }), ok: false };
}

// ── Conflict-Based Search (Sharon, Stern, Felner & Sturtevant 2015) ──
// High level: best-first over constraint trees, ordered by sum of costs. Each node plans every
// robot alone (low-level space-time A* that respects that robot's constraints), finds the earliest
// conflict (two centres within Chebyshev 1 at step t), and splits into two children: robot i may
// not be at its cell at t, or robot j may not be at its cell at t. The first conflict-free node
// popped is optimal for sum of costs (under this conflict model). Exponential in the worst case,
// so it runs under a node and time budget and reports when it gives up.
// cat(x, y, step) = how many other robots' current paths come within Chebyshev 1 of (x,y) at that step
function lowLevel(g, s, t, h, cons, cat = null, T = 500, budget = 120000) {
  const W = g.w, NC = W * g.h, key = (c, k) => k * NC + c;
  let lastGoal = -1; const gc = t[1] * W + t[0];
  for (const k of cons) if (k % NC === gc) lastGoal = Math.max(lastGoal, Math.floor(k / NC));
  const open = new Heap(), par = new Map(), conf = new Map(), closed = new Set(), s0 = s[1] * W + s[0];
  if (cons.has(key(s0, 0))) return null;
  // priority: f first (optimality), then fewest conflicts with other robots (the conflict-avoidance
  // table), then deeper g. Ties on f are free to choose, so this keeps the path optimal.
  const pri = (f, cf, gg) => f * 1e7 + cf * 1e3 - gg;
  conf.set(key(s0, 0), 0); open.push(pri(h[s0], 0, 0), key(s0, 0));
  let pops = 0;
  while (open.size && pops < budget) {
    const k = open.pop(); if (closed.has(k)) continue; closed.add(k); pops++;
    const step = Math.floor(k / NC), c = k - step * NC, x = c % W, y = (c / W) | 0;
    if (c === gc && step > lastGoal) { const path = []; let q = k; while (q !== undefined) { const cc = q % NC; path.push([cc % W, (cc / W) | 0]); q = par.get(q); } return path.reverse(); }
    if (step >= T) continue;
    for (const [nx, ny] of moves(g, x, y)) {
      const nc = ny * W + nx, nk = key(nc, step + 1);
      if (closed.has(nk) || h[nc] < 0 || cons.has(nk)) continue;
      const cf = conf.get(k) + (cat ? cat(nx, ny, step + 1) : 0), old = conf.get(nk);
      if (old !== undefined && old <= cf) continue;
      conf.set(nk, cf); par.set(nk, k); open.push(pri(step + 1 + h[nc], cf, step + 1), nk);
    }
  }
  return null;
}
function firstConflict(paths) {
  const T = Math.max(...paths.map(p => p.length)), at = (p, t) => p[Math.min(t, p.length - 1)];
  for (let t = 0; t < T; t++) for (let i = 0; i < paths.length; i++) for (let j = i + 1; j < paths.length; j++) {
    const a = at(paths[i], t), b = at(paths[j], t);
    if (Math.max(Math.abs(a[0] - b[0]), Math.abs(a[1] - b[1])) <= 1) return { t, i, j, a, b };
  }
  return null;
}
export function solveCBS(g, tasks, opts = {}) {
  const { maxNodes = 4000, maxMs = 2500 } = opts;
  const t0 = performance.now(), W = g.w, NC = W * g.h, hs = tasks.map(({ t }) => bfsSteps(g, t));
  const cost = ps => ps.reduce((s, p) => s + p.length - 1, 0);
  const rootCons = tasks.map(() => new Set());
  const useCat = opts.cat !== false, useBypass = opts.bypass !== false; let bypasses = 0, lb = 0;
  const catFor = (paths, ag) => useCat ? (x, y, t) => { let n = 0; for (let j = 0; j < paths.length; j++) { if (j === ag || !paths[j]) continue; const p = paths[j], q = p[Math.min(t, p.length - 1)]; if (Math.abs(q[0] - x) <= 1 && Math.abs(q[1] - y) <= 1) n++; } return n; } : null;
  const rootPaths = [];
  tasks.forEach(({ s, t }, i) => { rootPaths[i] = lowLevel(g, s, t, hs[i], rootCons[i], catFor(rootPaths, i)); });
  if (rootPaths.some(p => !p)) return { ...stats(tasks.map(() => null), t0, { method: 'cbs', nodes: 0 }), ok: false };
  const open = new Heap(), nodes = []; let expanded = 0;
  const push = n => { nodes.push(n); open.push(n.cost * 1e4 + n.nconf, nodes.length - 1); };
  const countC = ps => countConflicts(ps).n;
  push({ cons: rootCons, paths: rootPaths, cost: cost(rootPaths), nconf: countC(rootPaths) });
  while (open.size) {
    if (expanded >= maxNodes || performance.now() - t0 > maxMs) return { ...stats(tasks.map(() => null), t0, { method: 'cbs', nodes: expanded, budget: true, lb }), ok: false, budget: true };
    const n = nodes[open.pop()]; expanded++;
    lb = Math.max(lb, n.cost);   // best-first on cost: every popped cost is a proven lower bound on the optimum
    const c = firstConflict(n.paths);
    if (!c) return stats(n.paths, t0, { method: 'cbs', nodes: expanded, bypasses });
    const kids = [];
    for (const [ag, pos] of [[c.i, c.a], [c.j, c.b]]) {
      const cons = n.cons.slice(); cons[ag] = new Set(n.cons[ag]);
      // constrain the agent's position at t; if it is parked at its goal, forbid the goal at t
      cons[ag].add(c.t * NC + pos[1] * W + pos[0]);
      const p = lowLevel(g, tasks[ag].s, tasks[ag].t, hs[ag], cons[ag], catFor(n.paths, ag)); if (!p) continue;
      const paths = n.paths.slice(); paths[ag] = p;
      kids.push({ cons, paths, cost: cost(paths), nconf: countC(paths) });
    }
    // bypass (ICBS): a child that costs no more but has fewer conflicts replaces the parent's paths
    // in place. Its path also satisfies the parent's constraints, so no branching is needed.
    const by = useBypass && kids.find(k => k.cost === n.cost && k.nconf < n.nconf);
    if (by) { push({ cons: n.cons, paths: by.paths, cost: n.cost, nconf: by.nconf }); bypasses++; continue; }
    kids.forEach(push);
  }
  return { ...stats(tasks.map(() => null), t0, { method: 'cbs', nodes: expanded }), ok: false };
}

// ── Executing a plan when robots get delayed ─────────────────────────
// Each tick, every unfinished robot is delayed (stays put) with probability p.
//   naive : otherwise it takes its next planned step, whatever the others are doing.
//   adg   : action dependency graph (Hönig et al. 2019). Robot i may enter its step k only once
//           every robot j that the plan sends near that cell earlier (step l < k) has moved past l.
//           Dependencies only point forward in plan time, so this cannot deadlock, and the
//           realised order of visits to each spot matches the plan, so there are no collisions.
export function executePlan(plan, { p = 0.2, seed = 1, mode = 'adg', maxTicks = 5000 } = {}) {
  const r = rng(seed * 104729 + 17), n = plan.length, near = (a, b) => Math.max(Math.abs(a[0] - b[0]), Math.abs(a[1] - b[1])) <= 1;
  // deps[i][k] = list of [j, l]: robot j must have progress > l before robot i enters step k
  const deps = plan.map((pi, i) => pi.map((c, k) => {
    const out = [];
    if (mode !== 'adg' || k === 0) return out;
    for (let j = 0; j < n; j++) {
      if (j === i) continue;
      let last = -1; const pj = plan[j];
      for (let l = 0; l < Math.min(k, pj.length); l++) if (near(pj[l], c)) last = l;
      if (last >= 0) out.push([j, last]);
    }
    return out;
  }));
  const prog = new Array(n).fill(0), real = plan.map(pi => [pi[0]]), finish = new Array(n).fill(0);
  let ticks = 0, waits = 0, delays = 0;
  while (prog.some((k, i) => k < plan[i].length - 1) && ticks < maxTicks) {
    ticks++;
    const next = prog.slice();
    for (let i = 0; i < n; i++) {
      if (prog[i] >= plan[i].length - 1) continue;
      if (r() < p) { delays++; continue; }
      const k = prog[i] + 1;
      if (deps[i][k].every(([j, l]) => prog[j] > l)) next[i] = k; else waits++;
    }
    for (let i = 0; i < n; i++) { prog[i] = next[i]; real[i].push(plan[i][prog[i]]); if (prog[i] === plan[i].length - 1 && !finish[i]) finish[i] = ticks; }
  }
  const c = countConflicts(real);
  return { ok: true, paths: real, makespan: ticks, soc: finish.reduce((s, v) => s + v, 0), conflicts: c.n, where: c.where, waits, delays, ms: 0, method: mode };
}

// ── Lifelong MAPF: a warehouse that never stops ──────────────────────────────────────────────────
// Robots shuttle between pick stations. Whenever one arrives it completes a job, gets a fresh station
// no other robot is heading to, and replans in space-time around every other robot's committed route
// (a token-passing scheme after Ma, Li, Kumar & Koenig 2017). A robot that cannot find a route stays
// parked and retries next tick; every other plan already assumed it would be parked there, so the
// fleet stays collision-free by construction. mode 'ind' plans each robot alone for comparison.
export class Lifelong {
  constructor(g, n, seed, mode = 'tp') {
    this.g = g; this.mode = mode; this.r = rng(seed * 31 + 7);
    const st = makeTasks(g, n, seed); this.n = st.length;
    const sta = makeTasks(g, Math.max(8, n * 2), seed + 101);
    this.stations = [...sta.map(x => x.s), ...sta.map(x => x.t)];
    this.pos = st.map(x => x.s.slice()); this.t = 0; this.jobs = 0; this.crashes = 0; this.waitTicks = 0; this.replans = 0; this.failed = 0; this.ms = 0;
    this.goal = new Array(this.n).fill(null); this.path = this.pos.map(p => [p.slice()]); this.t0 = new Array(this.n).fill(0);
    this.fail = new Array(this.n).fill(0); this.hcache = new Map(); this.log = [0]; this.done = new Array(this.n).fill(0);
    for (let i = 0; i < this.n; i++) this.assign(i);
  }
  h(goal) { const k = goal[1] * this.g.w + goal[0]; let d = this.hcache.get(k); if (!d) { d = bfsSteps(this.g, goal); this.hcache.set(k, d); } return d; }
  at(i, t) { const p = this.path[i]; return p[Math.max(0, Math.min(p.length - 1, t - this.t0[i]))]; }
  assign(i) {
    const taken = new Set(this.goal.map((q, j) => j !== i && q ? q.join() : '')), [px, py] = this.pos[i];
    const cand = this.stations.filter(s => !taken.has(s.join()) && Math.max(Math.abs(s[0] - px), Math.abs(s[1] - py)) > 3 && this.h(s)[py * this.g.w + px] >= 0);
    this.goal[i] = cand[Math.floor(this.r() * cand.length)] || this.goal[i];
    this.plan(i);
  }
  plan(i) {
    if (this.mode === 'pibt') { this.path[i] = [this.pos[i].slice()]; this.t0[i] = this.t; this.fail[i] = 0; this.since = this.since || new Array(this.n).fill(0); this.since[i] = 0; return true; }
    const t0 = performance.now(); let res = null;
    if (this.mode === 'tp') {
      res = new Reservations(this.g.w);
      for (let j = 0; j < this.n; j++) if (j !== i) { const p = this.path[j], k = Math.min(p.length - 1, Math.max(0, this.t - this.t0[j])); res.add(p.slice(k)); }
    }
    const out = stAstar(this.g, this.pos[i], this.goal[i], this.h(this.goal[i]), res, 300, 40000);
    this.replans++; this.ms += performance.now() - t0;
    if (out.path) { this.path[i] = out.path; this.t0[i] = this.t; this.fail[i] = 0; return true; }
    this.path[i] = [this.pos[i].slice()]; this.t0[i] = this.t; this.fail[i]++; this.failed++; return false;
  }
  // PIBT (Okumura et al. 2019), one tick at a time. Agents go in priority order (longest since their last
  // delivery first); each tries its neighbours by distance-to-goal. A cell is taken if a decided agent ends
  // within 1 of it (robots need Chebyshev ≥ 2); undecided agents within 1 of it must move away first, and
  // inherit the asker's priority (recursion). If they can't, everything they decided is rolled back.
  pibtStep() {
    const t0 = performance.now(), n = this.n, W = this.g.w, nxt = new Array(n).fill(null), stack = [], near = (a, b) => Math.max(Math.abs(a[0] - b[0]), Math.abs(a[1] - b[1])) <= 1;
    this.since = this.since || new Array(n).fill(0);
    let budget = 20000;
    const go = (i) => {
      const [x, y] = this.pos[i], h = this.h(this.goal[i]);
      const cand = moves(this.g, x, y).map(c => [c, h[c[1] * W + c[0]], this.r()]).filter(c => c[1] >= 0).sort((a, b) => a[1] - b[1] || a[2] - b[2]);
      for (const [v] of cand) {
        if (--budget < 0) break;
        if (nxt.some((q, j) => q && j !== i && near(q, v))) continue;
        const mark = stack.length; nxt[i] = v; stack.push(i); let ok = true;
        for (let k = 0; k < n && ok; k++) if (k !== i && !nxt[k] && near(this.pos[k], v)) ok = go(k);
        if (ok) return true;
        while (stack.length > mark) nxt[stack.pop()] = null;
      }
      return false;
    };
    const order = [...Array(n).keys()].sort((a, b) => this.since[b] - this.since[a] || a - b);
    for (const i of order) if (!nxt[i] && !go(i)) { nxt[i] = this.pos[i].slice(); stack.push(i); }
    for (let i = 0; i < n; i++) { if (nxt[i][0] === this.pos[i][0] && nxt[i][1] === this.pos[i][1]) this.waitTicks++; this.pos[i] = nxt[i].slice(); this.path[i] = [this.pos[i].slice()]; this.t0[i] = this.t; this.since[i]++; }
    this.ms += performance.now() - t0; this.replans++;
  }
  step() {
    this.t++;
    if (this.mode === 'pibt') {
      this.pibtStep();
      for (let i = 0; i < this.n; i++) for (let j = i + 1; j < this.n; j++) if (Math.max(Math.abs(this.pos[i][0] - this.pos[j][0]), Math.abs(this.pos[i][1] - this.pos[j][1])) <= 1) this.crashes++;
      for (let i = 0; i < this.n; i++) if (this.pos[i][0] === this.goal[i][0] && this.pos[i][1] === this.goal[i][1]) { this.jobs++; this.done[i]++; this.assign(i); }
      this.log.push(this.jobs); return;
    }
    for (let i = 0; i < this.n; i++) this.pos[i] = this.at(i, this.t).slice();
    for (let i = 0; i < this.n; i++) for (let j = i + 1; j < this.n; j++) if (Math.max(Math.abs(this.pos[i][0] - this.pos[j][0]), Math.abs(this.pos[i][1] - this.pos[j][1])) <= 1) this.crashes++;
    for (let i = 0; i < this.n; i++) {
      const arrived = this.t - this.t0[i] >= this.path[i].length - 1;
      if (this.fail[i]) { this.waitTicks++; if (this.fail[i] >= 6) this.assign(i); else this.plan(i); }
      else if (arrived && this.pos[i][0] === this.goal[i][0] && this.pos[i][1] === this.goal[i][1]) { this.jobs++; this.done[i]++; this.assign(i); }
    }
    this.log.push(this.jobs);
  }
  // jobs per 100 ticks over the last `win` ticks
  rate(win = 200) { const k = Math.max(0, this.log.length - 1 - win); return (this.jobs - this.log[k]) * 100 / Math.max(1, this.log.length - 1 - k); }
}
