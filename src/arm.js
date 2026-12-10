// 08 Arm: a planar 2-link arm and its configuration space.
// Every pose (θ1, θ2) is one cell of an N×N torus. Obstacles in the workspace are swept into C-space by
// sampling points along both links; A* then plans on the torus (angles wrap around) and the arm replays it.
import { Heap } from './planners.js';

const N = 180, STEP = (2 * Math.PI) / N;          // 2° per C-space cell
const L1 = 1.0, L2 = 0.8, THICK = 0.05, EXT = 2.15; // metres; workspace shown as [-EXT, EXT]²
const OB_COLORS = ['#1f4e8c', (globalThis.SF_PAL?.acc || '#0284c7'), '#0f766e', '#8b5cf6', '#7c3aed'];
const INK = '#1b2430', PAPER = (globalThis.SF_PAL?.paper || '#ffffff');
const wrap = i => ((i % N) + N) % N;
const ang = i => i * STEP - Math.PI;              // cell → angle in [-π, π)
const cell = a => wrap(Math.round((a + Math.PI) / STEP));

export function fk(t1, t2) {
  const ex = L1 * Math.cos(t1), ey = L1 * Math.sin(t1);
  return { ex, ey, hx: ex + L2 * Math.cos(t1 + t2), hy: ey + L2 * Math.sin(t1 + t2) };
}
// inverse kinematics: both elbow solutions (or null if out of reach)
export function ik(x, y) {
  const d2 = x * x + y * y, c2 = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2);
  if (c2 < -1 || c2 > 1) return null;
  return [1, -1].map(s => { const t2 = s * Math.acos(c2), t1 = Math.atan2(y, x) - Math.atan2(L2 * Math.sin(t2), L1 + L2 * Math.cos(t2)); return [t1, t2]; });
}

export class ArmLab {
  constructor(canvas, hooks = {}) {
    this.cv = canvas; this.hooks = hooks;
    this.obs = [{ x: 1.2, y: 0.9, r: 0.32 }, { x: -0.9, y: 1.1, r: 0.28 }, { x: 0.2, y: -1.3, r: 0.36 }];
    this.start = [cell(0.2), cell(0.6)]; this.goal = [cell(2.4), cell(-0.9)];
    this.cur = this.start.slice(); this.path = null; this.anim = 0; this.hover = null; this.drag = null;
    this.cs = new Uint8Array(N * N); // 0 free, k+1 = hit obstacle k, 255 = self/base
    this.stats = {};
    this.compute(); this.start = this.nearestFree(this.start); this.goal = this.nearestFree(this.goal); this.cur = this.start.slice();
    this.bind();
  }
  collides(t1, t2) {
    const { ex, ey, hx, hy } = fk(t1, t2);
    for (let k = 0; k < this.obs.length; k++) {
      const o = this.obs[k], rr = (o.r + THICK) ** 2;
      for (let s = 0; s <= 12; s++) { const f = s / 12; if ((ex * f - o.x) ** 2 + (ey * f - o.y) ** 2 < rr) return k + 1; }
      for (let s = 0; s <= 10; s++) { const f = s / 10, x = ex + (hx - ex) * f, y = ey + (hy - ey) * f; if ((x - o.x) ** 2 + (y - o.y) ** 2 < rr) return k + 1; }
    }
    // the forearm folding back onto the upper arm is a self-collision
    if (Math.abs(t2) > Math.PI * 0.92) return 255;
    return 0;
  }
  compute() {
    const t0 = performance.now();
    let free = 0;
    for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) { const v = this.collides(ang(i), ang(j)); this.cs[j * N + i] = v; if (!v) free++; }
    this.stats.free = free / (N * N); this.stats.csMs = performance.now() - t0;
    this.csImg = null; this.path = null; this.anim = 0; this.cur = this.start.slice(); this.sceneRev = (this.sceneRev || 0) + 1;
    this.hooks.change && this.hooks.change(this);
  }
  // closest collision-free configuration (ring search on the torus)
  nearestFree(c) {
    if (!this.cs[c[1] * N + c[0]]) return c;
    for (let r = 1; r < N / 2; r++) for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
      if (Math.max(Math.abs(dx), Math.abs(dy)) !== r) continue; const x = wrap(c[0] + dx), y = wrap(c[1] + dy); if (!this.cs[y * N + x]) return [x, y];
    }
    return c;
  }
  // C-space clearance: Chebyshev distance (in cells, 2° each) to the nearest colliding pose, on the torus
  clearance() {
    if (this._clrFor === this.cs) return this._clr;
    const cs = this.cs, d = new Uint16Array(N * N).fill(65535), q = new Int32Array(N * N); let h = 0, t = 0;
    for (let i = 0; i < N * N; i++) if (cs[i]) { d[i] = 0; q[t++] = i; }
    while (h < t) {
      const u = q[h++], x = u % N, y = (u / N) | 0;
      for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const v = wrap(y + dy) * N + wrap(x + dx); if (d[v] > d[u] + 1) { d[v] = d[u] + 1; q[t++] = v; } }
    }
    this._clrFor = cs; return (this._clr = d);
  }
  // clearance along the current path, in degrees of joint angle. The start and goal poses are given (and are
  // often close to an obstacle on purpose), so the minimum skips the first and last 20° of the motion.
  minClear() { return this.clearStats()?.min ?? null; }
  clearStats() {
    if (!this.path || !this.path.length) return null; const d = this.clearance(), deg = STEP * 180 / Math.PI;
    let m = Infinity, sum = 0, n = 0;
    for (const p of this.path) {
      const v = d[wrap(Math.round(p[1])) * N + wrap(Math.round(p[0]))]; sum += v; n++;
      if (this.tdist(p, this.start) > 10 && this.tdist(p, this.goal) > 10) m = Math.min(m, v);
    }
    return { min: m === Infinity ? null : m * deg, mean: sum / n * deg };
  }
  plan() {
    this.tree = null; this.visited = null; this.failPt = null;
    if (this.method === 'line') return this.planLine();
    if (this.method && this.method !== 'astar' && this.method !== 'safe') return this.planSampling();
    // 'safe': every step costs 1 + K / clearance, so A* trades joint travel for distance from collisions
    const safe = this.method === 'safe', clr = safe ? this.clearance() : null, K = 6;
    const t0 = performance.now(), cs = this.cs, s = this.start[1] * N + this.start[0], g = this.goal[1] * N + this.goal[0];
    if (cs[s] || cs[g]) { this.path = []; this.stats.ok = false; this.stats.msg = cs[s] ? 'start pose collides' : 'goal pose collides'; this.hooks.change && this.hooks.change(this); return; }
    const gs = new Float32Array(N * N).fill(Infinity), par = new Int32Array(N * N).fill(-1), closed = new Uint8Array(N * N), open = new Heap();
    const gx = this.goal[0], gy = this.goal[1];
    const h = (x, y) => { const dx = Math.min(Math.abs(x - gx), N - Math.abs(x - gx)), dy = Math.min(Math.abs(y - gy), N - Math.abs(y - gy)); return Math.max(dx, dy) + (Math.SQRT2 - 1) * Math.min(dx, dy); };
    gs[s] = 0; open.push(h(this.start[0], this.start[1]), s); let exp = 0;
    this.visited = closed;
    while (open.size) {
      const u = open.pop(); if (closed[u]) continue; closed[u] = 1; exp++; if (u === g) break;
      const x = u % N, y = (u / N) | 0;
      for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
        if (!dx && !dy) continue; const nx = wrap(x + dx), ny = wrap(y + dy), v = ny * N + nx;
        if (cs[v] || closed[v]) continue; if (dx && dy && (cs[y * N + nx] || cs[ny * N + x])) continue;
        const ng = gs[u] + (dx && dy ? Math.SQRT2 : 1) * (safe ? 1 + K / clr[v] : 1); if (ng < gs[v]) { gs[v] = ng; par[v] = u; open.push(ng + h(nx, ny), v); }
      }
    }
    const ok = !!closed[g];
    this.path = []; if (ok) { for (let k = g; k !== s; k = par[k]) this.path.push([k % N, (k / N) | 0]); this.path.push(this.start.slice()); this.path.reverse(); }
    let L = ok ? this.pathLen(this.path) : 0;
    if (ok && this.smooth) { const sp = this.shortcut(this.path.map(p => p.slice())); L = this.pathLen(sp); this.path = this.densify(sp); }
    this.stats = { ...this.stats, ok, exp, ms: performance.now() - t0, len: L * STEP, msg: ok ? '' : 'no collision-free motion exists', nodes: null };
    // naive straight-line interpolation in joint space, for comparison
    let straightHits = 0; const n = 60; for (let k = 0; k <= n; k++) { const a = this.lerp(this.start, this.goal, k / n); if (this.cs[a[1] * N + a[0]]) straightHits++; }
    this.stats.straightBlocked = straightHits > 0;
    this.anim = 0; this.hooks.change && this.hooks.change(this);
  }
  // ── sampling planners on the torus (continuous configs in cell units) ──
  tdiff(a, b) { let d = b - a; if (d > N / 2) d -= N; if (d < -N / 2) d += N; return d; }
  tdist(a, b) { return Math.hypot(this.tdiff(a[0], b[0]), this.tdiff(a[1], b[1])); }
  free(p) { const x = wrap(Math.round(p[0])), y = wrap(Math.round(p[1])); return !this.cs[y * N + x]; }
  edgeFree(a, b) { const dx = this.tdiff(a[0], b[0]), dy = this.tdiff(a[1], b[1]), n = Math.ceil(Math.hypot(dx, dy) * 2) + 1; for (let k = 0; k <= n; k++) if (!this.free([a[0] + dx * k / n, a[1] + dy * k / n])) return false; return true; }
  pathLen(p) { let L = 0; for (let i = 1; i < p.length; i++) L += this.tdist(p[i - 1], p[i]); return L; }
  // random shortcutting: try to replace sub-paths by straight (torus) segments
  shortcut(p, iters = 150) {
    let a = 1; const r = () => ((a = (a * 16807) % 2147483647) / 2147483647);
    for (let t = 0; t < iters && p.length > 2; t++) { const i = Math.floor(r() * (p.length - 2)), j = i + 2 + Math.floor(r() * (p.length - i - 2)); if (j < p.length && this.edgeFree(p[i], p[j])) p.splice(i + 1, j - i - 1); }
    return p;
  }
  // turn a sparse polyline into one cell per step for the animation
  densify(p) { const out = []; for (let i = 1; i < p.length; i++) { const a = p[i - 1], dx = this.tdiff(a[0], p[i][0]), dy = this.tdiff(a[1], p[i][1]), n = Math.max(1, Math.ceil(Math.hypot(dx, dy))); for (let k = 0; k < n; k++) out.push([wrap(Math.round(a[0] + dx * k / n)), wrap(Math.round(a[1] + dy * k / n))]); } out.push(p[p.length - 1].map(v => wrap(Math.round(v)))); return out; }
  planSampling() {
    const t0 = performance.now(), connect = this.method === 'rrtc', STEP_C = 5, MAX = 6000;
    let a = 12345 + (this.seed || 0) * 7919; const rnd = () => ((a = (a * 16807) % 2147483647) / 2147483647);
    if (!this.free(this.start) || !this.free(this.goal)) { this.path = []; this.stats = { ...this.stats, ok: false, msg: 'start or goal collides' }; this.hooks.change && this.hooks.change(this); return; }
    const mk = root => ({ pts: [root.slice()], par: [-1] }), A = mk(this.start), B = mk(this.goal), edges = [];
    const nearest = (T, q) => { let bi = 0, bd = Infinity; for (let i = 0; i < T.pts.length; i++) { const d = this.tdist(T.pts[i], q); if (d < bd) { bd = d; bi = i; } } return bi; };
    const steer = (from, q, max) => { const dx = this.tdiff(from[0], q[0]), dy = this.tdiff(from[1], q[1]), d = Math.hypot(dx, dy); const f = d > max ? max / d : 1; return [(from[0] + dx * f + N) % N, (from[1] + dy * f + N) % N]; };
    const extend = (T, q) => { const i = nearest(T, q), nq = steer(T.pts[i], q, STEP_C); if (!this.edgeFree(T.pts[i], nq)) return -1; T.pts.push(nq); T.par.push(i); edges.push([T.pts[i], nq, T === A ? 0 : 1]); return T.pts.length - 1; };
    const trace = (T, i) => { const p = []; for (; i >= 0; i = T.par[i]) p.push(T.pts[i]); return p; };
    let path = null, iters = 0;
    while (A.pts.length + B.pts.length < MAX && !path) {
      iters++;
      if (!connect) {
        const q = rnd() < 0.08 ? this.goal : [rnd() * N, rnd() * N], k = extend(A, q);
        if (k >= 0 && this.tdist(A.pts[k], this.goal) < STEP_C && this.edgeFree(A.pts[k], this.goal)) { A.pts.push(this.goal.slice()); A.par.push(k); path = trace(A, A.pts.length - 1).reverse(); }
      } else {
        const [T1, T2] = iters % 2 ? [A, B] : [B, A], k = extend(T1, [rnd() * N, rnd() * N]); if (k < 0) continue;
        // CONNECT: greedily grow the other tree toward the new node
        let j = -1; for (let guard = 0; guard < 200; guard++) { const before = T2.pts.length; j = extend(T2, T1.pts[k]); if (j < 0) break; if (this.tdist(T2.pts[j], T1.pts[k]) < 1e-6) break; if (T2.pts.length === before) break; }
        if (j >= 0 && this.tdist(T2.pts[j], T1.pts[k]) < 1e-6) { const pa = trace(T1, k), pb = trace(T2, j); path = T1 === A ? [...pa.reverse(), ...pb.slice(1)] : [...pb.reverse(), ...pa.slice(1)]; }
      }
    }
    this.tree = edges;
    const ok = !!path, rawLen = ok ? this.pathLen(path) : 0;
    if (ok && this.smooth) path = this.shortcut(path);
    this.path = ok ? this.densify(path) : [];
    this.stats = { ...this.stats, ok, exp: null, nodes: A.pts.length + B.pts.length - (connect ? 0 : 1), ms: performance.now() - t0, len: ok ? this.pathLen(path) * STEP : 0, rawLen: rawLen * STEP, msg: ok ? '' : 'gave up after ' + MAX + ' nodes' };
    let straightHits = 0; for (let k = 0; k <= 60; k++) { const q = this.lerp(this.start, this.goal, k / 60); if (this.cs[q[1] * N + q[0]]) straightHits++; } this.stats.straightBlocked = straightHits > 0;
    this.anim = 0; this.cur = this.start.slice(); this.hooks.change && this.hooks.change(this);
  }
  // Cartesian straight line: move the hand along the segment from its start to its goal position in
  // 1 cm steps, solving inverse kinematics at each step and keeping the elbow branch closest to the
  // previous pose. It fails where the line leaves the reachable annulus, where staying on the line
  // would need a sudden elbow flip (a singularity, arm fully stretched or folded), or where a pose collides.
  planLine() {
    const t0 = performance.now(), a0 = [ang(this.start[0]), ang(this.start[1])], g0 = [ang(this.goal[0]), ang(this.goal[1])];
    const P = fk(...a0), Q = fk(...g0), D = Math.hypot(Q.hx - P.hx, Q.hy - P.hy), M = Math.max(2, Math.ceil(D / 0.01));
    const dw = (x, y) => Math.atan2(Math.sin(x - y), Math.cos(x - y));
    let prev = a0, cfgs = [a0], msg = "", fail = null;
    for (let k = 1; k <= M; k++) {
      const f = k / M, x = P.hx + (Q.hx - P.hx) * f, y = P.hy + (Q.hy - P.hy) * f, sols = ik(x, y);
      if (!sols) { msg = `out of reach ${(f * 100).toFixed(0)}% of the way: the line leaves the reachable ring`; fail = [x, y]; break; }
      const pick = sols.map(s => ({ s, d: Math.abs(dw(s[0], prev[0])) + Math.abs(dw(s[1], prev[1])) })).sort((p, q) => p.d - q.d)[0];
      if (pick.d > 0.35) { msg = `singular ${(f * 100).toFixed(0)}% of the way: the elbow would have to flip`; fail = [x, y]; break; }
      if (this.collides(...pick.s)) { msg = `collides ${(f * 100).toFixed(0)}% of the way`; fail = [x, y]; break; }
      prev = pick.s; cfgs.push(prev);
    }
    const ok = !fail, cells = []; for (const q of cfgs) { const cc = [cell(q[0]), cell(q[1])]; const l = cells[cells.length - 1]; if (!l || l[0] !== cc[0] || l[1] !== cc[1]) cells.push(cc); }
    // the line ends at the goal hand position, but possibly on the other elbow branch
    const end = cells[cells.length - 1], otherElbow = ok && (end[0] !== this.goal[0] || end[1] !== this.goal[1]) && Math.abs(dw(prev[1], g0[1])) > 0.2;
    if (otherElbow) msg = 'reached the goal point with the other elbow pose';
    this.path = cells; this.failPt = fail;
    // joint travel measured like the other planners: Euclidean length in (θ1, θ2)
    let jl = 0; for (let i = 1; i < cfgs.length; i++) jl += Math.hypot(dw(cfgs[i][0], cfgs[i - 1][0]), dw(cfgs[i][1], cfgs[i - 1][1]));
    this.stats = { ...this.stats, ok, exp: null, nodes: cfgs.length, ms: performance.now() - t0, len: jl, hand: D, msg, straightBlocked: false };
    this.anim = 0; this.cur = this.start.slice(); this.hooks.change && this.hooks.change(this);
  }
  // shortest-way joint interpolation (each joint takes the shorter way round)
  lerp(a, b, f) { return [0, 1].map(k => { let d = b[k] - a[k]; if (d > N / 2) d -= N; if (d < -N / 2) d += N; return wrap(Math.round(a[k] + d * f)); }); }
  tick(dt) {
    if (this.path && this.path.length && this.anim < this.path.length - 1) { this.anim = Math.min(this.path.length - 1, this.anim + dt * 40); this.cur = this.path[Math.floor(this.anim)]; }
  }
  // ── layout ──
  layout() {
    const r = this.cv.getBoundingClientRect(), dpr = devicePixelRatio || 1;
    if (this.cv.width !== Math.round(r.width * dpr) || this.cv.height !== Math.round(r.height * dpr)) { this.cv.width = Math.round(r.width * dpr); this.cv.height = Math.round(r.height * dpr); }
    const W = r.width, H = r.height, pad = 32;
    if (W < 560) { // narrow: stack workspace above C-space
      const side = Math.max(120, Math.min(W - 44, (H - 110) / 2)), x0 = (W - side) / 2 + 10;
      this.L = { W, H, dpr, side, narrow: true, ws: { x: x0, y: 30, s: side }, cs: { x: x0, y: 30 + side + 50, s: side } };
      return;
    }
    const side = Math.max(120, Math.min((W - pad * 3) / 2, H - 80)), top = Math.max(40, (H - side) / 2);
    const x0 = (W - side * 2 - pad) / 2;
    this.L = { W, H, dpr, side, ws: { x: x0, y: top, s: side }, cs: { x: x0 + side + pad, y: top, s: side } };
  }
  w2s(x, y) { const { ws } = this.L; return [ws.x + (x + EXT) / (2 * EXT) * ws.s, ws.y + (EXT - y) / (2 * EXT) * ws.s]; }
  s2w(px, py) { const { ws } = this.L; return [(px - ws.x) / ws.s * 2 * EXT - EXT, EXT - (py - ws.y) / ws.s * 2 * EXT]; }
  c2s(i, j) { const { cs } = this.L; return [cs.x + (i + .5) / N * cs.s, cs.y + (1 - (j + .5) / N) * cs.s]; }
  s2c(px, py) { const { cs } = this.L; return [Math.floor((px - cs.x) / cs.s * N), Math.floor((1 - (py - cs.y) / cs.s) * N)]; }
  inWS(px, py) { const { ws } = this.L; return px >= ws.x && py >= ws.y && px < ws.x + ws.s && py < ws.y + ws.s; }
  inCS(px, py) { const { cs } = this.L; return px >= cs.x && py >= cs.y && px < cs.x + cs.s && py < cs.y + cs.s; }
  bind() {
    const pos = e => { const r = this.cv.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
    this.cv.addEventListener('pointerdown', e => {
      const [px, py] = pos(e);
      if (this.inWS(px, py)) {
        const [x, y] = this.s2w(px, py), k = this.obs.findIndex(o => Math.hypot(o.x - x, o.y - y) < o.r + 0.08);
        if (k >= 0) { this.drag = { k, dx: this.obs[k].x - x, dy: this.obs[k].y - y }; this.cv.setPointerCapture(e.pointerId); return; }
        if (this.editMode) { this.addDisc(x, y); return; } // edit mode: a click on empty space adds a disc
        const sols = ik(x, y); if (!sols) return this.hooks.toast && this.hooks.toast('Out of reach: the arm is 1.8 m long');
        const cand = sols.map(([a, b]) => [cell(a), cell(b)]).filter(c => !this.cs[c[1] * N + c[0]]);
        if (!cand.length) return this.hooks.toast && this.hooks.toast('Both elbow poses for that point collide');
        const which = e.shiftKey || e.button === 2 ? 'start' : 'goal';
        // prefer the elbow solution closer (in joint space) to the current one
        const ref = this[which], dist = c => [0, 1].reduce((a, k) => a + Math.min(Math.abs(c[k] - ref[k]), N - Math.abs(c[k] - ref[k])), 0);
        cand.sort((a, b) => dist(a) - dist(b)); this[which] = cand[0]; if (which === 'start') this.cur = cand[0].slice();
        this.plan();
      } else if (this.inCS(px, py)) {
        const c = this.s2c(px, py).map(wrap); if (this.cs[c[1] * N + c[0]]) return this.hooks.toast && this.hooks.toast('That pose collides (it is inside a C-space obstacle)');
        if (e.shiftKey || e.button === 2) { this.start = c; this.cur = c.slice(); } else this.goal = c;
        this.plan();
      }
    });
    this.cv.addEventListener('contextmenu', e => e.preventDefault());
    // double-click a disc to delete it; scroll over a disc to resize it
    this.cv.addEventListener('dblclick', e => { const [px, py] = pos(e); if (!this.inWS(px, py)) return; const [x, y] = this.s2w(px, py), k = this.obs.findIndex(o => Math.hypot(o.x - x, o.y - y) < o.r + 0.08); if (k >= 0) { this.obs.splice(k, 1); this.drag = null; this.refresh(); } });
    this.cv.addEventListener('wheel', e => { const [px, py] = pos(e); if (!this.inWS(px, py)) return; const [x, y] = this.s2w(px, py), o = this.obs.find(o => Math.hypot(o.x - x, o.y - y) < o.r + 0.08); if (!o) return; e.preventDefault(); o.r = Math.max(0.1, Math.min(0.6, o.r * (e.deltaY < 0 ? 1.08 : 1 / 1.08))); const now = performance.now(); if (!this.lastW || now - this.lastW > 60) { this.lastW = now; this.refresh(); } clearTimeout(this.wT); this.wT = setTimeout(() => this.refresh(), 120); }, { passive: false });
    this.cv.addEventListener('pointermove', e => {
      const [px, py] = pos(e);
      if (this.drag) {
        const [x, y] = this.s2w(px, py), o = this.obs[this.drag.k]; o.x = Math.max(-EXT + o.r, Math.min(EXT - o.r, x + this.drag.dx)); o.y = Math.max(-EXT + o.r, Math.min(EXT - o.r, y + this.drag.dy));
        const now = performance.now(); if (!this.lastC || now - this.lastC > 40) { this.lastC = now; this.compute(); }
        return;
      }
      this.hover = this.inCS(px, py) ? this.s2c(px, py).map(wrap) : null;
      this.cv.style.cursor = this.inWS(px, py) && this.obs.some(o => { const [x, y] = this.s2w(px, py); return Math.hypot(o.x - x, o.y - y) < o.r + .08; }) ? 'grab' : 'crosshair';
    });
    this.cv.addEventListener('pointerup', () => { if (this.drag) { this.drag = null; this.compute(); this.start = this.nearestFree(this.start); this.goal = this.nearestFree(this.goal); this.cur = this.start.slice(); this.plan(); } });
    this.cv.addEventListener('pointerleave', () => { this.hover = null; });
  }
  addDisc(x, y, r = 0.22) {
    if (this.obs.length >= 10) return this.hooks.toast && this.hooks.toast('Up to 10 discs');
    if (Math.hypot(x, y) < r + 0.2) return this.hooks.toast && this.hooks.toast('Too close to the base');
    this.obs.push({ x, y, r }); this.refresh();
  }
  clearDiscs() { this.obs = []; this.refresh(); }
  // recompute C-space after an edit, then move start/goal off any new obstacle and replan
  refresh() { this.compute(); this.start = this.nearestFree(this.start); this.goal = this.nearestFree(this.goal); this.cur = this.start.slice(); this.plan(); }
  randomize(seed) {
    let a = seed * 9301 + 49297; const r = () => ((a = (a * 9301 + 49297) % 233280) / 233280);
    const n = 3 + Math.floor(r() * 3); this.obs = [];
    for (let t = 0; this.obs.length < n && t < 200; t++) {
      const rad = 0.6 + r() * 1.3, th = r() * Math.PI * 2, o = { x: Math.cos(th) * rad, y: Math.sin(th) * rad, r: 0.18 + r() * 0.22 };
      if (Math.hypot(o.x, o.y) < o.r + 0.25 || this.obs.some(p => Math.hypot(p.x - o.x, p.y - o.y) < p.r + o.r + 0.1)) continue; this.obs.push(o);
    }
    this.compute();
    // re-pick free start/goal far apart
    const free = []; for (let i = 0; i < N * N; i += 7) if (!this.cs[i]) free.push(i);
    if (free.length) { const s = free[Math.floor(r() * free.length)]; let best = s, bd = -1; for (const f of free) { const d = Math.min(Math.abs(f % N - s % N), N - Math.abs(f % N - s % N)) + Math.min(Math.abs(((f / N) | 0) - ((s / N) | 0)), N - Math.abs(((f / N) | 0) - ((s / N) | 0))); if (d > bd) { bd = d; best = f; } } this.start = [s % N, (s / N) | 0]; this.goal = [best % N, (best / N) | 0]; this.cur = this.start.slice(); }
    this.plan();
  }
  // ── drawing ──
  draw() {
    this.layout(); const c = this.cv.getContext('2d'), { W, H, dpr, ws, cs } = this.L;
    c.setTransform(dpr, 0, 0, dpr, 0, 0); c.fillStyle = PAPER; c.fillRect(0, 0, W, H);
    const label = (t, x, y) => { c.fillStyle = INK; c.font = '600 10px "Martian Mono", monospace'; c.textAlign = 'left'; c.fillText(t, x, y); };
    const nar = this.L.narrow || ws.s < 380;
    label(nar ? 'WORKSPACE · tap: goal · drag discs' : 'WORKSPACE · x, y (m) · click: goal · shift-click: start · drag the discs', ws.x, ws.y - 10);
    label(nar ? 'C-SPACE · θ1 →, θ2 ↑ (torus)' : 'CONFIGURATION SPACE · θ1 →, θ2 ↑ (both wrap: a torus)', cs.x, cs.y - 10);
    // workspace grid + reach circle
    c.save(); c.beginPath(); c.rect(ws.x, ws.y, ws.s, ws.s); c.clip();
    c.strokeStyle = 'rgba(31,78,140,0.08)'; c.lineWidth = 1;
    for (let v = -2; v <= 2; v += 0.25) { const [a] = this.w2s(v, 0), [, b] = this.w2s(0, v); c.beginPath(); c.moveTo(a, ws.y); c.lineTo(a, ws.y + ws.s); c.moveTo(ws.x, b); c.lineTo(ws.x + ws.s, b); c.stroke(); }
    const [ox, oy] = this.w2s(0, 0), px = ws.s / (2 * EXT);
    c.setLineDash([4, 4]); c.strokeStyle = 'rgba(27,36,48,0.35)'; c.beginPath(); c.arc(ox, oy, (L1 + L2) * px, 0, 7); c.stroke(); c.beginPath(); c.arc(ox, oy, (L1 - L2) * px, 0, 7); c.stroke(); c.setLineDash([]);
    this.obs.forEach((o, k) => { const [x, y] = this.w2s(o.x, o.y); c.fillStyle = OB_COLORS[k % 5] + '33'; c.strokeStyle = OB_COLORS[k % 5]; c.lineWidth = 1.6; c.beginPath(); c.arc(x, y, o.r * px, 0, 7); c.fill(); c.stroke();
      c.save(); c.clip(); c.strokeStyle = OB_COLORS[k % 5] + '88'; c.lineWidth = 1; for (let d = -o.r * px * 2; d < o.r * px * 2; d += 6) { c.beginPath(); c.moveTo(x + d, y - o.r * px); c.lineTo(x + d + o.r * px * 2, y + o.r * px); c.stroke(); } c.restore(); });
    // ghost arms along the path
    const armAt = (cfg, col, alpha, wid) => { const { ex, ey, hx, hy } = fk(ang(cfg[0]), ang(cfg[1])), [a, b] = this.w2s(ex, ey), [d, e] = this.w2s(hx, hy);
      c.globalAlpha = alpha; c.strokeStyle = col; c.lineWidth = wid; c.lineCap = 'round'; c.beginPath(); c.moveTo(ox, oy); c.lineTo(a, b); c.lineTo(d, e); c.stroke(); c.globalAlpha = 1; return [a, b, d, e]; };
    if (this.path && this.path.length) { const k = Math.max(1, Math.floor(this.path.length / 14)); for (let i = 0; i < this.path.length; i += k) armAt(this.path[i], '#1f4e8c', 0.16, 4); }
    // end-effector trace
    if (this.path && this.path.length > 1) { c.strokeStyle = (globalThis.SF_PAL?.acc || '#0284c7'); c.lineWidth = 1.4; c.setLineDash([3, 3]); c.beginPath(); this.path.forEach((p, i) => { const { hx, hy } = fk(ang(p[0]), ang(p[1])), [x, y] = this.w2s(hx, hy); i ? c.lineTo(x, y) : c.moveTo(x, y); }); c.stroke(); c.setLineDash([]); }
    armAt(this.start, INK, 0.25, 3); armAt(this.goal, (globalThis.SF_PAL?.acc || '#0284c7'), 0.45, 3);
    if (this.method === 'line') { // the intended straight hand line, and where it broke
      const P = fk(ang(this.start[0]), ang(this.start[1])), Q = fk(ang(this.goal[0]), ang(this.goal[1])), [x1, y1] = this.w2s(P.hx, P.hy), [x2, y2] = this.w2s(Q.hx, Q.hy);
      c.strokeStyle = 'rgba(27,36,48,0.45)'; c.lineWidth = 1; c.beginPath(); c.moveTo(x1, y1); c.lineTo(x2, y2); c.stroke();
      if (this.failPt) { const [fx, fy] = this.w2s(...this.failPt); c.strokeStyle = '#c92a2a'; c.lineWidth = 2.4; c.beginPath(); c.moveTo(fx - 7, fy - 7); c.lineTo(fx + 7, fy + 7); c.moveTo(fx + 7, fy - 7); c.lineTo(fx - 7, fy + 7); c.stroke(); }
    }
    if (this.hover && !this.drag) armAt(this.hover, this.cs[this.hover[1] * N + this.hover[0]] ? '#c92a2a' : '#0f766e', 0.6, 3);
    const [a, b, d, e] = armAt(this.cur, INK, 1, 7);
    armAt(this.cur, PAPER, 1, 3.5);
    for (const [x, y, r] of [[ox, oy, 7], [a, b, 5], [d, e, 4]]) { c.fillStyle = PAPER; c.strokeStyle = INK; c.lineWidth = 1.8; c.beginPath(); c.arc(x, y, r, 0, 7); c.fill(); c.stroke(); }
    c.restore(); c.strokeStyle = INK; c.lineWidth = 1.4; c.strokeRect(ws.x + .5, ws.y + .5, ws.s, ws.s);
    // C-space image
    if (!this.csImg) {
      const img = document.createElement('canvas'); img.width = img.height = N; const g = img.getContext('2d'), id = g.createImageData(N, N);
      const rgb = h => [parseInt(h.slice(1, 3), 16), parseInt(h.slice(3, 5), 16), parseInt(h.slice(5, 7), 16)];
      for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) { const v = this.cs[j * N + i], o = ((N - 1 - j) * N + i) * 4;
        const col = !v ? [255, 255, 255] : v === 255 ? [214, 223, 235] : rgb(OB_COLORS[(v - 1) % 5]).map(x => Math.round(x * 0.75 + 255 * 0.25));
        id.data.set([...col, 255], o); }
      g.putImageData(id, 0, 0); this.csImg = img;
    }
    c.imageSmoothingEnabled = false; c.drawImage(this.csImg, cs.x, cs.y, cs.s, cs.s);
    if (this.tree) { c.save(); c.beginPath(); c.rect(cs.x, cs.y, cs.s, cs.s); c.clip(); c.lineWidth = 0.8;
      for (const col of [0, 1]) { c.strokeStyle = col ? 'rgba(15,118,110,0.55)' : 'rgba(31,78,140,0.55)'; c.beginPath();
        for (const [p, q, t] of this.tree) { if (t !== col) continue; const dx = this.tdiff(p[0], q[0]), dy = this.tdiff(p[1], q[1]); const [x1, y1] = this.c2s(p[0] - .5, p[1] - .5), [x2, y2] = this.c2s(p[0] + dx - .5, p[1] + dy - .5); c.moveTo(x1, y1); c.lineTo(x2, y2); }
        c.stroke(); } c.restore(); }
    if (this.visited && this.path) { c.fillStyle = 'rgba(31,78,140,0.10)'; const s = cs.s / N; for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) if (this.visited[j * N + i] && !this.cs[j * N + i]) c.fillRect(cs.x + i * s, cs.y + (N - 1 - j) * s, s + .3, s + .3); }
    // axes ticks
    c.fillStyle = '#6b7280'; c.font = '500 9px "Martian Mono", monospace'; c.textAlign = 'center';
    for (const [t, l] of [[-Math.PI, '−π'], [-Math.PI / 2, '−π/2'], [0, '0'], [Math.PI / 2, 'π/2'], [Math.PI, 'π']]) { const f = (t + Math.PI) / (2 * Math.PI); c.fillText(l, cs.x + f * cs.s, cs.y + cs.s + 13); c.textAlign = 'right'; c.fillText(l, cs.x - 4, cs.y + (1 - f) * cs.s + 3); c.textAlign = 'center'; }
    // path in C-space (break at wrap-around)
    if (this.path && this.path.length > 1) {
      c.strokeStyle = (globalThis.SF_PAL?.acc || '#0284c7'); c.lineWidth = 2.2; c.beginPath(); let prev = null;
      for (const p of this.path) { const [x, y] = this.c2s(p[0], p[1]); if (prev && (Math.abs(p[0] - prev[0]) > N / 2 || Math.abs(p[1] - prev[1]) > N / 2)) c.moveTo(x, y); else if (prev) c.lineTo(x, y); else c.moveTo(x, y); prev = p; }
      c.stroke();
    }
    const dot = (cfg, fill, r) => { const [x, y] = this.c2s(cfg[0], cfg[1]); c.fillStyle = fill; c.strokeStyle = INK; c.lineWidth = 1.5; c.beginPath(); c.arc(x, y, r, 0, 7); c.fill(); c.stroke(); };
    dot(this.start, PAPER, 5); dot(this.goal, (globalThis.SF_PAL?.acc || '#0284c7'), 5); dot(this.cur, INK, 3.5);
    if (this.hover) { const [x, y] = this.c2s(this.hover[0], this.hover[1]); c.strokeStyle = INK; c.lineWidth = 1; c.beginPath(); c.moveTo(x - 7, y); c.lineTo(x + 7, y); c.moveTo(x, y - 7); c.lineTo(x, y + 7); c.stroke(); }
    c.strokeStyle = INK; c.lineWidth = 1.4; c.strokeRect(cs.x + .5, cs.y + .5, cs.s, cs.s);
  }
}
export const ARM = { N, L1, L2, ang };
