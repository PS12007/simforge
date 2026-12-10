// Coverage planning (robot vacuum / lawn mower): visit every reachable bit of floor with a round tool.
// Strategies: boustrophedon lanes stitched with BFS (+ an edge clean-up pass), random bounce (Roomba-style),
// and greedy nearest-dirty-spot.
import { rng } from './grid.js';

const R = 1.5;          // tool radius in cells (0.375 m → 0.75 m wide brush)
const LANE = 3;         // lane spacing = brush width: no gaps, minimal overlap
const D8 = [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]];

export const COVER_STRATS = [
  { id: 'lawn', name: 'Boustrophedon', color: '#1f4e8c', blurb: 'Sweeps parallel lanes one brush-width apart, like mowing a lawn. When a lane ends it jumps (by BFS) to the nearest unswept lane. Lanes miss thin strips along walls, so it finishes with a clean-up pass over the leftovers, as real robot vacuums do.' },
  { id: 'random', name: 'Random bounce', color: '#e2552c', blurb: 'Drives straight until it hits something, then turns a random amount. No map, no memory: early robot vacuums worked like this. Coverage climbs fast, then crawls as it keeps re-cleaning the same spots.' },
  { id: 'spiral', name: 'Greedy nearest-dirt', color: '#0f766e', blurb: 'Always drives (by BFS) to the closest patch of floor that is still dirty. No plan, just memory of what is clean. Thorough, but the greedy choices zig-zag and leave islands it must come back for.' },
];

export class Coverage {
  constructor(world, strategy = 'lawn', seed = 7) {
    this.strategy = strategy; this.grid = world.grid; this.inf = world.grid.inflate(1);
    const g = this.inf, W = g.w, H = g.h; this.W = W; this.H = H;
    this.rand = rng(seed * 31 + strategy.length);
    // reachable robot-centre cells from the start
    this.reach = new Uint8Array(W * H);
    const s = world.start, q = [s[1] * W + s[0]]; this.reach[q[0]] = 1;
    for (let h = 0; h < q.length; h++) { const u = q[h], x = u % W, y = (u / W) | 0; for (const [dx, dy] of D8) { const nx = x + dx, ny = y + dy; if (g.get(nx, ny)) continue; const v = ny * W + nx; if (!this.reach[v]) { this.reach[v] = 1; q.push(v); } } }
    // cleanable cells = free floor within the brush of some reachable centre
    this.target = new Uint8Array(W * H); this.total = 0;
    for (let i = 0; i < W * H; i++) if (this.reach[i]) this.stamp(i % W + .5, ((i / W) | 0) + .5, this.target);
    for (let i = 0; i < W * H; i++) if (this.target[i]) this.total++;
    this.cov = new Uint8Array(W * H); this.covered = 0;
    this.pose = { x: s[0] + .5, y: s[1] + .5, th: 0 }; this.t = 0; this.dist = 0; this.turns = 0; this.done = false;
    this.trail = [[this.pose.x, this.pose.y]]; this.curve = [[0, 0]];
    this.speed = 4.8; // cells/s = 1.2 m/s
    this.paint();
    if (strategy === 'lawn') this.route = this.planLawn(s); else this.route = null;
    this.ri = 0;
    if (strategy === 'random') this.pose.th = this.rand() * Math.PI * 2;
    if (strategy === 'spiral') this.route = this.planGreedy(s);
  }
  stamp(cx, cy, arr) {
    let n = 0;
    for (let y = Math.floor(cy - R); y <= Math.floor(cy + R); y++) for (let x = Math.floor(cx - R); x <= Math.floor(cx + R); x++) {
      if (x < 0 || y < 0 || x >= this.W || y >= this.H || this.grid.c[y * this.W + x] === 1) continue;
      if ((x + .5 - cx) ** 2 + (y + .5 - cy) ** 2 > R * R + .25) continue;
      const i = y * this.W + x; if (arr === this.target) { arr[i] = 1; continue; }
      if (!this.target[i]) continue;
      if (arr[i] < 255) { if (!arr[i]) n++; arr[i]++; }
    }
    return n;
  }
  paint() { this.covered += this.stamp(this.pose.x, this.pose.y, this.cov); }
  // BFS on reachable centres from cell u to the nearest cell satisfying want(i); returns cell path
  bfs(u, want) {
    const W = this.W, prev = new Int32Array(W * this.H).fill(-1), q = [u]; prev[u] = u;
    for (let h = 0; h < q.length; h++) {
      const a = q[h]; if (a !== u && want(a)) { const p = []; for (let k = a; k !== u; k = prev[k]) p.push(k); return p.reverse(); }
      const x = a % W, y = (a / W) | 0;
      for (const [dx, dy] of D8) { const nx = x + dx, ny = y + dy; if (nx < 0 || ny < 0 || nx >= W || ny >= this.H) continue; const v = ny * W + nx; if (!this.reach[v] || prev[v] >= 0) continue; if (dx && dy && (!this.reach[y * W + nx] || !this.reach[ny * W + x])) continue; prev[v] = a; q.push(v); }
    }
    return null;
  }
  // lanes: columns x ≡ 1 (mod LANE). Sweep a lane segment up or down, then BFS to the nearest unswept lane cell.
  planLawn(s) {
    const W = this.W, H = this.H, lane = new Uint8Array(W * H), done = new Uint8Array(W * H);
    for (let i = 0; i < W * H; i++) if (this.reach[i] && (i % W) % LANE === 1) lane[i] = 1;
    // lanes miss thin strips near walls → also add reachable cells next to walls on non-lane columns as "edge" targets
    const route = []; let u = s[1] * W + s[0], dir = 1;
    const mark = i => { const x = i % W; for (let y = 0; y < H; y++) { /* noop */ } done[i] = 1; };
    for (let guard = 0; guard < 4000; guard++) {
      // sweep along the lane in the current direction
      if (lane[u]) {
        let x = u % W, y = (u / W) | 0;
        while (true) { done[y * W + x] = 1; route.push(y * W + x); const ny = y + dir; if (ny < 0 || ny >= H || !lane[ny * W + x] || done[ny * W + x]) break; y = ny; }
        u = y * W + x; dir = -dir;
      }
      const p = this.bfs(u, i => lane[i] && !done[i]);
      if (!p) break;
      for (const k of p) route.push(k);
      u = p[p.length - 1];
      // pick the sweep direction that has more lane ahead
      const x = u % W, y = (u / W) | 0; let up = 0, dn = 0;
      for (let k = y - 1; k >= 0 && lane[k * W + x] && !done[k * W + x]; k--) up++;
      for (let k = y + 1; k < H && lane[k * W + x] && !done[k * W + x]; k++) dn++;
      dir = dn >= up ? 1 : -1;
    }
    void mark;
    return route.map(i => [i % W + .5, ((i / W) | 0) + .5]);
  }
  // wall-follow first lap then greedy-nearest-dirty (computed lazily while driving)
  planGreedy(s) { return [[s[0] + .5, s[1] + .5]]; }
  nextGreedy() {
    const W = this.W, u = Math.floor(this.pose.y) * W + Math.floor(this.pose.x);
    // nearest reachable centre whose brush would clean ≥ 3 dirty cells
    const p = this.bfs(u, i => {
      const cx = i % W + .5, cy = ((i / W) | 0) + .5; let n = 0;
      for (let y = Math.floor(cy - 1); y <= Math.floor(cy + 1); y++) for (let x = Math.floor(cx - 1); x <= Math.floor(cx + 1); x++) { const j = y * W + x; if (this.target[j] && !this.cov[j]) n++; }
      return n >= 3;
    });
    return p ? p.map(i => [i % W + .5, ((i / W) | 0) + .5]) : null;
  }
  step(dt) {
    if (this.done) return;
    this.t += dt; let move = this.speed * dt;
    if (this.strategy === 'random') {
      const g = this.inf, nx = this.pose.x + Math.cos(this.pose.th) * move, ny = this.pose.y + Math.sin(this.pose.th) * move;
      if (g.get(Math.floor(nx), Math.floor(ny))) { this.pose.th += Math.PI * (0.5 + this.rand()); this.turns++; }
      else { this.pose.x = nx; this.pose.y = ny; this.dist += move; }
    } else {
      while (move > 0) {
        if (!this.route || this.ri >= this.route.length) {
          if (this.strategy === 'spiral' || this.strategy === 'lawn') { if (this.strategy === 'lawn' && !this.cleanup) { this.cleanup = true; this.lanesT = this.t; this.lanesPct = this.pct(); } const p = this.nextGreedy(); if (!p) { this.done = true; break; } this.route = p; this.ri = 0; }
          else { this.done = true; break; }
        }
        const [tx, ty] = this.route[this.ri], dx = tx - this.pose.x, dy = ty - this.pose.y, d = Math.hypot(dx, dy);
        if (d < 1e-6) { this.ri++; continue; }
        const th = Math.atan2(dy, dx); if (Math.abs(((th - this.pose.th + 3 * Math.PI) % (2 * Math.PI)) - Math.PI) > 0.6) this.turns++;
        this.pose.th = th;
        const k = Math.min(move, d); this.pose.x += dx / d * k; this.pose.y += dy / d * k; this.dist += k; move -= k;
        if (k === d) this.ri++;
        this.paint();
      }
    }
    this.paint();
    const last = this.trail[this.trail.length - 1]; if (Math.hypot(last[0] - this.pose.x, last[1] - this.pose.y) > 0.5) this.trail.push([this.pose.x, this.pose.y]);
    if (this.t - this.curve[this.curve.length - 1][0] > 0.5) this.curve.push([this.t, this.pct()]);
    if (this.pct() >= 99.5 || this.t > 900) this.done = true;
    if (this.done) this.curve.push([this.t, this.pct()]);
  }
  pct() { return this.total ? this.covered / this.total * 100 : 0; }
  // swept area / covered area: 1.0 = never cleaned anything twice
  overlap() { return this.covered ? (this.dist * 2 * R) / this.covered : 0; }
}
