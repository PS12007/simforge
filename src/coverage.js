// Coverage planning (robot vacuum / lawn mower): visit every reachable bit of floor with a round tool.
// Strategies: boustrophedon lanes stitched with BFS (+ an edge clean-up pass), random bounce (Roomba-style),
// and greedy nearest-dirty-spot. With a fleet, the floor is split into geodesic regions (farthest-point
// seeds + multi-source BFS, then balanced by area); each robot cleans its region, then helps anywhere.
import { rng } from './grid.js';

const R = 1.5;          // tool radius in cells (0.375 m → 0.75 m wide brush)
const LANE = 3;         // lane spacing = brush width: no gaps, minimal overlap
const D8 = [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]];
export const BOT_COLORS = ['#1f4e8c', '#d946ef', '#0f766e', '#7c3aed'];

export const COVER_STRATS = [
  { id: 'lawn', name: 'Boustrophedon', color: '#1f4e8c', blurb: 'Sweeps parallel lanes one brush-width apart, like mowing a lawn. When a lane ends it jumps (by BFS) to the nearest unswept lane. Lanes miss thin strips along walls, so it finishes with a clean-up pass over the leftovers, as real robot vacuums do.' },
  { id: 'random', name: 'Random bounce', color: '#0284c7', blurb: 'Drives straight until it hits something, then turns a random amount. No map, no memory: early robot vacuums worked like this. Coverage climbs fast, then crawls as it keeps re-cleaning the same spots.' },
  { id: 'spiral', name: 'Greedy nearest-dirt', color: '#0f766e', blurb: 'Always drives (by BFS) to the closest patch of floor that is still dirty. No plan, just memory of what is clean. Thorough, but the greedy choices zig-zag and leave islands it must come back for.' },
];

export class Coverage {
  constructor(world, strategy = 'lawn', seed = 7, nBots = 1) {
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
    this.owner = new Uint8Array(W * H); // which bot's region a centre cell belongs to (fleet)
    this.n = Math.max(1, nBots | 0);
    if (this.n > 1) this.partition(q);
    this.t = 0; this.done = false; this.curve = [[0, 0]]; this.speed = 4.8; // cells/s = 1.2 m/s
    // bots leave the dock one after another, spread over the free cells around it
    const dock = [s];
    for (let r = 2; dock.length < this.n && r < 12; r++) for (const [dx, dy] of D8) { const x = s[0] + dx * r, y = s[1] + dy * r; if (dock.length < this.n && this.reach[y * W + x] && !dock.some(d => Math.hypot(d[0] - x, d[1] - y) < 2)) dock.push([x, y]); }
    this.bots = Array.from({ length: this.n }, (_, k) => {
      const p = dock[k] || s;
      return { k, color: this.n > 1 ? BOT_COLORS[k] : null, pose: { x: p[0] + .5, y: p[1] + .5, th: strategy === 'random' ? this.rand() * Math.PI * 2 : 0 }, dist: 0, trail: [[p[0] + .5, p[1] + .5]], route: null, ri: 0, cleanup: false, idle: false, helping: false };
    });
    for (const b of this.bots) this.paint(b);
    if (strategy === 'lawn') for (const b of this.bots) b.route = this.planLawn(b);
  }
  // farthest-point seeds (geodesic), multi-source BFS regions, then a few rounds of re-seeding at region
  // centroids so the areas come out roughly equal
  partition(order) {
    const W = this.W, N = W * this.H, cells = order;
    const dist = new Float32Array(N).fill(Infinity), bfsFrom = srcs => {
      const d = new Float32Array(N).fill(Infinity), lab = new Uint8Array(N), q = [];
      srcs.forEach((s, k) => { d[s] = 0; lab[s] = k; q.push(s); });
      for (let h = 0; h < q.length; h++) { const u = q[h], x = u % W, y = (u / W) | 0; for (const [dx, dy] of D8) { const nx = x + dx, ny = y + dy, v = ny * W + nx; if (nx < 0 || ny < 0 || nx >= W || ny >= this.H || !this.reach[v] || d[v] <= d[u] + 1) continue; d[v] = d[u] + 1; lab[v] = lab[u]; q.push(v); } }
      return { d, lab };
    };
    let seeds = [cells[0]];
    while (seeds.length < this.n) { const { d } = bfsFrom(seeds); let best = seeds[0], bd = -1; for (const c of cells) if (d[c] > bd && isFinite(d[c])) { bd = d[c]; best = c; } seeds.push(best); }
    let lab;
    for (let it = 0; it < 6; it++) {
      lab = bfsFrom(seeds).lab;
      // move each seed to the region cell closest to its centroid
      seeds = seeds.map((s, k) => { let sx = 0, sy = 0, n = 0; for (const c of cells) if (lab[c] === k) { sx += c % W; sy += (c / W) | 0; n++; } if (!n) return s; sx /= n; sy /= n; let b = s, bd = Infinity; for (const c of cells) if (lab[c] === k) { const d = (c % W - sx) ** 2 + (((c / W) | 0) - sy) ** 2; if (d < bd) { bd = d; b = c; } } return b; });
    }
    for (const c of cells) this.owner[c] = lab[c];
    void dist;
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
  paint(b) { this.covered += this.stamp(b.pose.x, b.pose.y, this.cov); }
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
  mine(b, i) { return this.n === 1 || this.owner[i] === b.k; }
  // lanes: columns x ≡ 1 (mod LANE) inside the bot's region. Sweep, then BFS to the nearest unswept lane cell.
  planLawn(b) {
    const W = this.W, H = this.H, lane = new Uint8Array(W * H), done = new Uint8Array(W * H);
    for (let i = 0; i < W * H; i++) if (this.reach[i] && (i % W) % LANE === 1 && this.mine(b, i)) lane[i] = 1;
    const route = []; let u = Math.floor(b.pose.y) * W + Math.floor(b.pose.x), dir = 1;
    for (let guard = 0; guard < 4000; guard++) {
      if (lane[u]) {
        let x = u % W, y = (u / W) | 0;
        while (true) { done[y * W + x] = 1; route.push(y * W + x); const ny = y + dir; if (ny < 0 || ny >= H || !lane[ny * W + x] || done[ny * W + x]) break; y = ny; }
        u = y * W + x; dir = -dir;
      }
      const p = this.bfs(u, i => lane[i] && !done[i]);
      if (!p) break;
      for (const k of p) route.push(k);
      u = p[p.length - 1];
      const x = u % W, y = (u / W) | 0; let up = 0, dn = 0;
      for (let k = y - 1; k >= 0 && lane[k * W + x] && !done[k * W + x]; k--) up++;
      for (let k = y + 1; k < H && lane[k * W + x] && !done[k * W + x]; k++) dn++;
      dir = dn >= up ? 1 : -1;
    }
    return route.map(i => [i % W + .5, ((i / W) | 0) + .5]);
  }
  // nearest reachable centre (own region first, then anywhere) whose brush would clean ≥ 3 dirty cells
  nextGreedy(b) {
    const W = this.W, u = Math.floor(b.pose.y) * W + Math.floor(b.pose.x);
    const dirty = i => { const cx = i % W, cy = (i / W) | 0; let n = 0; for (let y = cy - 1; y <= cy + 1; y++) for (let x = cx - 1; x <= cx + 1; x++) { const j = y * W + x; if (this.target[j] && !this.cov[j]) n++; } return n >= 3; };
    let p = b.helping ? null : this.bfs(u, i => this.mine(b, i) && dirty(i));
    if (!p && this.n > 1) { b.helping = true; p = this.bfs(u, i => dirty(i) && !this.bots.some(o => o !== b && o.aim === i)); }
    if (p) b.aim = p[p.length - 1];
    return p ? p.map(i => [i % W + .5, ((i / W) | 0) + .5]) : null;
  }
  stepBot(b, dt) {
    let move = this.speed * dt;
    if (this.strategy === 'random') {
      const g = this.inf, nx = b.pose.x + Math.cos(b.pose.th) * move, ny = b.pose.y + Math.sin(b.pose.th) * move;
      if (g.get(Math.floor(nx), Math.floor(ny))) b.pose.th += Math.PI * (0.5 + this.rand());
      else { b.pose.x = nx; b.pose.y = ny; b.dist += move; }
    } else {
      while (move > 0) {
        if (!b.route || b.ri >= b.route.length) {
          if (this.strategy === 'lawn' && !b.cleanup) { b.cleanup = true; if (b.k === 0) { this.lanesT = this.t; this.lanesPct = this.pct(); } }
          const p = this.nextGreedy(b); if (!p) { b.idle = true; break; } b.route = p; b.ri = 0;
        }
        const [tx, ty] = b.route[b.ri], dx = tx - b.pose.x, dy = ty - b.pose.y, d = Math.hypot(dx, dy);
        if (d < 1e-6) { b.ri++; continue; }
        b.pose.th = Math.atan2(dy, dx);
        const k = Math.min(move, d); b.pose.x += dx / d * k; b.pose.y += dy / d * k; b.dist += k; move -= k;
        if (k === d) b.ri++;
        this.paint(b);
      }
    }
    this.paint(b);
    const last = b.trail[b.trail.length - 1]; if (Math.hypot(last[0] - b.pose.x, last[1] - b.pose.y) > 0.5) b.trail.push([b.pose.x, b.pose.y]);
  }
  step(dt) {
    if (this.done) return;
    this.t += dt;
    for (const b of this.bots) if (!b.idle) this.stepBot(b, dt);
    if (this.t - this.curve[this.curve.length - 1][0] > 0.5) this.curve.push([this.t, this.pct()]);
    if (this.pct() >= 99.5 || this.t > 900 || this.bots.every(b => b.idle)) this.done = true;
    if (this.done) this.curve.push([this.t, this.pct()]);
  }
  // single-bot compatibility for the UI
  get pose() { return this.bots[0].pose; }
  get trail() { return this.bots[0].trail; }
  get cleanup() { return this.bots[0].cleanup; }
  get dist() { return this.bots.reduce((a, b) => a + b.dist, 0); }
  pct() { return this.total ? this.covered / this.total * 100 : 0; }
  // swept area / covered area: 1.0 = never cleaned anything twice
  overlap() { return this.covered ? (this.dist * 2 * R) / this.covered : 0; }
}
