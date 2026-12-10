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
  { id: 'stc', name: 'Spanning-tree (STC)', color: '#7c3aed', blurb: 'Gabriely & Rimon 2001. Lays a grid of cells twice the brush width, grows a spanning tree over the free ones, then drives around the tree with it on one side: every coarse cell is swept exactly once and the loop ends where it began. Cells next to walls that do not fill a whole coarse cell get a clean-up pass.' },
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
    if (strategy === 'stc') for (const b of this.bots) b.route = this.planSTC(b);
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
  // Spanning Tree Coverage. Coarse cells are 2×LANE fine cells; each holds 4 sub-cells (one brush each).
  // A coarse cell is free when its 4×4 inner block is reachable; a tree edge also needs the strips joining
  // the two blocks. Each coarse cell starts as a little loop through its sub-cells; every tree edge cuts the
  // two facing sides and splices the neighbours' loops together, which leaves one cycle around the tree.
  planSTC(b) {
    const W = this.W, H = this.H, C = 2 * LANE, ok = (x, y) => x >= 0 && y >= 0 && x < W && y < H && this.reach[y * W + x] && this.mine(b, y * W + x);
    let best = null;
    for (let oy = 0; oy < C; oy++) for (let ox = 0; ox < C; ox++) {
      const MW = Math.floor((W - ox) / C), MH = Math.floor((H - oy) / C), free = new Uint8Array(MW * MH); let n = 0;
      for (let j = 0; j < MH; j++) for (let i = 0; i < MW; i++) {
        let f = true; for (let y = 1; y <= 4 && f; y++) for (let x = 1; x <= 4; x++) if (!ok(ox + i * C + x, oy + j * C + y)) { f = false; break; }
        if (f) { free[j * MW + i] = 1; n++; }
      }
      if (!best || n > best.n) best = { ox, oy, MW, MH, free, n };
    }
    const { ox, oy, MW, MH, free } = best; if (!best.n) return [];
    const edgeOK = (i, j, di, dj) => { // the two strips between neighbouring inner blocks
      for (const t of [1, 4]) for (let k = 4; k <= 7; k++) { const x = ox + i * C + (di ? k : t), y = oy + j * C + (dj ? k : t); if (!ok(x, y)) return false; }
      return true;
    };
    const seen = new Uint8Array(MW * MH), DIRS = [[1, 0], [0, 1], [-1, 0], [0, -1]];
    const pos = id => { const m = id >> 2, q = id & 3, sx = q === 1 || q === 2 ? 1 : 0, sy = q >= 2 ? 1 : 0; return [ox + (m % MW) * C + sx * LANE + 1.5, oy + ((m / MW) | 0) * C + sy * LANE + 1.5]; };
    // narrow doorways split the coarse cells into islands: cover each with its own tree, nearest island next
    const route = []; let px = b.pose.x, py = b.pose.y, trees = 0, treeCells = 0;
    for (let guard = 0; guard < MW * MH; guard++) {
      let root = -1, rd = Infinity;
      for (let m = 0; m < MW * MH; m++) if (free[m] && !seen[m]) { const d = Math.hypot(ox + (m % MW) * C + 3 - px, oy + ((m / MW) | 0) * C + 3 - py); if (d < rd) { rd = d; root = m; } }
      if (root < 0) break;
      const tree = [], comp = [root], stack = [[root, 0]]; seen[root] = 1;
      while (stack.length) { // DFS that prefers to keep its heading: long straight runs
        const [m, h] = stack[stack.length - 1], i = m % MW, j = (m / MW) | 0; let moved = false;
        for (let r = 0; r < 4; r++) {
          const d = (h + r) % 4, [di, dj] = DIRS[d], ni = i + di, nj = j + dj, n = nj * MW + ni;
          if (ni < 0 || nj < 0 || ni >= MW || nj >= MH || !free[n] || seen[n]) continue;
          if (!edgeOK(Math.min(i, ni), Math.min(j, nj), di !== 0, dj !== 0)) continue;
          seen[n] = 1; comp.push(n); tree.push([Math.min(m, n), Math.max(m, n)]); stack.push([n, d]); moved = true; break;
        }
        if (!moved) stack.pop();
      }
      if (comp.length < (this.stcMin ?? Infinity) && trees) continue; // other islands: measured slower than leaving them to the clean-up pass (Office 449–499 s vs 423 s)
      // sub-cell graph: id = m*4 + q, q: 0 TL, 1 TR, 2 BR, 3 BL; each coarse cell starts as the loop TL–TR–BR–BL
      const nb = new Map(), link = (x, y) => { (nb.get(x) || nb.set(x, new Set()).get(x)).add(y); (nb.get(y) || nb.set(y, new Set()).get(y)).add(x); }, cut = (x, y) => { nb.get(x)?.delete(y); nb.get(y)?.delete(x); };
      for (const m of comp) for (let q = 0; q < 4; q++) link(m * 4 + q, m * 4 + (q + 1) % 4);
      for (const [x, c] of tree) {
        if (c === x + 1) { cut(x * 4 + 1, x * 4 + 2); cut(c * 4 + 0, c * 4 + 3); link(x * 4 + 1, c * 4 + 0); link(x * 4 + 2, c * 4 + 3); } // x left of c
        else { cut(x * 4 + 3, x * 4 + 2); cut(c * 4 + 0, c * 4 + 1); link(x * 4 + 3, c * 4 + 0); link(x * 4 + 2, c * 4 + 1); }               // x above c
      }
      let start = root * 4, sd = Infinity; for (let q = 0; q < 4; q++) { const [x, y] = pos(root * 4 + q), d = Math.hypot(x - px, y - py); if (d < sd) { sd = d; start = root * 4 + q; } }
      const cyc = [start]; let prev = -1, cur = start;
      for (let g = 0; g < nb.size + 2; g++) { const nxt = [...nb.get(cur)].find(v => v !== prev); if (nxt == null || nxt === start) break; prev = cur; cur = nxt; cyc.push(cur); }
      cyc.push(start);
      const s0 = pos(start), u = Math.floor(py) * W + Math.floor(px), goal = Math.floor(s0[1]) * W + Math.floor(s0[0]);
      const lead = u === goal ? [] : this.bfs(u, i => i === goal);
      if (!lead && u !== goal) continue; // island not reachable from here (another bot's region)
      for (const i of lead || []) route.push([i % W + .5, ((i / W) | 0) + .5]);
      for (const id of cyc) route.push(pos(id));
      [px, py] = s0; trees++; treeCells += comp.length;
    }
    this.stcInfo = { cells: best.n, trees, treeCells };
    return route;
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
          if ((this.strategy === 'lawn' || this.strategy === 'stc') && !b.cleanup) { b.cleanup = true; if (b.k === 0) { this.lanesT = this.t; this.lanesPct = this.pct(); } }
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
