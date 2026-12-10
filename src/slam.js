// 2D LiDAR SLAM: log-odds occupancy mapping + correlative scan matching,
// with frontier-based autonomous exploration. The robot only ever sees noisy odometry
// and its LiDAR; the true pose is kept for scoring (ATE) and drawing.
import { Lidar, castRay, gauss, footprintClear, purePursuit, ROBOT_R } from './robot.js';
import { rng } from './grid.js';

const L_OCC = 0.85, L_FREE = -0.4, L_MIN = -4, L_MAX = 4.5;

export class Slam {
  constructor(world, opts = {}) {
    this.truth = world.grid; this.w = world.grid.w; this.h = world.grid.h;
    this.opts = { match: true, odomNoise: 1, beams: 120, ...opts };
    this.lidar = new Lidar({ beams: this.opts.beams, range: 32, noise: 0.02 });
    this.r = rng(4242);
    this.lo = new Float32Array(this.w * this.h); // log-odds
    this.pm = new Float32Array(this.w * this.h).fill(0); // occupied-evidence mirror (0 for free/unknown) for matching
    this.pose = { x: world.start[0] + 0.5, y: world.start[1] + 0.5, th: 0 };   // true
    this.est = { ...this.pose };                                               // estimate
    this.odo = { ...this.pose };                                               // dead-reckoning only
    this.trueTrail = []; this.estTrail = []; this.odoTrail = [];
    this.t = 0; this.path = null; this.idx = 0; this.done = false; this.errSum = 0; this.errN = 0; this.matchGain = 0;
    this.lastMatch = { dx: 0, dy: 0, dth: 0 }; this.lam = opts.lam ?? 20; this.every = opts.every ?? 1;
    this.bias = (this.r() < 0.5 ? -1 : 1) * (0.02 + this.r() * 0.02); // gyro bias rad/s
    this.sense(); this.integrate();
  }
  sense() { this.lidar.scan(this.truth, this.pose, this.r); }
  p(x, y) { const i = y * this.w + x; return 1 - 1 / (1 + Math.exp(this.lo[i])); }
  integrate() {
    const { x, y, th } = this.est, L = this.lidar, w = this.w;
    for (let i = 0; i < L.beams; i++) {
      const d = L.ranges[i], a = th + L.angle(i), ca = Math.cos(a), sa = Math.sin(a);
      const n = Math.floor(d * 2);
      let last = -1;
      for (let k = 0; k < n; k++) {
        const t = k / 2, qx = Math.floor(x + ca * t), qy = Math.floor(y + sa * t);
        if (qx < 0 || qy < 0 || qx >= w || qy >= this.h) break;
        const q = qy * w + qx; if (q === last) continue; last = q;
        this.lo[q] = Math.max(L_MIN, this.lo[q] + L_FREE); this.pm[q] = this.lo[q] > 0 ? 1 - 2 / (1 + Math.exp(this.lo[q])) : 0;
      }
      if (d < L.range - 0.01) {
        const qx = Math.floor(x + ca * (d + 0.1)), qy = Math.floor(y + sa * (d + 0.1));
        if (qx >= 0 && qy >= 0 && qx < w && qy < this.h) { const q = qy * w + qx; this.lo[q] = Math.min(L_MAX, this.lo[q] + L_OCC - L_FREE); this.pm[q] = this.lo[q] > 0 ? 1 - 2 / (1 + Math.exp(this.lo[q])) : 0; }
      }
    }
  }
  // Score of a candidate pose: bilinear map probability at each beam's endpoint pushed half a
  // cell into the surface (where the occupied cell centres sit), so the optimum is unbiased.
  score(px, py, pth, stride) {
    const L = this.lidar, w = this.w, pm = this.pm; let s = 0;
    for (let i = 0; i < L.beams; i += stride) {
      const d = L.ranges[i]; if (d >= L.range - 0.01) continue;
      const a = pth + L.angle(i), ex = px + Math.cos(a) * (d + 0.5) - 0.5, ey = py + Math.sin(a) * (d + 0.5) - 0.5;
      const cx = Math.floor(ex), cy = Math.floor(ey);
      if (cx < 0 || cy < 0 || cx >= w - 1 || cy >= this.h - 1) continue;
      const fx = ex - cx, fy = ey - cy, q = cy * w + cx;
      s += (pm[q] * (1 - fx) + pm[q + 1] * fx) * (1 - fy) + (pm[q + w] * (1 - fx) + pm[q + w + 1] * fx) * fy;
    }
    return s;
  }
  // Gaussian-blurred evidence field (separable 5-tap) for a smooth, well-conditioned score.
  blur() {
    const w = this.w, h = this.h, a = this.pm, tmp = this.tmp || (this.tmp = new Float32Array(w * h)), f = this.field || (this.field = new Float32Array(w * h));
    const k0 = 0.4, k1 = 0.24, k2 = 0.06;
    for (let y = 0; y < h; y++) for (let x = 2; x < w - 2; x++) { const i = y * w + x; tmp[i] = a[i] * k0 + (a[i - 1] + a[i + 1]) * k1 + (a[i - 2] + a[i + 2]) * k2; }
    for (let y = 2; y < h - 2; y++) for (let x = 0; x < w; x++) { const i = y * w + x; f[i] = tmp[i] * k0 + (tmp[i - w] + tmp[i + w]) * k1 + (tmp[i - 2 * w] + tmp[i + 2 * w]) * k2; }
  }
  match() {
    const e = this.est; let best = this.score(e.x, e.y, e.th, 2), bx = 0, by = 0, bt = 0; const base = best;
    for (let pass = 0; pass < 2; pass++) {
      const sp = pass ? 0.08 : 0.25, sa = pass ? 0.008 : 0.025;
      const cx = bx, cy = by, ct = bt;
      for (let it = -3; it <= 3; it++) for (let iy = -3; iy <= 3; iy++) for (let ix = -3; ix <= 3; ix++) {
        const dx = cx + ix * sp, dy = cy + iy * sp, dt = ct + it * sa;
        const s = this.score(e.x + dx, e.y + dy, e.th + dt, 2) - this.lam * (dx * dx + dy * dy) - this.lam * 100 * dt * dt; // odometry prior
        if (s > best + 1e-6) { best = s; bx = dx; by = dy; bt = dt; }
      }
    }
    this.lastMatch = { dx: bx, dy: by, dth: bt, gain: best - base };
    e.x += bx; e.y += by; e.th += bt;
  }
  // Frontier: known-free cell adjacent to unknown. BFS on the estimated map from est pose.
  isBad(x, y) { for (const b of this.bad || []) if (this.t - b[2] < 30 && Math.hypot(x + .5 - b[0], y + .5 - b[1]) < 2.5) return true; return false; } // blacklist entries expire after 30 s
  planFrontier(relaxed = false) {
    const w = this.w, h = this.h, N = w * h, lo = this.lo;
    const freeish = q => lo[q] < -0.5, unknown = q => Math.abs(lo[q]) <= 0.5;
    const M = relaxed === 2 ? 2 : 1, blocked = q => { const x = q % w, y = (q / w) | 0; for (let dy = -M; dy <= M; dy++) for (let dx = -M; dx <= M; dx++) { const xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= w || yy >= h || lo[yy * w + xx] > 0.6) return true; } return false; };
    const par = new Int32Array(N).fill(-1), q = new Int32Array(N);
    const s = Math.floor(this.est.y) * w + Math.floor(this.est.x); let qh = 0, qt = 0; q[qt++] = s; par[s] = s;
    let found = -1; const gain = this.opts.strategy === 'gain', dist = gain ? new Float32Array(N) : null, fronts = [];
    while (qh < qt) {
      const u = q[qh++]; const x = u % w, y = (u / w) | 0;
      if (u !== s && Math.hypot(x + 0.5 - this.est.x, y + 0.5 - this.est.y) > 4) {
        let fr = 0; for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) { const v = (y + dy) * w + x + dx; if (unknown(v)) fr++; }
        if (fr >= 1 && !this.isBad(x, y)) { if (!gain) { found = u; break; } fronts.push(u); }
      }
      for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [-1, -1], [1, -1], [-1, 1]]) {
        const nx = x + dx, ny = y + dy; if (nx < 1 || ny < 1 || nx >= w - 1 || ny >= h - 1) continue;
        const v = ny * w + nx; if (par[v] >= 0) continue;
        const near = Math.hypot(nx + 0.5 - this.est.x, ny + 0.5 - this.est.y) < 2.5; // let the robot leave a smeared spot
        if (near ? lo[v] > 1.5 : (!freeish(v) || (relaxed !== true && blocked(v)))) continue;
        par[v] = u; q[qt++] = v; if (gain) dist[v] = dist[u] + (dx && dy ? Math.SQRT2 : 1);
      }
    }
    // information gain (González-Baños & Latombe 2002): utility = unknown cells within sensing reach × e^(−λ·travel).
    // The current target gets a 30% bonus so the robot doesn't flip between two similar frontiers every replan.
    if (gain && fronts.length) {
      const R = 7, lam = 0.035; let best = -1;
      for (let k = 0; k < fronts.length; k += fronts.length > 600 ? 2 : 1) {
        const u = fronts[k], x = u % w, y = (u / w) | 0; let g = 0;
        for (let dy = -R; dy <= R; dy++) for (let dx = -R; dx <= R; dx++) {
          if (dx * dx + dy * dy > R * R) continue; const xx = x + dx, yy = y + dy;
          if (xx >= 0 && yy >= 0 && xx < w && yy < h && unknown(yy * w + xx)) g++;
        }
        let util = g * Math.exp(-lam * dist[u]);
        if (this.target && Math.hypot(x + 0.5 - this.target[0], y + 0.5 - this.target[1]) < 3) util *= 1.3;
        if (util > best) { best = util; found = u; }
      }
      this.gainBest = best;
    }
    if (found < 0) { this.path = null; return false; }
    const path = []; let i = found; while (true) { path.push([i % w + 0.5, ((i / w) | 0) + 0.5]); if (par[i] === i) break; i = par[i]; }
    path.reverse();
    // light smoothing: keep every other point
    this.path = path; this.idx = 0; this.target = [found % w + 0.5, ((found / w) | 0) + 0.5];
    return true;
  }
  step(dt) {
    if (this.done) return;
    this.t += dt;
    if (!this.path || this.idx >= this.path.length - 1 || this.replanT <= 0) {
      this.replanT = 1.2;
      // relaxed retry: doorways only one cell wider than the robot fail the 1-cell margin test
      // wide margin first (2 cells from walls), then 1 cell, then none for doorways barely wider than the robot
      if (this.planFrontier(2) || this.planFrontier() || this.planFrontier(true)) this.fails = 0;
      else if ((this.fails = (this.fails || 0) + 1) > 5) { if (this.bad && this.bad.some(b => this.t - b[2] < 30)) { this.bad = []; this.fails = 0; } else { this.done = true; return; } } // only blacklisted frontiers left: forgive them
    }
    this.replanT -= dt;
    // no frontier reachable right now: spin in place to look around, then retry
    let c = this.path ? purePursuit(this.est, this.path, this.idx, { vmax: 4.5, look: 1.6 }) : { v: 0, w: 1.6, idx: 0, done: false };
    // stuck recovery: pushing into something for 1 s → back up while turning, and give up on that frontier
    if (this.recover > 0) { this.recover -= dt; c = { v: -1.5, w: 1.4 * (this.recDir || 1), idx: this.idx, done: false }; }
    if (!this.path) this.replanT = Math.min(this.replanT, 0.6);
    this.idx = c.idx; if (c.done) { this.path = null; }
    // true motion with collision
    const nth = this.pose.th + c.w * dt;
    const nx = this.pose.x + Math.cos(nth) * c.v * dt, ny = this.pose.y + Math.sin(nth) * c.v * dt;
    let moved = 0; this.pose.th = nth;
    if (footprintClear(this.truth, nx, ny) >= ROBOT_R * 0.5) { moved = Math.hypot(nx - this.pose.x, ny - this.pose.y); this.pose.x = nx; this.pose.y = ny; }
    if (!(this.recover > 0) && c.v > 0.3 && moved < 0.25 * c.v * dt) this.stuckT = (this.stuckT || 0) + dt; else this.stuckT = 0;
    if (this.stuckT > 1) {
      this.stuckT = 0; this.recover = 0.9; this.recDir = this.r() < 0.5 ? -1 : 1; this.stucks = (this.stucks || 0) + 1;
      if (this.target) (this.bad = this.bad || []).push([this.target[0], this.target[1], this.t]);
      this.path = null; this.replanT = 0.9;
    }
    // noisy odometry
    const k = this.opts.odomNoise;
    const ov = moved * (1 + gauss(this.r) * 0.05 * k), ow = c.w * dt + (gauss(this.r) * 0.006 + this.bias * dt) * k;
    for (const P of [this.est, this.odo]) { P.th += ow; P.x += Math.cos(P.th) * ov; P.y += Math.sin(P.th) * ov; }
    this.sense();
    if (this.opts.match && (this.k = (this.k || 0) + 1) % this.every === 0) this.match();
    this.integrate();
    const err = Math.hypot(this.est.x - this.pose.x, this.est.y - this.pose.y); this.errSum += err * err; this.errN++;
    const push = (arr, p) => { const l = arr[arr.length - 1]; if (!l || Math.hypot(l[0] - p.x, l[1] - p.y) > 0.4) arr.push([p.x, p.y]); };
    push(this.trueTrail, this.pose); push(this.estTrail, this.est); push(this.odoTrail, this.odo);
    if (this.t > 400) this.done = true;
  }
  ate() { return this.errN ? Math.sqrt(this.errSum / this.errN) : 0; }
  drift() { return Math.hypot(this.odo.x - this.pose.x, this.odo.y - this.pose.y); }
  coverage() {
    // fraction of truly-free reachable-ish cells that are known in the map
    let known = 0, free = 0; const t = this.truth.c;
    for (let i = 0; i < t.length; i++) if (!t[i]) { free++; if (Math.abs(this.lo[i]) > 0.5) known++; }
    return known / free;
  }
  // Map accuracy: of cells the map is confident about, fraction agreeing with ground truth
  accuracy() {
    let agree = 0, n = 0; const t = this.truth.c;
    for (let i = 0; i < t.length; i++) { const l = this.lo[i]; if (Math.abs(l) < 1) continue; n++; if ((l > 0) === (t[i] === 1)) agree++; }
    return n ? agree / n : 0;
  }
}
