// Monte-Carlo localization (augmented MCL, à la ROS amcl): the robot has the map but not its
// pose. Particles = pose hypotheses; LiDAR scored against a likelihood field; low-variance
// resampling; random injection when measurements stop fitting (kidnapped-robot recovery).
import { Lidar, gauss, purePursuit, footprintClear, ROBOT_R } from './robot.js';
import { rng } from './grid.js';
import { astar } from './planners.js';

// Euclidean-ish distance transform (two-pass chamfer 3-4) to nearest occupied cell, in cells.
export function distanceField(g) {
  const W = g.w, H = g.h, d = new Float32Array(W * H);
  for (let i = 0; i < W * H; i++) d[i] = g.c[i] === 1 ? 0 : 1e9;
  const a = 1, b = Math.SQRT2;
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    const i = y * W + x; let v = d[i];
    if (x > 0) v = Math.min(v, d[i - 1] + a); if (y > 0) v = Math.min(v, d[i - W] + a);
    if (x > 0 && y > 0) v = Math.min(v, d[i - W - 1] + b); if (x < W - 1 && y > 0) v = Math.min(v, d[i - W + 1] + b);
    d[i] = v;
  }
  for (let y = H - 1; y >= 0; y--) for (let x = W - 1; x >= 0; x--) {
    const i = y * W + x; let v = d[i];
    if (x < W - 1) v = Math.min(v, d[i + 1] + a); if (y < H - 1) v = Math.min(v, d[i + W] + a);
    if (x < W - 1 && y < H - 1) v = Math.min(v, d[i + W + 1] + b); if (x > 0 && y < H - 1) v = Math.min(v, d[i + W - 1] + b);
    d[i] = v;
  }
  return d;
}

export class Localizer {
  constructor(world, opts = {}) {
    this.map = world.grid; this.inf = world.grid.inflate(1); this.W = world.grid.w; this.H = world.grid.h;
    this.opts = { n: 2000, beams: 30, sigma: 0.8, inject: true, ...opts };
    this.r = rng(opts.seed ?? 77);
    this.df = distanceField(this.map);
    this.lidar = new Lidar({ beams: 180, range: 40, noise: 0.04 });
    this.free = []; for (let i = 0; i < this.W * this.H; i++) if (!this.inf.c[i]) this.free.push(i);
    this.pose = { x: world.start[0] + 0.5, y: world.start[1] + 0.5, th: this.r() * 6.283 };
    // Global localization starts with a dense cloud (like amcl's KLD max) and shrinks to n after the first update.
    this.target = this.opts.n; this.N = Math.max(this.opts.n, 12000);
    this.px = new Float32Array(this.N); this.py = new Float32Array(this.N); this.pt = new Float32Array(this.N); this.pw = new Float64Array(this.N);
    this.scatter(0, this.N);
    this.t = 0; this.wSlow = 0; this.wFast = 0; this.est = { x: 0, y: 0, th: 0 }; this.spread = 99; this.err = 99; this.converged = false; this.convergedAt = null;
    this.path = null; this.idx = 0; this.odoAcc = { d: 0, a: 0 }; this.updates = 0; this.injected = 0; this.history = [];
    this.lidar.scan(this.map, this.pose, this.r);
    this.estimate();
  }
  scatter(from, to) {
    for (let i = from; i < to; i++) {
      const c = this.free[Math.floor(this.r() * this.free.length)];
      this.px[i] = c % this.W + this.r(); this.py[i] = ((c / this.W) | 0) + this.r(); this.pt[i] = this.r() * Math.PI * 2; this.pw[i] = 1 / this.N;
    }
  }
  kidnap() {
    const c = this.free[Math.floor(this.r() * this.free.length)];
    this.pose = { x: c % this.W + 0.5, y: ((c / this.W) | 0) + 0.5, th: this.r() * 6.283 };
    this.path = null; this.converged = false; this.convergedAt = null;
  }
  newGoal() {
    for (let k = 0; k < 20; k++) {
      const c = this.free[Math.floor(this.r() * this.free.length)], gx = c % this.W, gy = (c / this.W) | 0;
      if (Math.hypot(gx - this.pose.x, gy - this.pose.y) < 15) continue;
      const res = astar(this.inf, [this.pose.x, this.pose.y], [gx + 0.5, gy + 0.5]);
      if (res.ok) { this.path = res.path; this.path[0] = [this.pose.x, this.pose.y]; this.idx = 0; this.goal = [gx + 0.5, gy + 0.5]; return; }
    }
  }
  // Measurement likelihood for one particle (log).
  logLik(x, y, th, stride) {
    const L = this.lidar, df = this.df, W = this.W, H = this.H, s2 = 2 * this.opts.sigma ** 2; let lp = 0;
    for (let i = 0; i < L.beams; i += stride) {
      const d = L.ranges[i]; if (d >= L.range - 0.01) continue;
      const a = th + L.angle(i), ex = x + Math.cos(a) * d, ey = y + Math.sin(a) * d;
      const cx = Math.floor(ex), cy = Math.floor(ey);
      const dist = cx < 0 || cy < 0 || cx >= W || cy >= H ? 6 : Math.min(6, df[cy * W + cx] + 0.5);
      lp += Math.log(0.9 * Math.exp(-dist * dist / s2) + 0.1 / 40);
    }
    return lp;
  }
  update() {
    const N = this.N, stride = Math.max(1, Math.round(this.lidar.beams / this.opts.beams));
    const { d, a } = this.odoAcc; this.odoAcc = { d: 0, a: 0 };
    // motion model (odometry with noise proportional to motion)
    for (let i = 0; i < N; i++) {
      const th = this.pt[i] + a * 0.5 + gauss(this.r) * (0.02 + Math.abs(a) * 0.15 + d * 0.01);
      const dd = d * (1 + gauss(this.r) * 0.08) + gauss(this.r) * 0.02;
      this.px[i] += Math.cos(th) * dd; this.py[i] += Math.sin(th) * dd; this.pt[i] = th + a * 0.5 + gauss(this.r) * 0.01;
    }
    // weights
    let maxLp = -Infinity; const lps = new Float64Array(N);
    for (let i = 0; i < N; i++) {
      const cx = Math.floor(this.px[i]), cy = Math.floor(this.py[i]);
      lps[i] = this.map.get(cx, cy) ? -1e9 : this.logLik(this.px[i], this.py[i], this.pt[i], stride);
      if (lps[i] > maxLp) maxLp = lps[i];
    }
    // Beams are not independent: temper the joint likelihood to ~5 effective beams, or the
    // filter collapses onto one hypothesis after a single scan (premature convergence).
    const nb = Math.ceil(this.lidar.beams / stride), temp = 5 / nb;
    let sum = 0, wAvg = 0;
    for (let i = 0; i < N; i++) { this.pw[i] = Math.exp((lps[i] - maxLp) * temp); sum += this.pw[i]; wAvg += lps[i] > -1e8 ? Math.exp(lps[i] / nb) : 0; }
    wAvg /= N; // mean per-beam likelihood: how well the cloud explains the scan
    for (let i = 0; i < N; i++) this.pw[i] /= sum;
    if (!this.wSlow) { this.wSlow = this.wFast = wAvg; } this.wSlow += 0.01 * (wAvg - this.wSlow); this.wFast += 0.2 * (wAvg - this.wFast);
    // effective sample size
    let ess = 0; for (let i = 0; i < N; i++) ess += this.pw[i] * this.pw[i]; ess = 1 / ess;
    this.ess = ess;
    if (this.opts.kld) this.resampleKLD(); else if (ess < N * 0.6 || N !== this.target) this.resample();
    this.estimate(); this.updates++;
  }
  resample() {
    const N = this.target, nx = new Float32Array(N), ny = new Float32Array(N), nt = new Float32Array(N), M = this.N;
    const injP = this.opts.inject ? Math.max(0, 1 - this.wFast / Math.max(1e-12, this.wSlow)) : 0; // augmented MCL
    const nInj = Math.min(Math.floor(N * 0.3), Math.floor(N * injP));
    let c = this.pw[0], i = 0; const step = 1 / (N - nInj), u0 = this.r() * step;
    for (let m = 0; m < N - nInj; m++) {
      const u = u0 + m * step; while (u > c && i < M - 1) { i++; c += this.pw[i]; }
      nx[m] = this.px[i]; ny[m] = this.py[i]; nt[m] = this.pt[i];
    }
    this.px = nx; this.py = ny; this.pt = nt; this.N = N; if (this.pw.length !== N) this.pw = new Float64Array(N);
    this.scatter(N - nInj, N); this.injected = nInj;
    for (let k = 0; k < N; k++) this.pw[k] = 1 / N;
  }
  // KLD-sampling (Fox 2001): draw particles one by one until there are enough to keep the KL divergence
  // between the sample set and the true posterior under ε with probability 1 − δ, given how many histogram
  // bins (0.5 m × 0.5 m × 10°) the samples occupy. Lost → many bins → thousands; localized → a few → hundreds.
  resampleKLD() {
    const M = this.N, cdf = new Float64Array(M); let acc = 0;
    for (let i = 0; i < M; i++) { acc += this.pw[i]; cdf[i] = acc; }
    const eps = 0.02, z = 2.326, MIN = this.opts.kldMin ?? 1000, MAX = this.opts.kldMax ?? 8000, bins = new Set();
    const injP = this.opts.inject ? Math.max(0, 1 - this.wFast / Math.max(1e-12, this.wSlow)) : 0;
    const bound = k => { if (k < 2) return MIN; const a = 2 / (9 * (k - 1)); return Math.ceil((k - 1) / (2 * eps) * (1 - a + Math.sqrt(a) * z) ** 3); };
    const nx = [], ny = [], nt = []; let need = MIN, inj = 0;
    while (nx.length < need && nx.length < MAX) {
      let x, y, t, isInj = false;
      if (this.r() < Math.min(0.3, injP)) { const c = this.free[Math.floor(this.r() * this.free.length)]; x = c % this.W + this.r(); y = ((c / this.W) | 0) + this.r(); t = this.r() * Math.PI * 2; inj++; isInj = true; }
      else {
        const u = this.r() * acc; let lo = 0, hi = M - 1; while (lo < hi) { const m = (lo + hi) >> 1; if (cdf[m] < u) lo = m + 1; else hi = m; }
        x = this.px[lo]; y = this.py[lo]; t = this.pt[lo];
      }
      nx.push(x); ny.push(y); nt.push(t);
      if (isInj && !this.opts.kldCountInj) continue; // random restarts don't make the belief wider
      const th = ((t % 6.2832) + 6.2832) % 6.2832, key = (Math.floor(x / 2) * 4096 + Math.floor(y / 2)) * 36 + Math.floor(th / 0.17453);
      if (!bins.has(key)) { bins.add(key); need = Math.max(MIN, bound(bins.size)); }
    }
    const N = nx.length;
    this.px = Float32Array.from(nx); this.py = Float32Array.from(ny); this.pt = Float32Array.from(nt); this.pw = new Float64Array(N).fill(1 / N);
    this.N = this.target = N; this.injected = inj; this.kBins = bins.size;
  }
  estimate() {
    // weighted mean around the best particle's neighbourhood (largest mode)
    let best = 0; for (let i = 1; i < this.N; i++) if (this.pw[i] > this.pw[best]) best = i;
    // densest cluster: grid vote with 3-cell bins
    const bins = new Map();
    for (let i = 0; i < this.N; i++) { const k = (Math.floor(this.px[i] / 3) << 12) | Math.floor(this.py[i] / 3); bins.set(k, (bins.get(k) || 0) + this.pw[i]); }
    let bk = 0, bv = -1; for (const [k, v] of bins) if (v > bv) { bv = v; bk = k; }
    const cx = (bk >> 12) * 3 + 1.5, cy = (bk & 4095) * 3 + 1.5;
    let sx = 0, sy = 0, sc = 0, ss = 0, w = 0;
    for (let i = 0; i < this.N; i++) {
      if (Math.hypot(this.px[i] - cx, this.py[i] - cy) > 4) continue;
      const q = this.pw[i]; sx += this.px[i] * q; sy += this.py[i] * q; sc += Math.cos(this.pt[i]) * q; ss += Math.sin(this.pt[i]) * q; w += q;
    }
    if (w > 0) this.est = { x: sx / w, y: sy / w, th: Math.atan2(ss, sc) };
    // spread of the main mode (injected strays don't count), and the share of mass inside it
    let sp = 0, ws = 0, inMode = 0;
    for (let i = 0; i < this.N; i++) { const d2 = (this.px[i] - this.est.x) ** 2 + (this.py[i] - this.est.y) ** 2; if (d2 < 16) { sp += this.pw[i] * d2; ws += this.pw[i]; } }
    for (let i = 0; i < this.N; i++) if ((this.px[i] - this.est.x) ** 2 + (this.py[i] - this.est.y) ** 2 < 16) inMode++;
    this.spread = ws ? Math.sqrt(sp / ws) : 99; this.clusterMass = inMode / this.N;
    this.err = Math.hypot(this.est.x - this.pose.x, this.est.y - this.pose.y);
    let dth = Math.abs(this.est.th - this.pose.th) % (2 * Math.PI); if (dth > Math.PI) dth = 2 * Math.PI - dth; this.errTh = dth;
    const was = this.converged; this.converged = this.spread < 1.2 && this.clusterMass > 0.5;
    if (this.converged && !was && this.convergedAt == null) this.convergedAt = this.t;
  }
  step(dt) {
    this.t += dt;
    if (!this.path || this.idx >= this.path.length - 1) this.newGoal();
    const c = purePursuit(this.pose, this.path, this.idx, { vmax: 4, look: 2.5 });
    this.idx = c.idx; if (c.done) this.path = null;
    const nth = this.pose.th + c.w * dt, nx = this.pose.x + Math.cos(nth) * c.v * dt, ny = this.pose.y + Math.sin(nth) * c.v * dt;
    const a = c.w * dt; let d = 0; this.pose.th = nth;
    if (footprintClear(this.map, nx, ny) >= ROBOT_R * 0.5) { d = Math.hypot(nx - this.pose.x, ny - this.pose.y); this.pose.x = nx; this.pose.y = ny; } else this.path = null;
    this.odoAcc.d += d; this.odoAcc.a += a;
    this.lidar.scan(this.map, this.pose, this.r);
    // filter updates every ~0.15 s or after enough motion (like amcl's update_min_d/a)
    this.sinceUpd = (this.sinceUpd || 0) + dt;
    if (this.sinceUpd > 0.1 && (this.odoAcc.d > 0.4 || Math.abs(this.odoAcc.a) > 0.2)) { this.sinceUpd = 0; this.update(); this.history.push([this.t, this.err, this.spread, this.N]); if (this.history.length > 600) this.history.shift(); }
  }
}
