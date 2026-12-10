// Differential-drive robot, 2D LiDAR, pure-pursuit tracking, replanning on a sensed map.
import { Grid, composeTruth, stepMovers } from './grid.js';
import { DStarLite, plannerById, pathLength } from './planners.js';

export const ROBOT_R = 0.9; // cells (≈0.22 m)

export function gauss(r) { let u = 0, v = 0; while (!u) u = r(); while (!v) v = r(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); }

// DDA ray cast on an occupancy grid. Returns distance (cells) to first occupied cell, or max.
export function castRay(g, x, y, a, max) {
  const dx = Math.cos(a), dy = Math.sin(a);
  let cx = Math.floor(x), cy = Math.floor(y);
  const sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
  const tdx = Math.abs(1 / (dx || 1e-9)), tdy = Math.abs(1 / (dy || 1e-9));
  let tx = (dx > 0 ? cx + 1 - x : x - cx) * tdx, ty = (dy > 0 ? cy + 1 - y : y - cy) * tdy;
  let t = 0;
  while (t < max) {
    if (tx < ty) { t = tx; tx += tdx; cx += sx; } else { t = ty; ty += tdy; cy += sy; }
    if (g.c[cy * g.w + cx] === 1 || cx < 0 || cy < 0 || cx >= g.w || cy >= g.h) return Math.min(t, max);
  }
  return max;
}

export class Lidar {
  constructor({ beams = 180, range = 40, noise = 0.03, fov = Math.PI * 2, dropout = 0, phantom = 0 } = {}) { Object.assign(this, { beams, range, noise, fov, dropout, phantom }); this.ranges = new Float32Array(beams); }
  angle(i) { return -this.fov / 2 + (this.fov * (i + 0.5)) / this.beams; }
  scan(g, pose, r) {
    for (let i = 0; i < this.beams; i++) {
      let d = castRay(g, pose.x, pose.y, pose.th + this.angle(i), this.range);
      if (d < this.range && this.noise) d = Math.max(0, d + gauss(r) * this.noise * (1 + d * 0.05));
      // degraded sensor: dropouts return nothing (max range), phantoms are spurious short returns (dust, glare, multipath)
      if (this.dropout && r() < this.dropout) d = this.range;
      else if (this.phantom && r() < this.phantom) d = Math.min(d, 2 + r() * 12);
      this.ranges[i] = d;
    }
    return this.ranges;
  }
}

// Pure pursuit on a polyline: project the robot onto the path (searching ahead of the last
// segment), then walk `look` cells further along the polyline to get the carrot point.
export function purePursuit(pose, path, idx, { look = 3, vmax = 6, wmax = 3.2 } = {}) {
  if (!path || path.length < 2) return { v: 0, w: 0, idx, done: true };
  let seg = Math.min(idx, path.length - 2), bd = Infinity, bt = 0;
  for (let i = Math.min(idx, path.length - 2); i < Math.min(path.length - 1, idx + 25); i++) {
    const [ax, ay] = path[i], [bx, by] = path[i + 1], dx = bx - ax, dy = by - ay, L2 = dx * dx + dy * dy || 1e-9;
    const t = Math.max(0, Math.min(1, ((pose.x - ax) * dx + (pose.y - ay) * dy) / L2));
    const d = Math.hypot(ax + dx * t - pose.x, ay + dy * t - pose.y);
    if (d < bd - 1e-6) { bd = d; seg = i; bt = t; }
  }
  idx = seg;
  const last = path[path.length - 1];
  const dGoal = Math.hypot(last[0] - pose.x, last[1] - pose.y);
  if (dGoal < 0.6) return { v: 0, w: 0, idx, done: true };
  // walk forward along the path from the projection
  let rem = look, i = seg, px = path[i][0] + (path[i + 1][0] - path[i][0]) * bt, py = path[i][1] + (path[i + 1][1] - path[i][1]) * bt, tgt = last;
  for (; i < path.length - 1; i++) {
    const nx = path[i + 1][0], ny = path[i + 1][1], L = Math.hypot(nx - px, ny - py);
    if (L >= rem) { tgt = [px + (nx - px) * rem / L, py + (ny - py) * rem / L]; break; }
    rem -= L; px = nx; py = ny;
  }
  let a = Math.atan2(tgt[1] - pose.y, tgt[0] - pose.x) - pose.th;
  a = Math.atan2(Math.sin(a), Math.cos(a));
  const curv = (2 * Math.sin(a)) / Math.max(look, 0.5);
  let v = vmax * Math.max(0.15, Math.cos(a)) * Math.min(1, dGoal / 3 + 0.3);
  if (Math.abs(a) > 1.0) v = 0.3; // mostly turn in place
  const w = Math.max(-wmax, Math.min(wmax, v * curv + 2.2 * a * (Math.abs(a) > 1.0 ? 1 : 0.25)));
  return { v, w, idx, done: false };
}

// Dynamic Window Approach (Fox, Burgard & Thrun 1997): sample (v, ω) reachable within one
// control period under acceleration limits, roll each forward, score goal progress + clearance
// (from raw LiDAR points) + speed. Returns the command and the sampled fan for drawing.
export function dwa(pose, vel, carrot, pts, { vmax = 6, wmax = 3, acc = 10, wacc = 12, dt = 0.12, T = 1.2, r = ROBOT_R * 0.72 } = {}) {
  const v0 = Math.max(0, vel.v - acc * dt), v1 = Math.min(vmax, vel.v + acc * dt);
  const w0 = Math.max(-wmax, vel.w - wacc * dt), w1 = Math.min(wmax, vel.w + wacc * dt);
  const NV = 9, NW = 17, steps = 12, h = T / steps, fan = [];
  let best = null, bs = -Infinity;
  const dc0 = Math.hypot(carrot[0] - pose.x, carrot[1] - pose.y) || 1;
  for (let a = 0; a < NV; a++) for (let b = 0; b < NW; b++) {
    const v = v0 + (v1 - v0) * a / (NV - 1), w = w0 + (w1 - w0) * b / (NW - 1);
    let x = pose.x, y = pose.y, th = pose.th, clear = 3, travel = 0, hitAt = Infinity; const tr = [[x, y]];
    for (let k = 0; k < steps; k++) {
      th += w * h; x += Math.cos(th) * v * h; y += Math.sin(th) * v * h; travel += v * h;
      if (k % 2 === 1) tr.push([x, y]);
      let c = 3; for (let i = 0; i < pts.length; i += 2) { const d = Math.hypot(pts[i] - x, pts[i + 1] - y) - r; if (d < c) c = d; }
      if (c < clear) clear = c;
      if (c < 0.05) { hitAt = travel; break; }
    }
    // admissible if the robot can brake to a stop before the first contact along this arc
    const adm = v * v / (2 * acc) + v * dt < hitAt - 0.05;
    const prog = 1 - Math.hypot(carrot[0] - x, carrot[1] - y) / dc0;
    let ang = Math.atan2(carrot[1] - y, carrot[0] - x) - th; ang = Math.abs(Math.atan2(Math.sin(ang), Math.cos(ang)));
    const cl = Math.max(0, Math.min(clear, 1.5)) / 1.5;
    const score = adm ? 1.0 * prog + 0.3 * (1 - ang / Math.PI) + 0.2 * cl + 0.25 * v / vmax - (hitAt < Infinity ? 0.3 : 0) : -1e9;
    fan.push({ tr, ok: adm, score });
    if (score > bs) { bs = score; best = { v, w, tr }; }
  }
  if (!best || bs < -1e8) return { v: 0, w: wmax * 0.6 * Math.sign(vel.w || 1), fan, best: null, stuck: true };
  return { v: best.v, w: best.w, fan, best: best.tr, stuck: false };
}

// A mission: robot drives start→goal through a world with movers, sensing with LiDAR,
// writing detections into its own known map and replanning when its path is blocked.
export class Mission {
  constructor(world, opts = {}) {
    this.base = world.grid; this.movers = world.movers.map(m => ({ ...m }));
    this.truth = new Grid(this.base.w, this.base.h);
    this.opts = { planner: 'astar', vmax: 6, movers: true, inflate: 1, noise: 0.03, beams: 180, controller: 'pp', ...opts };
    this.vel = { v: 0, w: 0 }; this.dwaT = 0; this.cmd = { v: 0, w: 0 };
    this.lidar = new Lidar({ beams: this.opts.beams, noise: this.opts.noise, dropout: this.opts.dropout || 0, phantom: this.opts.phantom || 0 });
    this.evidence = new Uint8Array(this.base.c.length); this.ghosts = 0; // hit counts per cell (for the N-hit filter) · cells marked that were actually free
    this.rand = (() => { let a = 99; return () => ((a = (a * 1664525 + 1013904223) >>> 0) / 4294967296); })();
    // Known map = static map (robots are given the floor plan) + sensed obstacles
    this.sensed = new Uint8Array(this.base.c.length); // 1 = sensed occupied
    this.known = this.base.inflate(this.opts.inflate);
    this.start = world.start;
    // stops: waypoints in order, then the goal. `goal` is always the current target.
    this.stops = [...(world.waypoints || []), world.goal]; this.si = 0; this.goal = this.stops[0]; this.stopTimes = [];
    this.pose = { x: world.start[0] + 0.5, y: world.start[1] + 0.5, th: Math.atan2(world.goal[1] - world.start[1], world.goal[0] - world.start[0]) };
    this.t = 0; this.dist = 0; this.replans = 0; this.planMs = 0; this.collisions = 0; this.minClear = Infinity; this.done = false; this.failed = false;
    this.trail = [[this.pose.x, this.pose.y]]; this.idx = 0; this.log = []; this.hits = [];
    this.dstar = null; this.stuck = 0;
    this.replan(true);
  }
  composeTruth() {
    if (this.opts.movers) composeTruth(this.base, this.movers, this.truth); else this.truth.c.set(this.base.c);
    // other robots (fleet / race with interaction) appear as 2×2 obstacles
    for (const o of this.others || []) { if (o === this.pose) continue; const x = Math.floor(o.x), y = Math.floor(o.y); this.truth.rect(x - 1, y - 1, x, y); }
  }
  replan(first) {
    const t0 = performance.now();
    const s = [this.pose.x, this.pose.y], g = [this.goal[0] + 0.5, this.goal[1] + 0.5];
    // Clear the robot's own footprint in the known map so it can always escape.
    const kx = Math.floor(this.pose.x), ky = Math.floor(this.pose.y);
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) if (this.known.get(kx + dx, ky + dy) === 2) this.known.set(kx + dx, ky + dy, 0);
    if (this.isBug()) {
      if (!this.bug || first) this.bug = { mode: 'line', m0: [this.pose.x, this.pose.y], hitD: Infinity, hit: null, wallT: 0, leaves: 0 };
      this.path = [[this.pose.x, this.pose.y], g];
    } else if (this.opts.planner === 'dstar') {
      if (!this.dstar) this.dstar = new DStarLite(this.known, s, g); else this.dstar.moveStart(s[0], s[1]);
      this.dstar.compute(); this.path = this.dstar.path() || [];
    } else {
      const p = plannerById(this.opts.planner) || plannerById('astar');
      const r = p.fn(this.known, s, g, { seed: 1 + this.replans, heading: this.pose.th, reverse: false });
      this.path = r.ok ? r.path : [];
    }
    if (this.path.length) this.path[0] = [this.pose.x, this.pose.y];
    this.planMs += performance.now() - t0; if (!first) this.replans++;
    this.idx = 0;
  }
  // Integrate LiDAR into the known map: endpoints mark occupied (with inflation), clear rays.
  integrate() {
    const { x, y, th } = this.pose, L = this.lidar, changed = [];
    const g = this.known, w = g.w, base = this.base;
    this.hits.length = 0;
    for (let i = 0; i < L.beams; i++) {
      const d = L.ranges[i]; const a = th + L.angle(i);
      const ex = x + Math.cos(a) * d, ey = y + Math.sin(a) * d;
      if (d < L.range - 0.01) {
        this.hits.push(ex, ey);
        const cx = Math.floor(ex + Math.cos(a) * 0.3), cy = Math.floor(ey + Math.sin(a) * 0.3);
        // ignore returns from the known floor plan (anything within one cell of a static wall)
        let nearWall = false;
        for (let dy = -1; dy <= 1 && !nearWall; dy++) for (let dx = -1; dx <= 1; dx++) if (base.get(cx + dx, cy + dy)) { nearWall = true; break; }
        const need = this.opts.filter || 1, ci = cy * w + cx;
        if (!nearWall && g.inside(cx, cy) && !this.sensed[ci] && ++this.evidence[ci] >= need) {
          this.sensed[ci] = 1; this.evidence[ci] = 0;
          if (!this.truth.get(cx, cy) && !this.truth.get(cx + 1, cy) && !this.truth.get(cx - 1, cy) && !this.truth.get(cx, cy + 1) && !this.truth.get(cx, cy - 1)) this.ghosts++;
          for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const qx = cx + dx, qy = cy + dy; if (g.inside(qx, qy) && g.c[qy * w + qx] === 0) { g.c[qy * w + qx] = dy || dx ? 2 : 1; changed.push(qy * w + qx); } }
          g.c[cy * w + cx] = 1;
        }
      }
      // free-space carving: cells the beam passed through that were sensed-occupied become free again
      const n = Math.floor(d * 1.5);
      for (let k = 2; k < n - 1; k++) {
        const t = (k / n) * d, qx = Math.floor(x + Math.cos(a) * t), qy = Math.floor(y + Math.sin(a) * t), q = qy * w + qx;
        if (this.evidence[q]) this.evidence[q] = 0;
        if (this.sensed[q]) { this.sensed[q] = 0; this.uninflate(qx, qy, changed); }
      }
    }
    return changed;
  }
  uninflate(cx, cy, changed) {
    const g = this.known, w = g.w, inf = this.baseInf || (this.baseInf = this.base.inflate(this.opts.inflate));
    for (let dy = -2; dy <= 2; dy++) for (let dx = -2; dx <= 2; dx++) {
      const qx = cx + dx, qy = cy + dy; if (!g.inside(qx, qy)) continue; const q = qy * w + qx;
      // recompute: static inflation OR any sensed cell within 1
      let v = inf.c[q];
      if (!v) for (let ey = -1; ey <= 1 && !v; ey++) for (let ex = -1; ex <= 1; ex++) { const s = (qy + ey) * w + qx + ex; if (this.sensed[s]) { v = ex || ey ? 2 : 1; if (!ex && !ey) break; } }
      if (g.c[q] !== v) { g.c[q] = v; changed.push(q); }
    }
  }
  pathBlocked() {
    const p = this.path; if (!p || p.length < 2) return true;
    const g = this.known;
    for (let i = Math.max(1, this.idx); i < Math.min(p.length, this.idx + 40); i++) {
      if (Math.hypot(p[i][0] - this.pose.x, p[i][1] - this.pose.y) < 1.6) continue;
      const x0 = p[i - 1][0], y0 = p[i - 1][1], dx = p[i][0] - x0, dy = p[i][1] - y0, n = Math.ceil(Math.hypot(dx, dy) * 3) + 1;
      for (let k = 0; k <= n; k++) { const x = x0 + dx * k / n, y = y0 + dy * k / n; if (Math.hypot(x - this.pose.x, y - this.pose.y) < 1.6) continue; if (g.get(Math.floor(x), Math.floor(y))) return true; }
    }
    return false;
  }
  step(dt, record = false) {
    if (this.done) return;
    this.t += dt;
    if (this.opts.movers) stepMovers(this.movers, dt);
    this.composeTruth();
    this.lidar.scan(this.truth, this.pose, this.rand);
    const changed = this.integrate();
    if (this.si < this.stops.length - 1 && Math.hypot(this.goal[0] + 0.5 - this.pose.x, this.goal[1] + 0.5 - this.pose.y) < 1.5) this.nextStop();
    let c;
    if (this.isBug()) {
      c = this.opts.planner === 'apf' ? this.apfStep(dt) : this.bug2Step(dt);
      if (c.arrived) { if (this.si < this.stops.length - 1) { this.nextStop(); return; } this.stopTimes.push(this.t); this.done = true; return; }
      if (c.gaveUp) { this.failed = true; this.done = true; return; }
      this.fan = null;
    } else {
    if (changed.length) {
      if (this.dstar) this.dstar.changed(changed);
      if (this.pathBlocked()) this.replan();
    }
    c = purePursuit(this.pose, this.path, this.idx, { vmax: this.opts.vmax });
    if (this.opts.controller === 'dwa' && !c.done && this.path.length) {
      this.dwaT -= dt;
      if (this.dwaT <= 0) {
        this.dwaT = 0.1;
        // carrot: point ~4 cells ahead on the global path
        let tgt = this.path[this.path.length - 1];
        for (let i = c.idx; i < this.path.length; i++) if (Math.hypot(this.path[i][0] - this.pose.x, this.path[i][1] - this.pose.y) > 4) { tgt = this.path[i]; break; }
        const pts = []; const L = this.lidar;
        for (let i = 0; i < L.beams; i += 2) { const d = L.ranges[i]; if (d < 8) { const a = this.pose.th + L.angle(i); pts.push(this.pose.x + Math.cos(a) * d, this.pose.y + Math.sin(a) * d); } }
        const r = dwa(this.pose, this.vel, tgt, pts, { vmax: this.opts.vmax });
        this.cmd = { v: r.v, w: r.w }; this.fan = r.fan; this.fanBest = r.best; this.carrot = tgt;
      }
      // recovery (like move_base): DWA parked for >1 s → creep along the global path briefly
      this.dwaIdle = this.cmd.v < 0.2 ? (this.dwaIdle || 0) + dt : 0;
      if (this.dwaIdle > 1) { this.recover = 0.8; this.dwaIdle = 0; this.recoveries = (this.recoveries || 0) + 1; }
      if (this.recover > 0) { this.recover -= dt; c = { ...c, v: Math.min(c.v, 1.5) }; }
      else c = { ...c, v: this.cmd.v, w: this.cmd.w };
    } else this.fan = null;
    this.vel = { v: c.v, w: c.w };
    this.idx = c.idx;
    if (c.done && this.path.length) {
      // end of the path near an intermediate stop counts as visiting it (sensed traffic can wall off the exact cell)
      if (Math.hypot(this.goal[0] + 0.5 - this.pose.x, this.goal[1] + 0.5 - this.pose.y) < 2.5 && this.si < this.stops.length - 1) { this.nextStop(); return; }
      if (Math.hypot(this.goal[0] + 0.5 - this.pose.x, this.goal[1] + 0.5 - this.pose.y) < 1) { this.stopTimes.push(this.t); this.done = true; return; }
      this.replan();
    }
    if (!this.path.length) { this.stuck += dt; if (this.stuck > 1) { this.stuck = 0; this.replan(); } c.v = 0; c.w = 0; }
    }
    // integrate kinematics with collision check against truth
    // terrain slows the robot: speed ÷ cost multiplier of the cell it is on
    const tk = this.base.k(Math.floor(this.pose.x), Math.floor(this.pose.y)); if (tk > 1) c = { ...c, v: c.v / tk };
    const nth = this.pose.th + c.w * dt;
    const nx = this.pose.x + Math.cos(nth) * c.v * dt, ny = this.pose.y + Math.sin(nth) * c.v * dt;
    const clear = footprintClear(this.truth, nx, ny);
    this.pose.th = nth;
    const cur = footprintClear(this.truth, this.pose.x, this.pose.y);
    if (clear >= ROBOT_R * 0.55 || clear > cur + 1e-3) { this.dist += Math.hypot(nx - this.pose.x, ny - this.pose.y); this.pose.x = nx; this.pose.y = ny; }
    else {
      // bumped: back off a little along the heading and replan (rate-limited)
      this.collisions++;
      const bx = this.pose.x - Math.cos(nth) * 0.15, by = this.pose.y - Math.sin(nth) * 0.15;
      if (footprintClear(this.truth, bx, by) > cur) { this.pose.x = bx; this.pose.y = by; }
      this.pose.th += (this.collisions % 2 ? 0.25 : -0.25);
      if (this.t - (this.lastBump || -9) > 0.5) { this.lastBump = this.t; if (!this.isBug()) this.replan(); }
    }
    this.minClear = Math.min(this.minClear, footprintClear(this.truth, this.pose.x, this.pose.y));
    if (this.trail.length === 0 || Math.hypot(this.trail[this.trail.length - 1][0] - this.pose.x, this.trail[this.trail.length - 1][1] - this.pose.y) > 0.3) this.trail.push([this.pose.x, this.pose.y]);
    this.snapT = (this.snapT || 0) + dt;
    if (this.snapT >= 1 / 30) { this.snapT = 0; (this.snaps || (this.snaps = [])).push({ t: this.t, x: this.pose.x, y: this.pose.y, th: this.pose.th, tl: this.trail.length, mv: this.movers.map(m => [m.x, m.y]), path: this.path, r: Float32Array.from(this.lidar.ranges), rp: this.replans }); }
    if (record) this.log.push({ t: +this.t.toFixed(3), x: +this.pose.x.toFixed(3), y: +this.pose.y.toFixed(3), th: +this.pose.th.toFixed(4), v: +c.v.toFixed(3), w: +c.w.toFixed(3), ranges: Array.from(this.lidar.ranges, r => +r.toFixed(3)) });
    if (this.t > (this.isBug() ? 600 : 240)) { this.failed = true; this.done = true; }
  }
  // Bug 2 (Lumelsky & Stepanov 1987) as a reactive LiDAR controller. No map, no planner.
  // line: drive along the m-line to the goal. wall: keep the obstacle on the robot's left at
  // ~1.4 cells, using the side, diagonal and front beams. Leave the wall when back on the m-line,
  // closer to the goal than where we hit it (a new hit point is taken at once if blocked). A full lap = unreachable.
  isBug() { return ['bug1', 'bug2', 'tangent', 'apf'].includes(this.opts.planner); }
  // Artificial potential field (Khatib 1986): the goal pulls with constant strength, every LiDAR hit closer
  // than D0 pushes with (1/d − 1/D0)/d², and the robot steers along the sum. Local minima (pull and push
  // cancelling, e.g. inside a U) are escaped by random walks of growing length (Barraquand & Latombe 1991).
  apfStep(dt) {
    const B = this.bug, L = this.lidar, p = this.pose, vmax = this.opts.vmax;
    const gx = this.goal[0] + .5, gy = this.goal[1] + .5, dG = Math.hypot(gx - p.x, gy - p.y);
    if (dG < 0.9) return { arrived: true, v: 0, w: 0 };
    const wrap = a => Math.atan2(Math.sin(a), Math.cos(a)), clamp = (v, k) => Math.max(-k, Math.min(k, v)), D0 = 3.2;
    let rx = 0, ry = 0, front = L.range;
    for (let i = 0; i < L.beams; i++) {
      const d = Math.max(0.35, L.ranges[i]), a = p.th + L.angle(i);
      if (Math.abs(wrap(L.angle(i))) < 0.35) front = Math.min(front, d);
      if (d >= D0) continue;
      const m = Math.min(4, 1.6 * (1 / d - 1 / D0) / (d * d));
      rx -= Math.cos(a) * m; ry -= Math.sin(a) * m;
    }
    let fx = (gx - p.x) / dG + rx, fy = (gy - p.y) / dG + ry;
    // progress watchdog: under 0.6 cells closer in 3 s means a local minimum → random walk
    B.chkT = (B.chkT ?? 0) + dt; B.esc = B.esc || null;
    if (B.chkT > 3) { if (!B.esc && (B.chkD ?? Infinity) - dG < 0.6) { B.escN = (B.escN || 0) + 1; B.hits = (B.hits || 0) + 1; const a = this.rand() * Math.PI * 2; B.esc = { x: Math.cos(a), y: Math.sin(a), t: 1.5 * Math.min(10, B.escN) }; } B.chkT = 0; B.chkD = dG; }
    // the walk ignores the goal entirely (its pull is what holds the robot in the minimum); walls still repel
    if (B.esc) { B.mode = 'escape'; fx = B.esc.x * 1.5 + rx; fy = B.esc.y * 1.5 + ry; B.esc.t -= dt; if (B.esc.t <= 0) { B.esc = null; B.leaves++; B.chkD = Infinity; } }
    else B.mode = 'field';
    B.force = [fx, fy];
    const err = wrap(Math.atan2(fy, fx) - p.th), slow = Math.max(0.15, Math.min(1, (front - 0.6) / 2));
    return { v: vmax * 0.7 * slow * Math.max(0, Math.cos(err)), w: clamp(3 * err, 3) };
  }
  bug2Step(dt) {
    const B = this.bug, L = this.lidar, p = this.pose, vmax = this.opts.vmax;
    const R = rel => { let m = L.range; for (let i = 0; i < L.beams; i++) { const a = Math.atan2(Math.sin(L.angle(i) - rel), Math.cos(L.angle(i) - rel)); if (Math.abs(a) < 0.2 && L.ranges[i] < m) m = L.ranges[i]; } return m; };
    const wrap = a => Math.atan2(Math.sin(a), Math.cos(a)), clamp = (v, k) => Math.max(-k, Math.min(k, v));
    const gx = this.goal[0] + .5, gy = this.goal[1] + .5, dG = Math.hypot(gx - p.x, gy - p.y);
    if (dG < 0.9) return { arrived: true, v: 0, w: 0 };
    const toGoal = wrap(Math.atan2(gy - p.y, gx - p.x) - p.th);
    // distance from the m-line (segment m0 → goal)
    const [ax, ay] = B.m0, lx = gx - ax, ly = gy - ay, ll = Math.hypot(lx, ly) || 1, offLine = Math.abs((p.x - ax) * ly - (p.y - ay) * lx) / ll;
    const SIDE = -Math.PI / 2, D0 = 1.15;
    const toWall = () => { B.mode = 'wall'; B.hitD = dG; B.hit = [p.x, p.y]; B.wallT = 0; B.far = 0; B.hits = (B.hits || 0) + 1; B.ref = null; B.dFollow = Math.min(B.dFollow ?? Infinity, dG); B.target = null; };  // d_followed persists: every leave must beat all earlier ones
    if (this.opts.planner === 'tangent' && B.mode === 'line') {
      // TangentBug, motion to goal: if the goal direction is clear, go straight for it. Otherwise every
      // jump in the LiDAR ranges marks an obstacle edge O; head for the one minimising |x−O| + |O−goal|.
      const rG = R(toGoal);
      let target = toGoal, h = dG, tp = null;
      if (rG < Math.min(dG, L.range) - 0.5) {
        h = Infinity;
        for (let i = 0; i < L.beams; i++) {
          const j = (i + 1) % L.beams, ri = L.ranges[i], rj = L.ranges[j];
          if (Math.abs(ri - rj) < 1.2) continue;
          const near = ri < rj ? i : j, far = near === i ? j : i, rn = L.ranges[near];
          const side = Math.sign(wrap(L.angle(far) - L.angle(near)));
          const a = wrap(L.angle(near) + side * Math.atan2(2, Math.max(rn, 0.5)));     // aim ~2 cells past the edge
          if (R(a) < Math.min(rn, L.range) * 0.9 - 0.3) continue;                        // no clear line to that edge
          const ox = p.x + Math.cos(p.th + a) * rn, oy = p.y + Math.sin(p.th + a) * rn, hh = rn + Math.hypot(gx - ox, gy - oy);
          if (hh < h) { h = hh; target = a; tp = [ox, oy]; }
        }
      }
      B.target = tp; B.h = h;
      // the heuristic distance stopped shrinking (a local minimum), or a wall is right ahead: follow the boundary
      B.hBest = Math.min(B.hBest ?? Infinity, h);
      if (h > B.hBest + 3 || R(0) < 0.95 || (R(0) < 1.2 && Math.abs(target) < 0.5) || !isFinite(h)) toWall();
      else return { v: Math.min(Math.abs(target) < 0.5 ? vmax * 0.7 : 0.4, Math.max(0.15, (R(0) - 0.8) * 0.9)), w: clamp(3 * target, 3) };
    }
    if (B.mode === 'line') {
      if (R(0) < 1.5 && Math.abs(toGoal) < 0.6) { B.mode = 'wall'; B.hitD = dG; B.hit = [p.x, p.y]; B.wallT = 0; B.far = 0; B.hits = (B.hits || 0) + 1; B.phase = 'circle'; B.bestD = dG; B.best = [p.x, p.y]; }
      else return { v: Math.abs(toGoal) < 0.5 ? vmax * 0.6 : 0.4, w: clamp(3 * toGoal, 3) };
    }
    B.wallT += dt;
    const away = Math.hypot(p.x - B.hit[0], p.y - B.hit[1]); B.far = Math.max(B.far || 0, away);
    if (this.opts.planner === 'tangent') {
      // TangentBug can switch to boundary following at a distance (a local minimum seen through the LiDAR):
      // first drive up to the nearest obstacle, or the wall follower below would just circle in open space
      let mi = 0; for (let i = 1; i < L.beams; i++) if (L.ranges[i] < L.ranges[mi]) mi = i;
      if (L.ranges[mi] > 2.2) { B.wallT = 0; const a = L.angle(mi); return { v: Math.abs(a) < 0.6 ? vmax * 0.6 : 0.3, w: clamp(3 * a, 3) }; }
      // boundary following: leave as soon as some free point towards the goal is closer than the best
      // distance seen while following (d_reach < d_followed)
      B.dFollow = Math.min(B.dFollow, dG);
      const dReach = dG - Math.min(R(toGoal), dG);
      // never leave twice from (nearly) the same spot: that is how motion-to-goal and boundary following cycle
      const fresh = !(B.leavePts || []).some(q => Math.hypot(q[0] - p.x, q[1] - p.y) < 1.5);
      if (B.wallT > 2 && fresh && dReach < B.dFollow - 2) { B.mode = 'line'; B.leaves++; B.hBest = Infinity; (B.leavePts = B.leavePts || []).push([p.x, p.y]); return { v: 0.4, w: clamp(3 * toGoal, 3) }; }
      // a full lap with no allowed exit: forget the leave memory and try again; give up after 3 laps
      if (B.far > 4 && away < 1.6 && B.wallT > 8) {
        B.laps = (B.laps || 0) + 1; if (B.laps >= 3) return { gaveUp: true, v: 0, w: 0 };
        B.leavePts = []; B.dFollow = dG; B.hit = [p.x, p.y]; B.far = 0;
      }
    } else if (this.opts.planner === 'bug1') {
      // Bug 1: go all the way round, remembering the boundary point closest to the goal,
      // then keep following the wall back to that point and leave from there.
      if (B.phase === 'circle') {
        if (dG < B.bestD) { B.bestD = dG; B.best = [p.x, p.y]; }
        // the orbit runs ~1.15 cells off the wall but the hit point was taken ~1.5 cells off, so allow slack
        if (B.far > 4 && away < 1.6) { if (B.bestD > B.hitD - 0.5) return { gaveUp: true, v: 0, w: 0 }; B.phase = 'return'; B.laps = (B.laps || 0) + 1; }
      } else if (Math.hypot(p.x - B.best[0], p.y - B.best[1]) < 0.7) { B.mode = 'line'; B.leaves++; return { v: 0.4, w: clamp(3 * toGoal, 3) }; }
    } else {
      if (B.wallT > 1 && offLine < 0.6 && dG < B.hitD - 1) { B.mode = 'line'; B.leaves++; return { v: 0.4, w: clamp(3 * toGoal, 3) }; }
      if (B.far > 3 && away < 0.7) return { gaveUp: true, v: 0, w: 0 };
    }
    const front = R(0), side = Math.min(R(SIDE), R(SIDE / 2) * Math.SQRT1_2);
    if (front < 1.3) return { v: 0.3, w: 2.6 };                         // wall ahead: turn away (to the right)
    return { v: vmax * 0.6, w: clamp(-2.4 * (side - D0), 3) };       // too far from the wall: turn towards it
  }
  nextStop() { this.stopTimes.push(this.t); this.si++; this.goal = this.stops[this.si]; this.dstar = null; this.replan(true); }
  summary() {
    return { time: this.t, dist: this.dist, replans: this.replans, planMs: this.planMs, collisions: this.collisions, minClear: this.minClear, reached: this.done && !this.failed, planned: pathLength(this.path || []) };
  }
}

// distance from (x,y) to nearest occupied cell (cells), searched within 3
export function footprintClear(g, x, y) {
  let best = 3; const cx = Math.floor(x), cy = Math.floor(y);
  for (let dy = -3; dy <= 3; dy++) for (let dx = -3; dx <= 3; dx++) {
    const qx = cx + dx, qy = cy + dy; if (!g.get(qx, qy)) continue;
    const px = Math.max(qx, Math.min(x, qx + 1)), py = Math.max(qy, Math.min(y, qy + 1));
    const d = Math.hypot(px - x, py - y); if (d < best) best = d;
  }
  return best;
}
