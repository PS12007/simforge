// 3-link planar arm and its configuration space. A pose is three joint angles (θ1, θ2, θ3), so C-space is a cube
// whose opposite faces are glued together (a 3-torus). Every cell of a 72³ grid is checked against the discs once;
// the obstacle cells are drawn as voxels in three.js (only the ones on a blob's surface), and A* searches the cube
// (26-connected, wrapping on all three axes) for a collision-free motion.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const N = 72, STEP = 2 * Math.PI / N, LEN = [0.75, 0.6, 0.45], THICK = 0.045, EXT = 2.0, FOLD = 150 * Math.PI / 180;
const ang = i => -Math.PI + (i + 0.5) * STEP, wrap = i => ((i % N) + N) % N, idx = (i, j, k) => (i * N + j) * N + k;
const OB = ['#0284c7', '#8b5cf6', '#0f766e', '#db2777', '#2563eb', '#7c3aed', '#0891b2', '#c026d3'];
const COS = Float64Array.from({ length: N }, (_, i) => Math.cos(ang(i))), SIN = Float64Array.from({ length: N }, (_, i) => Math.sin(ang(i)));
// distance from point (px,py) to segment (ax,ay)-(bx,by)
const segD = (px, py, ax, ay, bx, by) => { const dx = bx - ax, dy = by - ay, t = Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy))); return Math.hypot(px - ax - dx * t, py - ay - dy * t); };

export class Arm3L {
  constructor(host, hooks = {}) {
    this.host = host; this.hooks = hooks;
    this.cv = document.createElement('canvas'); this.cv.className = 'a3l-ws'; host.appendChild(this.cv);
    this.view = document.createElement('div'); this.view.className = 'a3l-cs'; host.appendChild(this.view);
    const cap = document.createElement('div'); cap.className = 'a3-cap'; cap.textContent = 'C-space cube · θ1 → x, θ2 → up, θ3 → depth · faces wrap · drag to orbit'; this.view.appendChild(cap);
    const R = this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true }); R.setPixelRatio(Math.min(2, devicePixelRatio)); this.view.appendChild(R.domElement);
    const S = this.scene = new THREE.Scene();
    this.cam = new THREE.PerspectiveCamera(40, 1, 0.01, 50); this.cam.position.set(3.4, 2.6, 4.0);
    this.orbit = new OrbitControls(this.cam, R.domElement); this.orbit.enableDamping = true; this.orbit.autoRotate = true; this.orbit.autoRotateSpeed = 0.6;
    R.domElement.addEventListener('pointerdown', () => { this.orbit.autoRotate = false; });
    S.add(new THREE.HemisphereLight(0xffffff, 0xdbeafe, 1.6)); const sun = new THREE.DirectionalLight(0xffffff, 1.4); sun.position.set(3, 5, 2); S.add(sun);
    S.add(new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(2, 2, 2)), new THREE.LineBasicMaterial({ color: 0x94a3b8 })));
    { // |θ2| or |θ3| beyond 150°: the links would fold through each other. Shown as faint planes at ±150° instead of solid slabs
      const f = FOLD / Math.PI, mat = new THREE.MeshBasicMaterial({ color: 0x94a3b8, transparent: true, opacity: 0.08, side: THREE.DoubleSide, depthWrite: false });
      for (const sg of [-1, 1]) { const a = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), mat); a.rotation.x = Math.PI / 2; a.position.y = sg * f; S.add(a); const b = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), mat); b.position.z = sg * f; S.add(b); } }
    this.vox = null; this.pathObj = new THREE.Group(); S.add(this.pathObj);
    const dot = c => new THREE.Mesh(new THREE.SphereGeometry(0.045, 20, 14), new THREE.MeshBasicMaterial({ color: c, toneMapped: false }));
    this.mStart = dot(0x0ea5e9); this.mGoal = dot(0xec4899); this.mCur = dot(0x0b1220); this.mCur.scale.setScalar(0.8); S.add(this.mStart, this.mGoal, this.mCur);
    this.seed = 5; this.trail = []; this.path = null; this.anim = null; this.stats = {};
    this.randomize(this.seed);
    this.bind();
    this.ro = new ResizeObserver(() => this.resize()); this.ro.observe(host); this.resize();
  }
  // C-space coordinates of a cell centre in the drawn cube (-1..1 on each axis)
  c2v(i, j, k) { return new THREE.Vector3(-1 + (i + 0.5) * 2 / N, -1 + (j + 0.5) * 2 / N, -1 + (k + 0.5) * 2 / N); }
  fk(c) { const a1 = ang(c[0]), a2 = a1 + ang(c[1]), a3 = a2 + ang(c[2]); const p1 = [LEN[0] * Math.cos(a1), LEN[0] * Math.sin(a1)], p2 = [p1[0] + LEN[1] * Math.cos(a2), p1[1] + LEN[1] * Math.sin(a2)]; return [[0, 0], p1, p2, [p2[0] + LEN[2] * Math.cos(a3), p2[1] + LEN[2] * Math.sin(a3)]]; }
  randomize(seed) {
    let a = seed * 9301 + 49297; const r = () => ((a = (a * 9301 + 49297) % 233280) / 233280);
    this.obs = []; const n = 4 + Math.floor(r() * 2);
    for (let t = 0; this.obs.length < n && t < 300; t++) {
      const rad = 0.55 + r() * 1.2, th = r() * Math.PI * 2, o = { x: Math.cos(th) * rad, y: Math.sin(th) * rad, r: 0.13 + r() * 0.15 };
      if (Math.hypot(o.x, o.y) < o.r + 0.25 || this.obs.some(p => Math.hypot(p.x - o.x, p.y - o.y) < p.r + o.r + 0.12)) continue; this.obs.push(o);
    }
    this.compute();
    const big = this.sizes.indexOf(Math.max(...this.sizes)), free = []; for (let c = 0; c < N * N * N; c += 37) if (this.lab[c] === big) free.push(c);
    const un = c => [(c / (N * N)) | 0, ((c / N) | 0) % N, c % N];
    // far-apart pair; if they sit in separate free regions (no path), draw another pair, up to 6 tries
    for (let tryN = 0; tryN < 6; tryN++) {
      let best = null; for (let t = 0; t < 60; t++) { const A = un(free[(r() * free.length) | 0]), B = un(free[(r() * free.length) | 0]), d = this.cdist(A, B); if (!best || d > best[2]) best = [A, B, d]; }
      this.start = best[0]; this.goal = best[1]; this.cur = this.start.slice(); this.trail = [];
      this.plan(); if (this.path) break;
    }
  }
  cdist(a, b) { let s = 0; for (let k = 0; k < 3; k++) { const d = Math.abs(a[k] - b[k]); s += Math.min(d, N - d) ** 2; } return Math.sqrt(s); }
  // every cell: 0 free, k+1 = link hits disc k, 255 = folded too far (|θ2| or |θ3| > 150°, the links would cross)
  compute() {
    const t0 = performance.now(), cs = this.cs = new Uint8Array(N * N * N), O = this.obs, rr = O.map(o => o.r + THICK);
    const hitSeg = (ax, ay, bx, by) => { for (let o = 0; o < O.length; o++) if (segD(O[o].x, O[o].y, ax, ay, bx, by) < rr[o]) return o + 1; return 0; };
    for (let i = 0; i < N; i++) {
      const x1 = LEN[0] * COS[i], y1 = LEN[0] * SIN[i], h1 = hitSeg(0, 0, x1, y1);
      for (let j = 0; j < N; j++) {
        const a2 = ang(i) + ang(j), x2 = x1 + LEN[1] * Math.cos(a2), y2 = y1 + LEN[1] * Math.sin(a2), h2 = h1 || hitSeg(x1, y1, x2, y2), fold2 = Math.abs(ang(j)) > FOLD;
        for (let k = 0; k < N; k++) {
          const c = idx(i, j, k);
          if (h2) { cs[c] = h2; continue; }
          if (fold2 || Math.abs(ang(k)) > FOLD) { cs[c] = 255; continue; }
          const a3 = a2 + ang(k); cs[c] = hitSeg(x2, y2, x2 + LEN[2] * Math.cos(a3), y2 + LEN[2] * Math.sin(a3));
        }
      }
    }
    let free = 0; for (let c = 0; c < cs.length; c++) if (!cs[c]) free++;
    // label connected free regions (26-neighbour flood fill, wrapping): poses in different regions can never reach each other
    const lab = this.lab = new Int32Array(cs.length), sizes = [0]; let id = 0;
    for (let c0 = 0; c0 < cs.length; c0++) { if (cs[c0] || lab[c0]) continue; id++; let n = 0; const st = [c0]; lab[c0] = id;
      while (st.length) { const c = st.pop(); n++; const i = (c / (N * N)) | 0, j = ((c / N) | 0) % N, k = c % N;
        for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (let d = -1; d <= 1; d++) { const nc = idx(wrap(i + a), wrap(j + b), wrap(k + d)); if (!cs[nc] && !lab[nc]) { lab[nc] = id; st.push(nc); } } }
      sizes.push(n); }
    this.sizes = sizes; this.stats.regions = sizes.filter(n => n >= 50).length;
    this.stats.free = free / cs.length; this.stats.csMs = performance.now() - t0;
    this.drawVoxels();
  }
  // only surface voxels (an obstacle cell with a free face-neighbour) are drawn: the inside of a blob is never seen
  drawVoxels() {
    const cs = this.cs, list = [];
    for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) for (let k = 0; k < N; k++) {
      const v = cs[idx(i, j, k)]; if (!v || v === 255) continue;
      const fr = q => q === 0 || q === 255; if (fr(cs[idx(wrap(i + 1), j, k)]) || fr(cs[idx(wrap(i - 1), j, k)]) || fr(cs[idx(i, wrap(j + 1), k)]) || fr(cs[idx(i, wrap(j - 1), k)]) || fr(cs[idx(i, j, wrap(k + 1))]) || fr(cs[idx(i, j, wrap(k - 1))])) list.push(i, j, k, v);
    }
    if (this.vox) { this.scene.remove(this.vox); this.vox.geometry.dispose(); this.vox.material.dispose(); }
    const n = list.length / 4, s = 2 / N, m = this.vox = new THREE.InstancedMesh(new THREE.BoxGeometry(s * 0.92, s * 0.92, s * 0.92), new THREE.MeshStandardMaterial({ roughness: 0.6, transparent: true, opacity: 0.55, depthWrite: false }), n);
    const M = new THREE.Matrix4(), col = new THREE.Color(), self = new THREE.Color(0xdbe5f0);
    for (let q = 0; q < n; q++) { const [i, j, k, v] = list.slice(q * 4, q * 4 + 4); M.makeTranslation(...this.c2v(i, j, k).toArray()); m.setMatrixAt(q, M); m.setColorAt(q, v === 255 ? self : col.set(OB[(v - 1) % OB.length])); }
    m.instanceMatrix.needsUpdate = true; if (m.instanceColor) m.instanceColor.needsUpdate = true; this.scene.add(m); this.stats.voxels = n;
  }
  // A* on the 3-torus: 26 neighbours, step cost = Euclidean length in cells, heuristic = wrapped Euclidean distance
  plan() { this.treeObj && (this.scene.remove(this.treeObj), this.treeObj.geometry.dispose(), this.treeObj = null); return this.method === 'rrt' ? this.planRRT() : this.planAstar(); }
  // ── RRT-Connect (Kuffner & LaValle 2000) in continuous joint angles, measured in cells; every axis wraps.
  // Both trees grow toward a random pose; then the other tree greedily extends toward the new node until blocked
  // or connected. Edges are checked against the same 72³ voxel grid as A*, at the points the path will step
  // through, so the animated path only ever visits checked cells.
  planRRT() {
    const t0 = performance.now(), cs = this.cs, H = N / 2, STEPC = 3, MAXN = 20000;
    let seed = (this.rrtSeed = (this.rrtSeed || 0) + 1) * 7919 + 13; const rnd = () => ((seed = (seed * 16807) % 2147483647) / 2147483647);
    const d = (a, b) => { let s2 = 0; for (let k = 0; k < 3; k++) { let x = Math.abs(a[k] - b[k]); x = Math.min(x, N - x); s2 += x * x; } return Math.sqrt(s2); };
    const delta = (a, b) => [0, 1, 2].map(k => { let x = b[k] - a[k]; if (x > H) x -= N; if (x < -H) x += N; return x; });
    const cellOf = q => idx(wrap(Math.round(q[0])), wrap(Math.round(q[1])), wrap(Math.round(q[2])));
    const nSteps = (a, b) => Math.max(1, Math.ceil(Math.max(...delta(a, b).map(Math.abs)) * 2));
    const edgeFree = (a, b) => { const dl = delta(a, b), n = nSteps(a, b); for (let t = 1; t <= n; t++) if (cs[cellOf([a[0] + dl[0] * t / n, a[1] + dl[1] * t / n, a[2] + dl[2] * t / n])]) return false; return true; };
    const steer = (a, b) => { const dist = d(a, b); if (dist <= STEPC) return b.slice(); const dl = delta(a, b); return [0, 1, 2].map(k => ((a[k] + dl[k] * STEPC / dist) % N + N) % N); };
    const T = [{ q: this.start.slice(), par: [-1], nodes: [this.start.slice()] }, { q: this.goal.slice(), nodes: [this.goal.slice()], par: [-1] }];
    const nearest = (tr, q) => { let bi = 0, bd = Infinity; for (let i = 0; i < tr.nodes.length; i++) { const dd = d(tr.nodes[i], q); if (dd < bd) { bd = dd; bi = i; } } return bi; };
    const extend = (tr, q) => { const i = nearest(tr, q), qn = steer(tr.nodes[i], q); if (!edgeFree(tr.nodes[i], qn)) return -1; tr.nodes.push(qn); tr.par.push(i); return tr.nodes.length - 1; };
    let found = null, iters = 0;
    const sameRegion = this.lab[idx(...this.start)] === this.lab[idx(...this.goal)];
    if (!cs[idx(...this.start)] && !cs[idx(...this.goal)] && sameRegion) {
      if (edgeFree(this.start, this.goal)) found = [[0], [0]];
      for (let a = 0, b = 1; !found && T[0].nodes.length + T[1].nodes.length < MAXN; [a, b] = [b, a]) {
        iters++; const qr = [rnd() * N, rnd() * N, rnd() * N], ia = extend(T[a], qr); if (ia < 0) continue;
        const qa = T[a].nodes[ia]; let ib = -1;
        for (let guard = 0; guard < 200; guard++) { const j = nearest(T[b], qa); if (d(T[b].nodes[j], qa) <= STEPC && edgeFree(T[b].nodes[j], qa)) { ib = j; break; } const k = extend(T[b], qa); if (k < 0) break; if (d(T[b].nodes[k], qa) < 1e-9) { ib = k; break; } }
        if (ib >= 0) found = a === 0 ? [[ia], [ib]] : [[ib], [ia]];
      }
    }
    let path = null, rawLen = null;
    if (found) {
      const chain = (tr, i) => { const out = []; for (; i >= 0; i = tr.par[i]) out.push(tr.nodes[i]); return out; };
      let P = chain(T[0], found[0][0]).reverse().concat(chain(T[1], found[1][0]));
      P = P.filter((q, i) => i === 0 || d(q, P[i - 1]) > 1e-9);
      const L = Q => { let s2 = 0; for (let i = 1; i < Q.length; i++) s2 += d(Q[i - 1], Q[i]); return s2; }; rawLen = L(P);
      for (let it = 0; it < 300 && P.length > 2; it++) { const i = Math.floor(rnd() * (P.length - 2)), j = i + 2 + Math.floor(rnd() * (P.length - i - 2)); if (j < P.length && edgeFree(P[i], P[j])) P.splice(i + 1, j - i - 1); }
      this.smoothLen = L(P);
      path = [this.start.slice()];
      for (let i = 1; i < P.length; i++) { const a = P[i - 1], dl = delta(a, P[i]), n = nSteps(a, P[i]); for (let t = 1; t <= n; t++) { const c = [0, 1, 2].map(k => wrap(Math.round(a[k] + dl[k] * t / n))), l = path[path.length - 1]; if (c.some((v, k) => v !== l[k])) path.push(c); } }
      path[path.length - 1] = this.goal.slice();
    }
    // tree drawing: one LineSegments for both trees, skipping edges that wrap through a face of the cube
    const pos = [], col = [], cA = new THREE.Color(0x0ea5e9), cB = new THREE.Color(0xec4899), v = q => this.c2v(q[0], q[1], q[2]);
    T.forEach((tr, ti) => { const c = ti ? cB : cA; for (let i = 1; i < tr.nodes.length; i++) { const a = tr.nodes[tr.par[i]], b = tr.nodes[i]; if ([0, 1, 2].some(k => Math.abs(a[k] - b[k]) > H)) continue; pos.push(...v(a).toArray(), ...v(b).toArray()); col.push(c.r, c.g, c.b, c.r, c.g, c.b); } });
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
    this.treeObj = new THREE.LineSegments(g, new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.75, depthWrite: false, depthTest: false })); this.treeObj.renderOrder = 2; this.scene.add(this.treeObj);
    this.path = path;
    Object.assign(this.stats, { ok: !!path, exp: T[0].nodes.length + T[1].nodes.length, ms: performance.now() - t0, len: path ? this.smoothLen * STEP * 180 / Math.PI : null, raw: rawLen != null ? rawLen * STEP * 180 / Math.PI : null, straight: this.straightClear(), method: 'rrt',
      why: cs[idx(...this.start)] ? 'start pose collides' : cs[idx(...this.goal)] ? 'goal pose collides' : !sameRegion ? 'goal in another free region' : path ? '' : 'no connection in 20k nodes' });
    this.cur = this.start.slice(); this.anim = path ? { k: 0, f: 0 } : null; this.trail = [];
    this.drawPath(); this.draw(); this.hooks.change && this.hooks.change(this);
  }
  straightClear() { const cs = this.cs, n = Math.ceil(this.cdist(this.start, this.goal) * 2); for (let t = 1; t < n; t++) { const c = [0, 1, 2].map(q => { let d = this.goal[q] - this.start[q]; if (d > N / 2) d -= N; if (d < -N / 2) d += N; return wrap(Math.round(this.start[q] + d * t / n)); }); if (cs[idx(...c)]) return false; } return true; }
  planAstar() {
    const t0 = performance.now(), cs = this.cs, s = idx(...this.start), g = idx(...this.goal), G = new Float32Array(N * N * N).fill(Infinity), par = new Int32Array(N * N * N).fill(-1), closed = new Uint8Array(N * N * N), heap = [];
    const [gi, gj, gk] = this.goal, h = (i, j, k) => { const a = Math.abs(i - gi), b = Math.abs(j - gj), c = Math.abs(k - gk); return Math.hypot(Math.min(a, N - a), Math.min(b, N - b), Math.min(c, N - c)); };
    const push = (f, c) => { heap.push([f, c]); let x = heap.length - 1; while (x > 0) { const p = (x - 1) >> 1; if (heap[p][0] <= heap[x][0]) break; [heap[p], heap[x]] = [heap[x], heap[p]]; x = p; } };
    const pop = () => { const top = heap[0], last = heap.pop(); if (heap.length) { heap[0] = last; let x = 0; for (;;) { const l = 2 * x + 1, r = l + 1; let m = x; if (l < heap.length && heap[l][0] < heap[m][0]) m = l; if (r < heap.length && heap[r][0] < heap[m][0]) m = r; if (m === x) break; [heap[m], heap[x]] = [heap[x], heap[m]]; x = m; } } return top; };
    const D = []; for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (let c = -1; c <= 1; c++) if (a || b || c) D.push([a, b, c, Math.hypot(a, b, c)]);
    let found = false, exp = 0;
    if (!cs[s] && !cs[g] && this.lab[s] === this.lab[g]) { G[s] = 0; push(h(...this.start), s); }
    while (heap.length) {
      const [, c] = pop(); if (closed[c]) continue; closed[c] = 1; exp++; if (c === g) { found = true; break; }
      const i = (c / (N * N)) | 0, j = ((c / N) | 0) % N, k = c % N;
      for (const [a, b, d, w] of D) { const ni = wrap(i + a), nj = wrap(j + b), nk = wrap(k + d), nc = idx(ni, nj, nk); if (cs[nc] || closed[nc]) continue; const ng = G[c] + w; if (ng < G[nc]) { G[nc] = ng; par[nc] = c; push(ng + h(ni, nj, nk), nc); } }
    }
    const un = c => [(c / (N * N)) | 0, ((c / N) | 0) % N, c % N];
    this.path = null;
    if (found) { const p = []; for (let c = g; c !== -1; c = par[c]) p.push(un(c)); this.path = p.reverse(); }
    // does the straight move (each joint the short way round) collide?
    let straight = true; { const n = Math.ceil(this.cdist(this.start, this.goal) * 2); for (let t = 1; t < n; t++) { const c = [0, 1, 2].map(q => { let d = this.goal[q] - this.start[q]; if (d > N / 2) d -= N; if (d < -N / 2) d += N; return wrap(Math.round(this.start[q] + d * t / n)); }); if (cs[idx(...c)]) { straight = false; break; } } }
    Object.assign(this.stats, { method: 'astar', raw: null, ok: found, exp, ms: performance.now() - t0, len: found ? G[g] * STEP * 180 / Math.PI : null, straight, why: cs[s] ? 'start pose collides' : cs[g] ? 'goal pose collides' : this.lab[s] !== this.lab[g] ? 'goal in another free region' : found ? '' : 'no collision-free motion' });
    this.cur = this.start.slice(); this.anim = found ? { k: 0, f: 0 } : null; this.trail = [];
    this.drawPath(); this.draw(); this.hooks.change && this.hooks.change(this);
  }
  drawPath() {
    this.pathObj.traverse(o => o.geometry?.dispose()); this.pathObj.clear();
    this.mStart.position.copy(this.c2v(...this.start)); this.mGoal.position.copy(this.c2v(...this.goal));
    if (!this.path) return;
    // split where the path wraps through a face of the cube, so the tube doesn't cut across the inside
    let seg = [this.c2v(...this.path[0])];
    const flush = () => { if (seg.length > 1) this.pathObj.add(new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(seg), Math.max(8, seg.length * 3), 0.016, 8), new THREE.MeshBasicMaterial({ color: 0x0b1220, toneMapped: false }))); };
    for (let q = 1; q < this.path.length; q++) { const a = this.path[q - 1], b = this.path[q]; if ([0, 1, 2].some(t => Math.abs(a[t] - b[t]) > 1)) { flush(); seg = []; } seg.push(this.c2v(...b)); }
    flush();
  }
  // hand target → the free cell whose hand is within 6 cm of it and closest (in C-space) to `ref`
  poseFor(x, y, ref) {
    let best = null, bd = Infinity, tol = 0.06;
    for (let i = 0; i < N; i++) { const x1 = LEN[0] * COS[i], y1 = LEN[0] * SIN[i];
      for (let j = 0; j < N; j++) { const a2 = ang(i) + ang(j), x2 = x1 + LEN[1] * Math.cos(a2), y2 = y1 + LEN[1] * Math.sin(a2); if (Math.hypot(x - x2, y - y2) > LEN[2] + tol) continue;
        for (let k = 0; k < N; k++) { const a3 = a2 + ang(k); if (Math.hypot(x - x2 - LEN[2] * Math.cos(a3), y - y2 - LEN[2] * Math.sin(a3)) > tol || this.cs[idx(i, j, k)]) continue; const d = this.cdist([i, j, k], ref); if (d < bd) { bd = d; best = [i, j, k]; } } } }
    return best;
  }
  // workspace canvas
  L() { const w = this.cv.width / devicePixelRatio, h = this.cv.height / devicePixelRatio, s = Math.min(w, h) - 24; return { ox: w / 2, oy: h / 2, px: s / (2 * EXT) }; }
  w2s(x, y) { const L = this.L(); return [L.ox + x * L.px, L.oy - y * L.px]; }
  s2w(sx, sy) { const L = this.L(); return [(sx - L.ox) / L.px, -(sy - L.oy) / L.px]; }
  bind() {
    const pos = e => { const r = this.cv.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
    this.cv.addEventListener('contextmenu', e => e.preventDefault());
    this.cv.addEventListener('pointerdown', e => {
      const [x, y] = this.s2w(...pos(e)), k = this.obs.findIndex(o => Math.hypot(o.x - x, o.y - y) < o.r + 0.05);
      if (k >= 0) { this.drag = { k, dx: this.obs[k].x - x, dy: this.obs[k].y - y }; this.cv.setPointerCapture(e.pointerId); return; }
      if (Math.hypot(x, y) > LEN[0] + LEN[1] + LEN[2]) return this.hooks.toast && this.hooks.toast('Out of reach: the arm is 1.8 m long');
      const which = e.shiftKey || e.button === 2 ? 'start' : 'goal', c = this.poseFor(x, y, which === 'start' ? this.cur : this.cur);
      if (!c) return this.hooks.toast && this.hooks.toast('No collision-free pose reaches that point');
      if (which === 'start') this.start = c; else { this.start = this.cur.slice(); this.goal = c; }
      this.plan();
    });
    this.cv.addEventListener('pointermove', e => {
      if (!this.drag) { const [x, y] = this.s2w(...pos(e)); this.cv.style.cursor = this.obs.some(o => Math.hypot(o.x - x, o.y - y) < o.r + 0.05) ? 'grab' : 'crosshair'; return; }
      const [x, y] = this.s2w(...pos(e)), o = this.obs[this.drag.k]; o.x = Math.max(-EXT + o.r, Math.min(EXT - o.r, x + this.drag.dx)); o.y = Math.max(-EXT + o.r, Math.min(EXT - o.r, y + this.drag.dy)); this.draw();
    });
    this.cv.addEventListener('pointerup', () => { if (!this.drag) return; this.drag = null; this.compute(); this.nudge(); this.plan(); });
    this.cv.addEventListener('dblclick', e => { const [x, y] = this.s2w(...pos(e)), k = this.obs.findIndex(o => Math.hypot(o.x - x, o.y - y) < o.r + 0.05); if (k >= 0) { this.obs.splice(k, 1); this.compute(); this.plan(); } });
  }
  // after an obstacle moves, step start/goal to the nearest free cell
  nudge() { for (const key of ['start', 'goal']) { const c = this[key]; if (!this.cs[idx(...c)]) continue; let best = null, bd = Infinity; for (let i = -6; i <= 6; i++) for (let j = -6; j <= 6; j++) for (let k = -6; k <= 6; k++) { const q = [wrap(c[0] + i), wrap(c[1] + j), wrap(c[2] + k)]; if (!this.cs[idx(...q)] && Math.hypot(i, j, k) < bd) { bd = Math.hypot(i, j, k); best = q; } } if (best) this[key] = best; } }
  addDisc() { if (this.obs.length >= 8) return false; for (let t = 0; t < 200; t++) { const th = Math.random() * 6.283, rad = 0.6 + Math.random() * 1.1, o = { x: Math.cos(th) * rad, y: Math.sin(th) * rad, r: 0.15 }; if (this.obs.every(p => Math.hypot(p.x - o.x, p.y - o.y) > p.r + o.r + 0.1)) { this.obs.push(o); this.compute(); this.nudge(); this.plan(); return true; } } return false; }
  draw() {
    const c = this.cv.getContext('2d'), W = this.cv.width, H = this.cv.height, d = devicePixelRatio, L = this.L(); c.setTransform(d, 0, 0, d, 0, 0); c.clearRect(0, 0, W, H);
    const [ox, oy] = this.w2s(0, 0), reach = (LEN[0] + LEN[1] + LEN[2]) * L.px;
    c.strokeStyle = '#e3ebf4'; c.lineWidth = 1; for (let g = -2; g <= 2; g += 0.25) { const [a, b] = this.w2s(g, -EXT), [e, f] = this.w2s(g, EXT), [p, q] = this.w2s(-EXT, g), [r, s] = this.w2s(EXT, g); c.beginPath(); c.moveTo(a, b); c.lineTo(e, f); c.moveTo(p, q); c.lineTo(r, s); c.stroke(); }
    c.setLineDash([4, 5]); c.strokeStyle = '#b8c6d8'; c.beginPath(); c.arc(ox, oy, reach, 0, 7); c.stroke(); c.setLineDash([]);
    this.obs.forEach((o, k) => { const [x, y] = this.w2s(o.x, o.y); c.fillStyle = OB[k % OB.length] + '30'; c.strokeStyle = OB[k % OB.length]; c.lineWidth = 1.6; c.beginPath(); c.arc(x, y, o.r * L.px, 0, 7); c.fill(); c.stroke(); });
    const arm = (cfg, col, w, alpha = 1) => { const P = this.fk(cfg).map(p => this.w2s(...p)); c.globalAlpha = alpha; c.strokeStyle = col; c.lineWidth = w; c.lineCap = 'round'; c.beginPath(); c.moveTo(...P[0]); for (let q = 1; q < 4; q++) c.lineTo(...P[q]); c.stroke(); c.fillStyle = '#fff'; for (let q = 0; q < 4; q++) { c.beginPath(); c.arc(...P[q], w * 0.55, 0, 7); c.fill(); c.stroke(); } c.globalAlpha = 1; };
    arm(this.start, '#0ea5e9', 3, 0.5); arm(this.goal, '#ec4899', 3, 0.5);
    if (this.trail.length > 1) { c.strokeStyle = '#0284c7'; c.lineWidth = 1.5; c.beginPath(); this.trail.forEach((p, q) => { const [x, y] = this.w2s(...p); q ? c.lineTo(x, y) : c.moveTo(x, y); }); c.stroke(); }
    arm(this.cur, '#0b1220', 5);
    c.fillStyle = '#7b8aa0'; c.font = '500 11px "Martian Mono", monospace'; c.fillText('workspace · click: goal · shift-click: start · drag discs · double-click: delete', 10, 16);
  }
  frame(dt) {
    if (this.anim && this.path) {
      const A = this.anim; A.f += dt * 14; // cells per second
      while (A.f >= 1 && A.k < this.path.length - 1) { A.f -= 1; A.k++; }
      if (A.k >= this.path.length - 1) { this.cur = this.path[this.path.length - 1].slice(); this.anim = null; }
      else this.cur = this.path[A.k].slice();
      const P = this.fk(this.cur); this.trail.push(P[3]); if (this.trail.length > 600) this.trail.shift();
      this.draw();
    }
    this.mCur.position.copy(this.c2v(...this.cur));
    this.orbit.update(); this.renderer.render(this.scene, this.cam);
  }
  resize() {
    const w = this.host.clientWidth, h = this.host.clientHeight; if (!w || !h) return;
    const ws = Math.min(h, w * 0.48), d = devicePixelRatio;
    this.cv.style.width = ws + 'px'; this.cv.style.height = ws + 'px'; this.cv.width = ws * d; this.cv.height = ws * d;
    const vw = Math.max(100, w - ws - 16); this.renderer.setSize(vw, h); this.cam.aspect = vw / h; this.cam.updateProjectionMatrix(); this.draw();
  }
}
