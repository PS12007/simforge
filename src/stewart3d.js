// Stewart platform (hexapod): a parallel robot. Six linear actuators join a fixed base to a moving plate, so the plate has
// all six degrees of freedom (x, y, z, roll, pitch, yaw).
//  · Inverse kinematics is trivial: leg i is the distance |p + R·bᵢ − aᵢ| between its base anchor aᵢ and its plate
//    anchor bᵢ (which rides on the plate's pose p, R). One line per leg, no iteration.
//  · Forward kinematics (pose from six leg lengths) has no closed form: up to 40 solutions in general. Here it is solved
//    by Newton's method from the previous pose, using the 6×6 Jacobian of leg lengths with respect to the pose.
// The legs are real actuators: each one moves at most VMAX m/s toward the length IK asks for, and the plate shown is
// where forward kinematics puts it given the legs it actually has. A ball rolls on top (solid sphere rolling without
// slipping: a = 5/7 of gravity's in-plane component); a cascaded controller tilts the plate to keep it on target.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const V = (x = 0, y = 0, z = 0) => new THREE.Vector3(x, y, z), D = Math.PI / 180;
const RB = 0.5, RP = 0.3, DB = 14 * D, DP = 16 * D, H0 = 0.42, STROKE = 0.13, VMAX = 0.35, PLATE_R = 0.36, BALL_R = 0.028, TOP = 0.014;

// 6×6 linear solve (Gaussian elimination, partial pivoting)
function solve6(A, b) {
  const n = 6, M = A.map((r, i) => [...r, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c; for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    [M[c], M[p]] = [M[p], M[c]]; const d = M[c][c]; if (Math.abs(d) < 1e-14) return null;
    for (let r = 0; r < n; r++) if (r !== c) { const f = M[r][c] / d; for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k]; }
  }
  return M.map((r, i) => r[n] / r[i]);
}
// eigenvalues of a symmetric matrix (cyclic Jacobi rotations)
function symEig(S) {
  const n = S.length, A = S.map(r => r.slice());
  for (let sweep = 0; sweep < 40; sweep++) {
    let off = 0; for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) off += A[i][j] * A[i][j]; if (off < 1e-20) break;
    for (let p = 0; p < n; p++) for (let q = p + 1; q < n; q++) {
      if (Math.abs(A[p][q]) < 1e-15) continue;
      const th = (A[q][q] - A[p][p]) / (2 * A[p][q]), t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1)), c = 1 / Math.sqrt(t * t + 1), s = t * c;
      for (let k = 0; k < n; k++) { const akp = A[k][p], akq = A[k][q]; A[k][p] = c * akp - s * akq; A[k][q] = s * akp + c * akq; }
      for (let k = 0; k < n; k++) { const apk = A[p][k], aqk = A[q][k]; A[p][k] = c * apk - s * aqk; A[q][k] = s * apk + c * aqk; }
    }
  }
  return A.map((r, i) => r[i]);
}

export class Stewart3D {
  constructor(host, hooks = {}) {
    this.host = host; this.hooks = hooks; this.rainbow = document.documentElement.dataset.theme === 'rainbow';
    this.opts = { task: 'ball', pattern: 'hold', work: false, legsPhys: true, wn: 2.6, ff: true, sense: 'perfect', noise: 0.003 };
    // anchors: base pairs at 0/120/240° ± DB; plate pairs at 60/180/300° ∓ (60° − DP), so the legs zig-zag
    this.a = []; this.b = [];
    for (let i = 0; i < 6; i++) {
      const k = Math.floor(i / 2), sgn = i % 2 ? 1 : -1, ab = k * 120 * D + sgn * DB, pb = k * 120 * D + sgn * (60 * D - DP);
      this.a.push(V(RB * Math.cos(ab), 0.06, RB * Math.sin(ab))); this.b.push(V(RP * Math.cos(pb), -0.012, RP * Math.sin(pb)));
    }
    this.home = [0, 0, 0, 0, 0, 0]; this.L0 = this.ik(this.home)[0][0]; this.Lmin = this.L0 - STROKE; this.Lmax = this.L0 + STROKE;
    // scene
    const R = this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    R.setPixelRatio(Math.min(2, devicePixelRatio)); R.shadowMap.enabled = true; R.shadowMap.type = THREE.PCFSoftShadowMap; R.toneMapping = THREE.ACESFilmicToneMapping;
    host.appendChild(R.domElement);
    const S = this.scene = new THREE.Scene();
    this.cam = new THREE.PerspectiveCamera(38, 1, 0.01, 50); this.cam.position.set(1.15, 1.05, 1.35);
    this.orbit = new OrbitControls(this.cam, R.domElement); this.orbit.target.set(0, 0.3, 0); this.orbit.enableDamping = true; this.orbit.maxPolarAngle = Math.PI * 0.49;
    S.add(new THREE.HemisphereLight(0xffffff, 0xcfe3f5, 1.4));
    const sun = new THREE.DirectionalLight(0xffffff, 2.3); sun.position.set(1.2, 3, 0.8); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -1, right: 1, top: 1, bottom: -1, near: 0.5, far: 8 }); sun.shadow.bias = -0.0004; S.add(sun);
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(30, 30), new THREE.ShadowMaterial({ opacity: 0.15 })); floor.rotation.x = -Math.PI / 2; floor.receiveShadow = true; S.add(floor);
    const grid = new THREE.GridHelper(30, 150, 0x7dd3fc, 0xd6e6f5); grid.material.transparent = true; grid.material.opacity = 0.45; S.add(grid);
    const accent = this.rainbow ? 0xc084fc : 0x38bdf8, glossy = c => new THREE.MeshStandardMaterial({ color: c, roughness: 0.28, metalness: 0.1 });
    // base: a low drum with an LED edge
    const base = new THREE.Mesh(new THREE.CylinderGeometry(RB + 0.08, RB + 0.1, 0.05, 72), glossy(0xf8fbff)); base.position.y = 0.025; base.castShadow = base.receiveShadow = true; S.add(base);
    const edge = new THREE.Mesh(new THREE.TorusGeometry(RB + 0.085, 0.006, 8, 96), new THREE.MeshStandardMaterial({ color: 0xffffff, emissive: accent, emissiveIntensity: 1.1, toneMapped: false })); edge.rotation.x = Math.PI / 2; edge.position.y = 0.051; S.add(edge);
    // legs: an outer cylinder from the base joint, a polished rod from the plate joint, an LED ring that shows extension
    this.legs = [];
    for (let i = 0; i < 6; i++) {
      const g = new THREE.Group(), tubeL = this.Lmin - 0.03, rodL = this.Lmax - this.Lmin + 0.08;
      const tube = new THREE.Mesh(new THREE.CylinderGeometry(0.021, 0.024, tubeL, 24), glossy(0xe8f0f8)); tube.position.y = tubeL / 2; tube.castShadow = true;
      const rod = new THREE.Mesh(new THREE.CylinderGeometry(0.011, 0.011, rodL, 16), new THREE.MeshStandardMaterial({ color: 0xf1f5f9, roughness: 0.18, metalness: 0.35 })); rod.castShadow = true;
      const ring = new THREE.Mesh(new THREE.TorusGeometry(0.023, 0.006, 8, 24), new THREE.MeshStandardMaterial({ color: 0xffffff, emissive: accent, emissiveIntensity: 1.6, toneMapped: false })); ring.rotation.x = Math.PI / 2; ring.position.y = tubeL;
      const rg = new THREE.Group(); rg.add(rod); g.add(tube, ring, rg); S.add(g);
      const joint = new THREE.Mesh(new THREE.SphereGeometry(0.026, 20, 14), glossy(0xcbd5e1)); joint.position.copy(this.a[i]); joint.castShadow = true; S.add(joint);
      this.legs.push({ g, rod, rg, ring, rodL, tubeL });
    }
    // plate: frosted disc with a target ring, the ball trail and plate-side joints, all in plate coordinates
    const P = this.plate = new THREE.Group(); S.add(P);
    const disc = this.disc = new THREE.Mesh(new THREE.CylinderGeometry(PLATE_R, PLATE_R, 0.024, 72), new THREE.MeshStandardMaterial({ color: 0xf2f8ff, roughness: 0.35, metalness: 0.05, transparent: true, opacity: 0.93 }));
    disc.castShadow = disc.receiveShadow = true; P.add(disc);
    const rim = new THREE.Mesh(new THREE.TorusGeometry(PLATE_R, 0.007, 8, 96), new THREE.MeshStandardMaterial({ color: 0xffffff, emissive: accent, emissiveIntensity: 0.9, toneMapped: false })); rim.rotation.x = Math.PI / 2; rim.position.y = TOP - 0.002; P.add(rim);
    const pg = new THREE.PolarGridHelper(PLATE_R * 0.96, 12, 4, 64, 0xbfd7ec, 0xdbe8f4); pg.position.y = TOP + 0.0005; P.add(pg);
    for (const bp of this.b) { const j = new THREE.Mesh(new THREE.SphereGeometry(0.022, 16, 12), glossy(0xcbd5e1)); j.position.copy(bp); P.add(j); }
    this.tgt = new THREE.Mesh(new THREE.RingGeometry(0.034, 0.042, 40), new THREE.MeshBasicMaterial({ color: 0xec4899, side: THREE.DoubleSide, toneMapped: false })); this.tgt.rotation.x = -Math.PI / 2; this.tgt.position.y = TOP + 0.001; P.add(this.tgt);
    this.trailN = 400; this.trailPos = new Float32Array(this.trailN * 3); const tg = new THREE.BufferGeometry(); tg.setAttribute('position', new THREE.BufferAttribute(this.trailPos, 3));
    this.trail = new THREE.Line(tg, new THREE.LineBasicMaterial({ color: this.rainbow ? 0x8b5cf6 : 0x0284c7, transparent: true, opacity: 0.7 })); this.trail.frustumCulled = false; P.add(this.trail); this.trailK = 0;
    this.measPts = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0xec4899, size: 0.009, transparent: true, opacity: 0.85 })); this.measPts.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(24 * 3), 3)); this.measPts.frustumCulled = false; P.add(this.measPts);
    this.ghost = new THREE.Mesh(new THREE.RingGeometry(BALL_R * 0.95, BALL_R * 1.25, 36), new THREE.MeshBasicMaterial({ color: this.rainbow ? 0x8b5cf6 : 0x0284c7, side: THREE.DoubleSide, transparent: true, opacity: 0.8 })); this.ghost.rotation.x = -Math.PI / 2; this.ghost.position.y = TOP + 0.0015; P.add(this.ghost);
    this.ball = new THREE.Mesh(new THREE.SphereGeometry(BALL_R, 32, 24), new THREE.MeshStandardMaterial({ color: this.rainbow ? 0xf0abfc : 0x7dd3fc, roughness: 0.12, metalness: 0.35 }));
    this.ball.castShadow = true; S.add(this.ball);
    { const stripe = new THREE.Mesh(new THREE.TorusGeometry(BALL_R * 1.001, 0.004, 6, 32), new THREE.MeshBasicMaterial({ color: 0xffffff })); this.ball.add(stripe); }
    // reachable workspace cloud (rebuilt on demand)
    this.cloud = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ size: 0.016, vertexColors: true, transparent: true, opacity: 0.8, depthWrite: false, depthTest: false })); this.cloud.renderOrder = 5; this.cloud.visible = false; S.add(this.cloud);
    // click the plate to move the ball target
    const ray = new THREE.Raycaster(), ptr = new THREE.Vector2(); let down = null;
    R.domElement.addEventListener('pointerdown', e => { down = [e.clientX, e.clientY]; });
    R.domElement.addEventListener('pointerup', e => {
      if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4 || this.opts.task !== 'ball') return;
      const r = R.domElement.getBoundingClientRect(); ptr.set((e.clientX - r.left) / r.width * 2 - 1, -(e.clientY - r.top) / r.height * 2 + 1); ray.setFromCamera(ptr, this.cam);
      const hit = ray.intersectObject(disc)[0]; if (!hit) return; const l = P.worldToLocal(hit.point.clone()); const rr = Math.hypot(l.x, l.z), lim = PLATE_R * 0.7;
      this.target = rr > lim ? [l.x / rr * lim, l.z / rr * lim] : [l.x, l.z]; this.opts.pattern = 'hold'; this.hooks.pattern?.('hold');
    });
    this.reset();
    this.ro = new ResizeObserver(() => this.resize()); this.ro.observe(host); this.resize();
  }
  // pose → rotation (yaw about y, then pitch about z, then roll about x) and world position
  rot(x) { return new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(x[3], x[5], x[4], 'YZX')); }
  pos(x) { return V(x[0], H0 + x[1], x[2]); }
  // inverse kinematics: leg vectors and lengths
  ik(x) { const M = this.rot(x), p = this.pos(x), L = [], dirs = []; for (let i = 0; i < 6; i++) { const w = this.b[i].clone().applyMatrix4(M).add(p), d = w.sub(this.a[i]); L.push(d.length()); dirs.push(d); } return [L, dirs]; }
  valid(L) { return L.every(l => l >= this.Lmin - 1e-9 && l <= this.Lmax + 1e-9); }
  jac(x) { const h = 1e-6, L0 = this.ik(x)[0], J = L0.map(() => new Array(6)); for (let k = 0; k < 6; k++) { const y = x.slice(); y[k] += h; const L1 = this.ik(y)[0]; for (let i = 0; i < 6; i++) J[i][k] = (L1[i] - L0[i]) / h; } return J; }
  // forward kinematics: Newton on ik(x) = L starting from the last pose
  fk(L, x0) {
    let x = x0.slice(), it = 0, res = 1;
    for (; it < 12; it++) { const r = this.ik(x)[0].map((l, i) => l - L[i]); res = Math.max(...r.map(Math.abs)); if (res < 1e-10) break; const dx = solve6(this.jac(x), r); if (!dx) break; x = x.map((v, k) => v - dx[k]); }
    return { x, it, res };
  }
  // dexterity: smallest over largest singular value of the leg Jacobian (with angles scaled by the plate radius)
  dexterity(x) { const J = this.jac(x).map(r => r.map((v, k) => k > 2 ? v / RP : v)), JtJ = J[0].map((_, i) => J[0].map((_, j) => J.reduce((s, r) => s + r[i] * r[j], 0))), ev = symEig(JtJ).map(v => Math.sqrt(Math.max(0, v))); return Math.min(...ev) / Math.max(...ev); }
  reset() {
    this.x = this.home.slice(); this.cmd = this.home.slice(); this.Lc = this.ik(this.x)[0]; this.La = this.Lc.slice(); this.t = 0;
    this.manual = [0, 0, 0, 0, 0, 0]; this.ballP = [0.12, -0.08]; this.ballV = [0, 0]; this.target = [0, 0]; this.falls = 0; this.clipped = 0; this.flickT = null; this.settle = null; this.errLog = []; this.fkIt = 0; this.fkRes = 0; this.trailK = 0; this.drop = null; this.resetSense();
  }
  // ── Sensing ──
  // perfect: the controller reads the true ball state. camera: 30 Hz, Gaussian noise σ, each frame arrives 1 frame
  // (33 ms) late. raw: position = last frame, velocity = difference of the last two frames. kalman: a 2-state filter per
  // axis (position, velocity) that predicts with the same rolling-ball model the plate is driven by (input: the plate tilt
  // from forward kinematics) and corrects with each frame at the time it was taken, then rolls the correction forward.
  resetSense() { this.est = { p: this.ballP.slice(), v: this.ballV.slice(), P: [[[1e-4, 0], [0, 1e-3]], [[1e-4, 0], [0, 1e-3]]] }; this.camT = 0; this.queue = []; this.hist = []; this.meas = []; this.lastZ = null; this.estLog = []; this.tiltLog = []; this.lastTilt = null; }
  gauss() { let u = 0, v = 0; while (!u) u = Math.random(); while (!v) v = Math.random(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); }
  sense(dt, acc) {
    const o = this.opts, E = this.est;
    if (o.sense === 'perfect') { E.p = this.ballP.slice(); E.v = this.ballV.slice(); return; }
    // camera frames: taken every 1/30 s, delivered one frame later
    this.camT += dt; const FR = 1 / 30;
    if (this.camT >= FR) { this.camT -= FR; this.queue.push({ t: this.t, z: [this.ballP[0] + o.noise * this.gauss(), this.ballP[1] + o.noise * this.gauss()] }); }
    const ready = []; while (this.queue.length && this.queue[0].t <= this.t - FR + 1e-9) ready.push(this.queue.shift());
    if (o.sense === 'raw') {
      for (const m of ready) { if (this.lastZ) E.v = [0, 1].map(k => (m.z[k] - this.lastZ.z[k]) / (m.t - this.lastZ.t)); E.p = m.z.slice(); this.lastZ = m; this.meas.push(m.z); }
      if (this.meas.length > 24) this.meas.splice(0, this.meas.length - 24); return;
    }
    // Kalman: predict with the known model (a = 5/7·g_inplane − 0.15·v), constant-acceleration process noise q
    const q = this.opts.q ?? 0.1;   // process noise (m/s²)²·s: smaller = smoother plate, slower to notice a flick
    for (let k = 0; k < 2; k++) {
      const a = acc[k] - 0.15 * E.v[k]; E.v[k] += a * dt; E.p[k] += E.v[k] * dt;   // same integrator as the ball
      const P = E.P[k], f = 1 - 0.15 * dt, p00 = P[0][0] + dt * (P[1][0] + P[0][1]) + dt * dt * P[1][1], p01 = f * (P[0][1] + dt * P[1][1]), p11 = f * f * P[1][1];
      E.P[k] = [[p00 + q * dt ** 4 / 4, p01 + q * dt ** 3 / 2], [p01 + q * dt ** 3 / 2, p11 + q * dt * dt]];
    }
    this.hist.push({ t: this.t, p: E.p.slice(), v: E.v.slice() }); while (this.hist.length && this.hist[0].t < this.t - 0.2) this.hist.shift();
    for (const m of ready) {
      // the state the filter had when the frame was taken
      let h = this.hist[0]; for (const x of this.hist) { if (x.t > m.t) break; h = x; }
      const R = o.noise * o.noise + 1e-10;
      for (let k = 0; k < 2; k++) {
        const P = E.P[k], S = P[0][0] + R, K0 = P[0][0] / S, K1 = P[1][0] / S, inn = m.z[k] - h.p[k];
        // the correction is made at the frame's time and carried forward by the constant-velocity transition, both to
        // the current estimate and to the stored past ones (later frames compare against those)
        E.p[k] += K0 * inn + (this.t - h.t) * K1 * inn; E.v[k] += K1 * inn;
        for (const x of this.hist) if (x.t >= h.t) { x.p[k] += K0 * inn + (x.t - h.t) * K1 * inn; x.v[k] += K1 * inn; }
        E.P[k] = [[(1 - K0) * P[0][0], (1 - K0) * P[0][1]], [P[1][0] - K1 * P[0][0], P[1][1] - K1 * P[0][1]]];
      }
      this.meas.push(m.z);
    }
    if (this.meas.length > 24) this.meas.splice(0, this.meas.length - 24);
  }
  // the pose the task wants (before leg limits)
  desired(dt) {
    const t = this.t, m = this.manual, o = this.opts;
    if (o.task === 'pose') return m.slice();
    if (o.task === 'dance') { const s = Math.sin, w = 2 * Math.PI * 0.18; return [0.05 * s(w * t), 0.045 * s(w * 1.7 * t + 1), 0.05 * s(w * 1.3 * t + 2), 6 * D * s(w * 2.1 * t), 6 * D * s(w * 1.6 * t + 0.5), 11 * D * s(w * 0.9 * t + 1.2)]; }
    // ball: the pattern moves the target; a PD on the ball (in plate coordinates) asks for an acceleration, and the plate
    // tilt that makes gravity supply it: ẍ = −5/7·g·sin(pitch), z̈ = 5/7·g·sin(roll) for a solid ball rolling without slip
    const pat = o.pattern, w = 2 * Math.PI * 0.12; let td = [0, 0], tdd = [0, 0];   // target velocity and acceleration (feed-forward)
    if (pat === 'circle') { this.target = [0.16 * Math.cos(w * t), 0.16 * Math.sin(w * t)]; td = [-0.16 * w * Math.sin(w * t), 0.16 * w * Math.cos(w * t)]; tdd = [-0.16 * w * w * Math.cos(w * t), -0.16 * w * w * Math.sin(w * t)]; }
    if (pat === 'eight') { this.target = [0.19 * Math.sin(w * t), 0.12 * Math.sin(2 * w * t)]; td = [0.19 * w * Math.cos(w * t), 0.24 * w * Math.cos(2 * w * t)]; tdd = [-0.19 * w * w * Math.sin(w * t), -0.48 * w * w * Math.sin(2 * w * t)]; }
    const wn = o.wn, z = 0.9, g = 9.81, lim = 11 * D, acc = [0, 1].map(k => (o.ff ? tdd[k] : 0) + wn * wn * (this.target[k] - this.est.p[k]) + 2 * z * wn * (td[k] - this.est.v[k]));
    const pitch = Math.asin(Math.max(-1, Math.min(1, -acc[0] * 7 / (5 * g)))), roll = Math.asin(Math.max(-1, Math.min(1, acc[1] * 7 / (5 * g))));
    return [0, m[1], 0, Math.max(-lim, Math.min(lim, roll)), Math.max(-lim, Math.min(lim, pitch)), m[5]];
  }
  step(dt) {
    this.t += dt;
    // desired pose → nearest reachable pose on the straight line from the current command (bisection on the leg limits)
    const want = this.desired(dt); let f = 1;
    if (!this.valid(this.ik(want)[0])) { let lo = 0, hi = 1; for (let k = 0; k < 20; k++) { const mid = (lo + hi) / 2, y = this.cmd.map((v, i) => v + (want[i] - v) * mid); if (this.valid(this.ik(y)[0])) lo = mid; else hi = mid; } f = lo; this.clipped++; }
    this.cmd = this.cmd.map((v, i) => v + (want[i] - v) * f); this.Lc = this.ik(this.cmd)[0];
    // actuators: each leg slews toward its commanded length at ≤ VMAX; the plate is wherever forward kinematics says
    if (this.opts.legsPhys) for (let i = 0; i < 6; i++) this.La[i] += Math.max(-VMAX * dt, Math.min(VMAX * dt, this.Lc[i] - this.La[i])); else this.La = this.Lc.slice();
    const F = this.fk(this.La, this.x); this.x = F.x; this.fkIt = F.it; this.fkRes = F.res;
    // ball, in plate coordinates (the plate's own acceleration is ignored: it is small next to the tilt term)
    if (!this.drop) {
      const gl = V(0, -9.81, 0).applyMatrix4(new THREE.Matrix4().copy(this.rot(this.x)).invert());
      const acc = [5 / 7 * gl.x, 5 / 7 * gl.z];
      for (let k = 0; k < 2; k++) { const a = acc[k] - 0.15 * this.ballV[k]; this.ballV[k] += a * dt; this.ballP[k] += this.ballV[k] * dt; }
      this.sense(dt, acc);
      this.estLog.push(Math.hypot(this.est.p[0] - this.ballP[0], this.est.p[1] - this.ballP[1])); if (this.estLog.length > 2400) this.estLog.shift();
      // plate jitter: how fast the commanded tilt changes (noise fed straight to the motors shows up here)
      const tilt = [this.cmd[3], this.cmd[4]]; if (this.lastTilt) { this.tiltLog.push(Math.hypot(tilt[0] - this.lastTilt[0], tilt[1] - this.lastTilt[1]) / dt); if (this.tiltLog.length > 2400) this.tiltLog.shift(); } this.lastTilt = tilt;
      if (Math.hypot(...this.ballP) > PLATE_R - BALL_R * 0.3) { this.falls++; this.drop = { t: 0, p: this.ballWorld(), v: V(this.ballV[0], 0, this.ballV[1]) }; }
      const e = Math.hypot(this.ballP[0] - this.target[0], this.ballP[1] - this.target[1]);
      if (this.opts.task === 'ball') { this.errLog.push(e); if (this.errLog.length > 600) this.errLog.shift(); }
      if (this.flickT != null && this.settle == null) { if (e < 0.01) { if (this.calmSince == null) this.calmSince = this.t; else if (this.t - this.calmSince > 0.5) this.settle = this.calmSince - this.flickT; } else this.calmSince = null; }
    } else {
      this.drop.t += dt; this.drop.v.y -= 9.81 * dt; this.drop.p.addScaledVector(this.drop.v, dt); if (this.drop.p.y < BALL_R) { this.drop.p.y = BALL_R; this.drop.v.multiplyScalar(0.5); this.drop.v.y *= -0.4; }
      if (this.drop.t > 1.4) { this.drop = null; this.ballP = [0, 0]; this.ballV = [0, 0]; this.trailK = 0; this.resetSense(); }
    }
  }
  ballWorld() { return V(this.ballP[0], TOP + BALL_R, this.ballP[1]).applyMatrix4(this.plate.matrixWorld); }
  flick() { if (this.drop) return; const a = Math.random() * 2 * Math.PI; this.ballV[0] += 0.45 * Math.cos(a); this.ballV[1] += 0.45 * Math.sin(a); this.flickT = this.t; this.settle = null; this.calmSince = null; }
  place() {
    const M = this.rot(this.x), p = this.pos(this.x); this.plate.position.copy(p); this.plate.quaternion.setFromRotationMatrix(M); this.plate.updateMatrixWorld(true);
    const up = V(0, 1, 0), q = new THREE.Quaternion(), c = new THREE.Color();
    for (let i = 0; i < 6; i++) {
      const Lg = this.legs[i], top = this.b[i].clone().applyMatrix4(M).add(p), d = top.clone().sub(this.a[i]), len = d.length(); d.normalize(); q.setFromUnitVectors(up, d);
      Lg.g.position.copy(this.a[i]); Lg.g.quaternion.copy(q); Lg.rg.position.y = len - Lg.rodL / 2 - 0.005;
      const ext = (len - this.Lmin) / (this.Lmax - this.Lmin), atLim = ext < 0.01 || ext > 0.99;
      if (atLim) c.set(0xec4899); else if (this.rainbow) c.setHSL(0.55 + ext * 0.3, 0.85, 0.58); else c.setRGB(0.22 + 0.33 * ext, 0.74 - 0.38 * ext, 0.97);
      Lg.ring.material.emissive.copy(c);
    }
    this.tgt.position.x = this.target[0]; this.tgt.position.z = this.target[1]; this.tgt.visible = this.opts.task === 'ball';
    this.ball.visible = this.opts.task === 'ball';
    const cam = this.opts.sense !== 'perfect' && this.opts.task === 'ball' && !this.drop; this.measPts.visible = this.ghost.visible = cam;
    if (cam) { const a = this.measPts.geometry.attributes.position; this.meas.forEach((z, i) => a.setXYZ(i, z[0], TOP + 0.003, z[1])); a.needsUpdate = true; this.measPts.geometry.setDrawRange(0, this.meas.length); this.ghost.position.x = this.est.p[0]; this.ghost.position.z = this.est.p[1]; }
    if (this.drop) this.ball.position.copy(this.drop.p);
    else {
      const prev = this.ball.position.clone(); this.ball.position.copy(this.ballWorld());
      const mv = this.ball.position.clone().sub(prev), dist = mv.length(); if (dist > 1e-6 && dist < 0.2) { const ax = V(mv.z, 0, -mv.x).normalize(); this.ball.rotateOnWorldAxis(ax, dist / BALL_R); }
      if (this.opts.task === 'ball') { const v = [this.ballP[0], TOP + 0.002, this.ballP[1]]; if (this.trailK < this.trailN) { this.trailPos.set(v, this.trailK * 3); this.trailK++; } else { this.trailPos.copyWithin(0, 3); this.trailPos.set(v, (this.trailN - 1) * 3); } }
      this.trail.geometry.setDrawRange(0, this.opts.task === 'ball' ? this.trailK : 0); this.trail.geometry.attributes.position.needsUpdate = true;
    }
  }
  // positions the plate centre can reach at the current orientation, coloured by dexterity
  buildWorkspace() {
    const o = this.opts.task === 'pose' ? this.manual : this.cmd, pts = [], cols = [], c = new THREE.Color(); let n = 0, tot = 0; const t0 = performance.now();
    for (let x = -0.3; x <= 0.3001; x += 0.02) for (let y = -0.2; y <= 0.2001; y += 0.02) for (let z = -0.3; z <= 0.3001; z += 0.02) {
      tot++; const pose = [x, y, z, o[3], o[4], o[5]]; if (!this.valid(this.ik(pose)[0])) continue; n++;
      const dx = this.dexterity(pose); pts.push(x, H0 + y, z); if (this.rainbow) c.setHSL(0.83 - dx * 0.35, 0.8, 0.6); else c.set(0x8b5cf6).lerp(new THREE.Color(0x0ea5e9), Math.min(1, dx / 0.5));   // violet = clumsy, blue = dexterous
      cols.push(c.r, c.g, c.b);
    }
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3)); g.setAttribute('color', new THREE.Float32BufferAttribute(cols, 3));
    this.cloud.geometry.dispose(); this.cloud.geometry = g; this.wsStats = { n, tot, vol: n * 0.02 ** 3 * 1000, ms: performance.now() - t0 };
    return this.wsStats;
  }
  frame(dt) {
    this.disc.material.opacity = this.cloud.visible ? 0.3 : 0.93;
    const sub = 4; for (let k = 0; k < sub; k++) this.step(dt / sub);
    this.place(); this.orbit.update(); this.renderer.render(this.scene, this.cam);
  }
  stats() {
    const L = this.La, ext = L.map(l => (l - this.Lmin) / (this.Lmax - this.Lmin)), lg = this.errLog, rms = lg.length ? Math.sqrt(lg.reduce((s, e) => s + e * e, 0) / lg.length) : null;
    return { x: this.x, L, Lc: this.Lc, ext, Lmin: this.Lmin, Lmax: this.Lmax, dex: this.dexterity(this.x), fkIt: this.fkIt, fkRes: this.fkRes, err: lg.length ? lg[lg.length - 1] : null, rms, falls: this.falls, settle: this.settle, flicked: this.flickT != null, clipped: this.clipped, task: this.opts.task, ws: this.wsStats,
      estRms: this.estLog.length ? Math.sqrt(this.estLog.reduce((s, e) => s + e * e, 0) / this.estLog.length) : null, jitter: this.tiltLog.length ? Math.sqrt(this.tiltLog.reduce((s, e) => s + e * e, 0) / this.tiltLog.length) : null, sense: this.opts.sense };
  }
  resize() { const w = this.host.clientWidth, h = this.host.clientHeight; if (!w || !h) return; this.renderer.setSize(w, h); this.cam.aspect = w / h; this.cam.updateProjectionMatrix(); }
}
