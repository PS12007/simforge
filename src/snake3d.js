// Snake robot: N links joined by N−1 yaw joints, lying on the ground.
// Gait: the serpenoid curve (Hirose 1993). Joint i follows φ_i(t) = α·sin(ωt − iβ) + γ, a wave travelling head → tail;
// β sets how many waves fit on the body, γ bends the whole body to steer.
// Ground: resistive-force theory. Each link feels viscous friction F = −ℓ(c_t v_t t + c_n v_n n): cheap to slide along
// itself, expensive to slide sideways (c_n > c_t, like scales or passive wheels). The snake has no inertia, so at every
// instant the net friction force and torque on the whole body must be zero. Joint rates are commanded, so that is three
// linear equations for the three unknown body rates (ẋ, ż, θ̇) of link 0. Solving them each step is the whole simulation.
// With c_n = c_t no wave can produce net motion: the slider lets you check.
// Sidewinding adds a second, vertical wave a quarter period behind the horizontal one. Where it is up, the link is lifted
// off the ground and carries (almost) no friction, so only the links on the ground push. The body moves roughly sideways,
// leaving parallel tracks, and it works even on isotropic ground (c_n = c_t), where slithering cannot move at all.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const V = (x = 0, y = 0, z = 0) => new THREE.Vector3(x, y, z);

export class Snake3D {
  constructor(host) {
    this.host = host;
    this.opts = { n: 16, len: 0.075, amp: 0.7, waves: 1.2, freq: 0.8, ratio: 8, steer: true, arrows: true, manualTurn: 0, mode: 'slither', lift: 0.45 };
    const R = this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    R.setPixelRatio(Math.min(2, devicePixelRatio)); R.shadowMap.enabled = true; R.shadowMap.type = THREE.PCFSoftShadowMap; R.toneMapping = THREE.ACESFilmicToneMapping;
    host.appendChild(R.domElement);
    const S = this.scene = new THREE.Scene();
    this.cam = new THREE.PerspectiveCamera(40, 1, 0.01, 80); this.cam.position.set(0.9, 1.25, 1.5);
    this.orbit = new OrbitControls(this.cam, R.domElement); this.orbit.enableDamping = true; this.orbit.maxPolarAngle = Math.PI * 0.47;
    S.add(new THREE.HemisphereLight(0xffffff, 0xcfe3f5, 1.5));
    const sun = this.sun = new THREE.DirectionalLight(0xffffff, 2.2); sun.position.set(1.5, 4, 1); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -1.4, right: 1.4, top: 1.4, bottom: -1.4, near: 0.5, far: 10 }); S.add(sun, sun.target);
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(80, 80), new THREE.ShadowMaterial({ opacity: 0.16 })); floor.rotation.x = -Math.PI / 2; floor.receiveShadow = true; S.add(floor);
    const grid = new THREE.GridHelper(80, 400, 0x7dd3fc, 0xd6e6f5); grid.material.transparent = true; grid.material.opacity = 0.45; S.add(grid);
    // head trail, friction arrows, goal beacon
    this.trailN = 1500; this.trailPos = new Float32Array(this.trailN * 3); const tg = new THREE.BufferGeometry(); tg.setAttribute('position', new THREE.BufferAttribute(this.trailPos, 3));
    this.trail = new THREE.Line(tg, new THREE.LineBasicMaterial({ color: 0x0284c7, transparent: true, opacity: 0.55 })); this.trail.frustumCulled = false; S.add(this.trail);
    this.arrowPos = new Float32Array(64 * 6); const ag = new THREE.BufferGeometry(); ag.setAttribute('position', new THREE.BufferAttribute(this.arrowPos, 3));
    this.arrows = new THREE.LineSegments(ag, new THREE.LineBasicMaterial({ color: 0xec4899 })); this.arrows.frustumCulled = false; S.add(this.arrows);
    this.goal = new THREE.Group(); { const ring = new THREE.Mesh(new THREE.TorusGeometry(0.06, 0.008, 10, 40), new THREE.MeshBasicMaterial({ color: 0xec4899, toneMapped: false })); ring.rotation.x = Math.PI / 2; ring.position.y = 0.004; this.goal.add(ring);
      const pin = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.004, 0.16, 8), new THREE.MeshBasicMaterial({ color: 0xec4899 })); pin.position.y = 0.08; this.goal.add(pin); } this.goal.visible = false; S.add(this.goal);
    // click the floor to set a goal
    const ray = new THREE.Raycaster(), ptr = new THREE.Vector2(), plane = new THREE.Plane(V(0, 1, 0), 0), hit = V(); let down = null;
    R.domElement.addEventListener('pointerdown', e => { down = [e.clientX, e.clientY]; });
    R.domElement.addEventListener('pointerup', e => {
      if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4) return;
      const r = R.domElement.getBoundingClientRect(); ptr.set((e.clientX - r.left) / r.width * 2 - 1, -(e.clientY - r.top) / r.height * 2 + 1); ray.setFromCamera(ptr, this.cam);
      if (ray.ray.intersectPlane(plane, hit)) this.setGoal(hit.x, hit.z);
    });
    // sidewinding tracks: a mark where each link touches down (ring buffer of instanced flat capsules)
    this.trackN = 900; this.tracks = new THREE.InstancedMesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ color: 0x0ea5e9, transparent: true, opacity: 0.28, depthWrite: false }), this.trackN);
    this.tracks.count = 0; this.tracks.frustumCulled = false; this.trackK = 0; S.add(this.tracks); this._tm = new THREE.Object3D();
    this.build(); this.reset();
    this.ro = new ResizeObserver(() => this.resize()); this.ro.observe(host); this.resize();
  }
  build() {
    if (this.body) { this.scene.remove(this.body); this.body.traverse(o => { o.geometry?.dispose(); o.material?.dispose?.(); }); }
    const { n, len } = this.opts, B = this.body = new THREE.Group(); this.links = [];
    const rad = 0.022;
    for (let i = 0; i < n; i++) {
      const taper = i < n - 4 ? 1 : 1 - (i - (n - 4)) * 0.16, m = new THREE.Mesh(new THREE.CapsuleGeometry(rad * taper, len - rad * 1.2, 6, 16), new THREE.MeshStandardMaterial({ roughness: 0.35, metalness: 0.05 }));
      m.rotation.z = Math.PI / 2; const g = new THREE.Group(); g.add(m); m.castShadow = true;
      const ring = new THREE.Mesh(new THREE.TorusGeometry(rad * taper * 1.02, rad * 0.22, 8, 24), new THREE.MeshStandardMaterial({ color: 0xffffff, emissive: 0x38bdf8, emissiveIntensity: 0.9, toneMapped: false }));
      ring.rotation.y = Math.PI / 2; ring.position.x = -len / 2; g.add(ring); g.userData = { m, ring };
      B.add(g); this.links.push(g);
    }
    const head = this.links[0], eye = c => { const e = new THREE.Mesh(new THREE.SphereGeometry(0.006, 10, 8), new THREE.MeshBasicMaterial({ color: c })); return e; };
    for (const s of [-1, 1]) { const e = eye(0x0b1220); e.position.set(len * 0.32, 0.016, s * 0.013); head.add(e); }
    this.scene.add(B); this.recolor();
  }
  recolor() {
    const rainbow = document.documentElement.dataset.theme === 'rainbow', n = this.links.length, c = new THREE.Color();
    if (this.tracks) this.tracks.material.color.set(rainbow ? 0x8b5cf6 : 0x0ea5e9);
    this.links.forEach((g, i) => { const f = i / Math.max(1, n - 1); if (rainbow) c.setHSL((0.55 + f * 0.75) % 1, 0.75, 0.6); else c.setRGB(0.92 - 0.25 * f, 0.97 - 0.18 * f, 1); g.userData.m.material.color.copy(c);
      g.userData.ring.material.emissive.set(rainbow ? new THREE.Color().setHSL((0.55 + f * 0.75) % 1, 0.9, 0.55) : (i % 2 ? 0x8b5cf6 : 0x38bdf8)); });
  }
  reset() {
    const n = this.opts.n; this.q = [0, 0, 0]; this.t = 0; this.dist = 0; this.work = 0; this.cycles = 0; this.goalsReached = 0; this.trailK = 0; this.vel = 0; if (this.tracks) { this.tracks.count = 0; this.trackK = 0; } this.prevCw = null; this.travelDir = null; this.sideAngle = null; this.lastCyc = null; this.cycCom = null; this.gTarget = 0; this.gTurn = 0;
    this.speedHist = [];
    // start straight along +x with the head at the origin
    this.place(); const p = this.centers(this.q, this.phis(0)); this.lastHead = p[0].slice(); this.lastCom = this.com(p);
  }
  setGoal(x, z) { this.goalPt = [x, z]; this.goal.position.set(x, 0, z); this.goal.visible = true; this.goalT0 = this.t; }
  // joint angles at time t (gait + steering bias)
  phis(t) { const { n, amp, waves, freq } = this.opts, w = 2 * Math.PI * freq, beta = 2 * Math.PI * waves / (n - 1), out = new Float64Array(n); for (let i = 1; i < n; i++) out[i] = amp * Math.sin(w * t - i * beta) + (this.gamma || 0); return out; }
  // Sidewinding steering. Its heading wobbles within every cycle and it curves on its own, so steering is done once per
  // cycle: measure the travel direction over the last cycle, then pick the body bias γ whose turn per cycle (from a table
  // simulated offline for this exact gait) points the next cycle at the goal.
  turnTable() {
    const o = this.opts, key = [o.amp, o.waves, o.ratio, o.lift].join();
    if (this._tt && this._tt.key === key) return this._tt.rows;
    const rows = [];
    for (let g = -0.15; g <= 0.1501; g += 0.025) {
      const sim = Object.create(Snake3D.prototype); sim.opts = { ...o }; sim.gamma = g;
      const T = 1 / o.freq, dt = T / 100; let q = [0, 0, 0], t = 0; const cs = [];
      for (let k = 0; k <= 100 * 5; k++) { if (k % 100 === 0) cs.push(sim.com(sim.centers(q, sim.phis(t)))); sim.cw = sim.contact(t); const ph = sim.phis(t), ph1 = sim.phis(t + 1e-4), phd = ph.map((v, i) => (ph1[i] - v) / 1e-4), qd = sim.bodyRate(q, ph, phd); q = q.map((v, i) => v + qd[i] * dt); t += dt; }
      let turn = 0; for (let k = 3; k < cs.length; k++) { const d = Math.atan2(cs[k][1] - cs[k - 1][1], cs[k][0] - cs[k - 1][0]) - Math.atan2(cs[k - 1][1] - cs[k - 2][1], cs[k - 1][0] - cs[k - 2][0]); turn += Math.atan2(Math.sin(d), Math.cos(d)); }
      rows.push([g, turn / (cs.length - 3)]);
    }
    this._tt = { key, rows }; return rows;
  }
  steerSide(c, want, dt) {
    const cyc = Math.floor(this.t * this.opts.freq);
    if (cyc !== this.lastCyc) {
      this.lastCyc = cyc; const prev = this.cycCom; this.cycCom = c;
      if (prev && Math.hypot(c[0] - prev[0], c[1] - prev[1]) > 0.005) {
        const dir = Math.atan2(c[1] - prev[1], c[0] - prev[0]); this.travelDir = dir;
        // the last cycle's average direction lags the current one by half a cycle's turn
        let e = want - dir - (this.gTurn || 0) / 2; e = Math.atan2(Math.sin(e), Math.cos(e));
        const rows = this.turnTable();
        const need = 0.7 * e; let best = rows[0];
        for (const r of rows) if (Math.abs(r[1] - need) < Math.abs(best[1] - need)) best = r;
        this.gTarget = best[0]; this.gTurn = best[1];
      }
    }
    this.gamma = (this.gamma || 0) + ((this.gTarget || 0) - (this.gamma || 0)) * Math.min(1, dt * 6);
  }
  // ground contact per link: 1 on the ground, ~0.02 when the vertical wave lifts it. lift = share of the body in the air.
  // The vertical wave has the same wavelength as the horizontal one, a quarter period behind it.
  contact(t) {
    const { n, waves, freq, mode, lift } = this.opts, out = new Float64Array(n).fill(1), hgt = new Float64Array(n);
    if (mode !== 'sidewind') { this.hgt = hgt; return out; }
    const w = 2 * Math.PI * freq, beta = 2 * Math.PI * waves / (n - 1), thr = Math.cos(Math.PI * lift);   // sin > thr on a `lift` share of the cycle
    for (let i = 0; i < n; i++) { const sv = Math.sin(w * t - i * beta - Math.PI / 2); out[i] = 0.02 + 0.98 / (1 + Math.exp(14 * (sv - thr))); hgt[i] = 0.045 * Math.max(0, (sv - thr) / (1 - thr)); }
    this.hgt = hgt; return out;
  }
  // link absolute angles and centres, link 0 = head; q = [x, z, θ] of the head link centre
  angles(q, ph) { const n = ph.length, a = new Float64Array(n); a[0] = q[2]; for (let i = 1; i < n; i++) a[i] = a[i - 1] - ph[i]; return a; }
  centers(q, ph) { const a = this.angles(q, ph), L = this.opts.len, P = [[q[0], q[1]]]; for (let i = 1; i < ph.length; i++) { const p = P[i - 1]; P.push([p[0] - L / 2 * Math.cos(a[i - 1]) - L / 2 * Math.cos(a[i]), p[1] - L / 2 * Math.sin(a[i - 1]) - L / 2 * Math.sin(a[i])]); } return P; }
  com(P) { let x = 0, z = 0; for (const p of P) { x += p[0]; z += p[1]; } return [x / P.length, z / P.length]; }
  // friction forces and torque (about the head centre) given the full velocity of every link: linear in (q̇, φ̇)
  wrench(q, ph, qd, phd) {
    const { len: L, ratio } = this.opts, ct = 1, cn = ratio, h = 1e-6, a = this.angles(q, ph), P = this.centers(q, ph);
    const q2 = q.map((v, k) => v + qd[k] * h), ph2 = ph.map((v, k) => v + phd[k] * h), a2 = this.angles(q2, ph2), P2 = this.centers(q2, ph2);
    let Fx = 0, Fz = 0, T = 0, Pw = 0; const F = [];
    for (let i = 0; i < P.length; i++) {
      const vx = (P2[i][0] - P[i][0]) / h, vz = (P2[i][1] - P[i][1]) / h, om = (a2[i] - a[i]) / h, tx = Math.cos(a[i]), tz = Math.sin(a[i]);
      const cw = this.cw ? this.cw[i] : 1, vt = vx * tx + vz * tz, vn = -vx * tz + vz * tx, fx = -cw * L * (ct * vt * tx - cn * vn * tz), fz = -cw * L * (ct * vt * tz + cn * vn * tx), tq = -cw * cn * om * L * L * L / 12;
      Fx += fx; Fz += fz; T += (P[i][0] - q[0]) * fz - (P[i][1] - q[1]) * fx + tq; Pw -= fx * vx + fz * vz + tq * om; F.push([fx, fz]);
    }
    return { Fx, Fz, T, Pw, F, P };
  }
  // solve A·q̇ = −b where b is the wrench from the shape change alone
  bodyRate(q, ph, phd) {
    const zero = [0, 0, 0], b = this.wrench(q, ph, zero, phd), cols = [0, 1, 2].map(k => { const e = [0, 0, 0]; e[k] = 1; const w = this.wrench(q, ph, e, ph.map(() => 0)); return [w.Fx, w.Fz, w.T]; });
    const A = [[cols[0][0], cols[1][0], cols[2][0]], [cols[0][1], cols[1][1], cols[2][1]], [cols[0][2], cols[1][2], cols[2][2]]], r = [-b.Fx, -b.Fz, -b.T];
    const det = M => M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
    const D = det(A); if (Math.abs(D) < 1e-12) return [0, 0, 0];
    return [0, 1, 2].map(k => det(A.map((row, i) => row.map((v, j) => j === k ? r[i] : v))) / D);   // Cramer's rule
  }
  step(dt) {
    // steering: bend the body toward the goal (γ), from the heading of the body's mean direction
    const P0 = this.centers(this.q, this.phis(this.t));
    if (this.goalPt && this.opts.steer) {
      const c = this.com(P0), axis = Math.atan2(P0[0][1] - P0[P0.length - 1][1], P0[0][0] - P0[P0.length - 1][0]), side = this.opts.mode === 'sidewind', hd = side ? (this.travelDir ?? axis) : axis, want = Math.atan2(this.goalPt[1] - c[1], this.goalPt[0] - c[0]);
      let e = want - hd; while (e > Math.PI) e -= 2 * Math.PI; while (e < -Math.PI) e += 2 * Math.PI;
      if (side) { this.steerSide(c, want, dt); } else {
      const g = Math.max(-0.12, Math.min(0.12, 0.25 * e)); this.gamma = (this.gamma || 0) + (g - (this.gamma || 0)) * Math.min(1, dt * 2);
      }
      if (Math.min(Math.hypot(this.goalPt[0] - P0[0][0], this.goalPt[1] - P0[0][1]), Math.hypot(this.goalPt[0] - c[0], this.goalPt[1] - c[1])) < 0.08) { this.goalsReached++; this.lastGoalTime = this.t - this.goalT0; this.goalPt = null; this.goal.visible = false; }
    } else this.gamma = (this.gamma || 0) * (1 - Math.min(1, dt * 2)) + this.opts.manualTurn * Math.min(1, dt * 2);
    const ph = this.phis(this.t), ph1 = this.phis(this.t + 1e-4), phd = ph.map((v, i) => (ph1[i] - v) / 1e-4); this.cw = this.contact(this.t);
    const qd = this.bodyRate(this.q, ph, phd); const W = this.wrench(this.q, ph, qd, phd);
    this.q = this.q.map((v, k) => v + qd[k] * dt); this.t += dt; this.work += W.Pw * dt; this.lastW = W;
    const P = this.centers(this.q, this.phis(this.t)), c = this.com(P);
    this.dist += Math.hypot(c[0] - this.lastCom[0], c[1] - this.lastCom[1]); this.lastCom = c;
    // leftover net force as a share of the total friction magnitude (not exactly 0: the velocities come from a finite difference)
    let tot = 0; for (const f of W.F) tot += Math.hypot(f[0], f[1]); this.residual = Math.hypot(W.Fx, W.Fz) / Math.max(1e-12, tot);
  }
  place() {
    const ph = this.phis(this.t), a = this.angles(this.q, ph), P = this.centers(this.q, ph);
    this.contact(this.t); const H = this.hgt;
    this.links.forEach((g, i) => { g.position.set(P[i][0], 0.022 + H[i], P[i][1]); g.rotation.y = -a[i]; g.userData.ring.material.emissiveIntensity = H[i] > 0.002 ? 0.25 : 0.9; });
    if (this.opts.arrows && this.lastW) { const F = this.lastW.F, s = 0.9; for (let i = 0; i < F.length; i++) this.arrowPos.set([P[i][0], 0.05, P[i][1], P[i][0] + F[i][0] * s, 0.05, P[i][1] + F[i][1] * s], i * 6); this.arrows.geometry.setDrawRange(0, F.length * 2); this.arrows.geometry.attributes.position.needsUpdate = true; }
    this.arrows.visible = this.opts.arrows;
    return P;
  }
  frame(dt) {
    const sub = 4; for (let k = 0; k < sub; k++) this.step(dt / sub);
    const P = this.place(), h = P[0];
    if (this.opts.mode === 'sidewind' && this.cw) {
      const a = this.angles(this.q, this.phis(this.t)), o = this._tm;
      if (this.prevCw) for (let i = 0; i < P.length; i++) if (this.cw[i] > 0.5 && this.prevCw[i] <= 0.5) {
        o.position.set(P[i][0], 0.002, P[i][1]); o.rotation.set(-Math.PI / 2, 0, a[i]); o.scale.set(this.opts.len * 0.9, 0.03, 1); o.updateMatrix();
        this.tracks.setMatrixAt(this.trackK % this.trackN, o.matrix); this.trackK++; this.tracks.count = Math.min(this.trackN, this.trackK); this.tracks.instanceMatrix.needsUpdate = true;
      }
      this.prevCw = Float64Array.from(this.cw);
    }
    if (this.trailK < this.trailN) { this.trailPos.set([h[0], 0.004, h[1]], this.trailK * 3); this.trailK++; } else { this.trailPos.copyWithin(0, 3); this.trailPos.set([h[0], 0.004, h[1]], (this.trailN - 1) * 3); }
    this.trail.geometry.setDrawRange(0, this.trailK); this.trail.geometry.attributes.position.needsUpdate = true;
    const c = this.com(P), tgt = this.orbit.target, d = V(c[0] - tgt.x, 0, c[1] - tgt.z).multiplyScalar(Math.min(1, dt * 1.5)); tgt.add(d); this.cam.position.add(d);
    this.sun.position.set(c[0] + 1.5, 4, c[1] + 1); this.sun.target.position.set(c[0], 0, c[1]);
    // sidewinding travels at an angle to the body: learn that angle from the last cycle (travel direction − body axis)
    const ax = Math.atan2(P[0][1] - P[P.length - 1][1], P[0][0] - P[P.length - 1][0]); let H0 = null; for (const h of this.speedHist) { if (h[0] >= this.t - 1 / this.opts.freq) break; H0 = h; }
    if (H0 && this.t - H0[0] > 0.5 / this.opts.freq && Math.hypot(c[0] - H0[1], c[1] - H0[2]) > 0.01) { this.travelDir = Math.atan2(c[1] - H0[2], c[0] - H0[1]); let r = this.travelDir - ax; this.sideAngle = Math.atan2(Math.sin(r), Math.cos(r)); }
    this.speedHist.push([this.t, c[0], c[1]]); while (this.speedHist.length && this.speedHist[0][0] < this.t - 1 / this.opts.freq * 2) this.speedHist.shift();
    this.orbit.update(); this.renderer.render(this.scene, this.cam);
  }
  stats() {
    const H = this.speedHist, a = H[0], b = H[H.length - 1], dtS = b && a ? b[0] - a[0] : 0, sp = dtS > 0.2 ? Math.hypot(b[1] - a[1], b[2] - a[2]) / dtS : 0, Lb = this.opts.n * this.opts.len;
    return { speed: sp, perCycle: sp / this.opts.freq / Lb, bodyLen: Lb, dist: this.dist, t: this.t, cot: this.dist > 0.01 ? this.work / this.dist : null, gamma: this.gamma || 0, residual: this.residual || 0, goals: this.goalsReached, lastGoalTime: this.lastGoalTime, goal: !!this.goalPt, dof: this.opts.n - 1, side: this.sideAngle, ground: this.cw ? this.cw.reduce((x, v) => x + (v > 0.5 ? 1 : 0), 0) / this.cw.length : 1 };
  }
  // Run one gait headlessly (same physics, no steering, no rendering). Speed is the centre-of-mass chord from the end of
  // the first wave cycle (start-up transient skipped) to the end, in body lengths per cycle; efficiency is metres per joule.
  evalGait(amp, waves, cycles = 4, dt = 1 / 120) {
    const sim = Object.create(Snake3D.prototype); sim.opts = { ...this.opts, amp, waves }; sim.gamma = 0;
    const T = 1 / sim.opts.freq, Lb = sim.opts.n * sim.opts.len; let q = [0, 0, 0], t = 0, work = 0, c1 = null;
    while (t < T * (cycles + 1)) {
      sim.cw = sim.contact(t); const ph = sim.phis(t), ph1 = sim.phis(t + 1e-4), phd = ph.map((v, i) => (ph1[i] - v) / 1e-4), qd = sim.bodyRate(q, ph, phd);
      if (t >= T) { if (!c1) c1 = sim.com(sim.centers(q, ph)); work += sim.wrench(q, ph, qd, phd).Pw * dt; }
      q = q.map((v, k) => v + qd[k] * dt); t += dt;
    }
    const c2 = sim.com(sim.centers(q, sim.phis(t))), d = Math.hypot(c2[0] - c1[0], c2[1] - c1[1]);
    const P2 = sim.centers(q, sim.phis(t)), ax = Math.atan2(P2[0][1] - P2[P2.length - 1][1], P2[0][0] - P2[P2.length - 1][0]); let rel = Math.atan2(c2[1] - c1[1], c2[0] - c1[0]) - ax; rel = Math.atan2(Math.sin(rel), Math.cos(rel));
    return { bl: d / cycles / Lb, eff: work > 1e-9 ? d / work : 0, rel };
  }
  // amplitude × waves grid, filled a few cells per animation frame; onCell(i, j, r) after each, onDone() at the end
  sweep(AMP, WAV, onCell, onDone) {
    const job = this.sweepJob = { cancel: false }; let k = 0; const total = AMP.length * WAV.length;
    const run = () => { if (job.cancel) return; const t0 = performance.now(); while (k < total && performance.now() - t0 < 30) { const i = k % AMP.length, j = (k / AMP.length) | 0; onCell(i, j, this.evalGait(AMP[i], WAV[j])); k++; } if (k < total) requestAnimationFrame(run); else onDone(); };
    requestAnimationFrame(run);
  }
  resize() { const w = this.host.clientWidth, h = this.host.clientHeight; if (!w || !h) return; this.renderer.setSize(w, h); this.cam.aspect = w / h; this.cam.updateProjectionMatrix(); }
}
