// A quadrotor with rigid-body physics (three.js, lazy-loaded). State: position, velocity, attitude quaternion,
// body angular rate. Four motors in a "+" layout with first-order lag and a thrust ceiling; linear drag against
// the wind. Control is cascaded: a PID on position gives the wanted acceleration, which fixes the thrust
// direction (tilt, capped at 35°) and size; a PD on the attitude error quaternion gives body torques; a mixer
// turns thrust + torques into four motor forces, clamped to what the motors can do.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

const V = (x = 0, y = 0, z = 0) => new THREE.Vector3(x, y, z);
const M = 0.5, G = 9.81, L = 0.12, KM = 0.02, FMAX = 3.2, TAU_M = 0.03, DRAG = 0.3, I = V(3e-3, 5e-3, 3e-3), MAXTILT = 35 * Math.PI / 180, DT = 1 / 400;
const MOTORS = [V(L, 0, 0), V(-L, 0, 0), V(0, 0, L), V(0, 0, -L)]; // 0,1 spin one way, 2,3 the other
export const FORMS = ['ring', 'helix', 'sphere', 'wave', 'wall'];
const RINGS = [[1.6, 1.0, 0], [1.1, 1.6, 1.3], [-0.4, 1.2, 1.7], [-1.7, 0.8, 0.6], [-1.3, 1.5, -1.2], [0.4, 1.0, -1.6]];

function catmull(P, u) { // closed Catmull-Rom through P, u in [0, P.length)
  const n = P.length; u = ((u % n) + n) % n; const i = Math.floor(u), t = u - i, p0 = P[(i - 1 + n) % n], p1 = P[i % n], p2 = P[(i + 1) % n], p3 = P[(i + 2) % n], t2 = t * t, t3 = t2 * t;
  return [0, 1, 2].map(k => 0.5 * (2 * p1[k] + (-p0[k] + p2[k]) * t + (2 * p0[k] - 5 * p1[k] + 4 * p2[k] - p3[k]) * t2 + (-p0[k] + 3 * p1[k] - 3 * p2[k] + p3[k]) * t3));
}

export class Drone3D {
  constructor(host) {
    this.host = host; this.opts = { cycle: true, assign: 'smart', bw: 4.5, task: 'eight', speed: 0.7, wind: false, integral: true, ff: true, trail: true, vectors: true };
    const R = this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    R.setPixelRatio(Math.min(2, devicePixelRatio)); R.shadowMap.enabled = true; R.shadowMap.type = THREE.PCFSoftShadowMap; R.toneMapping = THREE.ACESFilmicToneMapping;
    host.appendChild(R.domElement);
    const S = this.scene = new THREE.Scene();
    const pm = new THREE.PMREMGenerator(R); S.environment = pm.fromScene(new RoomEnvironment(), 0.04).texture; S.environmentIntensity = 0.55;
    this.cam = new THREE.PerspectiveCamera(42, 1, 0.01, 80); this.cam.position.set(2.1, 1.75, 2.5);
    this.orbit = new OrbitControls(this.cam, R.domElement); this.orbit.target.set(0, 1.1, 0); this.orbit.enableDamping = true;
    S.add(new THREE.HemisphereLight(0xf0f9ff, 0xc7d6e8, 1.6));
    const sun = this.sun = new THREE.DirectionalLight(0xffffff, 2.2); sun.position.set(2, 6, 1.5); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -3.5, right: 3.5, top: 3.5, bottom: -3.5, near: 0.5, far: 14 }); S.add(sun);
    const rim = new THREE.DirectionalLight(0x7dd3fc, 1); rim.position.set(-3, 2, -2); S.add(rim);
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(40, 40), new THREE.ShadowMaterial({ opacity: 0.14 })); floor.rotation.x = -Math.PI / 2; floor.receiveShadow = true; S.add(floor);
    const grid = new THREE.GridHelper(40, 160, 0x7dd3fc, 0xd6e6f5); grid.material.transparent = true; grid.material.opacity = 0.45; S.add(grid);
    // drone model
    const white = new THREE.MeshPhysicalMaterial({ color: 0xffffff, roughness: 0.25, clearcoat: 1, clearcoatRoughness: 0.12 });
    const led = c => new THREE.MeshStandardMaterial({ color: c, emissive: c, emissiveIntensity: 1.8, toneMapped: false });
    const D = this.drone = new THREE.Group(); D.scale.setScalar(1.5); S.add(D); // drawn 1.5× so it reads at this distance; physics uses the real size
    const body = new THREE.Mesh(new THREE.SphereGeometry(0.06, 32, 20), white); body.scale.set(1.25, 0.55, 1.25); body.castShadow = true; D.add(body);
    const eye = new THREE.Mesh(new THREE.BoxGeometry(0.01, 0.012, 0.05), led(0x0ea5e9)); eye.position.set(0.075, 0.004, 0); D.add(eye);
    this.props = []; this.plumes = [];
    MOTORS.forEach((m, i) => {
      const arm = new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.008, L, 12), white); arm.position.copy(m).multiplyScalar(0.5); arm.quaternion.setFromUnitVectors(V(0, 1, 0), m.clone().normalize()); arm.castShadow = true; D.add(arm);
      const pod = new THREE.Mesh(new THREE.CylinderGeometry(0.017, 0.014, 0.03, 20), white); pod.position.copy(m); pod.castShadow = true; D.add(pod);
      const ring = new THREE.Mesh(new THREE.TorusGeometry(0.019, 0.004, 8, 28), led(i < 2 ? 0x38bdf8 : 0xec4899)); ring.rotation.x = Math.PI / 2; ring.position.copy(m).add(V(0, -0.012, 0)); D.add(ring);
      const prop = new THREE.Group(); prop.position.copy(m).add(V(0, 0.02, 0)); D.add(prop);
      const disc = new THREE.Mesh(new THREE.CircleGeometry(0.058, 40), new THREE.MeshBasicMaterial({ color: 0x7dd3fc, transparent: true, opacity: 0.16, depthWrite: false, side: THREE.DoubleSide })); disc.rotation.x = -Math.PI / 2; prop.add(disc);
      for (const a of [0, Math.PI]) { const bl = new THREE.Mesh(new THREE.BoxGeometry(0.055, 0.002, 0.01), new THREE.MeshStandardMaterial({ color: 0x334155, transparent: true, opacity: 0.55 })); bl.position.set(Math.cos(a) * 0.028, 0, Math.sin(a) * 0.028); bl.rotation.y = -a; prop.add(bl); }
      this.props.push(prop);
      const plume = new THREE.Mesh(new THREE.ConeGeometry(0.03, 1, 20, 1, true), new THREE.MeshBasicMaterial({ color: i < 2 ? 0x38bdf8 : 0xec4899, transparent: true, opacity: 0.28, depthWrite: false, side: THREE.DoubleSide }));
      plume.rotation.x = Math.PI; D.add(plume); plume.userData.m = m; this.plumes.push(plume);
    });
    // commanded thrust direction (desired body up) as a thin arrow
    this.cmdArrow = new THREE.ArrowHelper(V(0, 1, 0), V(), 0.3, 0xdb2777, 0.05, 0.025); S.add(this.cmdArrow);
    // target, trail, rings, wind streaks
    this.target = new THREE.Mesh(new THREE.OctahedronGeometry(0.04), led(0xec4899)); S.add(this.target);
    this.tc = new TransformControls(this.cam, R.domElement); this.tc.setSize(0.7); this.tc.attach(this.target);
    this.tc.addEventListener('dragging-changed', e => { this.orbit.enabled = !e.value; }); S.add(this.tc.getHelper ? this.tc.getHelper() : this.tc);
    this.trailN = 600; this.trailPos = new Float32Array(this.trailN * 3); this.trailCol = new Float32Array(this.trailN * 3); this.trailK = 0;
    const tg = new THREE.BufferGeometry(); tg.setAttribute('position', new THREE.BufferAttribute(this.trailPos, 3)); tg.setAttribute('color', new THREE.BufferAttribute(this.trailCol, 3)); tg.setDrawRange(0, 0);
    this.trail = new THREE.Line(tg, new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.9 })); this.trail.frustumCulled = false; S.add(this.trail);
    this.refLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineDashedMaterial({ color: 0x94a3b8, dashSize: 0.05, gapSize: 0.04, transparent: true, opacity: 0.7 })); S.add(this.refLine);
    this.ringGroup = new THREE.Group(); S.add(this.ringGroup);
    const NW = 260; this.windP = new Float32Array(NW * 6); this.windSeed = Array.from({ length: NW }, () => [Math.random() * 8 - 4, Math.random() * 2.6 + 0.1, Math.random() * 8 - 4]);
    const wg = new THREE.BufferGeometry(); wg.setAttribute('position', new THREE.BufferAttribute(this.windP, 3));
    this.windLines = new THREE.LineSegments(wg, new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.3 })); this.windLines.frustumCulled = false; S.add(this.windLines);
    this.reset();
    this.ro = new ResizeObserver(() => this.resize()); this.ro.observe(host); this.resize();
  }
  rng() { this.seed = (this.seed * 16807) % 2147483647; return this.seed / 2147483647; }
  randn() { return Math.sqrt(-2 * Math.log(this.rng() + 1e-12)) * Math.cos(6.2832 * this.rng()); }
  reset(seed = 7) {
    this.seed = seed; this.t = 0; this.tt = 0; this.u = 0;
    if (this.opts.task === 'hover') this.target.position.set(0, 1.2, 0);
    const r = this.ref(0); this.p = r.p.clone(); this.v = r.v.clone(); this.q = new THREE.Quaternion(); this.w = V(); this.f = [1, 1, 1, 1].map(() => M * G / 4);
    this.ei = V(); this.wind = V(); this.errs = []; this.sat = []; this.laps = 0; this.hits = 0; this.misses = 0; this.ringFlash = RINGS.map(() => null); this.lastIdx = 0; this.maxErr = 0;
    this.trailK = 0; this.trail.geometry.setDrawRange(0, 0); this.Fd = V(0, M * G, 0);
    this.buildScene();
  }
  setTask(t) { this.opts.task = t; this.reset(); if (t === 'swarm') { this.initSwarm(); this.setFormation('ring'); this.cam.position.set(2.6, 2.3, 3.1); this.orbit.target.set(0, 1.25, 0); } else this.cam.position.copy(this.orbit.target).add(V(2.1, 0.6, 2.5)); }
  buildScene() {
    const t = this.opts.task, h = this.tc.getHelper ? this.tc.getHelper() : this.tc; h.visible = t === 'hover'; if (this.swarmGroup) this.swarmGroup.visible = t === 'swarm'; this.tc.enabled = t === 'hover'; this.target.visible = true;
    this.ringGroup.clear();
    const pts = [];
    if (t === 'race') {
      RINGS.forEach((c, i) => {
        const a = catmull(RINGS, i - 0.01), b = catmull(RINGS, i + 0.01), dir = V(b[0] - a[0], b[1] - a[1], b[2] - a[2]).normalize();
        const ring = new THREE.Mesh(new THREE.TorusGeometry(0.22, 0.014, 12, 56), new THREE.MeshStandardMaterial({ color: 0x38bdf8, emissive: 0x38bdf8, emissiveIntensity: 1.5, toneMapped: false }));
        ring.position.set(...c); ring.quaternion.setFromUnitVectors(V(0, 0, 1), dir); this.ringGroup.add(ring);
        const post = new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.008, c[1] - 0.22, 8), new THREE.MeshStandardMaterial({ color: 0xcbd5e1 })); post.position.set(c[0], (c[1] - 0.22) / 2, c[2]); this.ringGroup.add(post);
      });
      for (let k = 0; k <= 240; k++) pts.push(...catmull(RINGS, k / 240 * RINGS.length));
    } else if (t === 'eight') for (let k = 0; k <= 240; k++) { const r = this.ref(k / 240 * 2 * Math.PI / this.omega()); pts.push(r.p.x, r.p.y, r.p.z); }
    this.refLine.visible = pts.length > 0;
    if (pts.length) { this.refLine.geometry.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3)); this.refLine.computeLineDistances(); this.refLine.geometry.computeBoundingSphere(); }
  }
  omega() { return this.opts.speed * 0.75; }
  // reference position, velocity, acceleration at time t
  ref(t) {
    const task = this.opts.task;
    if (task === 'hover' || task === 'swarm') { const p = task === 'swarm' ? V(0, 1.2, 0) : this.target.position.clone(); return { p, v: V(), a: V() }; }
    if (task === 'eight') {
      const w = this.omega(), s = Math.sin(w * t), c = Math.cos(w * t), s2 = Math.sin(2 * w * t), c2 = Math.cos(2 * w * t);
      return { p: V(1.6 * s, 1.2 + 0.25 * s2, 0.8 * s2), v: V(1.6 * w * c, 0.5 * w * c2, 1.6 * w * c2), a: V(-1.6 * w * w * s, -w * w * s2, -3.2 * w * w * s2) };
    }
    // race: constant parameter rate along the closed spline; derivatives by central differences
    const rate = this.opts.speed * 0.55, u = t * rate, h = 0.01, P = x => V(...catmull(RINGS, ((x % RINGS.length) + RINGS.length) % RINGS.length));
    const p0 = P(u), pm = P(u - h * rate), pp = P(u + h * rate);
    return { p: p0, v: pp.clone().sub(pm).multiplyScalar(1 / (2 * h)), a: pp.clone().add(pm).sub(p0.clone().multiplyScalar(2)).multiplyScalar(1 / (h * h)), u };
  }
  step(r = this.ref(this.t), main = true) {
    const dt = DT;
    // wind: a mean breeze plus Ornstein–Uhlenbeck gusts
    if (main && this.opts.wind) { const tau = 1.2, sig = 1.6; for (const k of ['x', 'y', 'z']) this.wind[k] += (-(this.wind[k] - (k === 'x' ? 1.5 : 0)) / tau) * dt + sig * (k === 'y' ? 0.3 : 1) * Math.sqrt(2 * dt / tau) * this.randn(); }
    else if (!this.opts.wind) this.wind.set(0, 0, 0);
    // outer loop: PID on position (+ reference acceleration as feed-forward)
    const e = r.p.clone().sub(this.p), ev = r.v.clone().sub(this.v), wn = this.opts.bw, kp = this.gk?.[0] ?? wn * wn, kd = this.gk?.[1] ?? 1.7 * wn, ki = this.gk?.[2] ?? wn * wn / 2; // position loop: natural frequency wn, damping ≈ 0.85
    if (this.opts.integral) { this.ei.addScaledVector(e, dt); this.ei.clampLength(0, 1.2); } else this.ei.set(0, 0, 0);
    const ad = e.multiplyScalar(kp).addScaledVector(ev, kd).addScaledVector(this.ei, ki).add(V(0, G, 0)); if (this.opts.ff) ad.add(r.a);
    const Fd = ad.multiplyScalar(M); Fd.y = Math.max(Fd.y, 0.3 * M * G);
    const hz = Math.hypot(Fd.x, Fd.z), hmax = Fd.y * Math.tan(MAXTILT); if (hz > hmax) { Fd.x *= hmax / hz; Fd.z *= hmax / hz; }
    this.Fd.copy(Fd);
    const yd = Fd.clone().normalize(), xc = V(1, 0, 0), xd = xc.sub(yd.clone().multiplyScalar(yd.x)).normalize(), zd = V().crossVectors(xd, yd);
    const qd = new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().makeBasis(xd, yd, zd));
    const up = V(0, 1, 0).applyQuaternion(this.q), T = Math.max(0, Fd.dot(up));
    // inner loop: PD on the attitude error (body frame), gyroscopic term cancelled
    const qe = this.q.clone().invert().multiply(qd); if (qe.w < 0) { qe.x = -qe.x; qe.y = -qe.y; qe.z = -qe.z; qe.w = -qe.w; }
    const er = V(qe.x, qe.y, qe.z).multiplyScalar(2), w = this.w, Iw = V(I.x * w.x, I.y * w.y, I.z * w.z), gyro = V().crossVectors(w, Iw);
    const kR = V(150, 30, 150), kW = V(22, 9, 22);
    const tau = V(I.x * (kR.x * er.x - kW.x * w.x), I.y * (kR.y * er.y - kW.y * w.y), I.z * (kR.z * er.z - kW.z * w.z)).add(gyro);
    // mixer: total thrust + torques → four motor forces, clamped
    const a = (T - tau.y / KM) / 2, b = (T + tau.y / KM) / 2;
    const cmd = [(a + tau.z / L) / 2, (a - tau.z / L) / 2, (b - tau.x / L) / 2, (b + tau.x / L) / 2];
    let sat = 0; for (let i = 0; i < 4; i++) { const c = Math.max(0, Math.min(FMAX, cmd[i])); if (c !== cmd[i]) sat = 1; this.f[i] += (c - this.f[i]) * dt / TAU_M; }
    this.satNow = sat;
    // rigid-body dynamics from the actual motor forces
    const f = this.f, Ft = f[0] + f[1] + f[2] + f[3];
    const tq = V(-L * (f[2] - f[3]), KM * (f[2] + f[3] - f[0] - f[1]), L * (f[0] - f[1]));
    const acc = V(0, Ft, 0).applyQuaternion(this.q).addScaledVector(this.wind.clone().sub(this.v), DRAG).multiplyScalar(1 / M).add(V(0, -G, 0));
    this.v.addScaledVector(acc, dt); this.p.addScaledVector(this.v, dt);
    if (this.p.y < 0.04) { this.p.y = 0.04; this.v.y = Math.max(0, this.v.y); this.v.x *= 0.9; this.v.z *= 0.9; }
    const Iw2 = V(I.x * w.x, I.y * w.y, I.z * w.z), wd = tq.sub(V().crossVectors(w, Iw2)); w.x += wd.x / I.x * dt; w.y += wd.y / I.y * dt; w.z += wd.z / I.z * dt;
    const dq = new THREE.Quaternion(w.x, w.y, w.z, 0), qq = this.q.clone().multiply(dq);
    this.q.set(this.q.x + 0.5 * qq.x * dt, this.q.y + 0.5 * qq.y * dt, this.q.z + 0.5 * qq.z * dt, this.q.w + 0.5 * qq.w * dt).normalize();
    if (!main) return r;
    this.t += dt;
    // ring gates: score each ring as the reference passes through it
    if (this.opts.task === 'race') {
      const idx = Math.floor(r.u) % RINGS.length;
      if (idx !== this.lastIdx) { const k = idx, c = V(...RINGS[k]), d = this.p.distanceTo(c); if (d < 0.22) { this.hits++; this.ringFlash[k] = this.tt; } else { this.misses++; this.ringFlash[k] = -this.tt; } if (k === 0) this.laps++; this.lastIdx = idx; }
    }
    return r;
  }
  // fly one swarm body with the same controller and physics, by pointing the single-drone state at it
  flyBody(b, r) {
    const keep = [this.p, this.v, this.q, this.w, this.f, this.ei, this.Fd];
    [this.p, this.v, this.q, this.w, this.f, this.ei, this.Fd] = [b.p, b.v, b.q, b.w, b.f, b.ei, b.Fd];
    this.step(r, false); b.sat = this.satNow;
    [this.p, this.v, this.q, this.w, this.f, this.ei, this.Fd] = keep;
  }
  // formation slots for n drones, centred at (0, 1.3, 0); 'wave' moves with time
  slots(name, n, t = 0) {
    const out = [];
    for (let i = 0; i < n; i++) {
      const f = i / n, a = f * 2 * Math.PI;
      if (name === 'ring') out.push(V(1.3 * Math.cos(a), 1.3, 1.3 * Math.sin(a)));
      else if (name === 'helix') out.push(V(0.9 * Math.cos(a * 2), 0.55 + 1.5 * f, 0.9 * Math.sin(a * 2)));
      else if (name === 'sphere') { const y = 1 - 2 * (i + 0.5) / n, r = Math.sqrt(1 - y * y), th = i * 2.39996; out.push(V(1.05 * r * Math.cos(th), 1.4 + 1.05 * y, 1.05 * r * Math.sin(th))); }
      else if (name === 'wall') { const c = i % 4, rr = (i / 4) | 0; out.push(V(-1.05 + c * 0.7, 0.7 + rr * 0.6, 0)); }
      else { const c = i % 4, rr = (i / 4) | 0, x = -1.05 + c * 0.7, z = -0.7 + rr * 0.7; out.push(V(x, 1.2 + 0.3 * Math.sin(1.6 * t + x * 1.8 + z * 1.2), z)); }
    }
    return out;
  }
  // assignment: greedy nearest pairs, then swap any two drones whose swap shortens the total; returns slot per drone
  assign(from, to) {
    const n = from.length, d = (i, j) => from[i].distanceTo(to[j]), pairs = [];
    for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) pairs.push([d(i, j), i, j]);
    pairs.sort((a, b) => a[0] - b[0]); const A = new Array(n).fill(-1), used = new Set();
    for (const [, i, j] of pairs) if (A[i] < 0 && !used.has(j)) { A[i] = j; used.add(j); }
    for (let pass = 0, better = true; better && pass < 50; pass++) { better = false;
      for (let i = 0; i < n; i++) for (let k = i + 1; k < n; k++) if (d(i, A[k]) + d(k, A[i]) < d(i, A[i]) + d(k, A[k]) - 1e-9) { [A[i], A[k]] = [A[k], A[i]]; better = true; } }
    return A;
  }
  setFormation(name, assignMode = this.opts.assign ?? 'smart') {
    const S = this.swarm; this.formation = name;
    const to = this.slots(name, S.length, this.tt), from = S.map(b => b.g.clone());
    const A = assignMode === 'smart' ? this.assign(from, to) : S.map((_, i) => i);
    S.forEach((b, i) => { b.slot = A[i]; }); this.transitions++;
    this.planLen = S.reduce((a, b, i) => a + from[i].distanceTo(to[b.slot]), 0);
    this.naiveLen = S.reduce((a, b, i) => a + from[i].distanceTo(to[i]), 0);
  }
  initSwarm(n = 12) {
    if (!this.swarmGroup) { this.swarmGroup = new THREE.Group(); this.scene.add(this.swarmGroup); }
    this.swarmGroup.clear(); const start = this.slots('wall', n);
    this.swarm = start.map((p0, i) => {
      const m = this.drone.clone(true); m.scale.setScalar(1.6); m.traverse(o => { if (o.isMesh && o.material && o.material.emissive && o.geometry.type === 'TorusGeometry') o.material = o.material.clone(); });
      m.visible = true; this.swarmGroup.add(m);
      const tr = new THREE.Line(new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array(90 * 3), 3)), new THREE.LineBasicMaterial({ transparent: true, opacity: 0.7 })); tr.frustumCulled = false; this.swarmGroup.add(tr);
      return { p: p0.clone(), v: V(), q: new THREE.Quaternion(), w: V(), f: [1, 1, 1, 1].map(() => M * G / 4), ei: V(), Fd: V(0, M * G, 0), g: p0.clone(), gv: V(), slot: i, m, tr, trail: [] };
    });
    this.transitions = 0; this.minSep = Infinity; this.minSepNow = Infinity; this.formIdx = 0; this.formT = 0; this.formation = 'wall';
    this.swarm.forEach((b, i) => { b.slot = i; }); this.planLen = this.naiveLen = 0; this.colorSwarm();
  }
  colorSwarm() {
    const rainbow = document.documentElement.dataset.theme === 'rainbow', n = this.swarm.length;
    this.swarm.forEach((b, i) => {
      const c = rainbow ? new THREE.Color().setHSL(i / n, 0.85, 0.58) : new THREE.Color().setHSL(0.53 + 0.36 * i / n, 0.85, 0.56);
      b.m.traverse(o => { if (o.isMesh && o.geometry.type === 'TorusGeometry') { o.material.color.copy(c); o.material.emissive.copy(c); } }); b.tr.material.color.copy(c); b.col = c;
    });
  }
  // guide points: a critically damped spring toward each slot (speed-capped), pushed apart within 0.55 m
  stepSwarm(dt) {
    const S = this.swarm, to = this.slots(this.formation, S.length, this.t), wn = 2.2, vmax = 1.1, R0 = 0.55;
    for (const b of S) {
      const tgt = to[b.slot], acc = tgt.clone().sub(b.g).multiplyScalar(wn * wn).addScaledVector(b.gv, -2 * wn);
      for (const o of S) if (o !== b) { const d = b.g.clone().sub(o.g), L = d.length(); if (L < R0 && L > 1e-6) acc.addScaledVector(d, 9 * (R0 - L) / L / Math.max(L, 0.15)); }
      b.ga = acc; }
    for (const b of S) { b.gv.addScaledVector(b.ga, dt); if (b.gv.length() > vmax) b.gv.setLength(vmax); b.g.addScaledVector(b.gv, dt); }
    for (const b of S) this.flyBody(b, { p: b.g.clone(), v: b.gv.clone(), a: b.ga.clone().clampLength(0, 6) });
    let ms = Infinity; for (let i = 0; i < S.length; i++) for (let j = i + 1; j < S.length; j++) ms = Math.min(ms, S[i].p.distanceTo(S[j].p));
    this.minSepNow = ms; if (this.tt > 2) this.minSep = Math.min(this.minSep, ms);
  }
  update(dt) {
    if (this.opts.task === 'swarm') {
      if (!this.swarm) this.initSwarm();
      const n = Math.max(1, Math.round(dt / DT));
      for (let k = 0; k < n; k++) { this.step(this.ref(this.t), true); this.stepSwarm(DT); }
      this.tt += dt; this.formT += dt;
      if (this.opts.cycle && this.formT > 7) { this.formT = 0; this.formIdx = (this.formIdx + 1) % FORMS.length; this.setFormation(FORMS[this.formIdx]); }
      const to = this.slots(this.formation, this.swarm.length, this.t), e = this.swarm.map(b => b.p.distanceTo(to[b.slot]));
      this.err = e.reduce((a, x) => a + x, 0) / e.length; this.errs.push(this.err); if (this.errs.length > 600) this.errs.shift();
      return;
    }
    const n = Math.max(1, Math.round(dt / DT)); let r;
    for (let k = 0; k < n; k++) { r = this.step(); this.sat.push(this.satNow); }
    this.tt += dt; this.ref0 = r;
    const err = this.p.distanceTo(r.p); this.errs.push(err); if (this.errs.length > 600) this.errs.shift(); if (this.sat.length > 4000) this.sat.splice(0, this.sat.length - 4000);
    if (this.tt > 3) this.maxErr = Math.max(this.maxErr, err);
    this.err = err;
  }
  sync(dt) {
    const rainbow = document.documentElement.dataset.theme === 'rainbow';
    const sw = this.opts.task === 'swarm'; this.drone.visible = !sw; if (this.swarmGroup) this.swarmGroup.visible = sw;
    if (sw && this.swarm) {
      for (const b of this.swarm) {
        b.m.position.copy(b.p); b.m.quaternion.copy(b.q);
        b.trail.push(b.p.x, b.p.y, b.p.z); if (b.trail.length > 270) b.trail.splice(0, 3);
        const A = b.tr.geometry.attributes.position; A.array.set(b.trail); A.needsUpdate = true; b.tr.geometry.setDrawRange(0, b.trail.length / 3); b.tr.visible = this.opts.trail;
      }
      this.trail.visible = false; this.cmdArrow.visible = false; this.target.visible = false; this.refLine.visible = false;
      const c = V(0, 1.3, 0), d = c.sub(this.orbit.target).multiplyScalar(Math.min(1, dt * 1.5)); this.orbit.target.add(d); this.cam.position.add(d);
      this.windLines.visible = this.opts.wind; if (this.opts.wind) this.moveWind(dt, V(0, 1.3, 0));
      return;
    }
    this.target.visible = true;
    this.drone.position.copy(this.p); this.drone.quaternion.copy(this.q);
    this.props.forEach((pr, i) => { pr.rotation.y += (i < 2 ? 1 : -1) * (20 + this.f[i] * 18) * dt; });
    this.plumes.forEach((pl, i) => { const s = Math.max(0.02, this.f[i] / FMAX) * 0.17; pl.scale.set(1, s, 1); pl.position.copy(pl.userData.m).add(V(0, -0.015 - s / 2, 0)); pl.material.opacity = 0.12 + 0.3 * this.f[i] / FMAX; });
    this.cmdArrow.visible = this.opts.vectors; this.cmdArrow.position.copy(this.p); this.cmdArrow.setDirection(this.Fd.clone().normalize()); this.cmdArrow.setLength(0.12 + 0.25 * this.Fd.length() / (M * G), 0.05, 0.025);
    if (this.opts.task !== 'hover') this.target.position.copy(this.ref0.p);
    this.target.rotation.y += dt * 2;
    // trail coloured by speed (ice → violet → pink, or a hue sweep in rainbow)
    if (this.opts.trail) {
      const k = this.trailK % this.trailN, sp = Math.min(1, this.v.length() / 2.5), c = new THREE.Color();
      if (rainbow) c.setHSL((0.5 + sp * 0.45) % 1, 0.85, 0.55); else c.setHSL(0.55 + sp * 0.33, 0.85, 0.55 - sp * 0.05);
      if (this.trailK < this.trailN) { this.trailPos.set([this.p.x, this.p.y, this.p.z], k * 3); this.trailCol.set([c.r, c.g, c.b], k * 3); }
      else { this.trailPos.copyWithin(0, 3); this.trailCol.copyWithin(0, 3); this.trailPos.set([this.p.x, this.p.y, this.p.z], (this.trailN - 1) * 3); this.trailCol.set([c.r, c.g, c.b], (this.trailN - 1) * 3); }
      this.trailK++; this.trail.geometry.setDrawRange(0, Math.min(this.trailK, this.trailN)); this.trail.geometry.attributes.position.needsUpdate = this.trail.geometry.attributes.color.needsUpdate = true;
    }
    this.trail.visible = this.opts.trail;
    // rings: flash green-ice on a hit, pink on a miss, fading back
    this.ringGroup.children.filter(o => o.geometry.type === 'TorusGeometry').forEach((ring, k) => {
      const f = this.ringFlash[k], age = f == null ? 99 : this.tt - Math.abs(f), hot = age >= 0 && age < 0.8;
      const base = rainbow ? new THREE.Color().setHSL((k / RINGS.length + this.tt * 0.05) % 1, 0.85, 0.6) : new THREE.Color(0x38bdf8);
      const col = hot ? (f >= 0 ? new THREE.Color(0x34d399) : new THREE.Color(0xec4899)) : base; ring.material.color.copy(col); ring.material.emissive.copy(col);
      const s = hot ? 1 + 0.25 * (1 - age / 0.8) : 1; ring.scale.set(s, s, s);
    });
    this.windLines.visible = this.opts.wind; if (this.opts.wind) this.moveWind(dt, this.p);
    const d = this.p.clone().sub(this.orbit.target).multiplyScalar(Math.min(1, dt * 1.5)); this.orbit.target.add(d); this.cam.position.add(d);
    this.sun.position.set(this.p.x + 2, 6, this.p.z + 1.5); this.sun.target.position.set(this.p.x, 0, this.p.z); this.sun.target.updateMatrixWorld();
  }
  moveWind(dt, c0) {
    const rainbow = document.documentElement.dataset.theme === 'rainbow';
      const wv = this.wind, n = this.windSeed.length, len = 0.06;
      for (let i = 0; i < n; i++) {
        const s = this.windSeed[i]; s[0] += wv.x * dt; s[1] += wv.y * dt; s[2] += wv.z * dt;
        for (const [j, c] of [[0, c0.x], [2, c0.z]]) { if (s[j] - c > 4) s[j] -= 8; if (s[j] - c < -4) s[j] += 8; } if (s[1] > 2.8) s[1] -= 2.7; if (s[1] < 0.1) s[1] += 2.7;
        this.windP.set([s[0], s[1], s[2], s[0] - wv.x * len, s[1] - wv.y * len, s[2] - wv.z * len], i * 6);
      }
      this.windLines.geometry.attributes.position.needsUpdate = true; this.windLines.material.color.set(rainbow ? 0xa78bfa : 0x38bdf8);
      }
  resize() { const w = this.host.clientWidth, h = this.host.clientHeight; if (!w || !h) return; this.renderer.setSize(w, h); this.cam.aspect = w / h; this.cam.updateProjectionMatrix(); }
  frame(dt) { this.update(dt); this.sync(dt); this.orbit.update(); this.renderer.render(this.scene, this.cam); }
  stats() {
    const E = this.errs.slice(-600), rms = E.length ? Math.sqrt(E.reduce((a, x) => a + x * x, 0) / E.length) : 0, up = V(0, 1, 0).applyQuaternion(this.q);
    return { err: this.err || 0, rms, maxErr: this.maxErr, tilt: Math.acos(Math.max(-1, Math.min(1, up.y))), tw: this.f.reduce((a, b) => a + b, 0) / (M * G), f: this.f.slice(), fmax: FMAX,
      swarm: this.opts.task === 'swarm' && this.swarm ? { n: this.swarm.length, formation: this.formation, minSep: this.minSep, minSepNow: this.minSepNow, planLen: this.planLen, naiveLen: this.naiveLen, transitions: this.transitions } : null,
      sat: this.sat.length ? this.sat.reduce((a, b) => a + b, 0) / this.sat.length : 0, wind: this.wind.length(), speed: this.v.length(), hits: this.hits, misses: this.misses, laps: this.laps, task: this.opts.task };
  }
}
