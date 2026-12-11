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

// ── small dense linear algebra for the LQR ──
const mm = (A, B) => A.map(r => B[0].map((_, j) => r.reduce((s, v, k) => s + v * B[k][j], 0)));
const tr = A => A[0].map((_, j) => A.map(r => r[j]));
const madd = (A, B, s = 1) => A.map((r, i) => r.map((v, j) => v + s * B[i][j]));
const eye = n => Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => +(i === j)));
function minv(M) { const n = M.length, A = M.map((r, i) => [...r, ...eye(n)[i]]);
  for (let c = 0; c < n; c++) { let p = c; for (let r = c + 1; r < n; r++) if (Math.abs(A[r][c]) > Math.abs(A[p][c])) p = r; [A[c], A[p]] = [A[p], A[c]];
    const d = A[c][c]; for (let k = 0; k < 2 * n; k++) A[c][k] /= d; for (let r = 0; r < n; r++) if (r !== c) { const f = A[r][c]; for (let k = 0; k < 2 * n; k++) A[r][k] -= f * A[c][k]; } }
  return A.map(r => r.slice(n)); }
// LQR on the hover linearisation. State (15): position error, velocity error, small-angle attitude (rotation
// vector), body rates, integral of position error. Inputs (4): thrust change, roll/yaw/pitch torques.
// Weights by Bryson's rule (1 / largest acceptable value²). Discretised at 10 ms and solved by Riccati iteration.
const LQR_CACHE = new Map();
export function lqrGain(lag = true, qs = 1) {
  const key = lag + ':' + qs; if (LQR_CACHE.has(key)) return LQR_CACHE.get(key);
  const t0 = performance.now(), n = lag ? 19 : 15, m = 4, dt = 0.01, A = Array.from({ length: n }, () => new Array(n).fill(0)), B = Array.from({ length: n }, () => new Array(m).fill(0));
  for (let i = 0; i < 3; i++) { A[i][3 + i] = 1; A[3 + i][3 + i] = -DRAG / M; A[6 + i][9 + i] = 1; A[12 + i][i] = 1; }
  A[3][8] = -G; A[5][6] = G;
  const inv = [1 / M, 1 / I.x, 1 / I.y, 1 / I.z], into = [4, 9, 10, 11];
  // motor lag: with `lag`, four more states hold the thrust/torques the motors actually deliver, which chase the
  // command with the 30 ms motor time constant; without it the command acts instantly
  if (lag) for (let i = 0; i < 4; i++) { A[into[i]][15 + i] = inv[i]; A[15 + i][15 + i] = -1 / TAU_M; B[15 + i][i] = 1 / TAU_M; }
  else for (let i = 0; i < 4; i++) B[into[i]][i] = inv[i];
  const q = [400 * qs, 400 * qs, 400 * qs, 11, 11, 11, 11, 3, 11, 0.25, 0.25, 0.25, 100, 100, 100, ...(lag ? [0, 0, 0, 0] : [])], rr = [0.11, 100, 2500, 100];
  const Q = eye(n).map((r, i) => r.map(v => v * q[i])), R = eye(m).map((r, i) => r.map(v => v * rr[i]));
  const Ad = madd(eye(n), A, dt), Bd = B.map(r => r.map(v => v * dt)), AdT = tr(Ad), BdT = tr(Bd);
  let P = Q, K = null, it = 0;
  for (; it < 6000; it++) {
    const PB = mm(P, Bd), S = madd(R, mm(BdT, PB)), Kn = mm(minv(S), mm(BdT, mm(P, Ad)));
    const Pn = madd(madd(Q, mm(AdT, mm(P, Ad))), mm(AdT, mm(PB, Kn)), -1);
    let d = 0, sc = 0; for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) { d = Math.max(d, Math.abs(Pn[i][j] - P[i][j])); sc = Math.max(sc, Math.abs(Pn[i][j])); }
    P = Pn; K = Kn; if (d < 1e-9 * sc) break;
  }
  // closed-loop check: spectral radius of Ad − Bd K by power iteration
  const Acl = madd(Ad, mm(Bd, K), -1); let v = Array.from({ length: n }, (_, i) => [1 + i * 0.1]), rho = 0;
  for (let k = 0; k < 400; k++) { const w = mm(Acl, v), nn = Math.hypot(...w.map(x => x[0])); rho = nn / Math.hypot(...v.map(x => x[0])); v = w.map(x => [x[0] / nn]); }
  const out = { K, iters: it, ms: performance.now() - t0, rho, lag }; LQR_CACHE.set(key, out); return out;
}

function catmull(P, u) { // closed Catmull-Rom through P, u in [0, P.length)
  const n = P.length; u = ((u % n) + n) % n; const i = Math.floor(u), t = u - i, p0 = P[(i - 1 + n) % n], p1 = P[i % n], p2 = P[(i + 1) % n], p3 = P[(i + 2) % n], t2 = t * t, t3 = t2 * t;
  return [0, 1, 2].map(k => 0.5 * (2 * p1[k] + (-p0[k] + p2[k]) * t + (2 * p0[k] - 5 * p1[k] + 4 * p2[k] - p3[k]) * t2 + (-p0[k] + 3 * p1[k] - 3 * p2[k] + p3[k]) * t3));
}

export class Drone3D {
  constructor(host) {
    this.host = host; this.rings = RINGS.map(r => r.slice()); this.opts = { pace: 'planned', ctrl: 'pid', payload: false, swarmN: 12, cycle: true, assign: 'smart', bw: 4.5, task: 'eight', speed: 0.7, wind: false, integral: true, ff: true, trail: true, vectors: true };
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
    { // swarm place mode: click the floor to add a pole, click a pole to remove it
      const ray = new THREE.Raycaster(), ptr = new THREE.Vector2(), plane = new THREE.Plane(V(0, 1, 0), 0), hit = V(); let down = null;
      R.domElement.addEventListener('pointerdown', e => { down = [e.clientX, e.clientY]; });
      R.domElement.addEventListener('pointerup', e => {
        if (this.opts.task === 'race' && down && Math.hypot(e.clientX - down[0], e.clientY - down[1]) <= 4 && !this.tc.dragging) {
          const r = R.domElement.getBoundingClientRect(); ptr.set((e.clientX - r.left) / r.width * 2 - 1, -(e.clientY - r.top) / r.height * 2 + 1); ray.setFromCamera(ptr, this.cam);
          // the ring tube is only 1.4 cm thick: count a click anywhere within 26 cm of a gate's centre, nearest to the camera first
          let best = null, bt = Infinity; this.rings.forEach((c, k) => { const q = V(...c); if (ray.ray.distanceToPoint(q) < 0.26) { const t = q.sub(ray.ray.origin).dot(ray.ray.direction); if (t > 0 && t < bt) { bt = t; best = k; } } });
          this.selectGate(best); return;
        }
        if (!this.placeMode || this.opts.task !== 'swarm' || !down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4) return;
        const r = R.domElement.getBoundingClientRect(); ptr.set((e.clientX - r.left) / r.width * 2 - 1, -(e.clientY - r.top) / r.height * 2 + 1); ray.setFromCamera(ptr, this.cam);
        // a pole is hit if the ray passes within its radius anywhere along its height; otherwise use the floor point
        const o = ray.ray.origin, d = ray.ray.direction; let best = -1, bt = Infinity;
        (this.poles || []).forEach((p, k) => { const t = Math.max(0, ((p.x - o.x) * d.x + (p.z - o.z) * d.z) / Math.max(1e-9, d.x * d.x + d.z * d.z)), y = o.y + d.y * t; if (y > 0 && y < 2.9 && Math.hypot(o.x + d.x * t - p.x, o.z + d.z * t - p.z) < p.r + 0.03 && t < bt) { bt = t; best = k; } });
        if (best >= 0) { this.poles.splice(best, 1); this.drawPoles(); this.lastPlace = 'removed'; return; }
        if (ray.ray.intersectPlane(plane, hit)) this.lastPlace = this.addPole(hit.x, hit.z);
      });
    }
    this.tc = new TransformControls(this.cam, R.domElement); this.tc.setSize(0.7); this.tc.attach(this.target);
    this.tc.addEventListener('dragging-changed', e => { this.orbit.enabled = !e.value; if (!e.value && this.gateSel != null) { this.prof = null; this.reset(); this.selectGate(this.gateSel); } });
    this.gateHandle = new THREE.Object3D(); S.add(this.gateHandle); this.gateSel = null;
    this.tc.addEventListener('objectChange', () => { if (this.gateSel == null || this.tc.object !== this.gateHandle) return; const q = this.gateHandle.position; q.x = Math.max(-2.6, Math.min(2.6, q.x)); q.y = Math.max(0.5, Math.min(2.3, q.y)); q.z = Math.max(-2.6, Math.min(2.6, q.z)); this.rings[this.gateSel] = [q.x, q.y, q.z]; this.prof = null; this.buildScene(); }); S.add(this.tc.getHelper ? this.tc.getHelper() : this.tc);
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
    this.ei = V(); this.wind = V(); this.errs = []; this.sat = []; this.laps = 0; this.hits = 0; this.misses = 0; this.ringFlash = this.rings.map(() => null); this.lastIdx = 0; this.maxErr = 0;
    this.trailK = 0; this.trail.geometry.setDrawRange(0, 0); this.Fd = V(0, M * G, 0);
    this.buildScene();
  }
  selectGate(k) {
    this.gateSel = k; const h = this.tc.getHelper ? this.tc.getHelper() : this.tc;
    if (k == null) { this.tc.attach(this.target); h.visible = this.opts.task === 'hover'; this.tc.enabled = this.opts.task === 'hover'; return; }
    this.gateHandle.position.set(...this.rings[k]); this.tc.attach(this.gateHandle); this.tc.enabled = true; h.visible = true;
  }
  resetCourse() { this.rings = RINGS.map(r => r.slice()); this.prof = null; this.reset(); this.selectGate(null); }
  setTask(t) { this.gateSel = null; this.tc.attach(this.target); this.opts.task = t; this.reset(); if (t === 'swarm') { this.initSwarm(); this.setFormation('ring'); this.cam.position.set(2.6, 2.3, 3.1); this.orbit.target.set(0, 1.25, 0); } else this.cam.position.copy(this.orbit.target).add(V(2.1, 0.6, 2.5)); }
  buildScene() {
    const t = this.opts.task, h = this.tc.getHelper ? this.tc.getHelper() : this.tc; h.visible = t === 'hover' || (t === 'race' && this.gateSel != null); if (this.swarmGroup) this.swarmGroup.visible = t === 'swarm'; this.tc.enabled = h.visible; this.target.visible = true;
    this.ringGroup.traverse(o => { if (o.geometry) o.geometry.dispose(); }); this.ringGroup.clear();
    const pts = [];
    if (t === 'race') {
      const RG = this.rings;
      RG.forEach((c, i) => {
        const a = catmull(RG, i - 0.01), b = catmull(RG, i + 0.01), dir = V(b[0] - a[0], b[1] - a[1], b[2] - a[2]).normalize();
        const ring = new THREE.Mesh(new THREE.TorusGeometry(0.22, 0.014, 12, 56), new THREE.MeshStandardMaterial({ color: 0x38bdf8, emissive: 0x38bdf8, emissiveIntensity: 1.5, toneMapped: false }));
        ring.position.set(...c); ring.quaternion.setFromUnitVectors(V(0, 0, 1), dir); ring.userData.gate = i; this.ringGroup.add(ring);
        const post = new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.008, c[1] - 0.22, 8), new THREE.MeshStandardMaterial({ color: 0xcbd5e1 })); post.position.set(c[0], (c[1] - 0.22) / 2, c[2]); this.ringGroup.add(post);
      });
      for (let k = 0; k <= 240; k++) pts.push(...catmull(RG, k / 240 * RG.length));
    } else if (t === 'eight') for (let k = 0; k <= 240; k++) { const r = this.ref(k / 240 * 2 * Math.PI / this.omega()); pts.push(r.p.x, r.p.y, r.p.z); }
    this.drawSpeedTube();
    this.refLine.visible = pts.length > 0 && t !== 'race';
    if (pts.length) { this.refLine.geometry.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3)); this.refLine.computeLineDistances(); this.refLine.geometry.computeBoundingSphere(); }
  }
  // race track coloured by the reference speed over one lap: pink = slow, violet, ice cyan = fast (rainbow theme: hue sweep)
  drawSpeedTube() {
    if (this.speedTube) { this.scene.remove(this.speedTube); this.speedTube.geometry.dispose(); this.speedTube.material.dispose(); this.speedTube = null; }
    if (this.opts.task !== 'race') return;
    const lap = this.opts.pace === 'planned' ? (this.uAt(0), this.prof.lap) : this.rings.length / (this.opts.speed * 0.55), M = 480, P = [], SPD = [];
    for (let k = 0; k < M; k++) { const r = this.ref(k / M * lap); P.push(r.p); SPD.push(r.v.length()); }
    const lo = Math.min(...SPD), hi = Math.max(...SPD); this.lapSpeed = { lo, hi, lap };
    const curve = new THREE.CatmullRomCurve3(P, true), segs = 600, rad = 10, g = new THREE.TubeGeometry(curve, segs, 0.016, rad - 2, true);
    const rainbow = document.documentElement.dataset.theme === 'rainbow', slow = new THREE.Color(0xec4899), midC = new THREE.Color(0x8b5cf6), fast = new THREE.Color(0x22d3ee), c = new THREE.Color(), col = new Float32Array(g.attributes.position.count * 3);
    for (let i = 0; i <= segs; i++) {
      const q = curve.getPointAt((i % segs) / segs); let best = 0, bd = Infinity; for (let k = 0; k < M; k++) { const d = q.distanceToSquared(P[k]); if (d < bd) { bd = d; best = k; } }
      const f = hi - lo > 1e-6 ? (SPD[best] - lo) / (hi - lo) : 0.5;
      if (rainbow) c.setHSL(0.92 - 0.42 * f, 0.85, 0.58); else if (f < 0.5) c.copy(slow).lerp(midC, f * 2); else c.copy(midC).lerp(fast, f * 2 - 1);
      for (let j = 0; j < rad - 1; j++) { const v = i * (rad - 1) + j; if (v * 3 + 2 < col.length) col.set([c.r, c.g, c.b], v * 3); }
    }
    g.setAttribute('color', new THREE.BufferAttribute(col, 3));
    this.speedTube = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.85, toneMapped: false })); this.scene.add(this.speedTube);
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
    const RG = this.rings, n = RG.length, h = 0.01, P = x => V(...catmull(RG, ((x % n) + n) % n));
    if (this.opts.pace === 'planned') { // speed-planned: time → spline parameter through the precomputed profile
      const U = x => this.uAt(x), u = U(t), p0 = P(u), pm = P(U(t - h)), pp = P(U(t + h));
      return { p: p0, v: pp.clone().sub(pm).multiplyScalar(1 / (2 * h)), a: pp.clone().add(pm).sub(p0.clone().multiplyScalar(2)).multiplyScalar(1 / (h * h)), u };
    }
    const rate = this.opts.speed * 0.55, u = t * rate;
    const p0 = P(u), pm = P(u - h * rate), pp = P(u + h * rate);
    return { p: p0, v: pp.clone().sub(pm).multiplyScalar(1 / (2 * h)), a: pp.clone().add(pm).sub(p0.clone().multiplyScalar(2)).multiplyScalar(1 / (h * h)), u };
  }
  // Speed profile along the closed course: v ≤ vcap, v²·κ ≤ alat (sideways), and v² changes by at most 2·along·ds per step
  // (forward pass = speeding up, backward pass = braking; repeated around the loop so the seam is consistent).
  // Then t(s) = ∫ ds / v gives a table that maps race time to the spline parameter.
  buildProfile() {
    const RG = this.rings, n = RG.length, K = 160 * n, sp = this.opts.speed, vcap = 1, alat = 1.2, along = 0.6; // limits only set the shape; the profile is rescaled below
    const P = Array.from({ length: K }, (_, i) => catmull(RG, i / K * n)), d = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    const ds = P.map((q, i) => d(q, P[(i + 1) % K])), kap = P.map((q, i) => { const a = P[(i - 1 + K) % K], c = P[(i + 1) % K], A = d(a, q), B = d(q, c), C = d(a, c), s2 = (A + B + C) / 2, area = Math.sqrt(Math.max(0, s2 * (s2 - A) * (s2 - B) * (s2 - C))); return 4 * area / Math.max(1e-9, A * B * C); });
    const v = kap.map(k => Math.min(vcap, Math.sqrt(alat / Math.max(k, 1e-6))));
    for (let rep = 0; rep < 3; rep++) {
      for (let i = 0; i < K; i++) { const j = (i + 1) % K; v[j] = Math.min(v[j], Math.sqrt(v[i] * v[i] + 2 * along * ds[i])); }
      for (let i = K - 1; i >= 0; i--) { const j = (i + 1) % K; v[i] = Math.min(v[i], Math.sqrt(v[j] * v[j] + 2 * along * ds[i])); }
    }
    // same lap time as constant pace (n gates / rate): scaling v by c scales the sideways and along-track accelerations by c²,
    // so the shape still respects the limits' ratios; only the speed distribution along the course differs
    let T0 = 0; for (let i = 0; i < K; i++) T0 += ds[i] / ((v[i] + v[(i + 1) % K]) / 2);
    const c = T0 / (n / (sp * 0.55)); for (let i = 0; i < K; i++) v[i] *= c;
    const T = new Float64Array(K + 1); for (let i = 0; i < K; i++) T[i + 1] = T[i] + ds[i] / ((v[i] + v[(i + 1) % K]) / 2);
    let L = 0; for (const x of ds) L += x;
    this.prof = { K, n, T, v, kap, lap: T[K], len: L, vmax: Math.max(...v), vmin: Math.min(...v), sp };
  }
  uAt(t) {
    const P = this.prof && this.prof.sp === this.opts.speed && this.prof.n === this.rings.length ? this.prof : (this.buildProfile(), this.prof);
    const lap = Math.floor(t / P.lap), tl = t - lap * P.lap, T = P.T; let lo = 0, hi = P.K;
    while (hi - lo > 1) { const m = (lo + hi) >> 1; if (T[m] <= tl) lo = m; else hi = m; }
    const f = (tl - T[lo]) / Math.max(1e-9, T[lo + 1] - T[lo]);
    return lap * P.n + (lo + f) / P.K * P.n;
  }
  step(r = this.ref(this.t), main = true) {
    const dt = DT;
    // wind: a mean breeze plus Ornstein–Uhlenbeck gusts
    if (main && this.opts.wind) { const tau = 1.2, sig = 1.6; for (const k of ['x', 'y', 'z']) this.wind[k] += (-(this.wind[k] - (k === 'x' ? 1.5 : 0)) / tau) * dt + sig * (k === 'y' ? 0.3 : 1) * Math.sqrt(2 * dt / tau) * this.randn(); }
    else if (!this.opts.wind) this.wind.set(0, 0, 0);
    let T, tau;
    if (this.opts.ctrl === 'lqr') {
      // LQR: u = u_ff − K (x − x_ref). The reference attitude comes from the reference acceleration (feed-forward).
      if (!this.lqr || this.lqr.lag !== (this.opts.lqrLag ?? false) || this.lqr.qs !== (this.qs ?? 4)) { this.lqr = lqrGain(this.opts.lqrLag ?? false, this.qs ?? 4); this.lqr.qs = this.qs ?? 4; }
      const K = this.lqr.K, ff = this.opts.ff ? r.a.clone().addScaledVector(r.v, this.opts.dragFF === false ? 0 : DRAG / M) : V(), // feed-forward includes the drag the model expects at the reference velocity
        ref = [r.p.x, r.p.y, r.p.z, r.v.x, r.v.y, r.v.z, ff.z / G, 0, -ff.x / G, 0, 0, 0];
      const s0 = this.q.w < 0 ? -2 : 2, x = [this.p.x, this.p.y, this.p.z, this.v.x, this.v.y, this.v.z, this.q.x * s0, this.q.y * s0, this.q.z * s0, this.w.x, this.w.y, this.w.z];
      const ep = this.p.clone().sub(r.p); if (this.opts.integral) { this.ei.addScaledVector(ep, dt); this.ei.clampLength(0, 1.2); } else this.ei.set(0, 0, 0);
      const f = this.f, act = [f[0] + f[1] + f[2] + f[3] - M * G - M * ff.y, -L * (f[2] - f[3]), KM * (f[2] + f[3] - f[0] - f[1]), L * (f[0] - f[1])];
      // the gain is only valid near hover: saturate the reference tilt, the position error (0.4 m) and velocity error (1.2 m/s)
      // so a big error (a formation change, a dragged target) asks for a bounded tilt instead of flipping the drone
      const tmax = Math.tan(MAXTILT) * 0.85; ref[6] = Math.max(-tmax, Math.min(tmax, ref[6])); ref[8] = Math.max(-tmax, Math.min(tmax, ref[8]));
      const xe = x.map((v, k) => v - ref[k]).concat([this.ei.x, this.ei.y, this.ei.z], this.lqr.lag ? act : []);
      const clampN = (i, m) => { const n = Math.hypot(xe[i], xe[i + 1], xe[i + 2]); if (n > m) for (let k = 0; k < 3; k++) xe[i + k] *= m / n; }; clampN(0, 0.4); clampN(3, 1.2);
      const u = K.map(row => -row.reduce((a, k, c) => a + k * xe[c], 0));
      { const tq = 6; for (let k = 1; k < 4; k++) u[k] = Math.max(-tq * [0, I.x, I.y, I.z][k] * 60, Math.min(tq * [0, I.x, I.y, I.z][k] * 60, u[k])); }
      T = Math.max(0, M * G + M * ff.y + u[0]); tau = V(u[1], u[2], u[3]).add(V().crossVectors(this.w, V(I.x * this.w.x, I.y * this.w.y, I.z * this.w.z)));
      this.Fd.copy(V(0, T, 0).applyQuaternion(this.q));
    } else {
      // outer loop: PID on position (+ reference acceleration as feed-forward)
      const e = r.p.clone().sub(this.p), ev = r.v.clone().sub(this.v), wn = this.opts.bw, kp = this.gk?.[0] ?? wn * wn, kd = this.gk?.[1] ?? 1.7 * wn, ki = this.gk?.[2] ?? wn * wn / 2; // position loop: natural frequency wn, damping ≈ 0.85
      if (this.opts.integral) { this.ei.addScaledVector(e, dt); this.ei.clampLength(0, 1.2); } else this.ei.set(0, 0, 0);
      const ad = e.multiplyScalar(kp).addScaledVector(ev, kd).addScaledVector(this.ei, ki).add(V(0, G, 0)); if (this.opts.ff) ad.add(r.a);
      const Fd = ad.multiplyScalar(M); Fd.y = Math.max(Fd.y, 0.3 * M * G);
      const hz = Math.hypot(Fd.x, Fd.z), hmax = Fd.y * Math.tan(MAXTILT); if (hz > hmax) { Fd.x *= hmax / hz; Fd.z *= hmax / hz; }
      this.Fd.copy(Fd);
      const yd = Fd.clone().normalize(), xc = V(1, 0, 0), xd = xc.sub(yd.clone().multiplyScalar(yd.x)).normalize(), zd = V().crossVectors(xd, yd);
      const qd = new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().makeBasis(xd, yd, zd));
      const up = V(0, 1, 0).applyQuaternion(this.q), T0 = Math.max(0, Fd.dot(up));
      // inner loop: PD on the attitude error (body frame), gyroscopic term cancelled
      const qe = this.q.clone().invert().multiply(qd); if (qe.w < 0) { qe.x = -qe.x; qe.y = -qe.y; qe.z = -qe.z; qe.w = -qe.w; }
      const er = V(qe.x, qe.y, qe.z).multiplyScalar(2), w = this.w, Iw = V(I.x * w.x, I.y * w.y, I.z * w.z), gyro = V().crossVectors(w, Iw);
      const kR = V(150, 30, 150), kW = V(22, 9, 22);
      const tau0 = V(I.x * (kR.x * er.x - kW.x * w.x), I.y * (kR.y * er.y - kW.y * w.y), I.z * (kR.z * er.z - kW.z * w.z)).add(gyro);
      T = T0; tau = tau0;
    }
    const w = this.w;
    // mixer: total thrust + torques → four motor forces, clamped
    const a = (T - tau.y / KM) / 2, b = (T + tau.y / KM) / 2;
    const cmd = [(a + tau.z / L) / 2, (a - tau.z / L) / 2, (b - tau.x / L) / 2, (b + tau.x / L) / 2];
    let sat = 0; for (let i = 0; i < 4; i++) { const c = Math.max(0, Math.min(FMAX, cmd[i])); if (c !== cmd[i]) sat = 1; this.f[i] += (c - this.f[i]) * dt / TAU_M; }
    this.satNow = sat;
    // rigid-body dynamics from the actual motor forces
    const f = this.f, Ft = f[0] + f[1] + f[2] + f[3];
    const tq = V(-L * (f[2] - f[3]), KM * (f[2] + f[3] - f[0] - f[1]), L * (f[0] - f[1]));
    const mp = M * (this.opts.payload ? 1.3 : 1), acc = V(0, Ft, 0).applyQuaternion(this.q).addScaledVector(this.wind.clone().sub(this.v), DRAG).multiplyScalar(1 / mp).add(V(0, -G, 0));
    this.v.addScaledVector(acc, dt); this.p.addScaledVector(this.v, dt);
    if (this.p.y < 0.04) { this.p.y = 0.04; this.v.y = Math.max(0, this.v.y); this.v.x *= 0.9; this.v.z *= 0.9; }
    const Iw2 = V(I.x * w.x, I.y * w.y, I.z * w.z), wd = tq.sub(V().crossVectors(w, Iw2)); w.x += wd.x / I.x * dt; w.y += wd.y / I.y * dt; w.z += wd.z / I.z * dt;
    const dq = new THREE.Quaternion(w.x, w.y, w.z, 0), qq = this.q.clone().multiply(dq);
    this.q.set(this.q.x + 0.5 * qq.x * dt, this.q.y + 0.5 * qq.y * dt, this.q.z + 0.5 * qq.z * dt, this.q.w + 0.5 * qq.w * dt).normalize();
    if (!main) return r;
    this.t += dt;
    // ring gates: score each ring as the reference passes through it
    if (this.opts.task === 'race') {
      const idx = Math.floor(r.u) % this.rings.length;
      if (idx !== this.lastIdx) { const k = idx, c = V(...this.rings[k]), d = this.p.distanceTo(c); if (d < 0.22) { this.hits++; this.ringFlash[k] = this.tt; } else { this.misses++; this.ringFlash[k] = -this.tt; } if (k === 0) this.laps++; this.lastIdx = idx; }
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
      const k = Math.sqrt(n / 12), cols = n > 12 ? 6 : 4;
      if (name === 'text' && this.textPts) out.push(this.textPts[i % this.textPts.length].clone());
      else if (name === 'ring') { const R = 1.3 * Math.min(n / 12, 1.8); out.push(V(R * Math.cos(a), 1.3, R * Math.sin(a))); }
      else if (name === 'helix') out.push(V(0.9 * k * Math.cos(a * 2), 0.55 + 1.5 * f * Math.min(k, 1.25), 0.9 * k * Math.sin(a * 2)));
      else if (name === 'sphere') { const y = 1 - 2 * (i + 0.5) / n, r = Math.sqrt(1 - y * y), th = i * 2.39996, R = 1.05 * k; out.push(V(R * r * Math.cos(th), 0.45 + R + R * y, R * r * Math.sin(th))); }
      else if (name === 'wall') { const c = i % cols, rr = (i / cols) | 0; out.push(V((c - (cols - 1) / 2) * 0.7, 0.6 + rr * 0.55, 0)); }
      else { const c = i % cols, rr = (i / cols) | 0, x = (c - (cols - 1) / 2) * 0.7, z = (rr - (n / cols - 1) / 2) * 0.7; out.push(V(x, 1.2 + 0.3 * Math.sin(1.6 * t + x * 1.8 + z * 1.2), z)); }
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
  setText(str, n = this.swarm.length) {
    const W = 240, H = 100, cv = document.createElement('canvas'); cv.width = W; cv.height = H; const c = cv.getContext('2d');
    let size = 92; c.font = `300 ${size}px "Hanken Grotesk", sans-serif`;
    while (c.measureText(str).width > W - 10 && size > 20) { size -= 4; c.font = `300 ${size}px "Hanken Grotesk", sans-serif`; }
    c.fillStyle = '#000'; c.textAlign = 'center'; c.textBaseline = 'middle'; c.fillText(str, W / 2, H / 2 + 4);
    const D = c.getImageData(0, 0, W, H).data, ink = [];
    for (let y = 0; y < H; y += 2) for (let x = 0; x < W; x += 2) if (D[(y * W + x) * 4 + 3] > 128) ink.push([x, y]);
    if (!ink.length) return false;
    let x0 = W, x1 = 0, y0 = H, y1 = 0; for (const [x, y] of ink) { x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); }
    const pick = [ink[0]], dmin = ink.map(([x, y]) => Math.hypot(x - ink[0][0], y - ink[0][1]));
    while (pick.length < n) { let b = 0; for (let i = 1; i < ink.length; i++) if (dmin[i] > dmin[b]) b = i; pick.push(ink[b]); for (let i = 0; i < ink.length; i++) dmin[i] = Math.min(dmin[i], Math.hypot(ink[i][0] - ink[b][0], ink[i][1] - ink[b][1])); }
    const k = Math.sqrt(n / 12), sc = Math.min(3.4 * k / Math.max(1, x1 - x0), 1.9 * Math.min(k, 1.15) / Math.max(1, y1 - y0)), cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
    this.inkMask = { W, H, a: Uint8Array.from({ length: W * H }, (_, i) => D[i * 4 + 3] > 100 ? 1 : 0) }; this.textPix = pick;
    this.textPts = pick.map(([x, y]) => V((x - cx) * sc, 0.45 + (y1 - y0) * sc / 2 - (y - cy) * sc, 0)); this.text = str;
    // a real drone spans ~36 cm prop tip to prop tip: if the letters pack slots closer than 42 cm, draw the word bigger
    let md = Infinity; const T = this.textPts; for (let i = 0; i < T.length; i++) for (let j = i + 1; j < T.length; j++) md = Math.min(md, T[i].distanceTo(T[j]));
    if (md < 0.42) { const f = 0.42 / md, cy = T.reduce((a, p) => a + p.y, 0) / T.length; T.forEach(p => { p.x *= f; p.y = cy + (p.y - cy) * f; }); const lo = Math.min(...T.map(p => p.y)); if (lo < 0.35) T.forEach(p => { p.y += 0.35 - lo; }); }
    this.setFormation('text'); return true;
  }
  setFormation(name, assignMode = this.opts.assign ?? 'smart') {
    const S = this.swarm; this.formation = name;
    const to = this.slots(name, S.length, this.tt), from = S.map(b => b.g.clone());
    const A = assignMode === 'smart' ? this.assign(from, to) : S.map((_, i) => i);
    S.forEach((b, i) => { b.slot = A[i]; }); this.transitions++;
    let md = Infinity; for (let i = 0; i < to.length; i++) for (let j = i + 1; j < to.length; j++) md = Math.min(md, to[i].distanceTo(to[j])); this.R0 = Math.min(0.55, 0.8 * md); this.slotGap = md;
    // light links for text: join each slot to its neighbours along the stroke (within 1.5× the typical spacing)
    this.links = [];
    if (name === 'text') {
      // only along the strokes: the segment between two slots must stay on the letter's ink (checked on the raster)
      const nn = to.map((a, i) => Math.min(...to.map((b, j) => j === i ? Infinity : a.distanceTo(b)))), typ = nn.slice().sort((a, b) => a - b)[nn.length >> 1];
      const K = this.inkMask, P = this.textPix, onInk = (i, j) => { const [x0, y0] = P[i], [x1, y1] = P[j], n = 24; let hit = 0; for (let k = 0; k <= n; k++) { const x = Math.round(x0 + (x1 - x0) * k / n), y = Math.round(y0 + (y1 - y0) * k / n); hit += K.a[y * K.W + x] || 0; } return hit >= n - 2; };
      const deg = new Array(to.length).fill(0), cand = [];
      for (let i = 0; i < to.length; i++) for (let j = i + 1; j < to.length; j++) { const d = to[i].distanceTo(to[j]); if (d < 2.2 * typ && onInk(i, j)) cand.push([d, i, j]); }
      cand.sort((a, b) => a[0] - b[0]); for (const [, i, j] of cand) if (deg[i] < 3 && deg[j] < 3) { this.links.push([i, j]); deg[i]++; deg[j]++; }
    }
    this.planLen = S.reduce((a, b, i) => a + from[i].distanceTo(to[b.slot]), 0);
    this.naiveLen = S.reduce((a, b, i) => a + from[i].distanceTo(to[i]), 0);
  }
  initSwarm(n = this.opts.swarmN || 12) {
    if (!this.swarmGroup) { this.swarmGroup = new THREE.Group(); this.scene.add(this.swarmGroup); }
    this.swarmGroup.clear(); const start = this.slots('wall', n);
    this.swarm = start.map((p0, i) => {
      const m = this.drone.clone(true); m.scale.setScalar(n > 12 ? 1.15 : 1.6); m.traverse(o => { if (o.isMesh && o.material && o.material.emissive && o.geometry.type === 'TorusGeometry') o.material = o.material.clone(); });
      m.visible = true; this.swarmGroup.add(m);
      const glow = new THREE.Mesh(new THREE.SphereGeometry(0.035, 16, 10), new THREE.MeshStandardMaterial({ color: 0xffffff, emissive: 0xffffff, emissiveIntensity: 2, toneMapped: false })); glow.position.y = -0.03; m.add(glow); m.userData.glow = glow;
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
      b.m.traverse(o => { if (o.isMesh && o.geometry.type === 'TorusGeometry') { o.material.color.copy(c); o.material.emissive.copy(c); } }); b.tr.material.color.copy(c); b.col = c; b.m.userData.glow.material = b.m.userData.glow.material.clone(); b.m.userData.glow.material.color.copy(c); b.m.userData.glow.material.emissive.copy(c);
    });
  }
  // guide points: a critically damped spring toward each slot (speed-capped), pushed apart within 0.55 m
  // obstacle poles: vertical glass columns placed only where no slot of any formation is (so every formation stays
  // reachable); the drones have to weave between them on every transition
  scatterPoles(n = 7, seed = (this.poleSeed = (this.poleSeed || 0) + 1)) {
    let r = seed * 9301 + 49297; const rnd = () => (r = (r * 9301 + 49297) % 233280) / 233280;
    const N = this.swarm ? this.swarm.length : 12, all = FORMS.flatMap(f => this.slots(f, N, 0)).concat(this.textPts || []);
    this.poles = [];
    for (let k = 0; k < 600 && this.poles.length < n; k++) {
      const pr = 0.07 + rnd() * 0.07, x = (rnd() * 2 - 1) * 2.4, z = (rnd() * 2 - 1) * 2.4;
      if (all.some(q => Math.hypot(q.x - x, q.z - z) < pr + 0.42)) continue;
      if (this.poles.some(o => Math.hypot(o.x - x, o.z - z) < o.r + pr + 0.5)) continue;
      { const c = this.cam.position, t = this.orbit ? this.orbit.target : V(0, 1, 0), ax = c.x - t.x, az = c.z - t.z, L2 = ax * ax + az * az, u = Math.max(0, Math.min(1, ((x - t.x) * ax + (z - t.z) * az) / L2)); if (u > 0.35 && Math.hypot(t.x + ax * u - x, t.z + az * u - z) < 1.1) continue; } // keep the near side of the view clear
      this.poles.push({ x, z, r: pr });
    }
    this.poleHits = 0; this.poleClr = Infinity; this.drawPoles();
  }
  // place mode overlay: a faint disc on the floor around every formation slot (where poles are refused)
  showKeepOut(on) {
    if (this.keepOut) { this.scene.remove(this.keepOut); this.keepOut.geometry.dispose(); this.keepOut.material.map.dispose(); this.keepOut = null; }
    if (!on) return;
    // the union of the zones, painted into one texture so overlaps don't stack up, with a crisp outline
    const N = this.swarm ? this.swarm.length : 12, pts = FORMS.flatMap(f => this.slots(f, N, 0)).concat(this.textPts || []), E = 3.4, S = 1024, k = S / (2 * E);
    const cv = document.createElement('canvas'); cv.width = cv.height = S; const c = cv.getContext('2d');
    const fill = (rad, col) => { c.fillStyle = col; c.beginPath(); for (const q of pts) { const x = (q.x + E) * k, y = (q.z + E) * k; c.moveTo(x + rad * k, y); c.arc(x, y, rad * k, 0, 7); } c.fill(); };
    fill(0.42, 'rgba(236,72,153,0.9)'); c.globalCompositeOperation = 'destination-out'; fill(0.405, '#000'); c.globalCompositeOperation = 'source-over'; fill(0.405, 'rgba(236,72,153,0.22)');
    const tex = new THREE.CanvasTexture(cv); tex.colorSpace = THREE.SRGBColorSpace; tex.anisotropy = 4;
    const m = this.keepOut = new THREE.Mesh(new THREE.PlaneGeometry(2 * E, 2 * E), new THREE.MeshBasicMaterial({ map: tex, transparent: true, depthWrite: false, toneMapped: false }));
    m.rotation.x = -Math.PI / 2; m.position.y = 0.004; this.scene.add(m);
  }
  // a user pole is refused where it would sit on (or within 42 cm of) a formation slot, so every formation stays reachable
  addPole(x, z, r = 0.1) {
    const N = this.swarm ? this.swarm.length : 12, all = FORMS.flatMap(f => this.slots(f, N, 0)).concat(this.textPts || []);
    if (!this.poles) this.poles = [];
    if (this.poles.length >= 14) return 'full';
    if (all.some(q => Math.hypot(q.x - x, q.z - z) < r + 0.42)) return 'slot';
    if (this.poles.some(o => Math.hypot(o.x - x, o.z - z) < o.r + r + 0.1)) return 'crowded';
    this.poles.push({ x, z, r }); this.poleHits = this.poleHits || 0; this.poleClr = Infinity; this.drawPoles(); return 'added';
  }
  drawPoles() {
    if (this.poleGroup) { this.scene.remove(this.poleGroup); this.poleGroup.traverse(o => o.geometry?.dispose()); }
    const g = this.poleGroup = new THREE.Group(), rainbow = document.documentElement.dataset.theme === 'rainbow';
    (this.poles || []).forEach((o, i) => {
      const H = 2.9, glass = new THREE.Mesh(new THREE.CylinderGeometry(o.r, o.r, H, 28, 1, true), new THREE.MeshPhysicalMaterial({ color: 0xd6ebfb, transparent: true, opacity: 0.55, roughness: 0.15, clearcoat: 1, side: THREE.DoubleSide, depthWrite: false }));
      glass.position.set(o.x, H / 2, o.z); g.add(glass);
      const col = new THREE.Color(rainbow ? new THREE.Color().setHSL((0.5 + i * 0.13) % 1, 0.8, 0.6) : 0x38bdf8);
      for (const y of [0.02, H]) { const ring = new THREE.Mesh(new THREE.TorusGeometry(o.r, 0.012, 8, 40), new THREE.MeshBasicMaterial({ color: col, toneMapped: false })); ring.rotation.x = Math.PI / 2; ring.position.set(o.x, y, o.z); g.add(ring); }
      const core = new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.008, H, 6), new THREE.MeshBasicMaterial({ color: col, transparent: true, opacity: 0.6, toneMapped: false })); core.position.set(o.x, H / 2, o.z); g.add(core);
      o.rings = g.children.slice(-3, -1);
    });
    this.scene.add(g);
  }
  stepSwarm(dt) {
    const S = this.swarm, to = this.slots(this.formation, S.length, this.t), wn = 2.2, vmax = 1.1, R0 = this.R0 ?? 0.55;
    // moving slots (the wave): feed the slot's own velocity and acceleration to the guide so it does not lag
    const moving = this.formation === 'wave', h = 0.02, tp = moving ? this.slots(this.formation, S.length, this.t + h) : to, tm = moving ? this.slots(this.formation, S.length, this.t - h) : to;
    for (const b of S) {
      const j = b.slot, tgt = to[j], tv = tp[j].clone().sub(tm[j]).multiplyScalar(1 / (2 * h)), ta = tp[j].clone().add(tm[j]).sub(tgt.clone().multiplyScalar(2)).multiplyScalar(1 / (h * h));
      const acc = tgt.clone().sub(b.g).multiplyScalar(wn * wn).add(tv.sub(b.gv).multiplyScalar(2 * wn)).add(ta);
      for (const o of S) if (o !== b) { const d = b.g.clone().sub(o.g), L = d.length(); if (L < R0 && L > 1e-6) acc.addScaledVector(d, 9 * (R0 - L) / L / Math.max(L, 0.15)); }
      if (this.poles && this.opts.poleAvoid !== false) for (const o of this.poles) { // radial push plus a sideways swirl, so a drone heading straight at a pole slides round it instead of stalling
        const dx = b.g.x - o.x, dz = b.g.z - o.z, L = Math.hypot(dx, dz), m = o.r + 0.65; if (L >= m || L < 1e-6) continue;
        const ux = dx / L, uz = dz / L, toT = [tgt.x - b.g.x, tgt.z - b.g.z], side = Math.sign(-uz * toT[0] + ux * toT[1]) || 1, k = (m - L) / (m - o.r);
        acc.x += ux * 30 * k * k + -uz * side * 12 * k; acc.z += uz * 30 * k * k + ux * side * 12 * k;
        const vr = b.gv.x * ux + b.gv.z * uz; if (vr < 0) { acc.x -= ux * vr * 6 * k; acc.z -= uz * vr * 6 * k; } }
      // flyable reference: cap the guide's acceleration (3.5 m/s², about 20° of tilt) and its rate of change (25 m/s³);
      // a formation change used to start with a 6 m/s² step, which the LQR turned into a step in tilt and flipped drones
      acc.clampLength(0, 3.5); if (!b.ga) b.ga = V(); const dA = acc.sub(b.ga), jm = 25 * dt; if (dA.length() > jm) dA.setLength(jm);
      b.ga = b.ga.clone().add(dA); }
    for (const b of S) { b.gv.addScaledVector(b.ga, dt); if (b.gv.length() > vmax) b.gv.setLength(vmax); b.g.addScaledVector(b.gv, dt);
      if (this.poles && this.opts.poleAvoid !== false) for (const o of this.poles) { const dx = b.g.x - o.x, dz = b.g.z - o.z, L = Math.hypot(dx, dz), m = o.r + 0.38; if (L < m && L > 1e-6) { b.g.x = o.x + dx / L * m; b.g.z = o.z + dz / L * m; const vr = (b.gv.x * dx + b.gv.z * dz) / L; if (vr < 0) { b.gv.x -= vr * dx / L; b.gv.z -= vr * dz / L; } } } }
    if (this.poles) { let c = Infinity; for (const b of S) for (const o of this.poles) { const cl = Math.hypot(b.p.x - o.x, b.p.z - o.z) - o.r - 0.15; c = Math.min(c, cl); if (cl < 0) { if (!b.hit) this.poleHits++; b.hit = o; } else if (b.hit === o && cl > 0.03) b.hit = null; } this.poleClrNow = c; if (this.tt > 2) this.poleClr = Math.min(this.poleClr, c);
      for (const o of this.poles) if (o.rings) { const near = S.some(b => b.hit === o); o.rings.forEach(r => r.material.color.set(near ? 0xec4899 : (document.documentElement.dataset.theme === 'rainbow' ? r.material.color : 0x38bdf8))); } }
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
    const sw = this.opts.task === 'swarm'; this.drone.visible = !sw; if (this.swarmGroup) this.swarmGroup.visible = sw; if (this.linkLines && !sw) this.linkLines.visible = false;
    if (sw && this.swarm) {
      for (const b of this.swarm) {
        b.m.position.copy(b.p); b.m.quaternion.copy(b.q);
        b.trail.push(b.p.x, b.p.y, b.p.z); if (b.trail.length > 270) b.trail.splice(0, 3);
        const A = b.tr.geometry.attributes.position; A.array.set(b.trail); A.needsUpdate = true; b.tr.geometry.setDrawRange(0, b.trail.length / 3); b.tr.visible = this.opts.trail;
      }
      if (!this.linkLines) { this.linkLines = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x0ea5e9, transparent: true, opacity: 0 })); this.linkLines.frustumCulled = false; this.scene.add(this.linkLines); }
      const L = this.links || [], bySlot = []; this.swarm.forEach(b => { bySlot[b.slot] = b; });
      this.linkLines.visible = L.length > 0;
      if (L.length) {
        const arr = new Float32Array(L.length * 6); L.forEach(([i, j], k) => { const a = bySlot[i].p, b = bySlot[j].p; arr.set([a.x, a.y, a.z, b.x, b.y, b.z], k * 6); });
        this.linkLines.geometry.setAttribute('position', new THREE.BufferAttribute(arr, 3));
        const target = this.err < 0.08 ? 0.85 : 0; this.linkLines.material.opacity += (target - this.linkLines.material.opacity) * Math.min(1, dt * 3);
        this.linkLines.material.color.set(document.documentElement.dataset.theme === 'rainbow' ? new THREE.Color().setHSL((this.tt * 0.08) % 1, 0.85, 0.55) : 0x0ea5e9);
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
      const base = rainbow ? new THREE.Color().setHSL((k / this.rings.length + this.tt * 0.05) % 1, 0.85, 0.6) : new THREE.Color(0x38bdf8);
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
    return { lqr: this.opts.ctrl === 'lqr' && this.lqr ? { iters: this.lqr.iters, ms: this.lqr.ms, rho: this.lqr.rho, K: this.lqr.K } : null, err: this.err || 0, rms, maxErr: this.maxErr, tilt: Math.acos(Math.max(-1, Math.min(1, up.y))), tw: this.f.reduce((a, b) => a + b, 0) / (M * G), f: this.f.slice(), fmax: FMAX,
      swarm: this.opts.task === 'swarm' && this.swarm ? { gap: this.slotGap, text: this.text, n: this.swarm.length, formation: this.formation, minSep: this.minSep, minSepNow: this.minSepNow, poles: this.poles ? this.poles.length : 0, poleHits: this.poleHits, poleClr: this.poleClr, planLen: this.planLen, naiveLen: this.naiveLen, transitions: this.transitions } : null,
      sat: this.sat.length ? this.sat.reduce((a, b) => a + b, 0) / this.sat.length : 0, wind: this.wind.length(), speed: this.v.length(), hits: this.hits, misses: this.misses, laps: this.laps, pace: this.opts.pace, prof: this.opts.task === 'race' && this.prof ? { lap: this.prof.lap, len: this.prof.len, vmax: this.prof.vmax, vmin: this.prof.vmin } : null, gateSel: this.gateSel, lapSpeed: this.lapSpeed, task: this.opts.task };
  }
}
