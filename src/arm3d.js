// 3D serial arms with many degrees of freedom (three.js, lazy-loaded).
// Kinematics: a chain of revolute joints, each turning about a local axis, followed by a rigid link along
// local +Y. Inverse kinematics is damped least squares on the hand position,
//   dq = J⁺e + (I − J⁺J) dq₀,   J⁺ = Jᵀ(JJᵀ + λ²I)⁻¹,
// and the redundancy (n − 3 spare joints) goes into the null-space term dq₀: push every link away from the
// obstacles and pull joints back towards the middle of their range, without moving the hand.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { Line2 } from 'three/addons/lines/Line2.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { LineGeometry } from 'three/addons/lines/LineGeometry.js';

const X = [1, 0, 0], Y = [0, 1, 0], Z = [0, 0, 1];
export const ROBOTS = {
  ind6: { name: '6-DOF industrial', axes: [Y, Z, Z, Y, Z, Y], len: [0.32, 0.55, 0.48, 0.12, 0.14, 0.1], r: 0.07 },
  red7: { name: '7-DOF redundant', axes: [Y, Z, Y, Z, Y, Z, Y], len: [0.3, 0.36, 0.06, 0.36, 0.06, 0.3, 0.12], r: 0.065 },
  snake12: { name: '12-DOF snake', axes: Array.from({ length: 12 }, (_, i) => i === 0 ? Y : i % 2 ? Z : X), len: Array(12).fill(0.135), r: 0.05 },
  tent20: { name: '20-DOF tentacle', axes: Array.from({ length: 20 }, (_, i) => i === 0 ? Y : i % 2 ? Z : X), len: Array.from({ length: 20 }, (_, i) => 0.115 - i * 0.0035), r: 0.048 },
};
const LIM = 2.6; // joint limit ±149°

// ── small linear algebra ──
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const norm = a => Math.hypot(a[0], a[1], a[2]);
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
function inv3(m) {
  const [a, b, c, d, e, f, g, h, k] = m, A = e * k - f * h, B = -(d * k - f * g), C = d * h - e * g, det = a * A + b * B + c * C;
  return [A / det, -(b * k - c * h) / det, (b * f - c * e) / det, B / det, (a * k - c * g) / det, -(a * f - c * d) / det, C / det, -(a * h - b * g) / det, (a * e - b * d) / det];
}
// rotation matrices as flat 3×3 row-major
const mul = (A, B) => { const o = new Array(9); for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) o[i * 3 + j] = A[i * 3] * B[j] + A[i * 3 + 1] * B[3 + j] + A[i * 3 + 2] * B[6 + j]; return o; };
const mv = (A, v) => [A[0] * v[0] + A[1] * v[1] + A[2] * v[2], A[3] * v[0] + A[4] * v[1] + A[5] * v[2], A[6] * v[0] + A[7] * v[1] + A[8] * v[2]];
function rot(ax, q) { const c = Math.cos(q), s = Math.sin(q), [x, y, z] = ax, t = 1 - c; return [t * x * x + c, t * x * y - s * z, t * x * z + s * y, t * x * y + s * z, t * y * y + c, t * y * z - s * x, t * x * z - s * y, t * y * z + s * x, t * z * z + c]; }
// symmetric 3×3 eigen-decomposition (Jacobi), for the manipulability ellipsoid
function eigSym(m) {
  let a = m.slice(), v = [1, 0, 0, 0, 1, 0, 0, 0, 1];
  for (let it = 0; it < 30; it++) {
    let p = 0, q = 1; for (const [i, j] of [[0, 1], [0, 2], [1, 2]]) if (Math.abs(a[i * 3 + j]) > Math.abs(a[p * 3 + q])) { p = i; q = j; }
    if (Math.abs(a[p * 3 + q]) < 1e-12) break;
    const th = 0.5 * Math.atan2(2 * a[p * 3 + q], a[q * 3 + q] - a[p * 3 + p]), c = Math.cos(th), s = Math.sin(th);
    const R = [1, 0, 0, 0, 1, 0, 0, 0, 1]; R[p * 3 + p] = c; R[q * 3 + q] = c; R[p * 3 + q] = s; R[q * 3 + p] = -s;
    const Rt = [R[0], R[3], R[6], R[1], R[4], R[7], R[2], R[5], R[8]];
    a = mul(Rt, mul(a, R)); v = mul(v, R);
  }
  return { vals: [a[0], a[4], a[8]], vecs: v };
}

function solve(M, b) {
  const m = b.length, A = M.map((r, i) => [...r, b[i]]);
  for (let c = 0; c < m; c++) {
    let p = c; for (let r = c + 1; r < m; r++) if (Math.abs(A[r][c]) > Math.abs(A[p][c])) p = r;
    [A[c], A[p]] = [A[p], A[c]];
    for (let r = c + 1; r < m; r++) { const f = A[r][c] / A[c][c]; for (let k = c; k <= m; k++) A[r][k] -= f * A[c][k]; }
  }
  const x = new Array(m).fill(0);
  for (let r = m - 1; r >= 0; r--) { let s = A[r][m]; for (let k = r + 1; k < m; k++) s -= A[r][k] * x[k]; x[r] = s / A[r][r]; }
  return x;
}

export class Arm3D {
  constructor(host, hooks = {}) {
    this.host = host; this.hooks = hooks; this.opts = { avoid: true, ellipsoid: true, cloud: false, trail: true, task: 'follow', vmax: 2 };
    const R = this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    R.setPixelRatio(Math.min(2, devicePixelRatio)); R.shadowMap.enabled = true; R.shadowMap.type = THREE.PCFSoftShadowMap;
    R.toneMapping = THREE.ACESFilmicToneMapping; R.toneMappingExposure = 1.05;
    host.appendChild(R.domElement);
    const S = this.scene = new THREE.Scene();
    // a soft studio environment so the clear-coat links and glass spheres have something to reflect
    const pm = new THREE.PMREMGenerator(R); S.environment = pm.fromScene(new RoomEnvironment(), 0.04).texture; S.environmentIntensity = 0.55;
    this.cam = new THREE.PerspectiveCamera(42, 1, 0.01, 50); this.cam.position.set(1.55, 1.2, 1.75);
    this.orbit = new OrbitControls(this.cam, R.domElement); this.orbit.target.set(0, 0.55, 0); this.orbit.enableDamping = true; this.orbit.update();
    S.add(new THREE.HemisphereLight(0xf0f9ff, 0xc7d6e8, 1.6));
    const sun = new THREE.DirectionalLight(0xffffff, 2.2); sun.position.set(2.5, 4, 1.8); sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048); Object.assign(sun.shadow.camera, { left: -2, right: 2, top: 2, bottom: -2, near: 0.5, far: 10 }); sun.shadow.radius = 4; S.add(sun);
    const rim = new THREE.DirectionalLight(0x7dd3fc, 1.1); rim.position.set(-3, 2, -2.5); S.add(rim);
    // floor: shadow catcher + a fine ice grid fading out with distance
    const floor = new THREE.Mesh(new THREE.CircleGeometry(3.2, 64), new THREE.ShadowMaterial({ opacity: 0.16 })); floor.rotation.x = -Math.PI / 2; floor.receiveShadow = true; S.add(floor);
    const grid = new THREE.GridHelper(6, 48, 0x7dd3fc, 0xcfe3f5); grid.material.transparent = true; grid.material.opacity = 0.5; grid.position.y = 0.001; S.add(grid);
    const ring = new THREE.Mesh(new THREE.RingGeometry(0.2, 0.235, 64), new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.6 })); ring.rotation.x = -Math.PI / 2; ring.position.y = 0.003; S.add(ring);
    const base = new THREE.Mesh(new THREE.CylinderGeometry(0.17, 0.2, 0.08, 48), new THREE.MeshPhysicalMaterial({ color: 0xe8eef6, roughness: 0.35, clearcoat: 0.6 })); base.position.y = 0.04; base.castShadow = base.receiveShadow = true; S.add(base);
    // target gizmo
    this.target = new THREE.Mesh(new THREE.OctahedronGeometry(0.045), new THREE.MeshStandardMaterial({ color: 0xd946ef, emissive: 0xd946ef, emissiveIntensity: 0.6 }));
    this.target.position.set(0.55, 0.7, 0.35); S.add(this.target);
    this.tc = new TransformControls(this.cam, R.domElement); this.tc.attach(this.target); this.tc.setSize(0.7);
    this.tc.addEventListener('dragging-changed', e => { this.orbit.enabled = !e.value; if (e.value) this.opts.task = this.opts.task === 'follow' ? 'follow' : this.opts.task; });
    S.add(this.tc.getHelper ? this.tc.getHelper() : this.tc);
    // end-effector trail
    this.trailN = 600; this.trailPos = new Float32Array(this.trailN * 3); this.trailCol = new Float32Array(this.trailN * 3); this.trailK = 0;
    const tg = new THREE.BufferGeometry(); tg.setAttribute('position', new THREE.BufferAttribute(this.trailPos, 3)); tg.setAttribute('color', new THREE.BufferAttribute(this.trailCol, 3));
    this.trail = new THREE.Line(tg, new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.9 })); S.add(this.trail); this.trail.visible = false;
    this.fat = new Line2(new LineGeometry(), new LineMaterial({ vertexColors: true, linewidth: 5, transparent: true, opacity: 0.95, toneMapped: false, worldUnits: false })); this.fat.frustumCulled = false; S.add(this.fat); this.fat.visible = false;
    // manipulability ellipsoid
    this.ell = new THREE.Mesh(new THREE.SphereGeometry(1, 40, 20), new THREE.MeshPhysicalMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.18, roughness: 0.2, depthWrite: false }));
    this.ellWire = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.SphereGeometry(1, 16, 8)), new THREE.LineBasicMaterial({ color: 0x0284c7, transparent: true, opacity: 0.14 }));
    this.ell.add(this.ellWire); this.ell.matrixAutoUpdate = false; S.add(this.ell);
    // where "hand points down" is possible: the links after the last joint that can tilt the hand hang straight
    // down, so the wrist must lie within the remaining reach of the shoulder: a sphere around the shoulder,
    // shifted down by that hanging length
    this.reachMesh = new THREE.Mesh(new THREE.SphereGeometry(1, 48, 24), new THREE.MeshPhysicalMaterial({ color: 0x7dd3fc, transparent: true, opacity: 0.09, roughness: 0.3, depthWrite: false, side: THREE.DoubleSide }));
    this.reachMesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.SphereGeometry(1, 24, 12)), new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.12 })));
    this.reachMesh.visible = false; S.add(this.reachMesh);
    this.obsGroup = new THREE.Group(); S.add(this.obsGroup); this.armGroup = new THREE.Group(); S.add(this.armGroup);
    this.cloud = null; this.t = 0; this.seed = 3;
    this.startMarker = new THREE.Mesh(new THREE.OctahedronGeometry(0.04), new THREE.MeshStandardMaterial({ color: 0x0ea5e9, emissive: 0x0ea5e9, emissiveIntensity: 0.8 })); this.startMarker.visible = false; S.add(this.startMarker);
    this.tc.addEventListener('dragging-changed', e => { if (!e.value && this.opts.task === 'plan' && this.tc.object === this.target) this.planMotion('target'); });
    const ray = new THREE.Raycaster(), ptr = new THREE.Vector2(); let down = null;
    R.domElement.addEventListener('pointerdown', e => { down = [e.clientX, e.clientY]; });
    R.domElement.addEventListener('pointerup', e => {
      if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4 || this.tc.dragging) return;
      const r = R.domElement.getBoundingClientRect(); ptr.set((e.clientX - r.left) / r.width * 2 - 1, -(e.clientY - r.top) / r.height * 2 + 1); ray.setFromCamera(ptr, this.cam);
      const hit = ray.intersectObjects([this.target, ...(this.startMarker.visible ? [this.startMarker] : []), ...this.obsGroup.children.filter(o => o.userData.k != null)])[0];
      this.grab(hit && (hit.object.userData.k != null || hit.object === this.startMarker) ? hit.object : this.target);
    });
    this.tc.addEventListener('objectChange', () => { const o = this.tc.object; if (o && o.userData.k != null) { const ob = this.obs[o.userData.k]; ob.c = [o.position.x, Math.max(ob.r, o.position.y), o.position.z]; o.position.y = ob.c[1]; o.userData.halo.position.copy(o.position); this.moved = true; } });
    this.newObstacles(); this.setRobot('snake12');
    this.ro = new ResizeObserver(() => this.resize()); this.ro.observe(host); this.resize();
    this.running = false;
  }
  rnd() { this.seed = (this.seed * 16807) % 2147483647; return this.seed / 2147483647; }
  setTheme() { // joint rings: icy blues, or a full spectrum along the chain in Rainbow
    const rainbow = document.documentElement.dataset.theme === 'rainbow', n = this.joints?.length || 0;
    this.joints?.forEach((j, i) => { const c = rainbow ? new THREE.Color().setHSL((0.55 + i / Math.max(1, n) * 0.95) % 1, 0.85, 0.58) : new THREE.Color().setHSL(0.54 + 0.05 * Math.sin(i * 0.9), 0.9, 0.5 + 0.12 * (i % 2)); j.ring.material.color.copy(c); j.ring.material.emissive.copy(c); j.baseCol = c.clone(); });
    this.ell.material.color.set(rainbow ? 0xc084fc : 0x38bdf8);
  }
  setRobot(id) {
    const def = ROBOTS[id]; this.robot = id; this.def = def; this.n = def.axes.length;
    this.q = new Float64Array(this.n); for (let i = 1; i < this.n; i++) this.q[i] = def.axes[i] === Z ? 0.18 : 0;
    this.armGroup.clear(); this.joints = []; this.links = [];
    const linkMat = new THREE.MeshPhysicalMaterial({ color: 0xffffff, roughness: 0.28, metalness: 0.05, clearcoat: 1, clearcoatRoughness: 0.15 });
    for (let i = 0; i < this.n; i++) {
      const r = def.r * (1 - 0.35 * i / this.n);
      const ball = new THREE.Mesh(new THREE.SphereGeometry(r * 1.12, 24, 16), new THREE.MeshPhysicalMaterial({ color: 0xf1f5fa, roughness: 0.3, clearcoat: 0.8 })); ball.castShadow = true;
      const ring = new THREE.Mesh(new THREE.TorusGeometry(r * 1.2, r * 0.18, 10, 40), new THREE.MeshStandardMaterial({ color: 0x38bdf8, emissive: 0x38bdf8, emissiveIntensity: 1.6, toneMapped: false }));
      const link = new THREE.Mesh(new THREE.CylinderGeometry(r * 0.82, r * 0.9, 1, 24, 1), linkMat.clone()); link.castShadow = true;
      this.armGroup.add(ball, ring, link); this.joints.push({ ball, ring }); this.links.push(link);
    }
    this.hand = new THREE.Mesh(new THREE.ConeGeometry(def.r * 0.75, def.r * 2.2, 24), new THREE.MeshPhysicalMaterial({ color: 0x0b1220, roughness: 0.4, clearcoat: 1 })); this.hand.castShadow = true; this.armGroup.add(this.hand);
    // last joint whose axis can tilt the final link (a roll about the link's own +Y cannot)
    let w = this.n - 1; while (w > 0 && def.axes[w] === Y) w--;
    this.reach = { hang: def.len.slice(w).reduce((a, b) => a + b, 0), arm: def.len.slice(1, w).reduce((a, b) => a + b, 0) };
    this.setTheme(); this.trailK = 0; this.trailPos.fill(0); this.trail.geometry.setDrawRange(0, 0);
    if (this.cloud) { this.scene.remove(this.cloud); this.cloud = null; } if (this.opts.cloud) this.buildCloud();
    this.fk(); this.sync();
  }
  // forward kinematics: joint origins p[i], joint axes a[i] (world), hand position p[n]
  fk(q = this.q) {
    const p = [[0, 0.08, 0]], a = []; let R = [1, 0, 0, 0, 1, 0, 0, 0, 1];
    for (let i = 0; i < this.n; i++) {
      a.push(mv(R, this.def.axes[i])); R = mul(R, rot(this.def.axes[i], q[i]));
      const d = mv(R, [0, this.def.len[i], 0]), o = p[i]; p.push([o[0] + d[0], o[1] + d[1], o[2] + d[2]]);
    }
    if (q === this.q) { this.P = p; this.A = a; this.Rend = R; }
    return p;
  }
  jac(upto = this.n, pt = this.P[this.n]) { // 3×n, column i = aᵢ × (pt − pᵢ) for joints before `upto`
    const J = [new Float64Array(this.n), new Float64Array(this.n), new Float64Array(this.n)];
    for (let i = 0; i < upto; i++) { const c = cross(this.A[i], sub(pt, this.P[i])); J[0][i] = c[0]; J[1][i] = c[1]; J[2][i] = c[2]; }
    return J;
  }
  newObstacles() {
    if (this.tc.object && this.tc.object.userData.k != null) this.grab(this.target);
    this.obs = [];
    for (let k = 0; k < 3; k++) {
      let c, r; for (let g = 0; g < 50; g++) { const th = this.rnd() * 6.283, rr = 0.35 + this.rnd() * 0.45; c = [Math.cos(th) * rr, 0.25 + this.rnd() * 0.75, Math.sin(th) * rr]; r = 0.09 + this.rnd() * 0.09; if (this.obs.every(o => norm(sub(o.c, c)) > o.r + r + 0.15) && norm(sub(c, [0.55, 0.7, 0.35])) > r + 0.15 && this.eightPts().every(q => norm(sub(c, q)) > r + 0.1)) break; }
      this.obs.push({ c, r });
    }
    this.drawObs();
    if (this.opts.task === 'pick') { this.exec = null; this.setupPick(); }
  }
  // one glass sphere (+ halo) per obstacle; rebuilt whenever spheres are added, removed or resized
  drawObs(sel = -1) {
    this.obsGroup.traverse(o => o.geometry?.dispose()); this.obsGroup.clear();
    const rainbow = document.documentElement.dataset.theme === 'rainbow';
    this.obs.forEach(({ c, r }, k) => {
      const col = rainbow ? new THREE.Color().setHSL((k / 3 + 0.05) % 1, 0.8, 0.7) : new THREE.Color(0xbae6fd);
      const m = new THREE.Mesh(new THREE.SphereGeometry(r, 48, 32), new THREE.MeshPhysicalMaterial({ color: col, roughness: 0.08, transmission: 0.85, thickness: 0.4, ior: 1.4, transparent: true, opacity: 0.9 }));
      m.position.set(...c); m.castShadow = true; m.material.emissive = new THREE.Color(0x38bdf8); m.material.emissiveIntensity = 0; this.obsGroup.add(m);
      const halo = new THREE.Mesh(new THREE.SphereGeometry(r + 0.06, 32, 16), new THREE.MeshBasicMaterial({ color: col, transparent: true, opacity: 0.08, depthWrite: false })); halo.position.set(...c); this.obsGroup.add(halo);
      m.userData = { k, halo };
    });
    const m = this.obsGroup.children.find(o => o.userData.k === sel); if (m) this.grab(m); else if (this.tc.object && this.tc.object.userData.k != null) this.grab(this.target);
    this.moved = true;
  }
  selected() { const o = this.tc.object; return o && o.userData.k != null ? o.userData.k : -1; }
  // user obstacles: add a sphere in front of the arm (clear of the others), remove or resize the selected one
  addObstacle(r = 0.12) {
    if (this.obs.length >= 12) return false;
    let c = null;
    for (let g = 0; g < 200 && !c; g++) { const th = this.rnd() * 6.283, rr = 0.3 + this.rnd() * 0.55, q = [Math.cos(th) * rr, 0.2 + this.rnd() * 0.8, Math.sin(th) * rr]; if (this.obs.every(o => norm(sub(o.c, q)) > o.r + r + 0.08) && !this.sphereHitsArm(q, r)) c = q; }
    if (!c) return false;
    this.obs.push({ c, r }); this.drawObs(this.obs.length - 1); return true;
  }
  sphereHitsArm(c, r) { this.fk(); for (let l = 0; l < this.n; l++) { const a = this.P[l], b = this.P[l + 1], ab = sub(b, a), t = Math.max(0, Math.min(1, dot(sub(c, a), ab) / Math.max(1e-9, dot(ab, ab)))); if (norm(sub(c, [a[0] + ab[0] * t, a[1] + ab[1] * t, a[2] + ab[2] * t])) < r + this.def.r * 1.15) return true; } return false; }
  removeObstacle() { const k = this.selected(); if (k < 0) return false; this.obs.splice(k, 1); this.drawObs(); return true; }
  clearObstacles() { this.obs = []; this.drawObs(); }
  resizeObstacle(r) { const k = this.selected(); if (k < 0) return false; const o = this.obs[k]; o.r = r; o.c[1] = Math.max(r, o.c[1]); this.drawObs(k); return true; }
  buildCloud() { // reachable workspace: hand positions of random configurations
    const N = 4000, pos = new Float32Array(N * 3), col = new Float32Array(N * 3), q = new Float64Array(this.n), c = new THREE.Color();
    for (let k = 0; k < N; k++) {
      for (let i = 0; i < this.n; i++) q[i] = (this.rnd() * 2 - 1) * LIM;
      const p = this.fk(q)[this.n]; pos.set(p, k * 3); c.setHSL(0.5 + Math.max(0, Math.min(1, p[1] / 1.8)) * 0.35, 0.8, 0.6); col.set([c.r, c.g, c.b], k * 3);
    }
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(pos, 3)); g.setAttribute('color', new THREE.BufferAttribute(col, 3));
    this.cloud = new THREE.Points(g, new THREE.PointsMaterial({ size: 0.012, vertexColors: true, transparent: true, opacity: 0.55, depthWrite: false })); this.scene.add(this.cloud);
  }
  // one IK iteration towards the target; returns the hand error
  ik(tgt = this.target.position) {
    const t0 = performance.now(), n = this.n, P = this.P, e = [tgt.x - P[n][0], tgt.y - P[n][1], tgt.z - P[n][2]];
    const en = norm(e), step = Math.min(1, 0.06 / Math.max(en, 1e-9)); for (let k = 0; k < 3; k++) e[k] *= step; // cap the Cartesian step
    const J = this.jac(), lam = 0.06;
    // optional orientation task: the last link should point straight down. Its direction changes as ω × d,
    // so the angular-velocity rows (one joint axis per column) are stacked under the position rows, weighted.
    this.oriErr = null;
    if (this.opts.down) {
      const P1 = this.P[n - 1], d = sub(P[n], P1), dn = norm(d), dir = [d[0] / dn, d[1] / dn, d[2] / dn], w = cross(dir, [0, -1, 0]), ang = Math.acos(Math.max(-1, Math.min(1, -dir[1]))), Wt = 0.35;
      this.oriErr = ang;
      const sc = Math.min(1, 0.15 / Math.max(ang, 1e-9)), wn = norm(w) || 1;
      for (let r = 0; r < 3; r++) { const row = new Float64Array(n); for (let i = 0; i < n; i++) row[i] = this.A[i][r] * Wt; J.push(row); e.push(w[r] / wn * ang * sc * Wt); }
    }
    const m = J.length, M = Array.from({ length: m }, (_, r) => Array.from({ length: m }, (_, c) => { let s = 0; for (let i = 0; i < n; i++) s += J[r][i] * J[c][i]; return s + (r === c ? lam * lam : 0); }));
    this.JJt = [0, 1, 2].flatMap(r => [0, 1, 2].map(c => M[r][c] - (r === c ? lam * lam : 0))); // position block, for the ellipsoid
    const y = solve(M, e), dq = new Float64Array(n);
    for (let i = 0; i < n; i++) for (let r = 0; r < m; r++) dq[i] += J[r][i] * y[r];
    // secondary task: obstacle repulsion on points along every link + gentle joint centring
    const d0 = new Float64Array(n); let minClr = Infinity;
    for (let i = 0; i < n; i++) d0[i] = -0.04 * this.q[i] / LIM;
    for (let l = 0; l < n; l++) for (const f of [0.5, 1]) {
      const a = P[l], b = P[l + 1], pt = [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f], rad = this.def.r;
      for (const o of this.obs) {
        const v = sub(pt, o.c), d = norm(v) - o.r - rad; minClr = Math.min(minClr, d);
        if (!this.opts.avoid || d > 0.12) continue;
        const push = (0.12 - d) * 1.2 / Math.max(norm(v), 1e-6), u = [v[0] * push, v[1] * push, v[2] * push], Jp = this.jac(l + 1, pt);
        for (let i = 0; i <= l; i++) d0[i] += Jp[0][i] * u[0] + Jp[1][i] * u[1] + Jp[2][i] * u[2];
      }
    }
    for (const o of this.obs) minClr = Math.min(minClr, norm(sub(P[n], o.c)) - o.r);
    // project d0 into the null space: d0 − J⁺(J d0)
    const Jd = J.map(row => { let s = 0; for (let i = 0; i < n; i++) s += row[i] * d0[i]; return s; }), z = solve(M, Jd);
    for (let i = 0; i < n; i++) { let s = 0; for (let r = 0; r < m; r++) s += J[r][i] * z[r]; dq[i] += d0[i] - s; }
    let mx = 0; for (let i = 0; i < n; i++) mx = Math.max(mx, Math.abs(dq[i])); const sc = mx > 0.12 ? 0.12 / mx : 1;
    for (let i = 0; i < n; i++) this.q[i] = Math.max(-LIM, Math.min(LIM, this.q[i] + dq[i] * sc));
    this.fk(); this.ikMs = performance.now() - t0; this.err = en; this.minClr = minClr;
    return en;
  }
  sync() {
    if (this.joints) this.joints.forEach((j, i) => { if (!j.baseCol) return; const hot = this.satJ && this.satJ[i]; j.heat = (j.heat || 0) + ((hot ? 1 : 0) - (j.heat || 0)) * 0.25; const c = j.baseCol.clone().lerp(new THREE.Color(0xec4899), j.heat); j.ring.material.color.copy(c); j.ring.material.emissive.copy(c); });
    const P = this.P, up = new THREE.Vector3(0, 1, 0);
    for (let i = 0; i < this.n; i++) {
      const a = new THREE.Vector3(...P[i]), b = new THREE.Vector3(...P[i + 1]), d = b.clone().sub(a), L = d.length(), j = this.joints[i], link = this.links[i];
      j.ball.position.copy(a); j.ring.position.copy(a);
      const ax = new THREE.Vector3(...this.A[i]); j.ring.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), ax);
      link.position.copy(a).addScaledVector(d, 0.5); link.scale.set(1, L, 1); link.quaternion.setFromUnitVectors(up, d.normalize());
      let near = Infinity; for (const o of this.obs) near = Math.min(near, new THREE.Vector3(...o.c).distanceTo(link.position) - o.r - this.def.r);
      link.material.color.setRGB(1, near < 0.02 ? 0.72 : 1, near < 0.02 ? 0.86 : 1); // blush pink when grazing an obstacle
    }
    const tip = new THREE.Vector3(...P[this.n]), prev = new THREE.Vector3(...P[this.n - 1]);
    if (this.opts.down && this.reach && this.opts.task !== 'pick') {
      const c = [P[1][0], P[1][1] - this.reach.hang, P[1][2]], t = this.target.position;
      this.reachMesh.position.set(...c); this.reachMesh.scale.setScalar(this.reach.arm); this.reachMesh.visible = true;
      this.outOfReach = Math.hypot(t.x - c[0], t.y - c[1], t.z - c[2]) > this.reach.arm;
      this.reachMesh.material.color.set(this.outOfReach ? 0xf472b6 : 0x7dd3fc);
    } else { this.reachMesh.visible = false; this.outOfReach = false; }
    this.hand.position.copy(tip); this.hand.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), tip.clone().sub(prev).normalize());
    // manipulability ellipsoid: axes = eigenvectors of JJᵀ, radii ∝ √eigenvalues
    if (this.JJt && this.opts.ellipsoid) {
      const { vals, vecs } = eigSym(this.JJt), s = vals.map(v => Math.sqrt(Math.max(v, 1e-6)) * 0.085), m = new THREE.Matrix4();
      m.set(vecs[0] * s[0], vecs[1] * s[1], vecs[2] * s[2], tip.x, vecs[3] * s[0], vecs[4] * s[1], vecs[5] * s[2], tip.y, vecs[6] * s[0], vecs[7] * s[1], vecs[8] * s[2], tip.z, 0, 0, 0, 1);
      this.ell.matrix.copy(m); this.ell.visible = true; this.manip = Math.sqrt(Math.max(0, vals[0] * vals[1] * vals[2]));
    } else this.ell.visible = false;
    if (this.opts.trail) {
      // time-ordered (a ring buffer drawn as one line would jump across where it wraps); only record once the
      // hand has caught the target, so the approach swing doesn't streak across the scene
      this.trailArr = this.trailArr && this.trailK ? this.trailArr : []; this.trailK = 1;
      if ((this.err ?? 1) < 0.02) { this.trailArr.push([tip.x, tip.y, tip.z]); if (this.trailArr.length > this.trailN) this.trailArr.shift(); }
      const cnt = this.trailArr.length, c = new THREE.Color(), rainbow = document.documentElement.dataset.theme === 'rainbow';
      for (let m = 0; m < cnt; m++) { const f = 1 - m / Math.max(1, cnt - 1); this.trailPos.set(this.trailArr[m], m * 3); c.setHSL(rainbow ? (0.55 + m / this.trailN * 0.95) % 1 : 0.56, 0.9, 0.5 + 0.42 * f); this.trailCol.set([c.r, c.g, c.b], m * 3); }
      this.trail.geometry.setDrawRange(0, cnt); this.trail.geometry.attributes.position.needsUpdate = true; this.trail.geometry.attributes.color.needsUpdate = true;
      if (cnt >= 2) { // the thick glowing ribbon (rebuilt each frame from the same points; fades toward the tail)
        const pos = this.trailPos.subarray(0, cnt * 3), col = this.trailCol.subarray(0, cnt * 3);
        if (this.fat.geometry) this.fat.geometry.dispose(); const g = new LineGeometry(); g.setPositions(pos); g.setColors(col); this.fat.geometry = g; this.fat.computeLineDistances(); this.fat.visible = true;
      } else this.fat.visible = false;
      this.trail.visible = false;
    } else { this.trail.visible = false; this.fat.visible = false; }
  }
  // traced shapes, all periodic in s (period 2π), placed in front of the base where every robot can reach
  eightAt(s) {
    const sh = this.opts.shape || 'eight', TAU = 2 * Math.PI;
    if (sh === 'trefoil') { const x = Math.sin(s) + 2 * Math.sin(2 * s), y = Math.cos(s) - 2 * Math.cos(2 * s), z = -Math.sin(3 * s); return [0.15 * x, 0.78 + 0.11 * y, 0.45 + 0.13 * z]; }
    if (sh === 'heart') { const x = 16 * Math.sin(s) ** 3, y = 13 * Math.cos(s) - 5 * Math.cos(2 * s) - 2 * Math.cos(3 * s) - Math.cos(4 * s); return [0.027 * x, 0.8 + 0.027 * y, 0.5]; }
    if (sh === 'star') { const u = ((s / TAU) % 1 + 1) % 1 * 10, i = Math.floor(u), f = u - i, v = k => { const a = Math.PI / 2 + k * Math.PI / 5, r = k % 2 ? 0.17 : 0.42; return [r * Math.cos(a), r * Math.sin(a)]; }, a = v(i), b = v(i + 1); return [a[0] + (b[0] - a[0]) * f, 0.8 + a[1] + (b[1] - a[1]) * f, 0.5]; }
    if (sh === 'spiral') { const u = ((s / TAU) % 1 + 1) % 1, h = u < 0.5 ? 2 * u : 2 - 2 * u, a = 6 * Math.PI * u, r = 0.32 - 0.18 * h; return [r * Math.cos(a), 0.45 + 0.6 * h, 0.5 + r * Math.sin(a)]; }
    if (sh === 'lissajous') return [0.45 * Math.sin(3 * s), 0.78 + 0.24 * Math.sin(2 * s + 0.5), 0.45 + 0.14 * Math.cos(s)];
    return [0.55 * Math.sin(s), 0.75 + 0.25 * Math.sin(2 * s), 0.38 + 0.28 * Math.cos(s)];
  }
  eightPts() { const k0 = this.opts.shape || 'eight'; if (this._e8k !== k0) { this._e8k = k0; this._e8 = Array.from({ length: 96 }, (_, k) => this.eightAt(k / 96 * 6.2832)); } return this._e8; }
  // switch shape: move any sphere that sits on the new curve, and draw the curve as a faint guide
  setShape(sh) {
    this.opts.shape = sh; const pts = this.eightPts();
    if (this.obs.some(o => pts.some(q => norm(sub(q, o.c)) < o.r + 0.1))) this.newObstacles();
    this.trailArr = []; this.drawGuide(); this.trackErr = []; }
  drawGuide() {
    if (this.guide) { this.scene.remove(this.guide); this.guide.geometry.dispose(); }
    const pos = []; for (let k = 0; k <= 400; k++) pos.push(...this.eightAt(k / 400 * 6.2832));
    const g = new LineGeometry(); g.setPositions(pos);
    this.guide = new Line2(g, new LineMaterial({ color: 0x7dd3fc, linewidth: 1.6, transparent: true, opacity: 0.45, dashed: true, dashSize: 0.02, gapSize: 0.014, depthWrite: false }));
    this.guide.computeLineDistances(); this.guide.material.resolution.set(this.host.clientWidth || 800, this.host.clientHeight || 600); this.guide.visible = this.opts.task === 'eight'; this.scene.add(this.guide);
  } // obstacles keep off the traced curve
  // ── joint-space motion planning ──
  // collision: every link is a capsule (segment + radius); obstacles are spheres; joints must stay above the floor
  collides(q) {
    const P = this.fk(q), rad = this.def.r * 1.15; // the drawn joint balls are 1.12 r
    for (let i = 1; i <= this.n; i++) if (P[i][1] < 0.03) return true;
    for (let i = 0; i < this.n; i++) {
      const a = P[i], b = P[i + 1], ab = sub(b, a), L2 = ab[0] ** 2 + ab[1] ** 2 + ab[2] ** 2;
      for (const o of this.obs) { const t = Math.max(0, Math.min(1, ((o.c[0] - a[0]) * ab[0] + (o.c[1] - a[1]) * ab[1] + (o.c[2] - a[2]) * ab[2]) / L2)); if (norm(sub(o.c, [a[0] + ab[0] * t, a[1] + ab[1] * t, a[2] + ab[2] * t])) < o.r + rad) return true; }
      if (this.pk) for (const pd of this.pk.peds) for (let j = 0; j <= 8; j++) { const x = a[0] + ab[0] * j / 8, y = a[1] + ab[1] * j / 8, z = a[2] + ab[2] * j / 8; if (y < pd.h + rad && Math.hypot(x - pd.x, z - pd.z) < pd.r + rad) return true; }
    }
    // a carried cube (pick and place): a 3.5 cm sphere one grip length past the hand tip must clear the spheres and the pedestals
    if (this.pk && this.pk.carry && !this.opts.noCubeCheck) {
      const tip = P[this.n], pr = P[this.n - 1], d = sub(tip, pr), L = norm(d), k = (this.grip() + 0.025) / L, c = [tip[0] + d[0] * k, tip[1] + d[1] * k, tip[2] + d[2] * k];
      if (c[1] < 0.035) return true;
      for (const o of this.obs) if (norm(sub(c, o.c)) < o.r + 0.035) return true;
      for (const pd of this.pk.peds) if (c[1] < pd.h + 0.02 && Math.hypot(c[0] - pd.x, c[2] - pd.z) < pd.r + 0.035) return true;
    }
    return false;
  }
  qdist(a, b) { let s = 0; for (let i = 0; i < this.n; i++) s += (a[i] - b[i]) ** 2; return Math.sqrt(s); }
  edgeFree(a, b) { const k = Math.ceil(this.qdist(a, b) / 0.02); for (let j = 1; j <= k; j++) { const t = j / k, q = a.map((x, i) => x + (b[i] - x) * t); if (this.collides(q)) return false; } return true; }
  // IK on a copy of the state: the goal configuration for a hand target, with null-space avoidance
  solveIK(target, q0) {
    const save = { q: this.q, P: this.P, A: this.A, tgt: this.target.position.clone() };
    this.q = Float64Array.from(q0); this.fk(); this.target.position.set(...target);
    for (let k = 0; k < 400; k++) if (this.ik() < 1e-3 && k > 60) break;
    const out = { q: Array.from(this.q), err: this.err };
    this.q = save.q; this.P = save.P; this.A = save.A; this.target.position.copy(save.tgt); this.fk();
    return out;
  }
  // RRT-Connect (Kuffner & LaValle 2000) in n-dimensional joint space, then random shortcutting
  rrtConnect(qs, qg, maxNodes = 6000) {
    const t0 = performance.now(), STEP = 0.18, n = this.n, T = [[{ q: qs, p: -1 }], [{ q: qg, p: -1 }]];
    const rand = () => Array.from({ length: n }, () => (this.rnd() * 2 - 1) * LIM);
    const nearest = (tr, q) => { let b = 0, bd = Infinity; for (let i = 0; i < tr.length; i++) { const d = this.qdist(tr[i].q, q); if (d < bd) { bd = d; b = i; } } return b; };
    const steer = (a, b) => { const d = this.qdist(a, b); if (d <= STEP) return b.slice(); return a.map((x, i) => x + (b[i] - x) * STEP / d); };
    const extend = (tr, q) => { const i = nearest(tr, q), nq = steer(tr[i].q, q); if (this.collides(nq) || !this.edgeFree(tr[i].q, nq)) return -1; tr.push({ q: nq, p: i }); return tr.length - 1; };
    let a = 0, joined = null;
    while (T[0].length + T[1].length < maxNodes) {
      const qr = this.rnd() < 0.1 ? T[1 - a][0].q : rand(), ia = extend(T[a], qr);
      if (ia >= 0) { // greedily connect the other tree towards the new node
        const qn = T[a][ia].q; let ib = -1;
        for (let g = 0; g < 200; g++) {
          const j = ib < 0 ? nearest(T[1 - a], qn) : ib, nq = steer(T[1 - a][j].q, qn);
          if (this.collides(nq) || !this.edgeFree(T[1 - a][j].q, nq)) break;
          T[1 - a].push({ q: nq, p: j }); ib = T[1 - a].length - 1;
          if (this.qdist(nq, qn) < 1e-6) { joined = a === 0 ? [ia, ib] : [ib, ia]; break; }
        }
        if (joined) break;
      }
      a = 1 - a;
    }
    const trace = (tr, i) => { const out = []; for (; i >= 0; i = tr[i].p) out.push(tr[i].q); return out; };
    let path = joined ? [...trace(T[0], joined[0]).reverse(), ...trace(T[1], joined[1])] : null;
    const raw = path ? this.pathLen(path) : 0;
    if (path) for (let k = 0; k < 150 && path.length > 2; k++) { const i = Math.floor(this.rnd() * (path.length - 2)), j = i + 2 + Math.floor(this.rnd() * (path.length - i - 2)); if (j < path.length && this.edgeFree(path[i], path[j])) path.splice(i + 1, j - i - 1); }
    return { path, trees: T, nodes: T[0].length + T[1].length, ms: performance.now() - t0, raw, len: path ? this.pathLen(path) : 0 };
  }
  pathLen(p) { let L = 0; for (let i = 1; i < p.length; i++) L += this.qdist(p[i - 1], p[i]); return L; }
  // pick a reachable, collision-free goal whose straight joint-space move from here collides, then plan
  planMotion(mode = 'target') {
    let qs = Array.from(this.q), pre = null;
    if (this.collides(qs)) { // the start grazes an obstacle: nudge out to the nearest clear pose first (growing random search)
      for (let k = 0; k < 400 && !pre; k++) { const sig = 0.03 + k * 0.002, q2 = qs.map(x => Math.max(-LIM, Math.min(LIM, x + (this.rnd() - .5) * 2 * sig))); if (!this.collides(q2)) pre = q2; }
      if (!pre) { this.planStats = { msg: 'start pose is stuck in an obstacle: move the start marker' }; return; }
      const from = qs; qs = pre; pre = from;
    }
    let goal = null, tries = 0;
    if (mode === 'target') {
      // goal = the pink target: try IK from the current pose and from perturbed seeds, keep the best collision-free fit
      const tgt = [this.target.position.x, this.target.position.y, this.target.position.z];
      let best = null;
      for (let k = 0; k < 40; k++) { const g = this.solveIK(tgt, k < 12 ? qs.map(x => x + (k ? (this.rnd() - .5) * 1.2 : 0)) : qs.map(() => (this.rnd() * 2 - 1) * LIM * 0.9)); if (g.err < 0.01 && !this.collides(g.q) && (!best || this.qdist(qs, g.q) < this.qdist(qs, best.q))) best = g; }
      if (!best) { this.planStats = { msg: this.obs.some(o => norm(sub(tgt, o.c)) < o.r + 0.02) ? 'target is inside an obstacle' : 'target unreachable without a collision' }; this.drawTrees([], null); return; }
      goal = { tgt, q: best.q, straightBlocked: !this.edgeFree(qs, best.q) }; tries = 40;
    }
    for (; tries < 40 && !goal; tries++) {
      const th = this.rnd() * 6.283, r = 0.35 + this.rnd() * 0.55, tgt = [Math.cos(th) * r, 0.2 + this.rnd() * 0.9, Math.sin(th) * r];
      if (!this.obs.every(o => norm(sub(tgt, o.c)) > o.r + 0.1)) continue;
      const g = this.solveIK(tgt, qs.map(x => x + (this.rnd() - .5) * 0.6)); if (g.err > 0.005 || this.collides(g.q)) continue;
      if (tries < 30 && this.edgeFree(qs, g.q)) continue; // prefer goals the straight move can't reach
      goal = { tgt, q: g.q, straightBlocked: !this.edgeFree(qs, g.q) };
    }
    if (!goal) { this.planStats = { msg: 'no collision-free goal found: try new obstacles' }; return; }
    this.target.position.set(...goal.tgt);
    const r = this.rrtConnect(qs, goal.q);
    this.planStats = { nodes: r.nodes, ms: r.ms, ok: !!r.path, len: r.len, raw: r.raw, straightBlocked: goal.straightBlocked, msg: r.path ? '' : 'RRT-Connect gave up (node budget)' };
    if (pre && r.path) { r.path.unshift(pre); this.planStats.nudged = true; }
    this.drawTrees(r.trees, r.path); this.drawGhost(goal.q);
    this.startMarker.position.set(...this.P[this.n]); this.holdStart = false;
    this.exec = r.path ? { path: r.path, k: 0, f: 0 } : null; this.trailArr = []; this.trailK = 1;
  }
  // ---------- pick and place ----------
  // the best collision-free IK solution for a hand target (closest to qs in joint space), or null
  ikGoal(tgt, qs, n = 30) {
    let best = null;
    for (let k = 0; k < n; k++) { const g = this.solveIK(tgt, k < 10 ? qs.map(x => x + (k ? (this.rnd() - .5) * 1.0 : 0)) : qs.map(() => (this.rnd() * 2 - 1) * LIM * 0.9)); if (g.err < 0.008 && !this.collides(g.q) && (!best || this.qdist(qs, g.q) < this.qdist(qs, best.q))) best = g; if (best && k >= 10) break; }
    return best ? best.q : null;
  }
  grip() { return this.def.r * 1.1; } // hand cone length past the tip
  setupPick() {
    this.clearPick(); this.opts.down = true;
    const pk = this.pk = { peds: [], stage: 'plan', placed: 0, fails: 0, planMs: 0, coll: 0, carry: false, wait: 0, cycleT: null, t0: this.t, grip: 1 };
    const g = new THREE.Group(); this.pickGroup = g; this.scene.add(g);
    pk.cube = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, 0.05), new THREE.MeshPhysicalMaterial({ color: 0xf472b6, emissive: 0xec4899, emissiveIntensity: 0.35, roughness: 0.25, clearcoat: 1 })); pk.cube.castShadow = true; g.add(pk.cube);
    // gripper fingers on the hand (local +Y is the pointing direction)
    if (!this.fingers) { this.fingers = [-1, 1].map(sg => { const f = new THREE.Mesh(new THREE.BoxGeometry(0.008, 0.045, 0.02), new THREE.MeshPhysicalMaterial({ color: 0x0b1220, roughness: 0.4, clearcoat: 1 })); f.userData.sg = sg; this.hand.add(f); return f; }); }
    this.fingers.forEach(f => f.visible = true);
    pk.from = this.newPedestal(null); pk.to = this.newPedestal(pk.from);
    if (!pk.from || !pk.to) { pk.stage = 'no room: try New obstacles'; return; }
    pk.cube.position.set(pk.from.x, pk.from.h + 0.025, pk.from.z);
    this.drawPeds();
  }
  clearPick() { if (this.pickGroup) { this.scene.remove(this.pickGroup); this.pickGroup.traverse(o => o.geometry?.dispose()); this.pickGroup = null; } this.pk = null; if (this.fingers) this.fingers.forEach(f => f.visible = false); }
  // a pedestal whose top the hand can reach from above, clear of the spheres, the base and the other pedestal
  newPedestal(other) {
    const pk = this.pk, keep = pk.peds.slice();
    for (let g = 0; g < 120; g++) {
      const th = this.rnd() * 6.283, rr = 0.42 + this.rnd() * 0.38, x = Math.cos(th) * rr, z = Math.sin(th) * rr, h = 0.12 + this.rnd() * 0.45, pd = { x, z, h, r: 0.045 };
      if (other && Math.hypot(x - other.x, z - other.z) < 0.45) continue;
      if (this.obs.some(o => Math.hypot(o.c[0] - x, o.c[2] - z) < o.r + 0.12 && o.c[1] - o.r < h + 0.3)) continue;
      pk.peds = keep.concat([pd]);
      const top = [x, h + 0.05 + this.grip(), z], pre = [x, top[1] + 0.13, z];
      const q1 = this.ikGoal(pre, Array.from(this.q), 14); const q2 = q1 && this.ikGoal(top, q1, 10);
      if (q1 && q2 && this.edgeFree(q1, q2)) { pk.peds = keep.concat([pd]); return pd; }
    }
    pk.peds = keep; return null;
  }
  drawPeds() {
    const g = this.pickGroup, pk = this.pk, rainbow = document.documentElement.dataset.theme === 'rainbow';
    g.children.filter(o => o.userData.ped).forEach(o => { g.remove(o); o.geometry.dispose(); });
    for (const [pd, isTo] of [[pk.from, false], [pk.to, true]]) {
      const col = isTo ? 0xec4899 : (rainbow ? 0xa78bfa : 0x38bdf8);
      const m = new THREE.Mesh(new THREE.CylinderGeometry(pd.r, pd.r * 1.15, pd.h, 28), new THREE.MeshPhysicalMaterial({ color: 0xe0f2fe, roughness: 0.1, transmission: 0.6, thickness: 0.2, transparent: true, opacity: 0.9, clearcoat: 1 }));
      m.position.set(pd.x, pd.h / 2, pd.z); m.castShadow = true; m.userData.ped = true; g.add(m);
      const ring = new THREE.Mesh(new THREE.TorusGeometry(pd.r * 1.35, 0.006, 8, 40), new THREE.MeshBasicMaterial({ color: col, toneMapped: false })); ring.rotation.x = Math.PI / 2; ring.position.set(pd.x, pd.h + 0.004, pd.z); ring.userData.ped = true; g.add(ring);
      if (isTo) { const pad = new THREE.Mesh(new THREE.CircleGeometry(pd.r * 1.3, 32), new THREE.MeshBasicMaterial({ color: col, transparent: true, opacity: 0.25, depthWrite: false })); pad.rotation.x = -Math.PI / 2; pad.position.set(pd.x, pd.h + 0.003, pd.z); pad.userData.ped = true; g.add(pad); }
    }
  }
  // queue one motion: a planned (RRT-Connect) move, or a short straight joint move (approach / retreat)
  moveTo(tgt, planned) {
    const pk = this.pk, qs = Array.from(this.q), qg = this.ikGoal(tgt, qs, planned ? 30 : 8);
    if (!qg) return false;
    if (!planned) { if (!this.edgeFree(qs, qg)) return false; this.exec = { path: [qs, qg], k: 0, f: 0, slow: true }; return true; }
    const r = this.rrtConnect(qs, qg); pk.planMs += r.ms; if (!r.path) return false;
    this.drawTrees(r.trees, r.path); this.exec = { path: r.path, k: 0, f: 0 }; return true;
  }
  tickPick(dt) {
    const pk = this.pk; if (!pk || !pk.from || !pk.to) return;
    const E = this.exec;
    if (E && E.k < E.path.length - 1) { // advance along the path (approach/retreat at a third of the speed)
      let move = (E.slow ? 0.55 : 1.6) * dt;
      while (move > 0 && E.k < E.path.length - 1) { const a = E.path[E.k], b = E.path[E.k + 1], L = this.qdist(a, b), left = L * (1 - E.f); if (move >= left) { move -= left; E.k++; E.f = 0; } else { E.f += move / L; move = 0; } }
      const a = E.path[E.k], b = E.path[Math.min(E.k + 1, E.path.length - 1)]; for (let i = 0; i < this.n; i++) this.q[i] = a[i] + (b[i] - a[i]) * E.f;
      this.fk(); if (this.collides(Array.from(this.q))) pk.coll++;
    } else if (pk.wait > 0) { pk.wait -= dt; }
    else {
      const top = pd => [pd.x, pd.h + 0.05 + this.grip(), pd.z], pre = pd => { const t = top(pd); return [t[0], t[1] + 0.13, t[2]]; };
      const next = { plan: () => this.moveTo(pre(pk.from), true) && 'descend', descend: () => this.moveTo(top(pk.from), false) && 'grip', grip: () => { pk.carry = true; pk.wait = 0.35; return 'lift'; },
        lift: () => this.moveTo(pre(pk.from), false) && 'carry', carry: () => this.moveTo(pre(pk.to), true) && 'lower', lower: () => this.moveTo(top(pk.to), false) && 'release',
        release: () => { const c = pk.cube.position; pk.relErr = Math.max(pk.relErr || 0, Math.hypot(c.x - pk.to.x, c.y - (pk.to.h + 0.025), c.z - pk.to.z)); pk.carry = false; pk.wait = 0.35; pk.cube.position.set(pk.to.x, pk.to.h + 0.025, pk.to.z); pk.cube.quaternion.identity(); return 'retreat'; },
        retreat: () => this.moveTo(pre(pk.to), false) && 'swap',
        swap: () => { pk.placed++; pk.cycleT = this.t - pk.t0; pk.t0 = this.t; const nt = this.newPedestal(pk.to); if (!nt) return 'no room for a new pad'; pk.from = pk.to; pk.to = nt; pk.peds = [pk.from, pk.to]; this.drawPeds(); return 'plan'; } }[pk.stage];
      if (next) { const st = next(); if (st) pk.stage = st; else { pk.fails++; if (pk.fails % 3 === 0) { const nt = this.newPedestal(pk.from); if (nt) { pk.to = nt; pk.peds = [pk.from, pk.to]; this.drawPeds(); } } } }
    }
    // gripper: open while approaching, closed while carrying; the cube rides in the fingers
    pk.grip += ((pk.carry ? 0 : 1) - pk.grip) * Math.min(1, dt * 10);
    if (this.fingers) this.fingers.forEach(f => f.position.set(f.userData.sg * (0.031 + 0.014 * pk.grip), this.grip() + 0.012, 0));
    if (pk.carry) { const P = this.P, tip = new THREE.Vector3(...P[this.n]), dir = tip.clone().sub(new THREE.Vector3(...P[this.n - 1])).normalize(); pk.cube.position.copy(tip).addScaledVector(dir, this.grip() + 0.025); pk.cube.quaternion.copy(this.hand.quaternion); }
    this.target.position.copy(pk.cube.position); this.target.visible = false;
  }
  drawGhost(q) {
    if (this.ghost) { this.scene.remove(this.ghost); this.ghost.traverse(o => o.geometry?.dispose()); }
    const P = this.fk(q), g = this.ghost = new THREE.Group(), mat = new THREE.MeshBasicMaterial({ color: 0xec4899, transparent: true, opacity: 0.18, depthWrite: false }), up = new THREE.Vector3(0, 1, 0);
    for (let i = 0; i < this.n; i++) {
      const a = new THREE.Vector3(...P[i]), b = new THREE.Vector3(...P[i + 1]), d = b.clone().sub(a), L = d.length(); if (L < 1e-4) continue;
      const m = new THREE.Mesh(new THREE.CylinderGeometry(this.def.r * 0.8, this.def.r * 0.8, L, 14), mat); m.position.copy(a).addScaledVector(d, 0.5); m.quaternion.setFromUnitVectors(up, d.normalize()); g.add(m);
      const j = new THREE.Mesh(new THREE.SphereGeometry(this.def.r * 1.0, 14, 10), mat); j.position.copy(b); g.add(j);
    }
    this.scene.add(g); this.fk();
  }
  drawTrees(T, path) {
    if (this.treeObj) { this.scene.remove(this.treeObj); this.treeObj.traverse(o => o.geometry?.dispose()); }
    this.treeObj = new THREE.Group();
    T.forEach((tr, w) => {
      const pos = new Float32Array(tr.length * 6); let m = 0; const hand = tr.map(nd => this.fk(nd.q)[this.n]);
      for (let i = 1; i < tr.length; i++) { pos.set(hand[tr[i].p], m); pos.set(hand[i], m + 3); m += 6; }
      const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(pos.subarray(0, m), 3));
      this.treeObj.add(new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: w ? 0xd946ef : 0x0ea5e9, transparent: true, opacity: 0.35 })));
    });
    if (path) { // the smoothed path, densified, as a tube through the hand positions
      const pts = []; for (let i = 1; i < path.length; i++) { const a = path[i - 1], b = path[i], k = Math.max(2, Math.ceil(this.qdist(a, b) / 0.05)); for (let j = 0; j < k; j++) pts.push(new THREE.Vector3(...this.fk(a.map((x, d) => x + (b[d] - x) * j / k))[this.n])); }
      pts.push(new THREE.Vector3(...this.fk(path[path.length - 1])[this.n]));
      const tube = new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(pts), Math.min(600, pts.length * 2), 0.006, 8), new THREE.MeshBasicMaterial({ color: 0x0284c7, toneMapped: false }));
      this.treeObj.add(tube);
    }
    this.scene.add(this.treeObj); this.fk();
  }
  grab(obj) {
    this.tc.attach(obj); const h = this.tc.getHelper ? this.tc.getHelper() : this.tc;
    const on = obj !== this.target || this.opts.task === 'follow' || this.opts.task === 'plan'; h.visible = on; this.tc.enabled = on;
    if (obj === this.startMarker) { this.exec = null; this.holdStart = true; }
    this.obsGroup.children.forEach(o => { if (o.userData.k != null) o.material.emissiveIntensity = o === obj ? 0.5 : 0; });
  }
  setTask(t) {
    if (t !== 'pick' && this.pk) { this.clearPick(); this.opts.down = this.userDown ?? false; this.target.visible = true; }
    if (t === 'pick' && !this.pk) { this.userDown = this.opts.down; }
    if (this.treeObj && t !== 'plan') { this.scene.remove(this.treeObj); this.treeObj = null; } this.exec = null; this.opts.task = t; this.trailK = 0; const h = this.tc.getHelper ? this.tc.getHelper() : this.tc; h.visible = t === 'follow'; this.tc.enabled = t === 'follow'; if (t === 'reach') this.nextReach();
    this.startMarker.visible = t === 'plan'; if (this.ghost) this.ghost.visible = t === 'plan';
    if (t === 'plan') { this.startMarker.position.set(...this.P[this.n]); this.holdStart = false; this.grab(this.target); }
    if (t === 'pick') this.setupPick();
    if (!this.guide) this.drawGuide(); this.guide.visible = t === 'eight'; this.trackErr = []; }
  nextReach() { for (let g = 0; g < 80; g++) { const th = this.rnd() * 6.283, r = 0.3 + this.rnd() * 0.6, p = [Math.cos(th) * r, 0.15 + this.rnd() * 1.0, Math.sin(th) * r]; if (this.obs.every(o => norm(sub(p, o.c)) > o.r + 0.08) && norm(p) < this.def.len.reduce((a, b) => a + b) * 0.85) { this.target.position.set(...p); this.reachT = 0; return; } } }
  tick(dt) {
    this.t += dt;
    if (this.opts.task === 'eight') { this.target.position.set(...this.eightAt(this.t * 0.7)); if (this.t > 3 && this.err != null) { (this.trackErr ||= []).push(this.err); if (this.trackErr.length > 1800) this.trackErr.shift(); } }
    if (this.opts.task === 'reach' && ((this.err ?? 1) < 0.01 || (this.reachT = (this.reachT || 0) + dt) > 4)) { this.reached = (this.reached || 0) + ((this.err ?? 1) < 0.01 ? 1 : 0); this.nextReach(); }
    if (this.opts.task === 'pick') { this.tickPick(dt); this.sync(); return; }
    if (this.opts.task === 'plan') { // execute the planned joint path at a fixed joint speed, then hold
      const E = this.exec;
      if (E && E.k < E.path.length - 1) {
        let move = 1.6 * dt;
        while (move > 0 && E.k < E.path.length - 1) { const a = E.path[E.k], b = E.path[E.k + 1], L = this.qdist(a, b), left = L * (1 - E.f); if (move >= left) { move -= left; E.k++; E.f = 0; } else { E.f += move / L; move = 0; } }
        const a = E.path[E.k], b = E.path[Math.min(E.k + 1, E.path.length - 1)]; for (let i = 0; i < this.n; i++) this.q[i] = a[i] + (b[i] - a[i]) * E.f;
        this.fk(); this.err = norm(sub([this.target.position.x, this.target.position.y, this.target.position.z], this.P[this.n]));
        let mc = Infinity; for (let l = 0; l < this.n; l++) for (const o of this.obs) { const a2 = this.P[l], b2 = this.P[l + 1], m = [(a2[0] + b2[0]) / 2, (a2[1] + b2[1]) / 2, (a2[2] + b2[2]) / 2]; mc = Math.min(mc, norm(sub(m, o.c)) - o.r - this.def.r); } this.minClr = mc;
        const J = this.jac(); this.JJt = [0, 1, 2].flatMap(r => [0, 1, 2].map(c => { let s = 0; for (let i = 0; i < this.n; i++) s += J[r][i] * J[c][i]; return s; }));
      }
      else if (this.holdStart) { for (let k = 0; k < 4; k++) this.ik(this.startMarker.position); }
      else if (E && this.tc.object !== this.startMarker) this.startMarker.position.set(...this.P[this.n]);
      this.sync(); return;
    }
    if (this.opts.dyn && this.opts.dyn !== 'off') { this.tickDyn(dt); if (this.opts.task === 'eight' && this.t > 3) { (this.lagLog ||= []).push(this.lagErr); if (this.lagLog.length > 1800) this.lagLog.shift(); } this.sync(); return; }
    this.qa = null;
    const q0 = Float64Array.from(this.q);
    for (let k = 0; k < 4; k++) this.ik();
    this.limitJoints(q0, dt);
    this.sync();
  }
  // ── Rigid-body dynamics ──────────────────────────────────────────
  // Each link is a uniform rod from joint i to joint i+1 (mass 8 kg/m + 0.3 kg of motor, radius as drawn).
  // kin(q): joint origins p, world joint axes a, world link rotations R (pure: doesn't touch this.P).
  kin(q) {
    const p = [[0, 0.08, 0]], a = [], Rs = []; let R = [1, 0, 0, 0, 1, 0, 0, 0, 1];
    for (let i = 0; i < this.n; i++) { a.push(mv(R, this.def.axes[i])); R = mul(R, rot(this.def.axes[i], q[i])); Rs.push(R); const d = mv(R, [0, this.def.len[i], 0]), o = p[i]; p.push([o[0] + d[0], o[1] + d[1], o[2] + d[2]]); }
    return { p, a, R: Rs };
  }
  linkProps() {
    if (this._lp && this._lp.robot === this.robot) return this._lp;
    const m = [], Il = [];
    for (let i = 0; i < this.n; i++) { const L = this.def.len[i], r = this.def.r * (1 - 0.35 * i / this.n) * 0.85, mi = 8 * L + 0.3; m.push(mi); const perp = mi * (3 * r * r + L * L) / 12; Il.push([perp, mi * r * r / 2, perp]); }
    // motor torque limit: 5× the worst gravity load the joint can ever hold (everything beyond it stretched out sideways)
    const tmax = m.map((_, i) => { let s = 0, reach = 0; for (let k = i; k < this.n; k++) { s += m[k] * 9.81 * (reach + this.def.len[k] / 2); reach += this.def.len[k]; } return 5 * s + 2; });
    return (this._lp = { robot: this.robot, m, Il, tmax });
  }
  // Recursive Newton–Euler in the world frame. Returns joint torques τ = M(q)·qdd + C(q, qd)·qd + g(q) (g only if grav).
  rnea(K, qd, qdd, grav = true) {
    const n = this.n, { m, Il } = this.linkProps(), { p, a, R } = K, add = (u, v) => [u[0] + v[0], u[1] + v[1], u[2] + v[2]], sc = (u, k) => [u[0] * k, u[1] * k, u[2] * k];
    if (!K.Iw) K.Iw = R.map((Rm, i) => { const d = Il[i], o = new Array(9); for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) o[r * 3 + c] = Rm[r * 3] * d[0] * Rm[c * 3] + Rm[r * 3 + 1] * d[1] * Rm[c * 3 + 1] + Rm[r * 3 + 2] * d[2] * Rm[c * 3 + 2]; return o; });
    let w = [0, 0, 0], wd = [0, 0, 0], ap = grav ? [0, 9.81, 0] : [0, 0, 0];      // base "accelerates up" at g = gravity on every link
    const F = [], N = [], C = [];
    for (let i = 0; i < n; i++) {
      if (i) { const d = sub(p[i], p[i - 1]); ap = add(ap, add(cross(wd, d), cross(w, cross(w, d)))); }   // joint i origin rides on link i−1
      const wNew = add(w, sc(a[i], qd[i])); wd = add(add(wd, sc(a[i], qdd[i])), cross(w, sc(a[i], qd[i]))); w = wNew;
      const c = [(p[i][0] + p[i + 1][0]) / 2, (p[i][1] + p[i + 1][1]) / 2, (p[i][2] + p[i + 1][2]) / 2], r = sub(c, p[i]);
      const ac = add(ap, add(cross(wd, r), cross(w, cross(w, r))));
      // world inertia I = R·diag(Il)·Rᵀ, built once per pose and cached on K (the mass matrix calls this n times per pose)
      const I = K.Iw[i];
      F.push(sc(ac, m[i])); N.push(add(mv(I, wd), cross(w, mv(I, w)))); C.push(r);
    }
    const tau = new Float64Array(n); let f = [0, 0, 0], nn = [0, 0, 0];
    for (let i = n - 1; i >= 0; i--) {
      const fi = add(F[i], f), ni = add(add(add(N[i], nn), cross(C[i], F[i])), cross(sub(p[i + 1], p[i]), f));
      tau[i] = dot(a[i], ni); f = fi; nn = ni;
    }
    return tau;
  }
  massMatrix(K) { const n = this.n, z = new Float64Array(n), M = []; for (let j = 0; j < n; j++) { const e = new Float64Array(n); e[j] = 1; M.push(Array.from(this.rnea(K, z, e, false))); } return M.map((_, i) => M.map(col => col[i])); }
  energy(q, qd) { const K = this.kin(q), M = this.massMatrix(K), { m } = this.linkProps(); let ke = 0, pe = 0; for (let i = 0; i < this.n; i++) { for (let j = 0; j < this.n; j++) ke += 0.5 * qd[i] * M[i][j] * qd[j]; pe += m[i] * 9.81 * (K.p[i][1] + K.p[i + 1][1]) / 2; } return ke + pe; }
  // Torque-controlled arm. IK moves the *desired* pose (qDes) toward the target as before; the real joints (qa, va)
  // obey M·qdd + h = τ, integrated with 8 substeps per frame (semi-implicit Euler), with a little viscous joint friction.
  //   pd  : τ = M(q)·(ωn²·e + 2ωn·ė)                 (inertia-shaped PD, no model terms)
  //   pdg : τ = M(q)·(ωn²·e + 2ωn·ė) + g(q)          (+ gravity compensation)
  //   ct  : τ = M(q)·(qdd_des + ωn²·e + 2ωn·ė) + h(q, qd)   (computed torque: cancels all the dynamics)
  tickDyn(dt) {
    const n = this.n, ctl = this.opts.dyn, wn = 14, bF = 0.4;   // bF: gearbox viscous friction, N·m·s/rad
    if (!this.qa || this.qa.length !== n || this.dynRobot !== this.robot) { this.dynRobot = this.robot; this.qa = Float64Array.from(this.q); this.va = new Float64Array(n); this.qDes = Float64Array.from(this.q); this.vDes = new Float64Array(n); this.aDes = new Float64Array(n); this.tauLog = []; }
    // desired motion: IK from the previous desired pose
    this.q.set(this.qDes); this.fk(); for (let k = 0; k < 4; k++) this.ik();
    // the desired pose follows the IK answer through a trapezoidal profile per joint: speed ≤ 1 rad/s, acceleration ≤ 4 rad/s²,
    // braking in time (v ≤ √(2·a·distance)). A step in desired velocity on every joint at once would ask the base motor for
    // more than its torque limit, and once the base saturates the light chain beyond it flails.
    const vMaxD = 1, aMaxD = 4;
    for (let i = 0; i < n; i++) {
      const d = this.q[i] - this.qDes[i], vt = Math.sign(d) * Math.min(vMaxD, Math.sqrt(2 * aMaxD * Math.abs(d)), Math.abs(d) / dt);
      const v = this.vDes[i] + Math.max(-aMaxD * dt, Math.min(aMaxD * dt, vt - this.vDes[i]));
      this.aDes[i] = (v - this.vDes[i]) / dt; this.vDes[i] = v; this.q[i] = this.qDes[i] + v * dt;
    }
    this.fk();
    this.qDes.set(this.q); const handDes = this.P[n].slice();
    const sub8 = 16, h = dt / sub8; let tauPeak = 0, tauG = 0; const tau = new Float64Array(n);
    for (let s8 = 0; s8 < sub8; s8++) {
      // the mass matrix changes slowly: rebuild it every 4th substep; velocity and gravity terms every substep
      const K = this.kin(this.qa), z = new Float64Array(n); if (s8 % 4 === 0) this._M = this.massMatrix(K); const M = this._M, bias = this.rnea(K, this.va, z, true), g = ctl === 'pdg' || s8 === 0 ? this.rnea(K, z, z, true) : null;
      // all three share the same inertia-shaped feedback M·(ωn²·e + 2ωn·ė), so they differ only in the model terms they add:
      // pd nothing, pdg gravity, ct gravity + Coriolis/centrifugal + the desired acceleration (feed-forward)
      const u = Array.from({ length: n }, (_, i) => (ctl === 'ct' ? this.aDes[i] : 0) + wn * wn * (this.qDes[i] - this.qa[i]) + 2 * wn * (this.vDes[i] - this.va[i]));
      for (let i = 0; i < n; i++) { let sm = ctl === 'ct' ? bias[i] : ctl === 'pdg' ? g[i] : 0; for (let j = 0; j < n; j++) sm += M[i][j] * u[j]; tau[i] = sm; }
      const { tmax } = this.linkProps(); let satN = 0; for (let i = 0; i < n; i++) { if (Math.abs(tau[i]) > tmax[i]) { tau[i] = Math.sign(tau[i]) * tmax[i]; satN++; } } this.tauSat = (this.tauSat || 0) * 0.98 + (satN ? 0.02 : 0);
      // joint friction is integrated implicitly, (M + h·B)·qdd = τ − h(q, qd) − B·qd: the light tip joints have so little
      // inertia that explicit friction damping would be faster than the time step and blow up
      const Mh = M.map((row, i) => row.map((v, j) => i === j ? v + h * bF : v)), rhs = Array.from({ length: n }, (_, i) => tau[i] - bias[i] - bF * this.va[i]), qdd = solve(Mh, rhs);
      for (let i = 0; i < n; i++) { this.va[i] = Math.max(-30, Math.min(30, this.va[i] + qdd[i] * h)); this.qa[i] += this.va[i] * h; tauPeak = Math.max(tauPeak, Math.abs(tau[i])); }
      if (g) tauG = Math.max(tauG, ...Array.from(g, Math.abs));
    }
    this.tauNow = Float64Array.from(tau); this.tauPeak = tauPeak; this.tauG = tauG;
    this.q.set(this.qa); this.fk(); const t = this.target.position; this.err = norm(sub([t.x, t.y, t.z], this.P[n])); this.lagErr = norm(sub(handDes, this.P[n]));
  }
  // joint motors: IK gives where each joint should be; with a speed limit the joint gets there at most vmax rad/s,
  // with acceleration ≤ 8·vmax rad/s² and braking in time (v ≤ √(2·a·distance)), so fast or cornering targets lag
  limitJoints(q0, dt) {
    const vm = this.opts.vmax; if (!vm || dt <= 0) { this.satShare = 0; this.satJ = null; return; }
    const n = this.n, am = vm * 8; if (!this.qd || this.qd.length !== n) this.qd = new Float64Array(n);
    let sat = 0;
    for (let i = 0; i < n; i++) {
      const dq = this.q[i] - q0[i], vb = Math.sqrt(2 * am * Math.abs(dq)), vdes = Math.sign(dq) * Math.min(vm, vb, Math.abs(dq) / dt);
      const dv = Math.max(-am * dt, Math.min(am * dt, vdes - this.qd[i])); this.qd[i] += dv; this.q[i] = q0[i] + this.qd[i] * dt;
      const at = Math.abs(this.qd[i]) > vm * 0.98; if (at) sat++; (this.satJ ||= [])[i] = at;
    }
    this.satShare = sat / n;
    this.fk(); const t = this.target.position; this.err = norm(sub([t.x, t.y, t.z], this.P[n]));
  }
  resize() { const w = this.host.clientWidth, h = this.host.clientHeight; if (!w || !h) return; this.renderer.setSize(w, h); this.fat?.material.resolution.set(w, h); this.guide?.material.resolution.set(w, h); this.cam.aspect = w / h; this.cam.updateProjectionMatrix(); }
  frame(dt) { this.tick(dt); this.orbit.update(); this.renderer.render(this.scene, this.cam); }
  stats() { const te = this.trackErr || [], lg = this.lagLog || []; this.dynStats = this.opts.dyn && this.opts.dyn !== 'off' ? { ctl: this.opts.dyn, lag: this.lagErr, lagRms: lg.length ? Math.sqrt(lg.reduce((a, e) => a + e * e, 0) / lg.length) : null, tauPeak: this.tauPeak, tauG: this.tauG, tau: this.tauNow, tmax: this.linkProps().tmax, sat: this.tauSat || 0 } : null; return { dyn: this.dynStats, vmax: this.opts.vmax || 0, sat: this.satShare || 0, shape: this.opts.shape || 'eight', track: te.length ? { rms: Math.sqrt(te.reduce((a, e) => a + e * e, 0) / te.length), max: Math.max(...te) } : null, pick: this.pk ? { stage: this.pk.stage, placed: this.pk.placed, fails: this.pk.fails, planMs: this.pk.planMs, coll: this.pk.coll, relErr: this.pk.relErr, cycle: this.pk.cycleT } : null, holdStart: !!this.holdStart, out: this.outOfReach, reach: this.reach, ori: this.oriErr, plan: this.planStats, n: this.n, name: this.def.name, err: this.err, manip: this.manip, clr: this.minClr, ms: this.ikMs, q: Array.from(this.q), reached: this.reached || 0 }; }
}
