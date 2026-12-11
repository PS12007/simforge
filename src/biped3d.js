// Biped walking by ZMP preview control (Kajita et al. 2003).
// · The body is a linear inverted pendulum: the centre of mass (CoM) moves at a constant height z_c, so the zero-moment
//   point (ZMP, where the ground reaction acts) is p = c − (z_c/g)·c̈. Walking is stable while p stays inside the
//   support polygon (one foot, or the hull of both).
// · Footsteps are planned online toward the goal; they define a reference ZMP: piecewise linear, at the stance foot during
//   single support and sliding to the next foot during double support.
// · The CoM is a cart-table model (state c, ċ, c̈; input jerk) driven by an optimal LQ servo that also looks 1.6 s
//   ahead at the reference ZMP (the preview gains). Looking ahead is what lets the body start leaning before the step.
// · 12 leg joints (hip yaw-roll-pitch, knee, ankle pitch-roll per leg) are solved in closed form from pelvis and feet;
//   4 arm joints swing against the legs. The motion is kinematic: it shows where the ZMP is, not a full dynamics sim.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const V = (x = 0, y = 0, z = 0) => new THREE.Vector3(x, y, z), G = 9.81, DT = 0.01, NPREV = 160;
const THIGH = 0.26, SHIN = 0.26, ANKLE = 0.055, HIPW = 0.075, HIPDROP = 0.06, FOOT_L = 0.15, FOOT_W = 0.075;
const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));

// small dense helpers for the 4×4 Riccati iteration
const mm = (A, B) => A.map(r => B[0].map((_, j) => r.reduce((s, v, k) => s + v * B[k][j], 0)));
const tr = A => A[0].map((_, j) => A.map(r => r[j]));
const add = (A, B) => A.map((r, i) => r.map((v, j) => v + B[i][j]));
const sub = (A, B) => A.map((r, i) => r.map((v, j) => v - B[i][j]));
const sc = (A, k) => A.map(r => r.map(v => v * k));

// preview-servo gains for CoM height zc (Katayama's augmented system: [Σ ZMP error; c, ċ, c̈])
export function previewGains(zc, Qe = 1, R = 1e-6, N = NPREV) {
  const A = [[1, DT, DT * DT / 2], [0, 1, DT], [0, 0, 1]], B = [[DT ** 3 / 6], [DT * DT / 2], [DT]], C = [[1, 0, -zc / G]];
  const CA = mm(C, A), CB = mm(C, B)[0][0];
  const At = [[1, ...CA[0]], ...A.map(r => [0, ...r])], Bt = [[CB], ...B], Q = [[Qe, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]], It = [[1], [0], [0], [0]];
  let P = Q.map(r => r.slice());
  for (let k = 0; k < 4000; k++) {
    const PB = mm(P, Bt), s = R + mm(tr(Bt), PB)[0][0], Pn = add(sub(mm(mm(tr(At), P), At), sc(mm(mm(tr(At), PB), mm(tr(PB), At)), 1 / s)), Q);
    let d = 0; for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) d = Math.max(d, Math.abs(Pn[i][j] - P[i][j])); P = Pn; if (d < 1e-13) break;
  }
  const s = R + mm(tr(Bt), mm(P, Bt))[0][0], K = sc(mm(tr(Bt), mm(P, At)), 1 / s)[0], Ac = sub(At, mm(Bt, [K]));
  // Gd(1) = −Ks; X(1) = −Acᵀ·P·Ĩ; Gd(j) = Bᵀ·X(j−1)/s, X(j) = Acᵀ·X(j−1)
  const Gd = [-K[0]], AcT = tr(Ac); let X = sc(mm(mm(AcT, P), It), -1);
  for (let j = 2; j <= N; j++) { Gd.push(mm(tr(Bt), X)[0][0] / s); X = mm(AcT, X); }
  return { Ks: K[0], Kx: K.slice(1), Gd, zc };
}

export class Biped3D {
  constructor(host, hooks = {}) {
    this.host = host; this.hooks = hooks; this.rainbow = document.documentElement.dataset.theme === 'rainbow';
    this.opts = { stepLen: 0.13, T: 0.7, ds: 0.2, zc: 0.62, preview: true, trails: true, clamp: true, recover: true };
    const R = this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    R.setPixelRatio(Math.min(2, devicePixelRatio)); R.shadowMap.enabled = true; R.shadowMap.type = THREE.PCFSoftShadowMap; R.toneMapping = THREE.ACESFilmicToneMapping;
    host.appendChild(R.domElement);
    const S = this.scene = new THREE.Scene();
    this.cam = new THREE.PerspectiveCamera(36, 1, 0.02, 60); this.cam.position.set(2.1, 1.35, 2.3);
    this.orbit = new OrbitControls(this.cam, R.domElement); this.orbit.target.set(0.3, 0.42, 0); this.orbit.enableDamping = true; this.orbit.maxPolarAngle = Math.PI * 0.49;
    S.add(new THREE.HemisphereLight(0xffffff, 0xcfe3f5, 1.4));
    const sun = this.sun = new THREE.DirectionalLight(0xffffff, 2.3); sun.position.set(1.5, 4, 1); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -1.2, right: 1.2, top: 1.2, bottom: -1.2, near: 0.5, far: 10 }); sun.shadow.bias = -0.0004; S.add(sun, sun.target);
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(60, 60), new THREE.ShadowMaterial({ opacity: 0.16 })); floor.rotation.x = -Math.PI / 2; floor.receiveShadow = true; S.add(floor); this.floor = floor;
    const grid = new THREE.GridHelper(60, 300, 0x7dd3fc, 0xd6e6f5); grid.material.transparent = true; grid.material.opacity = 0.45; S.add(grid);
    this.accent = this.rainbow ? 0xc084fc : 0x38bdf8;
    this.buildRobot();
    // ground overlays: support polygon, ZMP, CoM projection, reference ZMP ahead, footprints, goal
    const lineMat = c => new THREE.LineBasicMaterial({ color: c, transparent: true, opacity: 0.95 });
    this.poly = new THREE.LineLoop(new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array(16 * 3), 3)), lineMat(0x0ea5e9)); this.poly.frustumCulled = false; S.add(this.poly);
    this.zmpDot = new THREE.Mesh(new THREE.CircleGeometry(0.014, 24), new THREE.MeshBasicMaterial({ color: 0xec4899, toneMapped: false })); this.zmpDot.rotation.x = -Math.PI / 2; S.add(this.zmpDot);
    this.comDot = new THREE.Mesh(new THREE.RingGeometry(0.012, 0.02, 24), new THREE.MeshBasicMaterial({ color: 0x0284c7, side: THREE.DoubleSide })); this.comDot.rotation.x = -Math.PI / 2; S.add(this.comDot);
    this.comLine = new THREE.Line(new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array(6), 3)), new THREE.LineDashedMaterial({ color: 0x0284c7, dashSize: 0.02, gapSize: 0.015 })); this.comLine.frustumCulled = false; S.add(this.comLine);
    this.refN = NPREV; this.refLine = new THREE.Line(new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array(this.refN * 3), 3)), lineMat(0xec4899)); this.refLine.material.opacity = 0.55; this.refLine.frustumCulled = false; S.add(this.refLine);
    this.pathN = 900; this.pathPos = new Float32Array(this.pathN * 3 * 2);
    this.zTrail = new THREE.Line(new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array(this.pathN * 3), 3)), lineMat(0xec4899)); this.zTrail.material.opacity = 0.35; this.zTrail.frustumCulled = false; S.add(this.zTrail);
    this.cTrail = new THREE.Line(new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array(this.pathN * 3), 3)), lineMat(0x0284c7)); this.cTrail.material.opacity = 0.6; this.cTrail.frustumCulled = false; S.add(this.cTrail);
    this.printN = 200; this.prints = new THREE.InstancedMesh(new THREE.PlaneGeometry(FOOT_L, FOOT_W), new THREE.MeshBasicMaterial({ color: this.rainbow ? 0x8b5cf6 : 0x0ea5e9, transparent: true, opacity: 0.16, depthWrite: false }), this.printN);
    this.prints.frustumCulled = false; this.prints.count = 0; S.add(this.prints); this._o = new THREE.Object3D();
    this.goal = new THREE.Group(); { const ring = new THREE.Mesh(new THREE.TorusGeometry(0.07, 0.008, 10, 40), new THREE.MeshBasicMaterial({ color: 0xec4899, toneMapped: false })); ring.rotation.x = Math.PI / 2; ring.position.y = 0.004; this.goal.add(ring);
      const pin = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.004, 0.25, 8), new THREE.MeshBasicMaterial({ color: 0xec4899 })); pin.position.y = 0.125; this.goal.add(pin); } this.goal.visible = false; S.add(this.goal);
    // click the floor to walk there
    const ray = new THREE.Raycaster(), ptr = new THREE.Vector2(), plane = new THREE.Plane(V(0, 1, 0), 0), hit = V(); let down = null;
    R.domElement.addEventListener('pointerdown', e => { down = [e.clientX, e.clientY]; });
    R.domElement.addEventListener('pointerup', e => {
      if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4) return;
      const r = R.domElement.getBoundingClientRect(); ptr.set((e.clientX - r.left) / r.width * 2 - 1, -(e.clientY - r.top) / r.height * 2 + 1); ray.setFromCamera(ptr, this.cam);
      if (ray.ray.intersectPlane(plane, hit)) this.setGoal(hit.x, hit.z);
    });
    this.reset();
    this.ro = new ResizeObserver(() => this.resize()); this.ro.observe(host); this.resize();
  }
  buildRobot() {
    const S = this.scene, white = new THREE.MeshStandardMaterial({ color: 0xf8fbff, roughness: 0.3, metalness: 0.08 }), grey = new THREE.MeshStandardMaterial({ color: 0xcbd5e1, roughness: 0.35, metalness: 0.2 });
    const led = () => new THREE.MeshStandardMaterial({ color: 0xffffff, emissive: this.accent, emissiveIntensity: 1.4, toneMapped: false }), shadow = m => { m.castShadow = true; return m; };
    const pel = this.pelvis = new THREE.Group(); S.add(pel);
    const hips = shadow(new THREE.Mesh(new THREE.CapsuleGeometry(0.05, 0.1, 6, 16), white)); hips.rotation.x = Math.PI / 2; hips.position.y = -0.02; pel.add(hips);
    const torso = shadow(new THREE.Mesh(new THREE.CapsuleGeometry(0.075, 0.13, 8, 20), white)); torso.position.y = 0.15; torso.scale.set(0.85, 1, 1.15); pel.add(torso);
    const chest = new THREE.Mesh(new THREE.TorusGeometry(0.075, 0.006, 8, 40), led()); chest.rotation.y = Math.PI / 2; chest.position.set(0.0, 0.17, 0); chest.scale.set(1, 1.1, 1.0); chest.rotation.x = Math.PI / 2; pel.add(chest);
    const head = shadow(new THREE.Mesh(new THREE.SphereGeometry(0.058, 28, 20), white)); head.position.y = 0.34; head.scale.set(1, 0.92, 1); pel.add(head);
    const visor = new THREE.Mesh(new THREE.CapsuleGeometry(0.018, 0.05, 4, 12), led()); visor.rotation.x = Math.PI / 2; visor.position.set(0.05, 0.345, 0); pel.add(visor);
    // legs: yaw → roll → pitch at the hip, knee pitch, ankle pitch → roll, then the foot (local x forward, y up, z left)
    this.legs = [-1, 1].map(side => {
      const hy = new THREE.Group(); hy.position.set(0, -HIPDROP, side * HIPW); pel.add(hy);
      const hr = new THREE.Group(); hy.add(hr); const hp = new THREE.Group(); hr.add(hp);
      const jball = shadow(new THREE.Mesh(new THREE.SphereGeometry(0.036, 18, 12), grey)); hp.add(jball);
      const thigh = shadow(new THREE.Mesh(new THREE.CapsuleGeometry(0.032, THIGH - 0.07, 6, 16), white)); thigh.position.y = -THIGH / 2; hp.add(thigh);
      const kn = new THREE.Group(); kn.position.y = -THIGH; hp.add(kn);
      const kring = new THREE.Mesh(new THREE.TorusGeometry(0.03, 0.006, 8, 24), led()); kn.add(kring);
      const shin = shadow(new THREE.Mesh(new THREE.CapsuleGeometry(0.028, SHIN - 0.07, 6, 16), white)); shin.position.y = -SHIN / 2; kn.add(shin);
      const ap = new THREE.Group(); ap.position.y = -SHIN; kn.add(ap); const ar = new THREE.Group(); ap.add(ar);
      const aball = shadow(new THREE.Mesh(new THREE.SphereGeometry(0.026, 14, 10), grey)); ar.add(aball);
      const foot = shadow(new THREE.Mesh(new THREE.BoxGeometry(FOOT_L, 0.026, FOOT_W), white)); foot.position.set(0.02, -ANKLE + 0.013, 0); ar.add(foot);
      const sole = new THREE.Mesh(new THREE.BoxGeometry(FOOT_L * 0.98, 0.006, FOOT_W * 0.98), led()); sole.position.set(0.02, -ANKLE + 0.003, 0); ar.add(sole);
      return { side, hy, hr, hp, kn, ap, ar, foot, sole };
    });
    this.arms = [-1, 1].map(side => {
      const sh = new THREE.Group(); sh.position.set(0, 0.22, side * 0.115); pel.add(sh);
      const ball = shadow(new THREE.Mesh(new THREE.SphereGeometry(0.03, 14, 10), grey)); sh.add(ball);
      const up = shadow(new THREE.Mesh(new THREE.CapsuleGeometry(0.022, 0.12, 6, 12), white)); up.position.y = -0.08; sh.add(up);
      const el = new THREE.Group(); el.position.y = -0.165; sh.add(el); const fo = shadow(new THREE.Mesh(new THREE.CapsuleGeometry(0.019, 0.11, 6, 12), white)); fo.position.y = -0.07; el.add(fo);
      const hand = new THREE.Mesh(new THREE.SphereGeometry(0.024, 12, 10), led()); hand.position.y = -0.15; el.add(hand);
      return { side, sh, el };
    });
  }
  // ── Stairs ── up n treads, a landing, down n treads, all along +x; 1.2 m wide
  setStairs(on, x0 = 0.55) {
    if (this.stairMesh) { this.scene.remove(this.stairMesh); this.stairMesh.traverse(o => { o.geometry?.dispose(); }); this.stairMesh = null; }
    this.stairs = on ? { x0, run: 0.26, rise: 0.05, n: 4, landing: 0.7, half: 0.6 } : null; if (!on) return;
    const st = this.stairs, g = new THREE.Group(), mat = new THREE.MeshStandardMaterial({ color: 0xf8fbff, roughness: 0.35, metalness: 0.05 }), edge = new THREE.MeshStandardMaterial({ color: 0xffffff, emissive: this.accent, emissiveIntensity: 1.3, toneMapped: false });
    for (const [a, b, h] of this.stairBlocks()) {
      const m = new THREE.Mesh(new THREE.BoxGeometry(b - a, h, st.half * 2), mat); m.position.set((a + b) / 2, h / 2, 0); m.castShadow = m.receiveShadow = true; g.add(m);
      const e = new THREE.Mesh(new THREE.BoxGeometry(0.008, 0.004, st.half * 2), edge); e.position.set(a + 0.004, h + 0.002, 0); g.add(e);
    }
    this.scene.add(g); this.stairMesh = g;
  }
  // [x from, x to, height] for every tread (and the landing)
  stairBlocks() {
    const st = this.stairs, out = []; if (!st) return out; let x = st.x0;
    for (let i = 1; i <= st.n; i++) { out.push([x, x + st.run, i * st.rise]); x += st.run; }
    out.push([x, x + st.landing, st.n * st.rise]); x += st.landing;
    for (let i = st.n - 1; i >= 1; i--) { out.push([x, x + st.run, i * st.rise]); x += st.run; }
    return out;
  }
  ground(x, y) { if (!this.stairs || Math.abs(y) > this.stairs.half) return 0; for (const [a, b, h] of this.stairBlocks()) if (x >= a && x < b) return h; return 0; }
  // heights the foot rectangle (centre x, heading th) would rest on: max under it, and whether it spans an edge
  footGround(f, margin = 0) {
    const c = Math.cos(f.th), sn = Math.sin(f.th); let hi = -1, lo = 9;
    for (const a of [-1, -0.5, 0, 0.5, 1]) for (const b of [-1, 1]) { const x = f.x + 0.02 * c + a * (FOOT_L / 2 + margin) * c - b * FOOT_W / 2 * sn, y = f.y + 0.02 * sn + a * FOOT_L / 2 * sn + b * FOOT_W / 2 * c, h = this.ground(x, y); hi = Math.max(hi, h); lo = Math.min(lo, h); }
    return { h: hi, flat: hi - lo < 1e-6 };
  }
  // move a foothold along its heading until the whole sole rests on one tread (prefer the closer fix within reach)
  fitFoot(f, sup) {
    if (!this.stairs) { f.z = 0; return f; }
    if (this.footGround(f, 0.03).flat) { f.z = this.footGround(f).h; return f; }
    const c = Math.cos(f.th), sn = Math.sin(f.th); let best = null;
    for (let d = 0.005; d <= 0.2; d += 0.005) for (const sg of [1, -1]) {
      const g = { ...f, x: f.x + sg * d * c, y: f.y + sg * d * sn }, fg = this.footGround(g, 0.03), reach = (g.x - sup.x) * c + (g.y - sup.y) * sn;
      if (fg.flat && reach > -0.05 && reach < 0.24) { best = { ...g, z: fg.h }; break; }
      if (best) break;
    }
    return best || { ...f, z: this.footGround(f).h };
  }
  reset() {
    const zc = this.opts.zc; if (!this.gains || this.gains.zc !== zc) this.gains = previewGains(zc);
    this.t = 0; this.x = [[0, 0, 0], [0, 0, 0]]; this.es = [0, 0]; this.xn = [[0, 0, 0], [0, 0, 0]]; this.esn = [0, 0]; this.falls = 0; this.fell = false; this.recovered = null; this.dev = 0; this.satN = 0; this.demandOut = 0; this.recoveries = 0; this.lastShift = 0; this.keyBase = 0; this.clipN = 0; this.clipMax = 0; this.heading = 0;
    this.fh = [{ side: -1, x: 0, y: -HIPW, th: 0, z: 0 }, { side: 1, x: 0, y: HIPW, th: 0, z: 0 }];
    this.steps = []; this.landed = { '-1': this.fh[0], '1': this.fh[1] }; this.keys = [[0, 0, 0, 0]]; this.planT = 0; this.walking = false; this.goalPt = null; this.goal.visible = false;
    this.zmp = [0, 0]; this.margin = 0; this.inside = 0; this.samples = 0; this.minMargin = Infinity; this.tips = 0; this.tipNow = false; this.nSteps = 0; this.dist = 0; this.log = []; this.pushT = null;
    this.prints.count = 0; this.printK = 0; this.pathK = 0; this.acc = 0; this.ikErr = 0;
    this.place();
  }
  setGoal(x, y) { this.goalPt = [x, y]; this.goal.position.set(x, 0, y); this.goal.visible = true; if (!this.walking) { this.walking = true; const s0 = Math.max(this.planT, this.t + 0.8); this.planT = s0; const m = this.mid(); this.keys.push([s0, m[0], m[1], m[2]]); } }
  stop() { this.goalPt = null; this.goal.visible = false; }
  mid() { const a = this.fh[this.fh.length - 1], b = this.fh[this.fh.length - 2]; return [(a.x + b.x) / 2, (a.y + b.y) / 2, ((a.z || 0) + (b.z || 0)) / 2]; }
  push(dir = Math.random() * 2 * Math.PI, dv = 0.25) { for (let k = 0; k < 2; k++) this.x[k][1] += dv * (k ? Math.sin(dir) : Math.cos(dir)); this.pushT = this.t; this.recovered = null; this.pushFell = false; this.fallsAtPush = this.falls; }
  // plan footholds until the plan covers time tEnd
  ensurePlan(tEnd) {
    const o = this.opts;
    while (this.walking && this.planT < tEnd) {
      const sup = this.fh[this.fh.length - 1], prev = this.fh[this.fh.length - 2], side = -sup.side, b = this.mid();
      let th = sup.th, len = 0, stop = !this.goalPt;
      if (this.goalPt) {
        const dx = this.goalPt[0] - b[0], dy = this.goalPt[1] - b[1], d = Math.hypot(dx, dy), err = wrap(Math.atan2(dy, dx) - sup.th);
        if (d < 0.08) stop = true;
        else { th = sup.th + Math.max(-0.3, Math.min(0.3, err)); len = Math.min(o.stepLen, d) * Math.max(0, Math.cos(err)); }
      }
      // keep the turning foot from crossing the stance foot: turning toward the swing side opens the step, away from it closes
      const f = { side, x: sup.x + len * Math.cos(th) - 2 * side * HIPW * Math.sin(th), y: sup.y + len * Math.sin(th) + 2 * side * HIPW * Math.cos(th), th };
      if (stop) { f.th = sup.th; f.x = sup.x - 2 * side * HIPW * Math.sin(sup.th); f.y = sup.y + 2 * side * HIPW * Math.cos(sup.th); }
      const fitted = this.fitFoot(f, sup); Object.assign(f, fitted);
      const s = this.planT, T = o.T, Tds = o.ds * o.T;
      this.fh.push(f); this.steps.push({ s, T, Tds, from: prev, sup, to: f, k0: this.keys.length + (this.keyBase || 0), fhLen: this.fh.length });
      this.keys.push([s + Tds, sup.x, sup.y, sup.z || 0], [s + T, sup.x, sup.y, sup.z || 0]); this.planT = s + T;
      if (stop) { this.walking = false; const m = [(sup.x + f.x) / 2, (sup.y + f.y) / 2, ((sup.z || 0) + (f.z || 0)) / 2]; this.keys.push([this.planT + Tds, m[0], m[1], m[2]]); this.planT += Tds; this.goalPt = null; this.goal.visible = false; this.hooks.arrived?.(); }
    }
  }
  zmpRef(t) {
    const K = this.keys; if (t <= K[0][0]) return [K[0][1], K[0][2], K[0][3]];
    let lo = 0, hi = K.length - 1; if (t >= K[hi][0]) return [K[hi][1], K[hi][2], K[hi][3]];
    while (hi - lo > 1) { const m = (lo + hi) >> 1; if (K[m][0] <= t) lo = m; else hi = m; }
    const a = K[lo], b = K[hi], u = (t - a[0]) / Math.max(1e-9, b[0] - a[0]); return [a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u, a[3] + (b[3] - a[3]) * u];
  }
  // one 10 ms control tick of the preview servo, per axis. The real body's ZMP cannot leave the feet (the centre of
  // pressure is under the soles), so a demand outside the support polygon is clamped to its edge: that is what a push
  // runs into. A shadow copy that is never pushed runs the same controller; a fall is the body drifting 15 cm from it.
  servo(x, es, refs, p0) {
    const g = this.gains, zc = this.opts.zc, u = [0, 0];
    for (let k = 0; k < 2; k++) {
      const xx = x[k]; es[k] += xx[0] - zc / G * xx[2] - p0[k];
      let v = -g.Ks * es[k] - (g.Kx[0] * xx[0] + g.Kx[1] * xx[1] + g.Kx[2] * xx[2]);
      if (this.opts.preview) for (let j = 0; j < NPREV; j++) v -= g.Gd[j] * refs[j][k]; else v -= g.Gd.reduce((s, w) => s + w, 0) * p0[k];
      u[k] = v;
    }
    return u;
  }
  integrate(x, u) { return x.map((xx, k) => [xx[0] + DT * xx[1] + DT * DT / 2 * xx[2] + DT ** 3 / 6 * u[k], xx[1] + DT * xx[2] + DT * DT / 2 * u[k], xx[2] + DT * u[k]]); }
  tick() {
    const zc = this.opts.zc; this.ensurePlan(this.t + NPREV * DT + 1);
    if (this.pushT != null && this.t - this.pushT < 1.5) this.recoverStep();
    const refs = []; for (let j = 1; j <= NPREV; j++) refs.push(this.zmpRef(this.t + j * DT)); const p0 = this.zmpRef(this.t);
    const u = this.servo(this.x, this.es, refs, p0), un = this.servo(this.xn, this.esn, refs, p0);
    // the ZMP this jerk would produce, and the support polygon it has to stay in
    const A0 = [0, 1].map(k => { const x = this.x[k]; return x[0] + DT * x[1] + DT * DT / 2 * x[2] - zc / G * x[2]; }), du = DT ** 3 / 6 - zc / G * DT;
    const want = [0, 1].map(k => A0[k] + du * u[k]), H = this.support(this.feetAt(this.t + DT)); this.demand = want;
    this.demandMargin = H.length >= 3 ? this.marginOf(want, H) : 0; this.sat = false;
    if (this.opts.clamp && H.length >= 3 && this.demandMargin < 0) { const q = this.closestOn(want, H); for (let k = 0; k < 2; k++) u[k] = (q[k] - A0[k]) / du; this.sat = true; }
    if (!this.fell) this.x = this.integrate(this.x, u); this.xn = this.integrate(this.xn, un);   // a fallen body lies still until it is stood back up
    this.t += DT; this.zmp = [0, 1].map(k => this.x[k][0] - zc / G * this.x[k][2]); this.zref = this.zmpRef(this.t);
    this.dev = Math.hypot(this.x[0][0] - this.xn[0][0], this.x[1][0] - this.xn[1][0]);
    if (this.pushT != null && !this.fell && this.recovered == null && this.t - this.pushT > 0.05 && this.dev < 0.005) this.recovered = this.t - this.pushT;
    if (!this.fell && this.dev > 0.15) { this.fell = true; this.falls++; this.fellT = this.t; this.hooks.fell?.(); }
    if (this.fell && this.t - this.fellT > 1.2) { this.x = this.xn.map(r => r.slice()); this.es = this.esn.slice(); this.fell = false; }   // stand it back up on its nominal path
    while (this.steps.length > 6 && this.steps[0].done) this.steps.shift();
    while (this.keys.length > 3 && this.keys[1][0] < this.t - 5) { this.keys.shift(); this.keyBase = (this.keyBase || 0) + 1; }
  }
  // Capture-point stepping. The capture point ξ = c + ċ/ω is where the body would have to put its ZMP to come to rest;
  // under a fixed ZMP p it runs away as ξ(t) = p + (ξ₀ − p)·e^{ω t}. After a push the real ξ differs from the unpushed
  // shadow's, so the next step that has not left the ground yet (or only just has) is moved by the difference predicted
  // at its landing time, and every later step is re-planned from there.
  recoverStep() {
    if (!this.opts.recover || !this.walking) return;
    const w = Math.sqrt(G / this.opts.zc), xi = [0, 1].map(k => this.x[k][0] + this.x[k][1] / w), xin = [0, 1].map(k => this.xn[k][0] + this.xn[k][1] / w);
    if (Math.hypot(xi[0] - xin[0], xi[1] - xin[1]) < 0.02) return;
    const k = this.steps.findIndex(st => !st.done && !st.adjusted && this.t < st.s + st.Tds + 0.25 * (st.T - st.Tds)); if (k < 0) return;
    const st = this.steps[k], gain = this.opts.capGain ?? 2, cap = 0.18;
    let d = [0, 1].map(i => (xi[i] - xin[i]) * gain), m = Math.hypot(...d); if (m > cap) d = d.map(v => v / m * cap);
    const to = { ...st.to, x: st.to.x + d[0], y: st.to.y + d[1] };
    // keep the swing foot on its own side of the stance foot (no crossing): at least 12 cm apart sideways
    const lx = -Math.sin(st.sup.th), ly = Math.cos(st.sup.th), lat = (to.x - st.sup.x) * lx + (to.y - st.sup.y) * ly, need = to.side * Math.max(to.side * lat, 0.12);
    to.x += (need - lat) * lx; to.y += (need - lat) * ly;
    Object.assign(to, this.fitFoot(to, st.sup));
    // truncate the plan after this step and let the planner continue from the new foothold
    this.fh.length = st.fhLen - 1; this.fh.push(to); st.to = to; st.adjusted = true; this.steps.length = k + 1;
    this.keys.length = st.k0 - (this.keyBase || 0) + 2; this.planT = st.s + st.T; this.recoveries = (this.recoveries || 0) + 1; this.lastShift = Math.hypot(...d);
  }
  closestOn(p, H) {
    let best = null, bd = Infinity;
    for (let i = 0; i < H.length; i++) { const a = H[i], b = H[(i + 1) % H.length], ex = b[0] - a[0], ey = b[1] - a[1], t = Math.max(0, Math.min(1, ((p[0] - a[0]) * ex + (p[1] - a[1]) * ey) / (ex * ex + ey * ey))), q = [a[0] + ex * t, a[1] + ey * t], d = Math.hypot(p[0] - q[0], p[1] - q[1]); if (d < bd) { bd = d; best = q; } }
    return best;
  }
  // where each foot is at time t (stance feet sit on their foothold; the swinging one follows a smooth arc)
  feetAt(t) {
    const out = { '-1': { ...this.landed[-1], z: this.landed[-1].z || 0 }, '1': { ...this.landed[1], z: this.landed[1].z || 0 } };
    for (const st of this.steps) if (!st.done && t >= st.s + st.Tds && t < st.s + st.T) {
      const u = (t - st.s - st.Tds) / (st.T - st.Tds), a = st.from, b = st.to, uh = (b.z || 0) > (a.z || 0) + 1e-6 ? Math.max(0, (u - 0.25) / 0.75) : u, e = uh * uh * (3 - 2 * uh);   // climbing: lift first, then move
      out[b.side] = { side: b.side, x: a.x + (b.x - a.x) * e, y: a.y + (b.y - a.y) * e, th: a.th + wrap(b.th - a.th) * e, z: 0, swing: u };
      // height: rise to the higher tread early (60 % of the swing), plus a clearance bump
      const za = a.z || 0, zb = b.z || 0, ez = zb > za ? Math.min(1, u / 0.6) : Math.max(0, (u - 0.55) / 0.45), ezs = ez * ez * (3 - 2 * ez); out[b.side].z = za + (zb - za) * ezs + (za !== zb ? 0.04 : 0.045) * Math.sin(Math.PI * u);   // up: rise early; down: stay high until the sole is past the edge
    }
    return out;
  }
  // support polygon: hull of the foot rectangles on the ground
  support(F) {
    const pts = []; for (const side of [-1, 1]) { const f = F[side]; if (f.swing != null) continue; const c = Math.cos(f.th), s = Math.sin(f.th), cx = f.x + 0.02 * c, cy = f.y + 0.02 * s;
      for (const [a, b] of [[1, 1], [1, -1], [-1, -1], [-1, 1]]) pts.push([cx + a * FOOT_L / 2 * c - b * FOOT_W / 2 * s, cy + a * FOOT_L / 2 * s + b * FOOT_W / 2 * c]); }
    pts.sort((p, q) => p[0] - q[0] || p[1] - q[1]); const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]), lo = [], up = [];
    for (const p of pts) { while (lo.length >= 2 && cr(lo[lo.length - 2], lo[lo.length - 1], p) <= 0) lo.pop(); lo.push(p); }
    for (const p of pts.slice().reverse()) { while (up.length >= 2 && cr(up[up.length - 2], up[up.length - 1], p) <= 0) up.pop(); up.push(p); }
    return lo.slice(0, -1).concat(up.slice(0, -1));
  }
  // signed distance from p to the polygon boundary (positive inside)
  marginOf(p, H) { let m = Infinity; for (let i = 0; i < H.length; i++) { const a = H[i], b = H[(i + 1) % H.length], ex = b[0] - a[0], ey = b[1] - a[1], L = Math.hypot(ex, ey); m = Math.min(m, ((p[0] - a[0]) * ey - (p[1] - a[1]) * ex) / L * -1); } return m; }
  // closed-form leg IK: pelvis (position, yaw) and foot (position, yaw, flat) → 6 joint angles; sets the leg's groups
  legIK(L, F) {
    const pel = this.pelvis, py = this.pelvisYaw, hip = V(0, -HIPDROP, L.side * HIPW).applyAxisAngle(V(0, 1, 0), -py).add(pel.position);
    const ank = V(F.x, F.z + ANKLE, F.y), r = ank.clone().sub(hip), fy = F.th;
    // into the foot-yaw frame: forward (cos, sin) in (x, z), left (−sin, cos), up y
    const rx = r.x * Math.cos(fy) + r.z * Math.sin(fy), rl = -r.x * Math.sin(fy) + r.z * Math.cos(fy), ru = r.y;
    const phi = Math.atan2(rl, -ru), Lp = Math.hypot(rl, ru), D = Math.min(THIGH + SHIN - 1e-6, Math.hypot(rx, Lp));
    const knee = Math.PI - Math.acos(Math.max(-1, Math.min(1, (THIGH * THIGH + SHIN * SHIN - D * D) / (2 * THIGH * SHIN))));
    const alpha = Math.acos(Math.max(-1, Math.min(1, (THIGH * THIGH + D * D - SHIN * SHIN) / (2 * THIGH * D)))), thigh = Math.atan2(rx, Lp) + alpha;
    L.hy.rotation.y = -wrap(fy - py); L.hr.rotation.x = -phi; L.hp.rotation.z = thigh; L.kn.rotation.z = -knee; L.ap.rotation.z = -(thigh - knee); L.ar.rotation.x = phi;
    return { hipYaw: wrap(fy - py), roll: phi, pitch: thigh, knee, D };
  }
  place() {
    const F = this.feetAt(this.t), zc = this.opts.zc; this.F = F;
    this.pelvisYaw = F[-1].th + wrap(F[1].th - F[-1].th) / 2;
    let zs = 0; for (let j = -6; j <= 6; j++) zs += this.zmpRef(this.t + j * 0.05)[2]; this.dzLow = (this.dzLow || 0) + (Math.abs((F[-1].swing != null ? this.landed[-1].z || 0 : F[-1].z) - (F[1].swing != null ? this.landed[1].z || 0 : F[1].z)) - (this.dzLow || 0)) * 0.08; this.zGround = zs / 13 - 0.6 * this.dzLow;
    // (dzLow: crouch a little when the feet are at different heights, so the lower leg can reach)
    this.pelvis.position.set(this.x[0][0], zc - 0.02 + this.zGround, this.x[1][0]); this.pelvis.rotation.set(0, -this.pelvisYaw, 0); this.pelvis.updateMatrixWorld(true);
    const J = this.legs.map(L => this.legIK(L, F[L.side]));
    this.scene.updateMatrixWorld(true); let e = 0; for (const L of this.legs) { const w = new THREE.Vector3(); L.ar.getWorldPosition(w); const f = F[L.side]; e = Math.max(e, Math.hypot(w.x - f.x, w.y - (f.z + ANKLE), w.z - f.y)); } this.ikErr = e; this.joints = J;
    // arms swing against the opposite leg
    for (const A of this.arms) { const opp = J[A.side < 0 ? 1 : 0]; A.sh.rotation.z = -0.9 * (opp.pitch - 0.25); A.sh.rotation.x = A.side * 0.12; A.el.rotation.z = 0.45; }
    for (const L of this.legs) L.sole.material.emissiveIntensity = F[L.side].swing != null ? 0.2 : 1.6;
    // overlays
    const H = this.support(F), pa = this.poly.geometry.attributes.position; const zs0 = Math.min(F[-1].swing != null ? 9 : F[-1].z, F[1].swing != null ? 9 : F[1].z); H.forEach((p, i) => pa.setXYZ(i, p[0], this.ground(p[0], p[1]) + 0.003, p[1])); this.poly.geometry.setDrawRange(0, H.length); pa.needsUpdate = true;
    this.margin = this.demandMargin ?? (H.length >= 3 ? this.marginOf(this.zmp, H) : 0); this.tipNow = !!this.sat;
    this.poly.material.color.set(this.tipNow ? 0xec4899 : 0x0ea5e9);
    this.zmpDot.position.set(this.zmp[0], this.ground(this.zmp[0], this.zmp[1]) + 0.004, this.zmp[1]); this.comDot.position.set(this.x[0][0], this.ground(this.x[0][0], this.x[1][0]) + 0.0045, this.x[1][0]);
    const cl = this.comLine.geometry.attributes.position; cl.setXYZ(0, this.x[0][0], this.ground(this.x[0][0], this.x[1][0]) + 0.005, this.x[1][0]); cl.setXYZ(1, this.x[0][0], zc + this.zGround, this.x[1][0]); cl.needsUpdate = true; this.comLine.computeLineDistances();
    const ra = this.refLine.geometry.attributes.position; for (let j = 0; j < this.refN; j++) { const r = this.zmpRef(this.t + j * DT); ra.setXYZ(j, r[0], r[2] + 0.002, r[1]); } ra.needsUpdate = true;
  }
  stampPrint(f) { const o = this._o; o.position.set(f.x + 0.02 * Math.cos(f.th), (f.z || 0) + 0.0015, f.y + 0.02 * Math.sin(f.th)); o.rotation.set(-Math.PI / 2, 0, f.th); o.updateMatrix(); this.prints.setMatrixAt(this.printK % this.printN, o.matrix); this.printK++; this.prints.count = Math.min(this.printN, this.printK); this.prints.instanceMatrix.needsUpdate = true; }
  frame(dt) {
    this.acc += Math.min(0.05, dt); const c0 = [this.x[0][0], this.x[1][0]];
    while (this.acc >= DT) {
      this.acc -= DT; this.tick(); for (const st of this.steps) if (!st.done && this.t >= st.s + st.T) { st.done = true; this.landed[st.to.side] = st.to; this.nSteps++; this.stampPrint(st.to); }
      const m = this.demandMargin; this.samples++; if (m >= 0) this.inside++; else this.demandOut++; if (this.sat) this.satN++;
      this.minMargin = Math.min(this.minMargin, m); if (m < 0 && !this.wasOut) this.tips++; this.wasOut = m < 0;
      if (this.stairs) { const F2 = this.feetAt(this.t); for (const sd of [-1, 1]) { const f = F2[sd], g = this.footGround(f).h; if (f.z < g - 0.002) { this.clipN = (this.clipN || 0) + 1; this.clipMax = Math.max(this.clipMax || 0, g - f.z); } } }
      this.log.push([this.t, this.zref[0], this.zref[1], this.zmp[0], this.zmp[1], this.x[0][0], this.x[1][0]]); if (this.log.length > 500) this.log.shift();
    }
    this.dist += Math.hypot(this.x[0][0] - c0[0], this.x[1][0] - c0[1]);
    this.place();
    // trails
    const k = this.pathK % this.pathN, za = this.zTrail.geometry.attributes.position, ca = this.cTrail.geometry.attributes.position;
    if (this.pathK < this.pathN) { za.setXYZ(k, this.zmp[0], this.ground(this.zmp[0], this.zmp[1]) + 0.0025, this.zmp[1]); ca.setXYZ(k, this.x[0][0], this.ground(this.x[0][0], this.x[1][0]) + 0.003, this.x[1][0]); this.pathK++; }
    else { za.array.copyWithin(0, 3); ca.array.copyWithin(0, 3); za.setXYZ(this.pathN - 1, this.zmp[0], this.ground(this.zmp[0], this.zmp[1]) + 0.0025, this.zmp[1]); ca.setXYZ(this.pathN - 1, this.x[0][0], this.ground(this.x[0][0], this.x[1][0]) + 0.003, this.x[1][0]); }
    this.zTrail.geometry.setDrawRange(0, this.pathK); this.cTrail.geometry.setDrawRange(0, this.pathK); za.needsUpdate = ca.needsUpdate = true; this.zTrail.visible = this.cTrail.visible = this.opts.trails;
    // camera follows the body
    const tg = this.orbit.target, d = V(this.x[0][0] - tg.x, 0, this.x[1][0] - tg.z).multiplyScalar(Math.min(1, dt * 1.5)); tg.add(d); this.cam.position.add(d);
    this.sun.position.set(this.x[0][0] + 1.5, 4, this.x[1][0] + 1); this.sun.target.position.set(this.x[0][0], 0, this.x[1][0]);
    this.orbit.update(); this.renderer.render(this.scene, this.cam);
  }
  setZc(zc) { this.opts.zc = zc; this.gains = previewGains(zc); this.es = [0, 0]; this.esn = [0, 0]; }
  stats() {
    const L = this.log, w = L.length > 50 ? L.slice(-300) : L, terr = w.length ? Math.sqrt(w.reduce((s, r) => s + (r[1] - r[3]) ** 2 + (r[2] - r[4]) ** 2, 0) / w.length) : 0;
    return { dof: 16, steps: this.nSteps, walking: this.walking || this.t < this.planT, speed: this.t > 0 ? this.dist / Math.max(1, this.t) : 0, margin: this.margin, minMargin: this.minMargin, inside: this.samples ? this.inside / this.samples : 1, tips: this.tips, track: terr, ikErr: this.ikErr, pushed: this.pushT != null, recovered: this.recovered, pushFell: this.pushT != null && this.falls > (this.fallsAtPush || 0), falls: this.falls, clipN: this.clipN, clipMax: this.clipMax, height: this.zGround || 0, recoveries: this.recoveries, lastShift: this.lastShift, sat: this.samples ? this.satN / this.samples : 0, dev: this.dev, t: this.t, log: this.log, zc: this.opts.zc, preview: this.opts.preview };
  }
  resize() { const w = this.host.clientWidth, h = this.host.clientHeight; if (!w || !h) return; this.renderer.setSize(w, h); this.cam.aspect = w / h; this.cam.updateProjectionMatrix(); }
}
