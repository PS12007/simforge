// A 12-DOF quadruped (three.js, lazy-loaded). Each leg: hip abduction (about the body's long axis), hip pitch
// and knee pitch, with closed-form inverse kinematics. A gait is a phase offset per leg plus a duty factor (the
// share of the cycle a foot is on the ground). Stance feet stay pinned to the floor; a swinging foot arcs to a
// landing spot from Raibert's heuristic: under the hip at touchdown, plus half a stance of body travel.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

export const GAITS = {
  walk: { name: 'Walk', off: [0.25, 0.75, 0, 0.5], duty: 0.85, freq: 0.7, sway: true, stride: 0.21 }, // lateral sequence HL→FL→HR→FR, ≥ 3 feet down, body sways over them
  trot: { name: 'Trot', off: [0, 0.5, 0.5, 0], duty: 0.55, freq: 1.8 },        // diagonal pairs
  pace: { name: 'Pace', off: [0, 0.5, 0, 0.5], duty: 0.55, freq: 1.8 },        // same-side pairs
  bound: { name: 'Bound', off: [0, 0, 0.5, 0.5], duty: 0.5, freq: 2.0 },       // front pair, then hind pair
};
// hexapod gaits, legs ordered FL FR ML MR HL HR. Tripod: two alternating triangles (FL MR HL / FR ML HR), always
// ≥ 3 feet down; ripple: each side a back-to-front wave, sides half a cycle apart; wave: one leg at a time, ≥ 5 down
export const HEX_GAITS = {
  tripod: { name: 'Tripod', off: [0, 0.5, 0.5, 0, 0, 0.5], duty: 0.55, freq: 1.6, stride: 0.14 },
  ripple: { name: 'Ripple', off: [2 / 3, 1 / 6, 1 / 3, 5 / 6, 0, 0.5], duty: 0.68, freq: 1.3, stride: 0.14 },
  wave: { name: 'Wave', off: [2 / 6, 5 / 6, 1 / 6, 4 / 6, 0, 3 / 6], duty: 5 / 6, freq: 0.9, stride: 0.14 },
};
const L1 = 0.2, L2 = 0.2, H = 0.29, HEXH = 0.27, HEXRIDE = 0;                     // thigh, shin, body height (m)
const LEGS = [['FL', 0.24, 0.11, -1], ['FR', 0.24, -0.11, -1], ['HL', -0.24, 0.11, 1], ['HR', -0.24, -0.11, 1]]; // name, hip x, hip z, knee direction
const HEX_LEGS = [['FL', 0.27, 0.1, -1, 0.1], ['FR', 0.27, -0.1, -1, 0.1], ['ML', 0, 0.12, -1, 0.22], ['MR', 0, -0.12, -1, 0.22], ['HL', -0.27, 0.1, 1, 0.1], ['HR', -0.27, -0.1, 1, 0.1]]; // + sideways foot offset
const smooth = s => s * s * (3 - 2 * s);
const TOE_R = 0.022, TILE = 0.32, hash = (i, j) => { const v = Math.sin(i * 127.1 + j * 311.7) * 43758.5453; return v - Math.floor(v); };
// ground height (m) for each terrain; the robot only ever asks this function, so feet, body and drawing agree
export const TERRAIN = {
  flat: { name: 'Flat', h: () => 0 },
  hills: { name: 'Hills', h: (x, z) => 0.05 * Math.sin(0.9 * x + 0.4) * Math.cos(0.8 * z) + 0.02 * Math.sin(2.3 * x + 1.7 * z) },
  steps: { name: 'Steps', h: x => { const k = ((Math.floor(x / TILE) % 12) + 12) % 12; return 0.045 * Math.min(k, 12 - k); } }, // 6 steps up, 6 down, 27 cm at the top
  blocks: { name: 'Blocks', h: (x, z) => { const i = Math.floor(x / TILE), j = Math.floor(z / TILE); return Math.floor(hash(i, j) * 4) * 0.03; } },
};

export class Quad3D {
  constructor(host) {
    this.host = host; this.opts = { avoid: true, patrol: false, terrain: 'flat', sway: true, tilt: true, gait: 'trot', v: 0.45, w: 0.25, lift: 0.07, poly: true, prints: true };
    const R = this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    R.setPixelRatio(Math.min(2, devicePixelRatio)); R.shadowMap.enabled = true; R.shadowMap.type = THREE.PCFSoftShadowMap; R.toneMapping = THREE.ACESFilmicToneMapping;
    host.appendChild(R.domElement);
    const S = this.scene = new THREE.Scene();
    const pm = new THREE.PMREMGenerator(R); S.environment = pm.fromScene(new RoomEnvironment(), 0.04).texture; S.environmentIntensity = 0.55;
    this.cam = new THREE.PerspectiveCamera(40, 1, 0.01, 60); this.cam.position.set(1.3, 0.9, 1.5);
    this.orbit = new OrbitControls(this.cam, R.domElement); this.orbit.target.set(0, 0.2, 0); this.orbit.enableDamping = true;
    S.add(new THREE.HemisphereLight(0xf0f9ff, 0xc7d6e8, 1.6));
    const sun = this.sun = new THREE.DirectionalLight(0xffffff, 2.2); sun.position.set(2, 4, 1.5); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -1.5, right: 1.5, top: 1.5, bottom: -1.5, near: 0.5, far: 10 }); S.add(sun, sun.target);
    const rim = new THREE.DirectionalLight(0x7dd3fc, 1); rim.position.set(-3, 2, -2); S.add(rim);
    const floor = this.floor = new THREE.Mesh(new THREE.PlaneGeometry(80, 80), new THREE.ShadowMaterial({ opacity: 0.15 })); floor.rotation.x = -Math.PI / 2; floor.receiveShadow = true; S.add(floor);
    const grid = this.grid = new THREE.GridHelper(80, 320, 0x7dd3fc, 0xd6e6f5); grid.material.transparent = true; grid.material.opacity = 0.45; S.add(grid);
    // terrain: a height-coloured mesh for hills, instanced boxes for blocks; both rebuilt around the robot as it travels
    const N = 150, SZ = 9;
    const hg = new THREE.PlaneGeometry(SZ, SZ, N, N); hg.rotateX(-Math.PI / 2); hg.setAttribute('color', new THREE.Float32BufferAttribute(new Float32Array((N + 1) * (N + 1) * 3), 3));
    this.hills = new THREE.Mesh(hg, new THREE.MeshPhysicalMaterial({ vertexColors: true, roughness: 0.55, clearcoat: 0.4, side: THREE.DoubleSide }));
    this.hills.receiveShadow = true; this.hills.visible = false; S.add(this.hills);
    this.hillLines = new THREE.LineSegments(new THREE.WireframeGeometry(new THREE.PlaneGeometry(SZ, SZ, 36, 36).rotateX(-Math.PI / 2)), new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.18 }));
    this.hillLines.visible = false; S.add(this.hillLines);
    this.nBlk = Math.ceil(SZ / TILE) ** 2;
    this.blocks = new THREE.InstancedMesh(new THREE.BoxGeometry(TILE * 0.94, 1, TILE * 0.94), new THREE.MeshPhysicalMaterial({ color: 0xffffff, roughness: 0.35, clearcoat: 0.8 }), this.nBlk);
    this.blocks.castShadow = this.blocks.receiveShadow = true; this.blocks.visible = false; S.add(this.blocks);
    this.terrC = null;
    // waypoints: click the ground to go there, shift-click to add one; beacons + a dashed route line
    this.goals = []; this.arrived = 0; this.beacons = new THREE.Group(); S.add(this.beacons);
    this.route = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineDashedMaterial({ color: 0x0ea5e9, dashSize: 0.06, gapSize: 0.04, depthTest: false, transparent: true, opacity: 0.9 }));
    this.route.renderOrder = 4; S.add(this.route);
    this.pillars = []; this.pillarGroup = new THREE.Group(); S.add(this.pillarGroup); this.path = null; this.minClr = Infinity;
    const ray = new THREE.Raycaster(), ptr = new THREE.Vector2(), plane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0), hit = new THREE.Vector3(); let down = null;
    R.domElement.addEventListener('pointerdown', e => { down = [e.clientX, e.clientY]; });
    R.domElement.addEventListener('pointerup', e => {
      if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4 || e.button !== 0) return;
      const r = R.domElement.getBoundingClientRect(); ptr.set((e.clientX - r.left) / r.width * 2 - 1, -(e.clientY - r.top) / r.height * 2 + 1); ray.setFromCamera(ptr, this.cam);
      if (!ray.ray.intersectPlane(plane, hit)) return;
      if (this.placeMode) { this.placePillar(hit.x, hit.z); return; }
      if (!e.shiftKey) this.goals = [];
      this.goals.push([hit.x, hit.z]); this.navOn = true; this.beaconsDirty = true;
    });
    this.buildBody('quad');
    // support polygon (filled fan + outline) and the centre-of-mass projection
    this.polyFill = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({ depthTest: false, color: 0x38bdf8, transparent: true, opacity: 0.16, side: THREE.DoubleSide, depthWrite: false }));
    this.polyLine = new THREE.LineLoop(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x0284c7, depthTest: false })); this.polyFill.renderOrder = this.polyLine.renderOrder = 3;
    this.com = new THREE.Mesh(new THREE.RingGeometry(0.012, 0.022, 24), new THREE.MeshBasicMaterial({ color: 0x0b1220, side: THREE.DoubleSide })); this.com.rotation.x = -Math.PI / 2;
    S.add(this.polyFill, this.polyLine, this.com);
    // footprints: a pool of rings that fade with age
    this.prints = Array.from({ length: 64 }, () => { const m = new THREE.Mesh(new THREE.RingGeometry(0.014, 0.026, 20), new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0, depthWrite: false, side: THREE.DoubleSide })); m.rotation.x = -Math.PI / 2; m.position.y = 0.002; S.add(m); return m; });
    this.printK = 0;
    this.reset();
    this.ro = new ResizeObserver(() => this.resize()); this.ro.observe(host); this.resize();
  }
  // body and legs for the chosen robot: 'quad' (12 joints) or 'hex' (18 joints, sprawled insect legs)
  buildBody(type) {
    const S = this.scene; this.type = type; this.Hb = type === 'hex' ? HEXH : H;
    if (this.body) { S.remove(this.body); this.body.traverse(o => o.geometry?.dispose()); }
    for (const L of this.legs || []) for (const k of ['hipBall', 'kneeBall', 'hipRing', 'kneeRing', 'thigh', 'shin', 'toe']) { S.remove(L[k]); L[k].geometry.dispose(); }
    const hex = type === 'hex';
    const white = new THREE.MeshPhysicalMaterial({ color: 0xffffff, roughness: 0.28, clearcoat: 1, clearcoatRoughness: 0.15 });
    this.body = new THREE.Group(); S.add(this.body);
    const shell = new THREE.Mesh(new THREE.CapsuleGeometry(0.075, 0.42, 8, 24), white); shell.rotation.z = Math.PI / 2; shell.scale.set(1, 1, hex ? 1.75 : 1.45); if (hex) shell.scale.x = 0.8; shell.castShadow = true; this.body.add(shell);
    const stripe = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.008, 0.02), new THREE.MeshStandardMaterial({ color: 0x38bdf8, emissive: 0x38bdf8, emissiveIntensity: 1.8, toneMapped: false })); stripe.position.y = hex ? 0.062 : 0.075; this.body.add(stripe);
    if (hex) for (const sz of [-1, 1]) { const st = stripe.clone(); st.scale.x = 0.8; st.position.z = sz * 0.07; st.position.y = 0.05; this.body.add(st); }
    const head = new THREE.Mesh(new THREE.SphereGeometry(0.06, 24, 16), white); head.position.set(0.33, 0.03, 0); head.scale.set(1.2, 0.85, 1); head.castShadow = true; this.body.add(head);
    const eye = new THREE.Mesh(new THREE.BoxGeometry(0.01, 0.018, 0.07), new THREE.MeshStandardMaterial({ color: 0x0ea5e9, emissive: 0x0ea5e9, emissiveIntensity: 2.2, toneMapped: false })); eye.position.set(0.4, 0.04, 0); this.body.add(eye);
    const ringMat = c => new THREE.MeshStandardMaterial({ color: c, emissive: c, emissiveIntensity: 1.7, toneMapped: false });
    this.legs = (hex ? HEX_LEGS : LEGS).map(([name, hx, hz, kd, side = 0.03], i) => {
      const mk = (geo, mat) => { const m = new THREE.Mesh(geo, mat); m.castShadow = true; S.add(m); return m; };
      const col = this.ledColor(i);
      return {
        name, hip: [hx, 0, hz], kd, nominal: [hx, -this.Hb, hz + Math.sign(hz) * side], foot: null, lift: null, stance: true, q: [0, 0, 0],
        hipBall: mk(new THREE.SphereGeometry(0.038, 20, 14), white), kneeBall: mk(new THREE.SphereGeometry(0.03, 20, 14), white),
        hipRing: mk(new THREE.TorusGeometry(0.042, 0.007, 8, 32), ringMat(col)), kneeRing: mk(new THREE.TorusGeometry(0.033, 0.006, 8, 32), ringMat(col)),
        thigh: mk(new THREE.CylinderGeometry(0.026, 0.022, 1, 18), white), shin: mk(new THREE.CylinderGeometry(0.02, 0.014, 1, 18), white),
        toe: mk(new THREE.SphereGeometry(TOE_R, 18, 12), new THREE.MeshStandardMaterial({ color: 0x38bdf8, emissive: 0x38bdf8, emissiveIntensity: 1.2, toneMapped: false })),
      };
    });
  }
  setType(type) {
    if (type === this.type) return;
    this.buildBody(type); this.opts.gait = type === 'hex' ? 'tripod' : 'trot'; this.reset(); this.sync();
  }
  ledColor(i) { return document.documentElement.dataset.theme === 'rainbow' ? new THREE.Color().setHSL((0.55 + i * (this.type === 'hex' ? 0.15 : 0.22)) % 1, 0.85, 0.58) : new THREE.Color().setHSL(0.54 + 0.03 * i, 0.9, 0.52); }
  // pillars: glass cylinders with an LED cap, placed with a seeded generator, kept off the robot
  scatter(seed = 1, n = 8) {
    let st = seed * 9301 + 49297; const rnd = () => (st = (st * 16807) % 2147483647) / 2147483647;
    const bp = this.bpos(); this.pillars = [];
    for (let tries = 0; this.pillars.length < n && tries < 400; tries++) {
      const a = rnd() * 6.283, d = 0.9 + rnd() * 2.6, x = bp[0] + Math.cos(a) * d, z = bp[1] + Math.sin(a) * d, r = 0.1 + rnd() * 0.14;
      if (this.pillars.some(p => Math.hypot(p.x - x, p.z - z) < p.r + r + 0.85)) continue;
      if (this.goals.some(g => Math.hypot(g[0] - x, g[1] - z) < r + 0.45)) continue;
      this.pillars.push({ x, z, r, h: 0.22 + rnd() * 0.3 });
    }
    this.drawPillars(); this.path = null; this.minClr = Infinity;
  }
  // place mode: click empty ground to add a pillar, click a pillar to remove it (the route is replanned either way)
  placePillar(x, z, r = this.pillarR || 0.15) {
    const k = this.pillars.findIndex(p => Math.hypot(p.x - x, p.z - z) < p.r + 0.04);
    if (k >= 0) this.pillars.splice(k, 1);
    else { const bp = this.bpos(); if (Math.hypot(bp[0] - x, bp[1] - z) < r + 0.55 || this.pillars.length >= 30) return false; this.pillars.push({ x, z, r, h: 0.3 + 0.15 * Math.abs(Math.sin(x * 3.1 + z * 1.7)) }); }
    this.drawPillars(); this.path = null; this.minClr = Infinity; return true;
  }
  clearPillars() { this.pillars = []; this.drawPillars(); this.path = null; this.minClr = Infinity; }
  drawPillars() {
    this.pillarGroup.clear();
    const rainbow = document.documentElement.dataset.theme === 'rainbow';
    this.pillars.forEach((p, i) => {
      const y0 = this.ground(p.x, p.z) - 0.05, col = rainbow ? new THREE.Color().setHSL((0.5 + i * 0.13) % 1, 0.85, 0.6) : new THREE.Color(0x38bdf8);
      const m = new THREE.Mesh(new THREE.CylinderGeometry(p.r, p.r, p.h + 0.05, 40), new THREE.MeshPhysicalMaterial({ color: 0xe0f2fe, transmission: 0.55, thickness: 0.4, roughness: 0.12, clearcoat: 1, transparent: true, opacity: 0.92 }));
      m.position.set(p.x, y0 + (p.h + 0.05) / 2, p.z); m.castShadow = m.receiveShadow = true;
      const cap = new THREE.Mesh(new THREE.TorusGeometry(p.r, 0.008, 8, 48), new THREE.MeshStandardMaterial({ color: col, emissive: col, emissiveIntensity: 1.8, toneMapped: false })); cap.rotation.x = Math.PI / 2; cap.position.set(p.x, y0 + p.h + 0.05, p.z);
      const halo = new THREE.Mesh(new THREE.RingGeometry(p.r, p.r + 0.38, 48), new THREE.MeshBasicMaterial({ color: col, transparent: true, opacity: 0.1, depthWrite: false, side: THREE.DoubleSide })); halo.rotation.x = -Math.PI / 2; halo.position.set(p.x, y0 + 0.056, p.z);
      this.pillarGroup.add(m, cap, halo);
    });
  }
  // free space for the body centre: outside every pillar by its radius plus the robot's half-width margin
  freeAt(x, z, m = 0.38) { for (const p of this.pillars) if (Math.hypot(x - p.x, z - p.z) < p.r + m) return false; return true; }
  los(a, b) { const d = Math.hypot(b[0] - a[0], b[1] - a[1]), n = Math.ceil(d / 0.03); for (let k = 1; k <= n; k++) { const f = k / n; if (!this.freeAt(a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)) return false; } return true; }
  // A* on a 6 cm grid around start and goal (8-connected), then string-pulling to the farthest visible point
  plan(a, g) {
    const t0 = performance.now(), C = 0.06, pad = 2.2, x0 = Math.min(a[0], g[0]) - pad, z0 = Math.min(a[1], g[1]) - pad;
    const W = Math.ceil((Math.abs(a[0] - g[0]) + 2 * pad) / C), Hh = Math.ceil((Math.abs(a[1] - g[1]) + 2 * pad) / C), N = W * Hh;
    const cell = (x, z) => [Math.round((x - x0) / C), Math.round((z - z0) / C)], at = (i, j) => [x0 + i * C, z0 + j * C];
    const [si, sj] = cell(...a), [gi, gj] = cell(...g);
    if (!this.freeAt(...g)) { this.planInfo = { ok: false, why: 'goal inside a pillar margin', ms: performance.now() - t0 }; return null; }
    const free = new Uint8Array(N); for (let j = 0; j < Hh; j++) for (let i = 0; i < W; i++) free[j * W + i] = this.freeAt(...at(i, j)) ? 1 : 0;
    free[sj * W + si] = 1; // the start may sit in a margin after a pillar is dropped next to it
    const gs = new Float32Array(N).fill(Infinity), par = new Int32Array(N).fill(-1), closed = new Uint8Array(N), heap = [];
    const hf = (i, j) => { const dx = Math.abs(i - gi), dy = Math.abs(j - gj); return Math.max(dx, dy) + 0.414 * Math.min(dx, dy); };
    const push = (f, k) => { heap.push([f, k]); let c = heap.length - 1; while (c > 0) { const q = (c - 1) >> 1; if (heap[q][0] <= heap[c][0]) break; [heap[q], heap[c]] = [heap[c], heap[q]]; c = q; } };
    const pop = () => { const top = heap[0], last = heap.pop(); if (heap.length) { heap[0] = last; let c = 0; for (;;) { const l = 2 * c + 1, r = l + 1; let m = c; if (l < heap.length && heap[l][0] < heap[m][0]) m = l; if (r < heap.length && heap[r][0] < heap[m][0]) m = r; if (m === c) break; [heap[m], heap[c]] = [heap[c], heap[m]]; c = m; } } return top; };
    const s0 = sj * W + si, gk = gj * W + gi; gs[s0] = 0; push(hf(si, sj), s0); let found = false, exp = 0;
    while (heap.length) {
      const [, k] = pop(); if (closed[k]) continue; closed[k] = 1; exp++; if (k === gk) { found = true; break; }
      const i = k % W, j = (k / W) | 0;
      for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) {
        if (!di && !dj) continue; const ni = i + di, nj = j + dj; if (ni < 0 || nj < 0 || ni >= W || nj >= Hh) continue;
        const nk = nj * W + ni; if (!free[nk] || closed[nk]) continue; if (di && dj && (!free[j * W + ni] || !free[nj * W + i])) continue;
        const ng = gs[k] + (di && dj ? 1.414 : 1); if (ng < gs[nk]) { gs[nk] = ng; par[nk] = k; push(ng + hf(ni, nj), nk); }
      }
    }
    if (!found) { this.planInfo = { ok: false, why: 'no route', ms: performance.now() - t0, exp }; return null; }
    const raw = []; for (let k = gk; k !== -1; k = par[k]) raw.push(at(k % W, (k / W) | 0)); raw.reverse(); raw[0] = a.slice(); raw[raw.length - 1] = g.slice();
    const out = [raw[0]]; let i = 0; while (i < raw.length - 1) { let j = raw.length - 1; while (j > i + 1 && !this.los(raw[i], raw[j])) j--; out.push(raw[j]); i = j; }
    const len = out.reduce((s, p, k) => k ? s + Math.hypot(p[0] - out[k - 1][0], p[1] - out[k - 1][1]) : 0, 0);
    this.planInfo = { ok: true, ms: performance.now() - t0, exp, len, straight: Math.hypot(g[0] - a[0], g[1] - a[1]), pts: out.length };
    return out;
  }
  // pure pursuit: aim at the point 0.35 m further along the path than the closest point to the body
  lookahead(bp) {
    const P = this.path; let best = 0, bd = Infinity, bt = 0;
    for (let k = 0; k + 1 < P.length; k++) { const a = P[k], b = P[k + 1], ex = b[0] - a[0], ez = b[1] - a[1], L2 = ex * ex + ez * ez || 1e-9; const t = Math.max(0, Math.min(1, ((bp[0] - a[0]) * ex + (bp[1] - a[1]) * ez) / L2)); const d = Math.hypot(a[0] + ex * t - bp[0], a[1] + ez * t - bp[1]); if (d < bd) { bd = d; best = k; bt = t; } }
    let rem = 0.35, k = best, t = bt;
    while (k + 1 < P.length) { const a = P[k], b = P[k + 1], L = Math.hypot(b[0] - a[0], b[1] - a[1]), left = L * (1 - t); if (left >= rem) { const f = t + rem / Math.max(L, 1e-9); return [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f]; } rem -= left; k++; t = 0; }
    return P[P.length - 1];
  }
  clearGoals() { this.goals = []; this.navOn = false; this.beaconsDirty = true; }
  // go-to-goal: turn toward the next waypoint, slow down when facing away, stop on arrival
  steer() {
    if (!this.navOn) return [this.opts.v, this.opts.w];
    const g = this.goals[0]; if (!g) return [0, 0];
    const bp = this.bpos(), d = Math.hypot(g[0] - bp[0], g[1] - bp[1]);
    if (d < 0.15) { const done = this.goals.shift(); this.arrived++; if (this.opts.patrol) this.goals.push(done); this.beaconsDirty = true; this.path = null; return this.steer(); }
    let aim = g;
    if (this.opts.avoid && this.pillars.length) {
      if (!this.path || this.pathFor !== g) { this.path = this.plan(bp, g); this.pathFor = g; if (!this.path) { this.blocked = true; return [0, 0.6]; } }
      this.blocked = false; aim = this.lookahead(bp);
    } else { this.path = null; this.planInfo = null; }
    const dx = aim[0] - bp[0], dz = aim[1] - bp[1];
    let err = Math.atan2(-dz, dx) - this.yaw; err = Math.atan2(Math.sin(err), Math.cos(err));
    const vmax = Math.max(0.15, Math.abs(this.opts.v)), w = Math.max(-1.2, Math.min(1.2, 2.2 * err)), v = vmax * Math.max(0, Math.cos(err)) ** 2 * Math.min(1, d / 0.4);
    this.goalDist = d; return [v, w];
  }
  // foothold selection on blocks: keep the foot at least 10 cm inside its tile, so the shin does not cut through
  // the side of a taller neighbour (and the foot never sits on an edge)
  foothold(p) {
    if (this.opts.terrain === 'steps') { const i = Math.floor(p[0] / TILE); return [Math.max(i * TILE + 0.1, Math.min((i + 1) * TILE - 0.1, p[0])), p[1], p[2]]; }
    if (this.opts.terrain !== 'blocks') return p;
    // candidates: the nearest safe point in the target's tile and in each of its 8 neighbours; score = distance from
    // where the gait wanted the foot + a penalty for tiles sunk below their neighbours (the shin of a foot in a pit
    // sweeps through the taller tile beside it as the body moves over)
    const m = 0.1, i0 = Math.floor(p[0] / TILE), j0 = Math.floor(p[2] / TILE), h = (i, j) => this.ground((i + 0.5) * TILE, (j + 0.5) * TILE);
    let best = null, bs = Infinity;
    for (let di = -1; di <= 1; di++) for (let dj = -1; dj <= 1; dj++) {
      const i = i0 + di, j = j0 + dj, x = Math.max(i * TILE + m, Math.min((i + 1) * TILE - m, p[0])), z = Math.max(j * TILE + m, Math.min((j + 1) * TILE - m, p[2])), d = Math.hypot(x - p[0], z - p[2]);
      if (d > 0.13 && (di || dj)) continue;
      let pit = 0; for (const [a, b] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) pit = Math.max(pit, h(i + a, j + b) - h(i, j));
      const sc = d + 2.5 * pit; if (sc < bs) { bs = sc; best = [x, p[1], z]; }
    }
    return best;
  }
  ground(x, z) { return TERRAIN[this.opts.terrain].h(x, z); }
  reset() { this.pitch = this.roll = 0; this.bumps = 0; this.scuffs = 0; this.base = 0; this.terrC = null; this.sw = [0, 0]; this.pos = [0, 0]; this.yaw = 0; this.t = 0; this.phase = 0; this.dist = 0; this.minMargin = Infinity; this.statT = 0; this.allT = 0; for (const L of this.legs) { L.foot = this.foothold(this.toWorld(L.nominal)); L.foot[1] = this.ground(L.foot[0], L.foot[2]); L.stance = true; } this.base = this.legs.reduce((a, L) => a + L.foot[1], 0) / 4; this.update(0); }
  heading(yaw = this.yaw) { return [Math.cos(yaw), -Math.sin(yaw)]; }
  // body frame (x forward, y up, z left) → world, three.js convention for a rotation of `yaw` about +Y
  toWorld([x, y, z], pos, yaw = this.yaw, h = this.h ?? this.Hb ?? H) {
    if (pos === undefined) { pos = this.bpos(); const r = this.roll || 0, p = this.pitch || 0; if (r || p) { const y1 = y * Math.cos(r) - z * Math.sin(r), z1 = y * Math.sin(r) + z * Math.cos(r); const x2 = x * Math.cos(p) - y1 * Math.sin(p), y2 = x * Math.sin(p) + y1 * Math.cos(p); x = x2; y = y2; z = z1; } }
    const c = Math.cos(yaw), s = Math.sin(yaw); return [pos[0] + c * x + s * z, h + y, pos[1] - s * x + c * z]; }
  bpos() { return [this.pos[0] + (this.sw ? this.sw[0] : 0), this.pos[1] + (this.sw ? this.sw[1] : 0)]; }
  toBody([wx, wy, wz]) {
    const c = Math.cos(this.yaw), s = Math.sin(this.yaw), b = this.bpos(), dx = wx - b[0], dz = wz - b[1]; let x = c * dx - s * dz, y = wy - this.h, z = s * dx + c * dz;
    const r = this.roll || 0, p = this.pitch || 0; if (r || p) { const x1 = x * Math.cos(p) + y * Math.sin(p), y1 = -x * Math.sin(p) + y * Math.cos(p); x = x1; y = y1 * Math.cos(r) + z * Math.sin(r); z = -y1 * Math.sin(r) + z * Math.cos(r); }
    return [x, y, z]; }
  gait(vv = this.cmd ? this.cmd[0] : this.opts.v) { const G = (this.type === 'hex' ? HEX_GAITS : GAITS)[this.opts.gait] || (this.type === 'hex' ? HEX_GAITS.tripod : GAITS.trot), v = Math.abs(vv); return { ...G, freq: Math.max(G.freq, v * G.duty / (G.stride || 0.2)) }; } // cap stance travel (0.2 m, walk 0.21 m)
  update(dt) {
    let [v, w] = this.steer();
    // never step toward a pillar that is already close: stop, turn to walk along its side (the side nearer the
    // current heading), then go on; without the turn the robot can deadlock facing just past the pillar's edge
    { const hd0 = this.heading(); for (const pl of this.pillars || []) { const dx = pl.x - this.pos[0], dz = pl.z - this.pos[1], d = Math.hypot(dx, dz);
      if (d < pl.r + 0.34 && v > 0 && (hd0[0] * dx + hd0[1] * dz) / d > 0.2) {
        const tx = -dz / d, tz = dx / d, sgn = hd0[0] * tx + hd0[1] * tz >= 0 ? 1 : -1, want = Math.atan2(-tz * sgn, tx * sgn); let e = want - this.yaw; e = Math.atan2(Math.sin(e), Math.cos(e));
        v = 0; w = Math.max(-1.2, Math.min(1.2, 2.2 * e) + Math.sign(e) * 0.2); } } }
    this.cmd = [v, w]; const G = this.gait(v);
    this.t += dt; this.phase = (this.phase + dt * G.freq) % 1;
    this.yaw += w * dt; const hd = this.heading(); this.pos[0] += hd[0] * v * dt; this.pos[1] += hd[1] * v * dt; this.dist += Math.abs(v) * dt;
    for (const pl of this.pillars || []) { const dx = this.pos[0] - pl.x, dz = this.pos[1] - pl.z, d = Math.hypot(dx, dz), R = pl.r + 0.3; if (d < R && d > 1e-6) { this.pos[0] = pl.x + dx / d * R; this.pos[1] = pl.z + dz / d * R; if (!pl.touching) this.bumps = (this.bumps || 0) + 1; pl.touching = true; } else if (d >= R + 0.02) pl.touching = false; }
    // body rides at the mean foot height (low-passed), so the legs share the terrain's ups and downs
    const mean = this.legs.reduce((a, L) => a + (L.stance ? L.foot[1] : this.ground(L.foot[0], L.foot[2])), 0) / this.legs.length; this.base += (mean - this.base) * Math.min(1, dt * 6);
    this.h = this.base + (this.Hb ?? H) + (this.opts.terrain === 'blocks' ? (this.rideUp ?? (this.type === 'hex' ? HEXRIDE : 0.03)) : 0) + (this.opts.gait === 'bound' ? 0.012 * Math.sin(this.phase * 4 * Math.PI) : 0.006 * Math.cos(this.phase * 4 * Math.PI));
    // body attitude: pitch from front-vs-hind foot heights, roll from left-vs-right (low-passed, capped at 20°)
    { let pt = 0, rt = 0;
      if (this.opts.tilt) {
        const hgt = L => L.stance ? L.foot[1] : this.ground(L.foot[0], L.foot[2]), F = this.legs.filter(L => L.hip[0] > 0), Hd = this.legs.filter(L => L.hip[0] < 0), Lf = this.legs.filter(L => L.hip[2] > 0), Rt = this.legs.filter(L => L.hip[2] < 0), avg = (A, f) => A.reduce((a, L) => a + f(L), 0) / A.length;
        const c = Math.cos(this.yaw), s = Math.sin(this.yaw), bx = L => c * (L.foot[0] - this.pos[0]) - s * (L.foot[2] - this.pos[1]), bz = L => s * (L.foot[0] - this.pos[0]) + c * (L.foot[2] - this.pos[1]);
        pt = Math.atan2(avg(F, hgt) - avg(Hd, hgt), Math.max(0.2, avg(F, bx) - avg(Hd, bx))); rt = -Math.atan2(avg(Lf, hgt) - avg(Rt, hgt), Math.max(0.1, avg(Lf, bz) - avg(Rt, bz)));
        const cap = 0.35; pt = Math.max(-cap, Math.min(cap, pt)); rt = Math.max(-cap, Math.min(cap, rt));
      }
      const kk = Math.min(1, dt * 5); this.pitch = (this.pitch || 0) + (pt - (this.pitch || 0)) * kk; this.roll = (this.roll || 0) + (rt - (this.roll || 0)) * kk; }
    const Tst = G.duty / G.freq, Tsw = (1 - G.duty) / G.freq;
    // body sway (static walk): move the body toward the centroid of the three feet that stay down while the
    // next leg swings, so the centre of mass is inside their triangle before that foot lifts
    let tgt = [0, 0];
    if (G.sway && this.opts.sway) {
      let next = 0, best = Infinity;
      this.legs.forEach((L, i) => { const p = (this.phase + G.off[i]) % 1, till = p >= G.duty ? 0 : G.duty - p; if (till < best) { best = till; next = i; } });
      const others = this.legs.filter((_, i) => i !== next), cx = others.reduce((a, L) => a + L.foot[0], 0) / 3, cz = others.reduce((a, L) => a + L.foot[2], 0) / 3;
      tgt = [cx - this.pos[0], cz - this.pos[1]]; const n = Math.hypot(...tgt), cap = 0.1; if (n > cap) tgt = tgt.map(v => v * cap / n);
    }
    const k = Math.min(1, dt * 14); this.sw = [this.sw[0] + (tgt[0] - this.sw[0]) * k, this.sw[1] + (tgt[1] - this.sw[1]) * k];
    this.legs.forEach((L, i) => {
      const p = (this.phase + G.off[i]) % 1, stance = p < G.duty;
      if (stance && !L.stance) { L.foot = [L.foot[0], this.ground(L.foot[0], L.foot[2]), L.foot[2]]; this.footprint(L.foot); }   // touchdown: pin it
      if (!stance && L.stance) L.lift = L.foot.slice();                                            // lift-off
      L.stance = stance;
      if (!stance) {
        const s = (p - G.duty) / (1 - G.duty), rem = (1 - s) * Tsw, yaw2 = this.yaw + w * rem, hd2 = this.heading(yaw2);
        const pos2 = [this.pos[0] + hd[0] * v * rem, this.pos[1] + hd[1] * v * rem];
        const nom = this.toWorld(L.nominal, pos2, yaw2, H), tgt = this.foothold([nom[0] + hd2[0] * v * Tst / 2, 0, nom[2] + hd2[1] * v * Tst / 2]); tgt[1] = this.ground(tgt[0], tgt[2]);
        // lift, carry, lower: the foot rises first, moves across at full height, then comes down, so it clears block edges
        const e = smooth(Math.max(0, Math.min(1, (s - 0.18) / 0.64))), x = L.lift[0] + (tgt[0] - L.lift[0]) * e, z = L.lift[2] + (tgt[2] - L.lift[2]) * e;
        let top = Math.max(L.lift[1], tgt[1]); for (let k = 1; k < 10; k++) { const f = k / 10; top = Math.max(top, this.ground(L.lift[0] + (tgt[0] - L.lift[0]) * f, L.lift[2] + (tgt[2] - L.lift[2]) * f)); }
        const peak = top + this.opts.lift, y = s < 0.5 ? L.lift[1] + (peak - L.lift[1]) * smooth(Math.min(1, s / 0.22)) : tgt[1] + (peak - tgt[1]) * smooth(Math.min(1, (1 - s) / 0.22));
        L.foot = [x, y, z];
        if (s > 0.02 && s < 0.98 && y < this.ground(x, z) - 0.002) this.scuffs++;
      }
      this.solveLeg(L);
    });
    this.stability(dt);
    if (this.pillars.length) { const bp = this.bpos(); for (const p of this.pillars) { for (const L of this.legs) this.minClr = Math.min(this.minClr, Math.hypot(L.foot[0] - p.x, L.foot[2] - p.z) - p.r); this.minClr = Math.min(this.minClr, Math.hypot(bp[0] - p.x, bp[1] - p.z) - p.r - 0.15); } }
  }
  // closed-form leg IK in the body frame: abduction from the lateral offset, then a planar 2-link solve
  solveLeg(L) {
    // L.foot is the contact point; the leg ends at the toe ball's centre, one radius above it, so the ball rests on the ground instead of half inside it
    const f = this.toBody([L.foot[0], L.foot[1] + TOE_R, L.foot[2]]), r = [f[0] - L.hip[0], f[1] - L.hip[1], f[2] - L.hip[2]];
    const ab = Math.atan2(r[2], -r[1]), d = Math.hypot(r[1], r[2]); let x = r[0], dd = d, D = Math.hypot(x, dd);
    const Dmax = L1 + L2 - 1e-3; if (D > Dmax) { x *= Dmax / D; dd *= Dmax / D; D = Dmax; } L.reachOK = Math.hypot(r[0], d) <= L1 + L2;
    const a = Math.atan2(x, dd), b = Math.acos(Math.max(-1, Math.min(1, (L1 * L1 + D * D - L2 * L2) / (2 * L1 * D))));
    const th = a + L.kd * b, knee = Math.PI - Math.acos(Math.max(-1, Math.min(1, (L1 * L1 + L2 * L2 - D * D) / (2 * L1 * L2))));
    L.q = [ab, th, L.kd * knee];
    const u = [0, -Math.cos(ab), Math.sin(ab)], hip = this.toWorld(L.hip);
    const kb = [L.hip[0] + L1 * Math.sin(th), L.hip[1] + u[1] * L1 * Math.cos(th), L.hip[2] + u[2] * L1 * Math.cos(th)];
    const fb = [L.hip[0] + x, L.hip[1] + u[1] * dd, L.hip[2] + u[2] * dd];
    L.P = [hip, this.toWorld([kb[0], kb[1], kb[2]]), this.toWorld([fb[0], fb[1], fb[2]])];
  }
  // static stability margin: signed distance from the centre-of-mass projection to the support polygon's edges
  stability(dt) {
    const pts = this.legs.filter(L => L.stance).map(L => [L.foot[0], L.foot[2]]), c = this.bpos();
    this.nStance = pts.length; this.margin = null;
    if (pts.length >= 3) {
      const m = [pts.reduce((a, p) => a + p[0], 0) / pts.length, pts.reduce((a, p) => a + p[1], 0) / pts.length];
      pts.sort((p, q) => Math.atan2(p[1] - m[1], p[0] - m[0]) - Math.atan2(q[1] - m[1], q[0] - m[0]));
      let mg = Infinity;
      for (let i = 0; i < pts.length; i++) { const a = pts[i], b = pts[(i + 1) % pts.length], ex = b[0] - a[0], ez = b[1] - a[1], L = Math.hypot(ex, ez); mg = Math.min(mg, (ex * (c[1] - a[1]) - ez * (c[0] - a[0])) / L); }
      this.margin = mg;
    }
    this.poly = pts;
    if (this.t > 1.5) { this.allT += dt; if (this.margin != null && this.margin > 0) this.statT += dt; if (this.margin != null) this.minMargin = Math.min(this.minMargin, this.margin); }
  }
  footprint(p) { const m = this.prints[this.printK++ % this.prints.length]; m.position.set(p[0], p[1] + 0.004, p[2]); m.userData.born = this.t; }
  sync() {
    const V = a => new THREE.Vector3(...a), up = new THREE.Vector3(0, 1, 0), rainbow = document.documentElement.dataset.theme === 'rainbow';
    const bp = this.bpos(); this.body.position.set(bp[0], this.h, bp[1]); this.body.rotation.set(this.roll || 0, this.yaw, this.pitch || 0, 'YZX');
    const bone = (m, a, b) => { const d = V(b).sub(V(a)), L = d.length(); m.position.copy(V(a)).addScaledVector(d, 0.5); m.scale.set(1, L, 1); m.quaternion.setFromUnitVectors(up, d.normalize()); };
    const axis = new THREE.Vector3(...this.toWorld([1, 0, 0])).sub(new THREE.Vector3(...this.toWorld([0, 0, 0]))).normalize(), side = new THREE.Vector3(...this.toWorld([0, 0, 1])).sub(new THREE.Vector3(...this.toWorld([0, 0, 0]))).normalize();
    this.legs.forEach(L => {
      const [hp, kp, fp] = L.P; bone(L.thigh, hp, kp); bone(L.shin, kp, fp);
      L.hipBall.position.set(...hp); L.kneeBall.position.set(...kp); L.toe.position.set(...fp);
      L.hipRing.position.set(...hp); L.hipRing.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), axis);
      L.kneeRing.position.set(...kp); L.kneeRing.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), side);
      const c = L.stance ? (rainbow ? 0x4ade80 : 0x38bdf8) : 0xf472b6; L.toe.material.color.set(c); L.toe.material.emissive.set(c);
    });
    // support polygon
    const show = this.opts.poly && this.poly.length >= 2; this.polyFill.visible = this.polyLine.visible = show;
    if (show) {
      const P = this.poly.map(([x, z]) => [x, this.ground(x, z) + 0.006, z]), fan = [];
      for (let i = 1; i + 1 < P.length; i++) fan.push(...P[0], ...P[i], ...P[i + 1]);
      this.polyFill.geometry.setAttribute('position', new THREE.Float32BufferAttribute(fan, 3)); this.polyFill.geometry.computeBoundingSphere();
      this.polyLine.geometry.setAttribute('position', new THREE.Float32BufferAttribute(P.flat(), 3)); this.polyLine.geometry.computeBoundingSphere();
      const stable = this.margin != null && this.margin > 0, col = stable ? 0x38bdf8 : 0xf472b6;
      this.polyFill.material.color.set(col); this.polyLine.material.color.set(stable ? 0x0284c7 : 0xdb2777);
    }
    this.com.position.set(bp[0], this.ground(bp[0], bp[1]) + 0.008, bp[1]); this.com.visible = this.opts.poly;
    for (const m of this.prints) { m.renderOrder = 2; const age = this.t - (m.userData.born ?? -99); m.material.opacity = this.opts.prints ? Math.max(0, 0.7 * (1 - age / 6)) : 0; m.material.color.set(rainbow ? new THREE.Color().setHSL((age * 0.15 + 0.5) % 1, 0.8, 0.6) : 0x38bdf8); }
    // camera and shadow follow the robot
    const b = new THREE.Vector3(this.pos[0], 0.2, this.pos[1]), d = b.clone().sub(this.orbit.target); this.cam.position.add(d); this.orbit.target.copy(b);
    this.buildTerrain();
    if (this.beaconsDirty) {
      this.beaconsDirty = false; this.beacons.clear();
      this.goals.forEach((g, i) => {
        const y = this.ground(g[0], g[1]), first = i === 0, col = first ? 0xec4899 : 0x0ea5e9, b = new THREE.Group(); b.position.set(g[0], y, g[1]);
        const ring = new THREE.Mesh(new THREE.TorusGeometry(0.09, 0.008, 8, 40), new THREE.MeshStandardMaterial({ color: col, emissive: col, emissiveIntensity: 1.6, toneMapped: false })); ring.rotation.x = Math.PI / 2; ring.position.y = 0.01;
        const beam = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.022, 0.6, 16, 1, true), new THREE.MeshBasicMaterial({ color: col, transparent: true, opacity: 0.35, depthWrite: false, side: THREE.DoubleSide })); beam.position.y = 0.3;
        const dot = new THREE.Mesh(new THREE.SphereGeometry(0.014, 16, 10), ring.material); dot.position.y = 0.61;
        b.add(ring, beam, dot); b.userData.ring = ring; this.beacons.add(b);
      });
    }
    this.beacons.children.forEach((b, i) => { const k = 1 + 0.15 * Math.sin(this.t * 4 + i); b.userData.ring.scale.set(k, k, 1); });
    const pts2 = this.goals.length ? [[bp[0], bp[1]], ...(this.path && this.pathFor === this.goals[0] ? this.path.slice(1) : []), ...this.goals] : [], rp = pts2.map(q => [q[0], this.ground(q[0], q[1]) + 0.01, q[1]]);
    if (this.opts.patrol && this.goals.length > 1) rp.push(rp[rp.length - this.goals.length]);
    this.route.visible = rp.length > 1; if (this.route.visible) { this.route.geometry.setAttribute('position', new THREE.Float32BufferAttribute(rp.flat(), 3)); this.route.computeLineDistances(); this.route.geometry.computeBoundingSphere(); }
    this.sun.position.set(this.pos[0] + 2, 4, this.pos[1] + 1.5); this.sun.target.position.set(this.pos[0], 0, this.pos[1]);
  }
  // rebuild the visible terrain patch when the robot moves 2 m from its centre (or the terrain/theme changes)
  buildTerrain(force) {
    const t = this.opts.terrain, bp = this.bpos();
    this.hills.visible = this.hillLines.visible = t === 'hills'; this.blocks.visible = t === 'blocks' || t === 'steps'; this.grid.visible = t !== 'hills';
    if (t === 'flat') return;
    if (!force && this.terrC && this.terrC.t === t && Math.hypot(bp[0] - this.terrC.x, bp[1] - this.terrC.z) < 2) return;
    const cx = Math.round(bp[0] / TILE) * TILE, cz = Math.round(bp[1] / TILE) * TILE; this.terrC = { t, x: cx, z: cz };
    const rainbow = document.documentElement.dataset.theme === 'rainbow', col = new THREE.Color(), lo = new THREE.Color(0xf1f7fd), hi = new THREE.Color(0x7dd3fc);
    if (t === 'hills') {
      const g = this.hills.geometry, P = g.attributes.position, C = g.attributes.color, base = g.userData.base || (g.userData.base = Float32Array.from(P.array));
      for (let i = 0; i < P.count; i++) {
        const x = base[i * 3] + cx, z = base[i * 3 + 2] + cz, y = this.ground(x, z), f = (y + 0.07) / 0.14;
        P.setXYZ(i, x, y, z);
        if (rainbow) col.setHSL((0.5 + f * 0.45) % 1, 0.75, 0.82 - f * 0.12); else col.copy(lo).lerp(hi, Math.max(0, Math.min(1, f)) ** 1.4);
        C.setXYZ(i, col.r, col.g, col.b);
      }
      P.needsUpdate = C.needsUpdate = true; g.computeVertexNormals(); g.computeBoundingSphere();
      const W = this.hillLines.geometry.attributes.position, wb = this.hillLines.geometry.userData.base || (this.hillLines.geometry.userData.base = Float32Array.from(W.array));
      for (let i = 0; i < W.count; i++) { const x = wb[i * 3] + cx, z = wb[i * 3 + 2] + cz; W.setXYZ(i, x, this.ground(x, z) + 0.003, z); }
      W.needsUpdate = true; this.hillLines.geometry.computeBoundingSphere();
    } else {
      const n = Math.sqrt(this.nBlk), m = new THREE.Matrix4(); let k = 0;
      for (let a = 0; a < n; a++) for (let b = 0; b < n; b++) {
        const x = cx + (a - n / 2 + 0.5) * TILE, z = cz + (b - n / 2 + 0.5) * TILE, y = this.ground(x, z);
        m.makeScale(1, Math.max(0.002, y), t === 'steps' ? 1 / 0.94 : 1).setPosition(x, Math.max(0.002, y) / 2, z); this.blocks.setMatrixAt(k, m);
        const yn = t === 'steps' ? y / 0.27 : y / 0.09, odd = t === 'steps' && (((Math.floor(x / TILE) % 2) + 2) % 2) ? 0.06 : 0; if (rainbow) col.setHSL((0.5 + yn * 0.45) % 1, 0.7, 0.86 - odd); else col.copy(lo).lerp(hi, Math.min(1, yn * 0.8 + odd * 2)); this.blocks.setColorAt(k++, col);
      }
      this.blocks.instanceMatrix.needsUpdate = true; this.blocks.instanceColor.needsUpdate = true; this.blocks.computeBoundingSphere();
    }
  }
  setTerrain(t) { this.opts.terrain = t; this.reset(); this.buildTerrain(true); this.drawPillars(); }
  setTheme() { this.buildTerrain(true); this.drawPillars(); this.legs.forEach((L, i) => { const c = this.ledColor(i); for (const r of [L.hipRing, L.kneeRing]) { r.material.color.copy(c); r.material.emissive.copy(c); } }); }
  resize() { const w = this.host.clientWidth, h = this.host.clientHeight; if (!w || !h) return; this.renderer.setSize(w, h); this.cam.aspect = w / h; this.cam.updateProjectionMatrix(); }
  frame(dt) { this.update(dt); this.sync(); this.orbit.update(); this.renderer.render(this.scene, this.cam); }
  stats() {
    const G = this.gait();
    return { type: this.type, nLegs: this.legs.length, pitch: (this.pitch || 0) * 57.3, roll: (this.roll || 0) * 57.3, gait: G.name, duty: G.duty, freq: G.freq, n: this.nStance, margin: this.margin, minMargin: Number.isFinite(this.minMargin) ? this.minMargin : null, staticShare: this.allT ? this.statT / this.allT : null, dist: this.dist, q: this.legs.flatMap(L => L.q), reach: this.legs.every(L => L.reachOK), terrain: TERRAIN[this.opts.terrain].name, scuffs: this.scuffs, bumps: this.bumps || 0, base: this.base, goals: this.goals.length, nav: !!this.navOn, goalDist: this.goals.length ? this.goalDist : null, pillars: this.pillars.length, plan: this.planInfo, blocked: !!this.blocked, minClr: Number.isFinite(this.minClr) ? this.minClr : null, arrived: this.arrived, cmdV: this.cmd ? this.cmd[0] : 0 };
  }
}
