// 3D view (three.js, lazy-loaded from CDN): glass walls extruded from the grid, a rover, and a 16-layer
// spinning-LiDAR point cloud computed from the 2D world (vertical walls, flat floor). Same simulation as the
// 2D sheet; only the drawing differs.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { castRay } from './robot.js';

const WALL_H = 5;           // cells (1.25 m)
const SENSOR_Z = 1.6;       // cells (0.4 m)
const LAYERS = Array.from({ length: 16 }, (_, i) => (-15 + i * 2) * Math.PI / 180); // VLP-16 style
const rainbow = () => document.documentElement.dataset.theme === 'rainbow';

function dotTexture() { // soft round point sprite
  const c = document.createElement('canvas'); c.width = c.height = 64; const g = c.getContext('2d');
  const r = g.createRadialGradient(32, 32, 0, 32, 32, 32); r.addColorStop(0, 'rgba(255,255,255,1)'); r.addColorStop(0.45, 'rgba(255,255,255,0.95)'); r.addColorStop(1, 'rgba(255,255,255,0)');
  g.fillStyle = r; g.fillRect(0, 0, 64, 64); const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; return t;
}

export class View3D {
  constructor(host) {
    this.host = host;
    const R = this.renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
    R.setPixelRatio(Math.min(2, devicePixelRatio)); R.outputColorSpace = THREE.SRGBColorSpace; R.toneMapping = THREE.ACESFilmicToneMapping;
    R.shadowMap.enabled = true; R.shadowMap.type = THREE.PCFSoftShadowMap;
    host.appendChild(R.domElement);
    const S = this.scene = new THREE.Scene(); S.background = new THREE.Color('#f4f9fe'); S.fog = new THREE.Fog('#f4f9fe', 90, 220);
    const pm = new THREE.PMREMGenerator(R); S.environment = pm.fromScene(new RoomEnvironment(), 0.04).texture; S.environmentIntensity = 0.5;
    this.camera = new THREE.PerspectiveCamera(42, 1, 0.1, 1000);
    this.controls = new OrbitControls(this.camera, R.domElement); this.controls.enableDamping = true; this.controls.maxPolarAngle = Math.PI * 0.48;
    S.add(new THREE.HemisphereLight('#ffffff', '#cfe0f0', 1.7));
    const sun = this.sun = new THREE.DirectionalLight('#ffffff', 1.9); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -60, right: 60, top: 40, bottom: -40, near: 1, far: 220 }); sun.shadow.bias = -0.0005; S.add(sun, sun.target);
    const rim = new THREE.DirectionalLight('#7dd3fc', 0.8); rim.position.set(80, 40, 90); S.add(rim);
    this.world = new THREE.Group(); S.add(this.world);
    // rover: glossy shell, two drive wheels + caster, a spinning LiDAR puck with an LED ring, a headlight
    const white = new THREE.MeshPhysicalMaterial({ color: '#ffffff', roughness: 0.25, clearcoat: 1, clearcoatRoughness: 0.12 });
    const dark = new THREE.MeshStandardMaterial({ color: '#1e293b', roughness: 0.6 });
    this.led = new THREE.MeshStandardMaterial({ color: '#38bdf8', emissive: '#38bdf8', emissiveIntensity: 2, toneMapped: false });
    const r = this.robot = new THREE.Group();
    const shell = new THREE.Mesh(new THREE.CylinderGeometry(0.95, 1.0, 0.7, 40), white); shell.position.y = 0.6; shell.castShadow = true; r.add(shell);
    const dome = new THREE.Mesh(new THREE.SphereGeometry(0.95, 40, 16, 0, Math.PI * 2, 0, Math.PI / 2), white); dome.scale.y = 0.35; dome.position.y = 0.95; dome.castShadow = true; r.add(dome);
    const band = new THREE.Mesh(new THREE.TorusGeometry(0.98, 0.04, 8, 60), this.led); band.rotation.x = Math.PI / 2; band.position.y = 0.55; r.add(band);
    for (const s of [-1, 1]) { const w = new THREE.Mesh(new THREE.CylinderGeometry(0.42, 0.42, 0.22, 28), dark); w.rotation.x = Math.PI / 2; w.position.set(0, 0.42, s * 0.98); w.castShadow = true; r.add(w); }
    const caster = new THREE.Mesh(new THREE.SphereGeometry(0.16, 16, 10), dark); caster.position.set(-0.7, 0.16, 0); r.add(caster);
    const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.12, 0.12, 0.45, 16), dark); mast.position.y = 1.25; r.add(mast);
    this.puck = new THREE.Group(); this.puck.position.y = SENSOR_Z; r.add(this.puck);
    const can = new THREE.Mesh(new THREE.CylinderGeometry(0.34, 0.34, 0.36, 32), dark); can.castShadow = true; this.puck.add(can);
    const ring = new THREE.Mesh(new THREE.TorusGeometry(0.35, 0.035, 8, 40), this.led); ring.rotation.x = Math.PI / 2; this.puck.add(ring);
    const win = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.16, 0.3), new THREE.MeshStandardMaterial({ color: '#f472b6', emissive: '#f472b6', emissiveIntensity: 2.2, toneMapped: false })); win.position.x = 0.33; this.puck.add(win);
    const lamp = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.14, 0.5), this.led); lamp.position.set(0.98, 0.65, 0); r.add(lamp);
    const beam = new THREE.Mesh(new THREE.ConeGeometry(1.4, 5, 32, 1, true), new THREE.MeshBasicMaterial({ color: '#7dd3fc', transparent: true, opacity: 0.07, depthWrite: false, side: THREE.DoubleSide }));
    beam.rotation.z = Math.PI / 2; beam.position.set(3.5, 0.55, 0); r.add(beam);
    S.add(r);
    // point cloud with soft round dots, coloured by height
    this.maxPts = 16 * 360;
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(this.maxPts * 3), 3));
    g.setAttribute('color', new THREE.BufferAttribute(new Float32Array(this.maxPts * 3), 3));
    this.cloud = new THREE.Points(g, new THREE.PointsMaterial({ size: 0.42, vertexColors: true, sizeAttenuation: true, map: dotTexture(), transparent: true, alphaTest: 0.05, depthWrite: false }));
    this.cloud.frustumCulled = false; S.add(this.cloud);
    // horizontal-layer beams, fading out with distance
    const NB = 180; this.nBeams = NB;
    const bg = new THREE.BufferGeometry(); bg.setAttribute('position', new THREE.BufferAttribute(new Float32Array(NB * 6), 3)); bg.setAttribute('color', new THREE.BufferAttribute(new Float32Array(NB * 6), 3));
    this.beams = new THREE.LineSegments(bg, new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.55 })); this.beams.frustumCulled = false; S.add(this.beams);
    this.trailLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: '#0ea5e9' })); S.add(this.trailLine);
    this.pathLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineDashedMaterial({ color: '#334155', dashSize: 0.6, gapSize: 0.4 })); S.add(this.pathLine);
    this.moverGroup = new THREE.Group(); S.add(this.moverGroup);
    this.follow = true; this.chase = false; this.rays = true; this.spin = 0; this.t = 0;
    this.resize();
    this.ro = new ResizeObserver(() => this.resize()); this.ro.observe(host);
  }
  resize() { const r = this.host.getBoundingClientRect(); if (!r.width) return; this.renderer.setSize(r.width, r.height); this.camera.aspect = r.width / r.height; this.camera.updateProjectionMatrix(); }
  // world coords: x → x, grid y → z
  setWorld(grid, goal, waypoints = []) {
    this.grid = grid; this.world.clear();
    const W = grid.w, H = grid.h, rb = rainbow();
    this.sun.position.set(W / 2 - 40, 90, H / 2 - 30); this.sun.target.position.set(W / 2, 0, H / 2); this.sun.target.updateMatrixWorld();
    // floor: white with a faint ice grid, terrain tinted in
    const cv = document.createElement('canvas'); cv.width = W * 8; cv.height = H * 8; const c = cv.getContext('2d');
    c.fillStyle = '#ffffff'; c.fillRect(0, 0, cv.width, cv.height);
    if (grid.t && grid.t.some(v => v)) {
      const fill = [null, '#dcf5e8', '#e4e2fb'];
      for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) { const t = grid.t[y * W + x]; if (t) { c.fillStyle = fill[t]; c.fillRect(x * 8, y * 8, 8, 8); } }
      c.lineWidth = 1;
      for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
        const t = grid.t[y * W + x]; if (!t || (x + y) % 2) continue; const X = x * 8, Y = y * 8;
        c.beginPath();
        if (t === 1) { c.strokeStyle = 'rgba(16,150,100,0.5)'; c.moveTo(X + 2, Y + 3); c.lineTo(X + 4, Y + 6); c.lineTo(X + 6, Y + 3); }
        else { c.strokeStyle = 'rgba(109,40,217,0.45)'; c.moveTo(X, Y + 4); c.quadraticCurveTo(X + 2, Y + 2, X + 4, Y + 4); c.quadraticCurveTo(X + 6, Y + 6, X + 8, Y + 4); }
        c.stroke();
      }
    }
    c.strokeStyle = 'rgba(14,165,233,0.10)'; for (let x = 0; x <= W; x++) { c.beginPath(); c.moveTo(x * 8, 0); c.lineTo(x * 8, cv.height); c.stroke(); } for (let y = 0; y <= H; y++) { c.beginPath(); c.moveTo(0, y * 8); c.lineTo(cv.width, y * 8); c.stroke(); }
    c.strokeStyle = 'rgba(14,165,233,0.22)'; for (let x = 0; x <= W; x += 4) { c.beginPath(); c.moveTo(x * 8, 0); c.lineTo(x * 8, cv.height); c.stroke(); } for (let y = 0; y <= H; y += 4) { c.beginPath(); c.moveTo(0, y * 8); c.lineTo(cv.width, y * 8); c.stroke(); }
    const tex = new THREE.CanvasTexture(cv); tex.colorSpace = THREE.SRGBColorSpace; tex.anisotropy = 8;
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(W, H), new THREE.MeshStandardMaterial({ map: tex, roughness: 0.9 }));
    floor.rotation.x = -Math.PI / 2; floor.position.set(W / 2, 0, H / 2); floor.receiveShadow = true; this.world.add(floor);
    // walls: frosted glass cells, so the robot and its scan stay visible behind them
    let n = 0; for (let i = 0; i < W * H; i++) if (grid.c[i] === 1) n++;
    const glass = new THREE.MeshPhysicalMaterial({ color: '#d6ebfb', roughness: 0.2, transmission: 0.3, thickness: 1, transparent: true, opacity: 0.6, clearcoat: 0.6 });
    const inst = new THREE.InstancedMesh(new THREE.BoxGeometry(1, WALL_H, 1), glass, n); inst.castShadow = true; inst.receiveShadow = true;
    const m = new THREE.Matrix4(); let k = 0;
    for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) if (grid.c[y * W + x] === 1) { m.makeTranslation(x + 0.5, WALL_H / 2, y + 0.5); inst.setMatrixAt(k++, m); }
    this.world.add(inst);
    // LED edges: glowing top outline, faint base and corner lines
    const top = [], low = [], occ = (x, y) => x >= 0 && y >= 0 && x < W && y < H && grid.c[y * W + x] === 1;
    const seg = (x0, z0, x1, z1) => { top.push(x0, WALL_H + 0.01, z0, x1, WALL_H + 0.01, z1); low.push(x0, 0.02, z0, x1, 0.02, z1); };
    for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
      if (!occ(x, y)) continue;
      if (!occ(x, y - 1)) seg(x, y, x + 1, y); if (!occ(x, y + 1)) seg(x, y + 1, x + 1, y + 1);
      if (!occ(x - 1, y)) seg(x, y, x, y + 1); if (!occ(x + 1, y)) seg(x + 1, y, x + 1, y + 1);
      for (const [dx, dy] of [[0, 0], [1, 0], [0, 1], [1, 1]]) { const a = occ(x + (dx ? 1 : -1), y), b = occ(x, y + (dy ? 1 : -1)); if (!a && !b) low.push(x + dx, 0, y + dy, x + dx, WALL_H, y + dy); }
    }
    const tg = new THREE.BufferGeometry(); tg.setAttribute('position', new THREE.Float32BufferAttribute(top, 3));
    if (rb) { const cols = []; for (let i = 0; i < top.length / 3; i++) { const cc = new THREE.Color().setHSL(((top[i * 3] / W) * 0.8 + (top[i * 3 + 2] / H) * 0.2) % 1, 0.9, 0.55); cols.push(cc.r, cc.g, cc.b); } tg.setAttribute('color', new THREE.Float32BufferAttribute(cols, 3)); }
    this.world.add(new THREE.LineSegments(tg, new THREE.LineBasicMaterial({ color: rb ? '#ffffff' : '#0ea5e9', vertexColors: rb })));
    const lg = new THREE.BufferGeometry(); lg.setAttribute('position', new THREE.Float32BufferAttribute(low, 3));
    this.world.add(new THREE.LineSegments(lg, new THREE.LineBasicMaterial({ color: '#7dd3fc', transparent: true, opacity: 0.5 })));
    // numbered stop posts
    waypoints.forEach((q, i) => {
      const x = q[0] + 0.5, z = q[1] + 0.5;
      const post = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.05, 2.6, 8), new THREE.MeshBasicMaterial({ color: '#6366f1' })); post.position.set(x, 1.3, z); this.world.add(post);
      const ring = new THREE.Mesh(new THREE.TorusGeometry(0.75, 0.06, 8, 40), new THREE.MeshStandardMaterial({ color: '#6366f1', emissive: '#6366f1', emissiveIntensity: 1.5, toneMapped: false })); ring.rotation.x = -Math.PI / 2; ring.position.set(x, 0.05, z); this.world.add(ring);
      const lc = document.createElement('canvas'); lc.width = lc.height = 64; const gg = lc.getContext('2d');
      gg.fillStyle = '#6366f1'; gg.beginPath(); gg.arc(32, 32, 29, 0, 7); gg.fill();
      gg.fillStyle = '#fff'; gg.font = '700 30px "Martian Mono", monospace'; gg.textAlign = 'center'; gg.textBaseline = 'middle'; gg.fillText(String(i + 1), 32, 34);
      const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(lc), depthTest: false })); sp.scale.set(1.5, 1.5, 1); sp.position.set(x, 3.2, z); this.world.add(sp);
    });
    // goal: glowing pink rings and a light pillar
    if (goal) {
      const gx = goal[0] + 0.5, gz = goal[1] + 0.5, pink = new THREE.MeshStandardMaterial({ color: '#ec4899', emissive: '#ec4899', emissiveIntensity: 1.8, toneMapped: false });
      this.goalRings = [0, 1, 2].map(i => { const t = new THREE.Mesh(new THREE.TorusGeometry(1.1, 0.07, 8, 48), pink); t.rotation.x = -Math.PI / 2; t.position.set(gx, 0.06 + i * 0.9, gz); this.world.add(t); return t; });
      const pil = new THREE.Mesh(new THREE.CylinderGeometry(0.25, 0.9, 7, 32, 1, true), new THREE.MeshBasicMaterial({ color: '#f9a8d4', transparent: true, opacity: 0.16, depthWrite: false, side: THREE.DoubleSide })); pil.position.set(gx, 3.5, gz); this.world.add(pil);
    } else this.goalRings = null;
  }
  // 3D LiDAR sweep against the (2D) truth grid + floor
  scan(truth, pose, range, az = 360) {
    const pos = this.cloud.geometry.attributes.position.array, col = this.cloud.geometry.attributes.color.array, rb = rainbow(), cc = new THREE.Color();
    const bp = this.beams.geometry.attributes.position.array, bc = this.beams.geometry.attributes.color.array, bstep = az / this.nBeams;
    let k = 0, nb = 0;
    for (let a = 0; a < az; a++) {
      const th = pose.th + (a / az) * Math.PI * 2;
      const d2 = castRay(truth, pose.x, pose.y, th, range);
      const ca = Math.cos(th), sa = Math.sin(th);
      if (this.rays && a % bstep === 0 && nb < this.nBeams) { // horizontal beam: bright at the sensor, faded at the hit
        const hit = d2 < range; bp.set([pose.x, SENSOR_Z, pose.y, pose.x + ca * d2, SENSOR_Z, pose.y + sa * d2], nb * 6);
        bc.set(hit ? [0.22, 0.74, 0.97, 0.93, 0.29, 0.6] : [0.49, 0.83, 0.99, 0.95, 0.97, 1], nb * 6); nb++;
      }
      for (const el of LAYERS) {
        const t = Math.tan(el); let hd, z;
        if (el < 0) { const df = SENSOR_Z / -t; if (df < d2) { hd = df; z = 0; } else { hd = d2; z = SENSOR_Z + d2 * t; } }
        else { z = SENSOR_Z + d2 * t; if (z > WALL_H || d2 >= range) continue; hd = d2; }
        if (hd >= range) continue;
        pos[k * 3] = pose.x + ca * hd; pos[k * 3 + 1] = z + 0.03; pos[k * 3 + 2] = pose.y + sa * hd;
        // colour by height: floor = pale ice, walls ice → violet → pink with height (rainbow: hue sweep)
        const f = Math.min(1, z / WALL_H);
        if (z < 0.05) cc.set(rb ? '#a78bfa' : '#38bdf8'); else if (rb) cc.setHSL((0.5 + f * 0.5 + this.t * 0.03) % 1, 0.9, 0.55); else cc.setHSL(0.55 + f * 0.33, 0.9, 0.55 - f * 0.04);
        col[k * 3] = cc.r; col[k * 3 + 1] = cc.g; col[k * 3 + 2] = cc.b;
        k++; if (k >= this.maxPts) break;
      }
    }
    this.cloud.geometry.setDrawRange(0, k); this.beams.geometry.setDrawRange(0, nb * 2); this.beams.visible = this.rays;
    this.cloud.geometry.attributes.position.needsUpdate = this.cloud.geometry.attributes.color.needsUpdate = true;
    this.beams.geometry.attributes.position.needsUpdate = this.beams.geometry.attributes.color.needsUpdate = true;
    this.nPts = k;
  }
  update({ pose, truth, range, trail, path, movers }) {
    this.t += 1 / 60; this.puck.rotation.y += 0.35;
    this.robot.position.set(pose.x, 0, pose.y); this.robot.rotation.y = -pose.th;
    const rb = rainbow(); this.led.color.set(rb ? new THREE.Color().setHSL((this.t * 0.1) % 1, 0.9, 0.55) : '#38bdf8'); this.led.emissive.copy(this.led.color);
    if (this.goalRings) this.goalRings.forEach((g, i) => { const s = 1 + 0.12 * Math.sin(this.t * 3 + i * 1.2); g.scale.set(s, s, 1); });
    if (!this.placed) { this.camera.position.set(pose.x - 14, 26, pose.y + 22); this.controls.target.set(pose.x, 0, pose.y); this.placed = true; }
    if (truth) this.scan(truth, pose, range);
    const setLine = (line, pts, y) => { if (line.userData.src === pts && line.userData.n === pts.length) return; line.userData.src = pts; line.userData.n = pts.length; line.geometry.dispose(); line.geometry = new THREE.BufferGeometry().setFromPoints(pts.map(p => new THREE.Vector3(p[0], y, p[1]))); };
    if (trail && trail.length > 1) setLine(this.trailLine, trail, 0.08);
    if (path && path.length > 1) { setLine(this.pathLine, path, 0.06); this.pathLine.computeLineDistances(); this.pathLine.visible = true; } else this.pathLine.visible = false;
    const ms = movers || [];
    while (this.moverGroup.children.length < ms.length) {
      const b = new THREE.Mesh(new THREE.BoxGeometry(1, 2.4, 1), this.moverMat || (this.moverMat = new THREE.MeshPhysicalMaterial({ color: '#f9a8d4', roughness: 0.3, clearcoat: 1, transparent: true, opacity: 0.9 })));
      b.castShadow = true; b.add(new THREE.LineSegments(new THREE.EdgesGeometry(b.geometry), new THREE.LineBasicMaterial({ color: '#db2777' }))); this.moverGroup.add(b);
    }
    this.moverGroup.children.forEach((b, i) => {
      const m = ms[i]; b.visible = !!m; if (!m) return;
      b.scale.set(m.w + 1, 1, m.h + 1); b.position.set(Math.floor(m.x - m.w / 2) + (m.w + 1) / 2, 1.2, Math.floor(m.y - m.h / 2) + (m.h + 1) / 2);
    });
    if (this.chase) { // ride behind and above the robot, looking along its heading
      const back = new THREE.Vector3(pose.x - Math.cos(pose.th) * 11, 7.5, pose.y - Math.sin(pose.th) * 11), look = new THREE.Vector3(pose.x + Math.cos(pose.th) * 6, 1, pose.y + Math.sin(pose.th) * 6);
      this.camera.position.lerp(back, 0.08); this.controls.target.lerp(look, 0.12);
    } else if (this.follow) {
      const tgt = new THREE.Vector3(pose.x, 0, pose.y);
      const delta = tgt.clone().sub(this.controls.target).multiplyScalar(0.08);
      this.controls.target.add(delta); this.camera.position.add(delta);
    }
  }
  render() { this.controls.update(); this.renderer.render(this.scene, this.camera); }
  dispose() { this.ro.disconnect(); this.renderer.dispose(); this.renderer.domElement.remove(); }
}
