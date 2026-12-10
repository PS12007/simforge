// 3D view (three.js, lazy-loaded from CDN): extruded walls, robot, and a 16-layer
// spinning-LiDAR point cloud computed from the 2D world (vertical walls, flat floor).
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { castRay } from './robot.js';

const WALL_H = 5;           // cells (1.25 m)
const SENSOR_Z = 1.6;       // cells (0.4 m)
const LAYERS = Array.from({ length: 16 }, (_, i) => (-15 + i * 2) * Math.PI / 180); // VLP-16 style

export class View3D {
  constructor(host) {
    this.host = host;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
    this.renderer.setPixelRatio(Math.min(2, devicePixelRatio));
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    host.appendChild(this.renderer.domElement);
    this.scene = new THREE.Scene(); this.scene.background = new THREE.Color((globalThis.SF_PAL?.paper || '#fbf9f3'));
    this.scene.fog = new THREE.Fog((globalThis.SF_PAL?.paper || '#fbf9f3'), 120, 260);
    this.camera = new THREE.PerspectiveCamera(42, 1, 0.1, 1000);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true; this.controls.maxPolarAngle = Math.PI * 0.48;
    this.scene.add(new THREE.HemisphereLight('#ffffff', '#d9d2c0', 2.2));
    const sun = new THREE.DirectionalLight('#fff4e0', 1.6); sun.position.set(-40, 80, -30); this.scene.add(sun);
    this.world = new THREE.Group(); this.scene.add(this.world);
    // robot
    const r = new THREE.Group();
    const body = new THREE.Mesh(new THREE.CylinderGeometry(0.9, 0.9, 0.9, 32), new THREE.MeshStandardMaterial({ color: (globalThis.SF_PAL?.hi || '#fff8ec'), roughness: 0.6 }));
    body.position.y = 0.55; r.add(body);
    const edge = new THREE.LineSegments(new THREE.EdgesGeometry(body.geometry, 30), new THREE.LineBasicMaterial({ color: '#1b2430' })); edge.position.copy(body.position); r.add(edge);
    const head = new THREE.Mesh(new THREE.CylinderGeometry(0.35, 0.35, 0.5, 20), new THREE.MeshStandardMaterial({ color: '#1b2430' })); head.position.y = SENSOR_Z * 0.85; r.add(head);
    const nose = new THREE.Mesh(new THREE.ConeGeometry(0.3, 0.7, 3), new THREE.MeshStandardMaterial({ color: (globalThis.SF_PAL?.acc || '#e2552c') })); nose.rotation.z = -Math.PI / 2; nose.position.set(0.9, 0.6, 0); r.add(nose);
    this.robot = r; this.scene.add(r);
    // point cloud
    this.maxPts = 16 * 360;
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(this.maxPts * 3), 3));
    g.setAttribute('color', new THREE.BufferAttribute(new Float32Array(this.maxPts * 3), 3));
    this.cloud = new THREE.Points(g, new THREE.PointsMaterial({ size: 0.34, vertexColors: true, sizeAttenuation: true }));
    this.scene.add(this.cloud);
    this.trailLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: (globalThis.SF_PAL?.acc || '#e2552c') })); this.scene.add(this.trailLine);
    this.pathLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineDashedMaterial({ color: '#1b2430', dashSize: 0.6, gapSize: 0.4 })); this.scene.add(this.pathLine);
    this.moverGroup = new THREE.Group(); this.scene.add(this.moverGroup);
    this.follow = true; this.spin = 0;
    this.resize();
    this.ro = new ResizeObserver(() => this.resize()); this.ro.observe(host);
  }
  resize() { const r = this.host.getBoundingClientRect(); if (!r.width) return; this.renderer.setSize(r.width, r.height); this.camera.aspect = r.width / r.height; this.camera.updateProjectionMatrix(); }
  // world coords: x → x, grid y → z
  setWorld(grid, goal, waypoints = []) {
    this.grid = grid; this.world.clear();
    const W = grid.w, H = grid.h;
    // floor with drafting grid
    const cv = document.createElement('canvas'); cv.width = W * 8; cv.height = H * 8; const c = cv.getContext('2d');
    c.fillStyle = (globalThis.SF_PAL?.paper || '#fbf9f3'); c.fillRect(0, 0, cv.width, cv.height);
    // terrain painted into the floor texture: grass tufts / mud ripples
    if (grid.t && grid.t.some(v => v)) {
      const fill = [null, '#dfe6cf', '#dccdb5'];
      for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) { const t = grid.t[y * W + x]; if (t) { c.fillStyle = fill[t]; c.fillRect(x * 8, y * 8, 8, 8); } }
      c.lineWidth = 1;
      for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
        const t = grid.t[y * W + x]; if (!t || (x + y) % 2) continue; const X = x * 8, Y = y * 8;
        c.beginPath();
        if (t === 1) { c.strokeStyle = 'rgba(62,110,44,0.6)'; c.moveTo(X + 2, Y + 3); c.lineTo(X + 4, Y + 6); c.lineTo(X + 6, Y + 3); }
        else { c.strokeStyle = 'rgba(110,74,38,0.55)'; c.moveTo(X, Y + 4); c.quadraticCurveTo(X + 2, Y + 2, X + 4, Y + 4); c.quadraticCurveTo(X + 6, Y + 6, X + 8, Y + 4); }
        c.stroke();
      }
    }
    c.strokeStyle = 'rgba(31,78,140,0.10)'; for (let x = 0; x <= W; x++) { c.beginPath(); c.moveTo(x * 8, 0); c.lineTo(x * 8, cv.height); c.stroke(); } for (let y = 0; y <= H; y++) { c.beginPath(); c.moveTo(0, y * 8); c.lineTo(cv.width, y * 8); c.stroke(); }
    c.strokeStyle = 'rgba(31,78,140,0.25)'; for (let x = 0; x <= W; x += 4) { c.beginPath(); c.moveTo(x * 8, 0); c.lineTo(x * 8, cv.height); c.stroke(); } for (let y = 0; y <= H; y += 4) { c.beginPath(); c.moveTo(0, y * 8); c.lineTo(cv.width, y * 8); c.stroke(); }
    const tex = new THREE.CanvasTexture(cv); tex.colorSpace = THREE.SRGBColorSpace; tex.anisotropy = 8;
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(W, H), new THREE.MeshStandardMaterial({ map: tex, roughness: 1 }));
    floor.rotation.x = -Math.PI / 2; floor.position.set(W / 2, 0, H / 2); this.world.add(floor);
    // walls: instanced cells
    let n = 0; for (let i = 0; i < W * H; i++) if (grid.c[i] === 1) n++;
    const inst = new THREE.InstancedMesh(new THREE.BoxGeometry(1, WALL_H, 1), new THREE.MeshStandardMaterial({ color: (globalThis.SF_PAL?.wall || '#ece5d3'), roughness: 0.9 }), n);
    const m = new THREE.Matrix4(); let k = 0;
    for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) if (grid.c[y * W + x] === 1) { m.makeTranslation(x + 0.5, WALL_H / 2, y + 0.5); inst.setMatrixAt(k++, m); }
    this.world.add(inst);
    // ink outlines along boundaries (top + bottom + vertical corners)
    const pts = [], occ = (x, y) => x >= 0 && y >= 0 && x < W && y < H && grid.c[y * W + x] === 1;
    const seg = (x0, z0, x1, z1) => { pts.push(x0, WALL_H, z0, x1, WALL_H, z1, x0, 0.01, z0, x1, 0.01, z1); };
    for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
      if (!occ(x, y)) continue;
      if (!occ(x, y - 1)) seg(x, y, x + 1, y); if (!occ(x, y + 1)) seg(x, y + 1, x + 1, y + 1);
      if (!occ(x - 1, y)) seg(x, y, x, y + 1); if (!occ(x + 1, y)) seg(x + 1, y, x + 1, y + 1);
      for (const [dx, dy] of [[0, 0], [1, 0], [0, 1], [1, 1]]) { // convex corners
        const a = occ(x + (dx ? 1 : -1), y), b = occ(x, y + (dy ? 1 : -1));
        if (!a && !b) pts.push(x + dx, 0, y + dy, x + dx, WALL_H, y + dy);
      }
    }
    const lg = new THREE.BufferGeometry(); lg.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
    this.world.add(new THREE.LineSegments(lg, new THREE.LineBasicMaterial({ color: '#1b2430', transparent: true, opacity: 0.75 })));
    // numbered stop posts (cobalt), with a floating label sprite
    waypoints.forEach((q, i) => {
      const x = q[0] + 0.5, z = q[1] + 0.5;
      const post = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.05, 2.6, 6), new THREE.MeshBasicMaterial({ color: '#1f4e8c' })); post.position.set(x, 1.3, z); this.world.add(post);
      const ring = new THREE.Mesh(new THREE.RingGeometry(0.6, 0.85, 4), new THREE.MeshBasicMaterial({ color: '#1f4e8c', side: THREE.DoubleSide })); ring.rotation.x = -Math.PI / 2; ring.position.set(x, 0.03, z); this.world.add(ring);
      const lc = document.createElement('canvas'); lc.width = lc.height = 64; const g = lc.getContext('2d');
      g.fillStyle = '#1f4e8c'; g.beginPath(); g.moveTo(32, 2); g.lineTo(62, 32); g.lineTo(32, 62); g.lineTo(2, 32); g.closePath(); g.fill();
      g.fillStyle = '#fff'; g.font = '700 30px "IBM Plex Mono", monospace'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(String(i + 1), 32, 34);
      const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(lc), depthTest: false })); sp.scale.set(1.6, 1.6, 1); sp.position.set(x, 3.2, z); this.world.add(sp);
    });
    // goal beacon
    if (goal) {
      const beacon = new THREE.Mesh(new THREE.TorusGeometry(1.2, 0.12, 8, 40), new THREE.MeshBasicMaterial({ color: (globalThis.SF_PAL?.acc || '#e2552c') }));
      beacon.rotation.x = -Math.PI / 2; beacon.position.set(goal[0] + 0.5, 0.05, goal[1] + 0.5); this.world.add(beacon);
      const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.06, 4, 8), new THREE.MeshBasicMaterial({ color: (globalThis.SF_PAL?.acc || '#e2552c') })); pole.position.set(goal[0] + 0.5, 2, goal[1] + 0.5); this.world.add(pole);
    }

  }
  // 3D LiDAR sweep against the (2D) truth grid + floor
  scan(truth, pose, range, az = 360) {
    const pos = this.cloud.geometry.attributes.position.array, col = this.cloud.geometry.attributes.color.array;
    let k = 0;
    for (let a = 0; a < az; a++) {
      const th = pose.th + (a / az) * Math.PI * 2;
      const d2 = castRay(truth, pose.x, pose.y, th, range);
      const ca = Math.cos(th), sa = Math.sin(th);
      for (const el of LAYERS) {
        const t = Math.tan(el); let hd, z;
        if (el < 0) { const df = SENSOR_Z / -t; if (df < d2) { hd = df; z = 0; } else { hd = d2; z = SENSOR_Z + d2 * t; } }
        else { z = SENSOR_Z + d2 * t; if (z > WALL_H || d2 >= range) continue; hd = d2; }
        if (hd >= range) continue;
        pos[k * 3] = pose.x + ca * hd; pos[k * 3 + 1] = z + 0.02; pos[k * 3 + 2] = pose.y + sa * hd;
        // colour by height: floor = cobalt, low = ink, high = vermilion
        const f = Math.min(1, z / WALL_H);
        if (z < 0.05) { col[k * 3] = 0.12; col[k * 3 + 1] = 0.31; col[k * 3 + 2] = 0.55; }
        else { col[k * 3] = 0.11 + f * 0.78; col[k * 3 + 1] = 0.14 + f * 0.19; col[k * 3 + 2] = 0.19 - f * 0.02; }
        k++; if (k >= this.maxPts) break;
      }
    }
    this.cloud.geometry.setDrawRange(0, k);
    this.cloud.geometry.attributes.position.needsUpdate = true; this.cloud.geometry.attributes.color.needsUpdate = true;
    this.nPts = k;
  }
  update({ pose, truth, range, trail, path, movers }) {
    this.robot.position.set(pose.x, 0, pose.y); this.robot.rotation.y = -pose.th;
    if (!this.placed) { this.camera.position.set(pose.x - 14, 26, pose.y + 22); this.controls.target.set(pose.x, 0, pose.y); this.placed = true; }
    if (truth) this.scan(truth, pose, range);
    const setLine = (line, pts, y) => { if (line.userData.src === pts && line.userData.n === pts.length) return; line.userData.src = pts; line.userData.n = pts.length; line.geometry.dispose(); line.geometry = new THREE.BufferGeometry().setFromPoints(pts.map(p => new THREE.Vector3(p[0], y, p[1]))); };
    if (trail && trail.length > 1) setLine(this.trailLine, trail, 0.08);
    if (path && path.length > 1) { setLine(this.pathLine, path, 0.06); this.pathLine.computeLineDistances(); this.pathLine.visible = true; } else this.pathLine.visible = false;
    const ms = movers || [];
    while (this.moverGroup.children.length < ms.length) {
      const b = new THREE.Mesh(new THREE.BoxGeometry(1, 2.4, 1), this.moverMat || (this.moverMat = new THREE.MeshStandardMaterial({ color: '#f2c94c' })));
      b.add(new THREE.LineSegments(new THREE.EdgesGeometry(b.geometry), new THREE.LineBasicMaterial({ color: '#1b2430' }))); this.moverGroup.add(b);
    }
    this.moverGroup.children.forEach((b, i) => {
      const m = ms[i]; b.visible = !!m; if (!m) return;
      b.scale.set(m.w + 1, 1, m.h + 1); b.position.set(Math.floor(m.x - m.w / 2) + (m.w + 1) / 2, 1.2, Math.floor(m.y - m.h / 2) + (m.h + 1) / 2);
    });
    if (this.follow) {
      const tgt = new THREE.Vector3(pose.x, 0, pose.y);
      const delta = tgt.clone().sub(this.controls.target).multiplyScalar(0.08);
      this.controls.target.add(delta); this.camera.position.add(delta);
    }
  }
  render() { this.controls.update(); this.renderer.render(this.scene, this.camera); }
  dispose() { this.ro.disconnect(); this.renderer.dispose(); this.renderer.domElement.remove(); }
}
