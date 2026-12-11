// The 2-link arm's C-space wraps on both axes (θ = π is the same pose as θ = −π), so the square is really a torus.
// This view glues it: the C-space image becomes the texture of a donut, θ1 going around the ring, θ2 around the tube.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const R = 1, r = 0.42;
// cell (i, j) of an N×N C-space → point on the torus, lifted `lift` off the surface
export function onTorus(i, j, N, lift = 0) {
  const u = (i + 0.5) / N * Math.PI * 2, v = (j + 0.5) / N * Math.PI * 2, rr = r + lift;
  return new THREE.Vector3((R + rr * Math.cos(v)) * Math.cos(u), rr * Math.sin(v), -(R + rr * Math.cos(v)) * Math.sin(u));
}

export class TorusView {
  constructor(host, lab, N) {
    this.host = host; this.lab = lab; this.N = N;
    const ren = this.ren = new THREE.WebGLRenderer({ antialias: true, alpha: true }); ren.setPixelRatio(Math.min(2, devicePixelRatio)); host.appendChild(ren.domElement);
    const S = this.scene = new THREE.Scene();
    this.cam = new THREE.PerspectiveCamera(38, 1, 0.01, 50); this.cam.position.set(0, 3.0, 3.4);
    this.orbit = new OrbitControls(this.cam, ren.domElement); this.orbit.enableDamping = true; this.orbit.autoRotate = true; this.orbit.autoRotateSpeed = 0.8; this.orbit.enablePan = false; this.orbit.minDistance = 1.6; this.orbit.maxDistance = 6;
    ren.domElement.addEventListener('pointerdown', () => { this.orbit.autoRotate = false; });
    S.add(new THREE.HemisphereLight(0xffffff, 0xdbeafe, 2.2)); const sun = new THREE.DirectionalLight(0xffffff, 1.2); sun.position.set(2, 4, 3); S.add(sun);
    // torus geometry built by hand so u = θ1 fraction and v = θ2 fraction exactly match onTorus()
    const g = new THREE.TorusGeometry(R, r, 96, 192);
    g.rotateX(-Math.PI / 2); // TorusGeometry lies in xy; stand it flat so the ring is in xz like onTorus
    this.tex = null; this.mat = new THREE.MeshStandardMaterial({ roughness: 0.75, metalness: 0 });
    this.mesh = new THREE.Mesh(g, this.mat); S.add(this.mesh);
    // seam lines: θ1 = ±π (a ring around the tube) and θ2 = ±π (the inner equator)
    const seam = new THREE.LineBasicMaterial({ color: 0x64748b, transparent: true, opacity: 0.7 });
    const ring = (f, n = 160) => { const pts = []; for (let k = 0; k <= n; k++) pts.push(f(k / n * N)); return new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), seam); };
    S.add(ring(t => onTorus(-0.5, t - 0.5, N, 0.004)), ring(t => onTorus(t - 0.5, -0.5, N, 0.004)));
    this.pathObj = new THREE.Group(); S.add(this.pathObj);
    const dot = (c, s) => { const m = new THREE.Mesh(new THREE.SphereGeometry(s, 20, 14), new THREE.MeshBasicMaterial({ color: c, toneMapped: false })); S.add(m); return m; };
    this.mS = dot(0xffffff, 0.05); this.mS.add(new THREE.Mesh(new THREE.SphereGeometry(0.058, 20, 14), new THREE.MeshBasicMaterial({ color: 0x0b1220, side: THREE.BackSide })));
    this.mG = dot(0x0284c7, 0.055); this.mC = dot(0x0b1220, 0.04);
    this.seen = {};
  }
  sync() {
    const L = this.lab;
    if (L.csImg && L.csImg !== this.seen.img) {
      this.seen.img = L.csImg; if (this.tex) this.tex.dispose();
      this.tex = new THREE.CanvasTexture(L.csImg); this.tex.magFilter = THREE.NearestFilter; this.tex.colorSpace = THREE.SRGBColorSpace; this.tex.wrapS = this.tex.wrapT = THREE.RepeatWrapping;
      this.mat.map = this.tex; this.mat.needsUpdate = true;
    }
    if (L.path !== this.seen.path) {
      this.seen.path = L.path; this.pathObj.traverse(o => o.geometry?.dispose()); this.pathObj.clear();
      const P = L.path || [], N = this.N; let seg = [];
      const flush = () => { if (seg.length > 1) this.pathObj.add(new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(seg), Math.max(8, seg.length * 2), 0.014, 8), new THREE.MeshBasicMaterial({ color: 0x0284c7, toneMapped: false }))); seg = []; };
      // unlike the flat square, the torus has no seam: a step across θ = ±π is drawn continuously
      for (let k = 0; k < P.length; k++) { if (k) { const a = P[k - 1], b = P[k], di = Math.abs(b[0] - a[0]), dj = Math.abs(b[1] - a[1]); if (Math.min(di, N - di) > 3 || Math.min(dj, N - dj) > 3) flush(); } seg.push(onTorus(P[k][0], P[k][1], N, 0.012)); }
      flush();
    }
    this.mS.position.copy(onTorus(L.start[0], L.start[1], this.N, 0.02)); this.mG.position.copy(onTorus(L.goal[0], L.goal[1], this.N, 0.02)); this.mC.position.copy(onTorus(L.cur[0], L.cur[1], this.N, 0.03));
  }
  place(rect) {
    const s = this.host.style; s.left = rect.x + 'px'; s.top = rect.y + 'px'; s.width = rect.s + 'px'; s.height = rect.s + 'px';
    if (this.size !== rect.s) { this.size = rect.s; this.ren.setSize(rect.s, rect.s); this.cam.aspect = 1; this.cam.updateProjectionMatrix(); }
  }
  frame() { this.sync(); this.orbit.update(); this.ren.render(this.scene, this.cam); }
}
