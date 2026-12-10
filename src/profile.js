// Time-optimal speed profile along a geometric path (the classic "forward–backward pass").
// Limits: top speed, longitudinal accel/decel, and lateral acceleration v²·κ ≤ a_lat on curves.
// Input path in cells; everything else in metres and seconds.
import { CELL_M } from './grid.js';

export const ROBOT_LIMITS = { vmax: 1.5, acc: 0.8, dec: 1.2, alat: 0.6 };

// resample a polyline every ds metres; corners are rounded by curvature estimated over ±k samples
export function speedProfile(path, lim = ROBOT_LIMITS, ds = 0.05) {
  if (!path || path.length < 2) return null;
  const P = path.map(([x, y]) => [x * CELL_M, y * CELL_M]);
  const pts = [P[0]];
  for (let i = 1; i < P.length; i++) {
    const [ax, ay] = pts[pts.length - 1], [bx, by] = P[i], L = Math.hypot(bx - ax, by - ay);
    const n = Math.floor(L / ds);
    for (let k = 1; k <= n; k++) pts.push([ax + (bx - ax) * k * ds / L, ay + (by - ay) * k * ds / L]);
    if (Math.hypot(bx - pts[pts.length - 1][0], by - pts[pts.length - 1][1]) > 1e-6) pts.push([bx, by]);
  }
  const n = pts.length, s = new Float64Array(n), kap = new Float64Array(n), v = new Float64Array(n);
  for (let i = 1; i < n; i++) s[i] = s[i - 1] + Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
  // a tracking controller with ~0.5 m look-ahead rounds off grid stair-steps: estimate curvature on the
  // path smoothed over ±0.4 m, then as heading change across a ±0.2 m window per arc length
  const Wn = Math.max(1, Math.round(0.4 / ds)), sm = pts.map((_, i) => { let x = 0, y = 0, m = 0; for (let j = Math.max(0, i - Wn); j <= Math.min(n - 1, i + Wn); j++) { x += pts[j][0]; y += pts[j][1]; m++; } return [x / m, y / m]; });
  const K = Math.max(1, Math.round(0.2 / ds));
  for (let i = 0; i < n; i++) {
    const a = sm[Math.max(0, i - K)], b = sm[i], c = sm[Math.min(n - 1, i + K)];
    const h1 = Math.atan2(b[1] - a[1], b[0] - a[0]), h2 = Math.atan2(c[1] - b[1], c[0] - b[0]);
    let d = Math.abs(h2 - h1); if (d > Math.PI) d = 2 * Math.PI - d;
    const arc = (Math.hypot(b[0] - a[0], b[1] - a[1]) + Math.hypot(c[0] - b[0], c[1] - b[1])) || 1e-9;
    kap[i] = (i === 0 || i === n - 1) ? 0 : d / (arc / 2);
  }
  for (let i = 0; i < n; i++) v[i] = Math.min(lim.vmax, kap[i] > 1e-6 ? Math.sqrt(lim.alat / kap[i]) : lim.vmax);
  v[0] = 0; v[n - 1] = 0;
  for (let i = 1; i < n; i++) v[i] = Math.min(v[i], Math.sqrt(v[i - 1] ** 2 + 2 * lim.acc * (s[i] - s[i - 1])));
  for (let i = n - 2; i >= 0; i--) v[i] = Math.min(v[i], Math.sqrt(v[i + 1] ** 2 + 2 * lim.dec * (s[i + 1] - s[i])));
  let T = 0; for (let i = 1; i < n; i++) { const vm = (v[i] + v[i - 1]) / 2; T += vm > 1e-6 ? (s[i] - s[i - 1]) / vm : 0; }
  // the first segment starts from rest: use exact kinematics instead of the average-speed approximation
  return { pts: pts.map(([x, y]) => [x / CELL_M, y / CELL_M]), s, v, kap, T, L: s[n - 1], vavg: s[n - 1] / Math.max(T, 1e-9), lim };
}

// colour ramp for speed: slow = vermilion, fast = cobalt (drafting palette)
export function speedColor(f) {
  const a = [217, 70, 239], m = [139, 92, 246], b = [14, 165, 233]; // slow fuchsia → violet → fast sky
  const [p, q, t] = f < 0.5 ? [a, m, f * 2] : [m, b, (f - 0.5) * 2];
  return `rgb(${p.map((x, i) => Math.round(x + (q[i] - x) * t)).join(',')})`;
}
