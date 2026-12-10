// Tabular Q-learning agent on the 8-connected grid, trained from scratch per map.
// Uses potential-based reward shaping (Ng et al. 1999): F = γΦ(s') − Φ(s), Φ = −octile(s, goal),
// which speeds learning without changing the optimal policy.
import { rng } from './grid.js';
import { octile } from './planners.js';

const DIRS = [[1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1], [1, 1, Math.SQRT2], [1, -1, Math.SQRT2], [-1, 1, Math.SQRT2], [-1, -1, Math.SQRT2]];

export function qlearn(g, start, goal, opts = {}) {
  const t0 = performance.now();
  const r = rng(opts.seed ?? 1), W = g.w, N = g.w * g.h;
  const episodes = opts.episodes ?? 1500, alpha = opts.alpha ?? 0.5, gamma = opts.gamma ?? 0.99;
  const maxSteps = opts.maxSteps ?? 4 * (g.w + g.h);
  const Q = new Float32Array(N * 8);
  const sx = Math.floor(start[0]), sy = Math.floor(start[1]), gx = Math.floor(goal[0]), gy = Math.floor(goal[1]);
  const gi = gy * W + gx;
  const phi = new Float32Array(N); for (let i = 0; i < N; i++) phi[i] = -octile(i % W, (i / W) | 0, gx, gy);
  // next-state table (−1 = blocked move)
  const nxt = new Int32Array(N * 8).fill(-1), cost = DIRS.map(d => d[2]);
  const free = [];
  for (let y = 0; y < g.h; y++) for (let x = 0; x < g.w; x++) {
    if (g.get(x, y)) continue; const s = y * W + x; free.push(s);
    DIRS.forEach(([dx, dy], a) => { const nx = x + dx, ny = y + dy; if (g.get(nx, ny)) return; if (dx && dy && (g.get(x + dx, y) || g.get(x, y + dy))) return; nxt[s * 8 + a] = ny * W + nx; });
  }
  const curve = []; const visits = new Uint32Array(N); let reached = 0;
  const argmax = s => { let b = 0, bv = -Infinity; for (let a = 0; a < 8; a++) { const v = nxt[s * 8 + a] < 0 ? -Infinity : Q[s * 8 + a]; if (v > bv) { bv = v; b = a; } } return b; };
  for (let ep = 0; ep < episodes; ep++) {
    const eps = Math.max(0.02, 0.3 * (1 - ep / (episodes * 0.7)));
    let s = (ep % 4 === 3 && free.length) ? free[Math.floor(r() * free.length)] : sy * W + sx;
    let ret = 0, steps = 0;
    for (; steps < maxSteps && s !== gi; steps++) {
      let a;
      if (r() < eps) { do { a = Math.floor(r() * 8); } while (nxt[s * 8 + a] < 0 && r() < 0.95); } else a = argmax(s);
      let s2 = nxt[s * 8 + a], rew;
      if (s2 < 0) { s2 = s; rew = -2; } else rew = -cost[a] + gamma * phi[s2] - phi[s];
      const term = s2 === gi;
      const target = rew + (term ? 0 : gamma * Q[s2 * 8 + argmax(s2)]);
      Q[s * 8 + a] += alpha * (target - Q[s * 8 + a]);
      ret += rew; visits[s2]++; s = s2;
    }
    if (s === gi) reached++;
    if (ep % Math.max(1, Math.floor(episodes / 120)) === 0) curve.push({ ep, steps, ok: s === gi ? 1 : 0 });
  }
  // greedy rollout
  const path = [[sx + 0.5, sy + 0.5]]; let s = sy * W + sx; const seen = new Set([s]);
  for (let k = 0; k < N && s !== gi; k++) {
    const a = argmax(s), s2 = nxt[s * 8 + a]; if (s2 < 0 || seen.has(s2)) break;
    seen.add(s2); s = s2; path.push([s % W + 0.5, ((s / W) | 0) + 0.5]);
  }
  const ok = s === gi;
  // exploration trace: cells ordered by visit count (most-visited first)
  const cells = free.filter(i => visits[i] > 0).sort((a, b) => visits[b] - visits[a]);
  // learned state values V(s) = max_a Q(s,a) and greedy policy, for the heatmap overlay
  const values = new Float32Array(N).fill(NaN), policy = new Int8Array(N).fill(-1);
  for (const s0 of free) if (visits[s0] > 0 || s0 === sy * W + sx) { const a = argmax(s0); values[s0] = Q[s0 * 8 + a] + phi[s0]; policy[s0] = a; } // undo shaping: V*(s) = V_shaped(s) + Φ(s)
  return { values, policy, ok, path: ok ? path : path, cells, edges: [], expanded: episodes, ms: performance.now() - t0, curve, reachedFrac: reached / episodes };
}
