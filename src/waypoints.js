// Multi-stop missions: order waypoints to minimise true path cost (open TSP with fixed start and end).
// Pairwise costs come from one Dijkstra field per stop, so they respect walls, not straight-line distance.
import { dijkstraField } from './hybrid.js';

export function costMatrix(g, pts) {
  const n = pts.length, M = Array.from({ length: n }, () => new Float64Array(n));
  for (let j = 1; j < n; j++) {
    const f = dijkstraField(g, pts[j][0], pts[j][1]);
    for (let i = 0; i < n; i++) M[i][j] = f[pts[i][1] * g.w + pts[i][0]];
  }
  for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) if (!isFinite(M[i][j]) && isFinite(M[j][i])) M[i][j] = M[j][i];
  return M;
}

const tourCost = (M, ord) => { let c = 0; for (let i = 1; i < ord.length; i++) c += M[ord[i - 1]][ord[i]]; return c; };

// pts = [start, ...waypoints, goal]. Returns the best order of waypoint indices (0-based into waypoints).
export function optimizeOrder(g, start, waypoints, goal) {
  const pts = [start, ...waypoints, goal], n = waypoints.length, M = costMatrix(g, pts);
  const ids = waypoints.map((_, i) => i + 1), last = n + 1;
  const before = tourCost(M, [0, ...ids, last]);
  let best = ids.slice(), bestC = before, exact = n <= 8;
  if (exact) {
    // Held–Karp would be overkill; n ≤ 8 → 40k permutations with prefix pruning
    const used = new Uint8Array(n + 2), cur = [];
    (function rec(c, prev) {
      if (c >= bestC) return;
      if (cur.length === n) { const t = c + M[prev][last]; if (t < bestC) { bestC = t; best = cur.slice(); } return; }
      for (const k of ids) if (!used[k]) { used[k] = 1; cur.push(k); rec(c + M[prev][k], k); cur.pop(); used[k] = 0; }
    })(0, 0);
  } else {
    // nearest neighbour, then 2-opt until no improvement
    const left = new Set(ids); let ord = [0], p = 0;
    while (left.size) { let bk = -1, bd = Infinity; for (const k of left) if (M[p][k] < bd) { bd = M[p][k]; bk = k; } ord.push(bk); left.delete(bk); p = bk; }
    ord.push(last);
    for (let imp = true; imp;) {
      imp = false;
      for (let i = 1; i < ord.length - 2; i++) for (let j = i + 1; j < ord.length - 1; j++) {
        const cand = [...ord.slice(0, i), ...ord.slice(i, j + 1).reverse(), ...ord.slice(j + 1)];
        if (tourCost(M, cand) < tourCost(M, ord) - 1e-9) { ord = cand; imp = true; }
      }
    }
    if (tourCost(M, ord) < bestC) { bestC = tourCost(M, ord); best = ord.slice(1, -1); }
  }
  return { order: best.map(k => k - 1), before, after: bestC, exact, reachable: isFinite(bestC) };
}
