// Visibility graph (Lozano-Pérez & Wesley 1979), on the inflated grid.
// Nodes: start, goal, and every free cell touching an obstacle corner or edge diagonally.
// In the continuous plane, taut paths bend only at convex corners. On a grid, the line-of-sight
// test is conservative, so the optimal bend can sit one cell along a wall. Corners alone
// gave paths up to 0.6 cells longer than Theta*. Edges: line of sight.
// Searched lazily with A*: a node's visible neighbours are only computed when it is expanded.
import { Heap } from './planners.js';

export function visgraph(g, start, goal) {
  const t0 = performance.now(), W = g.w, H = g.h, blk = (x, y) => g.get(x, y);
  const snap = p => { let x = Math.floor(p[0]), y = Math.floor(p[1]); if (!blk(x, y)) return [x, y]; for (let r = 1; r < 6; r++) for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) if (!blk(x + dx, y + dy)) return [x + dx, y + dy]; return [x, y]; };
  const s = snap(start), t = snap(goal);
  const xs = [s[0] + .5, t[0] + .5], ys = [s[1] + .5, t[1] + .5];
  for (let y = 1; y < H - 1; y++) for (let x = 1; x < W - 1; x++) {
    if (blk(x, y)) continue;
    for (const [dx, dy] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
      // diagonal cell blocked and at least one orthogonal side open: a possible bend point
      if (blk(x + dx, y + dy) && (!blk(x + dx, y) || !blk(x, y + dy))) { xs.push(x + .5); ys.push(y + .5); break; }
    }
  }
  const n = xs.length, gs = new Float64Array(n).fill(Infinity), par = new Int32Array(n).fill(-1), closed = new Uint8Array(n);
  const hd = i => Math.hypot(xs[i] - xs[1], ys[i] - ys[1]);
  const edges = [], cells = []; let expanded = 0, checks = 0;
  const open = new Heap(); gs[0] = 0; open.push(hd(0), 0);
  while (open.size) {
    const u = open.pop(); if (closed[u]) continue; closed[u] = 1; expanded++;
    cells.push(Math.floor(ys[u]) * W + Math.floor(xs[u]));
    if (u === 1) break;
    for (let v = 1; v < n; v++) {
      if (closed[v]) continue;
      const d = Math.hypot(xs[v] - xs[u], ys[v] - ys[u]), ng = gs[u] + d;
      if (ng >= gs[v]) continue;                 // cheap test before the line-of-sight check
      checks++;
      if (!g.lineFree(xs[u], ys[u], xs[v], ys[v])) continue;
      gs[v] = ng; par[v] = u; open.push(ng + hd(v), v);
      if (edges.length < 60000) edges.push(xs[u], ys[u], xs[v], ys[v]);
    }
  }
  const ok = gs[1] < Infinity, path = [];
  if (ok) { for (let i = 1; i >= 0; i = par[i]) path.push([xs[i], ys[i]]); path.reverse(); }
  return { ok, path, cells, edges, expanded, ms: performance.now() - t0, nodes: n, checks };
}
