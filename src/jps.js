// Jump Point Search (Harabor & Grastien 2011), "no corner cutting" variant to match SimForge's 8-grid.
// Instead of pushing every neighbour, it slides along straight and diagonal lines and only stops at
// "jump points": cells where an obstacle creates a forced neighbour, or where a straight scan from a
// diagonal would find one. Same optimal path as A*, far fewer heap operations on open maps.
import { Heap, octile } from './planners.js';

export function jps(g, start, goal) {
  const t0 = performance.now(), W = g.w, H = g.h;
  const free = (x, y) => !g.get(x, y);
  const snap = p => { let x = Math.floor(p[0]), y = Math.floor(p[1]); if (free(x, y)) return [x, y]; for (let r = 1; r < 6; r++) for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) if (free(x + dx, y + dy)) return [x + dx, y + dy]; return [x, y]; };
  const [sx, sy] = snap(start), [gx, gy] = snap(goal);
  const N = W * H, gs = new Float64Array(N).fill(Infinity), par = new Int32Array(N).fill(-1), closed = new Uint8Array(N), seen = new Uint8Array(N);
  const cells = [], edges = []; let expanded = 0;
  const touch = (x, y) => { const i = y * W + x; if (!seen[i]) { seen[i] = 1; cells.push(i); } };

  // slide from (x,y) one step at a time in (dx,dy); return the first jump point or null
  function jump(x, y, dx, dy) {
    for (;;) {
      if (!free(x, y)) return null;
      touch(x, y);
      if (x === gx && y === gy) return [x, y];
      if (dx && dy) {
        if (jumpStraight(x + dx, y, dx, 0) || jumpStraight(x, y + dy, 0, dy)) return [x, y];
      } else if (dx) {
        if ((free(x, y - 1) && !free(x - dx, y - 1)) || (free(x, y + 1) && !free(x - dx, y + 1))) return [x, y];
      } else {
        if ((free(x - 1, y) && !free(x - 1, y - dy)) || (free(x + 1, y) && !free(x + 1, y - dy))) return [x, y];
      }
      // no corner cutting: a diagonal step needs both orthogonal cells free
      if (dx && dy && !(free(x + dx, y) && free(x, y + dy))) return null;
      x += dx; y += dy;
    }
  }
  // straight probe used by diagonal scans (does not record cells twice and stops early)
  function jumpStraight(x, y, dx, dy) { return jump(x, y, dx, dy); }

  // neighbour pruning (no-corner-cutting rules): only directions the parent could not reach as cheaply
  function prune(x, y, p) {
    if (p === y * W + x || p < 0) return DIRS;
    const px = p % W, py = (p / W) | 0, dx = Math.sign(x - px), dy = Math.sign(y - py), out = [];
    if (dx && dy) {
      if (free(x, y + dy)) out.push([0, dy]);
      if (free(x + dx, y)) out.push([dx, 0]);
      if (free(x, y + dy) && free(x + dx, y)) out.push([dx, dy]);
    } else if (dx) {
      const nxt = free(x + dx, y), up = free(x, y + 1), dn = free(x, y - 1);
      if (nxt) { out.push([dx, 0]); if (up) out.push([dx, 1]); if (dn) out.push([dx, -1]); }
      if (up) out.push([0, 1]); if (dn) out.push([0, -1]);
    } else {
      const nxt = free(x, y + dy), rt = free(x + 1, y), lt = free(x - 1, y);
      if (nxt) { out.push([0, dy]); if (rt) out.push([1, dy]); if (lt) out.push([-1, dy]); }
      if (rt) out.push([1, 0]); if (lt) out.push([-1, 0]);
    }
    return out;
  }
  const open = new Heap(), s = sy * W + sx, gI = gy * W + gx;
  gs[s] = 0; par[s] = s; open.push(octile(sx, sy, gx, gy), s);
  const DIRS = [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]];
  while (open.size) {
    const u = open.pop(); if (closed[u]) continue; closed[u] = 1; expanded++;
    if (u === gI) break;
    const ux = u % W, uy = (u / W) | 0;
    for (const [dx, dy] of prune(ux, uy, par[u])) {
      if (dx && dy && !(free(ux + dx, uy) && free(ux, uy + dy))) continue;
      const jp = jump(ux + dx, uy + dy, dx, dy); if (!jp) continue;
      const v = jp[1] * W + jp[0]; if (closed[v]) continue;
      const ng = gs[u] + octile(ux, uy, jp[0], jp[1]);
      if (ng < gs[v]) { gs[v] = ng; par[v] = u; open.push(ng + octile(jp[0], jp[1], gx, gy), v); edges.push(ux + .5, uy + .5, jp[0] + .5, jp[1] + .5); }
    }
  }
  const ok = closed[gI] === 1, path = [];
  if (ok) { for (let i = gI; ; i = par[i]) { path.push([i % W + .5, ((i / W) | 0) + .5]); if (par[i] === i) break; } path.reverse(); }
  return { ok, path, cells, edges, expanded, ms: performance.now() - t0 };
}
