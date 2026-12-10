// Procedural map generators. Each returns { grid, start, goal, movers } with start and goal
// guaranteed to be connected on the inflated (robot-footprint) grid.
import { Grid, rng } from './grid.js';

const D4 = [[1, 0], [-1, 0], [0, 1], [0, -1]];

function frame(g) { g.rect(0, 0, g.w - 1, 0); g.rect(0, g.h - 1, g.w - 1, g.h - 1); g.rect(0, 0, 0, g.h - 1); g.rect(g.w - 1, 0, g.w - 1, g.h - 1); }

// BFS over free cells of grid `inf` from (x,y); returns Int32Array of distances (-1 = unreached)
function bfs(inf, x, y) {
  const W = inf.w, dist = new Int32Array(W * inf.h).fill(-1), q = [y * W + x]; dist[q[0]] = 0;
  for (let h = 0; h < q.length; h++) {
    const i = q[h], cx = i % W, cy = (i / W) | 0;
    for (const [dx, dy] of D4) { const nx = cx + dx, ny = cy + dy, j = ny * W + nx; if (!inf.get(nx, ny) && dist[j] < 0) { dist[j] = dist[i] + 1; q.push(j); } }
  }
  return dist;
}
const farthest = (dist, W) => { let b = 0; for (let i = 1; i < dist.length; i++) if (dist[i] > dist[b]) b = i; return [b % W, (b / W) | 0]; };

// Cellular-automaton caves: random fill, 5 smoothing passes, keep the largest connected cavern.
export function caves(seed) {
  const r = rng(seed), g = new Grid(), W = g.w, H = g.h;
  for (let i = 0; i < W * H; i++) g.c[i] = r() < 0.45 ? 1 : 0;
  frame(g);
  for (let it = 0; it < 5; it++) {
    const n = g.c.slice();
    for (let y = 1; y < H - 1; y++) for (let x = 1; x < W - 1; x++) {
      let k = 0; for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) if ((dx || dy) && g.get(x + dx, y + dy)) k++;
      n[y * W + x] = k >= 5 ? 1 : k <= 3 ? 0 : g.c[y * W + x];
    }
    g.c.set(n); frame(g);
  }
  // largest component of the inflated free space
  const inf = g.inflate(1), comp = new Int32Array(W * H).fill(-1); let best = -1, bestN = 0, id = 0;
  for (let i = 0; i < W * H; i++) {
    if (inf.c[i] || comp[i] >= 0) continue;
    const q = [i]; comp[i] = id;
    for (let h = 0; h < q.length; h++) { const cx = q[h] % W, cy = (q[h] / W) | 0; for (const [dx, dy] of D4) { const j = (cy + dy) * W + cx + dx; if (!inf.get(cx + dx, cy + dy) && comp[j] < 0) { comp[j] = id; q.push(j); } } }
    if (q.length > bestN) { bestN = q.length; best = id; } id++;
  }
  // fill the pockets the robot could never reach, so the map reads honestly
  for (let i = 0; i < W * H; i++) if (!inf.c[i] && comp[i] !== best) g.c[i] = 1;
  let s = null; for (let x = 1; x < W && !s; x++) for (let y = 1; y < H; y++) if (comp[y * W + x] === best) { s = [x, y]; break; }
  const goal = farthest(bfs(g.inflate(1), s[0], s[1]), W);
  return { grid: g, start: s, goal, movers: [] };
}

// Binary-space-partition rooms joined by 3-cell corridors, plus a few extra doors for loops.
export function rooms(seed) {
  const r = rng(seed), g = new Grid(), W = g.w, H = g.h; g.c.fill(1);
  const leaves = [];
  (function split(x0, y0, x1, y1, d) {
    const w = x1 - x0, h = y1 - y0;
    if (d > 4 || (w < 26 && h < 20)) { leaves.push([x0, y0, x1, y1]); return; }
    const vert = w / h > 1.25 ? true : h / w > 1.25 ? false : r() < 0.5;
    if (vert && w >= 26) { const m = x0 + Math.floor(w * (0.38 + r() * 0.24)); split(x0, y0, m, y1, d + 1); split(m, y0, x1, y1, d + 1); }
    else if (h >= 20) { const m = y0 + Math.floor(h * (0.38 + r() * 0.24)); split(x0, y0, x1, m, d + 1); split(x0, m, x1, y1, d + 1); }
    else leaves.push([x0, y0, x1, y1]);
  })(1, 1, W - 1, H - 1, 0);
  const centers = leaves.map(([x0, y0, x1, y1]) => {
    const rw = Math.max(5, Math.floor((x1 - x0 - 3) * (0.6 + r() * 0.4))), rh = Math.max(5, Math.floor((y1 - y0 - 3) * (0.6 + r() * 0.4)));
    const rx = x0 + 1 + Math.floor(r() * (x1 - x0 - 2 - rw + 1)), ry = y0 + 1 + Math.floor(r() * (y1 - y0 - 2 - rh + 1));
    g.rect(rx, ry, rx + rw - 1, ry + rh - 1, 0);
    return [rx + (rw >> 1), ry + (rh >> 1)];
  });
  const corridor = ([ax, ay], [bx, by]) => {
    if (r() < 0.5) { g.rect(Math.min(ax, bx) - 1, ay - 1, Math.max(ax, bx) + 1, ay + 1, 0); g.rect(bx - 1, Math.min(ay, by) - 1, bx + 1, Math.max(ay, by) + 1, 0); }
    else { g.rect(ax - 1, Math.min(ay, by) - 1, ax + 1, Math.max(ay, by) + 1, 0); g.rect(Math.min(ax, bx) - 1, by - 1, Math.max(ax, bx) + 1, by + 1, 0); }
  };
  // chain rooms in BSP order (siblings are adjacent), then add a couple of shortcuts
  for (let i = 1; i < centers.length; i++) corridor(centers[i - 1], centers[i]);
  for (let k = 0; k < 2; k++) { const a = Math.floor(r() * centers.length), b = Math.floor(r() * centers.length); if (Math.abs(a - b) > 2) corridor(centers[a], centers[b]); }
  frame(g);
  const s = centers[0], dist = bfs(g.inflate(1), s[0], s[1]);
  const goal = centers.reduce((b, c) => dist[c[1] * W + c[0]] > dist[b[1] * W + b[0]] ? c : b, s);
  return { grid: g, start: s, goal, movers: [] };
}

// Recursive-backtracker maze on 4-cell pitch (3-cell passages, 1-cell walls), braided with ~12% extra openings.
export function maze(seed) {
  const r = rng(seed), g = new Grid(); g.c.fill(1);
  const CW = 23, CH = 14, ox = 2, oy = 2, P = 4, seen = new Uint8Array(CW * CH);
  const cellRect = (i, j) => g.rect(ox + i * P, oy + j * P, ox + i * P + 2, oy + j * P + 2, 0);
  const open = (i, j, di, dj) => { const x = ox + i * P, y = oy + j * P; if (di) g.rect(x + (di > 0 ? 3 : -1), y, x + (di > 0 ? 3 : -1), y + 2, 0); else g.rect(x, y + (dj > 0 ? 3 : -1), x + 2, y + (dj > 0 ? 3 : -1), 0); };
  const stack = [[0, 0]]; seen[0] = 1; cellRect(0, 0);
  while (stack.length) {
    const [i, j] = stack.at(-1);
    const opts = D4.filter(([di, dj]) => { const a = i + di, b = j + dj; return a >= 0 && b >= 0 && a < CW && b < CH && !seen[b * CW + a]; });
    if (!opts.length) { stack.pop(); continue; }
    const [di, dj] = opts[Math.floor(r() * opts.length)];
    open(i, j, di, dj); seen[(j + dj) * CW + i + di] = 1; cellRect(i + di, j + dj); stack.push([i + di, j + dj]);
  }
  for (let k = 0; k < CW * CH * 0.12; k++) { const i = Math.floor(r() * (CW - 1)), j = Math.floor(r() * (CH - 1)); r() < 0.5 ? open(i, j, 1, 0) : open(i, j, 0, 1); }
  frame(g);
  return { grid: g, start: [ox + 1, oy + 1], goal: [ox + (CW - 1) * P + 1, oy + (CH - 1) * P + 1], movers: [] };
}
