// User-submitted planners: compile, provide a small API, validate the returned path.
import { Heap, octile, pathLength } from './planners.js';
import { rng } from './grid.js';

export const TEMPLATE = `// SimForge planner API — write plan(map, start, goal, api) and return a path.
//   map.w, map.h            grid size in cells (1 cell = 0.25 m)
//   map.blocked(x, y)       true if the (inflated) cell is not traversable
//   start, goal             [x, y] integer cells
//   api.neighbors(x, y)     -> [[nx, ny, cost], ...] 8-connected, no corner cutting
//   api.lineFree(x0,y0,x1,y1) continuous line-of-sight test (cell-centre coords)
//   api.octile(ax,ay,bx,by) / api.euclid(...)
//   api.visit(x, y)         mark a cell as expanded (drawn + counted)
//   api.edge(x0,y0,x1,y1)   draw a tree/graph edge
//   api.Heap                min-heap: h.push(key, value), h.pop(), h.size
//   api.random()            seeded RNG in [0,1)
// Return [[x, y], ...] from start to goal (cells or continuous coords). [] = no path.

function plan(map, start, goal, api) {
  // Example: A* with a tie-breaking heuristic (slightly prefers progress toward goal).
  const key = (x, y) => y * map.w + x;
  const g = new Map([[key(...start), 0]]), parent = new Map();
  const open = new api.Heap();
  const h = (x, y) => api.octile(x, y, goal[0], goal[1]) * 1.001;
  open.push(h(...start), start);
  const closed = new Set();
  while (open.size) {
    const [x, y] = open.pop(), k = key(x, y);
    if (closed.has(k)) continue;
    closed.add(k); api.visit(x, y);
    if (x === goal[0] && y === goal[1]) {
      const path = [[x, y]]; let c = k;
      while (parent.has(c)) { c = parent.get(c); path.push([c % map.w, Math.floor(c / map.w)]); }
      return path.reverse();
    }
    for (const [nx, ny, cost] of api.neighbors(x, y)) {
      const nk = key(nx, ny), ng = g.get(k) + cost;
      if (ng < (g.get(nk) ?? Infinity)) { g.set(nk, ng); parent.set(nk, k); open.push(ng + h(nx, ny), [nx, ny]); }
    }
  }
  return [];
}
`;

export const EXAMPLES = {
  'A* (template)': TEMPLATE,
  'Bidirectional BFS': `function plan(map, start, goal, api) {
  // Two breadth-first frontiers meet in the middle.
  const K = (x, y) => y * map.w + x, W = map.w;
  const pa = new Map([[K(...start), -1]]), pb = new Map([[K(...goal), -1]]);
  let fa = [start], fb = [goal], meet = -1;
  while (fa.length && fb.length && meet < 0) {
    const grow = (front, mine, other) => {
      const next = [];
      for (const [x, y] of front) for (const [nx, ny] of api.neighbors(x, y)) {
        const k = K(nx, ny); if (mine.has(k)) continue;
        mine.set(k, K(x, y)); api.visit(nx, ny); next.push([nx, ny]);
        if (other.has(k)) { meet = k; return next; }
      }
      return next;
    };
    if (fa.length <= fb.length) fa = grow(fa, pa, pb); else fb = grow(fb, pb, pa);
  }
  if (meet < 0) return [];
  const out = []; let c = meet;
  while (c !== -1) { out.push([c % W, Math.floor(c / W)]); c = pa.get(c); }
  out.reverse(); c = pb.get(meet);
  while (c !== -1 && c !== undefined) { out.push([c % W, Math.floor(c / W)]); c = pb.get(c); }
  return out;
}
`,
  'Jump Point Search': `function plan(map, start, goal, api) {
  // JPS: like A*, but slide along straight/diagonal lines and only stop at "jump points",
  // where a wall creates a forced turn. Same optimal length as A*, far fewer expansions.
  const W = map.w, K = (x, y) => y * W + x, free = (x, y) => !map.blocked(x, y);
  const [gx, gy] = goal;
  function jump(x, y, dx, dy) {
    for (;;) {
      if (!free(x, y)) return null;
      if (x === gx && y === gy) return [x, y];
      if (dx && dy) {                       // diagonal: stop if a straight scan finds something
        if (jump(x + dx, y, dx, 0) || jump(x, y + dy, 0, dy)) return [x, y];
        if (!(free(x + dx, y) && free(x, y + dy))) return null;   // no corner cutting
      } else if (dx) {                      // horizontal: forced neighbour above/below?
        if ((free(x, y - 1) && !free(x - dx, y - 1)) || (free(x, y + 1) && !free(x - dx, y + 1))) return [x, y];
      } else {                              // vertical
        if ((free(x - 1, y) && !free(x - 1, y - dy)) || (free(x + 1, y) && !free(x + 1, y - dy))) return [x, y];
      }
      x += dx; y += dy;
    }
  }
  const DIRS = [[1,0],[-1,0],[0,1],[0,-1],[1,1],[1,-1],[-1,1],[-1,-1]];
  const g = new Map([[K(...start), 0]]), parent = new Map(), closed = new Set(), open = new api.Heap();
  open.push(api.octile(...start, gx, gy), start);
  while (open.size) {
    const [x, y] = open.pop(), k = K(x, y);
    if (closed.has(k)) continue; closed.add(k); api.visit(x, y);   // only jump points count
    if (x === gx && y === gy) {
      const path = [[x, y]]; let c = k;
      while (parent.has(c)) { c = parent.get(c); path.push([c % W, Math.floor(c / W)]); }
      return path.reverse();               // straight segments between jump points
    }
    for (const [dx, dy] of DIRS) {
      if (dx && dy && !(free(x + dx, y) && free(x, y + dy))) continue;
      const jp = jump(x + dx, y + dy, dx, dy); if (!jp) continue;
      const nk = K(...jp), ng = g.get(k) + api.octile(x, y, ...jp);
      if (ng < (g.get(nk) ?? Infinity)) { g.set(nk, ng); parent.set(nk, k); api.edge(x + .5, y + .5, jp[0] + .5, jp[1] + .5); open.push(ng + api.octile(...jp, gx, gy), jp); }
    }
  }
  return [];
}
`,
  'A* + string pulling': `function plan(map, start, goal, api) {
  // Plan on the grid with A*, then pull the path taut: from each anchor, skip ahead to the
  // farthest waypoint still in line of sight. Cheap post-processing, close to Theta* quality.
  const W = map.w, K = (x, y) => y * W + x;
  const g = new Map([[K(...start), 0]]), parent = new Map(), closed = new Set(), open = new api.Heap();
  open.push(0, start);
  let raw = null;
  while (open.size) {
    const [x, y] = open.pop(), k = K(x, y);
    if (closed.has(k)) continue; closed.add(k); api.visit(x, y);
    if (x === goal[0] && y === goal[1]) {
      raw = [[x, y]]; let c = k;
      while (parent.has(c)) { c = parent.get(c); raw.push([c % W, Math.floor(c / W)]); }
      raw.reverse(); break;
    }
    for (const [nx, ny, cost] of api.neighbors(x, y)) {
      const nk = K(nx, ny), ng = g.get(k) + cost;
      if (ng < (g.get(nk) ?? Infinity)) { g.set(nk, ng); parent.set(nk, k); open.push(ng + api.octile(nx, ny, goal[0], goal[1]), [nx, ny]); }
    }
  }
  if (!raw) return [];
  const c = p => [p[0] + .5, p[1] + .5], out = [c(raw[0])];
  for (let i = 0; i < raw.length - 1;) {
    let j = raw.length - 1;
    while (j > i + 1 && !api.lineFree(...c(raw[i]), ...c(raw[j]))) j--;
    api.edge(...c(raw[i]), ...c(raw[j])); out.push(c(raw[j])); i = j;
  }
  return out;
}
`,
  'Bug 2 (wall follower)': `function plan(map, start, goal, api) {
  // Bug 2 (Lumelsky & Stepanov 1987): no map, no search. Drive along the straight "m-line"
  // to the goal; when you bump into something, follow the wall (left hand on it) until you
  // meet the m-line again closer to the goal, then leave. Complete, but often very long.
  const W = map.w, K = (x, y) => y * W + x, free = (x, y) => !map.blocked(x, y);
  // 1. the m-line as a 4-connected chain of cells
  const line = [[...start]], idx = new Map([[K(...start), 0]]);
  const n = Math.ceil(Math.hypot(goal[0] - start[0], goal[1] - start[1]) * 4);
  for (let i = 1; i <= n; i++) {
    const x = Math.floor(start[0] + .5 + (goal[0] - start[0]) * i / n), y = Math.floor(start[1] + .5 + (goal[1] - start[1]) * i / n);
    const [px, py] = line.at(-1); if (x === px && y === py) continue;
    if (x !== px && y !== py) { line.push([x, py]); idx.set(K(x, py), line.length - 1); }
    line.push([x, y]); idx.set(K(x, y), line.length - 1);
  }
  api.edge(start[0] + .5, start[1] + .5, goal[0] + .5, goal[1] + .5);   // draw the m-line
  const D = [[1, 0], [0, 1], [-1, 0], [0, -1]];                       // E S W N (clockwise)
  let [x, y] = start, i = 0; const path = [[x, y]];
  for (let steps = 0; steps < 20000; steps++) {
    if (x === goal[0] && y === goal[1]) return path;
    const [nx, ny] = line[i + 1];
    if (free(nx, ny)) { x = nx; y = ny; i++; path.push([x, y]); api.visit(x, y); continue; }
    // 2. hit an obstacle: turn right until free, so the wall is on our left
    const hit = i, hx = x, hy = y;
    let d = D.findIndex(([dx, dy]) => dx === nx - x && dy === ny - y);
    for (let r = 0; r < 4 && !free(x + D[d][0], y + D[d][1]); r++) d = (d + 1) % 4;
    let left = false;
    for (let k = 0; k < 20000 && !left; k++) {
      // left-hand rule: try left, straight, right, back
      for (const t of [3, 0, 1, 2]) { const e = (d + t) % 4; if (free(x + D[e][0], y + D[e][1])) { d = e; break; } }
      x += D[d][0]; y += D[d][1]; path.push([x, y]); api.visit(x, y);
      if (x === goal[0] && y === goal[1]) return path;
      const j = idx.get(K(x, y));
      if (j !== undefined && j > hit) { i = j; left = true; }        // back on the m-line, closer
      else if (x === hx && y === hy) return [];                      // full lap: goal unreachable
    }
    if (!left) return [];
  }
  return [];
}
`,
  'Potential field (naive)': `function plan(map, start, goal, api) {
  // Attractive pull to the goal + repulsion from nearby obstacles. Gets stuck in traps!
  let x = start[0] + 0.5, y = start[1] + 0.5; const path = [[x, y]];
  for (let i = 0; i < 1500; i++) {
    let fx = goal[0] + 0.5 - x, fy = goal[1] + 0.5 - y; const d = Math.hypot(fx, fy);
    if (d < 1) { path.push([goal[0] + 0.5, goal[1] + 0.5]); return path; }
    fx /= d; fy /= d;
    for (let dy = -4; dy <= 4; dy++) for (let dx = -4; dx <= 4; dx++) {
      if (!map.blocked(Math.floor(x) + dx, Math.floor(y) + dy)) continue;
      const r = Math.hypot(dx, dy) || 0.5; fx -= dx / (r * r * r) * 0.8; fy -= dy / (r * r * r) * 0.8;
    }
    const n = Math.hypot(fx, fy) || 1; const nx = x + fx / n * 0.5, ny = y + fy / n * 0.5;
    if (map.blocked(Math.floor(nx), Math.floor(ny))) break;
    x = nx; y = ny; path.push([x, y]); api.visit(Math.floor(x), Math.floor(y));
  }
  return [];
}
`,
};

export function compile(code) {
  // eslint-disable-next-line no-new-func
  return new Function('map', 'start', 'goal', 'api', `"use strict";\n${code}\n;return plan(map, start, goal, api);`);
}

export function runCustom(fn, grid, start, goal, seed = 1) {
  const cells = [], edges = []; const t0 = performance.now();
  const map = { w: grid.w, h: grid.h, blocked: (x, y) => !!grid.get(x, y) };
  const D = [[1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1], [1, 1, Math.SQRT2], [1, -1, Math.SQRT2], [-1, 1, Math.SQRT2], [-1, -1, Math.SQRT2]];
  const api = {
    neighbors(x, y) { const o = []; for (const [dx, dy, c] of D) { const nx = x + dx, ny = y + dy; if (grid.get(nx, ny)) continue; if (dx && dy && (grid.get(x + dx, y) || grid.get(x, y + dy))) continue; o.push([nx, ny, c]); } return o; },
    lineFree: (a, b, c, d) => grid.lineFree(a, b, c, d),
    octile, euclid: (a, b, c, d) => Math.hypot(a - c, b - d),
    visit(x, y) { if (cells.length < 400000) cells.push(y * grid.w + x); },
    edge(a, b, c, d) { if (edges.length < 400000) edges.push(a, b, c, d); },
    Heap, random: rng(seed),
  };
  let raw, error = null;
  try { raw = fn(map, [Math.floor(start[0]), Math.floor(start[1])], [Math.floor(goal[0]), Math.floor(goal[1])], api); }
  catch (e) { error = String(e && e.message || e); raw = []; }
  if (Array.isArray(raw) && raw.length === 0 && cells.length) { // show how far it got
    const tail = cells.slice(-1)[0]; const v0 = { ok: false, path: [], error: 'no path returned' };
    const ms0 = performance.now() - t0; return { ok: false, path: [], cells, edges, expanded: cells.length, ms: ms0, error: error || v0.error, stuckAt: [tail % grid.w + 0.5, ((tail / grid.w) | 0) + 0.5] };
  }
  const ms = performance.now() - t0;
  const v = validate(grid, raw, start, goal);
  return { ok: v.ok && !error, path: v.path, cells, edges, expanded: cells.length || v.path.length, ms, error: error || v.error };
}

export function validate(grid, raw, start, goal) {
  if (!Array.isArray(raw) || raw.length === 0) return { ok: false, path: [], error: 'no path returned' };
  let path;
  try { path = raw.map(p => [Number(p[0]), Number(p[1])]); } catch { return { ok: false, path: [], error: 'path must be [[x,y],...]' }; }
  if (path.some(p => !isFinite(p[0]) || !isFinite(p[1]))) return { ok: false, path: [], error: 'non-numeric point' };
  if (path.every(p => Number.isInteger(p[0]) && Number.isInteger(p[1]))) path = path.map(p => [p[0] + 0.5, p[1] + 0.5]);
  const s = [Math.floor(start[0]) + 0.5, Math.floor(start[1]) + 0.5], g = [Math.floor(goal[0]) + 0.5, Math.floor(goal[1]) + 0.5];
  if (Math.hypot(path[0][0] - s[0], path[0][1] - s[1]) > 1.5) return { ok: false, path, error: 'path does not begin at start' };
  if (Math.hypot(path.at(-1)[0] - g[0], path.at(-1)[1] - g[1]) > 1.5) return { ok: false, path, error: 'path does not end at goal' };
  for (let i = 1; i < path.length; i++) if (!grid.lineFree(path[i - 1][0], path[i - 1][1], path[i][0], path[i][1])) return { ok: false, path, error: `segment ${i} crosses an obstacle` };
  return { ok: true, path, length: pathLength(path) };
}
