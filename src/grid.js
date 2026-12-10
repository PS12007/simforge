// Occupancy grid world + standardized challenge maps.
import * as GEN from './gen.js';
// One cell = 0.25 m. Coordinates are in cell units; cell (x,y) spans [x,x+1)×[y,y+1).

export const CELL_M = 0.25;
export const W = 96, H = 60;
// Terrain classes: traversal cost multipliers (also the robot's speed divisor in Drive)
export const TERRAIN = [{ id: 0, name: 'Floor', k: 1 }, { id: 1, name: 'Grass', k: 2 }, { id: 2, name: 'Mud', k: 4 }];
export const TERRAIN_K = TERRAIN.map(t => t.k);

export class Grid {
  constructor(w = W, h = H, data, terrain) {
    this.w = w; this.h = h;
    this.c = data ? data : new Uint8Array(w * h);
    this.t = terrain || new Uint8Array(w * h); // terrain class per cell: 0 floor, 1 grass, 2 mud
  }
  // traversal cost multiplier of a cell (1 = floor)
  k(x, y) { return this.inside(x, y) ? TERRAIN_K[this.t[y * this.w + x]] || 1 : 1; }
  idx(x, y) { return y * this.w + x; }
  inside(x, y) { return x >= 0 && y >= 0 && x < this.w && y < this.h; }
  get(x, y) { return this.inside(x, y) ? this.c[y * this.w + x] : 1; }
  set(x, y, v = 1) { if (this.inside(x, y)) this.c[y * this.w + x] = v; }
  free(x, y) { return this.get(x, y) === 0; }
  clone() { return new Grid(this.w, this.h, this.c.slice(), this.t.slice()); }
  rect(x0, y0, x1, y1, v = 1) {
    for (let y = Math.max(0, y0); y <= Math.min(this.h - 1, y1); y++)
      for (let x = Math.max(0, x0); x <= Math.min(this.w - 1, x1); x++) this.c[y * this.w + x] = v;
  }
  disc(cx, cy, r, v = 1) {
    for (let y = Math.floor(cy - r); y <= Math.ceil(cy + r); y++)
      for (let x = Math.floor(cx - r); x <= Math.ceil(cx + r); x++)
        if ((x + 0.5 - cx) ** 2 + (y + 0.5 - cy) ** 2 <= r * r) this.set(x, y, v);
  }
  // Dilate obstacles by r cells (robot footprint). Border counts as obstacle.
  inflate(r = 1) {
    const g = this.clone();
    if (r <= 0) return g;
    for (let y = 0; y < this.h; y++) for (let x = 0; x < this.w; x++) {
      if (this.c[y * this.w + x]) continue;
      let hit = false;
      for (let dy = -r; dy <= r && !hit; dy++) for (let dx = -r; dx <= r; dx++) {
        if (dx * dx + dy * dy > r * r + r) continue;
        if (this.get(x + dx, y + dy)) { hit = true; break; }
      }
      if (hit) g.c[y * this.w + x] = 2; // 2 = inflation margin
    }
    return g;
  }
  // Supercover line check in continuous coords (cell-center coords allowed).
  lineFree(x0, y0, x1, y1) {
    const dx = x1 - x0, dy = y1 - y0;
    const n = Math.ceil(Math.max(Math.abs(dx), Math.abs(dy)) * 3) + 1;
    for (let i = 0; i <= n; i++) {
      const t = i / n;
      if (this.get(Math.floor(x0 + dx * t), Math.floor(y0 + dy * t))) return false;
    }
    return true;
  }
  toJSON() { const o = { w: this.w, h: this.h, rle: rle(this.c) }; if (this.t.some(v => v)) o.ter = trle(this.t); return o; }
  static fromJSON(o) { return new Grid(o.w, o.h, unrle(o.rle, o.w * o.h), o.ter ? untrle(o.ter, o.w * o.h) : undefined); }
  terrainRect(x0, y0, x1, y1, v) { for (let y = Math.max(0, y0); y <= Math.min(this.h - 1, y1); y++) for (let x = Math.max(0, x0); x <= Math.min(this.w - 1, x1); x++) this.t[y * this.w + x] = v; }
}

function rle(a) {
  const out = []; let v = a[0], n = 0;
  for (let i = 0; i < a.length; i++) { const b = a[i] ? 1 : 0; if (b === v) n++; else { out.push(n); v = b; n = 1; } }
  out.push(n); return (a[0] ? '1:' : '0:') + out.join('.');
}
// multi-valued run-length: "v*n,v*n"
function trle(a) { const out = []; let v = a[0], n = 0; for (let i = 0; i < a.length; i++) { if (a[i] === v) n++; else { out.push(v + '*' + n); v = a[i]; n = 1; } } out.push(v + '*' + n); return out.join(','); }
function untrle(s, len) { const a = new Uint8Array(len); let i = 0; for (const r of s.split(',')) { const [v, n] = r.split('*').map(Number); a.fill(v, i, i + n); i += n; } return a; }
function unrle(s, len) {
  const a = new Uint8Array(len); const [first, body] = s.split(':');
  let v = +first, i = 0;
  for (const n of body.split('.').map(Number)) { if (v) a.fill(1, i, i + n); i += n; v ^= 1; }
  return a;
}

export function rng(seed) {
  let a = seed >>> 0 || 1;
  return () => { a |= 0; a = (a + 0x6D2B79F5) | 0; let t = Math.imul(a ^ (a >>> 15), 1 | a); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
}

function border(g) { g.rect(0, 0, g.w - 1, 0); g.rect(0, g.h - 1, g.w - 1, g.h - 1); g.rect(0, 0, 0, g.h - 1); g.rect(g.w - 1, 0, g.w - 1, g.h - 1); }

// Each challenge: build(seed) -> { grid, start:[x,y], goal:[x,y], movers:[{x,y,w,h,ax,ay,bx,by,speed}] }
export const CHALLENGES = [
  {
    id: 'field', name: 'Open Field', code: 'F-01',
    desc: 'Sparse crates on open ground. Baseline: everyone should succeed.',
    build(seed) {
      const r = rng(seed), g = new Grid(); border(g);
      for (let i = 0; i < 26; i++) {
        const x = 8 + Math.floor(r() * 78), y = 4 + Math.floor(r() * 52), w = 2 + Math.floor(r() * 5), h = 2 + Math.floor(r() * 5);
        g.rect(x, y, x + w, y + h);
      }
      clearAround(g, 4, 30, 3); clearAround(g, 91, 30, 3);
      return { grid: g, start: [4, 30], goal: [91, 30], movers: defaultMovers(r, 3) };
    },
  },
  {
    id: 'maze', name: 'Labyrinth', code: 'M-02',
    desc: 'Perfect maze, one true route. Punishes greedy search.',
    build(seed) {
      const r = rng(seed), g = new Grid(); g.c.fill(1);
      const cs = 6, mw = Math.floor((W - 2) / cs), mh = Math.floor((H - 2) / cs);
      const seen = new Uint8Array(mw * mh), stack = [[0, 0]]; seen[0] = 1;
      const carve = (mx, my) => g.rect(1 + mx * cs + 1, 1 + my * cs + 1, 1 + mx * cs + cs - 2, 1 + my * cs + cs - 2, 0);
      carve(0, 0);
      while (stack.length) {
        const [cx, cy] = stack[stack.length - 1];
        const nb = [[1, 0], [-1, 0], [0, 1], [0, -1]].map(([dx, dy]) => [cx + dx, cy + dy]).filter(([x, y]) => x >= 0 && y >= 0 && x < mw && y < mh && !seen[y * mw + x]);
        if (!nb.length) { stack.pop(); continue; }
        const [nx, ny] = nb[Math.floor(r() * nb.length)];
        seen[ny * mw + nx] = 1; carve(nx, ny);
        // knock down wall between
        const x0 = 1 + Math.min(cx, nx) * cs + 1, y0 = 1 + Math.min(cy, ny) * cs + 1;
        if (nx !== cx) g.rect(x0, y0, x0 + 2 * cs - 3, y0 + cs - 3, 0); else g.rect(x0, y0, x0 + cs - 3, y0 + 2 * cs - 3, 0);
        stack.push([nx, ny]);
      }
      const start = [1 + 3, 1 + 3], goal = [1 + (mw - 1) * cs + 3, 1 + (mh - 1) * cs + 3];
      return { grid: g, start, goal, movers: [] };
    },
  },
  {
    id: 'warehouse', name: 'Warehouse', code: 'W-03',
    desc: 'Rack rows with cross-aisles and forklifts. The classic AMR job.',
    build(seed) {
      const r = rng(seed), g = new Grid(); border(g);
      for (let row = 0; row < 6; row++) {
        const y = 7 + row * 8;
        for (let seg = 0; seg < 4; seg++) {
          const x = 12 + seg * 20;
          if (r() < 0.12) continue;
          g.rect(x, y, x + 15, y + 2);
        }
      }
      g.rect(0, 0, 8, 4, 0); border(g);
      const movers = [];
      for (let i = 0; i < 4; i++) {
        const y = 4 + Math.floor(r() * 6) * 8 + 1;
        movers.push({ x: 10, y, w: 3, h: 2, ax: 10, ay: y + 1, bx: 84, by: y + 1, speed: 3 + r() * 3, t: r() });
      }
      return { grid: g, start: [4, 4], goal: [90, 55], movers };
    },
  },
  {
    id: 'forest', name: 'Pine Forest', code: 'P-04',
    desc: 'Dense random trunks. Many near-equal routes, rough for samplers.',
    build(seed) {
      const r = rng(seed), g = new Grid(); border(g);
      for (let i = 0; i < 95; i++) g.disc(6 + r() * 84, 3 + r() * 54, 0.8 + r() * 1.6);
      clearAround(g, 4, 6, 3); clearAround(g, 91, 54, 3);
      return { grid: g, start: [4, 6], goal: [91, 54], movers: defaultMovers(r, 2) };
    },
  },
  {
    id: 'trap', name: 'Bug Trap', code: 'B-05',
    desc: 'A U-shaped cup opening away from the goal. Local minima city.',
    build(seed) {
      const r = rng(seed), g = new Grid(); border(g);
      const cx = 34 + Math.floor(r() * 6), cy = 30;
      g.rect(cx - 10, cy - 14, cx + 12, cy - 12); g.rect(cx - 10, cy + 12, cx + 12, cy + 14); g.rect(cx + 10, cy - 14, cx + 12, cy + 14);
      g.rect(cx - 10, cy - 14, cx - 8, cy - 4); g.rect(cx - 10, cy + 4, cx - 8, cy + 14);
      for (let i = 0; i < 8; i++) { const x = 60 + Math.floor(r() * 26), y = 6 + Math.floor(r() * 48); g.rect(x, y, x + 2, y + 5); }
      clearAround(g, 88, 30, 3);
      return { grid: g, start: [cx + 2, cy], goal: [88, 30], movers: [] };
    },
  },
  {
    id: 'narrow', name: 'Needle Gap', code: 'N-06',
    desc: 'Two walls, each pierced by one tight gap. Samplers starve here.',
    build(seed) {
      const r = rng(seed), g = new Grid(); border(g);
      const g1 = 8 + Math.floor(r() * 44), g2 = 8 + Math.floor(r() * 44);
      g.rect(32, 0, 34, H - 1); g.rect(32, g1, 34, g1 + 3, 0);
      g.rect(62, 0, 64, H - 1); g.rect(62, g2, 64, g2 + 3, 0);
      return { grid: g, start: [8, 30], goal: [88, 30], movers: [] };
    },
  },
  {
    id: 'office', name: 'Office Floor', code: 'O-07',
    desc: 'Rooms, doors and a corridor. Real indoor topology.',
    build(seed) {
      const r = rng(seed), g = new Grid(); border(g);
      g.rect(0, 22, W - 1, 23); g.rect(0, 36, W - 1, 37);
      for (let x = 16; x < W - 4; x += 16) { g.rect(x, 0, x + 1, 22); g.rect(x, 37, x + 1, H - 1); }
      for (let x = 0; x < W - 4; x += 16) {
        const d1 = x + 4 + Math.floor(r() * 8), d2 = x + 4 + Math.floor(r() * 8);
        g.rect(d1, 22, d1 + 3, 23, 0); g.rect(d2, 36, d2 + 3, 37, 0);
        if (r() < 0.6) { const y = 4 + Math.floor(r() * 12); g.rect(x + 5, y, x + 10, y + 2); }
        if (r() < 0.6) { const y = 42 + Math.floor(r() * 12); g.rect(x + 5, y, x + 10, y + 2); }
      }
      return { grid: g, start: [8, 8], goal: [88, 52], movers: [{ x: 10, y: 29, w: 2, h: 2, ax: 6, ay: 29, bx: 88, by: 29, speed: 4, t: 0.3 }] };
    },
  },
  {
    id: 'swamp', name: 'Swamp Crossing', code: 'T-08', terrain: true,
    desc: 'Mud is passable but costs ×4, grass ×2. The straight line is short but slow; cost-aware planners detour over the causeways.',
    build(seed) {
      const r = rng(seed), g = new Grid(); border(g);
      for (let x = 1; x < 95; x++) {
        const wob = Math.round(Math.sin(x * 0.18 + seed) * 3 + Math.sin(x * 0.07) * 2);
        g.terrainRect(x, 14 + wob, x, 19 + wob, 1); g.terrainRect(x, 40 + wob, x, 45 + wob, 1);
        g.terrainRect(x, 20 + wob, x, 39 + wob, 2);
      }
      const c1 = 14 + Math.floor(r() * 10), c2 = 68 + Math.floor(r() * 12);
      g.terrainRect(c1, 8, c1 + 4, 52, 0); g.terrainRect(c2, 8, c2 + 4, 52, 0);
      for (let i = 0; i < 18; i++) { const x = 8 + Math.floor(r() * 80), y = 22 + Math.floor(r() * 16); if (Math.abs(x - c1 - 2) > 5 && Math.abs(x - c2 - 2) > 5) g.disc(x, y, 1 + r() * 1.4); }
      for (let i = 0; i < 10; i++) { const x = 6 + Math.floor(r() * 84), y = r() < .5 ? 4 + Math.floor(r() * 7) : 49 + Math.floor(r() * 7); g.rect(x, y, x + 1 + Math.floor(r() * 3), y + 1 + Math.floor(r() * 2)); }
      clearAround(g, 47, 5, 3); clearAround(g, 47, 54, 3);
      return { grid: g, start: [47, 5], goal: [47, 54], movers: [] };
    },
  },
  { id: 'caves', name: 'Caverns', code: 'G-09', gen: true, desc: 'Generated: cellular-automaton caves. Organic walls, dead-end pockets filled in. Every seed is a new cave.', build: s => GEN.caves(s) },
  { id: 'rooms', name: 'Rooms', code: 'G-10', gen: true, desc: 'Generated: binary-space-partition rooms joined by corridors, with a few shortcut loops. Every seed is a new floor plan.', build: s => GEN.rooms(s) },
  { id: 'braid', name: 'Braided Maze', code: 'G-11', gen: true, desc: 'Generated: recursive-backtracker maze with 12% extra openings, so there are many routes and only one is shortest.', build: s => GEN.maze(s) },
];

function clearAround(g, x, y, r) { g.rect(x - r, y - r, x + r, y + r, 0); border(g); }

function defaultMovers(r, n) {
  const m = [];
  for (let i = 0; i < n; i++) {
    const ax = 15 + r() * 66, ay = 6 + r() * 48, ang = r() * Math.PI, len = 10 + r() * 18;
    m.push({ x: ax, y: ay, w: 2, h: 2, ax, ay, bx: Math.min(90, Math.max(5, ax + Math.cos(ang) * len)), by: Math.min(55, Math.max(4, ay + Math.sin(ang) * len)), speed: 2 + r() * 3, t: r() });
  }
  return m;
}

export function nearestFree(g, [x, y]) {
  x = Math.floor(x); y = Math.floor(y);
  for (let r = 0; r < 12; r++) for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++)
    if (Math.max(Math.abs(dx), Math.abs(dy)) === r && !g.get(x + dx, y + dy)) return [x + dx, y + dy];
  return [x, y];
}

export function buildChallenge(id, seed = 7) {
  const ch = CHALLENGES.find(c => c.id === id) || CHALLENGES[0];
  const out = ch.build(seed);
  out.movers = out.movers.map(m => ({ ...m, t: m.t || 0 }));
  const inf = out.grid.inflate(1);
  out.start = nearestFree(inf, out.start); out.goal = nearestFree(inf, out.goal);
  return out;
}

// Advance movers along their segments (ping-pong) and return their cell footprints.
export function stepMovers(movers, dt) {
  for (const m of movers) {
    const len = Math.hypot(m.bx - m.ax, m.by - m.ay) || 1;
    m.t = (m.t + (m.speed * dt) / len) % 2;
    const s = m.t < 1 ? m.t : 2 - m.t;
    m.x = m.ax + (m.bx - m.ax) * s; m.y = m.ay + (m.by - m.ay) * s;
  }
}
export function composeTruth(base, movers, out) {
  out.c.set(base.c);
  for (const m of movers) out.rect(Math.floor(m.x - m.w / 2), Math.floor(m.y - m.h / 2), Math.floor(m.x + m.w / 2) - 1 + 1, Math.floor(m.y + m.h / 2) - 1 + 1);
  return out;
}
