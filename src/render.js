// Drafting-sheet renderer: paper, grid, hatched obstacles, rulers, zone marks, annotations.
import { CELL_M } from './grid.js';

// Graphite theme: a quieter sheet (solid walls with faint hatching, no outer drafting frame)
const SLEEK = !!globalThis.SF_PAL;
export const INK = '#1b2430', INK2 = '#4a5563', PAPER = (globalThis.SF_PAL?.paper || '#ffffff'), RULE = (globalThis.SF_PAL?.rule || '#dbe5f0'), ACC = (globalThis.SF_PAL?.acc || '#0284c7'), COBALT = '#1f4e8c';

export class Sheet {
  constructor(canvas) {
    this.cv = canvas; this.ctx = canvas.getContext('2d');
    this.stat = document.createElement('canvas'); // static map layer
    this.trace = document.createElement('canvas'); // exploration layer (incremental)
    this.margin = 30; this.dirty = true;
    this.hatch = null;
  }
  resize(grid) {
    const r = this.cv.parentElement.getBoundingClientRect(), dpr = Math.min(2, window.devicePixelRatio || 1);
    const m = this.margin;
    const cp = Math.max(2.2, Math.min((r.width - 2 * m - 8) / grid.w, (r.height - 2 * m - 8) / grid.h));
    this.cp = cp; this.dpr = dpr; this.gw = grid.w; this.gh = grid.h;
    const W = Math.round(grid.w * cp + 2 * m), H = Math.round(grid.h * cp + 2 * m);
    for (const c of [this.cv, this.stat, this.trace]) { c.width = W * dpr; c.height = H * dpr; }
    this.cv.style.width = W + 'px'; this.cv.style.height = H + 'px';
    this.W = W; this.H = H; this.dirty = true; this.clearTrace();
  }
  // world (cells) -> css px
  X(x) { return this.margin + x * this.cp; }
  Y(y) { return this.margin + y * this.cp; }
  toCell(px, py) { return [(px - this.margin) / this.cp, (py - this.margin) / this.cp]; }

  makeHatch(ctx) {
    const p = document.createElement('canvas'), s = Math.round(7 * this.dpr); p.width = p.height = s;
    const c = p.getContext('2d'); c.fillStyle = (globalThis.SF_PAL?.wall || '#e3ebf4'); c.fillRect(0, 0, s, s);
    c.strokeStyle = SLEEK ? 'rgba(27,36,48,0.16)' : 'rgba(27,36,48,0.55)'; c.lineWidth = 0.9 * this.dpr;
    c.beginPath(); c.moveTo(-1, s + 1); c.lineTo(s + 1, -1); c.moveTo(-1, 1); c.lineTo(1, -1); c.moveTo(s - 1, s + 1); c.lineTo(s + 1, s - 1); c.stroke();
    return ctx.createPattern(p, 'repeat');
  }

  drawStatic(grid, opts = {}) {
    const c = this.stat.getContext('2d'), d = this.dpr, cp = this.cp, m = this.margin;
    c.setTransform(d, 0, 0, d, 0, 0);
    c.fillStyle = PAPER; c.fillRect(0, 0, this.W, this.H);
    // grid
    const x0 = m, y0 = m, x1 = m + grid.w * cp, y1 = m + grid.h * cp;
    if (cp >= 5) { c.strokeStyle = 'rgba(31,78,140,0.07)'; c.lineWidth = 1; c.beginPath(); for (let x = 0; x <= grid.w; x++) { c.moveTo(x0 + x * cp + .5, y0); c.lineTo(x0 + x * cp + .5, y1); } for (let y = 0; y <= grid.h; y++) { c.moveTo(x0, y0 + y * cp + .5); c.lineTo(x1, y0 + y * cp + .5); } c.stroke(); }
    c.strokeStyle = 'rgba(31,78,140,0.16)'; c.beginPath(); for (let x = 0; x <= grid.w; x += 4) { c.moveTo(x0 + x * cp + .5, y0); c.lineTo(x0 + x * cp + .5, y1); } for (let y = 0; y <= grid.h; y += 4) { c.moveTo(x0, y0 + y * cp + .5); c.lineTo(x1, y0 + y * cp + .5); } c.stroke();
    // terrain: grass = green wash + tufts, mud = umber wash + ripples (drawn under everything else)
    if (grid.t && grid.t.some(v => v)) {
      const fills = [null, 'rgba(92,140,64,0.16)', 'rgba(124,58,237,0.22)'];
      for (let y = 0; y < grid.h; y++) for (let x = 0; x < grid.w; x++) { const t = grid.t[y * grid.w + x]; if (t) { c.fillStyle = fills[t]; c.fillRect(x0 + x * cp, y0 + y * cp, cp, cp); } }
      c.lineWidth = 1; c.beginPath(); c.strokeStyle = 'rgba(62,110,44,0.55)';
      for (let y = 0; y < grid.h; y += 2) for (let x = (y / 2) % 2; x < grid.w; x += 3) if (grid.t[y * grid.w + x] === 1) { const X = x0 + (x + .5) * cp, Y = y0 + (y + .7) * cp, s = cp * .35; c.moveTo(X - s, Y - s); c.lineTo(X, Y); c.lineTo(X + s, Y - s); }
      c.stroke(); c.beginPath(); c.strokeStyle = 'rgba(91,33,182,0.5)';
      for (let y = 1; y < grid.h; y += 3) for (let x = (y % 2) * 2; x < grid.w - 2; x += 4) if (grid.t[y * grid.w + x] === 2 && grid.t[y * grid.w + x + 2] === 2) { const X = x0 + x * cp, Y = y0 + (y + .5) * cp, q = cp * .5; c.moveTo(X, Y); c.quadraticCurveTo(X + q, Y - q * .6, X + 2 * q, Y); c.quadraticCurveTo(X + 3 * q, Y + q * .6, X + 4 * q, Y); }
      c.stroke();
    }
    // inflation margin
    if (opts.inflated) {
      c.fillStyle = 'rgba(2,132,199,0.07)';
      for (let y = 0; y < grid.h; y++) for (let x = 0; x < grid.w; x++) if (opts.inflated.c[y * grid.w + x] === 2) c.fillRect(x0 + x * cp, y0 + y * cp, cp, cp);
    }
    // obstacles, hatched
    this.hatch = this.makeHatch(c);
    c.fillStyle = this.hatch;
    c.save(); c.setTransform(1, 0, 0, 1, 0, 0); c.scale(d, d);
    c.beginPath();
    for (let y = 0; y < grid.h; y++) { let run = -1; for (let x = 0; x <= grid.w; x++) { const o = x < grid.w && grid.c[y * grid.w + x] === 1; if (o && run < 0) run = x; if (!o && run >= 0) { c.rect(x0 + run * cp, y0 + y * cp, (x - run) * cp, cp); run = -1; } } }
    c.restore(); c.setTransform(1, 0, 0, 1, 0, 0); c.fill(); c.setTransform(d, 0, 0, d, 0, 0);
    // outlines
    c.strokeStyle = INK; c.lineWidth = 1.4; c.lineCap = 'square'; c.beginPath();
    const occ = (x, y) => x >= 0 && y >= 0 && x < grid.w && y < grid.h && grid.c[y * grid.w + x] === 1;
    for (let y = 0; y < grid.h; y++) for (let x = 0; x < grid.w; x++) {
      if (!occ(x, y)) continue; const X = x0 + x * cp, Y = y0 + y * cp;
      if (!occ(x, y - 1) && y > 0) { c.moveTo(X, Y); c.lineTo(X + cp, Y); }
      if (!occ(x, y + 1) && y < grid.h - 1) { c.moveTo(X, Y + cp); c.lineTo(X + cp, Y + cp); }
      if (!occ(x - 1, y) && x > 0) { c.moveTo(X, Y); c.lineTo(X, Y + cp); }
      if (!occ(x + 1, y) && x < grid.w - 1) { c.moveTo(X + cp, Y); c.lineTo(X + cp, Y + cp); }
    }
    c.stroke();
    // sheet frame + rulers
    c.strokeStyle = INK; c.lineWidth = 1.6; c.strokeRect(x0 - .5, y0 - .5, grid.w * cp + 1, grid.h * cp + 1);
    if (!SLEEK) { c.lineWidth = 0.8; c.strokeRect(6.5, 6.5, this.W - 13, this.H - 13); }
    c.fillStyle = INK2; c.font = SLEEK ? '500 9px "Martian Mono", monospace' : '500 9px "Martian Mono", monospace'; c.textAlign = 'center'; c.textBaseline = 'middle';
    c.strokeStyle = SLEEK ? 'rgba(74,85,99,0.45)' : INK2; c.beginPath();
    for (let x = 0; x <= grid.w; x++) { const m1 = x % 4 === 0, len = m1 ? 7 : 3, X = x0 + x * cp + .5; c.moveTo(X, y0 - 1); c.lineTo(X, y0 - 1 - len); c.moveTo(X, y1 + 1); c.lineTo(X, y1 + 1 + len); if (x % 8 === 0) { c.fillText(`${x * CELL_M}`, X, y0 - 15); } }
    for (let y = 0; y <= grid.h; y++) { const m1 = y % 4 === 0, len = m1 ? 7 : 3, Y = y0 + y * cp + .5; c.moveTo(x0 - 1, Y); c.lineTo(x0 - 1 - len, Y); c.moveTo(x1 + 1, Y); c.lineTo(x1 + 1 + len, Y); if (y % 8 === 0 && y) { c.save(); c.translate(x0 - 16, Y); c.rotate(-Math.PI / 2); c.fillText(`${y * CELL_M}`, 0, 0); c.restore(); } }
    c.stroke();
    // zone letters on bottom/right margin
    c.font = SLEEK ? '500 9px "Martian Mono", monospace' : '600 9px "Martian Mono", monospace'; c.fillStyle = SLEEK ? 'rgba(74,85,99,0.45)' : 'rgba(74,85,99,0.8)';
    const cols = 8, rows = 5;
    for (let i = 0; i < cols; i++) c.fillText(String(i + 1), x0 + (i + 0.5) * grid.w * cp / cols, y1 + 16);
    for (let j = 0; j < rows; j++) c.fillText('ABCDE'[j], x1 + 16, y0 + (j + 0.5) * grid.h * cp / rows);
    c.textAlign = 'left'; c.fillText('m', x0 - 22, y0 - 15);
    this.dirty = false;
  }

  clearTrace() { const c = this.trace.getContext('2d'); c.setTransform(1, 0, 0, 1, 0, 0); c.clearRect(0, 0, this.trace.width, this.trace.height); this.traceN = 0; this.edgeN = 0; }
  // Paint exploration cells [from, to) with an order-based tint.
  paintCells(cells, from, to, total, w, hue = 'blue') {
    const c = this.trace.getContext('2d'), d = this.dpr, cp = this.cp;
    c.setTransform(d, 0, 0, d, 0, 0);
    for (let k = from; k < to; k++) {
      const i = cells[k], x = i % w, y = (i / w) | 0, f = k / Math.max(1, total);
      c.fillStyle = hue === 'blue' ? `rgba(${31 + f * 60 | 0},${78 + f * 50 | 0},${140 + f * 40 | 0},${0.30 - f * 0.12})` : `rgba(107,70,193,${0.28 - f * 0.1})`;
      c.fillRect(this.margin + x * cp + 0.5, this.margin + y * cp + 0.5, cp - 1, cp - 1);
    }
  }
  paintEdges(edges, from, to, color = 'rgba(27,36,48,0.42)') {
    const c = this.trace.getContext('2d'), d = this.dpr; c.setTransform(d, 0, 0, d, 0, 0);
    c.strokeStyle = color; c.lineWidth = 0.8; c.beginPath();
    for (let k = from; k < to; k += 4) { c.moveTo(this.X(edges[k]), this.Y(edges[k + 1])); c.lineTo(this.X(edges[k + 2]), this.Y(edges[k + 3])); }
    c.stroke();
    c.fillStyle = color;
    if ((to - from) / 4 < 3000 && edges.length < 40000) for (let k = from; k < to; k += 4) c.fillRect(this.X(edges[k + 2]) - 1, this.Y(edges[k + 3]) - 1, 2, 2);
  }

  begin() {
    const c = this.ctx; c.setTransform(1, 0, 0, 1, 0, 0);
    c.drawImage(this.stat, 0, 0); c.drawImage(this.trace, 0, 0);
    c.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    return c;
  }

  path(p, color = ACC, { width = 2.4, dash = null, nodes = true, label = null, alpha = 1 } = {}) {
    if (!p || p.length < 2) return;
    const c = this.ctx; c.save(); c.globalAlpha = alpha;
    c.strokeStyle = PAPER; c.lineWidth = width + 3; c.lineJoin = 'round'; c.lineCap = 'round';
    c.beginPath(); p.forEach((q, i) => i ? c.lineTo(this.X(q[0]), this.Y(q[1])) : c.moveTo(this.X(q[0]), this.Y(q[1]))); c.stroke();
    c.strokeStyle = color; c.lineWidth = width; if (dash) c.setLineDash(dash);
    c.stroke(); c.setLineDash([]);
    if (nodes && p.length < 80) { c.fillStyle = PAPER; c.strokeStyle = color; c.lineWidth = 1.2; for (const q of p) { c.beginPath(); c.arc(this.X(q[0]), this.Y(q[1]), 2.2, 0, 7); c.fill(); c.stroke(); } }
    if (label) {
      const q = p[Math.floor(p.length * 0.55)];
      this.leader(this.X(q[0]), this.Y(q[1]), label, color);
    }
    c.restore();
  }
  // annotation leader with text box (drafting callout)
  leader(x, y, text, color = INK) {
    const c = this.ctx; c.save();
    const dx = x > this.W * 0.6 ? -1 : 1, dy = y > this.H * 0.5 ? -1 : 1;
    const ex = x + 26 * dx, ey = y + 22 * dy;
    c.strokeStyle = color; c.lineWidth = 1; c.beginPath(); c.moveTo(x, y); c.lineTo(ex, ey); c.lineTo(ex + 10 * dx, ey); c.stroke();
    c.beginPath(); c.arc(x, y, 2.5, 0, 7); c.fillStyle = color; c.fill();
    c.font = '600 10.5px "Martian Mono", monospace'; const tw = c.measureText(text).width;
    // keep the label box on the sheet (narrow screens put long labels past the edge)
    const bx = Math.max(2, Math.min(this.W - tw - 12, dx > 0 ? ex + 12 : ex - 12 - tw - 10)), by = Math.max(2, Math.min(this.H - 20, ey - 9));
    c.fillStyle = PAPER; c.fillRect(bx, by, tw + 10, 18); c.strokeRect(bx + .5, by + .5, tw + 9, 17);
    c.fillStyle = color; c.textBaseline = 'middle'; c.textAlign = 'left'; c.fillText(text, bx + 5, by + 9.5);
    c.restore();
  }
  marker(p, kind) {
    const c = this.ctx, x = this.X(p[0] + 0.5), y = this.Y(p[1] + 0.5), r = Math.max(6, this.cp * 0.9);
    c.save(); c.lineWidth = 1.5;
    if (kind === 'start') {
      c.fillStyle = PAPER; c.strokeStyle = INK; c.beginPath(); c.arc(x, y, r, 0, 7); c.fill(); c.stroke();
      c.beginPath(); c.moveTo(x - r - 4, y); c.lineTo(x + r + 4, y); c.moveTo(x, y - r - 4); c.lineTo(x, y + r + 4); c.stroke();
      c.fillStyle = INK; c.font = '700 9px "Martian Mono", monospace'; c.textAlign = 'center'; c.textBaseline = 'middle'; c.fillText('S', x, y + 0.5);
    } else {
      c.strokeStyle = ACC; c.fillStyle = PAPER;
      c.beginPath(); c.arc(x, y, r + 3, 0, 7); c.fill(); c.stroke();
      c.beginPath(); c.arc(x, y, r * 0.55, 0, 7); c.fillStyle = ACC; c.fill();
      c.beginPath(); c.moveTo(x - r - 7, y); c.lineTo(x - r + 1, y); c.moveTo(x + r - 1, y); c.lineTo(x + r + 7, y); c.moveTo(x, y - r - 7); c.lineTo(x, y - r + 1); c.moveTo(x, y + r - 1); c.lineTo(x, y + r + 7); c.stroke();
    }
    c.restore();
  }
  robot(pose, { color = INK, ghost = false, r = 0.9 } = {}) {
    const c = this.ctx, x = this.X(pose.x), y = this.Y(pose.y), R = r * this.cp;
    c.save(); c.globalAlpha = ghost ? 0.5 : 1;
    c.fillStyle = ghost ? 'transparent' : (globalThis.SF_PAL?.hi || '#ffffff'); c.strokeStyle = color; c.lineWidth = 1.8; if (ghost) c.setLineDash([3, 2]);
    c.beginPath(); c.arc(x, y, R, 0, 7); c.fill(); c.stroke(); c.setLineDash([]);
    c.translate(x, y); c.rotate(pose.th);
    c.fillStyle = color; c.beginPath(); c.moveTo(R * 0.85, 0); c.lineTo(-R * 0.35, R * 0.5); c.lineTo(-R * 0.15, 0); c.lineTo(-R * 0.35, -R * 0.5); c.closePath(); c.fill();
    // wheels
    if (!ghost) { c.fillStyle = INK; c.fillRect(-R * 0.4, -R - 1.5, R * 0.8, 3); c.fillRect(-R * 0.4, R - 1.5, R * 0.8, 3); }
    c.restore();
  }
  lidar(pose, lidar, { rays = true, color = ACC } = {}) {
    const c = this.ctx; c.save();
    if (rays) {
      c.strokeStyle = 'rgba(2,132,199,0.13)'; c.lineWidth = 1; c.beginPath();
      for (let i = 0; i < lidar.beams; i += 2) { const a = pose.th + lidar.angle(i), d = lidar.ranges[i]; c.moveTo(this.X(pose.x), this.Y(pose.y)); c.lineTo(this.X(pose.x + Math.cos(a) * d), this.Y(pose.y + Math.sin(a) * d)); }
      c.stroke();
    }
    c.fillStyle = color;
    for (let i = 0; i < lidar.beams; i++) { const d = lidar.ranges[i]; if (d >= lidar.range - 0.01) continue; const a = pose.th + lidar.angle(i); c.fillRect(this.X(pose.x + Math.cos(a) * d) - 1.3, this.Y(pose.y + Math.sin(a) * d) - 1.3, 2.6, 2.6); }
    c.restore();
  }
  movers(ms) {
    const c = this.ctx; c.save();
    for (const m of ms) {
      const x = this.X(Math.floor(m.x - m.w / 2)), y = this.Y(Math.floor(m.y - m.h / 2)), w = (m.w + 1) * this.cp, h = (m.h + 1) * this.cp;
      c.setLineDash([4, 3]); c.strokeStyle = 'rgba(31,78,140,0.35)'; c.lineWidth = 1; c.beginPath(); c.moveTo(this.X(m.ax), this.Y(m.ay)); c.lineTo(this.X(m.bx), this.Y(m.by)); c.stroke(); c.setLineDash([]);
      c.fillStyle = '#f472b6'; c.strokeStyle = INK; c.lineWidth = 1.4; c.fillRect(x, y, w, h); c.strokeRect(x + .5, y + .5, w - 1, h - 1);
      c.save(); c.beginPath(); c.rect(x, y, w, h); c.clip(); c.strokeStyle = INK; c.lineWidth = 2;
      for (let k = -h; k < w; k += 6) { c.beginPath(); c.moveTo(x + k, y + h); c.lineTo(x + k + h, y); c.stroke(); } c.restore();
    }
    c.restore();
  }
  trail(t, color, dash) {
    if (t.length < 2) return; const c = this.ctx; c.save(); c.strokeStyle = color; c.lineWidth = 1.6; if (dash) c.setLineDash(dash);
    c.beginPath(); t.forEach((q, i) => i ? c.lineTo(this.X(q[0]), this.Y(q[1])) : c.moveTo(this.X(q[0]), this.Y(q[1]))); c.stroke(); c.restore();
  }
  // SLAM map overlay: unknown = paper, free = white, occupied = ink.
  slamMap(slam, alpha = 1) {
    const w = slam.w, h = slam.h;
    if (!this.mapImg || this.mapImg.width !== w) { this.mapImg = document.createElement('canvas'); this.mapImg.width = w; this.mapImg.height = h; this.mapData = this.mapImg.getContext('2d').createImageData(w, h); }
    const d = this.mapData.data, lo = slam.lo;
    for (let i = 0; i < w * h; i++) {
      const l = lo[i], o = i * 4;
      if (l > 0.5) { const k = Math.min(1, l / 3); d[o] = 27 + (1 - k) * 120; d[o + 1] = 36 + (1 - k) * 120; d[o + 2] = 48 + (1 - k) * 120; d[o + 3] = 255; }
      else if (l < -0.5) { d[o] = 255; d[o + 1] = 253; d[o + 2] = 248; d[o + 3] = 255; }
      else { d[o] = 214; d[o + 1] = 222; d[o + 2] = 232; d[o + 3] = 255; }
    }
    this.mapImg.getContext('2d').putImageData(this.mapData, 0, 0);
    const c = this.ctx; c.save(); c.globalAlpha = alpha; c.imageSmoothingEnabled = false;
    c.drawImage(this.mapImg, this.margin, this.margin, w * this.cp, h * this.cp); c.restore();
  }
  // dimension line between two points (drafting style)
  dimension(a, b, text) {
    const c = this.ctx, x0 = this.X(a[0]), y0 = this.Y(a[1]), x1 = this.X(b[0]), y1 = this.Y(b[1]);
    const ang = Math.atan2(y1 - y0, x1 - x0), nx = -Math.sin(ang) * 16, ny = Math.cos(ang) * 16;
    c.save(); c.strokeStyle = INK2; c.fillStyle = INK2; c.lineWidth = 0.8; c.setLineDash([2, 3]);
    c.beginPath(); c.moveTo(x0, y0); c.lineTo(x0 + nx * 1.2, y0 + ny * 1.2); c.moveTo(x1, y1); c.lineTo(x1 + nx * 1.2, y1 + ny * 1.2); c.stroke(); c.setLineDash([]);
    c.beginPath(); c.moveTo(x0 + nx, y0 + ny); c.lineTo(x1 + nx, y1 + ny); c.stroke();
    for (const [x, y, s] of [[x0 + nx, y0 + ny, 1], [x1 + nx, y1 + ny, -1]]) { c.save(); c.translate(x, y); c.rotate(ang); c.beginPath(); c.moveTo(0, 0); c.lineTo(7 * s, -2.5); c.lineTo(7 * s, 2.5); c.closePath(); c.fill(); c.restore(); }
    c.translate((x0 + x1) / 2 + nx, (y0 + y1) / 2 + ny); let r = ang; if (r > Math.PI / 2 || r < -Math.PI / 2) r += Math.PI; c.rotate(r);
    c.font = '600 10px "Martian Mono", monospace'; const tw = c.measureText(text).width; c.fillStyle = PAPER; c.fillRect(-tw / 2 - 4, -7, tw + 8, 14);
    c.fillStyle = INK; c.textAlign = 'center'; c.textBaseline = 'middle'; c.fillText(text, 0, 0.5);
    c.restore();
  }
  cursor(cx, cy, size, tool) {
    if (cx == null) return; const c = this.ctx; c.save();
    c.strokeStyle = tool === 'erase' ? COBALT : ACC; c.lineWidth = 1; c.setLineDash([3, 2]);
    const r = Math.floor(size / 2);
    c.strokeRect(this.X(Math.floor(cx) - r) + .5, this.Y(Math.floor(cy) - r) + .5, size * this.cp, size * this.cp);
    c.restore();
  }
}
