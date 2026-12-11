import { Grid, CHALLENGES, buildChallenge, CELL_M, nearestFree, composeTruth, TERRAIN } from './grid.js';
import { PLANNERS, plannerById, pathLength, pathCost, pathTurning, pathClearance, smoothPath, SAMPLING_BUDGET, budgetOpts } from './planners.js';
import { Mission, castRay } from './robot.js';
import { Slam } from './slam.js';
import { Localizer } from './localize.js';
import { Sheet, INK, ACC, COBALT } from './render.js';
import { TEMPLATE, EXAMPLES } from './custom.js';
import { dijkstraField } from './hybrid.js';
import { startTour } from './tour.js';
import { optimizeOrder } from './waypoints.js';
import { speedProfile, speedColor } from './profile.js';
import { Coverage, COVER_STRATS, BOT_COLORS } from './coverage.js';
import { makeTasks, solveIndependent, solvePrioritized, executePlan, FLEET_COLORS, Lifelong } from './mapf.js';
import { ArmLab, ARM } from './arm.js';
import { createPalette } from './palette.js';
import { BOT_COLORS as COVER_COLORS } from './coverage.js';
// Ice theme: route colours become a bright LED-style set (no oranges or browns), still readable on white
if (globalThis.SF_PAL?.ice) {
  const ICE = { astar: '#0ea5e9', dijkstra: '#4f46e5', bfs: '#64748b', greedy: '#d946ef', wastar: '#06b6d4', jps: '#14b8a6', vis: '#8b5cf6', theta: '#16a34a',
    dstar: '#a855f7', rrt: '#f43f5e', rrtstar: '#ec4899', rrtc: '#be185d', hybrid: '#65a30d', qlearn: '#4d7c0f', prm: '#3b82f6' };
  for (const p of PLANNERS) if (ICE[p.id]) p.color = ICE[p.id];
  FLEET_COLORS.splice(0, FLEET_COLORS.length, '#0ea5e9', '#8b5cf6', '#16a34a', '#ec4899', '#4d7c0f', '#14b8a6', '#f43f5e', '#6366f1', '#65a30d', '#d946ef');
  COVER_COLORS.splice(0, COVER_COLORS.length, '#0ea5e9', '#d946ef', '#16a34a', '#8b5cf6');
}

const $ = s => document.querySelector(s), $$ = s => [...document.querySelectorAll(s)];
const app = $('#app'), sheet = new Sheet($('#sheet'));
const DASHES = [null, [7, 4], [2, 3], [10, 3, 2, 3], [4, 4], [1, 4], [12, 4]];
const fmtM = c => (c * CELL_M).toFixed(2);

const S = { eps: 2.5, budget: 1, bridge: false,
  mode: 'plan', ch: 'warehouse', seed: 7, world: null, inflated: null, tool: 'wall', brush: 2, showInflate: false,
  selected: new Set(JSON.parse(localStorage.getItem('sf.sel') || 'null') || ['astar', 'dijkstra', 'theta', 'rrtstar']),
  results: [], focus: null, anim: null, hover: null,
  mission: null, driving: false, slam: null, slamming: false, bench: null, custom: null,
};

// ── world management ─────────────────────────────────────────────
function loadChallenge(id, seed, keepHash) {
  S.ch = id; S.seed = seed;
  S.world = buildChallenge(id, seed);
  afterMapChange(true);
  const ch = CHALLENGES.find(c => c.id === id);
  $('#tb-name').textContent = ch ? ch.name : 'Custom map'; $('#tb-code').textContent = ch ? ch.code : 'U-00'; $('#tb-seed').textContent = seed;
  $('#challenge').value = id; $('#seed').value = seed;
  if (!keepHash) history.replaceState(null, '', `#${id}/${seed}`);
}
function afterMapChange(full) {
  S.inflated = S.world.grid.inflate(1); S.mapRev = (S.mapRev || 0) + 1;
  S.world.start = nearestFree(S.inflated, S.world.start); S.world.goal = nearestFree(S.inflated, S.world.goal);
  if (S.world.waypoints) S.world.waypoints = S.world.waypoints.filter(q => !S.inflated.get(q[0], q[1]));
  if ($('#wp-info')) waypointsChanged();
  sheet.dirty = true; S.results = []; S.anim = null; S.focus = null; sheet.clearTrace();
  S.custom = null; S.hand = null; renderResults();
  resetMission(); resetSlam(); resetLoc(); resetCover(true);
  if (full) fit();
  if (v3 && S.view === '3d') v3.setWorld(S.world.grid, S.world.goal, S.world.waypoints || []);
  if (S.mode === 'plan' && S.autoRun) runPlanners(false);
}
function fit() { sheet.resize(S.world.grid); sheet.dirty = true; S.anim && (S.anim.k = 0); }
window.addEventListener('resize', () => { fit(); if (S.mode === 'plan' && S.results.length) replay(S.focus, true); });

// ── hand-drawn route: "beat the planner" ─────────────────────────
const HAND = { id: 'hand', name: 'You, by hand', fam: 'human', color: '#7c3aed', blurb: 'Your freehand route, simplified (Ramer–Douglas–Peucker) and checked against the same inflated map the planners use. Can you beat A*?' };
function rdp(pts, eps) {
  if (pts.length < 3) return pts;
  const [ax, ay] = pts[0], [bx, by] = pts[pts.length - 1], L = Math.hypot(bx - ax, by - ay) || 1e-9;
  let di = 0, dm = 0;
  for (let i = 1; i < pts.length - 1; i++) { const d = Math.abs((bx - ax) * (ay - pts[i][1]) - (ax - pts[i][0]) * (by - ay)) / L; if (d > dm) { dm = d; di = i; } }
  return dm > eps ? [...rdp(pts.slice(0, di + 1), eps).slice(0, -1), ...rdp(pts.slice(di), eps)] : [pts[0], pts[pts.length - 1]];
}
function finishRoute(raw) {
  const w = S.world, s = [w.start[0] + .5, w.start[1] + .5], t = [w.goal[0] + .5, w.goal[1] + .5];
  if (raw.length < 3) return toast('Drag to draw a route from the start to the goal');
  if (Math.hypot(raw[0][0] - s[0], raw[0][1] - s[1]) > 6) return toast('Start drawing near the start marker');
  const endGap = Math.hypot(raw.at(-1)[0] - t[0], raw.at(-1)[1] - t[1]);
  if (endGap > 6) return toast('Finish your route near the goal');
  const path = rdp([s, ...raw.slice(1, -1), t], 0.45);
  let bad = null;
  for (let i = 1; i < path.length && !bad; i++) {
    const [x0, y0] = path[i - 1], [x1, y1] = path[i], n = Math.ceil(Math.hypot(x1 - x0, y1 - y0) * 3) + 1;
    for (let k = 0; k <= n; k++) { const x = x0 + (x1 - x0) * k / n, y = y0 + (y1 - y0) * k / n; if (S.inflated.get(Math.floor(x), Math.floor(y))) { bad = [x, y]; break; } }
  }
  const r = { ok: !bad, path, cells: [], edges: [], expanded: 0, ms: 0, bad };
  const res = { p: HAND, r, prof: bad ? null : speedProfile(path), dash: null, len: pathLength(path), cost: w.grid.t.some(v => v) ? pathCost(w.grid, path) : null, turn: pathTurning(path), clear: pathClearance(w.grid, path) };
  if (bad) res.len = Infinity;
  S.hand = res; S.results = [...S.results.filter(x => x.p.id !== 'hand'), res];
  if (!S.results.some(x => x.p.id !== 'hand')) { runPlanners(false); return; }
  renderResults(); replay('hand', true);
  if (bad) toast(`Your route clips a wall at ${fmtM(bad[0])}, ${fmtM(bad[1])} m. Try again!`);
  else {
    const best = Math.min(...S.results.filter(x => x.p.id !== 'hand' && x.r.ok).map(x => x.cost ?? x.len)), mine = res.cost ?? res.len, pct = mine / best * 100;
    toast(pct <= 100.5 ? `🏆 You matched or beat every planner: ${fmtM(res.len)} m` : `Your route: ${fmtM(res.len)} m, ${pct.toFixed(1)}% of the best planner`);
  }
}

// ── planning ─────────────────────────────────────────────────────
function runPlanners(animate = true) {
  const g = S.inflated, w = S.world, s = [w.start[0] + 0.5, w.start[1] + 0.5], t = [w.goal[0] + 0.5, w.goal[1] + 0.5];
  const smooth = $('#smooth').checked;
  S.results = PLANNERS.filter(p => S.selected.has(p.id)).map((p, i) => {
    const r = p.fn(g, s, t, p.id === 'wastar' ? { seed: S.seed, weight: S.eps } : { seed: S.seed, bridge: S.bridge, ...budgetOpts(p.id, S.budget) });
    if (r.ok && smooth) r.path = smoothPath(g, r.path);
    return { p, r, prof: r.ok ? speedProfile(r.path) : null, dash: DASHES[i % DASHES.length], len: r.ok ? pathLength(r.path) : Infinity, cost: r.ok && w.grid.t.some(v => v) ? pathCost(w.grid, r.path) : null, turn: r.ok ? pathTurning(r.path) : 0, clear: r.ok ? pathClearance(w.grid, r.path) : 0 };
  });
  if (S.hand) S.results.push(S.hand);
  renderResults();
  const first = S.results.find(x => x.p.id === S.focus) || S.results[0];
  if (first) replay(first.p.id, !animate);
  status(S.results.length ? `${S.results.filter(x => x.r.ok).length}/${S.results.length} planners found a path` : 'Select a planner');
}
function replay(id, instant) {
  const res = S.results.find(x => x.p.id === id); if (!res) return;
  S.focus = id; sheet.clearTrace();
  S.anim = { res, k: 0, e: 0, done: false };
  if (instant) { finishAnim(); }
  renderResults();
  const ex = $('#explain'); const r = res.r;
  const curve = r.curve ? sparkline(r.curve) : '';
  const sp = res.prof && $('#speedprof').checked ? speedChart(res.prof) : '';
  const ep = res.p.id === 'wastar' ? epsChart() : SAMPLING_BUDGET[res.p.id] ? sweepBox(res.p.id) : '';
  ex.innerHTML = `<b>${res.p.name}</b>${res.p.id === 'wastar' ? ` (ε = ${S.eps})` : ''} — ${res.p.blurb}${ep}${curve}${sp}<br><span style="font-family:var(--mono);font-size:11.5px">${r.ok ? `path ${fmtM(res.len)} m · ${r.path.length} waypoints${r.cusps != null ? ` · ${r.cusps} direction changes` : ''} · turning ${(res.turn * 180 / Math.PI).toFixed(0)}° · clearance ${fmtM(res.clear)} m` : r.bad ? 'route clips the wall margin: see the ✕' : 'no path found within budget'}</span>`;
}
// Weighted A*: sweep ε and plot nodes expanded vs path length (relative to ε = 1, i.e. A*)
const EPS = [1, 1.25, 1.5, 1.75, 2, 2.5, 3, 3.5, 4, 5];
function epsSweep() {
  const w = S.world, key = S.mapRev + '|' + w.start + '|' + w.goal;
  if (S.epsCache && S.epsCache.key === key) return S.epsCache.rows;
  const s = [w.start[0] + .5, w.start[1] + .5], t = [w.goal[0] + .5, w.goal[1] + .5], fn = plannerById('wastar').fn;
  const rows = EPS.map(e => { const r = fn(S.inflated, s, t, { weight: e }); return { e, ok: r.ok, exp: r.expanded, len: r.ok ? pathLength(r.path) : NaN }; });
  S.epsCache = { key, rows }; return rows;
}
function epsChart() {
  const rows = epsSweep(), b = rows[0]; if (!b.ok) return '';
  const W = 300, H = 124, x0 = 30, x1 = W - 30, top = 26, bot = H - 22, X = e => x0 + (x1 - x0) * (e - 1) / 4;
  const maxL = Math.max(1.1, ...rows.map(r => r.len / b.len)), YL = q => bot - (bot - top) * (q - 1) / (maxL - 1), YE = f => bot - (bot - top) * f;
  const bars = rows.map(r => `<rect x="${X(r.e) - 5}" y="${YE(r.exp / b.exp)}" width="10" height="${bot - YE(r.exp / b.exp)}" fill="${r.e === S.eps ? '#1f4e8c' : 'rgba(31,78,140,0.28)'}"/>`).join('');
  const line = rows.filter(r => r.ok).map(r => `${X(r.e).toFixed(1)},${YL(r.len / b.len).toFixed(1)}`).join(' ');
  const cur = rows.find(r => r.e === S.eps) || rows[5];
  return `<div class="epsbox"><svg viewBox="0 0 ${W} ${H}" style="width:100%;height:${H}px;display:block">
    <line x1="${x0}" x2="${x1}" y1="${bot}" y2="${bot}" stroke="#8a8f96"/>
    ${bars}<polyline points="${line}" fill="none" stroke="#0284c7" stroke-width="1.8"/>
    ${rows.filter(r => r.ok).map(r => `<circle cx="${X(r.e)}" cy="${YL(r.len / b.len)}" r="${r.e === S.eps ? 3.6 : 2.2}" fill="#0284c7"/>`).join('')}
    ${[1, 2, 3, 4, 5].map(e => `<text x="${X(e)}" y="${H - 8}" text-anchor="middle" font-family="Martian Mono" font-size="9" fill="#8a8f96">ε${e}</text>`).join('')}
    <text x="4" y="11" font-family="Martian Mono" font-size="9" fill="#4a5563"><tspan fill="#1f4e8c">▮ nodes expanded</tspan> · <tspan fill="#0284c7">● length</tspan> · relative to A*</text>
    <text x="${x0 - 4}" y="${YL(maxL) + 3}" text-anchor="end" font-family="Martian Mono" font-size="8.5" fill="#0284c7">+${((maxL - 1) * 100).toFixed(0)}%</text>
    <text x="${x1 + 4}" y="${top + 3}" font-family="Martian Mono" font-size="8.5" fill="#1f4e8c">${b.exp.toLocaleString()}</text></svg>
    <label class="epsl"><span>ε</span><input type="range" id="eps" min="0" max="${EPS.length - 1}" step="1" value="${EPS.indexOf(S.eps)}"><b>${S.eps}</b></label>
    <div class="epsn">At ε = ${cur.e}: ${cur.exp.toLocaleString()} nodes (${(cur.exp / b.exp * 100).toFixed(0)}% of A*), path ${cur.ok ? '+' + ((cur.len / b.len - 1) * 100).toFixed(1) + '%' : 'not found'} (bound +${((cur.e - 1) * 100).toFixed(0)}%)</div></div>`;
}
document.addEventListener('input', e => { if (e.target.id !== 'eps') return; S.eps = EPS[+e.target.value]; S.focus = 'wastar'; runPlanners(false); });
// sampling planners: budget control + reliability sweep (runs in a worker)
$('#bridge').onchange = e => { S.bridge = e.target.checked; runPlanners(false); };
$('#budget').addEventListener('click', e => { const b = e.target.closest('button[data-k]'); if (!b) return; S.budget = +b.dataset.k; $$('#budget button').forEach(x => x.classList.toggle('on', x === b)); runPlanners(false); });
const SWEEP_K = [0.5, 1, 2, 4, 8], SWEEP_SEEDS = 8;
let sweepWorker = null;
function sweepKey(id) { return id + '|' + S.bridge + '|' + S.mapRev + '|' + S.world.start + '|' + S.world.goal; }
function sweepBox(id) {
  const c = S.sweep && S.sweep.key === sweepKey(id) ? S.sweep : null, used = S.results.find(x => x.p.id === id);
  const head = `<div class="note">${S.bridge ? 'Bridge-test sampling · ' : ''}Budget ${S.budget}× = ${(SAMPLING_BUDGET[id] * S.budget).toLocaleString()} ${id === 'prm' ? 'samples' : 'iterations'}${used && used.r.iters != null ? ` · used ${used.r.iters.toLocaleString()}` : ''}</div>`;
  if (!c) return `<div class="sweep">${head}<button class="btn sm" id="sweep-run" data-id="${id}" style="margin-top:6px">Reliability vs budget: ${SWEEP_SEEDS} seeds × ${SWEEP_K.length} budgets</button></div>`;
  const W = 300, H = 112, x0 = 26, x1 = W - 26, top = 22, bot = H - 22, X = i => x0 + (x1 - x0) * i / (SWEEP_K.length - 1), Y = f => bot - (bot - top) * f;
  const meds = c.rows.filter(r => r.med != null).map(r => r.med), lo = Math.min(...meds), hi = Math.max(...meds), YM = v => hi > lo ? bot - (bot - top) * (0.15 + 0.7 * (hi - v) / (hi - lo)) : (top + bot) / 2;
  const bars = c.rows.map((r, i) => `<rect x="${X(i) - 11}" y="${Y(r.ok / r.n)}" width="22" height="${Math.max(0.5, bot - Y(r.ok / r.n))}" fill="${r.k === S.budget ? '#2f7d4f' : 'rgba(47,125,79,0.3)'}"/><text x="${X(i)}" y="${Y(r.ok / r.n) - 3}" text-anchor="middle" font-family="Martian Mono" font-size="8.5" fill="#2f7d4f">${r.ok}/${r.n}</text>`).join('');
  const pts = c.rows.map((r, i) => r.med != null ? [X(i), YM(r.med)] : null).filter(Boolean);
  const first = c.rows.find(r => r.ok === r.n);
  return `<div class="sweep">${head}<svg viewBox="0 0 ${W} ${H}" style="width:100%;height:${H}px;display:block;margin-top:4px">
    <line x1="${x0 - 14}" x2="${x1 + 14}" y1="${bot}" y2="${bot}" stroke="#8a8f96"/>${bars}
    ${pts.length > 1 ? `<polyline points="${pts.map(p => p.map(v => v.toFixed(1)).join(',')).join(' ')}" fill="none" stroke="#0284c7" stroke-width="1.6" stroke-dasharray="3 2"/>` : ''}
    ${pts.map(p => `<circle cx="${p[0]}" cy="${p[1]}" r="2.4" fill="#0284c7"/>`).join('')}
    ${c.rows.map((r, i) => `<text x="${X(i)}" y="${H - 8}" text-anchor="middle" font-family="Martian Mono" font-size="9" fill="#4a5563">${r.k}×</text>`).join('')}
    <text x="4" y="11" font-family="Martian Mono" font-size="9" fill="#4a5563"><tspan fill="#2f7d4f">▮ success</tspan> · <tspan fill="#0284c7">● median length</tspan> ${meds.length ? `(${fmtM(lo)}–${fmtM(hi)} m)` : ''}</text></svg>
    <div class="note">${c.done ? (first ? `Reliable (${first.n}/${first.n}) from ${first.k}× = ${(SAMPLING_BUDGET[id] * first.k).toLocaleString()} ${id === 'prm' ? 'samples' : 'iterations'}.` : `Never reliable here, even at 8×: a narrow-passage map.`) : 'running…'}</div></div>`;
}
document.addEventListener('click', e => {
  const b = e.target.closest('#sweep-run'); if (!b) return;
  const id = b.dataset.id, key = sweepKey(id), w = S.world;
  if (sweepWorker) sweepWorker.terminate();
  S.sweep = { key, rows: [], done: false };
  sweepWorker = new Worker(new URL('./worker.js', import.meta.url), { type: 'module' });
  sweepWorker.onmessage = ev => {
    if (!S.sweep || S.sweep.key !== key) return;
    S.sweep.rows = ev.data.rows; if (ev.data.type === 'sweep-done') { S.sweep.done = true; sweepWorker.terminate(); sweepWorker = null; }
    if (S.focus === id) replay(id, true);
  };
  sweepWorker.postMessage({ type: 'sweep', id, bridge: S.bridge, ks: SWEEP_K, seeds: SWEEP_SEEDS, grid: S.inflated.toJSON(), start: [w.start[0] + .5, w.start[1] + .5], goal: [w.goal[0] + .5, w.goal[1] + .5] });
  replay(id, true);
});
function speedChart(pr) {
  const W = 300, H = 70, n = pr.v.length, L = pr.L, X = s => 4 + (W - 8) * s / L, Y = v => H - 14 - (H - 26) * v / pr.lim.vmax;
  const pts = []; for (let i = 0; i < n; i += Math.max(1, Math.floor(n / 150))) pts.push(`${X(pr.s[i]).toFixed(1)},${Y(pr.v[i]).toFixed(1)}`); pts.push(`${X(pr.s[n - 1])},${Y(pr.v[n - 1])}`);
  return `<svg viewBox="0 0 ${W} ${H}" style="width:100%;height:${H}px;display:block;margin:8px 0 2px;background:var(--sheet);border:1px solid var(--rule2)">
    <line x1="4" x2="${W - 4}" y1="${Y(pr.lim.vmax)}" y2="${Y(pr.lim.vmax)}" stroke="#8a8f96" stroke-dasharray="2 3"/>
    <polygon points="4,${Y(0)} ${pts.join(' ')} ${X(L)},${Y(0)}" fill="rgba(31,78,140,0.10)"/>
    <polyline points="${pts.join(' ')}" fill="none" stroke="#1f4e8c" stroke-width="1.6"/>
    <text x="4" y="10" font-family="Martian Mono" font-size="9" fill="#4a5563">speed vs distance · ${pr.T.toFixed(1)} s · avg ${pr.vavg.toFixed(2)} of ${pr.lim.vmax} m/s</text>
    <text x="${W - 4}" y="${H - 3}" text-anchor="end" font-family="Martian Mono" font-size="9" fill="#8a8f96">${pr.L.toFixed(1)} m</text></svg>`;
}
function drawSpeedPath(pr) {
  const c = sheet.ctx; c.save(); c.lineCap = 'round'; c.lineWidth = 4.2;
  for (let i = 1; i < pr.pts.length; i++) { c.strokeStyle = speedColor(pr.v[i] / pr.lim.vmax); c.beginPath(); c.moveTo(sheet.X(pr.pts[i - 1][0]), sheet.Y(pr.pts[i - 1][1])); c.lineTo(sheet.X(pr.pts[i][0]), sheet.Y(pr.pts[i][1])); c.stroke(); }
  c.restore();
}
function sparkline(curve) {
  // rolling success rate over training
  const W = 300, H = 58, n = curve.length, pts = []; let acc = 0; const k = 6;
  for (let i = 0; i < n; i++) { acc += curve[i].ok; if (i >= k) acc -= curve[i - k].ok; pts.push([i / (n - 1) * W, H - 4 - (acc / Math.min(i + 1, k)) * (H - 22)]); }
  const st = curve.map((c, i) => [i / (n - 1) * W, H - 4 - Math.min(1, c.steps / Math.max(...curve.map(c => c.steps))) * (H - 22)]);
  return `<svg viewBox="0 0 ${W} ${H}" style="width:100%;height:${H}px;display:block;margin:8px 0 2px;background:var(--sheet);border:1px solid var(--rule2)">
    <polyline points="${st.map(p => p.join(',')).join(' ')}" fill="none" stroke="#8a8f96" stroke-width="1" stroke-dasharray="2 2"/>
    <polyline points="${pts.map(p => p.join(',')).join(' ')}" fill="none" stroke="#b83280" stroke-width="1.8"/>
    <text x="4" y="11" font-family="Martian Mono" font-size="9" fill="#4a5563">success rate ━  steps/episode ┄  → episodes</text></svg>`;
}
function edgeInk(n) { const a = Math.max(0.06, Math.min(0.42, 0.42 * 6000 / Math.max(1, n / 4))); return `rgba(27,36,48,${a.toFixed(3)})`; }
function finishAnim() { const a = S.anim; if (!a) return; const r = a.res.r; sheet.paintCells(r.cells, a.k, r.cells.length, r.cells.length, S.world.grid.w, a.res.p.id === 'dstar' ? 'violet' : 'blue'); sheet.paintEdges(r.edges, a.e, r.edges.length, edgeInk(r.edges.length)); a.k = r.cells.length; a.e = r.edges.length; a.done = true; }
// ── side by side: every planner's search on its own mini map, advanced by one shared node counter ──
let SBS = null;
function openSBS() {
  const rows = S.results.filter(x => x.p.id !== 'hand');
  if (!rows.length) { runPlanners(false); return toast('Ran the planners first; press Side by side again'); }
  const g = S.world.grid, grid = $('#sbs-grid');
  grid.innerHTML = rows.map((x, i) => `<div class="sbs-card" data-i="${i}"><div class="sbs-top"><span class="sw" style="background:${x.p.color}"></span><b>${x.p.name}</b><small class="sbs-st">searching…</small></div><canvas></canvas><div class="sbs-meta"><span class="sbs-n">0</span><span>${x.r.ok ? fmtM(x.len) + ' m' : 'no path'}</span></div></div>`).join('');
  $('#sbs').showModal();
  const cards = [...grid.querySelectorAll('.sbs-card')].map((el, i) => {
    const cv = el.querySelector('canvas'), dpr = devicePixelRatio || 1, W = cv.clientWidth, H = Math.round(W * g.h / g.w);
    cv.width = W * dpr; cv.height = H * dpr; cv.style.height = H + 'px';
    const base = document.createElement('canvas'); base.width = cv.width; base.height = cv.height; const b = base.getContext('2d'), s = W / g.w * dpr;
    b.fillStyle = '#ffffff'; b.fillRect(0, 0, base.width, base.height); b.fillStyle = '#c9d6e6';
    for (let y = 0; y < g.h; y++) for (let x = 0; x < g.w; x++) if (g.c[y * g.w + x] === 1) b.fillRect(x * s, y * s, s + .5, s + .5);
    return { el, cv, ctx: cv.getContext('2d'), base, s, res: rows[i], done: false, at: 0 };
  });
  SBS = { cards, c: 0, rank: 0 };
}
function stepSBS() {
  if (!SBS || !$('#sbs').open) return;
  SBS.c += Math.max(6, SBS.c * 0.035);
  for (const k of SBS.cards) {
    const r = k.res.r, nCells = Math.min(r.cells.length, Math.floor(SBS.c)), nEdges = Math.min(r.edges.length, Math.floor(SBS.c) * 4), g = S.world.grid, c = k.ctx, s = k.s, col = k.res.p.color;
    c.drawImage(k.base, 0, 0);
    c.fillStyle = col; c.globalAlpha = .22;
    for (let j = 0; j < nCells; j++) { const q = r.cells[j]; c.fillRect((q % g.w) * s, ((q / g.w) | 0) * s, s, s); }
    c.globalAlpha = .55; c.strokeStyle = col; c.lineWidth = Math.max(.6, s * .25); c.beginPath();
    for (let j = 0; j < nEdges; j += 4) { c.moveTo(r.edges[j] * s, r.edges[j + 1] * s); c.lineTo(r.edges[j + 2] * s, r.edges[j + 3] * s); }
    c.stroke(); c.globalAlpha = 1;
    const fin = nCells >= r.cells.length && nEdges >= r.edges.length;
    if (fin && r.ok) { c.strokeStyle = col; c.lineWidth = Math.max(2, s * .9); c.lineJoin = 'round'; c.beginPath(); r.path.forEach(([x, y], j) => j ? c.lineTo(x * s, y * s) : c.moveTo(x * s, y * s)); c.stroke(); }
    const dot = ([x, y], f) => { c.fillStyle = f; c.strokeStyle = '#0b1220'; c.lineWidth = 1.2 * (devicePixelRatio || 1); c.beginPath(); c.arc((x + .5) * s, (y + .5) * s, Math.max(3, s * 1.2), 0, 7); c.fill(); c.stroke(); };
    dot(S.world.start, '#ffffff'); dot(S.world.goal, '#0284c7');
    k.el.querySelector('.sbs-n').textContent = `${Math.max(nCells, nEdges / 4 | 0).toLocaleString()} ${r.cells.length ? 'expanded' : 'tree edges'}`;
    if (fin && !k.done) { k.done = true; k.el.classList.add('fin'); k.el.querySelector('.sbs-st').textContent = `#${++SBS.rank} done`; }
  }
}
$('#sbs-open').onclick = openSBS;
$('#sbs-again').onclick = () => { if (SBS) { SBS.c = 0; SBS.rank = 0; SBS.cards.forEach(k => { k.done = false; k.el.classList.remove('fin'); k.el.querySelector('.sbs-st').textContent = 'searching…'; }); } };
// ── the potential field's landscape on the known map: U = distance to goal + Khatib repulsion
// k·(1/d − 1/D0)² inside D0 of a wall. Cells lower than all 8 neighbours (away from the goal) are local minima.
function potentialField() {
  const w = S.world, g = w.grid, W = g.w, H = g.h, key = S.mapRev + '|' + w.goal;
  if (S.pot && S.pot.key === key) return S.pot;
  const d = new Float32Array(W * H).fill(1e9);
  for (let i = 0; i < W * H; i++) if (g.c[i] === 1) d[i] = 0;
  const R2 = Math.SQRT2, pass = (y0, y1, dy, x0, x1, dx, nb) => {
    for (let y = y0; y !== y1; y += dy) for (let x = x0; x !== x1; x += dx) {
      const i = y * W + x; let v = d[i];
      for (const [ox, oy, c] of nb) { const X = x + ox, Y = y + oy; if (X >= 0 && Y >= 0 && X < W && Y < H) v = Math.min(v, d[Y * W + X] + c); }
      d[i] = v;
    }
  };
  pass(0, H, 1, 0, W, 1, [[-1, 0, 1], [0, -1, 1], [-1, -1, R2], [1, -1, R2]]);
  pass(H - 1, -1, -1, W - 1, -1, -1, [[1, 0, 1], [0, 1, 1], [1, 1, R2], [-1, 1, R2]]);
  const D0 = 3.2, k = 9, U = new Float32Array(W * H), [gx, gy] = w.goal;
  let lo = Infinity, hi = -Infinity;
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    const i = y * W + x; if (g.c[i] === 1) { U[i] = NaN; continue; }
    const r = Math.max(0.5, d[i]), rep = r < D0 ? k * (1 / r - 1 / D0) ** 2 : 0;
    U[i] = Math.hypot(x - gx, y - gy) + rep; lo = Math.min(lo, U[i]); hi = Math.max(hi, U[i]);
  }
  const minima = [];
  for (let y = 1; y < H - 1; y++) for (let x = 1; x < W - 1; x++) {
    const i = y * W + x; if (Number.isNaN(U[i]) || Math.hypot(x - gx, y - gy) < 2) continue;
    let low = true;
    for (let oy = -1; oy <= 1 && low; oy++) for (let ox = -1; ox <= 1; ox++) { if (!ox && !oy) continue; const v = U[i + oy * W + ox]; if (!Number.isNaN(v) && v < U[i]) { low = false; break; } }
    if (low) minima.push([x, y]);
  }
  return (S.pot = { key, U, lo, hi, minima });
}
function drawPotential(c) {
  const P = potentialField(), g = S.world.grid, cp = sheet.cp, span = Math.max(1e-6, Math.min(P.hi, P.lo + Math.hypot(g.w, g.h)) - P.lo);
  c.save();
  for (let y = 0; y < g.h; y++) for (let x = 0; x < g.w; x++) {
    const u = P.U[y * g.w + x]; if (Number.isNaN(u)) continue;
    const f = Math.min(1, (u - P.lo) / span), band = Math.floor(u / 2.5) % 2; // contour bands every 2.5 units
    c.fillStyle = `rgba(${Math.round(14 + f * 125)},${Math.round(165 - f * 73)},${Math.round(233 + f * 13)},${0.03 + f * 0.16 + band * 0.07})`;
    c.fillRect(sheet.X(x), sheet.Y(y), cp, cp);
  }
  c.strokeStyle = '#d946ef'; c.fillStyle = 'rgba(217,70,239,0.25)'; c.lineWidth = 2;
  for (const [x, y] of P.minima) { c.beginPath(); c.arc(sheet.X(x + .5), sheet.Y(y + .5), cp * 0.75, 0, 7); c.fill(); c.stroke(); }
  c.restore();
  if (P.minima.length) { const [x, y] = P.minima[0]; sheet.leader(sheet.X(x + .5), sheet.Y(y + .5), `${P.minima.length} local minim${P.minima.length > 1 ? 'a' : 'um'}`); }
}
$('#drive-pot').onchange = () => { if ($('#drive-pot').checked && $('#drive-planner').value !== 'apf') toast('The shading is what the Potential field planner descends: darker = higher. Pink rings are local minima where it can get stuck'); sheet.dirty = true; };
// the harmonic planner's field: log-scale contour bands of ψ (it spans ~70 orders of magnitude in a maze)
// and streamlines climbed from scattered starts; every one of them ends at the goal, which is the point
function drawHarmonic(c, r) {
  const g = S.inflated, W = g.w, psi = r.psi, cp = sheet.cp;
  if (!r.harm) {
    let lo = 0; for (let i = 0; i < psi.length; i++) if (psi[i] > 0) lo = Math.min(lo, Math.log10(psi[i]));
    const rnd = (() => { let a = 7; return () => ((a = (a * 1664525 + 1013904223) >>> 0) / 4294967296); })(), lines = [];
    for (let tries = 0; lines.length < 16 && tries < 400; tries++) {
      let cur = (rnd() * psi.length) | 0; if (!(psi[cur] > 0) || g.c[cur] !== 0) continue;
      const pts = [cur];
      for (let k = 0; k < 4000 && cur !== r.gi; k++) {
        let best = -1, bv = psi[cur];
        for (let oy = -1; oy <= 1; oy++) for (let ox = -1; ox <= 1; ox++) {
          const j = cur + oy * W + ox; if ((!ox && !oy) || (j !== r.gi && g.c[j] !== 0)) continue;
          if (ox && oy && (g.c[cur + ox] !== 0 || g.c[cur + oy * W] !== 0)) continue;
          if (j === r.gi) { best = j; bv = Infinity; } else if (psi[j] > bv) { bv = psi[j]; best = j; }
        }
        if (best < 0) break; cur = best; pts.push(cur);
      }
      if (pts.length > 6) lines.push({ pts, ok: cur === r.gi });
    }
    r.harm = { lo, lines };
  }
  const { lo, lines } = r.harm, bw = Math.max(0.25, -lo / 18);
  c.save();
  for (let i = 0; i < psi.length; i++) {
    if (!(psi[i] > 0)) continue;
    const L = Math.log10(psi[i]), f = 1 - L / lo, band = Math.floor(-L / bw) & 1;
    c.fillStyle = `rgba(20,184,166,${0.04 + f * 0.2 + band * 0.08})`;
    c.fillRect(sheet.X(i % W), sheet.Y((i / W) | 0), cp, cp);
  }
  c.lineWidth = 1.2; c.lineJoin = 'round';
  for (const s of lines) {
    c.strokeStyle = s.ok ? 'rgba(13,148,136,0.55)' : 'rgba(217,70,239,0.8)'; c.beginPath();
    s.pts.forEach((q, j) => { const X = sheet.X(q % W + .5), Y = sheet.Y((q / W | 0) + .5); j ? c.lineTo(X, Y) : c.moveTo(X, Y); });
    c.stroke(); const q = s.pts[0]; c.fillStyle = 'rgba(13,148,136,0.8)'; c.beginPath(); c.arc(sheet.X(q % W + .5), sheet.Y((q / W | 0) + .5), 2.5, 0, 7); c.fill();
  }
  c.restore();
  const ok = lines.filter(s => s.ok).length;
  hud([[`ψ spans 10^${lo.toFixed(0)} … 1`, 'acc'], [`${ok}/${lines.length} streamlines reach the goal`]]);
}
function stepAnim() {
  const a = S.anim; if (!a || a.done) return;
  const r = a.res.r, sp = +$('#anim-speed').value, rate = Math.pow(1.9, sp) * 1.2;
  const nk = Math.min(r.cells.length, a.k + Math.ceil(rate * Math.max(1, r.cells.length / 2500)));
  const ne = Math.min(r.edges.length, a.e + 4 * Math.ceil(rate * Math.max(1, r.edges.length / 4 / 1500) * 0.6));
  sheet.paintCells(r.cells, a.k, nk, r.cells.length, S.world.grid.w, a.res.p.id === 'dstar' ? 'violet' : 'blue');
  sheet.paintEdges(r.edges, a.e, ne, edgeInk(r.edges.length));
  a.k = nk; a.e = ne; if (nk >= r.cells.length && ne >= r.edges.length) a.done = true;
}
function renderResults() {
  const tb = $('#plan-results tbody'); if (!tb) return;
  const ok = S.results.filter(x => x.r.ok);
  const quickest = Math.min(...ok.filter(x => x.prof).map(x => x.prof.T));
  const M = x => x.cost ?? x.len; // with terrain, the best route is the cheapest, not the shortest
  const best = Math.min(...ok.map(M)), algo = ok.filter(x => x.p.id !== 'hand'), fastest = Math.min(...algo.map(x => x.r.ms)), fewest = Math.min(...algo.map(x => x.r.expanded));
  tb.innerHTML = S.results.map(x => `<tr data-id="${x.p.id}" class="${x.p.id === S.focus ? 'focus' : ''}">
    <td><span class="sw" style="background:${x.p.color}"></span></td><td class="nm">${x.p.name}</td>
    <td class="${x.r.ok && M(x) === best ? 'best' : ''}">${x.r.ok ? fmtM(x.len) + ' m' + (x.cost != null ? `<small>cost ${fmtM(x.cost)}</small>` : '') + (x.prof && $('#speedprof').checked ? `<small class="tt${x.prof.T === quickest ? ' q' : ''}">${x.prof.T.toFixed(1)} s drive${x.prof.T === quickest ? ' ⚑' : ''}</small>` : '') : '<span class="fail">fail</span>'}</td>
    ${x.p.id === 'hand' ? `<td colspan="2" class="hand-note">${x.r.ok ? 'drawn by you' : '<span class="fail">hits wall</span>'}</td></tr>` : `<td class="${x.r.ok && x.r.expanded === fewest ? 'best' : ''}">${x.r.expanded.toLocaleString()}</td>
    <td class="${x.r.ok && x.r.ms === fastest ? 'best' : ''}">${x.r.ms < 10 ? x.r.ms.toFixed(1) : x.r.ms.toFixed(0)} ms</td></tr>`}`).join('');
  $('#explain').innerHTML = S.focus ? $('#explain').innerHTML : '';
  // a thin bar under each number, relative to the worst planner in that column
  const rows = [...tb.querySelectorAll('tr')], mx = f => Math.max(1e-9, ...ok.filter(x => x.p.id !== 'hand').map(f));
  const mM = Math.max(1e-9, ...ok.map(M)), mE = mx(x => x.r.expanded), mT = mx(x => x.r.ms);
  const bar = (td, f) => { if (!td) return; td.classList.add('vbar'); td.style.setProperty('--f', Math.max(0.02, Math.min(1, f)).toFixed(3)); };
  S.results.forEach((x, i) => { if (!x.r.ok || !rows[i]) return; const td = rows[i].children; bar(td[2], M(x) / mM); if (x.p.id !== 'hand') { bar(td[3], x.r.expanded / mE); bar(td[4], x.r.ms / mT); } });
}
// one PNG for a report: the sheet with every route, and the results table typeset beside it
function saveFigure() {
  if (!S.results.length) return toast('Run the planners first');
  const src = $('#sheet'), dpr = devicePixelRatio || 1, PW = 470 * dpr, pad = 28 * dpr;
  const out = document.createElement('canvas'); out.width = src.width + PW; out.height = Math.max(src.height, (150 + S.results.length * 34) * dpr);
  const c = out.getContext('2d'); c.fillStyle = '#ffffff'; c.fillRect(0, 0, out.width, out.height); c.drawImage(src, 0, 0);
  const X = src.width + pad; let y = pad + 26 * dpr; const F = (w, s, f) => `${w} ${s * dpr}px ${f}`;
  c.fillStyle = '#0b1220'; c.font = F(700, 24, '"Bricolage Grotesque", sans-serif'); c.fillText($('#tb-name').textContent, X, y);
  y += 22 * dpr; c.fillStyle = '#4a5a70'; c.font = F(500, 11, '"Martian Mono", monospace'); c.fillText(`${$('#tb-code').textContent} · seed ${S.seed} · ${S.world.grid.w}×${S.world.grid.h} cells of 0.25 m`, X, y);
  y += 34 * dpr; const cols = [0, 150, 260, 360].map(v => X + v * dpr);
  c.fillStyle = '#7b8aa0'; c.font = F(600, 9.5, '"Martian Mono", monospace'); ['PLANNER', 'LENGTH', 'EXPANDED', 'TIME'].forEach((h, i) => c.fillText(h, cols[i], y));
  const ok = S.results.filter(x => x.r.ok), best = Math.min(...ok.map(x => x.cost ?? x.len));
  for (const x of S.results) {
    y += 34 * dpr; c.strokeStyle = '#edf2f8'; c.lineWidth = dpr; c.beginPath(); c.moveTo(X, y - 22 * dpr); c.lineTo(out.width - pad, y - 22 * dpr); c.stroke();
    c.fillStyle = x.p.color; c.fillRect(X, y - 6 * dpr, 14 * dpr, 3 * dpr);
    c.fillStyle = '#0b1220'; c.font = F(500, 13.5, '"Hanken Grotesk", sans-serif'); c.fillText(x.p.name, X + 22 * dpr, y);
    c.font = F(500, 11.5, '"Martian Mono", monospace');
    c.fillStyle = x.r.ok && (x.cost ?? x.len) === best ? '#0284c7' : x.r.ok ? '#0b1220' : '#be185d';
    c.fillText(x.r.ok ? fmtM(x.len) + ' m' : 'no path', cols[1], y); c.fillStyle = '#0b1220';
    if (x.p.id !== 'hand') { c.fillText(x.r.expanded.toLocaleString(), cols[2], y); c.fillText((x.r.ms < 10 ? x.r.ms.toFixed(1) : x.r.ms.toFixed(0)) + ' ms', cols[3], y); }
  }
  c.fillStyle = '#7b8aa0'; c.font = F(500, 10, '"Martian Mono", monospace'); c.fillText('SimForge · ps12007.github.io/simforge', X, out.height - pad);
  const a = document.createElement('a'); a.download = `simforge-${($('#tb-name').textContent || 'map').toLowerCase().replace(/\W+/g, '-')}-${S.seed}.png`; a.href = out.toDataURL('image/png'); a.click();
  toast('Figure saved');
}
$('#fig-save').onclick = saveFigure;
$('#speedprof').onchange = () => { renderResults(); if (S.focus) replay(S.focus, true); };
$('#plan-results').addEventListener('click', e => { const tr = e.target.closest('tr[data-id]'); if (tr) replay(tr.dataset.id); });
function renderAlgoPicker() {
  $('#algos').innerHTML = PLANNERS.map(p => `<label class="algo ${S.selected.has(p.id) ? 'on' : ''}" data-id="${p.id}" title="${p.blurb}"><input type="checkbox" ${S.selected.has(p.id) ? 'checked' : ''}><span class="sw" style="background:${p.color}"></span>${p.name}<span class="fam">${p.fam}</span></label>`).join('');
}
$('#algos').addEventListener('click', e => {
  const el = e.target.closest('.algo'); if (!el) return; e.preventDefault();
  const id = el.dataset.id; S.selected.has(id) ? S.selected.delete(id) : S.selected.add(id);
  localStorage.setItem('sf.sel', JSON.stringify([...S.selected])); renderAlgoPicker();
});
$('#run-plan').onclick = () => { S.autoRun = true; runPlanners(true); };

// ── drive ────────────────────────────────────────────────────────
function resetMission() {
  S.driving = false; S.mission = null; S.race = null; S.scrub = null; $('#raceboard').hidden = true; setBtn('#drive-go', 'Start mission', false); updateDriveTele(); drawScope();
}
function startRace() {
  const ps = PLANNERS.filter(p => S.selected.has(p.id)).slice(0, 6);
  if (ps.length < 2) return toast('Select 2+ planners in the Plan tab to race');
  resetMission();
  // staggered starting grid: robots spawn on distinct free cells ≥3 cells apart around the start
  const slots = [], st = S.world.start;
  for (let r = 0; r < 14 && slots.length < ps.length; r += 3) for (let dy = -r; dy <= r && slots.length < ps.length; dy += 3) for (let dx = -r; dx <= r && slots.length < ps.length; dx += 3) {
    if (Math.max(Math.abs(dx), Math.abs(dy)) !== r) continue; const x = st[0] + dx, y = st[1] + dy;
    if (!S.inflated.get(x, y) && !slots.some(q => Math.hypot(q[0] - x, q[1] - y) < 3)) slots.push([x, y]);
  }
  S.race = ps.map((p, i) => ({ p, m: new Mission({ ...S.world, start: slots[i] || st }, { planner: p.id, movers: $('#drive-movers').checked, controller: $('#drive-ctl').value, ...sensorOpts() }) }));
  S.mission = S.race[0].m; S.driving = true; setBtn('#drive-go', 'Pause', true); $('#raceboard').hidden = false;
  toast(`Race: ${ps.map(p => p.name).join(' vs ')}`);
}
$('#drive-race').onclick = startRace;
S.scrub = null;
function syncScrub() {
  const m = S.mission, show = !!(m && !S.race && m.snaps && m.snaps.length > 5 && !S.driving);
  $('#scrub-wrap').hidden = !show; if (!show) { S.scrub = null; return; }
  const sc = $('#scrub'); sc.max = m.snaps.length - 1; if (S.scrub == null) sc.value = sc.max;
  $('#scrub-t').textContent = m.snaps[+sc.value].t.toFixed(1) + ' s';
}
$('#scrub').oninput = () => { S.scrub = +$('#scrub').value; syncScrub(); };
$('#scrub-live').onclick = () => { S.scrub = null; syncScrub(); };
function renderRaceboard() {
  if (!S.race) return;
  const rank = [...S.race].sort((a, b) => {
    const fa = a.m.done && !a.m.failed, fb = b.m.done && !b.m.failed;
    if (fa && fb) return a.m.t - b.m.t; if (fa !== fb) return fa ? -1 : 1;
    return remaining(a.m) - remaining(b.m);
  });
  $('#raceboard').innerHTML = rank.map(r => { const s = r.m.summary(); return `<li><span class="sw" style="background:${r.p.color}"></span><span class="nm">${r.p.name}</span><span class="st">${s.replans} rp · ${s.collisions} bump</span><span class="${s.reached ? 'fin' : ''}">${s.reached ? s.time.toFixed(1) + ' s' : r.m.failed ? 'DNF' : fmtM(remaining(r.m)) + ' m'}</span></li>`; }).join('');
}
function remaining(m) { const p = m.path; if (!p || !p.length) return Infinity; let L = Math.hypot(p[Math.min(m.idx, p.length - 1)][0] - m.pose.x, p[Math.min(m.idx, p.length - 1)][1] - m.pose.y); for (let i = m.idx + 1; i < p.length; i++) L += Math.hypot(p[i][0] - p[i - 1][0], p[i][1] - p[i - 1][1]); return L; }
function startMission() {
  if (S.race) { if (S.race.every(r => r.m.done)) return startRace(); S.driving = !S.driving; setBtn('#drive-go', S.driving ? 'Pause' : 'Resume', S.driving); return; }
  if (!S.mission || S.mission.done) S.mission = new Mission({ ...S.world, grid: S.world.grid }, { planner: $('#drive-planner').value, movers: $('#drive-movers').checked, controller: $('#drive-ctl').value, ...sensorOpts() });
  S.driving = !S.driving; setBtn('#drive-go', S.driving ? 'Pause' : 'Resume', S.driving);
}
$('#drive-go').onclick = startMission;
$('#drive-reset').onclick = resetMission;
$('#drive-planner').onchange = () => { resetMission(); if ($('#drive-planner').value === 'apf') toast('Potential field: the goal pulls, every LiDAR hit pushes, the robot follows the sum. Where they cancel it is stuck in a local minimum, so it escapes with random walks of growing length'); if ($('#drive-planner').value === 'tangent') toast('TangentBug ignores the floor plan too, but uses the LiDAR range: it heads for the obstacle edge that looks shortest to the goal, and only follows walls when that stops helping'); if ($('#drive-planner').value === 'bug1') toast('Bug 1 ignores the floor plan: on hitting an obstacle it circles it completely, remembers the point closest to the goal, returns there and leaves'); if ($('#drive-planner').value === 'bug2') toast('Bug 2 ignores the floor plan: it drives the dashed line, follows walls with LiDAR, and leaves them when back on the line closer to the goal'); }; $('#drive-ctl').onchange = () => { resetMission(); toast($('#drive-ctl').value === 'dwa' ? 'DWA: samples (v, ω) arcs each 0.1 s and picks the safest one that makes progress' : 'Pure pursuit: chases a carrot point on the global path'); }; $('#drive-movers').onchange = resetMission;
const SENSOR_PRESETS = { lab: [0.04, 0, 0, 1], std: [0.12, 0, 0, 1], dusty: [0.4, 0.1, 0.02, 2], broken: [1, 0.3, 0.06, 3] };
function sensorOpts() { return { noise: +$('#sens-noise').value, dropout: +$('#sens-drop').value, phantom: +$('#sens-ghost').value, filter: +$('#sens-filter').value }; }
$('#sens-preset').onchange = e => { const p = SENSOR_PRESETS[e.target.value]; if (!p) return; ['#sens-noise', '#sens-drop', '#sens-ghost', '#sens-filter'].forEach((id, i) => $(id).value = String(p[i])); resetDriveForSensor(); };
['#sens-noise', '#sens-drop', '#sens-ghost', '#sens-filter'].forEach(id => $(id).addEventListener('change', () => { $('#sens-preset').value = 'custom'; resetDriveForSensor(); }));
function resetDriveForSensor() { if (S.mission && !S.driving) { S.mission = null; S.race = null; draw(); updateDriveTele(); } toast('Sensor settings apply to the next mission'); }

function updateDriveTele() {
  const m = S.mission, s = m ? m.summary() : null;
  const cell = (k, v, u = '', cls = '') => `<div class="${cls}"><small>${k}</small><b>${v}<i>${u}</i></b></div>`;
  $('#drive-tele').innerHTML = [
    cell('Time', s ? s.time.toFixed(1) : '—', 's'),
    cell('Distance', s ? fmtM(s.dist) : '—', 'm'),
    cell('Status', !m ? 'idle' : m.done ? (m.failed ? 'timeout' : 'arrived') : !S.driving ? 'paused' : m.stops.length > 1 ? `stop ${m.si + 1}/${m.stops.length}` : 'driving', '', m && m.done ? (m.failed ? 'bad' : 'good') : ''),
    cell('Replans', s ? s.replans : '—'),
    cell('Plan CPU', s ? s.planMs.toFixed(0) : '—', 'ms'),
    cell('Bumps', s ? s.collisions : '—', '', s && s.collisions ? 'bad' : ''),
    cell('Min clear', s && isFinite(s.minClear) ? fmtM(s.minClear) : '—', 'm'),
    cell('Speed', m ? fmtM(m.lastV || 0) : '—', 'm/s'),
    cell('Ghost marks', m ? m.ghosts : '—', '', m && m.ghosts ? 'bad' : ''),
  ].join('');
}
function drawScope() {
  const cv = $('#scope'), c = cv.getContext('2d'), W = cv.width, R = W / 2 - 14;
  c.fillStyle = '#fffdf8'; c.fillRect(0, 0, W, W);
  c.strokeStyle = '#e8eef6'; c.lineWidth = 1; c.font = '500 9px "Martian Mono", monospace'; c.fillStyle = '#8a8f96';
  for (let k = 1; k <= 5; k++) { c.beginPath(); c.arc(W / 2, W / 2, R * k / 5, 0, 7); c.stroke(); c.fillText(`${k * 2}m`, W / 2 + 3, W / 2 - R * k / 5 + 10); }
  c.beginPath(); c.moveTo(W / 2, 14); c.lineTo(W / 2, W - 14); c.moveTo(14, W / 2); c.lineTo(W - 14, W / 2); c.stroke();
  const m = S.mode === 'slam' ? S.slam : S.mission; if (!m) return;
  const L = m.lidar; const k = R / L.range;
  c.fillStyle = 'rgba(2,132,199,0.10)'; c.beginPath();
  for (let i = 0; i < L.beams; i++) { const a = L.angle(i) - Math.PI / 2, d = L.ranges[i] * k; const x = W / 2 + Math.cos(a) * d, y = W / 2 + Math.sin(a) * d; i ? c.lineTo(x, y) : c.moveTo(x, y); }
  c.closePath(); c.fill();
  c.fillStyle = ACC;
  for (let i = 0; i < L.beams; i++) { if (L.ranges[i] >= L.range - 0.01) continue; const a = L.angle(i) - Math.PI / 2, d = L.ranges[i] * k; c.fillRect(W / 2 + Math.cos(a) * d - 1.5, W / 2 + Math.sin(a) * d - 1.5, 3, 3); }
  c.fillStyle = INK; c.beginPath(); c.moveTo(W / 2, W / 2 - 9); c.lineTo(W / 2 - 6, W / 2 + 6); c.lineTo(W / 2 + 6, W / 2 + 6); c.closePath(); c.fill();
}

function drawCamera() {
  const cv = $('#cam'); if (!cv) return; const c = cv.getContext('2d'), W = cv.width, H = cv.height, Hv = H - 28;
  const m = S.race ? S.race[0].m : S.mission, w = S.world;
  const pose = m ? m.pose : { x: w.start[0] + .5, y: w.start[1] + .5, th: Math.atan2(w.goal[1] - w.start[1], w.goal[0] - w.start[0]) };
  const truth = m ? m.truth : w.grid, base = w.grid;
  // sky = paper, floor = drafting grid tone
  c.fillStyle = (globalThis.SF_PAL?.paper || '#ffffff'); c.fillRect(0, 0, W, Hv / 2); const fg = c.createLinearGradient(0, Hv / 2, 0, Hv); fg.addColorStop(0, '#eef4fb'); fg.addColorStop(1, '#dbe5f0'); c.fillStyle = fg; c.fillRect(0, Hv / 2, W, Hv / 2);
  const fov = 70 * Math.PI / 180, cols = 160, cw = W / cols, R = 40;
  for (let i = 0; i < cols; i++) {
    const a = -fov / 2 + fov * (i + 0.5) / cols, d = castRay(truth, pose.x, pose.y, pose.th + a, R), dc = Math.max(0.15, d * Math.cos(a));
    const ex = pose.x + Math.cos(pose.th + a) * (d + 0.05), ey = pose.y + Math.sin(pose.th + a) * (d + 0.05);
    const mover = d < R && !base.get(Math.floor(ex), Math.floor(ey));
    const h = Math.min(Hv * 1.6, Hv * 1.4 / dc), y0 = Hv / 2 - h * 0.62, shade = Math.min(1, dc / 30);
    if (d < R) {
      c.fillStyle = mover ? `rgb(${244 - shade * 60 | 0},${114 - shade * 40 | 0},${182 - shade * 30 | 0})` : `rgb(${227 - shade * 40 | 0},${235 - shade * 35 | 0},${244 - shade * 25 | 0})`;
      c.fillRect(i * cw, y0, cw + 0.6, h);
      // ink edge lines top/bottom for the drafting look
      c.fillStyle = mover ? '#1b2430' : `rgba(27,36,48,${0.85 - shade * 0.6})`; c.fillRect(i * cw, y0, cw + 0.6, 1.2); c.fillRect(i * cw, y0 + h - 1.2, cw + 0.6, 1.2);
      if (!mover && ((Math.floor(ex * 2) + Math.floor(ey * 2)) % 2 === 0)) { c.fillStyle = 'rgba(27,36,48,0.05)'; c.fillRect(i * cw, y0, cw + 0.6, h); }
    }
    // depth strip
    const g = Math.floor(Math.min(1, d / R) * 220 + 20); c.fillStyle = d >= R ? (globalThis.SF_PAL?.paper || '#ffffff') : `rgb(${g},${g},${Math.min(255, g + 10)})`; c.fillRect(i * cw, Hv + 4, cw + 0.6, 24);
  }
  c.strokeStyle = '#1b2430'; c.lineWidth = 1; c.strokeRect(0.5, Hv + 4.5, W - 1, 23);
  // crosshair
  c.strokeStyle = 'rgba(2,132,199,0.8)'; c.beginPath(); c.moveTo(W / 2 - 8, Hv / 2); c.lineTo(W / 2 + 8, Hv / 2); c.moveTo(W / 2, Hv / 2 - 8); c.lineTo(W / 2, Hv / 2 + 8); c.stroke();
}

// ── SLAM ─────────────────────────────────────────────────────────
function resetSlam() { S.slamming = false; S.slam = null; setBtn('#slam-go', 'Start exploring', false); updateSlamTele(); }
function startSlam() {
  if (!S.slam || S.slam.done) S.slam = new Slam(S.world, { match: $('#slam-match').checked, odomNoise: +$('#slam-noise').value, strategy: $('#slam-strat').value });
  S.slamming = !S.slamming; setBtn('#slam-go', S.slamming ? 'Pause' : 'Resume', S.slamming);
}
$('#slam-go').onclick = startSlam; $('#slam-reset').onclick = resetSlam;
$('#slam-strat').onchange = () => { $('#slam-reset').click(); toast($('#slam-strat').value === 'gain' ? 'Information gain: each frontier is scored by how much unknown area a scan from there would reveal, discounted by travel distance' : 'Nearest frontier: always drive to the closest edge of the known map'); };
$('#slam-match').onchange = () => { if (S.slam) S.slam.opts.match = $('#slam-match').checked; };
$('#slam-noise').oninput = () => { $('#slam-noise-v').textContent = (+$('#slam-noise').value).toFixed(2) + '×'; if (S.slam) S.slam.opts.odomNoise = +$('#slam-noise').value; };
function updateSlamTele() {
  const s = S.slam; const cell = (k, v, u = '', cls = '') => `<div class="${cls}"><small>${k}</small><b>${v}<i>${u}</i></b></div>`;
  const ate = s ? s.ate() * CELL_M : 0, drift = s ? s.drift() * CELL_M : 0;
  $('#slam-tele').innerHTML = [
    cell('Time', s ? s.t.toFixed(0) : '—', 's'),
    cell('Explored', s ? (s.coverage() * 100).toFixed(0) : '—', '%'),
    cell('Recoveries', s ? (s.stucks || 0) : '—', '', s && s.stucks ? 'bad' : ''),
    cell('Status', !s ? 'idle' : s.done ? 'mapped' : S.slamming ? 'exploring' : 'paused', '', s && s.done ? 'good' : ''),
    cell('Pose err (ATE)', s ? ate.toFixed(2) : '—', 'm', s ? (ate < 0.3 ? 'good' : 'bad') : ''),
    cell('Odom drift', s ? drift.toFixed(2) : '—', 'm', s && drift > 1 ? 'bad' : ''),
    cell('Map agree', s ? (s.accuracy() * 100).toFixed(1) : '—', '%'),
  ].join('');
}

// ── Bench ────────────────────────────────────────────────────────
const benchSel = { ch: new Set(CHALLENGES.filter(c => !c.terrain && !c.gen).map(c => c.id)), pl: new Set(PLANNERS.map(p => p.id)) };
function renderBenchPickers() {
  $('#bench-ch').innerHTML = CHALLENGES.map(c => `<span class="chip-t ${benchSel.ch.has(c.id) ? 'on' : ''}" data-ch="${c.id}" title="${c.desc}"><small>${c.code}</small>${c.name}</span>`).join('');
  $('#bench-pl').innerHTML = PLANNERS.map(p => `<span class="chip-t ${benchSel.pl.has(p.id) ? 'on' : ''}" data-pl="${p.id}">${p.name}</span>`).join('');
}
$('#bench-ch').onclick = e => { const t = e.target.closest('[data-ch]'); if (!t) return; const s = benchSel.ch; s.has(t.dataset.ch) ? s.delete(t.dataset.ch) : s.add(t.dataset.ch); renderBenchPickers(); };
$('#bench-pl').onclick = e => { const t = e.target.closest('[data-pl]'); if (!t) return; const s = benchSel.pl; s.has(t.dataset.pl) ? s.delete(t.dataset.pl) : s.add(t.dataset.pl); renderBenchPickers(); };
let benchWorker = null;
$('#bench-run').onclick = () => {
  if (benchWorker) { benchWorker.terminate(); benchWorker = null; $('#bench-run').textContent = 'Run benchmark'; $('#bench-prog').hidden = true; return; }
  const seeds = Array.from({ length: +$('#bench-seeds').value }, (_, i) => 11 + i * 17);
  const custom = $('#bench-custom').checked ? savedAlgos() : [];
  benchWorker = new Worker(new URL('./worker.js', import.meta.url), { type: 'module' });
  $('#bench-run').textContent = 'Cancel'; $('#bench-prog').hidden = false;
  const t0 = performance.now();
  benchWorker.onmessage = e => {
    const m = e.data;
    if (m.type === 'progress') { $('#bench-prog div').style.width = (100 * m.done / m.total) + '%'; $('#bench-prog span').textContent = `${m.done}/${m.total} · ${m.last}`; }
    if (m.type === 'bench-done') {
      benchWorker.terminate(); benchWorker = null; $('#bench-run').textContent = 'Run benchmark'; $('#bench-prog').hidden = true;
      S.bench = { rows: m.rows, secs: (performance.now() - t0) / 1000, seeds: seeds.length };
      localStorage.setItem('sf.bench', JSON.stringify(S.bench)); renderReport();
    }
  };
  benchWorker.onerror = err => { toast('Benchmark error: ' + err.message); benchWorker.terminate(); benchWorker = null; $('#bench-run').textContent = 'Run benchmark'; };
  benchWorker.postMessage({ type: 'bench', challenges: [...benchSel.ch], seeds, planners: [...benchSel.pl], custom });
};
function scoreRows(rows, metric = S.benchMetric || 'len') {
  const val = r => metric === 'drive' && r.drive != null ? r.drive : r.len;
  const groups = new Map();
  for (const r of rows) { const k = r.ch + '#' + r.seed; if (!groups.has(k)) groups.set(k, []); groups.get(k).push(r); }
  for (const g of groups.values()) {
    const ok = g.filter(r => r.ok); const bl = Math.min(...ok.map(val)), bm = Math.min(...ok.map(r => r.ms));
    for (const r of g) { r.opt = r.ok ? bl / val(r) : 0; r.score = r.ok ? 70 * r.opt + 20 * Math.min(1, (bm + 1) / (r.ms + 1)) + 10 * Math.min(1, r.clear / 2) : 0; }
  }
  const by = new Map();
  for (const r of rows) { if (!by.has(r.algo)) by.set(r.algo, { algo: r.algo, name: r.name, runs: [] }); by.get(r.algo).runs.push(r); }
  const board = [...by.values()].map(a => {
    const n = a.runs.length, ok = a.runs.filter(r => r.ok);
    return { ...a, score: a.runs.reduce((s, r) => s + r.score, 0) / n, success: ok.length / n, opt: ok.length ? ok.reduce((s, r) => s + r.opt, 0) / ok.length : 0, ms: ok.length ? ok.reduce((s, r) => s + r.ms, 0) / ok.length : 0, drive: ok.length && ok[0].drive != null ? ok.reduce((s, r) => s + r.drive, 0) / ok.length : null, exp: ok.length ? ok.reduce((s, r) => s + r.exp, 0) / ok.length : 0 };
  }).sort((a, b) => b.score - a.score);
  return board;
}
$('#bench-metric').addEventListener('click', e => { const b = e.target.closest('button[data-m]'); if (!b) return; S.benchMetric = b.dataset.m; $$('#bench-metric button').forEach(x => x.classList.toggle('on', x === b)); if (S.bench && !S.bench.rows.some(r => r.drive != null) && b.dataset.m === 'drive') toast('These results predate drive time: run the benchmark again'); renderReport(); });
// read-only view of a leaderboard someone shared by link
function renderShared(o) {
  const el = $('#report'), chName = id => (CHALLENGES.find(c => c.id === id) || { code: '', name: id });
  const pl = id => plannerById(id) || { name: id, color: '#7c3aed', fam: 'custom' };
  el.innerHTML = `
    <div class="shared-banner"><b>Shared leaderboard</b> · run on ${o.d} · ranked by ${o.m === 'drive' ? 'drive time' : 'path length'} · ${o.c.length} maps × ${o.s} seed${o.s > 1 ? 's' : ''} (${o.n} runs)
      <button class="btn sm primary" id="shared-run">Run it yourself</button><button class="btn sm" id="shared-close">Close</button></div>
    <h3>Leaderboard <em>${o.b.length} planners</em></h3>
    <div class="sub">${o.c.map(c => chName(c).code + ' ' + chName(c).name).join(' · ')}</div>
    <table class="board"><thead><tr><th>#</th><th>Planner</th><th>Score</th><th>Success</th><th>${o.m === 'drive' ? 'Time-optimality' : 'Optimality'}</th><th>Avg drive</th><th>Avg CPU</th></tr></thead><tbody>
    ${o.b.map(([id, sc, su, op, ms, dr], i) => { const p = pl(id); return `<tr><td class="rk">${i + 1}</td><td class="nm"><span class="sw" style="display:inline-block;width:14px;height:3px;background:${p.color};vertical-align:middle;margin-right:8px"></span>${escapeHtml(plannerById(id) ? p.name : id)}<span class="tagc ${plannerById(id) ? '' : 'you'}">${plannerById(id) ? p.fam : 'custom'}</span></td>
      <td><div class="barw"><div class="bar"><i style="width:${sc}%;background:${i === 0 ? 'var(--acc)' : 'var(--ink)'}"></i></div><b>${sc.toFixed(1)}</b></div></td>
      <td>${(su * 100).toFixed(0)}%</td><td>${su ? (op * 100).toFixed(1) + '%' : '—'}</td><td>${dr != null && su ? dr.toFixed(1) + ' s' : '—'}</td><td>${su ? ms.toFixed(1) + ' ms' : '—'}</td></tr>`; }).join('')}
    </tbody></table>`;
  $('#shared-close').onclick = () => { S.shared = null; history.replaceState(null, '', '#'); renderReport(); };
  $('#shared-run').onclick = () => {
    benchSel.ch = new Set(o.c.filter(c => CHALLENGES.some(x => x.id === c))); benchSel.pl = new Set(o.b.map(b => b[0]).filter(id => plannerById(id)));
    $('#bench-seeds').value = String(o.s); S.benchMetric = o.m; $$('#bench-metric button').forEach(x => x.classList.toggle('on', x.dataset.m === o.m));
    renderBenchPickers(); S.shared = null; history.replaceState(null, '', '#'); $('#bench-run').click();
  };
}
function renderReport() {
  if (S.shared) return renderShared(S.shared);
  const el = $('#report');
  if (!S.bench) { el.innerHTML = `<div class="empty"><div><div class="big">No runs <em>yet</em></div>Pick challenges and planners on the right, then press <b>Run benchmark</b>.<br>Everything runs locally in a background worker.</div></div>`; return; }
  const rows = S.bench.rows, drv = S.benchMetric === 'drive' && rows.some(r => r.drive != null);
  const lenRank = new Map(scoreRows(rows, 'len').map((b, i) => [b.algo, i]));
  const board = scoreRows(rows), chs = [...new Set(rows.map(r => r.ch))];
  const color = id => (plannerById(id) || { color: ACC }).color;
  const cellScore = (algo, ch) => { const rs = rows.filter(r => r.algo === algo && r.ch === ch); return rs.reduce((s, r) => s + r.score, 0) / rs.length; };
  const heat = v => `background:rgba(${v > 60 ? '47,125,79' : v > 30 ? '183,121,31' : '226,85,44'},${0.12 + (v > 60 ? (v - 60) / 40 : v > 30 ? 0.3 : 0.45) * 0.45})`;
  // insights
  const top = board[0], fastest = [...board].filter(b => b.success > 0).sort((a, b) => a.ms - b.ms)[0];
  const hardest = chs.map(ch => ({ ch, s: board.reduce((s, b) => s + cellScore(b.algo, ch), 0) / board.length })).sort((a, b) => a.s - b.s)[0];
  const flaky = board.filter(b => b.success < 1).sort((a, b) => a.success - b.success)[0];
  const chName = id => (CHALLENGES.find(c => c.id === id) || { name: id }).name;
  el.innerHTML = `
    <h3>Leaderboard <em>${board.length} planners</em></h3>
    <div class="sub">${drv ? 'RANKED BY DRIVE TIME · ▲▼ = places gained/lost vs path length · ' : ''}${chs.length} challenges × ${S.bench.seeds} seeds · ${rows.length} runs · ${S.bench.secs.toFixed(1)} s · inflated 1 cell</div>
    <table class="board"><thead><tr><th>#</th><th>Planner</th><th>Score</th><th>Success</th><th>${drv ? 'Time-optimality' : 'Optimality'}</th><th>Avg drive</th><th>Avg CPU</th><th>Expanded</th></tr></thead><tbody>
    ${board.map((b, i) => `<tr><td class="rk">${i + 1}</td><td class="nm"><span class="sw" style="display:inline-block;width:14px;height:3px;background:${color(b.algo)};vertical-align:middle;margin-right:8px"></span>${b.name}${b.algo.startsWith('custom:') ? '<span class="tagc you">you</span>' : `<span class="tagc">${plannerById(b.algo).fam}</span>`}${drv && lenRank.get(b.algo) !== i ? `<span class="mv ${lenRank.get(b.algo) > i ? 'up' : 'dn'}">${lenRank.get(b.algo) > i ? '▲' : '▼'}${Math.abs(lenRank.get(b.algo) - i)}</span>` : ''}</td>
      <td><div class="barw"><div class="bar"><i style="width:${b.score}%;background:${i === 0 ? 'var(--acc)' : 'var(--ink)'}"></i></div><b>${b.score.toFixed(1)}</b></div></td>
      <td>${(b.success * 100).toFixed(0)}%</td><td>${b.success ? (b.opt * 100).toFixed(1) + '%' : '—'}</td><td>${b.success && b.drive != null ? b.drive.toFixed(1) + ' s' : '—'}</td><td>${b.success ? b.ms.toFixed(1) + ' ms' : '—'}</td><td>${b.success ? Math.round(b.exp).toLocaleString() : '—'}</td></tr>`).join('')}
    </tbody></table>
    <div class="h4">Findings</div>
    <div class="insights">
      <div class="insight"><small>Winner</small><p><b>${top.name}</b> scored ${top.score.toFixed(1)}, finding ${(top.opt * 100).toFixed(1)}% of best length on average.</p></div>
      ${fastest ? `<div class="insight"><small>Fastest</small><p><b>${fastest.name}</b> averaged ${fastest.ms.toFixed(2)} ms per query.</p></div>` : ''}
      <div class="insight"><small>Hardest map</small><p><b>${chName(hardest.ch)}</b>: mean score ${hardest.s.toFixed(0)} across planners.</p></div>
      ${flaky ? `<div class="insight"><small>Least reliable</small><p><b>${flaky.name}</b> failed ${((1 - flaky.success) * 100).toFixed(0)}% of runs. Usually narrow passages starving its samples.</p></div>` : ''}
    </div>
    <div class="h4">Score by challenge</div>
    <table class="matrix"><thead><tr><th></th>${chs.map(c => `<th>${chName(c)}</th>`).join('')}</tr></thead><tbody>
      ${board.map(b => `<tr><td class="nm">${b.name}</td>${chs.map(c => { const v = cellScore(b.algo, c); return `<td style="${heat(v)}">${v.toFixed(0)}</td>`; }).join('')}</tr>`).join('')}
    </tbody></table>
    <div class="row gap" style="margin-top:16px"><button class="btn sm" id="bench-csv">Download raw runs .csv</button><button class="btn sm" id="bench-card">Share card .png</button><button class="btn sm" id="bench-link">Copy share link</button></div>`;
  $('#bench-card').onclick = () => shareCard(board, rows, chs);
  $('#bench-link').onclick = () => {
    const o = { v: 1, d: new Date().toISOString().slice(0, 10), c: chs, s: S.bench.seeds, n: rows.length, m: drv ? 'drive' : 'len', b: board.map(b => [b.algo.startsWith('custom:') ? b.name : b.algo, +b.score.toFixed(1), +b.success.toFixed(3), +b.opt.toFixed(4), +b.ms.toFixed(2), b.drive != null ? +b.drive.toFixed(1) : null]) };
    const url = location.origin + location.pathname + '#board=' + btoa(unescape(encodeURIComponent(JSON.stringify(o)))).replace(/\+/g, '-').replace(/\//g, '_').replace(/=+$/, '');
    (navigator.clipboard ? navigator.clipboard.writeText(url) : Promise.reject()).then(() => toast(`Link copied: ${url.length} characters, results only (no code)`), () => prompt('Copy this link', url));
  };
  $('#bench-csv').onclick = () => download('simforge-bench.csv', 'algo,challenge,seed,ok,length_m,turning_rad,clearance_m,expanded,ms,score\n' + rows.map(r => [r.name, r.ch, r.seed, r.ok ? 1 : 0, r.ok ? (r.len * CELL_M).toFixed(3) : '', r.ok ? r.turn.toFixed(3) : '', r.ok ? (r.clear * CELL_M).toFixed(3) : '', r.exp, r.ms.toFixed(3), r.score.toFixed(2)].join(',')).join('\n'));
}

async function shareCard(board, rows, chs) {
  await document.fonts.ready;
  const W = 1200, H = 630, cv = document.createElement('canvas'); cv.width = W; cv.height = H; const c = cv.getContext('2d');
  c.fillStyle = '#f3f6fa'; c.fillRect(0, 0, W, H);
  c.fillStyle = (globalThis.SF_PAL?.paper || '#ffffff'); c.fillRect(24, 24, W - 48, H - 48);
  c.strokeStyle = 'rgba(31,78,140,0.08)'; c.lineWidth = 1;
  for (let x = 24; x < W - 24; x += 16) { c.beginPath(); c.moveTo(x + .5, 24); c.lineTo(x + .5, H - 24); c.stroke(); }
  for (let y = 24; y < H - 24; y += 16) { c.beginPath(); c.moveTo(24, y + .5); c.lineTo(W - 24, y + .5); c.stroke(); }
  c.strokeStyle = INK; c.lineWidth = 2; c.strokeRect(24, 24, W - 48, H - 48); c.lineWidth = 1; c.strokeRect(32, 32, W - 64, H - 64);
  c.fillStyle = INK; c.font = '400 54px "Bricolage Grotesque", sans-serif'; c.fillText('Path planner leaderboard', 64, 108);
  c.font = 'italic 400 54px "Bricolage Grotesque", sans-serif'; c.fillStyle = ACC; c.fillText('SimForge', 64 + c.measureText('Path planner leaderboard ').width + 0, 108);
  c.font = '600 14px "Martian Mono", monospace'; c.fillStyle = '#4a5563';
  c.fillText(`${chs.length} CHALLENGE MAPS × ${S.bench.seeds} SEED${S.bench.seeds > 1 ? "S" : ""} · ${rows.length} RUNS · SCORE = 70 OPTIMALITY + 20 SPEED + 10 CLEARANCE`, 64, 140);
  const top = board.slice(0, 8), x0 = 64, bx = 330, bw = 560, rowH = 45, y0 = 166;
  top.forEach((b, i) => {
    const y = y0 + i * rowH;
    c.fillStyle = i === 0 ? ACC : '#8a8f96'; c.font = '400 34px "Bricolage Grotesque", sans-serif'; c.fillText(String(i + 1), x0, y + 30);
    c.fillStyle = INK; c.font = '500 22px "Hanken Grotesk", sans-serif'; c.fillText(b.name, x0 + 44, y + 28);
    c.fillStyle = '#e8eef6'; c.fillRect(bx, y + 8, bw, 24);
    c.fillStyle = i === 0 ? ACC : INK; c.fillRect(bx, y + 8, bw * b.score / 100, 24);
    c.font = '700 20px "Martian Mono", monospace'; c.fillStyle = INK; c.fillText(b.score.toFixed(1), bx + bw + 16, y + 28);
    c.font = '500 14px "Martian Mono", monospace'; c.fillStyle = '#4a5563'; c.fillText(`${(b.success * 100).toFixed(0)}% ok · ${b.ms.toFixed(1)} ms`, bx + bw + 92, y + 27);
  });
  // title block
  const tbY = H - 78; c.strokeStyle = INK; c.lineWidth = 1.5; c.strokeRect(64, tbY, W - 128, 40);
  const cells = [['DRAWING', 'Planner benchmark'], ['NO.', 'B-' + String(rows.length).padStart(3, '0')], ['DATE', new Date().toISOString().slice(0, 10)], ['URL', 'ps12007.github.io/simforge']];
  let cx = 64; const cw = [330, 150, 180, W - 128 - 660];
  cells.forEach(([k, v], i) => { c.fillStyle = '#8a8f96'; c.font = '600 10px "Martian Mono", monospace'; c.fillText(k, cx + 10, tbY + 14); c.fillStyle = INK; c.font = i ? '600 15px "Martian Mono", monospace' : 'italic 400 20px "Bricolage Grotesque", sans-serif'; c.fillText(v, cx + 10, tbY + 33); cx += cw[i]; if (i < 3) { c.beginPath(); c.moveTo(cx, tbY); c.lineTo(cx, tbY + 40); c.stroke(); } });
  cv.toBlob(b => download('simforge-leaderboard.png', b), 'image/png');
  toast('Leaderboard card saved');
}

// ── Code ─────────────────────────────────────────────────────────
const code = $('#code'), gutter = $('#gutter');
function savedAlgos() { return JSON.parse(localStorage.getItem('sf.algos') || '[]'); }
function renderSaved() {
  $('#saved').innerHTML = savedAlgos().map((a, i) => `<li><b>${escapeHtml(a.name)}</b><span style="color:var(--ink3);font:500 11px var(--mono)">${a.code.split('\n').length} lines</span><button data-load="${i}">edit</button><button data-del="${i}" class="ld">delete</button></li>`).join('');
}
$('#saved').onclick = e => {
  const a = savedAlgos();
  if (e.target.dataset.load) { const x = a[+e.target.dataset.load]; code.value = x.code; $('#code-name').value = x.name; syncGutter(); }
  if (e.target.dataset.del) { a.splice(+e.target.dataset.del, 1); localStorage.setItem('sf.algos', JSON.stringify(a)); renderSaved(); }
};
function syncGutter() { const n = code.value.split('\n').length; gutter.textContent = Array.from({ length: n }, (_, i) => i + 1).join('\n'); gutter.scrollTop = code.scrollTop; localStorage.setItem('sf.code', code.value); }
code.addEventListener('input', syncGutter); code.addEventListener('scroll', () => gutter.scrollTop = code.scrollTop);
code.addEventListener('keydown', e => {
  if (e.key === 'Tab') { e.preventDefault(); const s = code.selectionStart; code.setRangeText('  ', s, code.selectionEnd, 'end'); syncGutter(); }
  if (e.key === 'Enter' && (e.ctrlKey || e.metaKey)) { e.preventDefault(); runCustomCode(); }
});
$('#code-example').innerHTML = Object.keys(EXAMPLES).map(k => `<option>${k}</option>`).join('');
$('#code-example').onchange = () => { code.value = EXAMPLES[$('#code-example').value]; $('#code-name').value = $('#code-example').value.replace(/ \(.*\)/, ''); syncGutter(); };
$('#code-run').onclick = () => runCustomCode();
$('#code-save').onclick = () => {
  const name = $('#code-name').value.trim() || 'My planner'; const a = savedAlgos().filter(x => x.name !== name);
  a.push({ name, code: code.value }); localStorage.setItem('sf.algos', JSON.stringify(a)); renderSaved(); toast(`“${name}” will join the next benchmark run`);
};
$('#code-file').onchange = async e => { const f = e.target.files[0]; if (!f) return; code.value = await f.text(); $('#code-name').value = f.name.replace(/\.\w+$/, '').slice(0, 24); syncGutter(); };
let codeWorker = null;
function runCustomCode() {
  if (codeWorker) codeWorker.terminate();
  const out = $('#code-out'); out.innerHTML = 'running…';
  codeWorker = new Worker(new URL('./worker.js', import.meta.url), { type: 'module' });
  const timer = setTimeout(() => { codeWorker.terminate(); codeWorker = null; out.innerHTML = '<span class="err">✗ timed out after 8 s (infinite loop?)</span>'; }, 8000);
  codeWorker.onmessage = e => {
    clearTimeout(timer); codeWorker.terminate(); codeWorker = null; const r = e.data;
    S.custom = r; sheet.clearTrace();
    S.anim = { res: { p: { id: 'custom', name: 'yours', color: ACC }, r: { ...r, cells: Int32Array.from(r.cells), edges: r.edges } }, k: 0, e: 0, done: false };
    // compare with A*
    const a = plannerById('astar').fn(S.inflated, [S.world.start[0] + .5, S.world.start[1] + .5], [S.world.goal[0] + .5, S.world.goal[1] + .5]);
    S.customRef = a.ok ? a.path : null;
    out.innerHTML = r.ok
      ? `<span class="ok">✓ valid path</span>  ${fmtM(r.len)} m  ·  ${r.expanded.toLocaleString()} expanded  ·  ${r.ms.toFixed(1)} ms\n  vs A*: ${a.ok ? ((pathLength(a.path) / r.len) * 100).toFixed(1) + '% optimal' : 'A* failed'}  ·  clearance ${fmtM(r.clear)} m`
      : `<span class="err">✗ ${escapeHtml(r.error || 'failed')}</span>  ·  ${r.ms.toFixed(1)} ms`;
  };
  codeWorker.onerror = e => { clearTimeout(timer); out.innerHTML = `<span class="err">✗ ${escapeHtml(e.message)}</span>`; };
  codeWorker.postMessage({ type: 'custom', code: code.value, grid: S.inflated.toJSON(), raw: S.world.grid.toJSON(), start: [S.world.start[0] + .5, S.world.start[1] + .5], goal: [S.world.goal[0] + .5, S.world.goal[1] + .5] });
}

// ── editing ──────────────────────────────────────────────────────
const cv = $('#sheet'); let drag = null;
function cellAt(e) { const r = cv.getBoundingClientRect(); return sheet.toCell(e.clientX - r.left, e.clientY - r.top); }
function paint(cx, cy, v) {
  const g = S.world.grid, r = Math.floor(S.brush / 2);
  for (let y = Math.floor(cy) - r; y < Math.floor(cy) - r + S.brush; y++) for (let x = Math.floor(cx) - r; x < Math.floor(cx) - r + S.brush; x++) {
    if (x <= 0 || y <= 0 || x >= g.w - 1 || y >= g.h - 1) continue;
    if (v && (Math.hypot(x - S.world.start[0], y - S.world.start[1]) < 2 || Math.hypot(x - S.world.goal[0], y - S.world.goal[1]) < 2)) continue;
    g.set(x, y, v);
  }
}
S.terrain = 2;
function paintTerrain(cx, cy, v) {
  const g = S.world.grid, r = Math.floor(S.brush / 2) + 1, n = S.brush + 2;
  for (let y = Math.floor(cy) - r; y < Math.floor(cy) - r + n; y++) for (let x = Math.floor(cx) - r; x < Math.floor(cx) - r + n; x++) if (g.inside(x, y)) g.t[y * g.w + x] = v;
}
function terrainLine(a, b, v) { const n = Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) * 2) + 1; for (let i = 0; i <= n; i++) paintTerrain(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n, v); }
function setTerrainChip() { const n = TERRAIN[S.terrain].name.toLowerCase(), ch = $('#ter-chip'); ch.textContent = n; ch.className = 'ter-chip ' + n; }
function line(a, b, v) { const n = Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) * 2) + 1; for (let i = 0; i <= n; i++) paint(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n, v); }
const undoStack = [];
function snapshot() { undoStack.push({ t: S.world.grid.t.slice(), c: S.world.grid.c.slice(), s: S.world.start.slice(), g: S.world.goal.slice() }); if (undoStack.length > 40) undoStack.shift(); }
function undo() { const u = undoStack.pop(); if (!u) return toast('Nothing to undo'); S.world.grid.c.set(u.c); if (u.t) S.world.grid.t.set(u.t); S.world.start = u.s; S.world.goal = u.g; afterMapChange(false); toast('Undone'); }
cv.addEventListener('contextmenu', e => e.preventDefault());
cv.addEventListener('pointerdown', e => {
  if (S.mode === 'bench') return;
  const p = cellAt(e); if (p[0] < 0 || p[1] < 0 || p[0] >= S.world.grid.w || p[1] >= S.world.grid.h) return;
  if (S.tool === 'waypoint' && e.button === 0) { toggleWaypoint(p); return; }
  if (S.tool === 'route' && e.button === 0) { if (S.mode !== 'plan') return toast('Hand-drawn routes are scored in Plan mode'); cv.setPointerCapture(e.pointerId); drag = { tool: 'route', pts: [p], last: p }; return; }
  cv.setPointerCapture(e.pointerId); snapshot();
  const tool = e.button === 2 ? 'erase' : S.tool;
  drag = { tool, a: p, last: p };
  if (tool === 'wall' || tool === 'erase') { paint(p[0], p[1], tool === 'wall' ? 1 : 0); sheet.dirty = true; }
  if (tool === 'start' || tool === 'goal') moveMarker(tool, p);
  if (tool === 'terrain') { paintTerrain(p[0], p[1], S.terrain); sheet.dirty = true; }
});
cv.addEventListener('pointermove', e => {
  const p = cellAt(e); S.hover = p;
  if (!drag) return;
  if (drag.tool === 'route') { if (Math.hypot(p[0] - drag.last[0], p[1] - drag.last[1]) > 0.3) { drag.pts.push(p); drag.last = p; } return; }
  if (drag.tool === 'wall' || drag.tool === 'erase') { line(drag.last, p, drag.tool === 'wall' ? 1 : 0); sheet.dirty = true; S.inflated = S.world.grid.inflate(1); }
  if (drag.tool === 'start' || drag.tool === 'goal') moveMarker(drag.tool, p);
  if (drag.tool === 'terrain') { terrainLine(drag.last, p, S.terrain); sheet.dirty = true; }
  drag.last = p;
});
cv.addEventListener('pointerleave', () => S.hover = null);
cv.addEventListener('pointerup', e => {
  if (!drag) return; const p = cellAt(e);
  if (drag.tool === 'route') { const pts = drag.pts; drag = null; finishRoute(pts); return; }
  if (drag.tool === 'box') { const g = S.world.grid; const x0 = Math.max(1, Math.floor(Math.min(drag.a[0], p[0]))), x1 = Math.min(g.w - 2, Math.floor(Math.max(drag.a[0], p[0]))), y0 = Math.max(1, Math.floor(Math.min(drag.a[1], p[1]))), y1 = Math.min(g.h - 2, Math.floor(Math.max(drag.a[1], p[1]))); g.rect(x0, y0, x1, y1, 1); }
  drag = null; S.ch = 'custom'; history.replaceState(null, '', '#'); $('#tb-name').textContent = 'Custom map'; $('#tb-code').textContent = 'U-00';
  afterMapChange(false);
});
function moveMarker(which, p) {
  const c = [Math.floor(p[0]), Math.floor(p[1])]; if (S.inflated.get(c[0], c[1])) return;
  S.world[which] = c; S.results = []; S.hand = null; sheet.clearTrace(); S.anim = null; renderResults();
  if (S.autoRun && S.mode === 'plan') runPlanners(false);
}

// ── cost-to-go contours (marching squares over the Dijkstra field) ─
S.contours = false; let contourCache = null;
function contourSegments() {
  const w = S.world, key = w.goal.join(',') + '|' + sheet.cp + '|' + S.inflated.c.length + '|' + S.mapRev;
  if (contourCache && contourCache.key === key) return contourCache;
  const g = S.inflated, W = g.w, H = g.h, f = dijkstraField(g, w.goal[0], w.goal[1]);
  const val = (x, y) => { const v = f[y * W + x]; return v === Infinity ? 1e6 : v; };
  const step = 4; let maxV = 0; for (const v of f) if (v < Infinity && v > maxV) maxV = v;
  const levels = []; for (let L = step; L < maxV; L += step) levels.push(L);
  const segs = levels.map(() => []);
  for (let y = 0; y < H - 1; y++) for (let x = 0; x < W - 1; x++) {
    const a = val(x, y), b = val(x + 1, y), c = val(x + 1, y + 1), d = val(x, y + 1);
    if (a >= 1e6 || b >= 1e6 || c >= 1e6 || d >= 1e6) continue;
    const lo = Math.min(a, b, c, d), hi = Math.max(a, b, c, d);
    for (let li = Math.floor(lo / step); li < levels.length && levels[li] <= hi; li++) {
      const L = levels[li]; if (L < lo) continue;
      const pts = [];
      const edge = (v0, v1, x0, y0, x1, y1) => { if ((v0 < L) !== (v1 < L)) { const t = (L - v0) / (v1 - v0); pts.push([x0 + (x1 - x0) * t + 0.5, y0 + (y1 - y0) * t + 0.5]); } };
      edge(a, b, x, y, x + 1, y); edge(b, c, x + 1, y, x + 1, y + 1); edge(c, d, x + 1, y + 1, x, y + 1); edge(d, a, x, y + 1, x, y);
      if (pts.length >= 2) segs[li].push(pts[0], pts[1]); if (pts.length === 4) segs[li].push(pts[2], pts[3]);
    }
  }
  return (contourCache = { key, levels, segs });
}
function drawContours(c) {
  const { levels, segs } = contourSegments();
  c.save(); c.lineWidth = 1;
  levels.forEach((L, i) => {
    const major = (i + 1) % 4 === 0; c.strokeStyle = major ? 'rgba(15,118,110,0.65)' : 'rgba(15,118,110,0.38)'; c.lineWidth = major ? 1.3 : 0.8;
    c.beginPath(); const s = segs[i]; for (let k = 0; k < s.length; k += 2) { c.moveTo(sheet.X(s[k][0]), sheet.Y(s[k][1])); c.lineTo(sheet.X(s[k + 1][0]), sheet.Y(s[k + 1][1])); } c.stroke();
    if (major && s.length) { const q = s[Math.floor(s.length / 2) & ~1]; const t = `${(L * 0.25).toFixed(0)} m`; c.font = '600 9px "Martian Mono", monospace'; const tw = c.measureText(t).width; c.fillStyle = 'rgba(255,255,255,0.9)'; c.fillRect(sheet.X(q[0]) - tw / 2 - 2, sheet.Y(q[1]) - 6, tw + 4, 12); c.fillStyle = '#0f766e'; c.textAlign = 'center'; c.textBaseline = 'middle'; c.fillText(t, sheet.X(q[0]), sheet.Y(q[1])); }
  });
  c.restore();
}

// ── tools & keys ─────────────────────────────────────────────────
// ── waypoints (multi-stop missions) ──────────────────────────────
function wps() { return S.world.waypoints || (S.world.waypoints = []); }
function toggleWaypoint(p) {
  const c = [Math.floor(p[0]), Math.floor(p[1])], W = wps();
  const hit = W.findIndex(q => Math.hypot(q[0] - c[0], q[1] - c[1]) < 2.5);
  if (hit >= 0) W.splice(hit, 1);
  else if (S.inflated.get(c[0], c[1])) return toast('Stops must be on free floor');
  else if (W.length >= 12) return toast('Up to 12 stops');
  else W.push(c);
  waypointsChanged();
}
function waypointsChanged() {
  const W = wps(), n = W.length;
  $('#wp-info').innerHTML = n ? `${n} stop${n > 1 ? 's' : ''} · ${tourStraight() * 0.25 || 0 ? (tourStraight() * 0.25).toFixed(0) : 0} m as the crow flies` : 'none · press <kbd>P</kbd> and click the sheet';
  $('#wp-opt').disabled = n < 2; $('#wp-clear').disabled = !n;
  if (!S.driving) { S.mission = null; S.race = null; updateDriveTele(); }
  if (v3 && S.view === '3d') v3.setWorld(S.world.grid, S.world.goal, S.world.waypoints || []);
}
function tourStraight() { const P = [S.world.start, ...wps(), S.world.goal]; let L = 0; for (let i = 1; i < P.length; i++) L += Math.hypot(P[i][0] - P[i - 1][0], P[i][1] - P[i - 1][1]); return L; }
$('#wp-add').onclick = () => setTool(S.tool === 'waypoint' ? 'wall' : 'waypoint');
$('#wp-clear').onclick = () => { S.world.waypoints = []; waypointsChanged(); };
$('#wp-opt').onclick = () => {
  const W = wps(), r = optimizeOrder(S.inflated, S.world.start, W, S.world.goal);
  if (!r.reachable) return toast('Some stop is unreachable');
  S.world.waypoints = r.order.map(i => W[i]); waypointsChanged();
  const pct = (1 - r.after / r.before) * 100;
  toast(pct > 0.05 ? `Tour ${fmtM(r.before)} m → ${fmtM(r.after)} m (−${pct.toFixed(0)}%) · ${r.exact ? 'exact search' : 'nearest-neighbour + 2-opt'}` : `Already optimal: ${fmtM(r.after)} m`);
};
function drawWaypoints() {
  const W = S.world.waypoints; if (!W || !W.length || S.mode === 'slam' || S.mode === 'loc' || S.mode === 'bench' || S.mode === 'cover') return;
  const c = sheet.ctx, m = S.mode === 'drive' ? (S.race ? S.race[0].m : S.mission) : null, done = m ? m.si : 0;
  const P = [S.world.start, ...W, S.world.goal].map(q => [sheet.X(q[0] + .5), sheet.Y(q[1] + .5)]);
  c.save(); c.setLineDash([2, 5]); c.strokeStyle = 'rgba(31,78,140,0.45)'; c.lineWidth = 1.2; c.beginPath(); P.forEach((q, i) => i ? c.lineTo(q[0], q[1]) : c.moveTo(q[0], q[1])); c.stroke(); c.setLineDash([]);
  W.forEach((q, i) => {
    const x = sheet.X(q[0] + .5), y = sheet.Y(q[1] + .5), r = Math.max(7, sheet.cp * 1.1), past = i < done;
    c.globalAlpha = past ? 0.35 : 1;
    c.fillStyle = past ? (globalThis.SF_PAL?.paper || '#ffffff') : '#1f4e8c'; c.strokeStyle = '#1f4e8c'; c.lineWidth = 1.5;
    c.beginPath(); c.moveTo(x, y - r); c.lineTo(x + r, y); c.lineTo(x, y + r); c.lineTo(x - r, y); c.closePath(); c.fill(); c.stroke();
    c.fillStyle = past ? '#1f4e8c' : '#fff'; c.font = `700 ${Math.max(9, r * 0.95) | 0}px "Martian Mono"`; c.textAlign = 'center'; c.textBaseline = 'middle'; c.fillText(String(i + 1), x, y + .5);
  });
  c.restore();
}

function setTool(t) {
  $('#wp-add').classList.toggle('on', t === 'waypoint');
  if (t === 'terrain' && S.tool === 'terrain') { S.terrain = (S.terrain + 2) % 3; setTerrainChip(); toast(`Terrain brush: ${TERRAIN[S.terrain].name} (×${TERRAIN[S.terrain].k} cost)`); }
  S.tool = t; $$('#rail [data-tool]').forEach(b => b.classList.toggle('on', b.dataset.tool === t)); }
$$('#rail [data-tool]').forEach(b => b.onclick = () => setTool(b.dataset.tool));
$('[data-toggle=inflate]').onclick = () => { S.showInflate = !S.showInflate; $('[data-toggle=inflate]').classList.toggle('on', S.showInflate); sheet.dirty = true; };
$('[data-toggle=contours]').onclick = () => { S.contours = !S.contours; $('[data-toggle=contours]').classList.toggle('on', S.contours); if (S.contours) toast('Contours = travel distance to the goal, every 1 m. Paths cross them at right angles.'); };
$('#clear').onclick = () => { snapshot(); const g = S.world.grid; g.c.fill(0); g.rect(0, 0, g.w - 1, 0); g.rect(0, g.h - 1, g.w - 1, g.h - 1); g.rect(0, 0, 0, g.h - 1); g.rect(g.w - 1, 0, g.w - 1, g.h - 1); S.world.movers = []; S.ch = 'custom'; afterMapChange(false); toast('Blank sheet. Draw some walls.'); };
function setBrush(n) { S.brush = Math.max(1, Math.min(8, n)); $('#brushv').textContent = S.brush; }
function setMode(m) {
  if (!document.querySelector(`.modes button[data-mode="${m}"]`)) return; // unknown mode: keep the current one
  S.mode = m; app.dataset.mode = m;
  if (m === 'arm') history.replaceState(null, '', '#robot=' + (S.armView || '2d')); else if (location.hash.startsWith('#robot=') && S.ch && S.ch !== 'custom') history.replaceState(null, '', `#${S.ch}/${S.seed}`);
  requestAnimationFrame(() => { const b = document.querySelector('.modes button.on'), bar = b && b.parentElement; if (bar && bar.scrollWidth > bar.clientWidth) bar.scrollTo({ left: b.offsetLeft - (bar.clientWidth - b.offsetWidth) / 2, behavior: 'smooth' }); });
  $$('.modes button').forEach(b => b.classList.toggle('on', b.dataset.mode === m));
  $$('.panel section').forEach(s => s.hidden = s.dataset.for !== m);
  const bench = m === 'bench', armM = m === 'arm'; $('#sheetwrap').hidden = bench || armM; $('#report').hidden = !bench; $('#armwrap').hidden = !armM; if (armM) armTele();
  const can3d = m === 'drive' || m === 'slam'; $('#viewswitch').hidden = !can3d; if (!can3d && S.view === '3d') setView('2d');
  if (bench) renderReport();
  if (S.covRunning && m !== 'cover') { S.covRunning = false; setBtn('#cover-go', 'Resume', false); }
  S.driving = S.driving && m === 'drive'; S.slamming = S.slamming && m === 'slam'; if (S.locRunning && m !== 'loc') { S.locRunning = false; setBtn('#loc-go', 'Resume', false); }
  if (S.mission && m !== 'drive') setBtn('#drive-go', 'Resume', false);
  if (S.slam && m !== 'slam') setBtn('#slam-go', 'Resume', false);
  sheet.clearTrace(); if (S.anim) { S.anim.k = 0; S.anim.e = 0; S.anim.done = false; }
  if (m !== 'plan' && m !== 'code') S.anim = null;
  if (m === 'plan' && S.results.length) replay(S.focus, true);
  requestAnimationFrame(() => { fit(); if (m === 'plan' && S.results.length) replay(S.focus, true); });
  status({ plan: 'Plan · compare planners', drive: 'Drive · mission with live LiDAR', slam: 'SLAM · explore unknown map', bench: 'Bench · standardized leaderboard', code: 'Code · your algorithm', loc: 'Localize · Monte-Carlo particle filter', cover: 'Cover · robot-vacuum coverage planning', arm: 'Robots · 2-link manipulator in configuration space', fleet: 'Fleet · multi-robot path finding' }[m]);
  if (m === 'fleet') { if (!S.fleet || S.fleet.rev !== S.mapRev) newFleet(); else renderFleet(); }
}
$$('.modes button').forEach(b => b.onclick = () => setMode(b.dataset.mode));
document.addEventListener('keydown', e => {
  if (e.target.matches('input, textarea, select')) return;
  const k = e.key.toLowerCase();
  if ('123456789'.includes(k) && k.length === 1) setMode(['plan', 'drive', 'slam', 'bench', 'code', 'loc', 'cover', 'arm', 'fleet'][+k - 1]);
  else if (k === 'k' && S.mode === 'loc') $('#loc-kidnap').click();
  else if (k === 'z' && (e.ctrlKey || e.metaKey)) undo();
  else if (k === 'w') setTool('wall'); else if (k === 'e') setTool('erase'); else if (k === 'b') setTool('box'); else if (k === 's') setTool('start'); else if (k === 'g') setTool('goal');
  else if (k === '[') setBrush(S.brush - 1); else if (k === ']') setBrush(S.brush + 1);
  else if (k === 'i') $('[data-toggle=inflate]').click(); else if (k === 't') $('[data-toggle=contours]').click(); else if (k === 'c') $('#clear').click();
  else if (k === 'r') $('#reroll').click(); else if (k === 'l') $('#library').click(); else if (k === 'm') setTool('terrain'); else if (k === 'h') setTool('route'); else if (k === 'n') $('#theme').click(); else if (k === 'p') $('#wp-add').click(); else if (k === '?') $('#guide').showModal();
  else if (k === ' ') { e.preventDefault(); ({ plan: () => $('#run-plan').click(), drive: startMission, slam: startSlam, bench: () => $('#bench-run').click(), code: runCustomCode, loc: startLoc, cover: startCover, arm: () => armLab.plan(), fleet: toggleFleet })[S.mode](); }
});
$('#challenge').innerHTML = CHALLENGES.map(c => `<option value="${c.id}">${c.code} · ${c.name}</option>`).join('') + '<option value="custom" disabled>U-00 · Custom map</option>';
$('#challenge').onchange = () => loadChallenge($('#challenge').value, +$('#seed').value || 7);
$('#seed').onchange = () => loadChallenge(S.ch === 'custom' ? 'field' : S.ch, +$('#seed').value || 1);
$('#reroll').onclick = () => loadChallenge(S.ch === 'custom' ? 'field' : S.ch, 1 + Math.floor(Math.random() * 9999));
$('#help').onclick = () => $('#guide').showModal();
$('#drive-planner').innerHTML = PLANNERS.map(p => `<option value="${p.id}" ${p.id === 'dstar' ? 'selected' : ''}>${p.name}</option>`).join('') + '<option value="bug1">Bug 1: no map, LiDAR only</option><option value="bug2">Bug 2: no map, LiDAR only</option><option value="tangent">TangentBug: no map, uses LiDAR range</option><option value="apf">Potential field: no map, reactive</option>';

// ── import / export ──────────────────────────────────────────────
function download(name, text, type = 'text/plain') { const a = document.createElement('a'); a.href = URL.createObjectURL(text instanceof Blob ? text : new Blob([text], { type })); a.download = name; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 2000); }
function pgm(w, h, px) { const head = `P5\n# SimForge\n${w} ${h}\n255\n`; const b = new Uint8Array(head.length + w * h); for (let i = 0; i < head.length; i++) b[i] = head.charCodeAt(i); b.set(px, head.length); return new Blob([b], { type: 'image/x-portable-graymap' }); }
function rosYaml(name) { return `image: ${name}.pgm\nresolution: ${CELL_M}\norigin: [0.0, 0.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n`; }
$('#export-map').onclick = () => {
  const g = S.world.grid, px = new Uint8Array(g.w * g.h);
  for (let y = 0; y < g.h; y++) for (let x = 0; x < g.w; x++) px[(g.h - 1 - y) * g.w + x] = g.c[y * g.w + x] ? 0 : 254; // ROS: row 0 = top, y up
  const name = `simforge_${S.ch}_${S.seed}`; download(name + '.pgm', pgm(g.w, g.h, px)); setTimeout(() => download(name + '.yaml', rosYaml(name)), 300);
  toast('Exported ROS map_server PGM + YAML');
};
$('#slam-export').onclick = () => {
  const s = S.slam; if (!s) return toast('Run SLAM first');
  const px = new Uint8Array(s.w * s.h);
  for (let y = 0; y < s.h; y++) for (let x = 0; x < s.w; x++) { const l = s.lo[y * s.w + x]; px[(s.h - 1 - y) * s.w + x] = l > 0.5 ? 0 : l < -0.5 ? 254 : 205; }
  download('slam_map.pgm', pgm(s.w, s.h, px)); setTimeout(() => download('slam_map.yaml', rosYaml('slam_map')), 300);
};
$('#import').onclick = () => $('#file').click();
$('#file').onchange = async e => {
  const f = e.target.files[0]; if (!f) return; e.target.value = '';
  const bmp = await createImageBitmap(f).catch(() => null);
  if (!bmp) return toast('Could not read that image (PNG/JPG/PGM-as-PNG)');
  const g = S.world.grid, c = new OffscreenCanvas(g.w, g.h), x = c.getContext('2d');
  x.drawImage(bmp, 0, 0, g.w, g.h); const d = x.getImageData(0, 0, g.w, g.h).data;
  for (let i = 0; i < g.w * g.h; i++) g.c[i] = (d[i * 4] + d[i * 4 + 1] + d[i * 4 + 2]) / 3 < 110 && d[i * 4 + 3] > 100 ? 1 : 0;
  g.rect(0, 0, g.w - 1, 0); g.rect(0, g.h - 1, g.w - 1, g.h - 1); g.rect(0, 0, 0, g.h - 1); g.rect(g.w - 1, 0, g.w - 1, g.h - 1);
  S.world.movers = []; S.ch = 'custom'; afterMapChange(false); toast(`Imported ${f.name}: dark pixels → walls`);
};
$('#share').onclick = async () => {
  const w = S.world, url = location.origin + location.pathname + (S.mode === 'arm' ? '#robot=' + S.armView : S.ch !== 'custom' ? `#${S.ch}/${S.seed}` : '#map=' + btoa(JSON.stringify({ g: w.grid.toJSON().rle, s: w.start, t: w.goal })));
  try { await navigator.clipboard.writeText(url); toast('Link copied'); } catch { prompt('Copy this link', url); }
};
$$('[data-export]').forEach(b => b.onclick = () => {
  const m = S.mission; if (!m || !m.log.length) return toast('Record a mission first (tick “Record dataset”)');
  const meta = { generator: 'SimForge', units: { distance: 'm', angle: 'rad', time: 's' }, cell_m: CELL_M, lidar: { beams: m.lidar.beams, range_m: m.lidar.range * CELL_M, angle_min: m.lidar.angle(0), angle_increment: m.lidar.fov / m.lidar.beams }, planner: m.opts.planner, challenge: S.ch, seed: S.seed };
  const sc = v => +(v * CELL_M).toFixed(4);
  if (b.dataset.export === 'json') download('simforge_episode.json', JSON.stringify({ meta, goal: S.world.goal.map(v => (v + .5) * CELL_M), map: S.world.grid.toJSON(), frames: m.log.map(f => ({ t: f.t, pose: [sc(f.x), sc(f.y), f.th], cmd: [sc(f.v), f.w], ranges: f.ranges.map(sc) })) }));
  if (b.dataset.export === 'poses') download('simforge_poses.csv', 't,x_m,y_m,theta_rad,v_mps,w_radps\n' + m.log.map(f => [f.t, sc(f.x), sc(f.y), f.th, sc(f.v), f.w].join(',')).join('\n'));
  if (b.dataset.export === 'scans') download('simforge_scans.csv', 't,' + Array.from({ length: m.lidar.beams }, (_, i) => 'r' + i).join(',') + '\n' + m.log.map(f => [f.t, ...f.ranges.map(sc)].join(',')).join('\n'));
});

// ── Localize (MCL) ───────────────────────────────────────────────
S.loc = null; S.locRunning = false;
function resetLoc() { S.locRunning = false; S.loc = null; if ($('#loc-go')) { setBtn('#loc-go', 'Start', false); updateLocTele(); drawLocChart(); } }
function startLoc() {
  if (!S.loc) S.loc = new Localizer(S.world, { n: +$('#loc-n').value, inject: $('#loc-inject').checked, kld: $('#loc-kld').checked, seed: S.seed });
  S.locRunning = !S.locRunning; setBtn('#loc-go', S.locRunning ? 'Pause' : 'Resume', S.locRunning);
}
$('#loc-go').onclick = startLoc; $('#loc-reset').onclick = resetLoc;
$('#loc-kidnap').onclick = () => { if (!S.loc) startLoc(); (S.loc.kidnaps = S.loc.kidnaps || []).push(S.loc.t); S.loc.kidnap(); toast('Robot kidnapped. Watch the cloud lose it, then re-find it'); };
$('#loc-n').oninput = () => { $('#loc-n-v').textContent = $('#loc-n').value; };
$('#loc-n').onchange = () => { const run = S.locRunning; resetLoc(); if (run) startLoc(); };
$('#loc-inject').onchange = () => { if (S.loc) S.loc.opts.inject = $('#loc-inject').checked; };
$('#loc-kld').onchange = () => { const on = $('#loc-kld').checked; if (S.loc) S.loc.opts.kld = on; $('#loc-n').disabled = on; $('#loc-n-v').textContent = on ? 'auto (KLD)' : $('#loc-n').value; if (on) toast('KLD-sampling: after each update the filter draws particles until the count bounds its error for the number of occupied pose bins. Watch it shrink as the robot localizes and jump after a kidnapping'); };
function updateLocTele() {
  const L = S.loc, cell = (k, v, u = '', cls = '') => `<div class="${cls}"><small>${k}</small><b>${v}<i>${u}</i></b></div>`;
  $('#loc-tele').innerHTML = [
    cell('Status', !L ? 'idle' : L.converged ? (L.err < 2 ? 'localized' : 'wrong!') : 'searching', '', L ? (L.converged ? (L.err < 2 ? 'good' : 'bad') : '') : ''),
    cell('Pos error', L ? (L.err * CELL_M).toFixed(2) : '—', 'm', L ? (L.err < 2 ? 'good' : 'bad') : ''),
    cell('Heading err', L ? (L.errTh * 180 / Math.PI).toFixed(0) : '—', '°'),
    cell('Spread', L ? (L.spread * CELL_M).toFixed(2) : '—', 'm'),
    cell('Eff. sample', L && L.ess ? Math.round(L.ess) : '—', L ? ` / ${L.N}` : ''),
    cell('Injected', L ? L.injected : '—'),
    ...(L && L.opts.kld ? [cell('Particles', L.N.toLocaleString(), '', 'good'), cell('Pose bins', L.kBins != null ? L.kBins.toLocaleString() : '—')] : []),
  ].join('');
}
function drawLocChart() {
  const cv = $('#loc-chart'); if (!cv) return; const c = cv.getContext('2d'), W = cv.width, H = cv.height;
  c.fillStyle = '#ffffff'; c.fillRect(0, 0, W, H);
  c.strokeStyle = '#e8eef6'; c.lineWidth = 1; c.font = '500 16px "Martian Mono", monospace'; c.fillStyle = '#8a8f96';
  const ymax = 6; // metres (log-ish clamp)
  for (const m of [0.5, 1, 2, 4]) { const y = H - 8 - Math.log1p(m) / Math.log1p(ymax) * (H - 20); c.beginPath(); c.moveTo(40, y); c.lineTo(W, y); c.stroke(); c.fillText(m + 'm', 2, y + 5); }
  const L = S.loc; if (!L || L.history.length < 2) return;
  const h = L.history, t0 = h[0][0], t1 = Math.max(t0 + 10, h.at(-1)[0]);
  const X = t => 40 + (t - t0) / (t1 - t0) * (W - 44), Y = v => H - 8 - Math.min(1, Math.log1p(v * CELL_M) / Math.log1p(ymax)) * (H - 20);
  c.setLineDash([4, 4]); c.strokeStyle = '#1f4e8c'; c.lineWidth = 2; c.beginPath(); h.forEach((p, i) => i ? c.lineTo(X(p[0]), Y(p[2])) : c.moveTo(X(p[0]), Y(p[2]))); c.stroke(); c.setLineDash([]);
  c.strokeStyle = ACC; c.lineWidth = 3; c.beginPath(); h.forEach((p, i) => i ? c.lineTo(X(p[0]), Y(p[1])) : c.moveTo(X(p[0]), Y(p[1]))); c.stroke();
  if (L.opts.kld) { // particle count on its own log axis (1 000 … 12 000), right-hand labels
    const YN = n => H - 8 - Math.max(0, Math.log(n / 1000)) / Math.log(12) * (H - 20) * .9;
    c.strokeStyle = '#d946ef'; c.lineWidth = 2; c.beginPath(); h.forEach((p, i) => i ? c.lineTo(X(p[0]), YN(p[3])) : c.moveTo(X(p[0]), YN(p[3]))); c.stroke();
    c.fillStyle = '#d946ef'; c.textAlign = 'right'; c.fillText(h.at(-1)[3].toLocaleString() + ' particles', W - 6, Math.max(18, YN(h.at(-1)[3]) - 6)); c.textAlign = 'left';
  }
  for (const k of L.kidnaps || []) { if (k < t0) continue; c.strokeStyle = INK; c.lineWidth = 1.5; c.beginPath(); c.moveTo(X(k), 4); c.lineTo(X(k), H - 4); c.stroke(); c.fillStyle = INK; c.fillText('kidnap', X(k) + 4, 18); }
}

// ── 3D view ──────────────────────────────────────────────────────
S.view = '2d'; let v3 = null, v3loading = null;
async function setView(v) {
  S.view = v; $$('#viewswitch [data-v]').forEach(b => b.classList.toggle('on', b.dataset.v === v));
  $('#follow-wrap').hidden = v !== '3d';
  if (v === '3d') {
    $('#view3d').hidden = false;
    if (!v3) {
      v3loading = v3loading || import('./view3d.js').then(m => { v3 = new m.View3D($('#view3d')); $('#view3d').insertAdjacentHTML('beforeend', '<div class="view3d-cap">16-layer spinning LiDAR · ±15° · drag to orbit, scroll to zoom</div>'); return v3; })
        .catch(err => { toast('3D view needs the three.js CDN: ' + err.message); setView('2d'); });
      await v3loading;
    }
    if (v3) { v3.resize(); v3.placed = false; v3.setWorld(S.world.grid, S.world.goal, S.world.waypoints || []); }
  } else $('#view3d').hidden = true;
}
$$('#viewswitch [data-v]').forEach(b => b.onclick = () => setView(b.dataset.v));
$('#follow').onchange = () => { if (v3) v3.follow = $('#follow').checked; };
$('#chase').onchange = () => { if (v3) { v3.chase = $('#chase').checked; if (!v3.chase) v3.placed = false; } };
function draw3d() {
  if (!v3 || S.view !== '3d') return;
  v3.rays = S.mode !== 'drive' || $('#drive-rays').checked;
  if (S.mode === 'drive') {
    const m = S.mission, w = S.world;
    if (m) v3.update({ pose: m.pose, truth: m.truth, range: m.lidar.range, trail: m.trail, path: m.path, movers: $('#drive-movers').checked ? m.movers : [] });
    else { const t = w.grid.clone(); if ($('#drive-movers').checked) composeTruth(w.grid, w.movers, t); v3.update({ pose: { x: w.start[0] + .5, y: w.start[1] + .5, th: Math.atan2(w.goal[1] - w.start[1], w.goal[0] - w.start[0]) }, truth: t, range: 40, movers: $('#drive-movers').checked ? w.movers : [] }); }
  } else if (S.mode === 'slam') {
    const s = S.slam, w = S.world;
    v3.update(s ? { pose: s.pose, truth: s.truth, range: s.lidar.range, trail: s.estTrail } : { pose: { x: w.start[0] + .5, y: w.start[1] + .5, th: 0 }, truth: w.grid, range: 32 });
  }
  v3.render();
}

// ── scenario library ─────────────────────────────────────────────
const libLoad = () => JSON.parse(localStorage.getItem('sf.lib') || '[]');
function thumb(grid, start, goal) {
  const k = 2, cv = document.createElement('canvas'); cv.width = grid.w * k; cv.height = grid.h * k; const c = cv.getContext('2d');
  c.fillStyle = (globalThis.SF_PAL?.paper || '#ffffff'); c.fillRect(0, 0, cv.width, cv.height);
  c.fillStyle = '#1b2430'; for (let i = 0; i < grid.c.length; i++) if (grid.c[i] === 1) c.fillRect((i % grid.w) * k, ((i / grid.w) | 0) * k, k, k);
  c.fillStyle = '#1f4e8c'; c.fillRect(start[0] * k - 2, start[1] * k - 2, 6, 6); c.fillStyle = (globalThis.SF_PAL?.acc || '#0284c7'); c.beginPath(); c.arc(goal[0] * k + 1, goal[1] * k + 1, 4, 0, 7); c.fill();
  return cv;
}
function renderLibrary() {
  const grid = $('#lib-grid'); grid.innerHTML = '';
  const items = [...libLoad().map((x, i) => ({ ...x, idx: i })), ...CHALLENGES.map(c => ({ name: c.name, builtin: c.id, code: c.code }))];
  for (const it of items) {
    let w; if (it.builtin) w = buildChallenge(it.builtin, 7); else w = { grid: Grid.fromJSON(it.grid), start: it.start, goal: it.goal };
    const card = document.createElement('div'); card.className = 'lib-card' + (it.builtin ? ' builtin' : '');
    card.appendChild(thumb(w.grid, w.start, w.goal));
    card.insertAdjacentHTML('beforeend', `<div class="meta"><b>${escapeHtml(it.name)}</b><small>${it.builtin ? it.code + ' · built-in' : new Date(it.at).toLocaleDateString() + ' · yours'}</small>${it.builtin ? '' : `<button data-del="${it.idx}">delete</button>`}</div>`);
    card.onclick = e => {
      if (e.target.dataset.del) { const l = libLoad(); l.splice(+e.target.dataset.del, 1); localStorage.setItem('sf.lib', JSON.stringify(l)); renderLibrary(); return; }
      if (it.builtin) loadChallenge(it.builtin, 7);
      else { S.world = { grid: Grid.fromJSON(it.grid), start: it.start.slice(), goal: it.goal.slice(), movers: (it.movers || []).map(m => ({ ...m })), waypoints: (it.waypoints || []).map(q => q.slice()) }; S.ch = 'custom'; $('#tb-name').textContent = it.name; $('#tb-code').textContent = 'U-' + String(it.idx + 1).padStart(2, '0'); afterMapChange(true); }
      $('#libdlg').close(); toast(`Loaded “${it.name}”`);
    };
    grid.appendChild(card);
  }
}
$('#theme').onclick = () => {
  const next = document.documentElement.dataset.theme === 'ice' ? 'rainbow' : 'ice';
  localStorage.setItem('sf.theme', next); location.reload(); // canvases pick their palette at load
};
$('#library').onclick = () => { renderLibrary(); $('#lib-name').value = S.ch === 'custom' ? '' : `${$('#tb-name').textContent} #${S.seed}`; $('#libdlg').showModal(); };
$('#lib-save').onclick = () => {
  const name = $('#lib-name').value.trim() || `Map ${libLoad().length + 1}`, w = S.world;
  const l = libLoad(); l.unshift({ name, at: Date.now(), grid: w.grid.toJSON(), start: w.start, goal: w.goal, movers: w.movers.map(m => ({ ...m })), waypoints: (w.waypoints || []).map(q => q.slice()) });
  localStorage.setItem('sf.lib', JSON.stringify(l.slice(0, 40))); renderLibrary(); toast(`Saved “${name}”`);
};

// ── Fleet (multi-agent path finding) ─────────────────────────────
let cbsWorker = null;
const fmtCpu = ms => ms < 1000 ? ms.toFixed(0) + ' ms' : (ms / 1000).toFixed(1) + ' s';
function newFleet(reroll) {
  stopLife(true);
  if (reroll) S.fleetSeed = (S.fleetSeed || S.seed) + 1;
  const tasks = makeTasks(S.inflated, +$('#fleet-n').value, S.fleetSeed || S.seed, $('#fleet-kind').value);
  const ind = solveIndependent(S.inflated, tasks), pri = solvePrioritized(S.inflated, tasks, S.seed);
  const key = Math.random();
  S.fleet = { tasks, ind, pri, cbs: null, exn: null, exa: null, key, show: pri.ok ? 'pri' : 'ind', t: 0, playing: false, rev: S.mapRev };
  setBtn('#fleet-go', 'Play', false); renderFleet();
  // CBS can take seconds: run it in a worker and fill the row in when it lands
  if (cbsWorker) cbsWorker.terminate();
  cbsWorker = new Worker(new URL('./worker.js', import.meta.url), { type: 'module' });
  cbsWorker.onmessage = e => { if (!S.fleet || S.fleet.key !== e.data.key) return; S.fleet.cbs = e.data.r; cbsWorker.terminate(); cbsWorker = null; renderFleet(); };
  cbsWorker.postMessage({ type: 'cbs', key, tasks, grid: S.inflated.toJSON() });
}
function toggleFleet() {
  if (S.life) return toggleLife();
  const F = S.fleet; if (!F) return newFleet();
  const r = F[F.show], T = r && r.ok ? Math.max(...r.paths.map(p => p.length - 1)) : 0;
  if (F.t >= T) F.t = 0;
  F.playing = !F.playing; setBtn('#fleet-go', F.playing ? 'Pause' : 'Resume', F.playing);
}
function renderFleet() {
  const F = S.fleet; if (!F) return;
  const row = (k, name, r) => `<tr data-k="${k}" class="${F.show === k ? 'on' : ''}"><td><span class="sw" style="display:inline-block;width:12px;height:3px;background:${({ pri: 'var(--ok)', cbs: '#1f4e8c', exn: '#8b5cf6', exa: '#7c3aed' })[k] || 'var(--acc)'}"></span></td><td><b>${name}</b></td>
    <td class="${r.ok ? (r.conflicts ? 'bad' : 'good') : 'bad'}">${r.ok ? (r.conflicts ? r.conflicts + (r.conflicts === 1 ? ' step' : ' steps') : 'none') : 'failed'}</td><td>${r.ok ? r.makespan : '—'}</td><td>${r.ok ? r.soc : '—'}</td><td>${k.startsWith('ex') ? `${r.waits} w` : fmtCpu(r.ms)}</td></tr>`;
  const cbsRow = !F.cbs ? `<tr><td><span class="sw" style="display:inline-block;width:12px;height:3px;background:var(--cobalt, #1f4e8c)"></span></td><td><b>CBS</b></td><td colspan="4" style="color:var(--ink2)">searching…</td></tr>`
    : F.cbs.ok ? row('cbs', 'CBS', F.cbs) : `<tr><td></td><td><b>CBS</b></td><td colspan="3" class="bad">${F.cbs.budget ? `gave up · optimum ≥ ${F.cbs.lb}` : 'no solution'}</td><td>${fmtCpu(F.cbs.ms)}</td></tr>`;
  const exRows = F.exn ? `<tr class="sub"><td colspan="6" style="font:600 10px var(--mono);letter-spacing:.08em;color:var(--ink3);padding-top:10px">EXECUTING ${({ ind: 'INDEPENDENT', pri: 'PRIORITIZED', cbs: 'CBS' })[F.exBase]} WITH ${Math.round(F.exP * 100)}% DELAYS</td></tr>` + row('exn', '↳ Naive', F.exn) + row('exa', '↳ Dep. graph', F.exa) : '';
  $('#fleet-results tbody').innerHTML = row('ind', 'Independent', F.ind) + row('pri', 'Prioritized', F.pri) + cbsRow + exRows;
  const d = F.pri.ok && F.ind.ok ? F.pri.soc - F.ind.soc : null;
  $('#fleet-explain').innerHTML = `${F.tasks.length} robots. One step = one cell (0.25 m). ` + (F.pri.ok
    ? `Independent A* gives the shortest routes but ${F.ind.conflicts ? `<b>${F.ind.conflicts}</b> robot-step${F.ind.conflicts === 1 ? '' : 's'} in collision` : 'happens not to collide this time'}. Prioritized planning is collision-free for ${d > 0 ? `${d} extra steps of waiting and detours in total (+${(d / F.ind.soc * 100).toFixed(1)}%)` : 'no extra cost'}${F.pri.attempts > 1 ? `, after ${F.pri.attempts - 1} priority reshuffle${F.pri.attempts > 2 ? 's' : ''}` : ''}.`
    : 'Prioritized planning found no order that works (a robot is boxed in by others). Try fewer robots or new tasks.')
    + (F.cbs && F.cbs.ok ? ` <b>CBS</b> is optimal for total steps: ${F.cbs.soc}${F.pri.ok && F.pri.soc > F.cbs.soc ? `, ${F.pri.soc - F.cbs.soc} fewer than prioritized` : F.pri.ok ? ', the same as prioritized' : ''} (${F.cbs.nodes.toLocaleString()} constraint-tree node${F.cbs.nodes === 1 ? '' : 's'}${F.cbs.corrSplits ? `; ${F.cbs.corrSplits} head-on meeting${F.cbs.corrSplits === 1 ? '' : 's'} in a one-lane corridor settled in a single split by deciding who goes first` : ''}).`
    : F.cbs && F.cbs.budget ? ` <b>CBS</b> hit its budget after ${F.cbs.nodes.toLocaleString()} nodes (big robots in narrow corridors make conflicts multiply). It still proved the optimum is at least ${F.cbs.lb} steps${F.pri.ok ? `, so prioritized is at most ${((F.pri.soc / F.cbs.lb - 1) * 100).toFixed(1)}% above optimal` : ''}.` : '');
  drawFleetChart();
}
$('#fleet-results').addEventListener('click', e => { const tr = e.target.closest('tr[data-k]'); if (!tr || !S.fleet) return; stopLife(true); S.fleet.show = tr.dataset.k; S.fleet.t = 0; S.fleet.playing = true; setBtn('#fleet-go', 'Pause', true); renderFleet(); });
$('#fleet-go').onclick = toggleFleet;
$('#fleet-exec').onclick = () => {
  const F = S.fleet; if (!F) return;
  const base = ['ind', 'pri', 'cbs'].includes(F.show) && F[F.show] && F[F.show].ok ? F.show : F.pri.ok ? 'pri' : 'ind';
  const p = +$('#fleet-delay').value, seed = (F.exSeed = (F.exSeed || 0) + 1);
  F.exBase = base; F.exP = p;
  F.exn = executePlan(F[base].paths, { p, seed, mode: 'naive' }); F.exa = executePlan(F[base].paths, { p, seed, mode: 'adg' });
  F.show = 'exa'; F.t = 0; F.playing = true; setBtn('#fleet-go', 'Pause', true); renderFleet();
  toast(`Same random delays for both: naive timing ${F.exn.conflicts ? `crashed for ${F.exn.conflicts} robot-steps` : 'got lucky'}, the dependency graph waited ${F.exa.waits} times and never crashed`);
};
$('#fleet-new').onclick = () => newFleet(true);
$('#fleet-n').onchange = () => newFleet(); $('#fleet-kind').onchange = () => newFleet();
const fleetAt = (p, t) => { const i = Math.min(Math.floor(t), p.length - 1), j = Math.min(i + 1, p.length - 1), f = Math.min(1, t - i); return [p[i][0] + (p[j][0] - p[i][0]) * f + .5, p[i][1] + (p[j][1] - p[i][1]) * f + .5]; };
function drawFleet(c) {
  const F = S.fleet; if (!F) return; const r = F[F.show], cp = sheet.cp;
  F.tasks.forEach(({ s, t }, i) => {
    const col = FLEET_COLORS[i % FLEET_COLORS.length];
    c.save(); c.strokeStyle = col; c.lineWidth = 1.6;
    c.strokeRect(sheet.X(s[0] + .5) - cp * .9, sheet.Y(s[1] + .5) - cp * .9, cp * 1.8, cp * 1.8);
    const gx = sheet.X(t[0] + .5), gy = sheet.Y(t[1] + .5), k = cp * .9; c.beginPath(); c.moveTo(gx - k, gy - k); c.lineTo(gx + k, gy + k); c.moveTo(gx + k, gy - k); c.lineTo(gx - k, gy + k); c.stroke(); c.restore();
  });
  if (!r || !r.ok) return;
  r.paths.forEach((p, i) => { const col = FLEET_COLORS[i % FLEET_COLORS.length]; c.save(); c.strokeStyle = col; c.globalAlpha = .35; c.lineWidth = 1.4; c.setLineDash([3, 3]); c.beginPath(); p.forEach(([x, y], k) => k ? c.lineTo(sheet.X(x + .5), sheet.Y(y + .5)) : c.moveTo(sheet.X(x + .5), sheet.Y(y + .5))); c.stroke(); c.restore(); });
  const pos = r.paths.map(p => fleetAt(p, F.t));
  // collision rings: centres closer than ~2 cells
  for (let i = 0; i < pos.length; i++) for (let j = i + 1; j < pos.length; j++) if (Math.max(Math.abs(pos[i][0] - pos[j][0]), Math.abs(pos[i][1] - pos[j][1])) < 1.5) {
    c.save(); c.strokeStyle = ACC; c.lineWidth = 2.5; c.beginPath(); c.arc(sheet.X((pos[i][0] + pos[j][0]) / 2), sheet.Y((pos[i][1] + pos[j][1]) / 2), cp * 2.4, 0, 7); c.stroke(); c.restore();
  }
  pos.forEach(([x, y], i) => {
    const col = FLEET_COLORS[i % FLEET_COLORS.length], X = sheet.X(x), Y = sheet.Y(y), rr = cp * .9;
    c.save(); c.fillStyle = col; c.strokeStyle = '#1b2430'; c.lineWidth = 1.2; c.beginPath(); c.arc(X, Y, rr, 0, 7); c.fill(); c.stroke();
    c.fillStyle = '#fff'; c.font = `600 ${Math.max(8, cp * .9)}px Martian Mono`; c.textAlign = 'center'; c.textBaseline = 'middle'; c.fillText(i + 1, X, Y + .5); c.restore();
  });
  const T = Math.max(...r.paths.map(p => p.length - 1));
  hud([[`${({ pri: 'prioritized', cbs: 'CBS', ind: 'independent', exn: 'naive timing, delayed', exa: 'dependency graph, delayed' })[F.show]} · step ${Math.floor(F.t)}/${T}`], [r.conflicts ? `${r.conflicts} collision steps` : 'collision-free', r.conflicts ? 'acc' : '']]);
}
// ── lifelong warehouse ──
function stopLife(clear) { if (!S.life) return; S.life.running = false; setBtn('#life-go', 'Run lifelong', false); $('#life-go').querySelector('kbd')?.remove(); if (clear) { S.life = null; $('#life-tele').hidden = true; } }
function toggleLife() {
  if (S.life && S.life.running) { S.life.running = false; $('#life-go').textContent = 'Resume'; $('#life-go').classList.remove('running'); return; }
  if (!S.life || S.life.mode !== $('#life-mode').value || S.life.rev !== S.mapRev) {
    if (S.fleet) S.fleet.playing = false; setBtn('#fleet-go', 'Play', false);
    const sim = new Lifelong(S.inflated, Math.max(4, +$('#fleet-n').value), S.fleetSeed || S.seed, $('#life-mode').value);
    S.life = { sim, acc: 0, running: false, mode: $('#life-mode').value, rev: S.mapRev };
  }
  S.life.running = true; $('#life-go').textContent = 'Pause'; $('#life-go').classList.add('running'); $('#life-tele').hidden = false; lifeTele();
}
$('#life-go').onclick = toggleLife;
$('#life-heat').onchange = () => { sheet.dirty = true; };
$('#life-mode').onchange = () => { if ($('#life-mode').value === 'pibt') toast('PIBT: no paths at all. Every tick each robot steps toward its goal in priority order, and a blocked robot asks the ones in its way to move, lending them its priority'); if (S.life) { stopLife(true); toggleLife(); } };
function lifeTele() {
  const L = S.life && S.life.sim; if (!L) return; const hs = L.hotShare();
  const cell = (k, v, u = '', cls = '') => `<div class="${cls}"><small>${k}</small><b>${v}<i>${u}</i></b></div>`;
  $('#life-tele').innerHTML = [
    cell('Jobs done', L.jobs), cell('Throughput', L.rate().toFixed(1), '/100 ticks'), cell('Crashes', L.crashes, '', L.crashes ? 'bad' : 'good'),
    cell('Tick', L.t), cell('Waiting', L.fail.filter(Boolean).length, ` of ${L.n}`), cell('Time spent waiting', (hs.waitFrac * 100).toFixed(1), '%'), cell('Job delay', '+' + (L.delay() * 100).toFixed(1), '% vs shortest'), cell('Waits in top 5% cells', (hs.share * 100).toFixed(0), `% · ${hs.cells} cells`), cell('Replan CPU', L.replans ? (L.ms / L.replans).toFixed(1) : '—', 'ms'),
  ].join('');
}
// throughput vs fleet size (worker); the point of the chart: where congestion starts to bite
let lifeWorker = null;
$('#life-scale').onclick = () => {
  if (lifeWorker) { lifeWorker.terminate(); lifeWorker = null; $('#life-scale').textContent = 'Scale test'; $('#life-scale-cap').textContent = 'cancelled'; return; }
  const key = Date.now(), pts = { key, tp: [], pibt: [], ind: [], map: $('#tb-name').textContent }; S.lifeScale = pts;
  $('#life-scale-box').hidden = false; $('#life-scale').textContent = 'Cancel';
  lifeWorker = new Worker(new URL('./worker.js', import.meta.url), { type: 'module' });
  lifeWorker.onmessage = e => {
    const d = e.data; if (d.key !== key) return;
    if (d.type === 'lifesweep-point') { pts[d.mode].push(d); $('#life-scale-cap').textContent = `running… ${d.n} robots, ${({ tp: 'token passing', pibt: 'PIBT', ind: 'no coordination' })[d.mode]} · ${(d.ms / 1000).toFixed(1)} s`; drawLifeChart(); }
    if (d.type === 'lifesweep-done') {
      lifeWorker.terminate(); lifeWorker = null; $('#life-scale').textContent = 'Scale test';
      const best = pts.tp.reduce((a, b) => b.rate > a.rate ? b : a, pts.tp[0]), crash = pts.ind.reduce((a, b) => a + b.crashes, 0);
      $('#life-scale-cap').textContent = `${pts.map}: token passing peaks at ${best.rate.toFixed(1)} jobs/100 ticks with ${best.n} robots · uncoordinated robots crashed ${crash} times in total`;
      drawLifeChart();
    }
  };
  lifeWorker.postMessage({ type: 'lifesweep', key, grid: S.inflated.toJSON(), ns: [2, 4, 6, 8, 10, 12, 14, 16], seed: S.fleetSeed || S.seed, ticks: 300 });
};
function drawLifeChart() {
  const cv = $('#life-chart'), P = S.lifeScale; if (!cv || !cv.clientWidth || !P) return;
  const dpr = devicePixelRatio || 1, W = cv.clientWidth, H = 190, L = 34, B = 24, T = 14, Rr = 12;
  cv.width = W * dpr; cv.height = H * dpr; const c = cv.getContext('2d'); c.setTransform(dpr, 0, 0, dpr, 0, 0); c.clearRect(0, 0, W, H);
  const all = [...P.tp, ...(P.pibt || []), ...P.ind], ymax = Math.max(5, ...all.map(p => p.rate)) * 1.1, X = n => L + (W - L - Rr) * (n - 2) / 14, Y = v => H - B - (H - B - T) * v / ymax;
  c.strokeStyle = 'rgba(27,36,48,.25)'; c.lineWidth = 1; c.beginPath(); c.moveTo(L, T); c.lineTo(L, H - B); c.lineTo(W - Rr, H - B); c.stroke();
  c.fillStyle = '#4a5563'; c.font = '10px Martian Mono'; c.textAlign = 'center';
  for (let n = 2; n <= 16; n += 2) c.fillText(n, X(n), H - B + 13);
  c.textAlign = 'right'; for (const v of [0, ymax / 2, ymax]) { c.fillText(v.toFixed(0), L - 5, Y(v) + 3); c.strokeStyle = 'rgba(27,36,48,.07)'; c.beginPath(); c.moveTo(L, Y(v)); c.lineTo(W - Rr, Y(v)); c.stroke(); }
  const line = (pts, col, dash) => {
    if (!pts.length) return; c.save(); c.strokeStyle = col; c.lineWidth = 2; c.setLineDash(dash); c.beginPath(); pts.forEach((p, i) => i ? c.lineTo(X(p.n), Y(p.rate)) : c.moveTo(X(p.n), Y(p.rate))); c.stroke(); c.restore();
    for (const p of pts) { c.fillStyle = col; c.beginPath(); c.arc(X(p.n), Y(p.rate), 3, 0, 7); c.fill(); }
  };
  line(P.ind, '#e11d48', [4, 3]); line(P.tp, COBALT, []); line(P.pibt || [], '#14b8a6', []);
  c.fillStyle = '#e11d48'; c.font = '9px Martian Mono'; c.textAlign = 'center'; for (const p of P.ind) if (p.crashes) c.fillText(`✕${p.crashes}`, X(p.n), Y(p.rate) - 7);
  c.textAlign = 'left'; c.font = '10px Martian Mono'; c.fillStyle = COBALT; c.fillText('— token passing', L + 6, T + 2); c.fillStyle = '#e11d48'; c.fillText('- - none (✕ = crashes)', L + 6, T + 14); c.fillStyle = '#14b8a6'; c.fillText('— PIBT', L + 6, T + 26);
}
function drawLifelong(c) {
  const L = S.life.sim, cp = sheet.cp, f = S.life.running ? Math.min(1, S.life.acc) : 0;
  if ($('#life-heat').checked && L.heat) {
    let mx = 0; for (const v of L.heat) mx = Math.max(mx, v);
    if (mx > 0) { c.save(); for (let y = 0; y < L.g.h; y++) for (let x = 0; x < L.g.w; x++) { const v = L.heat[y * L.g.w + x]; if (!v) continue; const u = Math.sqrt(v / mx);
      c.fillStyle = `hsla(${215 + 70 * u}, 85%, ${62 - 22 * u}%, ${0.18 + 0.62 * u})`; c.fillRect(sheet.X(x), sheet.Y(y), cp + .5, cp + .5); } c.restore(); }
  }
  c.save(); c.strokeStyle = COBALT; c.lineWidth = 1.2; c.globalAlpha = .55;
  for (const [x, y] of L.stations) { const X = sheet.X(x + .5), Y = sheet.Y(y + .5), k = cp * .9; c.beginPath(); c.moveTo(X, Y - k); c.lineTo(X + k, Y); c.lineTo(X, Y + k); c.lineTo(X - k, Y); c.closePath(); c.stroke(); }
  c.restore();
  const pos = [];
  for (let i = 0; i < L.n; i++) {
    const col = FLEET_COLORS[i % FLEET_COLORS.length], a = L.at(i, L.t), b = L.at(i, L.t + 1), x = a[0] + (b[0] - a[0]) * f + .5, y = a[1] + (b[1] - a[1]) * f + .5; pos.push([x, y]);
    // remaining route, then the target station filled in
    const p = L.path[i], k0 = Math.max(0, L.t - L.t0[i]);
    if (p.length - 1 > k0) { c.save(); c.strokeStyle = col; c.globalAlpha = .4; c.lineWidth = 1.3; c.setLineDash([3, 3]); c.beginPath(); c.moveTo(sheet.X(x), sheet.Y(y)); for (let k = k0 + 1; k < p.length; k++) c.lineTo(sheet.X(p[k][0] + .5), sheet.Y(p[k][1] + .5)); c.stroke(); c.restore(); }
    const [gx, gy] = L.goal[i], X = sheet.X(gx + .5), Y = sheet.Y(gy + .5), k = cp * .9;
    c.save(); c.fillStyle = col; c.globalAlpha = .8; c.beginPath(); c.moveTo(X, Y - k); c.lineTo(X + k, Y); c.lineTo(X, Y + k); c.lineTo(X - k, Y); c.closePath(); c.fill(); c.restore();
  }
  for (let i = 0; i < pos.length; i++) for (let j = i + 1; j < pos.length; j++) if (Math.max(Math.abs(pos[i][0] - pos[j][0]), Math.abs(pos[i][1] - pos[j][1])) < 1.5) {
    c.save(); c.strokeStyle = '#e11d48'; c.lineWidth = 2.5; c.beginPath(); c.arc(sheet.X((pos[i][0] + pos[j][0]) / 2), sheet.Y((pos[i][1] + pos[j][1]) / 2), cp * 2.4, 0, 7); c.stroke(); c.restore();
  }
  pos.forEach(([x, y], i) => {
    const col = FLEET_COLORS[i % FLEET_COLORS.length], X = sheet.X(x), Y = sheet.Y(y), rr = cp * .9;
    c.save(); c.fillStyle = col; c.strokeStyle = L.fail[i] ? '#e11d48' : '#1b2430'; c.lineWidth = L.fail[i] ? 2 : 1.2; c.beginPath(); c.arc(X, Y, rr, 0, 7); c.fill(); c.stroke();
    c.fillStyle = '#fff'; c.font = `600 ${Math.max(8, cp * .9)}px Martian Mono`; c.textAlign = 'center'; c.textBaseline = 'middle'; c.fillText(L.done[i], X, Y + .5); c.restore();
  });
  hud([[`lifelong · ${({ tp: 'token passing', pibt: 'PIBT', ind: 'no coordination' })[L.mode]} · tick ${L.t}`], [`${L.jobs} jobs · ${L.rate().toFixed(1)}/100 ticks`, 'acc'], ...(L.crashes ? [[`${L.crashes} crashes`]] : [])]);
}
function drawFleetChart() {
  const cv = $('#fleet-chart'), F = S.fleet; if (!cv || !cv.clientWidth || !F) return;
  const dpr = devicePixelRatio || 1, W = cv.clientWidth, H = 160, L = 30, B = 20, T = 10, Rr = 8;
  cv.width = W * dpr; cv.height = H * dpr; const c = cv.getContext('2d'); c.setTransform(dpr, 0, 0, dpr, 0, 0); c.clearRect(0, 0, W, H);
  const runs = [['ind', (globalThis.SF_PAL?.acc || '#0284c7')], ['pri', '#2f7d4f'], ['cbs', '#1f4e8c'], ['exn', '#8b5cf6'], ['exa', '#7c3aed']].filter(([k]) => F[k] && F[k].ok), n = F.tasks.length;
  const Tm = Math.max(1, ...runs.map(([k]) => F[k].makespan)), X = t => L + (W - L - Rr) * t / Tm, Y = v => H - B - (H - B - T) * v / n;
  c.strokeStyle = '#cbd8e6'; c.lineWidth = 1; c.beginPath(); c.moveTo(L, T); c.lineTo(L, H - B); c.lineTo(W - Rr, H - B); c.stroke();
  c.fillStyle = '#4a5563'; c.font = '10px Martian Mono'; c.textAlign = 'right'; c.fillText(n, L - 4, T + 8); c.fillText(0, L - 4, H - B); c.textAlign = 'center'; c.fillText(Tm + ' steps', W - 40, H - 5);
  for (const [k, col] of runs) {
    const r = F[k]; c.strokeStyle = col; c.lineWidth = 1.8; c.beginPath();
    for (let t = 0; t <= r.makespan; t++) { const v = r.paths.filter(p => p.length - 1 > t).length; t ? c.lineTo(X(t), Y(v)) : c.moveTo(X(t), Y(v)); }
    c.stroke();
    if (r.conflicts) { c.fillStyle = col; c.font = '9px Martian Mono'; c.textAlign = 'center'; const seen = new Set(); for (const [t] of r.where) { if (seen.has(t)) continue; seen.add(t); c.fillText('✕', X(t), H - B - 3); } }
  }
}

// ── Cover (coverage planning) ────────────────────────────────────
S.covStrat = 'lawn'; S.cov = null; S.covRunning = false; S.covRuns = [];
function renderCoverStrats() {
  $('#cover-strats').innerHTML = COVER_STRATS.map(c => `<label class="${c.id === S.covStrat ? 'on' : ''}" data-id="${c.id}"><span class="sw" style="background:${c.color}"></span><b>${c.name}</b><small>${c.blurb}</small></label>`).join('');
}
$('#cover-strats').addEventListener('click', e => { const l = e.target.closest('label[data-id]'); if (!l) return; S.covStrat = l.dataset.id; renderCoverStrats(); resetCover(); });
function resetCover(all) { S.covRunning = false; S.cov = null; if (all) S.covRuns = []; if ($('#cover-go')) { setBtn('#cover-go', 'Start', false); updateCoverTele(); drawCoverChart(); } }
function startCover() {
  if (!S.cov || S.cov.done) S.cov = new Coverage(S.world, S.covStrat, S.seed, +$('#cover-n').value);
  S.covRunning = !S.covRunning; setBtn('#cover-go', S.covRunning ? 'Pause' : 'Resume', S.covRunning);
}
function coverFinished() {
  S.covRunning = false; setBtn('#cover-go', 'Run again', false);
  const c = S.cov, st = COVER_STRATS.find(x => x.id === c.strategy);
  const key = c.strategy + c.n, solo = S.covRuns.find(r => r.key === c.strategy + 1);
  S.covRuns = [...S.covRuns.filter(r => r.key !== key), { key, n: c.n, id: c.strategy, name: st.name + (c.n > 1 ? ` ×${c.n}` : ''), color: st.color, curve: c.curve, pct: c.pct(), t: c.t, ov: c.overlap(), lanesT: c.lanesT, lanesPct: c.lanesPct }];
  const sp = c.n > 1 && solo && solo.pct >= 97 && c.pct() >= 97 ? ` · ${(solo.t / c.t).toFixed(2)}× faster than one robot` : '';
  toast(`${st.name}${c.n > 1 ? ` ×${c.n}` : ''}: ${c.pct().toFixed(1)}% in ${fmtTime(c.t)}, overlap ×${c.overlap().toFixed(2)}${sp}`);
  updateCoverTele(); drawCoverChart();
}
const fmtTime = t => t >= 60 ? `${Math.floor(t / 60)}m ${String(Math.round(t % 60)).padStart(2, '0')}s` : `${t.toFixed(0)}s`;
$('#cover-go').onclick = startCover;
$('#cover-reset').onclick = () => resetCover(true);
$('#cover-n').onchange = () => resetCover();
$('#cover-all').onclick = () => {
  const keep = S.covStrat;
  for (const st of [...COVER_STRATS.filter(x => x.id !== keep), COVER_STRATS.find(x => x.id === keep)]) { S.cov = new Coverage(S.world, st.id, S.seed, +$('#cover-n').value); while (!S.cov.done) S.cov.step(1 / 20); S.covStrat = st.id; coverFinished(); }
  S.covStrat = keep; renderCoverStrats();
  const best = S.covRuns.filter(r => r.pct >= 97).sort((a, b) => a.t - b.t)[0];
  $('#cover-explain').innerHTML = best ? `Fastest to ≥97%: <b>${best.name}</b> in ${fmtTime(best.t)}. Overlap is how many times the brush swept each cleaned cell on average (×1.00 = perfect).` : '';
};
function updateCoverTele() {
  const c = S.cov, cell = (k, v, u = '', cls = '') => `<div class="${cls}"><small>${k}</small><b>${v}<i>${u}</i></b></div>`;
  $('#cover-tele').innerHTML = [
    cell('Covered', c ? c.pct().toFixed(1) : '—', '%', c && c.pct() >= 99 ? 'good' : ''),
    cell('Time', c ? fmtTime(c.t) : '—'),
    cell('Status', !c ? 'idle' : c.done ? (c.pct() >= 97 ? 'clean' : 'gave up') : S.covRunning ? (c.cleanup ? 'clean-up' : 'sweeping') : 'paused', '', c && c.done ? (c.pct() >= 97 ? 'good' : 'bad') : ''),
    cell('Distance', c ? fmtM(c.dist) : '—', 'm'),
    cell('Overlap', c ? '×' + c.overlap().toFixed(2) : '—', '', c && c.overlap() > 2.5 ? 'bad' : ''),
    cell(c && c.n > 1 ? 'Robots' : 'Floor', c ? (c.n > 1 ? c.n : (c.total * 0.0625).toFixed(0)) : '—', c && c.n > 1 ? '' : 'm²'),
  ].join('');
}
function drawCoverChart() {
  const cv = $('#cover-chart'); if (!cv || !cv.clientWidth) return; const dpr = devicePixelRatio || 1, W = cv.clientWidth, H = 180, L = 38, B = 22, T = 12, Rr = 10;
  if (cv.width !== Math.round(W * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); cv.style.height = H + 'px'; }
  const c = cv.getContext('2d'); c.setTransform(dpr, 0, 0, dpr, 0, 0); c.clearRect(0, 0, W, H); c.fillStyle = (globalThis.SF_PAL?.paper || '#ffffff'); c.fillRect(0, 0, W, H);
  const runs = [...S.covRuns.filter(r => !S.cov || r.key !== S.cov.strategy + S.cov.n || S.cov.done)];
  if (S.cov && !S.cov.done) runs.push({ curve: S.cov.curve.concat([[S.cov.t, S.cov.pct()]]), color: COVER_STRATS.find(x => x.id === S.cov.strategy).color, live: true });
  const tMax = Math.max(120, ...runs.map(r => r.curve[r.curve.length - 1][0]));
  const X = t => L + (W - L - Rr) * t / tMax, Y = p => T + (H - T - B) * (1 - p / 100);
  c.strokeStyle = 'rgba(31,78,140,0.12)'; c.lineWidth = 1; c.font = '500 10px "Martian Mono", monospace'; c.fillStyle = '#6b7280';
  for (const p of [0, 25, 50, 75, 100]) { c.beginPath(); c.moveTo(L, Y(p) + .5); c.lineTo(W - Rr, Y(p) + .5); c.stroke(); c.textAlign = 'right'; c.fillText(p + '%', L - 4, Y(p) + 3); }
  const step = [30, 60, 120, 300, 600].find(s => (W - L - Rr) * s / tMax >= 46) || 600; c.textAlign = 'center';
  for (let t = 0; t <= tMax; t += step) c.fillText(t % 60 ? `${t}s` : `${t / 60}m`, X(t), H - 6);
  for (const r of runs) {
    c.strokeStyle = r.color; c.lineWidth = r.live ? 2.4 : 1.8; c.setLineDash(r.n > 1 ? [[0], [7, 3], [3, 3], [1, 3]][r.n - 1] || [] : []); c.beginPath(); r.curve.forEach(([t, p], i) => i ? c.lineTo(X(t), Y(p)) : c.moveTo(X(t), Y(p))); c.stroke();
    if (r.lanesT) { c.fillStyle = r.color; c.beginPath(); c.arc(X(r.lanesT), Y(r.lanesPct), 3, 0, 7); c.fill(); }
  }
  c.setLineDash([]);
  // legend, bottom-right inside the plot
  c.font = '600 10px "Martian Mono", monospace'; c.textAlign = 'right';
  runs.filter(r => !r.live).forEach((r, i) => { const y = H - B - 8 - i * 14, x = W - Rr - 4; c.fillStyle = 'rgba(255,255,255,0.9)'; c.fillRect(x - 170, y - 10, 172, 13); c.fillStyle = r.color; c.fillText(`${r.name} · ${r.pct.toFixed(1)}% · ${fmtTime(r.t)}`, x, y); });
}
function drawCoverage(c) {
  const cov = S.cov; if (!cov) return; const cp = sheet.cp, W = cov.W;
  for (let i = 0; i < cov.cov.length; i++) {
    const n = cov.cov[i]; if (!n) { if (cov.done && cov.target[i]) { c.fillStyle = 'rgba(2,132,199,0.55)'; c.fillRect(sheet.X(i % W) + cp * .3, sheet.Y((i / W) | 0) + cp * .3, cp * .4, cp * .4); } continue; }
    c.fillStyle = `rgba(31,78,140,${Math.min(0.55, 0.12 + (n - 1) * 0.0025 + (n > 30 ? 0.1 : 0) + (n > 120 ? 0.15 : 0))})`; c.fillRect(sheet.X(i % W), sheet.Y((i / W) | 0), cp + .5, cp + .5);
  }
  // fleet: region borders (dashed ink where neighbouring centres belong to different robots)
  if (cov.n > 1) {
    c.save(); c.strokeStyle = 'rgba(27,36,48,0.55)'; c.lineWidth = 1.2; c.setLineDash([3, 3]); c.beginPath();
    for (let i = 0; i < cov.reach.length; i++) { if (!cov.reach[i]) continue; const x = i % W, y = (i / W) | 0;
      if (x + 1 < W && cov.reach[i + 1] && cov.owner[i + 1] !== cov.owner[i]) { c.moveTo(sheet.X(x + 1), sheet.Y(y)); c.lineTo(sheet.X(x + 1), sheet.Y(y + 1)); }
      if (cov.reach[i + W] && cov.owner[i + W] !== cov.owner[i]) { c.moveTo(sheet.X(x), sheet.Y(y + 1)); c.lineTo(sheet.X(x + 1), sheet.Y(y + 1)); } }
    c.stroke(); c.restore();
  }
  const base = COVER_STRATS.find(x => x.id === cov.strategy).color;
  for (const b of cov.bots) {
    const col = b.color || base;
    c.save(); c.strokeStyle = col; c.globalAlpha = 0.5; c.lineWidth = 1; c.beginPath(); b.trail.forEach(([x, y], i) => i ? c.lineTo(sheet.X(x), sheet.Y(y)) : c.moveTo(sheet.X(x), sheet.Y(y))); c.stroke(); c.restore();
    const X = sheet.X(b.pose.x), Y = sheet.Y(b.pose.y), r = 1.5 * cp;
    c.save(); c.fillStyle = (globalThis.SF_PAL?.paper || '#ffffff'); c.strokeStyle = '#1b2430'; c.lineWidth = 1.5; c.beginPath(); c.arc(X, Y, r, 0, 7); c.fill(); c.stroke();
    c.strokeStyle = col; c.lineWidth = 2; c.beginPath(); c.arc(X, Y, r * .6, 0, 7); c.stroke();
    c.beginPath(); c.moveTo(X, Y); c.lineTo(X + Math.cos(b.pose.th) * r, Y + Math.sin(b.pose.th) * r); c.strokeStyle = '#1b2430'; c.stroke();
    if (cov.n > 1) { c.fillStyle = col; c.font = '700 10px "Martian Mono", monospace'; c.textAlign = 'center'; c.fillText(String(b.k + 1), X, Y - r - 4); }
    c.restore();
  }
}
renderCoverStrats();

// ── Arm (configuration space) ────────────────────────────────────
const armHist = { rows: {}, rev: 0 };
const armLab = new ArmLab($('#armcv'), { toast, change: lab => armTele(lab) });
document.fonts.ready.then(() => armLab.draw()); // canvas text drawn before the web fonts arrive would stay in the fallback
function armTele(lab = armLab) {
  const s = lab.stats, cell = (k, v, u = '', cls = '') => `<div class="${cls}"><small>${k}</small><b>${v}<i>${u}</i></b></div>`, deg = a => (ARM.ang(a) * 180 / Math.PI).toFixed(0);
  if (lab.method === 'line' && s.msg) status('Robots · straight hand line: ' + s.msg);
  $('#arm-tele').innerHTML = [
    cell('Free poses', (s.free * 100).toFixed(1), '%'),
    cell('C-space', s.csMs != null ? s.csMs.toFixed(0) : '—', 'ms'),
    cell('Status', s.ok == null ? 'ready' : s.ok ? (s.msg ? 'reached*' : 'path found') : 'blocked', '', s.ok == null ? '' : s.ok ? 'good' : 'bad'),
    cell('Joint travel', s.ok ? (s.len * 180 / Math.PI).toFixed(0) : '—', '°'),
    lab.method === 'line' ? cell('IK steps', s.nodes != null ? s.nodes.toLocaleString() : '—') : s.nodes != null ? cell('Tree nodes', s.nodes.toLocaleString()) : cell('A* expanded', s.exp != null ? s.exp.toLocaleString() : '—'),
    lab.method === 'line' ? cell('Hand line', s.hand != null ? s.hand.toFixed(2) : '—', 'm') : cell('Straight line', s.ok == null ? '—' : s.straightBlocked ? 'collides' : 'clear', '', s.straightBlocked ? 'bad' : ''),
    cell('Start θ', `${deg(lab.start[0])}°, ${deg(lab.start[1])}°`),
    cell('Goal θ', `${deg(lab.goal[0])}°, ${deg(lab.goal[1])}°`),
    cell('Plan', s.ms != null ? s.ms.toFixed(1) : '—', 'ms'),
    cell('Min clearance', s.ok && lab.minClear() != null ? lab.minClear().toFixed(0) : '—', '°', s.ok && lab.minClear() != null && lab.minClear() < 5 ? 'bad' : ''),
  ].join('');
  // per-method comparison (cleared when the scene changes)
  const key = (lab.method || 'astar') + (lab.smooth ? '+s' : '');
  if (lab.sceneRev !== armHist.rev) { armHist.rows = {}; armHist.rev = lab.sceneRev; }
  if (s.ok && s.ms != null) armHist.rows[key] = { len: s.len, ms: s.ms, n: s.nodes ?? s.exp, clr: lab.minClear() };
  const names = { astar: 'A*', safe: 'Safest', rrt: 'RRT', rrtc: 'RRT-Connect', line: 'Straight line' }, rows = Object.entries(armHist.rows);
  const best = Math.min(...rows.map(([, r]) => r.len));
  $('#arm-cmp').innerHTML = rows.length > 1 ? `<thead><tr><th>Planner</th><th>Joint travel</th><th>Clearance</th><th>Nodes</th><th>Time</th></tr></thead><tbody>${rows.map(([k, r]) => `<tr><td class="nm">${names[k.replace('+s', '')]}${k.endsWith('+s') ? ' <small>smoothed</small>' : ''}</td><td class="${r.len === best ? 'best' : ''}">${(r.len * 180 / Math.PI).toFixed(0)}°</td><td class="${r.clr != null && r.clr === Math.max(...rows.map(([, q]) => q.clr ?? -1)) ? 'best' : ''}">${r.clr != null ? r.clr.toFixed(0) + '°' : '—'}</td><td>${r.n.toLocaleString()}</td><td>${r.ms.toFixed(1)} ms</td></tr>`).join('')}</tbody>` : '';
}
// ── 3D arm (lazy-loaded three.js scene) ──
S.armView = '2d'; let arm3d = null, arm3dLoading = null, arm3l = null, arm3lLoading = null, snake = null, snakeLoading = null, plat = null, platLoading = null, biped = null, bipedLoading = null;
function snakeTele() {
  if (!snake) return; const s = snake.stats(), cell = (k, v, u = '', cls = '') => '<div class="' + cls + '"><small>' + k + '</small><b>' + v + '<i>' + u + '</i></b></div>';
  $('#s-tele').innerHTML = [cell('Joints', s.dof), cell('Speed', (s.speed * 100).toFixed(1), ' cm/s'), cell('Per wave cycle', s.perCycle.toFixed(2), ' body lengths'),
    cell('Distance', s.dist.toFixed(2), ' m'), cell('Friction work', s.cot != null ? s.cot.toFixed(2) : '—', ' J/m'), cell('Turn bias γ', (s.gamma * 57.3).toFixed(1), '°'), ...(snake.opts.mode === 'sidewind' ? [cell('Travel vs body', s.side != null ? Math.abs(s.side * 57.3).toFixed(0) : '—', '°'), cell('On the ground', (s.ground * 100).toFixed(0), '% of links')] : []),
    cell('Goals reached', s.goals, s.lastGoalTime ? ' · last ' + s.lastGoalTime.toFixed(1) + ' s' : ''), cell('Net force left', (s.residual * 100).toPrecision(1), '% of friction', s.residual < 1e-3 ? 'good' : 'bad')].join('');
}
const sv = (id, f) => { const el = $('#' + id); el.oninput = () => { $('#' + id + '-v').textContent = f(+el.value); if (snake) { snake.opts[id.slice(2)] = +el.value; } }; };
sv('s-amp', v => (v * 57.3).toFixed(0) + '°'); sv('s-waves', v => v.toFixed(1)); for (const id of ['s-amp', 's-waves']) $('#' + id).addEventListener('input', () => GM.res && drawGaitMap()); sv('s-freq', v => v.toFixed(1) + ' Hz'); sv('s-ratio', v => String(v));
// gait map: amplitude (x) × waves on the body (y), coloured by speed or efficiency; sequential light → deep ramp
const GM = { AMP: Array.from({ length: 12 }, (_, i) => 0.1 + i * 0.1), WAV: Array.from({ length: 12 }, (_, i) => 0.4 + i * 0.22), res: null, metric: 'bl' };
function drawGaitMap() {
  const cv = $('#s-map'), c = cv.getContext('2d'), W = cv.width, H = cv.height, L = 70, B = 46, T = 34, R = 96, nx = GM.AMP.length, ny = GM.WAV.length, cw = (W - L - R) / nx, ch = (H - T - B) / ny;
  const rainbow = document.documentElement.dataset.theme === 'rainbow'; c.clearRect(0, 0, W, H);
  const vals = GM.res ? GM.res.flat().filter(Boolean).map(r => r[GM.metric]) : [], hi = vals.length ? Math.max(...vals) : 1;
  const col = f => rainbow ? `hsl(${260 - f * 200} 80% ${92 - f * 45}%)` : `hsl(${205 + f * 20} ${55 + f * 35}% ${96 - f * 58}%)`;
  let best = null;
  for (let i = 0; i < nx; i++) for (let j = 0; j < ny; j++) { const r = GM.res && GM.res[i][j], x = L + i * cw, y = H - B - (j + 1) * ch;
    c.fillStyle = r ? col(Math.max(0, r[GM.metric]) / hi) : '#f1f5f9'; c.fillRect(x + 1, y + 1, cw - 2, ch - 2); if (r && (!best || r[GM.metric] > best.v)) best = { i, j, v: r[GM.metric] }; }
  if (best) { const x = L + best.i * cw, y = H - B - (best.j + 1) * ch; c.strokeStyle = '#0b1220'; c.lineWidth = 2; c.strokeRect(x + 2, y + 2, cw - 4, ch - 4); }
  if (snake) { const fx = (snake.opts.amp - GM.AMP[0]) / (GM.AMP[nx - 1] - GM.AMP[0]), fy = (snake.opts.waves - GM.WAV[0]) / (GM.WAV[ny - 1] - GM.WAV[0]);
    if (fx >= -0.05 && fx <= 1.05 && fy >= -0.05 && fy <= 1.05) { c.strokeStyle = '#ec4899'; c.lineWidth = 2.5; c.beginPath(); c.arc(L + (fx * (nx - 1) + 0.5) * cw, H - B - (fy * (ny - 1) + 0.5) * ch, Math.min(cw, ch) * 0.32, 0, 7); c.stroke(); } }
  c.fillStyle = '#64748b'; c.font = '500 22px "Martian Mono", monospace'; c.textAlign = 'center';
  for (let i = 0; i < nx; i += 2) c.fillText((GM.AMP[i] * 57.3).toFixed(0) + '°', L + (i + 0.5) * cw, H - B + 28);
  c.textAlign = 'right'; for (let j = 0; j < ny; j += 2) c.fillText(GM.WAV[j].toFixed(1), L - 8, H - B - (j + 0.5) * ch + 6);
  // legend bar
  const lx = W - R + 26; for (let k = 0; k < 100; k++) { c.fillStyle = col(k / 99); c.fillRect(lx, H - B - (k + 1) * (H - T - B) / 100, 18, (H - T - B) / 100 + 1); }
  c.textAlign = 'left'; c.fillStyle = '#64748b'; c.fillText(hi.toFixed(2), lx - 12, T - 10); c.fillText('0', lx + 2, H - B + 28);
  $('#s-map-cap').textContent = (GM.metric === 'bl' ? 'speed, body lengths per cycle' : 'efficiency, metres per joule') + ' · amplitude → · waves ↑ · click a cell · ◯ = current' + (best ? ' · best ' + (GM.AMP[best.i] * 57.3).toFixed(0) + '°, ' + GM.WAV[best.j].toFixed(1) + ' waves' : '');
}
$('#s-sweep').onclick = () => { if (!snake) return; if (snake.sweepJob) snake.sweepJob.cancel = true; GM.res = GM.AMP.map(() => GM.WAV.map(() => null)); $('#s-map-wrap').hidden = false; $('#s-sweep').disabled = true; const t0 = performance.now();
  snake.sweep(GM.AMP, GM.WAV, (i, j, r) => { GM.res[i][j] = r; drawGaitMap(); }, () => { $('#s-sweep').disabled = false; GM.ms = performance.now() - t0; toast('Mapped 144 gaits in ' + (GM.ms / 1000).toFixed(1) + ' s'); }); };
$$('#s-metric button').forEach(b => b.onclick = () => { $$('#s-metric button').forEach(x => x.classList.toggle('on', x === b)); GM.metric = b.dataset.m; if (GM.res) drawGaitMap(); });
$('#s-map').onclick = e => { if (!snake || !GM.res) return; const cv = $('#s-map'), r = cv.getBoundingClientRect(), x = (e.clientX - r.left) * cv.width / r.width, y = (e.clientY - r.top) * cv.height / r.height, L = 70, B = 46, T = 34, R = 96;
  const i = Math.floor((x - L) / ((cv.width - L - R) / GM.AMP.length)), j = Math.floor((cv.height - B - y) / ((cv.height - T - B) / GM.WAV.length)); if (i < 0 || j < 0 || i >= GM.AMP.length || j >= GM.WAV.length) return;
  for (const [id, v] of [['s-amp', GM.AMP[i]], ['s-waves', GM.WAV[j]]]) { $('#' + id).value = v; $('#' + id).oninput(); } drawGaitMap(); };
sv('s-lift', v => (v * 100).toFixed(0) + '%');
$('#s-mode').onclick = e => { const b = e.target.closest('button'); if (!b || !snake) return; const mode = b.dataset.m; if (mode === snake.opts.mode) return;
  $('#s-mode').querySelectorAll('button').forEach(x => x.classList.toggle('on', x === b)); snake.opts.mode = mode; $('#s-lift-f').hidden = $('#s-side-note').hidden = mode !== 'sidewind';
  // each gait gets the amplitude/waves it works best with (sidewinding: long waves, so it can steer even on isotropic ground)
  const pre = mode === 'sidewind' ? { amp: 0.5, waves: 0.6, lift: 0.5 } : { amp: 0.7, waves: 1.2 };
  for (const [k, v] of Object.entries(pre)) { const el = $('#s-' + k); el.value = v; el.oninput(); }
  snake.reset(); snake.goalPt = null; snake.goal.visible = false; GM.res = null; $('#s-map-wrap').hidden = true;
  toast(mode === 'sidewind' ? 'Sidewinding: the snake travels across its own body, leaving parallel tracks' : 'Slithering: waves run head to tail and push against the ground'); };
$('#s-reset').onclick = () => snake && (snake.reset(), snake.goalPt = null, snake.goal.visible = false);
$('#s-steer').onchange = e => { if (snake) snake.opts.steer = e.target.checked; };
$('#s-arrows').onchange = e => { if (snake) snake.opts.arrows = e.target.checked; };
function arm3lTele() {
  if (!arm3l) return; const s = arm3l.stats, cell = (k, v, u = '', cls = '') => '<div class="' + cls + '"><small>' + k + '</small><b>' + v + '<i>' + u + '</i></b></div>';
  $('#a3l-tele').innerHTML = [cell('Free poses', (s.free * 100).toFixed(1), '%'), cell('C-space', s.csMs.toFixed(0), ' ms'), cell('Free regions', s.regions),
    cell('Status', s.ok ? 'path found' : s.why, '', s.ok ? 'good' : 'bad'), cell(s.method === 'rrt' ? 'Tree nodes' : 'A* expanded', s.exp.toLocaleString()), cell('Plan', s.ms.toFixed(0), ' ms'),
    cell('Joint travel', s.len != null ? (s.raw != null ? s.raw.toFixed(0) + ' → ' : '') + s.len.toFixed(0) : '—', '°'), cell('Straight line', s.straight ? 'clear' : 'collides', '', s.straight ? '' : 'bad')].join('');
}
$('#a3l-plan').onclick = () => arm3l && arm3l.plan();
$$('#a3l-method button').forEach(b => b.onclick = () => { $$('#a3l-method button').forEach(x => x.classList.toggle('on', x === b)); if (arm3l) { arm3l.method = b.dataset.m; arm3l.plan(); } });
$('#a3l-rand').onclick = () => { if (arm3l) { arm3l.seed++; arm3l.randomize(arm3l.seed); } };
$('#a3l-add').onclick = () => { if (arm3l && !arm3l.addDisc()) toast('Up to 8 discs'); };
$('#a3l-swap').onclick = () => { if (arm3l) { const t = arm3l.start; arm3l.start = arm3l.goal; arm3l.goal = t; arm3l.plan(); } };
// ── Biped ──
const bsv = (id, f, apply) => { const el = $('#b-' + id); el.oninput = () => { $('#b-' + id + '-v').textContent = f(+el.value); if (biped) apply(+el.value); }; };
bsv('len', v => (v * 100).toFixed(0) + ' cm', v => biped.opts.stepLen = v); bsv('T', v => v.toFixed(2) + ' s', v => biped.opts.T = v); bsv('zc', v => (v * 100).toFixed(0) + ' cm', v => biped.setZc(v));
$('#b-preview').onchange = e => { if (biped) { biped.opts.preview = e.target.checked; toast(e.target.checked ? 'Preview on: the body starts leaning before each step' : 'Preview off: the body reacts only when the step arrives; watch the ZMP leave the feet'); } };
$('#b-trails').onchange = e => { if (biped) biped.opts.trails = e.target.checked; };
$('#b-pushv').oninput = () => { $('#b-pushv-v').textContent = (+$('#b-pushv').value).toFixed(2) + ' m/s'; };
$('#b-recover').onchange = e => { if (biped) biped.opts.recover = e.target.checked; };
$('#b-push').onclick = () => { if (!biped) return; const k = Math.floor(Math.random() * 4), dv = +$('#b-pushv').value; biped.push(biped.pelvisYaw + k * Math.PI / 2, dv); toast(`Shoved ${['forward', 'to the left', 'backward', 'to the right'][k]} at ${dv.toFixed(2)} m/s`); };
$('#b-stop').onclick = () => { if (biped) biped.stop(); };
$('#b-reset').onclick = () => { if (biped) { biped.route = null; biped.setStairs(false); biped.reset(); } };
$('#b-stairs').onclick = () => {
  if (!biped) return; biped.route = null; biped.reset(); biped.setStairs(true);
  // a little lower than the default height, so the legs can reach one tread up and forward (at 62 cm they over-stretch by up to 16 mm)
  $('#b-zc').value = 0.58; $('#b-zc').oninput(); biped.reset(); biped.setGoal(biped.stairBlocks().at(-1)[1] + 0.6, 0);
  toast('Stairs: every foothold is fitted to a tread, at least 3 cm from each edge');
};
$('#b-tour').onclick = () => { if (!biped) return; const c = [biped.x[0][0], biped.x[1][0]]; biped.route = [[c[0] + 1.2, c[1]], [c[0] + 1.2, c[1] + 0.9], [c[0], c[1] + 0.9], [c[0], c[1]]]; biped.setGoal(...biped.route.shift()); };
function drawBipedPlot(s) {
  const cv = $('#b-plot'), c = cv.getContext('2d'), W = cv.width, H = cv.height, L = s.log; c.clearRect(0, 0, W, H); if (L.length < 2) return;
  const th = biped.pelvisYaw, ct = Math.cos(th), st = Math.sin(th), last = L[L.length - 1], ox = last[5], oy = last[6];
  // body-relative: forward = (cos, sin), sideways = (−sin, cos), both measured from the current CoM
  const fw = (x, y) => (x - ox) * ct + (y - oy) * st, sw = (x, y) => -(x - ox) * st + (y - oy) * ct, t1 = last[0], t0 = t1 - 5;
  const lanes = [{ y0: 10, h: H / 2 - 20, f: sw, lab: 'sideways' }, { y0: H / 2 + 10, h: H / 2 - 20, f: fw, lab: 'forward' }];
  c.font = '500 17px "Martian Mono", monospace';
  for (const ln of lanes) {
    let lo = Infinity, hi = -Infinity; for (const r of L) for (const [x, y] of [[r[1], r[2]], [r[3], r[4]], [r[5], r[6]]]) { const v = ln.f(x, y); lo = Math.min(lo, v); hi = Math.max(hi, v); }
    const pad = Math.max(0.02, (hi - lo) * 0.12); lo -= pad; hi += pad; const X = t => 8 + (t - t0) / 5 * (W - 16), Y = v => ln.y0 + ln.h - (v - lo) / (hi - lo) * ln.h;
    c.strokeStyle = '#e2ecf6'; c.lineWidth = 1; c.strokeRect(8, ln.y0, W - 16, ln.h); c.fillStyle = '#94a3b8'; c.fillText(ln.lab, 16, ln.y0 + 20);
    for (const [i, col, w, dash] of [[1, '#f9a8d4', 5, []], [3, '#be185d', 2, []], [5, '#0284c7', 2.5, [6, 4]]]) {
      c.strokeStyle = col; c.lineWidth = w; c.setLineDash(dash); c.beginPath(); let first = true;
      for (const r of L) { if (r[0] < t0) continue; const px = X(r[0]), py = Y(ln.f(r[i], r[i + 1])); if (first) c.moveTo(px, py); else c.lineTo(px, py); first = false; } c.stroke(); c.setLineDash([]);
    }
  }
}
function bipedTele() {
  if (!biped) return; const s = biped.stats(), cell = (k, v, u = '', cls = '') => '<div class="' + cls + '"><small>' + k + '</small><b>' + v + '<i>' + u + '</i></b></div>'; drawBipedPlot(s);
  if (!s.walking && biped.route && biped.route.length) biped.setGoal(...biped.route.shift());
  $('#b-tele').innerHTML = [cell('DOF', s.dof, ' · 12 legs + 4 arms'), cell('Steps', s.steps), cell('ZMP margin', (s.margin * 1000).toFixed(0), ' mm', s.margin < 0 ? 'bad' : s.margin > 0.015 ? 'good' : ''),
    cell('ZMP at the edge', (s.sat * 100).toFixed(1), '% of time', s.sat > 0.001 ? 'bad' : 'good'), cell('Falls', s.falls, '×', s.falls ? 'bad' : ''), cell('ZMP tracking', (s.track * 1000).toFixed(1), ' mm RMS'),
    ...(s.recoveries ? [cell('Steps moved', s.recoveries, ' by capture point')] : []), ...(biped.stairs ? [cell('Height', (s.height * 100).toFixed(1), ' cm'), cell('Sole clipping', s.clipN, ' ticks', s.clipN ? 'bad' : 'good')] : []), cell('Leg IK error', s.ikErr < 1e-6 ? '<0.001' : (s.ikErr * 1000).toFixed(1), ' mm', s.ikErr > 0.002 ? 'bad' : ''), cell('Look-ahead', s.preview ? '1.6' : '0', ' s'), ...(s.pushed ? [cell('After push', s.pushFell ? 'fell' : s.recovered != null ? s.recovered.toFixed(2) : '…', s.pushFell || s.recovered == null ? '' : ' s to recover', s.pushFell ? 'bad' : s.recovered != null ? 'good' : '')] : [])].join('');
}
// ── Stewart platform ──
const PSL = { x: ['x', 0, v => (v * 100).toFixed(1) + ' cm'], y: ['y', 1, v => (v * 100).toFixed(1) + ' cm'], z: ['z', 2, v => (v * 100).toFixed(1) + ' cm'], roll: ['roll', 3, v => (v * 57.3).toFixed(0) + '°'], pitch: ['pitch', 4, v => (v * 57.3).toFixed(0) + '°'], yaw: ['yaw', 5, v => (v * 57.3).toFixed(0) + '°'] };
for (const [id, [, k, f]] of Object.entries(PSL)) { const el = $('#p-' + id); el.oninput = () => { $('#p-' + id + '-v').textContent = f(+el.value); if (plat) { plat.manual[k] = +el.value; if (plat.cloud.visible) plat.buildWorkspace(); } }; }
function platSliders() { const t = plat ? plat.opts.task : 'ball'; for (const id of Object.keys(PSL)) $('#p-' + id).closest('.field').classList.toggle('off', t === 'dance' || (t === 'ball' && !['y', 'yaw'].includes(id))); $('#p-ball-ui').hidden = t !== 'ball'; }
$('#p-task').onclick = e => { const b = e.target.closest('button'); if (!b || !plat) return; $$('#p-task button').forEach(x => x.classList.toggle('on', x === b)); plat.opts.task = b.dataset.t; plat.errLog = []; plat.trailK = 0; platSliders();
  toast({ ball: 'The plate tilts to roll the ball where you click', pose: 'Six sliders, six degrees of freedom: legs turn pink at the end of their stroke', dance: 'All six axes at once' }[b.dataset.t]); };
$('#p-pat').onclick = e => { const b = e.target.closest('button'); if (!b || !plat) return; $$('#p-pat button').forEach(x => x.classList.toggle('on', x === b)); plat.opts.pattern = b.dataset.p; plat.errLog = []; if (b.dataset.p === 'hold') plat.target = [0, 0]; };
$('#p-ff').onchange = e => { if (plat) { plat.opts.ff = e.target.checked; plat.errLog = []; } };
$('#p-sense').onclick = e => { const b = e.target.closest('button'); if (!b || !plat) return; $$('#p-sense button').forEach(x => x.classList.toggle('on', x === b)); plat.opts.sense = b.dataset.s; plat.resetSense(); plat.errLog = [];
  $('#p-noise-f').hidden = $('#p-sense-note').hidden = b.dataset.s === 'perfect';
  toast({ perfect: 'Perfect sensing: the controller knows exactly where the ball is', raw: 'Raw camera: noise goes straight to the motors, watch the plate shiver', kalman: 'Kalman filter: predicts the roll, trusts each frame only as much as it deserves' }[b.dataset.s]); };
$('#p-noise').oninput = () => { $('#p-noise-v').textContent = (+$('#p-noise').value * 1000).toFixed(1) + ' mm'; if (plat) { plat.opts.noise = +$('#p-noise').value; plat.errLog = []; plat.estLog = []; plat.tiltLog = []; } };
$('#p-flick').onclick = () => plat && plat.flick();
$('#p-wn').oninput = () => { $('#p-wn-v').textContent = (+$('#p-wn').value).toFixed(1) + ' rad/s'; if (plat) { plat.opts.wn = +$('#p-wn').value; plat.errLog = []; } };
$('#p-legs-phys').onchange = e => { if (plat) plat.opts.legsPhys = e.target.checked; };
$('#p-work').onchange = e => { if (!plat) return; plat.cloud.visible = e.target.checked; if (e.target.checked) { const w = plat.buildWorkspace(); toast(`Workspace at this orientation: ${w.n.toLocaleString()} of ${w.tot.toLocaleString()} grid points, ${w.vol.toFixed(1)} litres`); } };
$('#p-reset').onclick = () => { if (!plat) return; plat.reset(); for (const id of Object.keys(PSL)) { $('#p-' + id).value = 0; $('#p-' + id).oninput(); } };
function drawLegs(s) {
  const cv = $('#p-legs'), c = cv.getContext('2d'), W = cv.width, H = cv.height, rainbow = document.documentElement.dataset.theme === 'rainbow', bw = (W - 40) / 6, base = H - 26, top = 14;
  c.clearRect(0, 0, W, H); c.font = '500 18px "Martian Mono", monospace'; c.textAlign = 'center';
  for (let i = 0; i < 6; i++) {
    const e = Math.max(0, Math.min(1, s.ext[i])), ec = Math.max(0, Math.min(1, (s.Lc[i] - s.Lmin) / (s.Lmax - s.Lmin))), x = 20 + i * bw + bw * 0.2, w = bw * 0.6, at = e < 0.01 || e > 0.99;
    c.fillStyle = '#eef4fa'; c.beginPath(); c.roundRect(x, top, w, base - top, 6); c.fill();
    c.fillStyle = at ? '#ec4899' : rainbow ? `hsl(${190 + i * 25} 80% 60%)` : '#38bdf8'; c.beginPath(); c.roundRect(x, base - (base - top) * e, w, Math.max(2, (base - top) * e), 6); c.fill();
    c.strokeStyle = '#0f172a'; c.lineWidth = 2; c.beginPath(); const yc = base - (base - top) * ec; c.moveTo(x - 4, yc); c.lineTo(x + w + 4, yc); c.stroke();
    c.fillStyle = '#64748b'; c.fillText('L' + (i + 1), x + w / 2, H - 6);
  }
}
function platTele() {
  if (!plat) return; const s = plat.stats(), cell = (k, v, u = '', cls = '') => '<div class="' + cls + '"><small>' + k + '</small><b>' + v + '<i>' + u + '</i></b></div>'; drawLegs(s);
  const used = Math.max(...s.ext.map(e => Math.abs(e - 0.5) * 2));
  $('#p-tele').innerHTML = [cell('DOF', 6, ' · 6 legs'), cell('Stroke used', (used * 100).toFixed(0), '%', used > 0.98 ? 'bad' : ''), cell('Dexterity', s.dex.toFixed(2), ' σmin/σmax', s.dex < 0.1 ? 'bad' : ''),
    cell('Forward kin.', s.fkIt, ' Newton steps'), cell('FK residual', s.fkRes < 1e-12 ? '<1e-12' : s.fkRes.toExponential(0), ' m'),
    ...(s.task === 'ball' ? [cell('Ball error', s.err != null ? (s.err * 1000).toFixed(0) : '—', ' mm', s.err != null && s.err < 0.01 ? 'good' : ''), cell('Error RMS (10 s)', s.rms != null ? (s.rms * 1000).toFixed(0) : '—', ' mm'), cell('Settle after flick', s.settle != null ? s.settle.toFixed(2) : s.flicked ? '…' : '—', ' s'), cell('Ball dropped', s.falls, '×', s.falls ? 'bad' : ''), ...(s.sense !== 'perfect' ? [cell('Estimate error', s.estRms != null ? (s.estRms * 1000).toFixed(1) : '—', ' mm RMS'), cell('Plate jitter', s.jitter != null ? (s.jitter * 57.3).toFixed(0) : '—', ' °/s RMS', s.jitter != null && s.jitter * 57.3 > 200 ? 'bad' : '')] : [])] : []),
    ...(s.ws && plat.cloud.visible ? [cell('Workspace', s.ws.vol.toFixed(1), ' litres')] : [])].join('');
}
async function setArmView(v) {
  S.armView = v; if (S.mode === 'arm') history.replaceState(null, '', '#robot=' + v); $$('#arm-view button').forEach(b => b.classList.toggle('on', b.dataset.v === v));
  document.querySelector('section[data-for="arm"] h2').innerHTML = v === '3d' ? 'Arm <em>in 3D</em>' : 'Arm <em>configuration space</em>';
  status(v === '3d' ? 'Robots · 3D serial arm, damped least-squares IK with null-space avoidance' : 'Robots · 2-link manipulator in configuration space');
  $('#armcv').hidden = v !== '2d'; $('#snake3d').hidden = v !== 'snake'; $('#plat3d').hidden = v !== 'plat'; $('#biped3d').hidden = v !== 'biped'; $('#biped-ui').hidden = v !== 'biped'; $('#plat-ui').hidden = v !== 'plat'; $('#snake-ui').hidden = v !== 'snake'; $('#arm-torus').hidden = v !== '2d' || !$('#arm-torus-on').checked; $('#arm3l').hidden = v !== '3l'; $('#arm3l-ui').hidden = v !== '3l'; $('#arm3d').hidden = v !== '3d'; $('#quad3d').hidden = v !== 'quad'; $('#drone3d').hidden = v !== 'drone'; $('#drone-ui').hidden = v !== 'drone'; $('#arm2d-ui').hidden = v !== '2d'; $('#arm3d-ui').hidden = v !== '3d'; $('#quad-ui').hidden = v !== 'quad';
  if (v === '3l') {
    document.querySelector('section[data-for="arm"] h2').innerHTML = 'Arm <em>3 links, C-space cube</em>'; status('Robots · 3-link planar arm, A* in a 72³ configuration-space torus');
    if (!arm3l) { arm3lLoading = arm3lLoading || import('./arm3l.js').then(mod => { arm3l = new mod.Arm3L($('#arm3l'), { toast, change: () => arm3lTele() }); arm3lTele(); }); await arm3lLoading; }
    arm3l.resize(); return;
  }
  if (v === 'biped') {
    document.querySelector('section[data-for="arm"] h2').innerHTML = 'Biped <em>ZMP preview walking</em>'; status('Robots · 16-DOF biped, linear inverted pendulum, ZMP preview control (Kajita 2003)');
    if (!biped) { bipedLoading = bipedLoading || import('./biped3d.js').then(mod => { biped = new mod.Biped3D($('#biped3d'), { fell: () => toast('It fell: the ZMP hit the edge of the feet and the body kept going. Standing it back up…') }); }); await bipedLoading; }
    biped.resize(); return;
  }
  if (v === 'plat') {
    document.querySelector('section[data-for="arm"] h2').innerHTML = 'Platform <em>6-DOF parallel robot</em>'; status('Robots · Stewart platform, closed-form IK, Newton forward kinematics, ball on plate');
    if (!plat) { platLoading = platLoading || import('./stewart3d.js').then(mod => { plat = new mod.Stewart3D($('#plat3d'), { pattern: p => $$('#p-pat button').forEach(x => x.classList.toggle('on', x.dataset.p === p)) }); platSliders(); }); await platLoading; }
    plat.resize(); return;
  }
  if (v === 'snake') {
    document.querySelector('section[data-for="arm"] h2').innerHTML = 'Snake <em>serpenoid locomotion</em>'; status('Robots · 16-link snake, resistive-force friction, force balance solved each step');
    if (!snake) { snakeLoading = snakeLoading || import('./snake3d.js').then(mod => { snake = new mod.Snake3D($('#snake3d')); }); await snakeLoading; }
    snake.resize(); return;
  }
  if (v === 'quad') return setQuad();
  if (v === 'drone') return setDrone();
  if (v === '3d' && !arm3d) {
    $('#a3-cap').textContent = 'loading three.js…';
    arm3dLoading = arm3dLoading || import('./arm3d.js').then(mod => { arm3d = new mod.Arm3D($('#arm3d')); arm3d.setTask($('#a3-task').value); $('#a3-cap').textContent = 'click a sphere to move it · click the target to grab it back · orbit · scroll to zoom'; });
    await arm3dLoading;
  }
  if (arm3d) arm3d.resize();
}
$$('#arm-view button').forEach(b => b.onclick = () => setArmView(b.dataset.v));
// ── quadcopter ──
let drone = null, droneLoading = null;
async function setDrone() {
  document.querySelector('section[data-for="arm"] h2').innerHTML = 'Drone <em>cascaded flight control</em>';
  status('Robots · quadrotor rigid body, position PID → attitude PD → motor mixer');
  if (!drone) { droneLoading = droneLoading || import('./drone3d.js').then(mod => { drone = new mod.Drone3D($('#drone3d')); }); await droneLoading; }
  drone.resize();
}
$$('#d-task button').forEach(b => b.onclick = () => { $$('#d-task button').forEach(x => x.classList.toggle('on', x === b)); for (const id of ['#d-swarm-ui', '#d-swarm-ui2', '#d-swarm-ui3', '#d-swarm-ui4']) $(id).hidden = b.dataset.t !== 'swarm'; $('#d-race-ui').hidden = $('#d-race-hint').hidden = b.dataset.t !== 'race'; if (drone) { drone.setTask(b.dataset.t); if (b.dataset.t !== 'swarm' && drone.placeMode) $('#d-place').click(); } });
$$('#d-pace button').forEach(b => b.onclick = () => { $$('#d-pace button').forEach(x => x.classList.toggle('on', x === b)); if (drone) { drone.opts.pace = b.dataset.p; drone.reset(); } });
$('#d-course-reset').onclick = () => drone && drone.resetCourse();
$$('#d-form button').forEach(b => b.onclick = () => { $$('#d-form button').forEach(x => x.classList.toggle('on', x === b)); if (drone && drone.swarm) { drone.setFormation(b.dataset.f); drone.formT = 0; drone.formIdx = Math.max(0, ['ring', 'helix', 'sphere', 'wave', 'wall'].indexOf(b.dataset.f)); } });
$$('#d-n button').forEach(b => b.onclick = () => { $$('#d-n button').forEach(x => x.classList.toggle('on', x === b)); if (drone) { drone.opts.swarmN = +b.dataset.n; if (drone.opts.task === 'swarm') { drone.initSwarm(); drone.setFormation('ring'); } } });
const spell = () => { if (!drone || !drone.swarm) return; const t = $('#d-text').value.trim().toUpperCase().slice(0, 6); if (!t) return; $('#d-cycle').checked = false; drone.opts.cycle = false; if (!drone.setText(t)) toast('Nothing to draw'); };
$('#d-spell').onclick = spell; $('#d-text').onkeydown = e => { if (e.key === 'Enter') spell(); };
$('#d-cycle').onchange = () => { if (drone) drone.opts.cycle = $('#d-cycle').checked; };
$('#d-poles').onclick = () => { if (drone && drone.swarm) drone.scatterPoles(); };
$('#d-place').onclick = () => { if (!drone) return; drone.placeMode = !drone.placeMode; $('#d-place').classList.toggle('primary', drone.placeMode); $('#d-place').textContent = drone.placeMode ? 'Done placing' : 'Place poles'; drone.showKeepOut(drone.placeMode); if (drone.placeMode) toast('Click the floor to add a pole · click a pole to remove it · not inside the pink zones'); };
$('#drone3d').addEventListener('pointerup', () => setTimeout(() => { if (drone && drone.lastPlace) { const m = { slot: 'Too close to a formation slot', crowded: 'Too close to another pole', full: 'Up to 14 poles' }[drone.lastPlace]; if (m) toast(m); drone.lastPlace = null; } }, 0));
$('#d-nopoles').onclick = () => { if (drone) { drone.poles = null; drone.drawPoles(); } };
$('#d-pavoid').onchange = () => { if (drone) { drone.opts.poleAvoid = $('#d-pavoid').checked; drone.poleHits = 0; drone.poleClr = Infinity; } };
$('#d-assign').onchange = () => { if (drone) { drone.opts.assign = $('#d-assign').checked ? 'smart' : 'index'; drone.minSep = Infinity; } };
$('#d-speed').oninput = () => { $('#d-speed-v').textContent = (+$('#d-speed').value).toFixed(2); if (drone) { drone.opts.speed = +$('#d-speed').value; drone.reset(); } };
for (const [id, k] of [['#d-wind', 'wind'], ['#d-int', 'integral'], ['#d-ff', 'ff'], ['#d-trail', 'trail'], ['#d-vec', 'vectors']]) $(id).onchange = () => { if (drone) { drone.opts[k] = $(id).checked; drone.errs = []; drone.maxErr = 0; } };
$('#d-reset').onclick = () => drone && drone.reset();
$$('#d-ctrl button').forEach(b => b.onclick = () => { $$('#d-ctrl button').forEach(x => x.classList.toggle('on', x === b)); $('#d-K-wrap').hidden = b.dataset.c !== 'lqr'; $('#d-bw').closest('label').classList.toggle('dim', b.dataset.c === 'lqr'); if (drone) { drone.opts.ctrl = b.dataset.c; drone.ei.set(0, 0, 0); drone.errs = []; drone.maxErr = 0; } });
$('#d-payload').onchange = () => { if (drone) { drone.opts.payload = $('#d-payload').checked; drone.errs = []; drone.maxErr = 0; } };
function drawK(K) {
  const cv = $('#d-K'), c = cv.getContext('2d'), W = cv.width, H = cv.height, cols = 15, rows = 4, x0 = 30, y0 = 4, cw = (W - x0 - 4) / cols, ch = (H - y0 - 16) / rows;
  c.clearRect(0, 0, W, H); const mx = Math.max(...K.flat().map(Math.abs));
  for (let i = 0; i < rows; i++) for (let j = 0; j < cols; j++) { const v = K[i][j], f = v === 0 ? 0 : Math.max(0, 1 + Math.log10(Math.abs(v) / mx) / 4);
    c.fillStyle = v >= 0 ? `rgba(236,72,153,${f})` : `rgba(14,165,233,${f})`; c.fillRect(x0 + j * cw + 1, y0 + i * ch + 1, cw - 2, ch - 2); }
  c.fillStyle = '#7b8aa0'; c.font = '500 9px "Martian Mono", monospace'; c.textAlign = 'right'; ['T', 'τx', 'τy', 'τz'].forEach((n, i) => c.fillText(n, x0 - 4, y0 + (i + 0.65) * ch));
  c.textAlign = 'center'; ['pos', 'vel', 'tilt', 'rate', '∫pos'].forEach((n, k) => c.fillText(n, x0 + (k * 3 + 1.5) * cw, H - 3));
}
$('#d-bw').oninput = () => { $('#d-bw-v').textContent = (+$('#d-bw').value).toFixed(2).replace(/0$/, '') + ' rad/s'; if (drone) { drone.opts.bw = +$('#d-bw').value; drone.errs = []; drone.maxErr = 0; } };
function droneTele() {
  const s = drone.stats(), cell = (k, v, u = '', cls = '') => `<div class="${cls}"><small>${k}</small><b>${v}<i>${u}</i></b></div>`;
  if (s.swarm) {
    const w = s.swarm; $$('#d-form button').forEach(x => x.classList.toggle('on', x.dataset.f === w.formation));
    $('#d-tele').innerHTML = [cell('Drones', w.n), cell('Formation', w.formation === 'text' ? `“${w.text}”` : w.formation), cell('Slot spacing', w.gap != null ? (w.gap * 100).toFixed(0) : '—', ' cm'), cell('Transitions', w.transitions),
      cell('Closest pair now', (w.minSepNow * 100).toFixed(0), ' cm', w.minSepNow > 0.3 ? 'good' : 'bad'), cell('Closest ever', Number.isFinite(w.minSep) ? (w.minSep * 100).toFixed(0) : '—', ' cm', w.minSep > 0.3 ? 'good' : 'bad'), ...(w.poles ? [cell('Pole clearance', Number.isFinite(w.poleClr) ? (w.poleClr * 100).toFixed(0) : '—', ' cm', w.poleClr > 0 ? 'good' : 'bad'), cell('Pole hits', w.poleHits, '', w.poleHits ? 'bad' : 'good')] : []),
      cell('Mean slot error', (s.err * 100).toFixed(1), ' cm'), cell('Planned travel', w.planLen.toFixed(1), ' m'), cell('In index order', w.naiveLen.toFixed(1), ' m'), cell('Wind', s.wind.toFixed(1), ' m/s')].join('');
  } else
  $('#d-tele').innerHTML = [
    cell('Tracking error', (s.err * 100).toFixed(1), ' cm', s.err < 0.1 ? 'good' : 'bad'), cell('RMS (10 s)', (s.rms * 100).toFixed(1), ' cm'), cell('Worst', (s.maxErr * 100).toFixed(1), ' cm'),
    cell('Tilt', (s.tilt * 180 / Math.PI).toFixed(1), '°'), cell('Thrust / weight', s.tw.toFixed(2)), cell('Motors at limit', (s.sat * 100).toFixed(1), '%', s.sat > 0.05 ? 'bad' : ''),
    cell('Speed', s.speed.toFixed(2), ' m/s'), cell('Wind', s.wind.toFixed(1), ' m/s'),
    ...(s.lqr ? [cell('Gain solve', s.lqr.ms.toFixed(0), ' ms'), cell('Closed-loop ρ', s.lqr.rho.toFixed(4), '', s.lqr.rho < 1 ? 'good' : 'bad')] : []),
    ...(s.task === 'race' ? [cell('Rings', s.hits, ` hit · ${s.misses} missed`, s.misses ? 'bad' : 'good'), cell('Lap time', (s.pace === 'planned' && s.prof ? s.prof.lap : drone.rings.length / (drone.opts.speed * 0.55)).toFixed(2), ' s'), cell('Laps', s.laps),
      ...(s.lapSpeed ? [cell('Track speed', s.lapSpeed.lo.toFixed(2) + '–' + s.lapSpeed.hi.toFixed(2), ' m/s')] : []), ...(s.prof ? [cell('Course', s.prof.len.toFixed(1), ' m')] : [])] : []),
  ].join('');
  if (s.lqr && !$('#d-K-wrap').hidden && drone._kDrawn !== s.lqr.K) { drawK(s.lqr.K); drone._kDrawn = s.lqr.K; }
  const cv = $('#d-motors'), c = cv.getContext('2d'), W = cv.width, Hh = cv.height - 16, rainbow = document.documentElement.dataset.theme === 'rainbow';
  c.clearRect(0, 0, W, cv.height); const bw = (W - 40) / 4, hov = 0.5 * 9.81 / 4 / s.fmax;
  c.strokeStyle = '#dbe5f0'; c.strokeRect(10.5, 4.5, W - 21, Hh - 4);
  s.f.forEach((f, i) => { const x = 20 + i * bw, hgt = (Hh - 8) * Math.min(1, f / s.fmax);
    c.fillStyle = rainbow ? `hsl(${[190, 262, 318, 150][i]} 80% 55%)` : (i < 2 ? '#38bdf8' : '#ec4899'); c.beginPath(); c.roundRect(x + bw * 0.15, Hh - hgt, bw * 0.7, Math.max(1, hgt), 3); c.fill(); });
  c.setLineDash([4, 3]); c.strokeStyle = '#64748b'; c.beginPath(); const yh = Hh - (Hh - 8) * hov; c.moveTo(12, yh); c.lineTo(W - 12, yh); c.stroke(); c.setLineDash([]);
  c.fillStyle = '#7b8aa0'; c.font = '500 11px "Martian Mono", monospace'; c.textAlign = 'center'; ['front', 'back', 'left', 'right'].forEach((n, i) => c.fillText(n, 20 + (i + 0.5) * bw, cv.height - 3));
}
// ── 12-DOF quadruped ──
let quad = null, quadLoading = null;
async function setQuad() {
  walkerTitle();
  status('Robots · 12-DOF quadruped: gait phases, closed-form leg IK, support polygon');
  if (!quad) { quadLoading = quadLoading || import('./quad3d.js').then(mod => { quad = new mod.Quad3D($('#quad3d')); }); await quadLoading; }
  quad.resize();
}
const qset = (id, key, fmt) => { $(id).oninput = () => { $(id + '-v').textContent = fmt(+$(id).value); if (quad) quad.opts[key] = +$(id).value; }; };
qset('#q-v', 'v', x => x.toFixed(2) + ' m/s'); qset('#q-w', 'w', x => x.toFixed(2) + ' rad/s'); qset('#q-lift', 'lift', x => Math.round(x * 100) + ' cm');
$('#q-gait').addEventListener('click', e => { const b = e.target.closest('button'); if (!b) return; $$('#q-gait button').forEach(x => x.classList.toggle('on', x === b)); if (quad) { quad.opts.gait = b.dataset.g; quad.minMargin = Infinity; quad.statT = quad.allT = 0; } });
const QUAD_GAITS = [['walk', 'Walk'], ['trot', 'Trot'], ['pace', 'Pace'], ['bound', 'Bound']], HEX_G = [['tripod', 'Tripod'], ['ripple', 'Ripple'], ['wave', 'Wave']];
const walkerTitle = () => { if (S.armView === 'quad') document.querySelector('section[data-for="arm"] h2').innerHTML = quad && quad.type === 'hex' ? 'Hexapod <em>18 joints, 3 gaits</em>' : 'Walker <em>12 joints, 4 gaits</em>'; };
$$('#q-type button').forEach(b => b.onclick = () => { if (!quad) return; $$('#q-type button').forEach(x => x.classList.toggle('on', x === b)); quad.setType(b.dataset.t);
  const G = b.dataset.t === 'hex' ? HEX_G : QUAD_GAITS; $('#q-gait').innerHTML = G.map(([k, n]) => '<button data-g="' + k + '"' + (k === quad.opts.gait ? ' class="on"' : '') + '>' + n + '</button>').join('');
  $('#q-sway').closest('label').classList.toggle('dim', b.dataset.t === 'hex'); $('#q-hexnote').hidden = b.dataset.t !== 'hex'; walkerTitle(); });
$$('#q-terrain button').forEach(b => b.onclick = () => { $$('#q-terrain button').forEach(x => x.classList.toggle('on', x === b)); if (quad) quad.setTerrain(b.dataset.t); });
let qSeed = 1;
$('#q-place').onclick = () => { if (!quad) return; quad.placeMode = !quad.placeMode; $('#q-place').classList.toggle('primary', quad.placeMode); $('#q-place').textContent = quad.placeMode ? 'Done placing' : 'Place pillars'; $('#quad-cap') && ($('#quad-cap').textContent = quad.placeMode ? 'click the ground to add a pillar · click a pillar to remove it · drag to orbit' : 'click the ground to send it there · shift-click adds waypoints · drag to orbit'); };
$('#q-pillars').onclick = () => { if (quad) quad.scatter(qSeed++); };
$('#q-avoid').onchange = () => { if (quad) { quad.opts.avoid = $('#q-avoid').checked; quad.path = null; quad.minClr = Infinity; } };
$('#q-patrol').onchange = () => { if (quad) quad.opts.patrol = $('#q-patrol').checked; };
$('#q-clear').onclick = () => quad && quad.clearGoals();
$('#q-poly').onchange = () => { if (quad) quad.opts.poly = $('#q-poly').checked; };
$('#q-prints').onchange = () => { if (quad) quad.opts.prints = $('#q-prints').checked; };
$('#q-reset').onclick = () => quad && quad.reset();
$('#q-tilt').onchange = () => { if (quad) quad.opts.tilt = $('#q-tilt').checked; };
$('#q-sway').onchange = () => { if (quad) { quad.opts.sway = $('#q-sway').checked; quad.minMargin = Infinity; quad.statT = quad.allT = 0; } };
function quadTele() {
  const s = quad.stats(), cell = (k, v, u = '', cls = '') => `<div class="${cls}"><small>${k}</small><b>${v}<i>${u}</i></b></div>`;
  $('#q-tele').innerHTML = [
    cell('Gait', s.gait), cell('Stride', s.freq.toFixed(2), ' Hz'), cell('Duty', Math.round(s.duty * 100), '%'),
    cell('Feet down', s.n, ' / ' + s.nLegs),
    cell('Stability', s.margin != null ? (s.margin * 100).toFixed(1) : 'dynamic', s.margin != null ? 'cm' : '', s.margin != null && s.margin > 0 ? 'good' : 'bad'),
    cell('Statically stable', s.staticShare != null ? Math.round(s.staticShare * 100) : '—', '% of time', s.staticShare > 0.95 ? 'good' : ''),
    cell('Driving', s.nav ? (s.goals ? 'auto' : 'arrived') : 'sliders', '', s.nav ? 'good' : ''),
    ...(s.goalDist != null ? [cell('Next goal', s.goalDist.toFixed(2), ' m')] : []),
    cell('Reached', s.arrived, s.goals ? ` · ${s.goals} left` : ''),
    ...(s.pillars ? [cell('Pillar clearance', s.minClr != null ? (s.minClr * 100).toFixed(1) : '—', s.minClr != null ? ' cm' : '', s.minClr == null ? '' : s.minClr > 0 ? 'good' : 'bad')] : []),
    ...(s.plan ? [s.plan.ok ? cell('Route', s.plan.len.toFixed(2), ` m · ${Math.round(s.plan.ms)}ms`) : cell('Route', s.plan.why, '', 'bad')] : []),
    cell('Distance', s.dist.toFixed(1), 'm'),
    cell('Terrain', s.terrain), cell('Pitch / roll', `${s.pitch.toFixed(0)}/${s.roll.toFixed(0)}`, '°'), cell('Toe scuffs', s.scuffs, '', s.scuffs ? 'bad' : 'good'), ...(s.pillars ? [cell('Pillar bumps', s.bumps, '', s.bumps ? 'bad' : 'good')] : []),
    cell('Legs in reach', s.reach ? 'yes' : 'overstretched', '', s.reach ? 'good' : 'bad'),
  ].join('');
  const cv = $("#q-joints"), c = cv.getContext("2d"), W = cv.width, Hh = cv.height, mid = (Hh - 14) / 2, bw = (W - 20) / s.q.length, rainbow = document.documentElement.dataset.theme === 'rainbow';
  c.clearRect(0, 0, W, Hh); c.strokeStyle = '#dbe5f0'; c.beginPath(); c.moveTo(10, mid); c.lineTo(W - 10, mid); c.stroke();
  s.q.forEach((q, i) => { const leg = (i / 3) | 0, f = Math.max(-1, Math.min(1, q / 2.2)), x = 10 + i * bw + bw * 0.15, w = bw * 0.6, hh = f * (mid - 36);
    c.fillStyle = rainbow ? `hsl(${(s.nLegs === 6 ? [190, 226, 262, 290, 318, 150] : [190, 262, 318, 150])[leg]} 80% ${50 + (i % 3) * 8}%)` : `hsl(${198 + leg * 6} 85% ${42 + (i % 3) * 10}%)`;
    c.beginPath(); c.roundRect(x, hh > 0 ? mid - hh : mid, w, Math.max(1.5, Math.abs(hh)), 3); c.fill(); });
  c.fillStyle = '#7b8aa0'; c.font = '500 11px "Martian Mono", monospace'; c.textAlign = 'center'; (s.nLegs === 6 ? ['FL', 'FR', 'ML', 'MR', 'HL', 'HR'] : ['FL', 'FR', 'HL', 'HR']).forEach((n, k) => c.fillText(n, 10 + (k * 3 + 1.5) * bw, Hh - 4));
}
const a3 = f => () => arm3d && f(arm3d);
$('#a3-robot').onchange = a3(A => { A.setRobot($('#a3-robot').value); A.setTask($('#a3-task').value); });
$('#a3-dyn').onchange = a3(A => { A.opts.dyn = $('#a3-dyn').value; A.qa = null; A.lagLog = []; $('#a3-tau-wrap').hidden = A.opts.dyn === 'off';
  toast({ off: 'Kinematic: joints jump exactly to the IK answer', pd: 'PD only: watch the arm sag under its own weight', pdg: 'PD + gravity compensation: the sag disappears', ct: 'Computed torque: gravity, Coriolis and the desired acceleration all cancelled' }[A.opts.dyn]); });
function drawTau(d) {
  const cv = $('#a3-tau'), c = cv.getContext('2d'), W = cv.width, H = cv.height, n = d.tau.length, bw = (W - 24) / n, mid = (H + 30) / 2, rainbow = document.documentElement.dataset.theme === 'rainbow';
  c.clearRect(0, 0, W, H); c.strokeStyle = '#dbe5f0'; c.beginPath(); c.moveTo(12, mid + 0.5); c.lineTo(W - 12, mid + 0.5); c.stroke();
  // bars are scaled to the busiest joint (torques are usually a small share of the limits); the text gives that share
  let top = 0; for (let i = 0; i < n; i++) top = Math.max(top, Math.abs(d.tau[i] / d.tmax[i])); const sc = Math.max(0.05, top);
  c.fillStyle = '#64748b'; c.font = '500 20px "Martian Mono", monospace'; c.textAlign = 'left'; c.fillText(`busiest joint: ${(top * 100).toFixed(0)}% of its torque limit`, 14, 22);
  for (let i = 0; i < n; i++) { const r0 = d.tau[i] / d.tmax[i], f = Math.max(-1, Math.min(1, r0 / sc)), at = Math.abs(r0) > 0.995, x = 12 + i * bw + bw * 0.15, hh = f * (mid - 8);
    c.fillStyle = at ? '#ec4899' : rainbow ? `hsl(${190 + i / n * 140} 80% 58%)` : '#38bdf8'; c.beginPath(); c.roundRect(x, hh > 0 ? mid - hh : mid, bw * 0.7, Math.max(1, Math.abs(hh)), 3); c.fill(); }
}
$('#a3-vmax').oninput = a3(A => { const v = +$('#a3-vmax').value; A.opts.vmax = v; $('#a3-vmax-v').textContent = v ? v.toFixed(1) : 'off'; A.trackErr = []; });
$('#a3-shape').onchange = a3(A => A.setShape($('#a3-shape').value));
$('#a3-task').onchange = a3(A => { $('#a3-shape-f').hidden = $('#a3-task').value !== 'eight'; A.setTask($('#a3-task').value); a3cap(); if ($('#a3-task').value === 'plan') A.planMotion('random'); });
const toPlan = A => { if ($('#a3-task').value !== 'plan') { $('#a3-task').value = 'plan'; A.setTask('plan'); a3cap(); } };
const a3cap = () => { $('#a3-cap').textContent = $('#a3-task').value === 'plan' ? 'drag the pink goal (replans on release) · click the blue marker to move the start · click a sphere to move it' : 'click a sphere to move it · click the target to grab it back · orbit · scroll to zoom'; };
$('#a3-plan').onclick = a3(A => { toPlan(A); A.planMotion('target'); });
$('#a3-rand').onclick = a3(A => { toPlan(A); A.planMotion('random'); });
$('#a3-avoid').onchange = a3(A => { A.opts.avoid = $('#a3-avoid').checked; });
$('#a3-down').onchange = a3(A => { A.opts.down = $('#a3-down').checked; if (A.opts.down) toast(`Orientation adds 3 rows to the Jacobian: ${A.n} joints − 6 = ${Math.max(0, A.n - 6)} spare. The bubble is where hand-down is reachable: the last ${A.reach.hang.toFixed(2)} m hangs straight down, leaving ${A.reach.arm.toFixed(2)} m of reach`); });
$('#a3-ell').onchange = a3(A => { A.opts.ellipsoid = $('#a3-ell').checked; });
$('#a3-trail').onchange = a3(A => { A.opts.trail = $('#a3-trail').checked; A.trailK = 0; });
$('#a3-cloud').onchange = a3(A => { A.opts.cloud = $('#a3-cloud').checked; if (A.cloud) { A.scene.remove(A.cloud); A.cloud = null; } if (A.opts.cloud) A.buildCloud(); });
$('#a3-obs').onclick = a3(A => A.newObstacles());
const a3sel = () => { const k = arm3d ? arm3d.selected() : -1; $('#a3-size-f').classList.toggle('dim', k < 0); if (k >= 0) { $('#a3-size').value = arm3d.obs[k].r; $('#a3-size-v').textContent = Math.round(arm3d.obs[k].r * 100); } };
$('#a3-add').onclick = a3(A => { if (!A.addObstacle(+$('#a3-size').value)) toast(A.obs.length >= 12 ? 'Up to 12 spheres' : 'No free spot for a sphere that size'); a3sel(); });
$('#a3-del').onclick = a3(A => { if (!A.removeObstacle()) toast('Click a sphere first'); a3sel(); });
$('#a3-clear').onclick = a3(A => { A.clearObstacles(); a3sel(); });
$('#a3-size').oninput = a3(A => { $('#a3-size-v').textContent = Math.round($('#a3-size').value * 100); A.resizeObstacle(+$('#a3-size').value); });
$('#arm3d').addEventListener('pointerup', () => setTimeout(a3sel, 0));
addEventListener('keydown', e => { if ((e.key === 'Delete' || e.key === 'Backspace') && arm3d && S.mode === 'arm' && S.armView === '3d' && !/INPUT|TEXTAREA|SELECT/.test(document.activeElement?.tagName) && arm3d.removeObstacle()) { e.preventDefault(); a3sel(); } });
$('#a3-reset').onclick = a3(A => { A.setRobot(A.robot); A.setTask($('#a3-task').value); });
function arm3dTele() {
  const s = arm3d.stats(); if (s.dyn && s.dyn.tau) drawTau(s.dyn); const _u = 0, cell = (k, v, u = '', cls = '') => `<div class="${cls}"><small>${k}</small><b>${v}<i>${u}</i></b></div>`;
  $('#a3-tele').innerHTML = [
    cell('Joints', s.n, ' DOF'), cell('Redundant', Math.max(0, s.n - (s.ori != null ? 6 : 3)), ' spare'),
    cell('Hand error', s.err != null ? (s.err * 1000).toFixed(1) : '—', 'mm', s.err != null && s.err < 0.005 ? 'good' : ''),
    cell('Manipulability', s.manip != null ? s.manip.toFixed(3) : '—', '', s.manip != null && s.manip < 0.005 ? 'bad' : ''),
    cell('Clearance', s.clr != null && isFinite(s.clr) ? (s.clr * 100).toFixed(1) : '—', 'cm', s.clr != null && s.clr < 0.01 ? 'bad' : 'good'),
    cell('IK step', s.ms != null ? s.ms.toFixed(2) : '—', 'ms'),
    ...(s.ori != null ? [cell('Hand tilt', (s.ori * 180 / Math.PI).toFixed(1), '°', s.ori < 0.05 ? 'good' : 'bad')] : []),
    ...(s.ori != null ? [cell('Hand-down reach', s.out ? 'target outside' : 'inside', s.out ? '' : ` ${s.reach.arm.toFixed(2)} m`, s.out ? 'bad' : 'good')] : []),
    ...($('#a3-task').value === 'reach' ? [cell('Reached', s.reached)] : []),
    ...(s.dyn ? [cell('Hand lag', (s.dyn.lag * 1000).toFixed(1), ' mm', s.dyn.lag < 0.01 ? 'good' : s.dyn.lag > 0.04 ? 'bad' : ''), ...(s.dyn.lagRms != null ? [cell('Lag RMS', (s.dyn.lagRms * 1000).toFixed(1), ' mm')] : []), cell('Peak torque', s.dyn.tauPeak.toFixed(0), ' N·m'), cell('Motors at limit', (s.dyn.sat * 100).toFixed(0), '%', s.dyn.sat > 0.05 ? 'bad' : '')] : []),
    ...($('#a3-task').value === 'eight' && s.track && !s.dyn ? [cell('Tracking RMS', (s.track.rms * 1000).toFixed(1), ' mm', s.track.rms < 0.005 ? 'good' : s.track.rms > 0.02 ? 'bad' : ''), cell('Worst', (s.track.max * 1000).toFixed(1), ' mm'), cell('Joints at speed limit', s.vmax ? Math.round(s.sat * 100) : '—', s.vmax ? '%' : '')] : []),
    ...($('#a3-task').value === 'pick' && s.pick ? [cell('Stage', s.pick.stage), cell('Cubes placed', s.pick.placed, '', 'good'), cell('Cycle time', s.pick.cycle ? s.pick.cycle.toFixed(1) : '—', ' s'), cell('Planning', s.pick.planMs.toFixed(0), ' ms total'), cell('Collision frames', s.pick.coll, '', s.pick.coll ? 'bad' : 'good'), cell('Retries', s.pick.fails, '', s.pick.fails ? '' : 'good')] : []),
    ...($('#a3-task').value === 'plan' && s.plan ? (s.plan.msg && !s.plan.nodes ? [cell('Planner', s.plan.msg, '', 'bad')] : [cell('Tree nodes', s.plan.nodes.toLocaleString()), cell('Plan time', s.plan.ms.toFixed(0), 'ms'), cell('Joint path', s.plan.ok ? `${s.plan.raw.toFixed(1)} → ${s.plan.len.toFixed(1)}` : 'failed', s.plan.ok ? ' rad' : '', s.plan.ok ? 'good' : 'bad'), cell('Straight move', s.plan.straightBlocked ? 'collides' : 'clear', '', s.plan.straightBlocked ? 'bad' : '')]) : []),
  ].join('');
  const cv = $('#a3-joints'), c = cv.getContext('2d'), W = cv.width, H = cv.height, n = s.q.length, bw = (W - 20) / n, mid = H / 2, rainbow = document.documentElement.dataset.theme === 'rainbow';
  c.clearRect(0, 0, W, H); c.strokeStyle = '#dbe5f0'; c.beginPath(); c.moveTo(10, mid); c.lineTo(W - 10, mid); c.stroke();
  s.q.forEach((q, i) => {
    const f = q / 2.6, x = 10 + i * bw + bw * 0.18, w = bw * 0.64, h = f * (mid - 8);
    c.fillStyle = rainbow ? `hsl(${(200 + i / n * 340) % 360} 85% 58%)` : Math.abs(f) > 0.9 ? '#d946ef' : `hsl(${200 + 12 * Math.sin(i)} 85% ${48 + 10 * (i % 2)}%)`;
    c.beginPath(); c.roundRect(x, h > 0 ? mid - h : mid, w, Math.max(1.5, Math.abs(h)), 3); c.fill();
  });
}
$('#arm-plan').onclick = () => { armLab.seed = (armLab.seed || 0) + 1; armLab.plan(); };
$('#arm-method').onchange = e => { armLab.method = e.target.value; armLab.plan(); if (e.target.value === 'safe') toast('Safest motion: A* where every step costs 1 + 6 / clearance, so the arm keeps its distance from collisions at the price of more joint travel'); if (e.target.value === 'line') toast(armLab.stats.ok ? (armLab.stats.msg ? 'Straight line: ' + armLab.stats.msg : 'The hand moves in a straight line, and the joints trace a curve in C-space') : 'Straight line failed: ' + armLab.stats.msg); };
let torus = null;
$('#arm-torus-on').onchange = async e => {
  if (e.target.checked && !torus) { const mod = await import('./torus.js'); torus = new mod.TorusView($('#arm-torus'), armLab, ARM.N); }
  $('#arm-torus').hidden = !e.target.checked || S.armView !== '2d';
};
$('#arm-smooth').onchange = e => { armLab.smooth = e.target.checked; armLab.plan(); };
$('#arm-edit').onclick = () => { armLab.editMode = !armLab.editMode; $('#arm-edit').classList.toggle('primary', armLab.editMode); $('#arm-edit').textContent = armLab.editMode ? 'Done editing' : 'Edit discs'; if (armLab.editMode) toast('Click to add a disc · drag to move · double-click to delete · scroll to resize'); };
$('#arm-clear').onclick = () => armLab.clearDiscs();
$('#arm-rand').onclick = () => armLab.randomize(Math.floor(Math.random() * 1e6));
$('#arm-swap').onclick = () => { [armLab.start, armLab.goal] = [armLab.goal, armLab.start]; armLab.cur = armLab.start.slice(); armLab.plan(); };
armLab.plan();

// ── helpers ──────────────────────────────────────────────────────
function setBtn(sel, text, running) { const b = $(sel); b.innerHTML = `${text} <kbd>Space</kbd>`; b.classList.toggle('running', running); }
let toastT; function toast(msg) { const t = $('#toast'); t.textContent = msg; t.classList.add('show'); clearTimeout(toastT); toastT = setTimeout(() => t.classList.remove('show'), 2400); }
function status(msg) { $('#tb-status').textContent = msg; }
function escapeHtml(s) { return String(s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]); }
const TOUCH = matchMedia('(max-width: 700px), (pointer: coarse)');
function hud(chips) {
  const html = chips.filter(([t]) => t).map(([t, c]) => `<span class="chip ${c || ''}">${TOUCH.matches ? t.replace(/^press space to start (the )?/, 'tap Start: ').replace(/^press space/, 'tap Start') : t}</span>`).join('');
  if (html !== hud.last) { hud.last = html; $('#hud').innerHTML = html; } // called every frame: only touch the DOM on change
}

// ── frame loop ───────────────────────────────────────────────────
let lastT = performance.now(), teleT = 0;
function frame(now) {
  const dt = Math.min(0.05, (now - lastT) / 1000); lastT = now;
  if (S.mode !== 'bench') {
    if (sheet.dirty) sheet.drawStatic(S.world.grid, { inflated: S.showInflate ? S.inflated : null });
    if (S.mode === 'drive' && S.driving && S.race) {
      const steps = Math.round(+$('#drive-speed').value * 2);
      const poses = $('#drive-interact').checked ? S.race.filter(r => !r.m.done).map(r => r.m.pose) : [];
      for (let i = 0; i < steps; i++) for (const r of S.race) { if (r.m.done) continue; r.m.others = poses; r.m.step(1 / 120); }
      if (S.race.every(r => r.m.done)) { S.driving = false; setBtn('#drive-go', 'Race again', false); renderRaceboard(); const w = [...S.race].filter(r => r.m.summary().reached).sort((a, b) => a.m.t - b.m.t)[0]; toast(w ? `${w.p.name} wins in ${w.m.t.toFixed(1)} s` : 'Nobody finished'); }
    } else if (S.mode === 'drive' && S.driving && S.mission) {
      const steps = Math.round(+$('#drive-speed').value * 2);
      for (let i = 0; i < steps && !S.mission.done; i++) { const px = S.mission.pose.x, py = S.mission.pose.y; S.mission.step(1 / 120, $('#drive-record').checked && i % 4 === 0); S.mission.lastV = Math.hypot(S.mission.pose.x - px, S.mission.pose.y - py) * 120; }
      if (S.mission.done) { S.driving = false; setBtn('#drive-go', 'Run again', false); toast(S.mission.failed ? 'Mission timed out' : `Arrived in ${S.mission.t.toFixed(1)} s · ${S.mission.replans} replans`); }
    }
    if (S.mode === 'slam' && S.slamming && S.slam) {
      const steps = +$('#slam-speed').value;
      for (let i = 0; i < steps && !S.slam.done; i++) S.slam.step(1 / 20);
      if (S.slam.done) { S.slamming = false; setBtn('#slam-go', 'Explore again', false); toast(`Map complete · ${(S.slam.coverage() * 100).toFixed(0)}% explored · ATE ${(S.slam.ate() * CELL_M).toFixed(2)} m`); }
    }
    if (S.mode === 'fleet' && S.life && S.life.running) {
      S.life.acc += dt * +$('#fleet-speed').value * 1.2; let n = 0;
      while (S.life.acc >= 1 && n++ < 4) { S.life.acc -= 1; S.life.sim.step(); }
      if (S.life.acc > 1) S.life.acc = 1;
      if (n) lifeTele();
    }
    if (S.mode === 'fleet' && S.fleet && S.fleet.playing) {
      const F = S.fleet, r = F[F.show], T = r && r.ok ? Math.max(...r.paths.map(p => p.length - 1)) : 0;
      F.t = Math.min(T, F.t + dt * +$('#fleet-speed').value * 1.2);
      if (F.t >= T) { F.playing = false; setBtn('#fleet-go', 'Replay', false); }
    }
    if (S.mode === 'cover' && S.covRunning && S.cov) { const k = +$('#cover-speed').value, n = Math.ceil(k / 3); for (let i = 0; i < n && !S.cov.done; i++) S.cov.step((k / 60) / n); if (S.cov.done) coverFinished(); }
    if (S.mode === 'loc' && S.locRunning && S.loc) { const k = +$('#loc-speed').value; for (let i = 0; i < k * 2; i++) S.loc.step(1 / 40); }
    if ((S.mode === 'plan' || S.mode === 'code') && S.anim) stepAnim();
    stepSBS();
    if (S.mode === 'arm' && S.armView === '3l' && arm3l) arm3l.frame(1 / 60);
    if (S.mode === 'arm' && S.armView === 'biped' && biped) { biped.frame(1 / 60); if (now - (S.bT || 0) > 150) { S.bT = now; bipedTele(); } }
    if (S.mode === 'arm' && S.armView === 'plat' && plat) { plat.frame(1 / 60); if (now - (S.pT || 0) > 150) { S.pT = now; platTele(); } }
    if (S.mode === 'arm' && S.armView === 'snake' && snake) { snake.frame(1 / 60); if (now - (S.sT || 0) > 150) { S.sT = now; snakeTele(); } }
    if (S.mode === 'arm') { if (S.armView === 'drone') { if (drone) { drone.frame(1 / 60); if (now - (S.dT || 0) > 150) { S.dT = now; droneTele(); } } } else if (S.armView === 'quad') { if (quad) { quad.frame(Math.min(0.05, 1 / 60)); if (now - (S.qT || 0) > 150) { S.qT = now; quadTele(); } } } else if (S.armView === '3d') { if (arm3d) { arm3d.frame(1 / 60); if (now - (S.a3T || 0) > 150) { S.a3T = now; arm3dTele(); } } } else { armLab.tick(1 / 60); armLab.draw(); if (torus && !$('#arm-torus').hidden) { torus.place(armLab.L.cs); torus.frame(); } } } else { draw(); draw3d(); }
    if (S.mode === 'drive' && now - (S.camT || 0) > 40) { S.camT = now; drawCamera(); }
    if (now - teleT > 120) { teleT = now; if (S.mode === 'drive') { updateDriveTele(); drawScope(); renderRaceboard(); syncScrub(); } if (S.mode === 'slam') { updateSlamTele(); drawScope(); } if (S.mode === 'loc') { updateLocTele(); drawLocChart(); } if (S.mode === 'cover') { updateCoverTele(); drawCoverChart(); } }
  }
  requestAnimationFrame(frame);
}

function drawValueMap(c, r) {
  // V(s) heat (magenta = high value / close to goal in learned terms) + policy arrows
  const g = S.world.grid, W = g.w, v = r.values; let lo = Infinity, hi = -Infinity;
  for (let i = 0; i < v.length; i++) if (!isNaN(v[i])) { lo = Math.min(lo, v[i]); hi = Math.max(hi, v[i]); }
  const cp = sheet.cp; c.save();
  for (let i = 0; i < v.length; i++) {
    if (isNaN(v[i])) continue; const f = (v[i] - lo) / (hi - lo || 1);
    c.fillStyle = `rgba(184,50,128,${(0.06 + f * 0.42).toFixed(3)})`; c.fillRect(sheet.X(i % W), sheet.Y((i / W) | 0), cp, cp);
  }
  const D = [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]];
  if (cp >= 7) { c.strokeStyle = 'rgba(27,36,48,0.45)'; c.lineWidth = 0.9; c.beginPath();
    for (let y = 1; y < g.h; y += 2) for (let x = 1; x < W; x += 2) { const a = r.policy[y * W + x]; if (a < 0) continue; const [dx, dy] = D[a], n = Math.hypot(dx, dy), cx = sheet.X(x + 0.5), cy = sheet.Y(y + 0.5), L = cp * 0.7;
      const ex = cx + dx / n * L, ey = cy + dy / n * L; c.moveTo(cx - dx / n * L * 0.3, cy - dy / n * L * 0.3); c.lineTo(ex, ey); const ang = Math.atan2(dy, dx); c.moveTo(ex, ey); c.lineTo(ex - Math.cos(ang - 0.5) * 3, ey - Math.sin(ang - 0.5) * 3); c.moveTo(ex, ey); c.lineTo(ex - Math.cos(ang + 0.5) * 3, ey - Math.sin(ang + 0.5) * 3); }
    c.stroke(); }
  c.restore();
}
function drawCarTrace(c, r, color) {
  // car footprints (0.5 m × 0.3 m) every few poses; reverse legs drawn hollow + dashed
  const cp = sheet.cp, Lc = 2.0 * cp, Wc = 1.2 * cp;
  c.save();
  for (let i = 0; i < r.path.length - 1; i += 3) {
    const [x, y] = r.path[i], th = r.headings[i], rev = r.dirs[i] < 0;
    c.save(); c.translate(sheet.X(x), sheet.Y(y)); c.rotate(th);
    c.strokeStyle = rev ? ACC : color; c.lineWidth = 1; c.globalAlpha = 0.55; if (rev) c.setLineDash([2, 2]);
    c.strokeRect(-Lc / 2, -Wc / 2, Lc, Wc); c.beginPath(); c.moveTo(Lc / 2 - 3, -Wc / 2); c.lineTo(Lc / 2, 0); c.lineTo(Lc / 2 - 3, Wc / 2); c.stroke();
    c.restore();
  }
  c.restore();
}
function draw() {
  const c = sheet.begin(), w = S.world;
  if (S.contours && (S.mode === 'plan' || S.mode === 'code' || S.mode === 'drive')) drawContours(c);
  if (S.mode === 'plan') {
    const focus = S.results.find(x => x.p.id === S.focus);
    for (const x of S.results) if (x.r.ok && x !== focus) sheet.path(x.r.path, x.p.color, { width: 1.6, dash: x.dash, nodes: false, alpha: 0.85 });
    if (focus && focus.r.values && (!S.anim || S.anim.done)) drawValueMap(c, focus.r);
    if (focus && focus.r.psi && (!S.anim || S.anim.done)) drawHarmonic(c, focus.r);
    if (focus && focus.r.ok && focus.r.headings && (!S.anim || S.anim.done)) drawCarTrace(c, focus.r, focus.p.color);
    if (focus && focus.r.ok && (!S.anim || S.anim.done)) { sheet.path(focus.r.path, focus.p.color, { width: 3, nodes: focus.r.path.length < 40, label: `${focus.p.name} · ${fmtM(focus.len)} m${focus.prof && $('#speedprof').checked ? ` · ${focus.prof.T.toFixed(1)} s` : ''}` }); if (focus.prof && $('#speedprof').checked) drawSpeedPath(focus.prof); }
    if (drag && drag.tool === 'route') sheet.path(drag.pts, HAND.color, { width: 2.4, nodes: false, dash: [5, 4] });
    if (focus && focus.r.bad) { const X = sheet.X(focus.r.bad[0]), Y = sheet.Y(focus.r.bad[1]); c.save(); c.strokeStyle = '#c92a2a'; c.lineWidth = 2.5; c.beginPath(); c.moveTo(X - 8, Y - 8); c.lineTo(X + 8, Y + 8); c.moveTo(X + 8, Y - 8); c.lineTo(X - 8, Y + 8); c.stroke(); c.restore(); sheet.path(focus.r.path, '#c92a2a', { width: 2, dash: [4, 3], nodes: true }); }
    if (!S.results.length) sheet.dimension([w.start[0] + .5, w.start[1] + .5], [w.goal[0] + .5, w.goal[1] + .5], `${fmtM(Math.hypot(w.goal[0] - w.start[0], w.goal[1] - w.start[1]))} m line of sight`);
    hud(S.results.length ? [[`${S.results.length} planners`], [focus ? `replay: ${focus.p.name}` : '', 'acc']] : [['press space to plan']]);
  }
  if (S.mode === 'code') {
    if (S.customRef) sheet.path(S.customRef, '#8a8f96', { width: 1.4, dash: [4, 4], nodes: false });
    if (S.custom && S.custom.ok && (!S.anim || S.anim.done)) sheet.path(S.custom.path, ACC, { width: 3, nodes: false, label: `yours · ${fmtM(S.custom.len)} m` });
    if (S.custom && !S.custom.ok && S.custom.path && S.custom.path.length > 1) sheet.path(S.custom.path, ACC, { width: 2, dash: [3, 3], nodes: false, alpha: 0.8, label: 'invalid: ' + (S.custom.error || 'failed') });
    hud(S.custom ? [['grey dashed = A* reference'], [S.custom.ok ? 'valid' : 'invalid', 'acc']] : [['ctrl+enter to run your planner']]);
  }
  if (S.mode === 'drive' && S.race) {
    if ($('#drive-movers').checked) sheet.movers(S.race[0].m.movers);
    for (const r of S.race) sheet.trail(r.m.trail, r.p.color);
    for (const r of S.race) { sheet.robot(r.m.pose, { color: r.p.color }); if (r.m.done && !r.m.failed) sheet.leader(sheet.X(r.m.pose.x), sheet.Y(r.m.pose.y), `${r.p.name} ${r.m.t.toFixed(1)}s`, r.p.color); }
    hud([[`race · ${S.race.length} robots`], [`t ${Math.max(...S.race.map(r => r.m.t)).toFixed(1)} s`, 'acc']]);
  } else if (S.mode === 'drive') {
    if ($('#drive-pot').checked) drawPotential(c);
    const m = S.mission, sn = m && S.scrub != null && m.snaps ? m.snaps[S.scrub] : null;
    if (sn) {
      if ($('#drive-movers').checked) sheet.movers(m.movers.map((q, i) => ({ ...q, x: sn.mv[i][0], y: sn.mv[i][1] })));
      sheet.path(sn.path, INK, { width: 1.3, dash: [5, 4], nodes: false, alpha: 0.7 });
      sheet.trail(m.trail, 'rgba(2,132,199,0.25)'); sheet.trail(m.trail.slice(0, sn.tl), ACC);
      const L = m.lidar, ghost = { beams: L.beams, range: L.range, angle: i => L.angle(i), ranges: sn.r };
      sheet.lidar({ x: sn.x, y: sn.y, th: sn.th }, ghost, { rays: $('#drive-rays').checked });
      sheet.robot({ x: sn.x, y: sn.y, th: sn.th });
      hud([[`replay t ${sn.t.toFixed(1)} s`, 'acc'], [`${sn.rp} replans so far`]]);
    } else if (m) {
      // sensed obstacles
      c.fillStyle = 'rgba(31,78,140,0.55)';
      for (let i = 0; i < m.sensed.length; i++) if (m.sensed[i]) c.fillRect(sheet.X(i % w.grid.w) + 1, sheet.Y((i / w.grid.w) | 0) + 1, sheet.cp - 2, sheet.cp - 2);
      if ($('#drive-movers').checked) sheet.movers(m.movers);
      sheet.path(m.path, INK, { width: 1.3, dash: [5, 4], nodes: false, alpha: 0.7 });
      if (m.fan) {
        c.save(); c.lineWidth = 1;
        for (const f of m.fan) { c.strokeStyle = f.ok ? 'rgba(31,78,140,0.22)' : 'rgba(2,132,199,0.18)'; c.beginPath(); f.tr.forEach((q, i) => i ? c.lineTo(sheet.X(q[0]), sheet.Y(q[1])) : c.moveTo(sheet.X(q[0]), sheet.Y(q[1]))); c.stroke(); }
        if (m.fanBest) { c.strokeStyle = ACC; c.lineWidth = 2.6; c.beginPath(); m.fanBest.forEach((q, i) => i ? c.lineTo(sheet.X(q[0]), sheet.Y(q[1])) : c.moveTo(sheet.X(q[0]), sheet.Y(q[1]))); c.stroke(); }
        if (m.carrot) { c.fillStyle = ACC; c.beginPath(); c.arc(sheet.X(m.carrot[0]), sheet.Y(m.carrot[1]), 3.5, 0, 7); c.fill(); }
        c.restore();
      }
      sheet.trail(m.trail, ACC);
      sheet.lidar(m.pose, m.lidar, { rays: $('#drive-rays').checked });
      sheet.robot(m.pose);
      if (m.opts.planner === 'apf' && m.bug && m.bug.force && !m.done) { // the summed force, and the mode
        const [fx, fy] = m.bug.force, n = Math.hypot(fx, fy) || 1, L = 3.2, X = sheet.X(m.pose.x), Y = sheet.Y(m.pose.y), X2 = sheet.X(m.pose.x + fx / n * L), Y2 = sheet.Y(m.pose.y + fy / n * L), a = Math.atan2(Y2 - Y, X2 - X);
        const ctx = sheet.cv ? sheet.cv.getContext('2d') : null, c2 = ctx || c;
        c2.save(); c2.strokeStyle = c2.fillStyle = m.bug.mode === 'escape' ? '#d946ef' : '#0284c7'; c2.lineWidth = 2.4; c2.beginPath(); c2.moveTo(X, Y); c2.lineTo(X2, Y2); c2.stroke();
        c2.beginPath(); c2.moveTo(X2, Y2); c2.lineTo(X2 - 9 * Math.cos(a - .45), Y2 - 9 * Math.sin(a - .45)); c2.lineTo(X2 - 9 * Math.cos(a + .45), Y2 - 9 * Math.sin(a + .45)); c2.closePath(); c2.fill(); c2.restore();
        if (m.bug.mode === 'escape') sheet.leader(X, Y, 'local minimum · random walk');
      }
      hud([[`t ${m.t.toFixed(1)} s`], [`${fmtM(m.dist)} m`], [`${m.replans} replans`, m.replans ? 'acc' : '']]);
    } else {
      if ($('#drive-movers').checked) sheet.movers(w.movers);
      sheet.robot({ x: w.start[0] + .5, y: w.start[1] + .5, th: Math.atan2(w.goal[1] - w.start[1], w.goal[0] - w.start[0]) });
      hud([['press space to start the mission']]);
    }
  }
  if (S.mode === 'slam') {
    const s = S.slam;
    if (s) {
      sheet.slamMap(s, $('#slam-truth').checked ? 0.86 : 1);
      sheet.trail(s.odoTrail, COBALT, [5, 4]);
      if ($('#slam-truth').checked) sheet.trail(s.trueTrail, INK);
      sheet.trail(s.estTrail, ACC);
      if (s.target && !s.done) { c.save(); c.strokeStyle = ACC; c.setLineDash([2, 2]); c.beginPath(); c.arc(sheet.X(s.target[0]), sheet.Y(s.target[1]), 7, 0, 7); c.stroke(); c.restore(); }
      sheet.lidar(s.est, s.lidar, { rays: false });
      if ($('#slam-truth').checked) sheet.robot(s.pose, { ghost: true });
      sheet.robot(s.est, { color: ACC });
      hud([[`${(s.coverage() * 100).toFixed(0)}% explored`], [`ATE ${(s.ate() * CELL_M).toFixed(2)} m`, 'acc']]);
    } else { sheet.slamMap({ w: w.grid.w, h: w.grid.h, lo: new Float32Array(w.grid.w * w.grid.h) }, 0.9); sheet.robot({ x: w.start[0] + .5, y: w.start[1] + .5, th: 0 }); hud([['unknown world · press space']]); }
  }
  if (S.mode === 'loc') {
    const L = S.loc;
    if (L) {
      c.save(); c.strokeStyle = 'rgba(31,78,140,0.55)'; c.lineWidth = 1; c.beginPath();
      const len = Math.max(3, sheet.cp * 0.7), step = L.N > 3000 ? 2 : 1;
      for (let i = 0; i < L.N; i += step) { const x = sheet.X(L.px[i]), y = sheet.Y(L.py[i]); c.moveTo(x, y); c.lineTo(x + Math.cos(L.pt[i]) * len, y + Math.sin(L.pt[i]) * len); }
      c.stroke(); c.restore();
      if (L.path) sheet.path(L.path, INK, { width: 1, dash: [4, 4], nodes: false, alpha: 0.4 });
      sheet.robot(L.pose);
      if ($('#loc-scan').checked) { c.fillStyle = ACC; const R = L.lidar; for (let i = 0; i < R.beams; i += 2) { const d = R.ranges[i]; if (d >= R.range - .01) continue; const a = L.est.th + R.angle(i); c.fillRect(sheet.X(L.est.x + Math.cos(a) * d) - 1.2, sheet.Y(L.est.y + Math.sin(a) * d) - 1.2, 2.4, 2.4); } }
      sheet.robot(L.est, { color: ACC, ghost: true });
      if (L.converged) sheet.leader(sheet.X(L.est.x), sheet.Y(L.est.y), L.err < 2 ? `localized ±${(L.spread * CELL_M).toFixed(2)} m` : 'confidently wrong', L.err < 2 ? '#2f7d4f' : ACC);
      hud([[`${L.N} particles`], [L.converged ? 'converged' : 'searching…', 'acc']]);
    } else hud([['press space · robot is lost']]);
  }
  if (S.mode === 'fleet') (S.life ? drawLifelong(c) : drawFleet(c));
  if (S.mode === 'cover') { drawCoverage(c); hud(S.cov ? [[`${S.cov.pct().toFixed(1)}% covered`], [fmtTime(S.cov.t), 'acc']] : [['press space to start cleaning']]); }
  drawWaypoints();
  if (S.mode !== 'slam' && S.mode !== 'loc' && S.mode !== 'cover' && S.mode !== 'fleet') { sheet.marker(w.start, 'start'); sheet.marker(w.goal, 'goal'); }
  if (S.mode === 'cover' && !S.cov) sheet.marker(w.start, 'start');
  if (S.hover && S.mode !== 'drive' && S.mode !== 'slam' && (S.tool === 'wall' || S.tool === 'erase')) sheet.cursor(S.hover[0], S.hover[1], S.brush, S.tool);
}

// ── boot ─────────────────────────────────────────────────────────
renderAlgoPicker(); renderBenchPickers(); renderSaved();
try { S.bench = JSON.parse(localStorage.getItem('sf.bench') || 'null'); } catch { }
code.value = localStorage.getItem('sf.code') || TEMPLATE; syncGutter();
const ROBOT_VIEWS = ['2d', '3l', '3d', 'quad', 'drone', 'snake', 'plat', 'biped'];
const hash = location.hash.slice(1);
if (hash.startsWith('board=')) {
  try { S.shared = JSON.parse(decodeURIComponent(escape(atob(hash.slice(6).replace(/-/g, '+').replace(/_/g, '/'))))); } catch { toast('That leaderboard link is damaged'); }
  loadChallenge('warehouse', 7, true); if (S.shared) setTimeout(() => setMode('bench'), 0);
} else if (hash.startsWith('map=')) {
  try { const o = JSON.parse(atob(hash.slice(4))); loadChallenge('field', 7, true); S.world.grid = Grid.fromJSON({ w: 96, h: 60, rle: o.g }); S.world.start = o.s; S.world.goal = o.t; S.world.movers = []; S.ch = 'custom'; afterMapChange(true); } catch { loadChallenge('warehouse', 7); }
} else if (hash.startsWith('robot=')) {
  const v = hash.slice(6); loadChallenge('warehouse', 7, true); setTimeout(() => { setMode('arm'); setArmView(ROBOT_VIEWS.includes(v) ? v : '2d'); }, 0);
} else {
  const [id, sd] = hash.split('/'); loadChallenge(CHALLENGES.some(c => c.id === id) ? id : 'warehouse', +sd || 7, true);
}
S.autoRun = true; runPlanners(true);
requestAnimationFrame(frame);
window.simforge = { S, sheet, setMode, runPlanners, loadChallenge, arm: armLab, get arm3d() { return arm3d; }, get quad() { return quad; }, get drone() { return drone; }, get arm3l() { return arm3l; }, get plat() { return plat; }, get biped() { return biped; }, get torus() { return torus; }, get snake() { return snake; } };
// ── command palette ──
const MODE_INFO = [['plan', 'Plan', 'race path planners'], ['drive', 'Drive', 'robot with live LiDAR'], ['slam', 'SLAM', 'explore and map'], ['bench', 'Bench', 'leaderboard'], ['code', 'Code', 'write your own planner'], ['loc', 'Localize', 'particle filter'], ['cover', 'Cover', 'robot vacuum coverage'], ['arm', 'Robots', 'arms, walkers, snake, drone, biped'], ['fleet', 'Fleet', 'multi-robot paths']];
const SPACE_LABEL = { plan: 'Run planners', drive: 'Start / pause the mission', slam: 'Start exploring', bench: 'Run benchmark', code: 'Run my planner', loc: 'Start localization', cover: 'Start cleaning', arm: 'Plan the arm motion', fleet: 'Play / pause the fleet' };
const palette = createPalette(() => [
  ...MODE_INFO.map(([id, name, what], i) => ({ group: 'Modes', icon: String(i + 1).padStart(2, '0'), label: `${name} · ${what}`, hint: String(i + 1), run: () => setMode(id) })),
  { group: 'Actions', icon: '▶', label: SPACE_LABEL[S.mode], hint: 'Space', run: () => document.body.dispatchEvent(new KeyboardEvent('keydown', { key: ' ', bubbles: true })) },
  { group: 'Actions', icon: '◇', label: 'Run the lifelong warehouse (Fleet)', keys: 'pick jobs throughput token passing', run: () => { setMode('fleet'); if (!S.life || !S.life.running) toggleLife(); } },
  { group: 'Actions', icon: '⤓', label: 'Save figure: map + results as PNG', keys: 'export image png report download', run: () => { setMode('plan'); saveFigure(); } },
  { group: 'Actions', icon: '⟁', label: 'Drone: quadcopter physics with cascaded PID, wind gusts and a ring race', keys: 'quadcopter drone uav fly pid flight 3d', run: () => { setMode('arm'); setArmView('drone'); } },
  { group: 'Actions', icon: '⟁', label: 'Walker: 12-DOF quadruped with walk, trot, pace and bound gaits', keys: 'quadruped legs dog gait walking robot 3d', run: () => { setMode('arm'); setArmView('quad'); } },
  { group: 'Actions', icon: '⟁', label: '3D arm: 6 to 20 joints with null-space obstacle avoidance', keys: 'robot arm 3d dof snake tentacle ik manipulator', run: () => { setMode('arm'); setArmView('3d'); } },
  { group: 'Actions', icon: '⟁', label: 'Biped: 16-DOF humanoid walking by ZMP preview control', keys: 'biped humanoid walk zmp preview kajita inverted pendulum legs', run: () => { setMode('arm'); setArmView('biped'); } },
  { group: 'Actions', icon: '⟁', label: 'Stewart platform: 6-DOF parallel robot balancing a ball', keys: 'stewart platform hexapod parallel ball balance plate 6dof', run: () => { setMode('arm'); setArmView('plat'); } },
  { group: 'Actions', icon: '⟁', label: 'Snake: 15-joint serpenoid robot on anisotropic friction', keys: 'snake serpent slither friction gait robot 3d', run: () => { setMode('arm'); setArmView('snake'); } },
  { group: 'Actions', icon: '⟁', label: 'Snake gait map: 144 gaits as a speed / efficiency heatmap', keys: 'snake sweep heatmap gait map efficiency', run: async () => { setMode('arm'); await setArmView('snake'); $('#s-sweep').click(); } },
  { group: 'Actions', icon: '⟁', label: '3-link arm: C-space as a 3D voxel cube, A* or RRT-Connect', keys: 'three link arm cspace cube voxel rrt astar', run: () => { setMode('arm'); setArmView('3l'); } },
  { group: 'Actions', icon: '◎', label: 'Planar arm donut view: the C-space torus', keys: 'torus donut cspace configuration space wrap', run: () => { setMode('arm'); setArmView('2d'); if (!$('#arm-torus-on').checked) $('#arm-torus-on').click(); } },
  { group: 'Actions', icon: '⟁', label: 'Hexapod: 18 joints, tripod / ripple / wave gaits', keys: 'hexapod six legs insect tripod walker', run: async () => { setMode('arm'); await setArmView('quad'); const b = document.querySelector('#q-type [data-t=hex]'); if (b) b.click(); } },
  { group: 'Actions', icon: '▦', label: 'Side by side: watch every planner search at once', keys: 'compare race replay grid', run: () => { setMode('plan'); openSBS(); } },
  { group: 'Actions', icon: '⟳', label: 'New random seed', hint: 'R', run: () => $('#reroll').click() },
  { group: 'Actions', icon: '⧉', label: 'Copy share link', run: () => $('#share').click() },
  { group: 'Actions', icon: '▤', label: 'Scenario library', hint: 'L', run: () => $('#library').click() },
  { group: 'Actions', icon: '⌫', label: 'Clear the map', hint: 'C', run: () => $('#clear').click() },
  { group: 'Actions', icon: '◐', label: document.documentElement.dataset.theme === 'ice' ? 'Switch to Rainbow theme' : 'Switch to Ice theme', keys: 'theme ice rainbow colours', hint: 'N', run: () => $('#theme').click() },
  { group: 'Actions', icon: '?', label: 'Keyboard guide', hint: '?', run: () => $('#guide').showModal() },
  { group: 'Actions', icon: '✦', label: 'Take the 1-minute tour', run: () => tour() },
  ...CHALLENGES.map(c => ({ group: 'Maps', icon: c.code.split('-')[0], label: `${c.name} (${c.code})`, keys: c.desc, run: () => { $('#challenge').value = c.id; loadChallenge(c.id, +$('#seed').value || 7); } })),
  ...PLANNERS.map(p => ({ group: 'Planners', icon: `<i style="background:${p.color}"></i>`, label: `Run ${p.name} alone`, keys: p.fam + ' ' + (p.blurb || ''), run: () => { setMode('plan'); S.selected = new Set([p.id]); renderAlgoPicker(); runPlanners(true); } })),
]);
$('#cmdk-open').onclick = () => palette.open();
const tour = () => startTour({ setMode, loadChallenge, runPlanners: a => { S.autoRun = true; runPlanners(a); } });
$('#guide').addEventListener('close', () => { if ($('#guide').returnValue === 'tour') tour(); });
window.simforge.tour = tour; window.simforge.finishRoute = finishRoute;
// a robot deep link opens that robot: no auto tour (it would switch to Plan); the tour still runs on the next plain visit
if (!localStorage.getItem('sf.seen') && !hash.startsWith('robot=')) { localStorage.setItem('sf.seen', '1'); setTimeout(tour, 700); }

// phones: the mode strip scrolls sideways; fade whichever edge has more tabs behind it
{ const bar = document.querySelector('.modes'), edge = () => { bar.classList.toggle('more-r', bar.scrollLeft + bar.clientWidth < bar.scrollWidth - 4); bar.classList.toggle('more-l', bar.scrollLeft > 4); };
  bar.addEventListener('scroll', edge, { passive: true }); addEventListener('resize', edge); edge(); }
