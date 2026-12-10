// Off-main-thread runner: benchmark sweeps and user-code execution.
import { Grid, buildChallenge } from './grid.js';
import { PLANNERS, plannerById, pathLength, pathTurning, pathClearance, budgetOpts } from './planners.js';
import { compile, runCustom } from './custom.js';
import { speedProfile } from './profile.js';
import { solveCBS, Lifelong } from './mapf.js';

function metrics(raw, r) {
  return r.ok ? { ok: true, drive: speedProfile(r.path).T, len: pathLength(r.path), turn: pathTurning(r.path), clear: pathClearance(raw, r.path), exp: r.expanded, ms: r.ms } : { ok: false, exp: r.expanded, ms: r.ms, error: r.error };
}

self.onmessage = (e) => {
  const m = e.data;
  if (m.type === 'bench') {
    const customs = (m.custom || []).map(c => { try { return { ...c, fn: compile(c.code) }; } catch (err) { return { ...c, err: String(err.message) }; } });
    const algos = [...m.planners.map(id => ({ id, name: plannerById(id).name })), ...customs.map(c => ({ id: 'custom:' + c.name, name: c.name, custom: c }))];
    const total = m.challenges.length * m.seeds.length * algos.length; let done = 0;
    const rows = [];
    for (const ch of m.challenges) for (const seed of m.seeds) {
      const w = buildChallenge(ch, seed), raw = w.grid, g = raw.inflate(1);
      const s = [w.start[0] + 0.5, w.start[1] + 0.5], t = [w.goal[0] + 0.5, w.goal[1] + 0.5];
      for (const a of algos) {
        let r;
        if (a.custom) r = a.custom.fn ? runCustom(a.custom.fn, g, s, t, seed) : { ok: false, expanded: 0, ms: 0, error: a.custom.err };
        else r = plannerById(a.id).fn(g, s, t, { seed });
        rows.push({ algo: a.id, name: a.name, ch, seed, ...metrics(raw, r) });
        done++;
        if (done % 3 === 0 || done === total) self.postMessage({ type: 'progress', done, total, last: `${a.name} · ${ch} #${seed}` });
      }
    }
    self.postMessage({ type: 'bench-done', rows });
  }
  if (m.type === 'lifesweep') {
    // throughput vs fleet size, both coordination modes, streamed point by point
    const g = Grid.fromJSON(m.grid);
    for (const n of m.ns) for (const mode of ['tp', 'pibt', 'ind']) {
      const t0 = performance.now(), L = new Lifelong(g, n, m.seed, mode);
      for (let k = 0; k < m.ticks; k++) L.step();
      self.postMessage({ type: 'lifesweep-point', key: m.key, n: L.n, asked: n, mode, rate: L.jobs * 100 / m.ticks, crashes: L.crashes, waits: L.waitTicks, ms: performance.now() - t0 });
    }
    self.postMessage({ type: 'lifesweep-done', key: m.key });
  }
  if (m.type === 'cbs') {
    const r = solveCBS(Grid.fromJSON(m.grid), m.tasks, { maxNodes: 6000, maxMs: 4000 });
    self.postMessage({ type: 'cbs-done', key: m.key, r: { ...r, where: r.where } });
  }
  if (m.type === 'sweep') {
    // reliability of a sampling planner vs its budget: success rate and median length over seeds
    const g = Grid.fromJSON(m.grid), fn = plannerById(m.id).fn, rows = [];
    for (const k of m.ks) {
      const lens = []; let ms = 0;
      for (let seed = 1; seed <= m.seeds; seed++) { const r = fn(g, m.start, m.goal, { seed, bridge: m.bridge, ...budgetOpts(m.id, k) }); ms += r.ms; if (r.ok) lens.push(pathLength(r.path)); }
      lens.sort((a, b) => a - b);
      rows.push({ k, ok: lens.length, n: m.seeds, med: lens.length ? lens[lens.length >> 1] : null, ms: ms / m.seeds });
      self.postMessage({ type: 'sweep-progress', rows });
    }
    self.postMessage({ type: 'sweep-done', rows });
  }
  if (m.type === 'custom') {
    const g = Grid.fromJSON(m.grid); const raw = Grid.fromJSON(m.raw);
    let fn; try { fn = compile(m.code); } catch (err) { self.postMessage({ type: 'custom-done', ok: false, error: 'Syntax: ' + err.message, path: [], cells: [], edges: [] }); return; }
    const r = runCustom(fn, g, m.start, m.goal, 1);
    self.postMessage({ type: 'custom-done', ...r, ...(r.ok ? { len: pathLength(r.path), turn: pathTurning(r.path), clear: pathClearance(raw, r.path) } : {}) });
  }
};
