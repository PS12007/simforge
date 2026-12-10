// Guided tour: spotlight + drafting callout, one step at a time. Each step may run an action.
const $ = s => document.querySelector(s);

export function startTour(api) {
  const steps = [
    { el: '#sheet', title: 'This is the drawing sheet', body: 'A 24 × 15 m world drawn like an engineering plan. Hatched blocks are walls, ⊕ is the start and the red target is the goal. Rulers are in metres.', go: () => { api.setMode('plan'); api.loadChallenge('trap', 7); } },
    { el: '#algos', title: 'Pick some path planners', body: 'Each one is a different strategy for finding a route: A* uses a distance hint, JPS jumps along straight lines, the visibility graph links wall corners, RRT throws random branches, Q-learning learns by trial and error.' },
    { el: '#run-plan', title: 'Race them', body: 'The blue wash shows every cell a planner looked at before it found the goal. Less wash means a smarter search. Click any row in the results to replay it.', go: () => api.runPlanners(true) },
    { el: '#rail', title: 'Draw your own world', body: 'W draws walls, E erases, B drops a box, S and G move the start and goal, M paints mud and grass, H lets you draw your own route to beat the planners. Ctrl+Z undoes. N switches to the blueprint theme.' },
    { el: '.modes button[data-mode=drive]', title: 'Now drive a real robot', body: 'In Drive, a robot follows the plan with a spinning laser scanner (LiDAR). Yellow forklifts move around, so it has to notice them and replan. Try the 3D LiDAR view.', go: () => { api.loadChallenge('warehouse', 7); api.setMode('drive'); } },
    { el: '.modes button[data-mode=slam]', title: 'Map an unknown building', body: 'SLAM drops the robot somewhere with no map. It explores, builds the map as it goes, and fixes its own position using what the laser sees.' },
    { el: '.modes button[data-mode=loc]', title: '“Where am I?”', body: 'Localize gives the robot the map but not its position. Thousands of guesses (particles) compete and the wrong ones die off. Press K to kidnap the robot and watch it recover.' },
    { el: '.modes button[data-mode=cover]', title: 'Clean every inch', body: 'Cover is the robot-vacuum problem: reach every bit of floor, not just the goal. Compare lawn-mower lanes, random bouncing and greedy strategies, or split the floor between up to four robots.' },
    { el: '.modes button[data-mode=arm]', title: 'Arms think in angles', body: 'Arm shows a two-joint robot arm next to its configuration space, where every pose is a single point. Obstacles become strange blobs there, and moving the arm becomes path-finding with A* or RRT.' },
    { el: '.modes button[data-mode=fleet]', title: 'Many robots, one floor', body: 'Fleet plans several robots at once. Planned separately they crash; prioritized planning books cells in space and time so they take turns, and CBS finds the plan with the fewest total steps.' },
    { el: '.modes button[data-mode=bench]', title: 'The leaderboard', body: 'Bench runs every planner on 7 standard maps and scores them by path length or drive time, and can share the result as a link. In Code you can write your own planner in JavaScript and see where it ranks.' },
  ];
  let i = 0;
  const veil = document.createElement('div'); veil.className = 'tour-veil';
  const hole = document.createElement('div'); hole.className = 'tour-hole';
  const card = document.createElement('div'); card.className = 'tour-card';
  document.body.append(veil, hole, card);
  function place() {
    const s = steps[i], el = $(s.el); if (!el) return next();
    const r = el.getBoundingClientRect(), pad = 6;
    Object.assign(hole.style, { left: r.left - pad + 'px', top: r.top - pad + 'px', width: r.width + pad * 2 + 'px', height: r.height + pad * 2 + 'px' });
    card.innerHTML = `<div class="tour-n">${String(i + 1).padStart(2, '0')} / ${String(steps.length).padStart(2, '0')}</div><h4>${s.title}</h4><p>${s.body}</p>
      <div class="tour-btns"><button class="btn sm" data-t="skip">Skip tour</button><span></span>${i ? '<button class="btn sm" data-t="prev">Back</button>' : ''}<button class="btn sm primary" data-t="next">${i === steps.length - 1 ? 'Start building' : 'Next →'}</button></div>`;
    // put the card beside the target, inside the viewport
    const cw = 320, ch = card.offsetHeight || 200, vw = innerWidth, vh = innerHeight;
    let x = r.right + 18, y = r.top;
    if (x + cw > vw - 10) x = r.left - cw - 18;
    if (x < 10) { x = Math.min(vw - cw - 10, Math.max(10, r.left)); y = r.bottom + 14; }
    if (r.height > vh * 0.6) { x = Math.min(vw - cw - 20, r.left + 20); y = r.top + 20; }
    y = Math.max(10, Math.min(vh - ch - 10, y));
    Object.assign(card.style, { left: x + 'px', top: y + 'px' });
  }
  function show() { const s = steps[i]; if (s.go) s.go(); requestAnimationFrame(() => requestAnimationFrame(place)); }
  function next() { if (++i >= steps.length) return end(); show(); }
  function end() { veil.remove(); hole.remove(); card.remove(); removeEventListener('resize', place); removeEventListener('keydown', key, true); api.setMode('plan'); }
  function key(e) { if (e.target.closest?.('.cmdk')) return; if (e.key === 'Escape') { e.stopPropagation(); end(); } if (e.key === 'ArrowRight' || e.key === 'Enter') { e.preventDefault(); e.stopPropagation(); next(); } if (e.key === 'ArrowLeft' && i) { e.stopPropagation(); i--; show(); } }
  card.addEventListener('click', e => { const t = e.target.dataset.t; if (t === 'next') next(); if (t === 'prev') { i--; show(); } if (t === 'skip') end(); });
  veil.addEventListener('click', next);
  addEventListener('resize', place); addEventListener('keydown', key, true);
  show();
}
