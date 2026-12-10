# SimForge

**A robotics proving ground in your browser.** Draw a world, drop in a robot, race path planners against each other, watch a LiDAR robot map an unknown building, and put your own navigation algorithm on a leaderboard. You don't need ROS, Gazebo, a GPU or an install.

**Live:** https://ps12007.github.io/simforge/

It's plain ES modules with no build step. three.js loads from a CDN only when you open the 3D view.

```
python -m http.server 5190   # then open http://localhost:5190
```

## Modes

| | Mode | What happens |
|---|---|---|
| 01 | **Plan** | Run any mix of 13 planners on the current map. It replays each search (blue wash shows expanded cells, grey lines show sampling trees) and compares length, nodes expanded and CPU time. |
| 02 | **Drive** | A differential-drive robot (r = 0.22 m, 1.5 m/s) gets the floor plan but not the traffic. A 180-beam 2D LiDAR feeds a sensed map, it replans when its route is blocked, and pure pursuit (projected carrot) or **DWA** steers it. DWA samples (v, ω) arcs inside the dynamic window, admits only those it can brake on in time, and falls back to a short creep recovery when it parks in a tight corner. **Race** sends several planners' robots off at once from a staggered starting grid. With *Robots see each other* on, each robot shows up in the others' LiDAR, so they negotiate warehouse traffic. After a run, the **Replay** scrubber steps back through every frame.  **3D LiDAR** switches to a three.js view with a 16-layer spinning scanner (VLP-16 style, ±15°) that produces a live point cloud. |
| 03 | **SLAM** | The robot starts with no map, noisy wheel odometry (gyro bias included) and a LiDAR. It explores frontiers, builds a log-odds occupancy grid, and corrects its pose with correlative scan matching. It shows the true path, the SLAM estimate and dead reckoning side by side. Turn matching off to watch the map smear. |
| 04 | **Bench** | A standardized leaderboard: 7 challenge maps × N seeds × every planner, plus your own, all run in a Web Worker. It reports success rate, optimality relative to the best path found, time, a per-challenge heat matrix and a CSV of raw runs. |
| 05 | **Code** | Write `plan(map, start, goal, api)` in JavaScript, or load a `.js` file. It runs sandboxed in a worker with an 8 s timeout. The returned path is validated (starts at start, ends at goal, never crosses an inflated obstacle) and compared with A*. Save it and it joins the next benchmark. |
| 06 | **Localize** | Monte-Carlo localization (augmented MCL, like ROS `amcl`). The robot has the map but not its pose. It starts with 12,000 particles that shrink to N; a likelihood-field LiDAR model is tempered to about 5 effective beams; low-variance resampling runs only after motion; random particles are injected when the fit drops. Press **Kidnap** to teleport the robot and watch it recover. Symmetric maps can lock onto a mirror pose. |
| 07 | **Cover** | Coverage planning for a robot vacuum: boustrophedon lanes plus an edge clean-up pass, random bounce, or greedy nearest-dirt. Shows live coverage %, overlap, and missed spots. |
| 08 | **Arm** | A two-link arm next to its configuration space, a 180×180 torus of (θ1, θ2) poses. Discs in the workspace become coloured C-space obstacles. A* plans on the torus, with wrap-around. Click the workspace to set a goal (inverse kinematics picks the better elbow pose), drag the discs to warp C-space live, or hover C-space to see that pose as a ghost arm. Planners: A* on the grid, RRT or RRT-Connect (trees drawn in C-space), plus optional random-shortcut smoothing; a table compares joint travel, nodes and time. A fourth option, **Straight hand line (IK)**, moves the hand along the straight segment in 1 cm steps, solving inverse kinematics each step on the elbow branch nearest the last pose. It traces a curve in C-space and stops with a red ✕ where the line leaves the reachable ring, would need an elbow flip (singularity), or collides. Straight for the hand is not short for the joints: in one test scene A\* moved the joints 97° in total, the straight hand line 130°. |
| 09 | **Fleet** | Multi-robot path finding (`src/mapf.js`). 2–10 robots with their own start and goal, as random trips or cross traffic. *Independent* A\* gives each robot its shortest route and ignores the others. *Prioritized* planning (cooperative A\*, Silver 2005) plans robots one at a time in space-time, 8-connected moves or wait, with a reservation table treating centres within one cell as a crash; it goes longest trip first and reshuffles priorities on failure. The table shows crashes, makespan and sum of steps; replay either plan, with red rings where robots collide. In 20 test cases (5 maps × 2 traffic types × 4 or 8 robots), prioritized planning was always collision-free, at +0–27% sum of steps; independent A\* collided in 17 of 20, up to 133 robot-steps (Rooms, 8 robots, cross traffic). **CBS** (conflict-based search, Sharon et al. 2015) runs in a worker under a 6,000-node / 4 s budget and returns the plan with the fewest total steps. In the same 20 cases, under a smaller 2.5 s budget, it solved 15, usually matching the no-collision lower bound and beating prioritized by up to 15% (Needle Gap, 4 robots: 235 vs 277 steps). The other 5 hit the budget (mostly 8 robots or Rooms): with robots this large relative to corridors, conflicts multiply, the well-known exponential worst case. Two standard enhancements are on. A **conflict-avoidance table** breaks low-level ties toward paths that clash least with the other robots, and **bypassing** (ICBS) adopts an equal-cost, fewer-conflict child in place instead of branching. Costs stay optimal (identical in all 15 solved cases) and nodes drop, e.g. 47 → 2 (Open Field, 8 robots, cross traffic) and 8 → 1 (Office, 8 robots, random), but the hard five stay unsolved even at 30 s. That is the corridor-symmetry problem, which needs dedicated corridor reasoning. When CBS gives up it still reports a **proven lower bound**, the cost of the last node it expanded, which bounds how far prioritized planning can be from optimal (Rooms, 8 robots: optimum ≥ 434, prioritized 482, at most 11.1% above). **Execute with delays** runs the selected plan while each robot stalls with probability 10% or 30% per step, using the same random delays for two policies. *Naive timing* takes the next step regardless; an *action dependency graph* (Hönig et al. 2019) lets a robot enter a cell only after every robot the plan sends near it earlier has moved on. Over 200 runs (prioritized plans, 8 robots, 5 maps × 2 traffic types × 2 delay rates × 10 seeds), the dependency graph had 0 crashes; naive timing crashed in every setting, averaging 0.6–118 robot-steps per run. Safety cost 1–13% extra makespan. **Lifelong warehouse**: the robots never stop. Each arrival completes a pick job and gets a new station, and token passing (Ma et al. 2017) replans that robot around every other robot's committed route. Over 500 ticks on 4 maps × 4/8/12 robots it had 0 crashes in every run, against 10–374 for uncoordinated robots, at about the same throughput (−16% to +12%). **Scale test** runs both modes for 2–16 robots (300 ticks each) in a worker and plots jobs per 100 ticks against fleet size. On Warehouse, token passing kept climbing to 30.3 jobs per 100 ticks at 16 robots with no crashes, while the uncoordinated runs crashed 351 times in total. |

## Planners (15)

| Family | Planners |
|---|---|
| Grid search | A\*, Dijkstra, BFS (4-connected), Greedy best-first, Weighted A\* (ε = 2.5), Theta\* (any-angle), JPS (Jump Point Search, Harabor & Grastien 2011, no-corner-cutting variant with neighbour pruning; matches A\*'s length on all 21 map/seed checks while expanding 9–238 nodes against A\*'s 262–2,609) |
| Geometric | Visibility graph (Lozano-Pérez & Wesley 1979): nodes at wall-hugging cells, edges by line of sight, searched lazily with A\*. Shorter than Theta\* in all 20 map/seed checks, by 0.1–1% on open maps and 5–6% on mazes (Labyrinth seed 7: 69.2 m vs 73.2 m), at 2–80 ms. Using only true convex corners was faster but up to 0.6 cells longer than Theta\*, because the grid's line-of-sight test is conservative. |
| Incremental | D\* Lite (Koenig & Likhachev 2002); in Drive it repairs locally when the LiDAR changes the map |
| Sampling | RRT, RRT\* (choose-parent + rewiring, cost propagation through children), RRT-Connect, PRM (k-nearest roadmap + A\*) |
| Kinematic | Hybrid A\* (Dolgov et al. 2008): (x, y, θ) search with car-like arcs (minimum turn radius 0.8 m), forward and reverse with a cusp penalty, and a max(Euclidean, obstacle-aware Dijkstra) heuristic. Plan mode draws the car's footprint along the route. |
| Learning | Tabular Q-learning trained from scratch on each map: 1,500 episodes, ε-greedy, with potential-based reward shaping F = γΦ(s′) − Φ(s), which speeds learning without changing the optimal policy |

Press **T** for cost-to-go contours: isolines of travel distance to the goal, 1 m apart, drawn like a survey map.

All planners search the **inflated** map: obstacles are dilated by one cell (0.25 m) for the robot's footprint, and diagonal moves cannot cut corners.

## Challenge maps

`F-01` Open Field · `M-02` Labyrinth · `W-03` Warehouse (rack rows + forklifts) · `P-04` Pine Forest · `B-05` Bug Trap · `N-06` Needle Gap · `O-07` Office Floor · `T-08` Swamp Crossing (terrain). Every map is procedurally generated from a seed, so `#maze/42` is the same maze for everyone.

**Generated worlds** (`src/gen.js`), where each seed is a whole new layout: `G-09` Caverns (cellular-automaton caves; pockets the robot can never reach are filled in), `G-10` Rooms (binary-space-partition floor plan with corridors and a few loops) and `G-11` Braided Maze (recursive backtracker plus 12% extra openings). Start and goal are always connected for the robot's footprint: 120 of 120 seeds were solvable in tests, at under 4 ms each to generate and plan. Press **R** for a new one. They are left out of the default Bench set so leaderboards stay comparable, but you can tick them in.

**Score** for each run = 70 × (best length ÷ your length) + 20 × speed relative to the fastest + 10 × clearance (capped at 0.5 m). A failed run scores 0. Each planner's score is the average over all runs.

## Writing your own planner

```js
function plan(map, start, goal, api) {
  // map.w, map.h, map.blocked(x, y)
  // api.neighbors(x, y) -> [[nx, ny, cost]]  (8-connected, no corner cutting)
  // api.lineFree, api.octile, api.euclid, api.Heap, api.random (seeded)
  // api.visit(x, y) / api.edge(x0, y0, x1, y1) draw your search on the sheet
  return [[x, y], ...];   // cells or continuous coords, start → goal
}
```

Three starters are included: A\*, bidirectional BFS, and a naive potential field. The potential field gets stuck in the Bug Trap on purpose.

## Data out

- **Map**: ROS `map_server` PGM + YAML (resolution 0.25 m, y-up origin), from the File rail, or the SLAM map from the SLAM tab.
- **Episodes**: tick *Record dataset* in Drive to get a time-stamped pose, command (v, ω) and every LiDAR range at 30 Hz, in metres. Export as JSON, poses CSV or scans CSV.
- **Benchmarks**: one CSV row per run.
- **Import**: any PNG/JPG floor plan; dark pixels become walls.
- **Potential field** (Drive planner list): no map, purely reactive. The goal pulls, every LiDAR hit within 3.2 cells pushes, and the robot follows the sum, drawn as an arrow (blue = field, fuchsia = escaping). Where pull and push cancel it is stuck in a local minimum, and it escapes with random walks of growing length (Barraquand & Latombe). Honest result at UI noise with moving obstacles: it reaches the goal on 9 of 16 map/seed runs (Field, Warehouse, Narrow, Trap and one Office), and times out at 600 s in Forest, Maze and Rooms, where TangentBug gets 13 of 16. That gap is the point: it shows why planners with memory exist.
- **Harmonic field** (Plan planner, family “field”): the fix for potential-field traps (Connolly, Burns & Weiss 1990). It solves Laplace’s equation over free space (walls 1, goal 0) and climbs the result. A harmonic function has no local extrema inside free space, so the climb always reaches the goal. It uses plain Gauss–Seidel from zero rather than over-relaxation: SOR overshot to tiny negative values (about −1e−19) far from the goal, which created false dips and failed 7 of 22 map/seed runs. Gauss–Seidel's iterates only rise, so they stay positive, and the climb is safe even before full convergence. Result: 22 of 22 runs reach the goal in 1–81 ms. Routes are 0–18% longer than A*'s because they stay centred in corridors, and on Swamp shorter only because it ignores mud costs.
  - Click its result row to see the field itself: log-scale contour bands of ψ (in the Labyrinth it spans about 70 orders of magnitude) and 16 streamlines climbed from scattered free cells. Every streamline ends at the goal, including one starting inside Bug Trap's U, where the plain potential field gets stuck.
- **Show potential** (Drive): shades the landscape the potential field descends on the known map, with contour bands every 2.5 units (distance to goal plus Khatib repulsion within 3.2 cells of a wall), and rings every local minimum in pink. On Bug Trap it finds 4: one inside the U, three in the gaps between crates. That is where the robot gets stuck before you even press Start.
- **Results at a glance**: each length, expansion count and time in the Plan table has a thin bar scaled to the worst planner in its column (blue in Ice, a spectrum in Rainbow).
- **Save figure** (Plan, or the command palette): downloads one PNG with the sheet, every route, and the results table typeset beside it (map name, code, seed, and the best length highlighted), ready for a report or slide.
- **Side by side** (Plan mode, or the command palette): every selected planner's search plays at once, each on its own mini map. One shared node counter drives them all, so they finish in the order of how much searching they needed, and each card is ranked as it completes. On Warehouse seed 7: Greedy BFS finishes first (119 expansions), RRT second, Theta* third with the shortest route (30.09 m), and PRM last (3,678 roadmap edges).
- **Command palette** (Ctrl K / ⌘ K, or /): fuzzy search across all 9 modes, every challenge map, every planner ("Run Theta\* alone") and the main actions, with recent picks remembered. Arrow keys move, Enter runs.
- **Two themes**, Ice and Rainbow (N, the ◐ button or the command palette switches between them; the choice is remembered). Both are frosted white with the same fonts: Bricolage Grotesque headings, Hanken Grotesk text, and Martian Mono for numbers, also used on every canvas.
  - **Ice** (default): ice-blue LED outlines that glow on hover and focus, slowly turning icy rings on the active tab, main buttons and command palette, and an ice-blue strip under the top bar.
  - **Rainbow**: the same layout with full-spectrum LED rings on every lit outline (selected planners, chips, the rail, telemetry and hovered buttons), plus rainbow headings and wordmark.
  - **No orange anywhere**: planner routes, fleet robots, the speed ramp (slow fuchsia → fast sky), moving obstacles (pink), mud (violet), the camera view and the favicon all use the ice/rainbow palette. The old Paper and Graphite themes are gone.
- **07 Cover** (7): robot-vacuum coverage planning with a 0.75 m brush. Three strategies: *Boustrophedon* (lanes stitched with BFS, then an edge clean-up pass), *Random bounce* (Roomba-style) and *Greedy nearest-dirt*. The sheet shows floor shaded darker where it was cleaned more than once, and missed spots as red dots. The chart plots coverage % against time, one curve per strategy, and *Compare all* runs all three. In the Warehouse on seed 7, Boustrophedon reaches 99.5% in 6m 41s and greedy in 6m 56s, while random bounce reaches only 85% after 15 minutes. **Fleet** (1–4 robots): the floor is split into regions by geodesic distance. The seeds are placed far apart, regions are grown by multi-source BFS, then rebalanced at their centroids. Each robot cleans its own region, then helps with dirt anywhere else. On the Office map, Boustrophedon takes 513 s with one robot, 261 s with two and 133 s with four (3.9× faster); random bounce barely improves.
- **Speed profiles** (Plan): each path gets a time-optimal velocity profile. It uses forward and backward passes with a 1.5 m/s top speed, 0.8/1.2 m/s² acceleration and braking, and 0.6 m/s² lateral grip. Curvature is estimated on the path smoothed over ±0.4 m, about what a pure-pursuit tracker sees. The replayed path is coloured by speed, the results show drive time and flag the quickest, and a speed-vs-distance chart sits under the explanation. On Bug Trap, Hybrid A*'s path is 2 m longer than A*'s but drives 1.2 s faster.
- **Bench: rank by drive time**: every run also records the speed-profile drive time, and a *Rank by* toggle re-scores the leaderboard on it, with ▲▼ showing places gained or lost against path length. With 1 seed, Theta* climbs from #5 to #1, and Weighted A* and A* each drop two places.
- **Share a leaderboard by link**: *Copy share link* under the Bench report packs the results (scores, success, optimality, drive and CPU time; no code) into a URL of about 800 characters. Opening it shows a read-only leaderboard with a *Run it yourself* button that loads the same maps, planners, seeds and ranking and runs them locally.
- **More Code examples**: *Jump Point Search* (about 40 lines against the public API; matches A*'s length on all 14 map/seed checks while expanding 9–730 jump points against A*'s 262–2,609 cells) and *A\* + string pulling* (A* then line-of-sight shortcutting; as short as Theta\* or shorter in 11 of 14 cases).
- **Bug 2 example** (Code): the classic wall-follower for robots with only touch sensors (Lumelsky & Stepanov 1987). It has no map and no search: it drives the straight line to the goal, follows any wall it hits with its left hand on it, and leaves when it is back on the line closer to the goal. It reached the goal on all 21 map/seed checks, as theory promises, with paths 1.05–8.6× longer than A*'s (Office Floor is worst, because it tours whole rooms).
- **Weighted A\* ε slider** (Plan): replaying Weighted A\* shows a sweep over ε = 1…5, with bars for nodes expanded and a line for path length (both relative to A\*), plus a slider that re-plans live. On Warehouse seed 7, ε = 1.75 expands 9% of A\*'s nodes for a path only 1.9% longer, well inside the guaranteed bound of +75%.
- **Sampling budget + reliability sweep** (Plan): scale the iterations of RRT, RRT\* and RRT-Connect, or PRM's samples, from ½× to 8×. Replaying a sampling planner offers a sweep that runs 8 seeds × 5 budgets in a worker and charts success rate and median length. In tests on Rooms seed 3, RRT-Connect needs 2× to be reliable and RRT\* about 8×. On the Braided Maze, RRT, RRT\* and RRT-Connect failed in all 5 runs even at 8×, the classic narrow-passage problem (inflated corridors are 1 cell wide), and only PRM got through, at 8×.
- **Bridge-test sampling** (Plan, Hsu et al. 2003): when ticked, half the samples for RRT, RRT\*, RRT-Connect and PRM are midpoints between two blocked points, so they land in doorways and gaps. It is not a free win (6 seeds each): it lifts PRM on Needle Gap at 1× from 2/6 to 5/6, and RRT-Connect on Rooms at 1× from 2/6 to 4/6; it makes RRT on Office faster (28 → 16 ms); but it cuts PRM on Rooms at 4× from 6/6 to 2/6, because open rooms lose uniform coverage. It does not rescue the RRT family on the Braided Maze. Use the reliability sweep to check either setting.
- **TangentBug in Drive**: the range-sensor Bug. If the goal direction is clear it drives straight for it. Otherwise it treats every jump in the LiDAR ranges as an obstacle edge and heads for the edge that minimises |robot→edge| + |edge→goal|. When that estimate stops shrinking (a local minimum) it follows the wall until it can see a free point closer to the goal than any it reached while following.
  - **Results:** reached the goal on 13 of 16 map/seed runs with the default sensor, and 13 of 16 with the noisier UI sensor (Bug 2 also 13 of 16 there). Its routes are often much shorter: Needle Gap 23 m against Bug 2's 73 m, Warehouse 29–32 m against 49 m, Pine Forest seed 7 38 m against 114–124 m.
  - **Weak spots:** Office (about 430 m against Bug 2's 246 m), and Rooms and the Labyrinth on some seeds.
  - **Guards beyond the textbook version, each added after a test failure:** never leave a wall twice from the same spot, since that is how it cycled 200+ times between modes. After a full lap with no allowed exit, forget that memory, and give up after 3 laps. When it switches to wall-following at a distance, first drive up to the nearest obstacle; otherwise the wall follower circles in open space.
- **Bug 1 in Drive**: the cautious sibling. On hitting an obstacle it circles the whole boundary, remembers the point closest to the goal, follows the wall back there and leaves. It reached the goal on 14 of 16 map/seed runs, but usually travelled 1.5–9× further than Bug 2 (Needle Gap seed 11: 166 m vs 20 m). It beat Bug 2 on the Labyrinth (seed 7: 202 m, where Bug 2 ran out of time). It fails on Pine Forest, where the trees are close enough that wall-following hops between trunks and never closes a lap. Its lap check allows 1.6 cells of slack, because the hit point sits further from the wall than the wall-following orbit.
- **Bug 2 in Drive**: choose *Bug 2: no map, LiDAR only* as the planner. The robot ignores the floor plan, drives the dashed m-line, follows walls on its left at 1.15 cells using side, diagonal and front beams, and leaves them on regaining the m-line closer to the goal; a full lap means unreachable. With no traffic, 15 of 16 map/seed runs finished, at 1.5–9× A*'s time (Office: 290 s against 21 s). Labyrinth seed 7 ran out of its 600 s limit. Early tuning failures (squeezing into a 2-cell gap, riding past 3-cell doorways) were fixed by hugging walls closer and only counting a lap after moving 3 cells away from the hit point.
- **Beat the planner** (H): draw your own route from start to goal. It is simplified (Ramer–Douglas–Peucker), checked against the same inflated map, and scored in the results table as a percentage of the best planner. A route that hits a wall is marked with ✕.
- **Multi-stop missions** (P): click the sheet to drop up to 12 numbered stops, or click a stop again to remove it. The robot visits them in order before the goal, and races use them too. *Optimize order* solves the open travelling-salesman route using real path costs from one Dijkstra field per stop: exact search up to 8 stops, nearest-neighbour + 2-opt above that. Six stops in the Warehouse go from a 126.7 m tour to 73.9 m, and the drive from 87 s to about 49 s. Stops are saved with library scenarios.
- **Terrain** (M): paint grass (×2 cost) or mud (×4); press M again to switch between grass, mud and floor. The robot drives at speed ÷ cost on terrain. A*, Dijkstra and Theta* plan by cost and show it under the length; most other planners ignore terrain, which shows when they race. The new **T-08 Swamp Crossing** challenge, with a mud band and dry causeways, is left out of the Bench by default. On seed 7, Theta* drives the causeway in 13.6 s, while BFS takes the straight muddy line and needs 19.8 s.
- **LiDAR quality** (Drive): add range noise, dropouts and phantom returns (dust, glare), or pick a preset (Lab, Standard, Dusty warehouse, Failing sensor). A *hit filter* marks a cell only after N returns. *Ghost marks* counts cells the robot marked as obstacles that were actually free. With a dusty sensor on Office Floor, the 2-hit filter cuts ghost marks from about 9,500 to about 220 per run, and replans from 324 to 19.
- **Forward camera** (Drive): a 70° first-person view cast from the robot, with a depth-image strip underneath. Forklifts show up yellow.
- **Shareable leaderboard card**: after a Bench run, *Share card .png* saves a 1200×630 drafting-style image of the leaderboard.
- **Guided tour**: a 1-minute tour with spotlighted steps on the first visit, or from the help dialog.
- **Scenario library** (L): save maps with thumbnails to local storage, then reload or delete them; the built-in challenges are listed too.
- **Share**: challenge links (`#warehouse/7`) or hand-drawn maps encoded in the URL.

## Honest limitations

- The world is 2D (96 × 60 cells, 24 × 15 m). The 3D LiDAR assumes vertical walls 1.25 m tall and a flat floor.
- DWA is slower than pure pursuit and can bump in the Labyrinth during recovery, a realistic trade-off for reactivity.
- Kinematics are an ideal unicycle with no dynamics, wheel slip or inertia. Moving obstacles follow fixed back-and-forth routes and don't react to the robot.
- The SLAM is front-end only (scan-to-map matching). It has no loop closure or pose graph, so error still accumulates slowly on long runs.
- Q-learning is tabular and trained per map, so it does not generalize. It usually fails the Labyrinth, where the shaping heuristic points the wrong way. That's an instructive failure, so it was left in.
- User code runs in a Web Worker on your own machine. It is isolated from the page, but it isn't a security sandbox for untrusted code from strangers.

## Files

```
index.html  style.css
src/grid.js      occupancy grid, challenge generators, moving obstacles
src/planners.js  13 planners + metrics (length, turning, clearance) + smoothing
src/rl.js        Q-learning agent
src/hybrid.js    Hybrid A* + Dijkstra cost field
src/localize.js  Monte-Carlo localization (particle filter)
src/robot.js     LiDAR ray casting, pure pursuit, Mission (sense → map → replan → drive)
src/slam.js      log-odds mapping, scan matching, frontier exploration
src/render.js    drafting-sheet canvas renderer
src/view3d.js    three.js scene + 16-layer LiDAR point cloud
src/custom.js    user-code compiler, API and path validator
src/worker.js    benchmark + user-code worker
src/main.js      UI
```
