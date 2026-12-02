# Every bar of 261120_ gets a carry

Follows `2026-12-02_topp_timing.md` (the timing). Local branches only: this one (`hs/topp-timing`) and tamp's
`hs/search-check`. Work in the fake lab's mock Drive `~/husky_fake_lab_topp` (monitor on 8094, domain 74).

## M4 Why 7 bars have no carry (diagnosis)

From the rebuild of 2026-11-30 (logs in the session scratchpad, `rebuild_261120/`), roadmaps of 1,000 nodes:

| Bar | Goal postures | Free starts | Walk-in from the goal (class grid, 972 poses) | Failure |
|---|---|---|---|---|
| B37 | 10 | 128 | 4 arrive free, 0 free all the way | no route (62 mm) |
| B43 | 8 | 120 | 34 arrive free, 0 free all the way | no route (62 mm) |
| B41 | 8 | 157 | 28 arrive, 4 free all the way, 0 starts added | no route (60 mm) |
| B53 | 4 | 137 | 114 arrive, 54 free all the way, 0 starts added | no route (62 mm) |
| B55 | 13 | 96 | 82 arrive, 8 free all the way | no route (62 mm) |
| B56 | 1 | 80 | 22 arrive, 6 free all the way, 0 starts added | no route (62 mm) |
| B57 | - | - | - | the goal cannot be held |

- B37, B43: the goal sits in clutter; no straight walk of the bar leaves it. A roadmap of 3,000 nodes still finds no
  route for B37 (60 mm). The BiRRT with a derived start fails too: from the home anchors it tracks straight and
  breaks continuity (3,664 of 3,684 steps); it ends with a "partial start" 36 mm from the goal, not a carry.
- B41, B53, B56: free walk-ins exist, but their loading postures are refused by the drive in: the base finds no
  path from the station within 4 s (moves hit bars/B45 and belle for B53).
- B57: no posture holds the bar at its goal in this scene.

### Experiments (2026-12-02, mock Drive `~/husky_fake_lab_topp`)

- B53 with a 30 s drive limit (was 4 s): every drive-in answer becomes "no path inside the planning area" (searched
  out, not a time-out); only horizontal postures were asked; the moves hit belle and bars/B45, B44. Drive-ins of the
  other bars: B37 4, B43 26, B55 38 paths found (their carry is the problem); B41, B56 mostly refused (belle, B45).
- B43 and B55 with roadmap tolerances up to 120 mm: still no route (best 121 mm); of the edges tried 442/593 and
  534/763 collide with the scene. The tolerance is not what blocks them: the roadmap is built without the scene and
  has too few free edges around a cluttered goal.
- So two different problems: (a) the carry route near a cluttered goal (B37, B43, B55): sample where the scene is
  free, near the goal; (b) the drive in (B53, B56, partly B41): the base cannot reach its pose past belle and the
  built bars with the bar held as tried; may be a process (layout/order) question for the designers. B57: the goal
  cannot be held in its scene.
- BiRRT from fixed loading postures for B37 (the roadmap's start anchors nearest a goal posture): 12 of 14 collide
  in the scene, 1 meets a goal posture in collision, the 2 free ones run out of 60 s. A bar-space tree from a
  loading posture is no quick fix for a cluttered goal either.
- A goal round in the online search (draws around the goal postures, free in the scene, 800 draws, 15° spread,
  before the tube rounds; patch kept in the session scratchpad `goal_exp/goal_round.patch`, not committed): B37 gets
  166 new nodes, B43 only 65 of 800 draws free and 43 edges; both still have no route (60 mm). Their goals sit in
  pockets the bar leaves one particular way, which joint-space sampling around the goal does not find.
- B57: both arms reach the goal (8 branches each), but all 64 postures collide in the scene, and so do the authored
  goal joints (`goal_in_collision`); which bodies is not reported yet. Likely a design question (or a contact
  allowance), not the search.
- The waypoint rounds (`walk_in.via_targets`: 26 world-axis slides of 30 cm and 6 turns from the goal) extended
  with slides along the bar's own axes at 10 and 30 cm (scratch only, not committed): B37 still 0 loading poses
  reached in 8 rounds; B43 gets 0 waypoints at all: no slide in any of the 38 directions leaves its goal free. Its
  goal is enclosed nearly all round; that looks like the design and its neighbours, not the search.
- M5 stops here (time-boxed). Next, if these goals matter: name the colliding pairs along the blocked slides (which
  bars hem the goal in) and take them to the designers; only straight slides and turns were tried, so the pocket
  looks closed, it is not shown to be.

## M6 Rows close enough to keep the grasp (done, tamp cb49da0)

`smooth.densify_dual_arm_path`, after the corner rounding in both backends: every joint step over `densify_step`
(default 1.5°, 0 = off) is split by bar poses between, solved by IK from the row before (same gate, same collision
check); a split is kept only if each of its steps is smaller than the one it replaces. B35's carry: largest step
6.83° -> 1.68°, grasp at step middles 0.178 -> 0.078 mm, 3 s of IK. Reviewed GOOD in round 2 (round 1: the split's
inner steps were not bounded). Not yet: `round_process_carry.py` (offline rounding of saved carries) does not densify.

## M8 Faster post-processing (shelved)

Corner rounding is now the slowest part of a carry (B35: 26-42 s of 51-64 s): every re-solve checks each row with
compas_fab (~10 ms). With the core's SearchCheck there (`api._fast_collision_fn`, patch in the session scratchpad
`goal_exp/fast_post_check.patch`) B35 plans in 20-23 s (the planner's own time; 49 s in M7) with rounding 1.6-3.5 s,
but the rounding comes out worse and not the same twice on the same route (1 corner at 15 mm, 4 corners at 1.9 mm;
compas_fab: 7 corners at 60 mm), although both checks agree on all 222 rows of the finished carry. Suspect state handling inside
the re-solve loop (IK's PyBullet FK gate, WorldSaver) versus SearchCheck's placed world. Not committed.

Probes (scratchpad `m8/`): (1) both checks on every post-processing query of a B35 plan: no disagreement at all,
and that run rounded normally (5 corners at 60 mm) with the fast check deciding; (2) the fast check alone, logging
any body pose or non-arm robot joint that changed between its calls: nothing changed, yet the rounding was weak
again (2 corners at 30 mm). So no stale world was found. Rounding with compas_fab: 9, 7, 6, 5 corners at 30-60 mm
over four runs; with the fast check alone: 1, 4, 2 corners at 15, 1.9, 30 mm over three. The shortcut smoothing
before the rounding is random, so this may be variance; it needs more runs per side (or a fixed seed) to tell.

## M7 Every carry of 261120_ planned again (2026-12-02)

tamp cb49da0 (fast collision checks, warm-started IK, densify), the live rounding, cold (each bar's saved loading
poses moved aside), roadmaps of 1,000 nodes (B37: 3,000), 8 workers, nice 10, beside a fake-lab monitor. "Before"
is the rebuild of 2026-11-30 (tamp 4373351, roadmaps then built too). "Timed" is `retime` of the carry at full speed.

| Bar | Carry | Planned in | Before | Rows | Timed | Rests | Largest step | Grasp, position at step middles |
|---|---|---|---|---|---|---|---|---|
| B20 | yes | 37 s | 59 s | 122 | 7.3 s | 0 | 1.47° | 0.064 mm |
| B21 | yes | 39 s | 47 s | 220 | 12.8 s | 0 | 1.51° | 0.023 mm |
| B22 | yes | 35 s | 62 s | 106 | 6.7 s | 0 | 1.48° | 0.047 mm |
| B34 | yes | 30 s | 41 s | 156 | 6.2 s | 0 | 1.11° | 0.023 mm |
| B35 | yes | 51 s | 319 s | 222 | 12.8 s | 0 | 3.87° | 0.055 mm |
| B36 | yes | 43 s | 66 s | 235 | 9.7 s | 0 | 1.50° | 0.048 mm |
| B37 | none | 90 s | 79 s (none) | | | | | |
| B172 | yes | 26 s | 30 s | 72 | 3.8 s | 0 | 1.50° | 0.048 mm |
| B25 | yes | 27 s | 34 s | 105 | 4.8 s | 0 | 1.49° | 0.023 mm |
| B169 | yes | 39 s | 63 s | 205 | 9.4 s | 0 | 1.49° | 0.037 mm |
| B26 | yes | 49 s | 58 s | 120 | 6.3 s | 0 | 1.49° | 0.048 mm |
| B165 | yes | 27 s | 33 s | 78 | 4.4 s | 0 | 1.49° | 0.035 mm |
| B39 | yes | 24 s | 32 s | 62 | 3.5 s | 0 | 1.50° | 0.041 mm |
| B40 | yes | 28 s | 32 s | 85 | 4.0 s | 0 | 1.52° | 0.062 mm |
| B38 | yes | 180 s | 238 s | 72 | 5.0 s | 0 | 1.48° | 0.079 mm |
| B41 | none | 175 s | 266 s (none) | | | | | |
| B42 | yes | 89 s | 109 s | 157 | 8.7 s | 0 | 1.49° | 0.067 mm |
| B43 | none | 46 s | 106 s (none) | | | | | |
| B44 | yes | 95 s | 220 s | 221 | 11.0 s | 0 | 1.49° | 0.095 mm |
| B45 | yes | 27 s | 47 s | 70 | 3.9 s | 0 | 1.42° | 0.015 mm |
| B46 | yes | 41 s | 46 s | 173 | 8.2 s | 0 | 1.49° | 0.037 mm |
| B47 | yes | 38 s | 46 s | 214 | 11.4 s | 0 | 1.49° | 0.069 mm |
| B48 | yes | 60 s | 47 s | 141 | 7.0 s | 0 | 1.50° | 0.033 mm |
| B49 | yes | 29 s | 38 s | 91 | 5.1 s | 0 | 1.47° | 0.030 mm |
| B173 | yes | 30 s | 39 s | 86 | 4.5 s | 0 | 1.46° | 0.055 mm |
| B50 | yes | 36 s | 37 s | 193 | 9.3 s | 0 | 1.50° | 0.023 mm |
| B52 | yes | 170 s | 257 s | 94 | 4.0 s | 0 | 1.49° | 0.044 mm |
| B168 | yes | 28 s | 41 s | 60 | 3.2 s | 0 | 1.30° | 0.036 mm |
| B53 | none | 178 s | 262 s (none) | | | | | |
| B54 | none | 113 s | 207 s | | | | | |
| B56 | none | 43 s | 58 s (none) | | | | | |
| B55 | none | 115 s | 218 s (none) | | | | | |
| B57 | none | 6 s | 8 s (none) | | | | | |
| B59 | yes | 42 s | 59 s | 86 | 4.5 s | 0 | 1.48° | 0.041 mm |

26 of 34 bars have a carry; planning 34.8 min in all; carries timed 177 s in all

- 34.8 min for all carries (55 min before, carry rows only; the roadmaps are the same files, B37's now 3,000 nodes).
  Other 8-worker planner runs overlapped B172-B38 for 5 min. The slow bars are mostly the drive-in check (4 s
  searches, unchanged: B38 131 of 162 s); the gains are in the walk-in and the search; densify and rounding made
  B48 and B52 slower in post-processing (21 -> 45 s, 20 -> 36 s). Every carry runs without a rest; every joint step
  is at most ~1.5° but one (B35 3.87°: its split was refused, the step kept), the grasp between rows at most 0.095 mm.
- B54 lost its carry: tamp cb49da0 fails it every time (best left 61.8 mm), 4373351 finds it every time (a route
  whose worst edge needs 58.6 mm). ("Best left" after the last tolerance fails is always a little over it, for every
  failed bar, so 61.8 vs 58.6 says nothing by itself.) Checked: the old route's 12 edges track with the warm IK
  exactly as with the full branch solve, as 4373351 did (joints within 3e-10 rad), and its 197 rows are free in the new full check, the new
  scene-only check (e8b2cd5's gripper-against-standing-tool pairs) and compas_fab; so neither the warm start nor
  e8b2cd5 refuses it. The new search never builds its waypoint nodes: the two runs part in waypoint round 3 (30 vs
  31 waypoints), where differences this small likely tip a threshold, and explore different edges from then on (23
  tracking refusals against 5). The search's path dependence (tolerance ladder, fallback rounds in between) is the
  weak spot; open. (The run that put 45-75 mm in the first tolerance list and found a route was overwritten by a
  later run's log; only its result file is left.) B54's old carry (4373351, 64 steps over 1.5°) was moved out of the
  fake lab's mock Drive, so a monitor there finds none.

## M9 A search without the tolerance ladder (experiment, not committed)

Scratch copy of tamp cb49da0 (`scratchpad/soft/`): one search over every edge, cost = joint length + 0.01 rad/mm x
drift score, still lazily tracked (an edge counts only if it tracks and is free). On 9 bars:

| Bar | No ladder | M7 (ladder) |
|---|---|---|
| B54 | carry, 295 s (worst edge 109.5 mm, tracked) | none, 113 s |
| B35 | carry, 136 s | carry, 51 s |
| B44 | carry, 132 s | carry, 95 s |
| B37, B41, B43, B53, B55, B56 | none (89-552 s) | none |

It recovers B54, as expected (the old route is valid; the ladder's cut-offs and fallbacks lose it), but is 1.4-2.7x
slower on bars that worked and rescues none of the cluttered or blocked ones. The weight would need tuning, or the
ladder kept and only its order made robust. Not pursued further tonight.

## Open

- The guide times routes on the monitor's loop (`assembly_guide/plugin.py` `timed_route`); with the new timing that
  is ~40-60 ms a call. It does not send in that tick, so it could move to `ctx.run_in_thread`.
- A live run of B35 and one more held transfer on the fake lab with the final timing.
