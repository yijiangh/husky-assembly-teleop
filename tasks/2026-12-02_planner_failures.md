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
| B53 | 4 | 137 | 114 arrive, 54 free all the way, 0 starts added | no route (61 mm) |
| B55 | 13 | 96 | 82 arrive, 8 free all the way | no route (62 mm) |
| B56 | 1 | 80 | 22 arrive, 6 free all the way, 0 starts added | no route (62 mm) |
| B57 | - | - | - | the goal cannot be held |

- B37, B43: the goal sits in clutter; no straight walk of the bar leaves it. A roadmap of 3,000 nodes still finds no
  route for B37 (60 mm). The BiRRT with a derived start fails too: from the home anchors it tracks straight and
  breaks continuity (3,664 of 3,684 steps); it ends with a "partial start" 36 mm from the goal, not a carry.
- B41, B53, B55, B56: free walk-ins exist, but their loading postures are refused by the drive in: the base finds no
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

## M6 Rows close enough to keep the grasp (done, tamp cb49da0)

`smooth.densify_dual_arm_path`, after the corner rounding in both backends: every joint step over `densify_step`
(default 1.5°, 0 = off) is split by bar poses between, solved by IK from the row before (same gate, same collision
check); a split is kept only if each of its steps is smaller than the one it replaces. B35's carry: largest step
6.83° -> 1.68°, grasp at step middles 0.178 -> 0.078 mm, 3 s of IK. Reviewed GOOD in round 2 (round 1: the split's
inner steps were not bounded). Not yet: `round_process_carry.py` (offline rounding of saved carries) does not densify.

## Open

- The guide times routes on the monitor's loop (`assembly_guide/plugin.py` `timed_route`); with the new timing that
  is ~40-60 ms a call. It does not send in that tick, so it could move to `ctx.run_in_thread`.
- A live run of B35 and one more held transfer on the fake lab with the final timing.
