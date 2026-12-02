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

## Open

- The guide times routes on the monitor's loop (`assembly_guide/plugin.py` `timed_route`); with the new timing that
  is ~40-60 ms a call. It does not send in that tick, so it could move to `ctx.run_in_thread`.
- A live run of B35 and one more held transfer on the fake lab with the final timing.
