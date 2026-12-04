# The bar-space BiRRT as a full carry planner, compared with the roadmap planner

Asked 2026-12-03 evening, for the morning of 2026-12-04: near feature parity of tamp's bar-space BiRRT with the
roadmap planner (`holding_prm`), and a report in chat on what worked, where it failed and which one is better.
It must check that the base can drive in and pick a suitable carry (loading) posture itself.

Local branches only, nothing pushed: tamp `hs/birrt-sheets` (worktree `worktrees/tamp-birrt-sheets`, 19 commits on
cb49da0), monitor `hs/topp-timing` (this worktree). Mock Drive `~/husky_fake_lab_topp/drive`, read only; outputs in
the session scratchpad. At most 3 planner processes at a time (the PC ran out of memory at 16:30 on 2026-12-03, mostly
another session's 36-worker pool); stop when available memory drops under 4 GB.

## Where things stand (2026-12-03 17:00)

- The BiRRT's five fixes and two review rounds are done (graded GOOD): ends on the same IK solutions (labels per arm:
  shoulder sign, half turns of elbow and wrist_2, margins at singularities), whole turns, the two joining bugs, the
  fast collision check and warm-started IK in the search, the short-arc interpolation.
- Baseline benchmark (`scratchpad/sampling_bench/`, uniform sampling, 56 problems x 5 seeds, 60 s search, no
  post-processing): 203/280 runs solved; the 26 saved-carry starts are easy (25 solved by every seed, ~1 s of search);
  other loading postures are hard; 30 of 86 problems have no goal posture on the start's IK solutions; B37, B53, B56,
  B57 have no searchable problem.
- Sampler study, hard problems only: `sheet` (joint draws on the IK solution) ties with uniform in solved runs
  (13 vs 15 of 51), halves the stops at the solution's border (46% -> 24%), collisions then end 72% of walks.
  Next and last variant: `sheet_free` (samples whose posture collides are rejected before walking to them).

## Plan

1. Sampler study: finish `sheet` on the hard set, run `sheet_free`, compare; the full planner uses uniform unless a
   sampler is clearly better.
2. Parity: the BiRRT backend chooses its own start among the bar's loading postures (the roadmap's carry poses and
   derived poses), by IK solution label against the free goal postures, with the drive-in check (`start_accept`) and
   the follow-on check (`goal_accept`), several candidates tried in order or in parallel; post-processing as the
   roadmap backend (smoothing, rounding, densify, dense check).
3. Rebuild all 34 bars of 261120_ with it, same settings and measures as the roadmap's rebuild of 2026-12-02
   (`2026-12-02_planner_failures.md`, M7): carry yes/no, plan time, rows, timed duration, rests, largest joint step,
   grasp error; reasons for every failure.
4. Reviewer subagent on the code and on the comparison; report in chat.

## Carry-pose choice (approved by the user 2026-12-03, from the `carry-poses` session)

1. Class order by preference: vertical in front, then along x over the base ("back"), then across ("horizontal").
2. Drive-in first, for every class, before any arm search; candidates ranked by how easily the base gets in.
3. Within a class, midpoint and roll (30° steps) chosen by the goal: same IK solutions as a free goal posture, room
   to the joint limits.
4. Fall back to the next class only without a drive-in or a carry.

Still open with the user: vertical grip slipping along the bar, loading by hand, clearance of a long vertical bar.

## Status

- 2026-12-03 17:20: sampler study: `sheet` on the hard set done (27 vs 23 of 100 solved, within noise);
  `sheet_free` running, too slow as built (~550 iterations a minute). The full planner keeps uniform sampling.
- 17:19: tamp 2d0efa6, d7124ff: the BiRRT picks its own loading posture (`motion_planner/carry_search.py`), drive-in
  and insert checked; tests and hand runs next, then the 34-bar rebuild (subagent; status in
  `scratchpad/parity/STATUS.md`).
- 2026-12-04 10:48: the night's rebuild never ran (it waited on a leftover watcher whose own command line named the
  benchmark); started in the morning. Sampler study done: `sheet_free` 31, `sheet` 27, uniform 23 of 100 hard runs,
  no difference significant (p 0.22); the planner keeps uniform.
- 11:13: 34-bar rebuild, 180 s, seed 1 (tamp 151e1c2): BiRRT 28 carries, roadmap 26; only the BiRRT: B37, B54; neither:
  B41, B43, B53, B55, B56, B57. Classes picked: 18 vertical, 9 back, 1 horizontal. Wall time 70 min against 35 min.
  Table in `scratchpad/parity/REPORT.md`. Reviewer: B37 real, no check skipped; to fix: a class given up after 4
  drive-in asks, the wanted class's fixed time share, a drive-in time-out counted as a refusal, grid poses' drive-in
  asked mid-search, room to limits not ranked; B165 has a 3.69 deg step. Retries (600 s, 3 seeds) running.
- 2026-12-04 12:30: tamp 4b62433 fixes the review items (drive-in asked on in batches of 4, longer rounds for the
  wanted class, time-outs kept apart and asked again, grid listed before its searches, pairs near a limit ranked
  last, the dense-check fallback split again: B165 now 1.50 deg). Tests 160 passed. Re-run `fix1`: 28 of 34 again,
  same bars and classes; 66.6 min. Three seeds on 5 bars: 15 of 15. B41, B43, B56 fail again at 600 s. Dropped: the
  other retries and the run with no class preference. Open: rounding time unbounded (B46 seed 3: 455 s), the five
  bars neither planner solves, 8 long bars with no vertical loading posture, B50/B59 loading postures at the goal,
  4b62433 not yet reviewed.
- 2026-12-04 15:00: speed work, tamp 28482b0..2659227 (9 commits): all 34 bars keep carry, class and loading posture;
  wall summed 66.6 -> 46.1 min (compas_fab check without the per-call deep copy, post steps on the fast check then
  one compas_fab check of the rows, IK-label test before the listing's collision check, grid listed late, smoothing
  ended by row count), 32.3 min with the opt-in `--processes 3` (one bar at a time). Tests 176 passed. Tables in
  `scratchpad/speed/`. Running: a reviewer on 4b62433 and the speed commits; a time-boxed look at the drive-in, now
  the largest phase (base lattice search, 70% in `world._hit`).
- 2026-12-04 17:15: tamp HEAD b1d9cbd (40 commits on cb49da0). Reviewer on the speed commits: no unchecked path can
  be returned as a carry; `--processes` needed fixes. Done since: 0ec3ade drive-in hit test and floor map (exact),
  5a34607 seeds from the pair and round, 0126b95 the parent's answer counts, d8c7bc0 child deadlines, 63a17e5
  real-cell test of the copy-free check, 083d68c post-check fallback, 140ccf3 smoothing by rows only, b1d9cbd
  drive-in first direction 7 s, second 2 s (tamp's own `base_planner/lattice.py`). Tests 192 passed. 34-bar run
  `fix2`: 28 of 34, 43.3 min (66.6 at the start of the day); B26 fell back from back to horizontal with the new
  seeds. Speed work stopped here: what is left changes geometry or answers for little. Open: b1d9cbd..5a34607 not
  reviewed; `--processes` not re-measured after its fixes; B26; the five bars neither planner solves.
- 2026-12-04 18:15: second review (last eight commits): GOOD; one must-fix for `--processes > 1` (a child's
  acceptance booked without the parent's drive-in) fixed in bf5ead9, plus cf2bfa8 (a hung search is in the record)
  and 1eaf6db. Tests 193 passed, 16 skipped. Pushed as side branches: tamp `hs/birrt-sheets` (1eaf6db), monitor
  `hs/topp-timing`. Not merged anywhere. Next: `--processes 3` re-measured after its fixes; why B26, B35, B47 need
  10-17 searches; the five bars neither planner solves; the drive-in split on the roadmap backend unmeasured.
- 2026-12-05: diagnosis of the five bars neither planner solves (`scratchpad/diag/NOTES.md`, tamp 1eaf6db):
  B43 a 2-3 cm pocket at the goal, solved by a goal tree grown out by small local twists first (16 s) then the
  unchanged BiRRT (4.9 s); B55 a 14 cm pocket then trees that do not join; B41, B53 (back), B56: the trees meet in
  bar pose on joints that cannot be joined (wrist_1 one whole turn apart, or another IK solution). B53 vertical: all
  446 postures on the goal's solutions hit the robot itself. Common: nearest-node and connect look at the bar pose
  only; one whole turn offered per end; the smaller-tree-first rule starves the start tree. Faster failures:
  566d2fb (a refused end takes its goal posture out), 60d76e6 (a class given up for its drive in after 8 poses).
- 2026-12-05 evening: tamp HEAD 5cfa01a, pushed. Faster failures (566d2fb, 60d76e6, b84e88a) and the pocket fix
  (a9bbc15..472722e: a stuck goal tree grown out by local walks and kept per goal posture; e3a2807..2dcb89e: growth
  ended by a row count, 150 per whole second, so the kept tree is machine-independent). Run `final2` (seed 1,
  180 s): 30 of 34 carries (roadmap 26), 38.0 min; new: B43 (3 of 3 seeds), B41 (1 of 3 seeds at HEAD, fragile).
  Unsolved: B53, B55, B56 (trees never reach a common bar pose), B57 (no free goal posture). Whole-turn variants
  gained nothing, not committed. Reviewed up to 472722e (safe; determinism fixed after); e3a2807..5cfa01a not
  reviewed. Open: B49 sits on the right shoulder_lift limit (0.0 deg, since before the pocket fix), B44 0.5 deg,
  B41 3.6 deg: now reported (`path_least_room`), not refused; a search's wall-clock limit still decides whether it
  connects (B43 seed 1: other path under load); joining by joint nearness would save searches on B20, B34, B35,
  B165 (99 failed joins, 73 a whole turn apart), not solve the unsolved bars; the drive-in cap of 8 poses is a
  measured stop; `--processes` not re-measured on real bars.
