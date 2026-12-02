# Timing paths without stop-and-go (TOPP-RA)

Branch `hs/topp-timing` (local, off `hs/cdfm-review`), worktree `~/Code/ros2_ws_next/worktrees/husky-topp-timing`.

## Why

`retime` timed a path as rest-to-rest cosine runs and could only meet a limit by adding a stop. On the dense held
paths tamp gives, that is stop-and-go: B35_J_transfer (184 rows) ran 28.2 s with 24 stops. About 16 stops came from
the 0.05° corner limit at gentle bends, about 8 from sharp joint-space kinks. A stop never helps the bar: the grasp
error is ~0.4 mm whatever the timing (it comes from the rows' 1 cm spacing).

## What changes

`retime(path, duration)` keeps its interface and its guarantees, and works differently inside:

1. Curve: the planned polyline with each corner replaced by a circular arc, at most `BLEND` (half of `CORNER_CUT`)
   from the corner. A corner whose arc would be under `MIN_RADIUS` (a near reversal) is a stop.
2. Speed: TOPP-RA (`toppra`, MIT) along the curve, every joint within `JOINT_MOVE_MAX_SPEED` and
   `JOINT_PATH_MAX_ACCELERATION`; from rest to rest at the ends and at the stops.
3. Samples: every `SPACING` (0.05 s, was 0.2 s), positions and velocities from the curve itself.
4. Checks, unchanged in meaning: the controller's cubic between samples within `SPLIT_ACCELERATION` (else the
   limits are lowered and the path timed again) and within `CORNER_CUT` of the planned polyline (so the swept
   clearance check of the polyline still covers what runs); the arm's limits, 300 s, 10,000 samples, rest at the
   end, exact ends.

Not in scope: tamp, the shape of held paths (live rounding is `ce9d74aa`), `constant_speed`.

## Milestones (each reviewed by a subagent until graded GOOD)

- M1 `retime` on TOPP-RA + its tests (`test/shared/test_execution_retime.py`), `toppra` in `requirements.txt`.
- M2 Timing report: per movement, the speed along the path, the stops, which limit binds where, how far off the
  polyline; for held moves the grasp error of the sent samples. Old vs new on recorded movements.
- M3 Callers and the fake lab: the default and safety sets pass; B35 and other held transfers run on a fake-lab
  monitor without stops.

## Status

- M1 done, reviewed GOOD in round 2. Round 1 (NEEDS WORK) found: the cut was measured at 9 fixed points per interval
  (0.0585° escaped at 0.2 s spacing), `minimum` depended on the duration asked, quadratic curve building, stale
  comments. Now: the cut is an upper bound (points by travel, half-gap + bend, + `_SAME`), the share is settled at
  full speed, rows within `_SAME` = 1e-5 rad are one row (IK noise made stops), `Retimed.acceleration` says the limit
  kept.
- M2 done, reviewed GOOD in round 3. Round 1 (NEEDS WORK): the script crashed on retreat records, reported a
  grasp for free two-arm moves, judged recorded commands against the wrong acceleration, tests that missed wrong
  maths, a duplicated formula. Now: `MotionCommand.acceleration` is recorded, grasp only for `transfer_held` and
  `insert`, the cubic checked against scipy. Over all 305 records of the mock Drive: 95 reported, 210 say why, 0
  crash. The 24 recorded motions of run 20261130_171015: 496 s and 25 rests as sent, 397 s and none timed now.
- M3: B36_J ran live on the fake lab (8094): transfer 10.0 s asked and sent, 0 rests (16.0 s before), grasp within
  0.08 mm; load, servo, insert, retreat, home all fine. Exec's retime blocked the loop 73 ms, so `_corner_cut` now
  measures intervals in batches bounded by their running maxima, points CORNER_CUT/5 apart: B36 56 -> 39 ms, B35 46 ms,
  B20_R_home 17 ms. Reviewed GOOD in round 2 (round 1: a batch could grow to gigabytes). Open: B35 and one more held
  transfer live with this code; the guide's `timed_route` off the loop (see `2026-12-02_planner_failures.md`).

## Numbers

- B35_J_transfer: 28.2 s / 24 stops -> 17.05 s / no stop; cubic peak 84°/s² (split 90), ~0.02° off the polyline
  (limit 0.05); 63 ms to time. B20_R_home: 19.2 s with stops -> 12.85 s, none; 30 ms. 3,000 smooth rows: ~0.5 s.
- Grasp error of B35 (two tool0 frames vs their start): 0.36 mm sent before, 0.38 mm now; it comes from rows
  168-174, 3.3-3.9° apart in joint space (median 1.2°): tamp's row spacing, not the timing.

## Run the tests

From the worktree, with the venv and ROS sourced:
`PYTHONPATH=$PWD:~/Code/ros2_ws_next/worktrees/tamp-search-check:$PYTHONPATH python3 -m pytest`. The worktree holds
plain copies of `data/husky_urdf` and `external/husky_assembly_tamp` (from `husky-cdfm-review`); its overlay for a fake
lab is `worktrees/topp_overlay`.
