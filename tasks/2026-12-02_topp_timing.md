# Timing paths without stop-and-go (TOPP-RA)

Branch `hs/topp-retime` (local, off `core-port` f287ac48), worktree `~/Code/ros2_ws_next/worktrees/husky-topp-retime`.
The timing alone: written on `hs/topp-timing` (off `hs/cdfm-review`, with tamp's planner work) and taken from there,
since it times any path and needs neither.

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

Not in scope: tamp, the shape of held paths (rounding them live is `hs/cdfm-review`'s `ce9d74aa`), `constant_speed`.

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
  transfer live with this code; the guide's `timed_route` off the loop (below).

## Numbers

- B35_J_transfer: 28.2 s / 24 stops -> 17.05 s / no stop; cubic peak 84°/s² (split 90), ~0.02° off the polyline
  (limit 0.05); 63 ms to time. B20_R_home: 19.2 s with stops -> 12.85 s, none; 30 ms. 3,000 smooth rows: ~0.5 s.
- Grasp error of B35 (two tool0 frames vs their start): 0.36 mm sent before, 0.38 mm now; it comes from rows
  168-174, 3.3-3.9° apart in joint space (median 1.2°): tamp's row spacing, not the timing.

## Before landing (2026-12-03)

Recorded moves, old timing against the same rows timed now (https://claude.ai/artifact/GP2xDJxejvTpcV1CcHE44K):
moves the limits held back take 35-40% less and never stop, but the cubic's acceleration peaks at 76-86 °/s²,
against 11-22 °/s² in the lab moves of 24 Nov (about 0.3 s at starts, ends and bends; UR's own `movej` default is
1.4 rad/s², ~80 °/s²). The fake lab's arms are UR's fake hardware: they read back exactly what the controller
commands, so a sim run checks the controller's cubic, never the arm. The observer's 20 Hz joints of 24 Nov follow
the old profile ~0.2 s late, within ~1° (its receive-time stamps jitter 19-204 ms: it cannot resolve acceleration).

- [x] A gentler default: the timing aims at TARGET_ACCELERATION (30 °/s²) and the controller's cubic is checked
  against SPLIT_ACCELERATION = JOINT_PATH_MAX_ACCELERATION (60 °/s², was 90). The six moves above take 0.3-1.1 s
  longer (B35's carry 20.0 s), still without a stop; their cubic peaks at 30-49 °/s².
- [x] The guide's `timed_route` off the monitor's loop: plans now come timed from the planners' workers and a motion
  time only stretches them (`2026-12-03_plan_timing.md`).
- [ ] Fake lab with the final code: a held transfer, an insert and retreat, a free move. (Went to the real lab
  instead, below.)
- [x] `toppra` 0.6.11 in the README's install lines; on the lab PC with the next install (its numpy).
- [ ] Lab: half acceleration, then full; `ros2 bag` of every arm's `joint_states` at full rate; old against new
  timing on the same held transfers (B35, B36), wrenches compared.
- [ ] `pytest -m ""`, merge into `core-port`, push.

Real lab, 2026-12-03 (Cindy, arm planner Commits, observer at 20 Hz in `~/.ros/assembly_observer/20261203/`):
- Both arms to Stow at x5 (131.2 s): moving 0.3-131.2 s without a stop, peak 4.5-4.7 °/s measured (4 °/s asked,
  within the observer's timestamp jitter), arrived within 0.01°.
- Both arms to the step's joints at x1, a straight move (22.6 s; rebuilding `retime` from the observed ends gives
  22.6 s): the lead joint ramps 0 -> 20 °/s in ~0.75 s as commanded (4.1/12.1/17.6/20.5 °/s measured against
  3.9/11.5/19.1/20.0 at 0.25-1 s), no stop, readings 135 ms behind the command and within ~0.45° after it (the
  jitter's size), 0.27° off the goal at 22.6 s, 0.01° 0.2 s later. Gripper forces changed only with the wrists'
  turning. Still to do: a held transfer at x1, and a `ros2 bag` of the joints to measure acceleration.

## Run the tests

From the worktree, with the venv and ROS sourced:
`PYTHONPATH=$PWD:$PWD/external/husky_assembly_tamp:$PYTHONPATH python3 -m pytest`. The worktree holds plain
copies of `data/husky_urdf` and `external/husky_assembly_tamp` at `core-port`'s pins.
