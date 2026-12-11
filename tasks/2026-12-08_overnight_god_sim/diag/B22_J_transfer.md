# B22_J_transfer soft stop, 8 Dec 02:18 (sim): right tool into the base

Read-only diagnosis from the saved movement record
`runs/20261208_014937/movements/B22_J/B22_J_transfer.1.json` (plan rows, sent command, end joints), replayed offline
through the planner's check (core `SearchCheck`) and the monitor's clearance check (`BaseCollisionWorld.self_hit`).
Monitor 4b8c24a0, core 0395b55, tamp 362da46.

## 1. Root cause: candidate (b), the motion between two waypoints

The 147 waypoints are all free, but the straight joint move between waypoint 12 and waypoint 13 passes 3.35 mm into
the base, and nothing checked it.

| What | base_link vs right tool |
|---|---|
| Start (waypoint 0, loading posture) | 11.35 mm clear |
| Waypoint 11 | 0.64 mm clear |
| Waypoint 12 | 0.17 mm clear (planner check and monitor check agree: 0.167 mm) |
| Between 12 and 13, 59 % along | **3.35 mm overlap** |
| Waypoint 13 | 1.47 mm clear |
| Sent command, sample 46 (2.30 s) | 0.00 mm |
| Sent command, sample 47 (2.35 s) | 0.14 mm overlap (the log's "0.1 mm overlap", stop at 2.47 s) |
| Sent command, sample 56 (2.80 s), not reached | 3.30 mm overlap |
| Arms at rest after the stop | 0.30 mm overlap |

- Segment 12 to 13 is one coarse step: left elbow 9.97°, tools 9 to 12 mm; every other segment is at most 2.1°
  (median 1.28°). It is the only segment over 2.5°.
- The monitor's own swept check (`swept_check`, 0.01 rad), run offline on the saved rows, refuses the path:
  segment 12 (base_link with right tool) and segment 60 (base_link with right wrist 1, a graze of 0.02 mm).
- A second near miss sits at waypoints 60 and 61: base_link 0.25 to 0.30 mm from right wrist 1.

Why nothing caught it:

1. `Route._transfer_held` (`shared/assembly_planning/tamp_route.py`) returns `self.solved(path)` straight from tamp.
   The free searches go through `RouteSearch.ended`, which runs `swept_failure` when the run's Swept check is ticked
   (it was: `plan_swept_check` true); the held transfer never does. The box has no effect on held transfers.
2. The monitor's `HELD` options do not pass tamp's `dense_check_step_deg` (default 0 = off). The offline carry
   planner (`carry_search.py`) sets it to 0.1; the saved carry passes my swept check, the live plan does not.
3. tamp's `densify_dual_arm_path` aims at 1.5° steps but silently keeps a step it cannot split ("kept"). The 9.97°
   step is such a step.
4. Search and clearance both check contact only (`PLANNED_MARGIN = 0`), so the search may place a waypoint 0.17 mm
   from the base, and any bulge of the chord next to it is an overlap.

Candidates ruled out:

- (a) The pair is checked by the planner, with the same geometry: both checks give 0.167 mm at waypoint 12, and the
  planner's check flags the same samples of the command (47 to 59) as the monitor's.
- Retiming: the sent command stays within 0.011° of the plan's polyline (limit 0.05°). It followed the polyline into
  the base faithfully.
- (c) The start was 11.35 mm clear; a start in contact is refused anyway.
- (d) The arms at rest are 0.008° from the planned polyline (segment 12, 7 % along): the sim followed the plan.

Clearance margin: none here. A planned process motion runs with clearance `ARM_MOVE.stop_for(0) = 0`, and the self
check uses `min(margin, SELF_DISTANCE) = 0`. "Within 0 cm of itself" is a true overlap of the models, not a margin
stopping a valid path. The 5 mm `SELF_DISTANCE` only applies to jogs and arm planner moves.

The "max |goal - authored| 6.3137 rad" line (goal one whole turn from the authored one) is not the cause: the stop is
at 9 % of the path, 1 cm from the loading posture.

## 2. Specific to B22?

No. The gap is in every held transfer planned live with the BiRRT. B22 hit it because its "vertical" loading posture
starts 11 mm above the base, the search hugged the base, and one coarse step was left next to it.

In this run (robot against itself only, see 5):

- B20_J_transfer (395 rows, corners rounded): largest step 1.51°, swept check clear.
- B21_J_transfer (123 rows, corners not rounded): largest step 1.47°, no self hit.
- B22_J_transfer: as above.

"Corners not rounded" is not a reliable warning sign: B21 had it too and ran.

## 3. What an operator can do tomorrow, no code change

- Keep Exec's Clearance ticked. It is the only net for this, and it trips on contact, not before: on the real robot
  the tool would touch the base (here it came to rest 0.3 mm inside the model).
- After such a stop the arms rest in contact, so every new plan is refused with "the start collides: base_link with
  AT3R" (seen at 02:19:05, three tries). Resume, untick Clearance, jog the right arm a centimetre off the base, tick
  it again, then plan again.
- Planning again from the moved start gives another search and probably another path, but nothing checks it between
  waypoints either. Likely to work, not sure.
- Plan carry again with another class ("horizontal" or "back") starts the bar away from the base top. That makes this
  particular hit less likely; it does not close the gap.
- CDFM planner "prm" is not an option for this process: `prm/261207_sides_and_move_fix__B22/` holds only
  `carry.json`, no `roadmap.json.gz`, so it would be refused.
- Transfer workaround: its free search is swept checked (0.01 rad), so this failure cannot happen there, but the arms
  move without the bar.
- The Swept check box does nothing for held transfers.

## 4. Proposed fix (not applied)

1. `husky_assembly_teleop/shared/assembly_planning/tamp_route.py`, `Route._transfer_held`: after `held_search`
   returns a path, run `self.swept_failure(path)` when `self.search.swept_check`, and treat a failure as a failed
   try (next seed), as `RouteSearch.ended` does for free searches. This would have refused this path at segment 12.
2. Same file, `HELD`: add `"dense_check_step_deg": 0.1`, as `carry_search.plan_carry` does, so tamp falls back to
   the latest stage of its path that passes instead of handing out an unchecked one.
3. tamp `motion_planner/dual_arm_task_space_rrt/smooth.py`, `densify_dual_arm_path`: a step it keeps above
   `max_step` should be reported (`densify_profile["kept"]` is already counted) and shown in the monitor's plan note
   next to the rounding note.
4. Worth a decision: held transfers plan and stop at contact only. A small self margin in the held search (a few mm,
   `SearchCheck` has `self_margin`) would keep waypoints off the base so a chord's bulge has room.

## 5. Not verified

- Why tamp left the 9.97° step unsplit (IK between the two bar poses colliding, the continuity gate, or steps not
  smaller): inferred from `densify_dual_arm_path`; the plan's `info["densify_profile"]` is not logged or saved.
- Whether fix 1 or 2 still leaves a usable plan for B22 within the tries, or how often paths get refused: tamp was
  not run again (CPU kept for the sim).
- The replay scene has the robots at their recorded poses but the built bars without the run's placement
  (x -0.75 m), so only robot-against-itself results are valid. B21's replay showed bar-against-bar hits that are
  this artefact; path against built bars was not checked for any of the three transfers.
- The observer recording was not read: the record's end joints already place the arms on the planned polyline.
- How the arms got from the contact pose to 124° from the loading posture before the successful 02:20 retry
  (B22_J_transfer.2, 5 waypoints).
- Real robot: tracking error and stop latency are sim values here.

## Files

- `b22_setup.py`, `b22_replay.py`, `b22_segments.py`, `b22_fk.py`, `b22_others.py` in this folder: the offline
  replay scripts (set `REC=B20_J/B20_J_transfer.1.json` for another record).
- `b22_replay.json`, `b22_replay_mon.json`: per waypoint and per command sample distances, planner check and
  monitor check.
