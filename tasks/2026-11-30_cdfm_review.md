# CDFM planner: merge onto core-port and review before it lands

Status (2026-11-30): merged, reviewed; the three must-fix items fixed (5a8e1839, 74e475b8, a5348968), default set
2942 passed. Not yet run in the fake lab or on a robot.

## Where

- Worktree `~/Code/ros2_ws_next/worktrees/husky-cdfm-review`, branch `hs/cdfm-review` (not pushed), off
  `origin/core-port` `bf779a6e` (25 Nov). The local `core-port` and `hs/experiment-debug` (saved bases, drive closer,
  arm planner time, mocap relay) are still being worked on in the main tree and are not in it.
- `d116954f` merges `origin/yh/cdfm-planner` `2b019b8c` (23 Nov): the held carry in the guide, the CDFM planner
  choice (`prm` by default), the insertion demo. tamp 2306271 -> 6cce02b; the core stays at core-port's a9fb0f2.
- `3a2a83a1`: a CDFM lattice test takes core-port's wording of a path refused as followed.
- tamp 6cce02b -> aae3fd7 (`hs/search-check` in `~/Code/ros2_ws_next/worktrees/tamp-search-check`, not pushed;
  reviewed by a subagent until graded GOOD):
  - 4373351, e8b2cd5: the roadmap's checks are the core's `SearchCheck` (0.55 vs 9.6 ms per check), with each gripper
    against every other shown tool (the monitor's CC.6); B21 (261008) built again: the same roadmap, 9.6 s for 48 s.
  - 1758b64, e8b2cd5: each step of a path starts Newton from the step before (`arm_branches_near`), the full solve
    near a straight elbow or wrist; tracking 3.6-4.0x faster, the same outcomes on 450 roadmap edges.
  - B34's carry from the station: 45.5 s (6cce02b), 36.1 s (fast check), 30.0 s (both); 22 s of it is now the
    post-processing (rounding the corners ~11 s). Plans differ from run to run with any version (parallel search).
  - ! Push tamp before this branch, and the tamp owner should agree.
- 30 Nov, the mock Drive's 261120_ rebuilt with 4373351 (`~/husky_fake_lab_cdfm/drive`, roadmaps under
  `data_experiment/cdfm_planner_benchmark/prm/261120___<bar>/`): cells 19 s, 34 roadmaps of 1000 nodes 7.0 min (median
  12 s), 34 carries 55 min (median 58 s); B37, B41, B43, B53, B55, B56 find no route within the tolerance (~62 mm
  needed), B57's goal cannot be held: the same with 6cce02b (B37, B56, B57 checked).
## How to test in the worktree

- `data/husky_urdf` is filled with `git archive` from the main tree's submodule (same commit): the tests need the URDFs.
- The venv's tamp is the main tree's, at core-port's pin. The worktree's tests put the pinned tamp first on the path:
  `PYTHONPATH=$PWD:~/Code/ros2_ws_next/worktrees/tamp-search-check:$PYTHONPATH python3 -m pytest ...`; 30 Nov with
  aae3fd7: default set 2966 passed, the slow roadmap, carry and tamp tests 148 passed. The fake lab's monitor imports
  `external/husky_assembly_tamp`, a plain copy of the pinned tamp (refresh it when the pin moves).
- 30 Nov: default set 2936 passed; `-m ""` 3155 passed, then the one failure above fixed.

## Merge decisions

- Guide and Assembly tab: core-port's IK choice (`ik_skip`, Next IK solution) kept next to the CDFM search settings
  (`run_search`) and the `plan_failed` events; a failed plan both offers the choice and is recorded.
- `tamp_route.ik_goal`: a roadmap transfer is solved next to its saved carry's end, else the movement's
  `ik_reference` (core-port), no longer `goal_joints`.
- Travel to load in the guide: `authored = spec.ik_reference`, then the saved carry's first row when the process
  leaves the loading posture open.
- `lattice.py`: core-port's version (it already reports where a path as followed hits).

## Open before it lands (from the 23-30 Nov checks)

- [ ] Drive in with the bar refused for B21 and B42 from the station (replayed offline on core-port and on
      hs/experiment-debug): the lattice finishes at one drive in, the follower check refuses that path, and the other
      drive in is never tried. Forcing the other side plans both in under 2 s. Fix in `lattice.plan`: after a refusal
      as followed, search again finishing at the other drive in. The base planner is the base planner owner's.
- [ ] B40 and B165: the saved carry's left shoulder lift is 167-193 deg, outside -270..+90; the guide passes the
      loading posture to the arm planner as it is, which refuses a target past the joint limits. Move lifts into the
      window by whole turns when reading the carry (`lifts_in_range` / `shoulder_lift_in_range` in the core), or plan
      the carries again inside it.
- [ ] Insertion demo zeroes the force sensors by itself (`run_compliant_hold`, `run_unscrew_retreat` with the bar
      gripped): against the operator-only zero rule. Decide: drop the automatic zeros, or keep the demo out of
      core-port.
- [ ] Station (-1.3, -1.9, 180 deg) is a placeholder; the 27 carries on the Drive were planned from (3.0, 0.5, 270 deg).
      From the new station the monitor's planner drives in 17 of 27 (B21, B26, B42, B54, B59, B165, B168, B169, B172,
      B173 refused).
- [ ] Defaults: `prm` as the run's CDFM planner; tamp's strict contacts on held transfers (B41, B43, B53, B55 may fail
      at the goal).
- [x] pyinstrument: only tamp's benchmark CLI needs it (checked by the reviewer); no change.
- [x] Live held transfers ran stop-and-go (B35: 24 stops in 28 s): the live plan was never rounded, only the saved
      carry is. `tamp_route.HELD` now asks tamp for `round_corners` (its defaults, at most 6 re-solves; the
      rebuild's carries took 1 in 23 of 27 bars, 5-15 s); the note says what it did. B35's rounded carry: 7 stops,
      20.8 s.
- [ ] `retime` stops at every bend over its limits (0.05° off the polyline, 90°/s²): slow down there instead, one
      speed for all 12 joints along the path; check the curve that is sent, or measure the grasp error, instead of
      the 0.05° corner limit (it was tuned on a free move; B35's grasp error is ~0.4 mm with or without stops).
- [ ] tamp: a wrist passing through wrist_2 = 0 zig-zags wrist_1/wrist_3 (B35 rows 123-124); keep the split
      continuous.
- [ ] Review findings: below.
- [ ] Merge the local core-port / hs/experiment-debug work in once pushed (saved bases vs the carry's planned base;
      "Drive closer first" vs the two drives with the bar), then `pytest -m ""`, then land.

## Review findings (30 Nov: three reviewers, top items checked by hand)

Must fix before landing:

- [x] **tamp bump breaks a failed held plan** (confirmed, reproduced): tamp 6cce02b `api.py:1148`, strict contacts on,
      calls `explain(known_goal)` with the monitor's `goal_conf`, a dict -> `ValueError` (joint name to float). A
      BiRRT held transfer stops after 1 of 3 tries, the servo fallback (`servo_route.py`) and `prm_goal_unholdable` show
      the ValueError instead of a reason. Affects core-port flows, not only CDFM. Fix: pass `goal_conf` as a list in
      `tamp_route.held_search`, or convert in tamp. A test that runs the real tamp on a failing held plan.
- [x] **Recovery hint moves the arms with the bar clamped** (confirmed): `assembly_guide/kinds.py` `carried_todo`,
      the Plan carry again hint and `_replan_end`'s detail send the operator from a failed drive with the bar to the
      travel to load (Redo, Prepare), a free move of both arms planned without the bar. Say to unclamp and remove the
      bar first, and refuse the travel to load while the action's hand parts are done or the grippers closed.
      Fixed: the hints say to take the bar out first; Prepare on any travel to load asks "are both tools empty?" (a
      second press) unless the operator said so for the action since its bar was last placed; Auto and God stop there.
- [x] **Insertion demo zeroes by itself**: `insertion_demo/parts.py:498` (unscrew retreat, bar clamped) and `:432`
      (Compliant); Zero F/T skips `zero_refusal` and records nothing.
      Fixed: no zero; under compliance the bar's measured weight comes off the arms (`bar_lift`); Zero F/T asks first
      and uses `zero_refusal` (the demo has no run, so a zero is a log line only). Also fixed from "should fix": free
      moves ask at Execute while the tools may hold the bar (a fresh monitor counts them as holding it), Stop ends a
      Release, base.sh's comment, monitor.sh allows another monitor.

Should fix:

- [ ] Saved carry cached in the guide (`plugin.py` `_saved_carry`): a carry changed by `plan_carry.sh` or another
      Roadmap root is not read again; Prepare may call the travel to load "nothing to move" at the old posture.
- [ ] Station not checked: `read_carry` does not refuse a carry planned from another station; `_off_station` warns
      only on the motion planner path, not the guide's arm planner.
- [ ] `prm` default with no fallback: processes without roadmaps (261120_, 261123_) refuse held transfers; old runs
      read back as `prm`. Keep `birrt` as the default until roadmaps exist, or fall back with a warning.
- [ ] tamp strict contacts and floor are on for every held plan, also the servo fallback near the mate; the monitor's
      own IK check allows those contacts and has no floor.
- [ ] Insertion demo: free moves (Transit, Stow, Load) run with the bar gripped, no grasp check; a stopped Release
      marks the tools empty after GRIP_TIMEOUT; `base.sh`'s claim that the relay refuses a second publisher is
      wrong (base.sh checks before it starts; the relay started later does not); `monitor.sh` refuses another
      monitor (the team allows several).

Low: the drive with the bar stops on a 0.5 s joint-state gap (`ctx.freeze`); `CarryReplan` copies up to 139 MB on
the main thread; two monitors share the replan and scene caches; seeded prm workers run at normal priority and
cannot be cancelled; `read_carry` lets `AttributeError` escape on a malformed file.

Fine (checked): part order with and without a station; nothing written under the Drive but an adopted `carry.json`;
the replan subprocess is reaped and killed with its group; leases and cancel paths in the demo; tamp call signatures
and info keys; pyinstrument is only needed by tamp's benchmark CLI, not by the monitor or `plan_process_carry.py`.

Insertion demo: the reviewer suggests landing it separately, after the CDFM planner (it needs `shared/assembly_tab`
from this merge; nothing in CDFM needs it), once its zeroing goes through core-port's path.
