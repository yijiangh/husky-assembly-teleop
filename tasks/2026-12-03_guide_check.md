# Guide check: every planning call of the guide, headless (2026-12-03)

Status: **run and merged** (4 Dec). Written on a machine without ROS; on Linux every test passed first time, no
fixes needed: `-m base_planner` (refactor unchanged), the fake-planner walk and the real-planner drift test.

## First run (4 Dec, `261120_tolerance_autosolve`)

- First 2 actions: 5 calls solved, 10 s.
- Whole schedule: 428 parts in 48.5 min; 186 solved, 24 failed, 43 skipped, 178 not planned. Planning time: arm moves
  40 min (29 of them in the 12 failed ones, 75 to 180 s each), drives 6 min (failed ones stop at about 37 s), inserts
  and retreats about 1 s each.
- Failures: 11 drives to an action's start and one park drive (mostly Belle and B20/B34 in the way; a few hit a mocap
  marker as followed), the transfer and the way home of B42, B49, B52, B54, B56 and B165, and B47_J's insert.
- B165_J alone (`--actions B165_J`) solves its drive and transfer: robots start parked, so Belle, which holds B35 at
  that point in the full run, is out of the way. A run of actions from the middle of the schedule is not a fair test
  while another robot holds a bar.
- Added after the run: `times.png` with `--out`, and the note after a failed part says where the walk put the robot.

## Without ROS (not done)

The script imports `rclpy`, about ten message packages and `crl_husky`, though it starts no node. Found by tracing
the imports of `guide_check` (164 modules of the package load). ROS comes in four ways:

| Way in | Fix |
|---|---|
| `config.py` imports `rclpy.node` and `rclpy.exceptions` at the top. | Import them inside the function that reads node parameters. Small. |
| A plugin package's `__init__.py` imports its plugin and panel, so `plugins.arm_planner.planner` or `plugins.assembly_guide.parts` loads `plugin_api`, all of `robot_interface` and `viser`. | Move the headless code into `shared/`: the guide's `parts.py` and its four constants, the arm planner's `planner.py` and `problem.py`, the base planner's search, world, path, follow and algorithms, the motion planner's `work.py`, the process's `loading.py`. The largest piece. |
| `world/clearance.py` imports `world/measured.py`, which imports the robot interfaces; `plugins/arm_planner/planner.py` imports `robot_interface.arm` for `UR_JOINT_LIMITS`. | Constants into a module without ROS; the interface types for type hints only. Medium; how much `clearance.py` uses at run time is not read yet. |
| `plugins/base_planner/algorithms/base.py` imports `ament_index_python`. | Import it inside the function that finds the follower model's file. Small. |

? `crl_husky`: the base planner needs `config_resolver`, `base_model`, `follower_path`, `follow_sim` and
`pure_pursuit`. Whether these import `rclpy` themselves was not checked (the repo was not on the machine).

Do this only with the tests running: it moves many files and every import of them.

## As built
- `experiments/guide_check.py` (the world, the walk, the output, the command line) and
  `experiments/guide_check_plans.py` (`Planners`: the stow, the drive, the motion), tests beside them in
  `test/experiments/`.
- `plugins/base_planner/search.py`: `search_base` and the steps it is made of, moved out of `planner_plugin.py`, which
  imports them back.
- The script needs the workspace sourced: the planners' modules import `rclpy`, the message packages and `crl_husky`.
  No node or topic is made. `config.py` and `world/clearance.py` would have to change to lose that.
- After a failed stow the park's drive is still planned (the guide would stop that park as "not parked").
- A solved motion is also timed for its default motion time (`timed_route`), as the guide does; one that can't be
  timed is a failed row.
- Offsets are keyed on the robot's serial and the goal, so any subset of actions gives a stand the same offset.
- `--out` writes everything at the end; an interrupted run writes nothing.

## Goal

One command walks a process export in the guide's own order and makes every planning call the guide would make in
God mode: parks, drives, arm moves, inserts, retreats. No monitor, no simulation, no ROS node or topic. It says where
planning fails, how long each call took, and goes on after a failure.

```
python -m husky_assembly_teleop.experiments.guide_check PROCESS
    [--actions N|id,id] [--park on|off] [--workaround on|off] [--arm-planner on|off]
    [--perturb-base M,DEG] [--seed 0] [--out DIR] [--data DIR] [--verbose]
```

Exit code 0 when nothing failed, 1 on a failed part, 2 on bad input (as `assembly_plan_check`).

## Decisions

- **A new module, `experiments/guide_check.py`.** `assembly_plan_check` stays as it is: the quick arm-only gate, each
  movement from its design snapshot. The new check imports its helpers (`BaseOffsets`, `perturbed`, `select_actions`,
  `_captured`) instead of copying them.
- **The order is the guide's own list**: `schedule_parts(loaded, robots, transfer_as_free, park)`
  (`plugins/assembly_guide/parts.py`). No second ordering is written.
- **The check keeps one simulated world** in place of the live scene: each robot's base and joints, and the process
  bodies of the part's movement. A planned part moves it on: a drive puts the base on its goal, a move puts the arms on
  the path's last row.
- **A failed part does not stop the walk.** The world moves on as if the part had worked as the export has it (the
  drive's goal; the movement's authored end joints), and every later row of that robot until its next solved part
  carries the note "after <part> failed (base put on its goal)" or "(arms put on its authored end)". Any exception
  inside a part becomes a failed row with its text.
- **Base variance moves where a drive ends**, not where the design has the robot: after each drive or park the base is
  set to the goal plus a random offset within ±M metres and ±DEG degrees, seeded per robot and goal (`BaseOffsets`).
  The arm plans after it then start from a base that is off, as in the lab.
- **Servo passes, gripper parts, parts by hand and Mark done plan nothing** and are listed as such. A servo pass
  corrects against measured bars; offline there is nothing to measure. The retreat's tail replan is left out for the
  same reason.

## What each part runs

| Part | Calls, as the guide makes them | Guide code it mirrors |
|---|---|---|
| park | If the arms are not stowed: `plan_arms` to the stow joints. Then a base search to the parked pose, unless `base_arrived`. | `_park` |
| drive | Nothing when `base_arrived`. Else a base search to the action's start base. | `_drive` |
| move, free (`FREE_MOVES`, arm planner on) | For `IK_GOALS`: `solve_ik` at the base, then `unwrap_to_nearest` (not for a support approach). Else the authored joints. Then `plan_arms`, up to `AUTO_PLAN_TRIES`. | `_plan_on_arm_planner` |
| move, insert, retreat (the rest) | For `IK_GOALS`: `run_ik`. Then `run_plan` with its goal joints and `live_goal_poses(carried=None)`, up to `AUTO_PLAN_TRIES` for `FREE_SEARCHES`. | `_plan_shown` |
| not supported | A failed row with the reason (`UnknownMovement`). | `action_parts` |

Each arm call plans in the scene with stand-ins (`with_stand_ins`), on a `MirrorPool` mirror, as the plugins do.

## Changes to existing code

1. **Base planner: the search as one function.** The body of `work()` in
   `plugins/base_planner/planner_plugin.py:221-251` (`roomier_goal`, `end_margins`, `world.keeping`,
   `algorithm.plan`, `narrowed`) moves into a function the plugin and the check both call. Behaviour unchanged;
   `python3 -m pytest -m base_planner` must pass untouched.
2. **Nothing else changes.** The guide's `_plan_shown` and `_plan_on_arm_planner` are async and tied to the plugin
   context; the check repeats their order of calls (about 60 lines), every call itself a shared function. A slow test
   guards against drift (below).

## The simulated world

- Start: every robot at its parked pose (`park.yaml`) with stowed arms; a robot without one at the design base of its
  first action.
- Process bodies: `scene_bodies(process, movement, robots, "process/")` put into the scene for the part's movement,
  with their world poses, as `GuideLab.tick` does (`test/plugins/assembly_guide/test_guide_pipeline.py:197`). Use the
  process plugin's own helper instead if it has a pure one.
- `--actions` not starting at the schedule's first action: the robots start parked all the same.

## Output

- Progress, one line per part on stderr as it ends:
  `[ 37/412] 00:04:12  B21_H  drive to B21_H's start  ok  3.2 s  lattice, 2.41 m`
- At the end on stdout: the table (part, kind, planner, status, tries, seconds, note), counts and seconds per kind,
  then every failure again with its reason and the last 20 lines its planner printed.
- `--out DIR`: `results.json` (one record per part, the settings, the seed), `log.txt`, `times.png` (planning time
  per call in the walk's order, and per kind of call), `failures/` (each failed part drawn from above:
  `guide_check_views.py`), and each failed arm search saved with `save_problem` for
  `scripts/replay_arm_plan.py`. Refused inside the process folder. Nothing is written
  without `--out`; never point it at the Drive.

## Tests (`test/experiments/test_guide_check.py`, slow)

Planners replaced by fakes:
- the parts walked equal `schedule_parts`, with and without parking;
- a failed part: the walk goes on, the robot's next rows carry the note, the exit code is 1;
- a planner that raises gives a failed row;
- a drive whose base stands at its goal is skipped; a park with stowed arms plans no stow;
- the same seed gives the same offsets for any subset of actions.

Real planners:
- B20_J and B20_R all solved; the planner per movement is what `test_god_mode_runs_b20_j_and_b20_r` asserts for the
  guide (`arm_planner.rrt_connect` for the transfer and the way home, `tamp.` for the insert and the retreat). This is
  the drift test.

## Steps

1. Side branch off `core-port`.
2. Base planner: extract the search; `-m base_planner`.
3. `guide_check.py`: the world, the walk with fakes, the table and progress; its fake-planner tests.
4. The real calls per part kind; the drift test.
5. `--perturb-base`, `--out`.
6. Run it on the purged process, first two actions, then the whole schedule; note the times here.
7. `experiments/__init__.py` and `doc/lab/plugins.md`: one line each. Default set, then `-m ""`, merge.

## Open

- ? Which imports pull in `rclpy`. The base planner plugin module imports the robot interfaces; the extracted search
  should live in a module that does not (`plugins/base_planner/world.py` or a new file). `crl_husky.base_model` is
  needed for the follower model, so the workspace must be sourced, with nothing running.
- ? Robots start parked even when `--actions` starts mid-schedule; they should start where the design has them, a
  robot holding a bar at its hold (B165_J above).
- ? After a failed drive the base goes on the goal exactly; a solved drive ends on the goal moved for room
  (`roomier_goal`, a few cm). Putting it where the search aims would make the next arm move's start fairer.
- ? The end-of-run failure list leaves out each row's note (what blocked it), and saved problems are not named after
  their part; `results.json` has both.
- ? The check plans without the lab border, which the monitor's `obstacles` plugin adds: a drive may solve here and
  fail live. B172_J in `26127_tol_and_clearance` (7 Dec): solved here with a turn 8.5 cm from `border x max`, under
  the 10 cm margin; in God mode its searches got stuck at that turn. Add the border walls (`border_bodies`).

## Not in this task

- Executing anything: the executor's checks at commit, clearance while moving, compliant inserts.
- Servo passes and the retreat's tail.
- Writing solutions into a process copy (`assembly_plan_check --write-solutions` keeps that).
