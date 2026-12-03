# Guide check: every planning call of the guide, headless (2026-12-03)

Status: **written, never run**. Branch `jg/guide-check`, pushed. Built on a Windows machine without the venv, ROS or
the core submodule: only `py_compile` passed, so the code commit breaks the tests-before-commit rule on purpose (agreed
with JG, 3 Dec). The work goes on from a Linux machine with ROS. Steps 1 to 5 below are written; step 6 (the first
run) and step 7 are open.

## Continue here

Expect first-run errors; nothing below has ever been imported. In this order, so a failure points at one part:

1. `python3 -m pytest -m base_planner`: the refactor (`search.py`). Must pass with no test changed.
2. `python3 -m pytest -n 0 test/experiments/test_guide_check.py -m ""`: the walk with fake planners.
3. `python3 -m pytest test/experiments/test_guide_check_plans.py -m ""`: the real planners and the drift test.
4. `python3 -m husky_assembly_teleop.experiments.guide_check "$P" --actions 2 --verbose`, then the whole schedule
   with `--out <a scratch folder>`; note the times under "Open".
5. Step 7 of "Steps": the docs, the default set, `-m ""`, merge.

Where an error is most likely:
- **The core's signatures.** `Scene`, `Scene.put`, `Scene.remove`, `world_poses`, `link_pose`, `RobotObject`,
  `Target.joints` and `Pose` were read from a sibling checkout of the core, not the pinned commit.
- **Guesses in the real-planner tests**: the part labels (taken from `test_guide_pipeline.py`), that each of B20_J's
  and B20_R's movements solves from its own design start, the drive test's start 1 m behind B20_J's base, and the
  timeouts (600 s and 300 s).
- **The fake-planner tests lean on the purged process**: B20_J's shown transfer has target joints, and a robot B20_J
  does not use has a parked pose and stow joints.
- **One mirror pool for both arm planners** (`Planners._mirrors`): each call syncs before use. If the walk's bodies
  and `scene_for`'s do not share geometry, the mirror rebuilds bodies at each switch: slower, still correct.
- **`_captured`** redirects file descriptor 1; the tests that plan run `main` with `--verbose`, so it is not exercised.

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
  carries the note "start assumed: <part> failed". Any exception inside a part becomes a failed row with its text.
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
- `--out DIR`: `results.json` (one record per part, the settings, the seed), `log.txt`, and each failed arm search
  saved with `save_problem` for `scripts/replay_arm_plan.py`. Refused inside the process folder. Nothing is written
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
- ? How long the whole schedule takes. Arms only, 18 actions took 4 to 13 minutes. Parking adds up to two stows and two
  drives per action. Parts are chained through the world, so the first version runs them one after the other.
- ? Whether robots should start parked or where the design has them at the first action.

## Not in this task

- Executing anything: the executor's checks at commit, clearance while moving, compliant inserts.
- Servo passes and the retreat's tail.
- Writing solutions into a process copy (`assembly_plan_check --write-solutions` keeps that).
