# Saved bases become run settings; a run takes its settings from another run (sim to real)

Status (2026-11-30): decisions made with the user (below); Parts 1 to 5 done, on `hs/run-settings-transfer`; Part 6
waits for the lab. Replaces the saved bases of `829d24ea` (its spec `tasks/2026-11-23_saved_bases.md` lives on
`hs/saved-bases` only).

Done:

- Part 1: `core-port` reset to `origin/core-port`; `hs/experiment-debug` rebuilt (old tip tagged
  `hs/experiment-debug-before-rebuild`), full suite passed; core `a358ddd` reverted on the core's `main` (`dbf0164`),
  pushed.
- Parts 2 to 5 as below, with these changes from the proposal:
  - a base offset is a plain tuple (`BaseOffset`, with `offset_of`, `offset_target`, `offset_text`, `offset_drive` in
    `shared/process_contract.py`), not a dataclass;
  - the environment rule goes one way: a monitor that does not simulate never continues a simulated run; a
    simulating monitor may continue any run, which it then marks `sim` (old mock-Drive runs carry no mark);
  - New run already took the offered run's settings but its offsets and Retreat compliant (unchanged); Take settings
    is what brings the offsets.

## Why

Saved bases keep an operator's base per action in `<process>/saved/<action>.json` and drive there in every later run,
on by default. Against the core (`external/scaffolding_assembly_core/doc/process_format.md`):

- **Stale is never executed** (§3.2): a stale solution is shown, never run. A stale saved base (`older export`) is
  only shown amber and still driven to. This happens today: `261120_/saved/B40_J.json` was saved against an older
  `B40_J` than the one exported now.
- **The run is the monitor's product** (§1, principle 3). An operator's adjustment for one run belongs in the run, as
  the grasp offsets already do (`RunSettings.grasp_offsets`, `runs/<run>/run.json`).
- A save on the mock Drive is copied onto the real Drive by itself (`copy_to_real_drive`); AGENTS.md says such
  results go to the real Drive with the user.

A base offset still overrides a base the process gives (§10.1, "the process wins"), as a grasp offset overrides a
grasp. It follows that precedent: one run's operator choice, recorded in the run, never the process.

What the user wants:

- Nothing an operator finds is written into the process folder outside `runs/`.
- What a run learned (a simulation run above all) can be taken into another run (a real one): **every run setting**,
  base offsets and grasp offsets included.

## Where things stand (checked 2026-11-30)

| What | Where | Pushed? |
|---|---|---|
| `829d24ea` saved bases | `hs/saved-bases` (worktree `worktrees/husky-nov24-fixes`) | no |
| `24e3206f` merge into `core-port` | local `core-port` (checked out in `worktrees/husky-drive-closer`, clean) | no: `origin/core-port` is `bf779a6e` |
| `c0d22242` merge of that `core-port` into `hs/experiment-debug` (parents `456e8354`, `24e3206f`); then `5e2d0877`, `9d0ef7e6` | `hs/experiment-debug` | no |
| `daa6891f` relay carry-over, on top of `5e2d0877` | `hs/relay-calibration-carry-over` (an archive; it holds the saved-bases merge too) | no |
| core `a358ddd`: `saved/` in the layout | core `main` (its tip) | **yes**; not in the pinned core (`a9fb0f2`) |
| `saved/B40_J.json`: sim, run `20261123_114137` (mock Drive only), saved against an older `B40_J` | real Drive `data_design_study/261120_/` | synced |
| `saved/B52_J.json`: real, run `20261126_122210`, written by "live record (read-only probe)", not the button; matches today's `B52_J` | real Drive, same folder | synced |
| `saved/B40_J.json` | mock Drive `~/husky_fake_lab/drive/.../261120_/` | local |

`run.json` does not say whether a run was simulated (`RunInfo` has no `environment`); no run on either Drive has it.

## Part 1: keep saved bases out of `core-port` (git)

The merges were never pushed, so they can be undone without revert commits.

1. Keep the work: `hs/saved-bases` stays as it is (an archive).
2. `core-port`: back to `origin/core-port` (`bf779a6e`). It is checked out in `worktrees/husky-drive-closer` (clean):
   `git -C ../../worktrees/husky-drive-closer reset --hard origin/core-port`, after checking no session works there.
3. `hs/experiment-debug`: rebuild from `456e8354` (the merge's first parent; it already holds `bf779a6e`) and
   cherry-pick `5e2d0877` and `9d0ef7e6`.
   - Expect conflicts in `plugins/assembly_steps/panel.py` (hunks beside the Save base ones) and in
     `doc/lab/plugins.md` (the `assembly_steps` paragraph): keep `5e2d0877`'s Arm planner time, drop Save base.
   - Tag the old tip (`hs/experiment-debug-before-rebuild`) until the rebuild passes `pytest -m ""`.
4. `hs/relay-calibration-carry-over` stays an archive and is never merged as it is: it holds the saved-bases merge.
   If the carry-over is ever wanted, cherry-pick `daa6891f` alone.
5. Core: `a358ddd` is pushed, so revert it on the core's `main` (a new commit: "`saved/` is not part of the format;
   an operator's base is a run setting"), push it, with the user's OK. The pin here does not need to move for it.

## Part 2: base offsets, a run setting like the grasp offsets

Everything follows the path the grasp offsets take; reuse it rather than add a second mechanism.

### The data

- `RunSettings.base_offsets: tuple = ()`: `((action, forward mm, left mm, turn deg), ...)`, the action's start base
  relative to **Rhino's base for it, as placed**, in that base's frame (x forward, y left, about z).
  - The same shape as `grasp_offsets`, and the line the panels show already ("69 mm forward, 6 mm right, −0.4°").
  - Relative to the placed Rhino base, so a placement change needs no extra maths (`_unplaced` goes).
  - `__post_init__` and a `base_offset_map` property as for `grasp_offsets` (`SETTING_TYPES` follows the fields by
    itself); a `base_offsets_problem` in `_settings_problem` (`assembly_run/writes.py`), as the grasp offsets have.
- `doc/design/run_record.md`: the field, one row. As-built reports copy the settings as they are, so it shows there.

### Saving one (Save base, in the guide and the Assembly tab)

- The buttons, their place, the second press (`SecondPress`) and their refusals stay.
- `ProcessContract.request_save_base(action, serial, ...)` computes the offset of the live base from the placed Rhino
  base and sets `process.base_offsets`; nothing is written into the process folder.
  - ! Refused while a step runs, as the grasp box's Apply is (`process/plugin.py`, `request_grasp_offsets`):
    `request_settings` refuses non-grasp keys then, and the follow-up would put the run's old offsets back in the
    panel without a word.
  - Refused for an action with no base at its start.
- `ProcessContract` gains `base_offsets` and `request_base_offsets(offsets)` (run → panel, when a run opens), as for
  the grasp offsets.
- `assembly_run` follows the panel into the run as `_follow_grasp_offsets` does: generalise that function to both
  rather than copy it. `_new_run` (`writes.py`) takes the panel's base offsets when there was no run, as it does the
  grasp offsets.
- Both buttons record the same event, `save base`, with the action, the robot, the live base and the arm joints (today
  the guide records `guide` with `data.event = "save base"` and the Assembly tab `save_base`).

### Using them

- `ProcessContract.drive_target(action, rhino)` keeps its one rule (the free function `saved_target` becomes the
  offset rule): the offset applied to the placed Rhino base, else Rhino's. Callers do not change (guide
  `drive_base`, `DriveKind`, Plan › Base › Load: Step); the base planner's message names the offset or Rhino's.
- The process panel's fixed chip line stays: `base offsets: B52_J`, the offset on hover.
- `Reset base` (second press) beside the chip line removes the selected action's offset, as the grasp box's Reset
  does.
- The **Saved bases** box and the guide's Base target row go (decision 1 below).

### Never stale

A run is made on one export, so an offset inside a run cannot go stale. It can go stale only when settings move from
one run to another; one rule, in `runs.py`, used on every move:

- `settings_for(settings, source: RunInfo, hashes) -> (RunSettings, dropped)` drops:
  - each base offset whose action file's hash differs between the source run (`action_hashes`) and the loaded export;
  - each grasp offset whose hold **or** its release action changed (the offset moves both, `process/grasp_offset.py`).
  It returns the dropped ones, to name.
- Used by Continue on another export (`_open` takes the offered run's settings and `new_run(continued_from=...)`
  carries them unfiltered today) and by Take settings (Part 3).
- New run keeps its rule (`writes.py` `_new_run`): grasp offsets, base offsets and Retreat compliant never carry over
  by themselves; Take settings is the way to bring them.

## Part 3: Take settings from another run

### The button

- In the `assembly_run` panel, under the Run buttons, fixed: a dropdown **Settings from** (every other run of this
  process folder, used last first, each as `20261123_114137 · sim · 1 action changed`) and **Take settings**
  (`SecondPress`: "Take settings?").
- The line below the buttons says what happened: `took 19 settings from 20261123_114137 (sim); not taken: B40_J base
  offset (action changed), placement (actions done)`.

### What it does

- Takes **every run setting** the source run's `run.json` holds, Retreat compliant included, and only the keys it
  holds: read from its raw JSON, since `read_run` fills in the defaults (run `20261126_122210` has 20 keys, no
  `arm_plan_time`).
- Each key is checked alone (`_settings_problem`); one that fails is named as not taken, the others are taken.
- The offsets go through `settings_for`.
- The placement only while no action of this run is marked done. Take settings checks this itself:
  `request_settings(placement=...)` does not, and the panel's Apply asks a second press instead.
- Refused while a step runs, and during an offer (Continue or New run first).
- Recorded: a `take_settings` event (the source run, its environment, what was taken, what was not, and why), and the
  run's `settings` event as for any change. The placement and offsets reach the process panel through the existing
  `_follow_placement` and `_follow_*_offsets`.

## Part 4: simulated and real runs

`run.json` gains `environment` and `ros_domain` (`drive.environment`), as the other files the monitor writes:

- `sim` once any base or arm is simulated or the relay reads a simulation, as the observer decides it (`simulating`,
  now in `plugins/assembly_observer/plugin.py`; move it to `shared/` so both use it). Once `sim`, it stays `sim`:
  the run rewrites `run.json` when it turns.
- A run without the key counts as real (`marked_sim`), the monitor's usual rule.
- ? The monitor only ever knows "sim" for sure: a part counts as real until its simulation announces itself (once a
  second, `robot_interface/simulated_parts.py`). So the offer cannot be filtered reliably at Load. Proposed:
  - the offer's chip and the Settings from dropdown name each run's environment;
  - Continue (and the offer) re-check once `simulating` turns: a monitor that is simulating never continues a real
    run, and one that is not never continues a run marked sim, refused with the reason.

### Getting a sim run to the lab

The mock Drive is local to the PC that runs the simulation; the lab PC sees only the real Drive. Following AGENTS.md
("results that should last are rerun or copied onto the real Drive with the user"):

- `scripts/fake_lab/copy_run.sh <run>` copies `~/husky_fake_lab/drive/<process>/runs/<run>/` into the same process
  folder's `runs/` on the real Drive.
  - It writes `"environment": "sim"` into the copy's `run.json` when it has none (runs from before this change), so
    the copy is never taken for a real run.
  - It refuses when the process folder is missing there or the run folder exists, and creates nothing but the run
    folder (inside an existing `runs/`).
  - Run by the user, or by an agent with the user's OK.
- In the lab: New run, then Settings from that run, Take settings.
- `copy_to_real_drive` goes.

## Part 5: what goes

- `plugins/process/saved_bases.py`: `read_saved`, `save_base`, `copy_to_real_drive`, `_unplaced`, the `saved/` folder
  and `SAVED_FORMAT`. `rhino_base` and `_floor` stay, next to the offset maths.
- `shared/process_contract.py`: `saved_bases`, `use_saved_bases`, `request_use_saved_bases`, the module docstring's
  lines on them; `saved_target` becomes the offset rule; `SavedBase` becomes `BaseOffset` (`action`,
  `forward_mm`, `left_mm`, `turn_deg`, `text()`).
- `plugins/process/plugin.py`: its docstring's saved-base lines, `USE_SAVED_BASES`, the Saved bases box and its
  per-action chips (the chip line stays, for the offsets).
- `plugins/assembly_guide/plugin.py`: the module docstring, the Save base hint and note texts, the Base target row.
- `plugins/assembly_steps/`: the Save base hint and note texts.
- `plugins/base_planner/panel_plugin.py`: Load: Step's message branches.
- Docs: `doc/lab/plugins.md` (`process`, guide, `assembly_steps`, Plan › Base, `assembly_run`), `doc/glossary.md`
  (**saved base** → **base offset**, one sentence).
- Memory: `saved-bases-auto-copy` is obsolete once this lands.

Since Part 1 drops `829d24ea` from `core-port`, most of this is never written on the new branch: build Part 2 on
`origin/core-port`, taking from `829d24ea` only what is reused (the Save base buttons, `rhino_base`, the chip line,
`drive_target`'s callers). The list is the check that nothing of the file-based version comes along.

## Part 6: the files already on the Drive

- `saved/B40_J.json` (sim, 23 Nov) is stale: saved against an older `B40_J` than today's export (run
  `20261126_122210` was made on today's). Drop it; find B40_J's base again in a sim run if it is still needed.
- `saved/B52_J.json` (real, 26 Nov) matches today's `B52_J`: 34.3 mm back, 7.7 mm right, −2.17° from Rhino's.
  Proposed: in the next real run, drive B52_J's robot there and press Save base, rather than hand-editing a
  monitor-written `run.json`. Keep the numbers here until then.
- Then delete `261120_/saved/` on the real Drive and the mock Drive's copy.
- ! Both steps touch the real Drive: only with the user's OK, file by file.

## Tests

- `test/shared/` (runs): `settings_for` drops the offsets of changed actions (a grasp's release included) and keeps
  the others; a `run.json` without `environment` reads as real; `base_offsets` round-trips through `run.json`.
- `test/plugins/process/`: Save base sets an offset relative to the placed Rhino base; the drive target moves with
  the build; refused while a step runs; Reset base removes it; nothing is written outside `runs/`.
- `test/plugins/assembly_run/`: Take settings takes every key the source has and only those; one bad key is skipped
  and named; the placement is skipped once an action is done; changed actions' offsets are dropped and named; refused
  while a step runs and during an offer; records `take_settings`. Continue on another export drops the changed
  offsets. A simulating monitor refuses to continue a real run, and the other way round.
- `test/plugins/assembly_guide/`, `assembly_steps`, `base_planner`: the drive goal, Load: Step and the two presses,
  with offsets; both buttons record `save base`.
- `scripts/fake_lab/copy_run.sh`: a test on `tmp_path` roots (refusals, the `environment` stamp).

## Order

1. Part 1 (git), with the user.
2. Side branch off `origin/core-port`, `hs/run-settings-transfer`, in a worktree under `worktrees/`.
3. Parts 2, 4, 3, 5 in that order, each with its tests (`-n 0` on the files changed, then `-m process`,
   `-m assembly_run`, `-m assembly_guide`, `-m base_planner`).
4. Try it on the mock Drive with the simulation: save B40_J's base in a sim run, New run, Take settings, drive.
5. `pytest -m ""`, merge into `core-port`, push; then merge `core-port` into `hs/experiment-debug`.
6. Part 6 with the user.

## Decisions (user, 2026-11-30)

1. The Saved bases switch goes; Reset base per action.
2. An offset from Rhino's base, not a pose.
3. Drop B40_J (stale); save B52_J again in the next real run (34.3 mm back, 7.7 mm right, −2.17°).
4. Core `a358ddd` reverted now.
5. Take settings copies every run setting.
