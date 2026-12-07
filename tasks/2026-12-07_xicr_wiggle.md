# The calibration wiggle: the turning centre in the current arm pose

Goal: let Cindy drive with her arms in a pose other than stowed. The arm pose shifts the weight on the wheels and so
the turning centre (xICR). A short turn on the spot, the wiggle, measures it. The bar is taken as negligible; only the
arm posture counts.

Branch `yh/base_wiggle` off `core-port`, worktree `~/Code/ros2_ws_next/worktrees/husky-wiggle`.

## Earlier work this builds on

`tasks/2026-11-30_per_drive_follower_model.md` (on `hs/cdfm-review`, not in `core-port`):

- **The follower takes a model with a path**: done there as crl-husky `hs/drive-model` 3c257c2 (`BasePathModel` on
  `base_path_model`), not pushed. It replaces the parameter callback first planned here: the model travels with the
  path, so follower and planner cannot disagree.
- **Study part 1** (13 real spins of Cindy, stowed): one wiggle gives xICR to about ±1 cm, set by slip from spin to
  spin, not by MoCap noise. Spins read ~5 mm smaller than drives.
- Still open there: the monitor sending the model (its step 2), the model store (step 3), the carried drive using it
  (step 5).

## Decisions (user, 2026-12-07)

- The wiggle turns ±45°, after the arms went to their pose.
- It does not live in `base_exp`: it will later run during assembly. So its code is in `shared/`, and a small plugin
  of its own gives it a panel.

## The run

v = 0 throughout, arms holding their pose:

| Step | Command | Time |
|---|---|---|
| 1 | stand | 0.5 s |
| 2 | +15°/s | 3 s |
| 3 | stand | 0.5 s |
| 4 | −15°/s | 6 s |
| 5 | stand | 0.5 s |
| 6 | +15°/s | 3 s |

13.5 s, 90° turned each way, ending near the start heading. Angle, turn rate and pause are settings. Open loop on
time; the run aborts once the measured heading passes the checked sweep (the angle plus 10°).

## The estimate

From MoCap alone, so the command delay and stalls over Wi-Fi do not enter:

- In the robot's frame, over steps of 0.5 s of the recorded poses (shorter ones let yaw noise bias the fit): sideways and forward travel against the angle
  turned, least squares over the steps that turn.
- **Turning centre** = sideways travel per radian turned: the geometric offset the follower and the planner use.
- **Sideways offset** = forward travel per radian turned: how far the turning centre lies to the left of the tracked
  point. The model has no term for it; reported only.
- **Steering efficiency** = angle turned / angle commanded, over the whole run; a command counts for at most the
  platform's 0.5 s timeout.
- **xICR** as crl-husky's model files define it = turning centre × steering efficiency.
- Turning centre also per turn direction, and the fit's R².
- Checks: the two directions agree within 1 cm, else "repeat".

## Code

Milestone 1, plain math, no ROS:

- `shared/base_wiggle/wiggle.py`: the settings, `command_at(settings, seconds)`, the poses the ideal robot turns
  through (for the clearance check and the preview), and the estimate from recorded poses and commands.
- Tests in `test/shared/`.

Milestone 2, the run and its panel:

- `shared/base_wiggle/run.py`: `run_wiggle(ctx, run)` on a `WiggleRun(serial, settings)` the caller keeps (readable
  after a cancel), and `sweep_problem` to call first: lease, clearance (`BASE_DRIVE`), the commands every
  tick, MoCap-lost and e-stop stops, the recording, the estimate. Any plugin may call it; the assembly guide later.
- `plugins/base_wiggle.py`: a panel: robot, angle, turn rate, Start (asks first, `SecondPress`), the result below the
  buttons. The run is saved with the arms' joint positions and the estimate, under
  `data_experiment/base_wiggle` on the Drive (the user creates the folder; Record is off without it).
- Tests in `test/plugins/base_wiggle/` through the fake robots; docs in `doc/lab/plugins.md` and the README line.

Then: a wiggle in the fake lab with a sim model `xICR:=-0.10`, expecting −10 cm ± 1 cm; on Cindy, stowed first, which
must match her `base_model` within about 1 cm before another pose is trusted.

## Open

- Using the value: the monitor sends it with the path (`BasePathModel`), the planner checks with it. Needs crl-husky
  `hs/drive-model` landed.
- Where measured models are stored (per robot and arm pose).
- Speed: the wiggle measures at v = 0; drives may meet a turning centre ~5 mm off.

## Status (2026-12-07)

- Committed on `yh/base_wiggle`, not pushed: 80567de7 (schedule and estimate), cc59366d (run and panel), 8c547669 (a
  reviewer's findings fixed). Tested through the fakes only.
- Runs land in `data_experiment/base_wiggle/<serial>/<date>_<time>_wiggle_<sim|real>/`.
- Fake lab, Cindy alone, sim model `xICR:=-0.10` (steering efficiency 0.979), fake Motive's noise, default wiggle:
  xICR -10.0 cm, turning centre -10.2 cm left and right, steering efficiency 0.979, no problem flagged; saved under
  the scratch Drive's `data_experiment/base_wiggle/a200-0806/`. Start was pressed by a script calling the button's
  callbacks, not in a browser.
- `data_experiment/base_wiggle/` exists on the real Drive and on the scratch Drive.
- Not done: the panel looked at in a browser, anything on a robot.
- Not verified: the real platform's command timeout (the simulator's is 0.5 s).

## The store, the planner and the follower (2026-12-07, branch `yh/base_wiggle_store`)

Decisions (user): every wiggle is stored; with the arms out of stow a wiggle is needed, and the base planner uses it
without complaint while the arms did not move since; the follower uses it too.

- **Real runs, Cindy:** stowed turning centre +0.7 cm (15°/s, 4 runs) and +1.0 cm (30°/s, 3 runs), steering efficiency
  0.975; carry pose -12.8 cm, efficiency 1.10, xICR -14.1 cm (4 runs). Her model file says xICR -1.7 cm: her base frame
  calibration was redone on 10 Nov, after the 30 Oct spins it was fitted on (cause of the shift not confirmed).
- **Store:** `shared/base_wiggle/store.py`; the run folders' `experiment.json` are the store, written for every done
  wiggle (Record only adds the recording). A wiggle holds when it is the robot's newest of the same kind (real or
  simulated), done without a problem, under 12 h old, and no arm joint moved over 3°.
- **Planner, arms out of stow, a wiggle holds:**
  - the follower takes a model (it listens on `base_path_model`, crl-husky `hs/drive-model`): planned for a follower
    with the wiggle's xICR and steering efficiency, the path sent as `BasePathModel`;
  - it takes none (today's robots): the wiggle as the true turning centre, the follower simulated on its own model.
    With Cindy's carry numbers only near-straight drives and small turns plan; the rest is refused as not finishing.
- **Fake lab** (sim base xICR -0.141, steering 1.10, arms at the carry pose, the follower from `hs/drive-model`):
  wiggle -12.8 cm / xICR -14.1 cm; two drives of 2 m with turns planned in model mode, the follower logged the model,
  both ended 1 mm and 0.1° from the goal. Start, plan and commit were made by a script, not in a browser.
- crl-husky `hs/drive-model`: `jg/ros2` merged in locally (d487918), built in `worktrees/drive_model_overlay`; not
  pushed, not on the robots.
- Open: the follower uses xICR as a geometric offset (1.3 cm off the turning centre at efficiency 1.10; the planner's
  simulation has the same); the store is read once at start; nothing of this branch has run on a real robot.

## First real carry-pose drive (2026-12-07 17:10)

Cindy with crl-husky `hs/drive-model` (uploaded to her only, built there), the monitor from `yh/base_wiggle_store` with
the new message through overlays.

- Wiggle in the carry pose: turning centre -12.5 cm, steering efficiency 1.10, xICR -13.8 cm, left offset -2.5 cm, no
  problem.
- Plan: lattice, 2.26 m, "xICR -13.8 cm from the wiggle, the follower drives with the wiggle's model".
- Her follower logged the model with the path (x_icr -0.138, steering 1.104) and reached the end in 18 s (planned
  15.6 s); the monitor's run ended "done".
- Not recorded: the drive itself (Record was off), so its tracking error is not known.
