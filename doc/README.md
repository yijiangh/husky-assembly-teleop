# Documentation

To install and start the monitor, begin with the [README](../README.md). `setup/` and `lab/` hold everything else
needed to run the new monitor.

## setup/: getting a PC ready

| Doc | What it covers |
|---|---|
| [monitor_pc_setup.md](setup/monitor_pc_setup.md) | For a coding agent setting up the new monitor on another lab PC, beside the old monitor: what is new (repos, apt and Python packages, the Zenoh router, time sync, ssh keys, the Drive), the steps, the checks and what to report. |
| [experiment_data.md](setup/experiment_data.md) | The project's Drive: pointing the monitor at it, where runs and calibrations go, sim and real data, who creates folders there. |
| [old_monitor.md](setup/old_monitor.md) | What changed from the old monitor, running it, and migrating a workspace to the new one. |

## lab/: running the robots, real or simulated

| Doc | What it covers |
|---|---|
| [plugins.md](lab/plugins.md) | The UI's panels, your own layout, the Assembly tab, the phone page, launch examples, and every plugin in detail. |
| [real_lab_test_manual.md](lab/real_lab_test_manual.md) | The real robots from a control PC on the lab network (the RobotX PC or a laptop): the one-time setup (router, time sync, ssh keys), the robots' launches, read-only checks, tests in the air, then the first three bars step by step; `scripts/real_lab/tmux.sh`. |
| [fake_lab_test_manual.md](lab/fake_lab_test_manual.md) | The same test against three simulated robots, a fake Motive and the relay on one PC, isolated on Zenoh; known issues; `scripts/fake_lab/tmux.sh`. |
| [real_lab_short_manual.md](lab/real_lab_short_manual.md) | The real-lab test, short: what runs where, the plain commands to start it (`scripts/lab_tmux.sh real` types them into tmux panes), the steps of the first three bars. |
| [fake_lab_short_manual.md](lab/fake_lab_short_manual.md) | The fake-lab test, short: the plain commands on a laptop in its own domain, a scratch Drive, what differs from the lab. |
| [insertion_demo_manual.md](lab/insertion_demo_manual.md) | The demo-hall setup: Cindy alone over an Ethernet cable, no mocap (`husky_fixed_base`), one bar in and out on demand with the `insertion_demo` plugin; `scripts/insertion_demo/tmux.sh`. |
| [insertion_demo_sim_manual.md](lab/insertion_demo_sim_manual.md) | The demo's dry run: the same scripts and buttons against a simulated Cindy on one laptop, step by step with what to expect, the interruptions included; `scripts/insertion_demo/sim_tmux.sh`. |
| [arm_sync_test_manual.md](lab/arm_sync_test_manual.md) | Cindy's two arms through the arm relay, on the real robot before `yh/dual_arm_sync` lands: starts, holds, speed sliders, stops and restarts with empty tools, then one bar. Builds on the short manual. |
| [lab_tools_test_manual.md](lab/lab_tools_test_manual.md) | The operator's tools (the tool0 jog, the live plots, the relay's base offset, Check tool0, Rhino bar lines, the Exec plots, the compliant parts and more), tested in simulation and on a robot. |
| [simulation_manual.md](lab/simulation_manual.md) | Simulated robots and mocap: one robot, several, realistic mocap, base experiments, every argument, what is not simulated. |
| [bar_check_manual.md](lab/bar_check_manual.md) | Measuring the joints on built bars by hand with `scripts/bar_check.py`: what to measure, the bar list, which joint to nudge, the log in the process folder. |
| [phone_manual.md](lab/phone_manual.md) | The phone page: connecting a phone, what each tab is for, what to do after a stop, troubleshooting. |
| [mocap_relay.md](lab/mocap_relay.md) | The mocap relay: topics, calibrations, the lab frame and how it follows Motive's frame, rigid bodies in Motive, launch arguments, simulated inputs, what changed from the old monitor's direct NatNet. |
| [ur_frames.md](lab/ur_frames.md) | The UR arm frames our URDFs must keep, the pendant's TCP at tool0, what the health `tcp` and `URDF` chips mean and how to fix them. |
| [calibration_manual.md](lab/calibration_manual.md) | Base calibration with the `calibration` plugin: what you need, every step and its checks, resuming a run, the session files, solving again offline. Work in progress. |
| [floor_calibration_manual.md](lab/floor_calibration_manual.md) | The floor calibration with the mocap probe: when, the steps, what every chip and number means, after a Motive recalibration, troubleshooting. |

## experiments/: planning, recording and analysing experiments

| Doc | What it covers |
|---|---|
| [experiment_design_guide.md](experiments/experiment_design_guide.md), [experiment_report_guide.md](experiments/experiment_report_guide.md) | JG's Experiment Design Guide: how to plan, build and analyse an experiment, and how its generated reports are written. |
| [base_exp_manual.md](experiments/base_exp_manual.md) | Base controller experiments: goal and hypotheses, the three experiments (robot model, model over conditions, controllers), how to run them and where the results are. |
| [cindy_follow_check_manual.md](experiments/cindy_follow_check_manual.md) | A 10 minute check that Cindy follows the standard paths with her new base model, against her October runs. |
| [base_planner_manual.md](experiments/base_planner_manual.md) | Base planner experiments: goals, tasks, how attempts are recorded, collected and analysed. |
| [cdfm_planner_sim_manual.md](experiments/cdfm_planner_sim_manual.md) | The CDFM planner in the fake lab with the Transfer workaround off: a bar loaded at the station, driven in and carried (draft: B20 only). |
| [sim_overseer_runbook.md](experiments/sim_overseer_runbook.md) | For an agent: how to run a whole process in the fake lab unattended in God mode, keep it going through failures (error watch, watchdog, skips by teleport) and report. |

## design/: how the code is built

| Doc | What it covers |
|---|---|
| [refactor_rationale.md](design/refactor_rationale.md) | Why the runtime is built the way it is. |
| [plugin_roadmap.md](design/plugin_roadmap.md) | Which plugins exist, and which old features are still to be ported. |
| [scene_refactor_plan.md](design/scene_refactor_plan.md) | The scene: one backend-free scene, copied once per tick, mirrored into each planner. |
| [run_record.md](design/run_record.md) | What an assembly run writes, how, and how the state moves from step to step. |
| [representation_old_vs_new.md](design/representation_old_vs_new.md) | The old monitor's action, movement and state data and the new, side by side, live and on disk. |

The process file format is in the core's `doc/process_format.md` (`external/scaffolding_assembly_core/`).

## Other

- [glossary.md](glossary.md): the project's words and what each means where.
- `archive/`: outdated docs, kept for reference: manuals written for the old monitor, Su's notes and to-do list, the
  superseded journal plan, the RobArch 2026 paper, the old code layout diagram.
- `../tasks/`: specs written while building a feature, dated; they describe the code as it was then.
