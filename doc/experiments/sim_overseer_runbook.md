# Overseeing an unattended God-mode run of the assembly guide in the fake lab

The runbook for an agent that runs a whole assembly process in simulation without a person at the screen, keeps it
going through failures, and hands back a report.

The helper scripts named below, and one worked example (a user's rules in `PLAN.md`, the running log in `REPORT.md`,
three diagnoses in `diag/`), are in
[`tasks/2026-12-08_overnight_god_sim/`](../../tasks/2026-12-08_overnight_god_sim/). The scripts carry that run's
paths, ports, process name and placement: copy them and change those before use.

## Your role

You are the operator who is not there. The monitor's guide runs each step by itself in God mode. You:

- start the simulation and set the run up as the user asked;
- watch for stops, without spending attention while nothing happens;
- on a stop: find out why, fix it the way an operator could, or skip the failing part so the rest still gets tested;
- keep a log that someone asleep can read in the morning, and turn it into a report;
- leave the simulation running and the repos as you found them.

You do not fix code during the run unless the user said so. A failure is a finding. Diagnose it, write down the
proposed fix, and move on.

## Ask the user before they leave

They will not be there to answer later. Settle at least:

- which process, which build placement, which planner settings, Transfer workaround on or off;
- what to do with bars that cannot be planned (skip the whole action, or stop);
- how far you may fix: settings only, or code too;
- whether failed drives may be teleported;
- when to stop, and whether to leave the simulation running;
- what the report must contain, and who reads it.

Write the answers into a `PLAN.md` in your run folder. Your context will be summarised during a long run; that file is
what you read to recover.

## Before the run: the tools

1. **An isolated fake lab.** Never the fleet's ROS domain (80), never a router on the lab's port. Check which domains
   and 74xx ports are in use first. Start it in its own tmux session with a domain, router port, page port and scratch
   home of its own (`scripts/fake_lab/`: `FAKE_LAB_SESSION`, `FAKE_LAB_DOMAIN`, `FAKE_LAB_PORT`, `FAKE_LAB_HOME`).
   A worktree needs an overlay install (`FAKE_LAB_OVERLAY`) and its submodule folders linked to the right commits.
2. **A mock Drive.** `scripts/fake_lab/drive.sh` copies the process and makes the real Drive's `data_experiment/`
   folders, empty. The real Drive is read only. Planner data the run needs (saved carries, the BiRRT's `starts.json`)
   must be copied or planned into the mock Drive too.
3. **The remote panel.** Start the monitor with `FAKE_LAB_REMOTE=<port>`
   ([simulation_manual.md](../lab/simulation_manual.md), "The monitor run by a script"). `scripts/sim_remote.py` lists every control,
   presses buttons, sets values and reads panel text. It refuses unless every robot, tool and the relay is simulated.
   With the wrapper `sr`: `./sr list`, `./sr press "<path>" [option]`, `./sr set "<path>" <value>`, `./sr text "<tab>"`.
4. **Never point a browser at the monitor**, headless or not. A second client connecting or dropping crashed the
   monitor (a thread race in viser 1.1.1). The remote panel is the only way in.
5. **Teleport, for skips.** Base: a `geometry_msgs/Pose2D` on `/<robot ns>/husky_sim/teleport` (crl-husky's
   `husky_sim`; a crl-husky without that topic needs updating). Arms: a one-point `JointTrajectory` to the scaled joint trajectory controller; the controller's
   joint names have no arm prefix. `simctl.py` does both (`base`, `arms`, `arms-to <movement>`, `arms-load <bar>`,
   `end <movement>`, `state`). Source `env.sh` first; it refuses any domain but the fake lab's.
6. **Simulator settings that distort results.** The simulated joint screws stall after a fixed time
   (`tighten_s`, default 2 s), which ends inserts short. Set it longer (8 s) on every simulated tool after each start of
   the simulation.
7. **Try each tool once, live, before the user leaves**: list controls, press one harmless button, teleport a base,
   jump an arm and jump it back.

## Setting the run up through the remote

Do it in the order an operator would, and read the monitor log after each press to confirm it took:

1. Acknowledge the mocap amber, if shown.
2. Assembly: Load. Wait for `loaded ... actions, ... movements`.
3. Build placement, then Apply.
4. Transfer workaround, planner and other run settings.
5. In the guide, step to the first part that is to do, then Mode: God. God starts from the part shown.

Second-press buttons change their label while they wait (`Done` becomes `Skip?`, `New run` becomes `New run?`,
`Redo from here` gets a `?`). Press the new label within its few seconds. `done2` does Done plus its second
press.

## The two loops

**The error watch, every 30 s.** A shell loop that reads only the new bytes of the monitor log and prints a line only
when something needs you: a God stop, a soft stop, a traceback, an insert that ended short, five minutes without a
guide, planner or executor line, or the monitor process gone. Run it with the Monitor tool; each printed line wakes
you. `watch.sh` is one that worked. Points that cost time when they were wrong:

- The Monitor tool ends after 30 minutes. Re-arm it at each expiry. Keep the read offset in a state file, or a stop
  that falls between two armings is missed.
- Filter on exact failure wording. A broad word like "refus" also matches the by-hand prompts.
- Follow the newest log file, so a restarted monitor is picked up.
- Silence is not success: the stall line and the dead-process line are what tell you about a hang.

**The watchdog, every 30 minutes.** A scheduled prompt to yourself (CronCreate) that makes you check the run is really
progressing: monitor up, log written in the last minutes, actions marked done growing or a long plan visibly running,
the error watch still armed. `progress.sh` prints that in five lines. Delete the job only when the run is
finished on purpose.

When you wait for one thing (a carry replan, a search), use a background command that exits when the log shows the
result. Test its exit condition: a pipe into `cut` or `head` returns success at once, and `pgrep -f` or `pkill -f`
with a loose pattern matches your own shell.

## When the guide stops

1. **Read the stop.** The log line names the part and the reason; the planner's own note (what blocked the search,
   which joints turn furthest) is usually a few lines above. Failed arm searches are saved under `~/.ros/arm_planner/`
   and can be replayed offline with `scripts/replay_arm_plan.py`.
2. **Start a diagnosis in the background** when the failure is new: a subagent, read-only, with the log lines, the
   saved data and the questions to answer (cause with numbers, whether it is specific to this bar, what an operator can
   do, the proposed fix, what it could not verify). Do not wait for it. Give repeats of a known failure one line in
   the log and no subagent.
3. **Try what an operator would try**, once: Resume after a soft stop, plan again, a longer time limit, another
   loading class with Plan carry again, moving the loading station. Record what you tried and whether it helped.
4. **Otherwise skip the part and go on**:
   - arm move: jump the arms to the movement's end (`skippart <movement>`), then Done;
   - drive: teleport the base to the target the guide shows (`tpdrive`);
   - a bar that cannot be planned at all: arms to the insert's end, base to the action's base, Done through every part
     up to the mark (`skipJ <bar>`); God then marks the action and runs the next one;
   - a skipped insert: skip its servo too, it is refused without an insert.
5. **Switch God on again**, and check a minute later that it moved on.

Jump targets matter. The authored joints of a movement can be on another arm configuration or whole turn than the
posture the run actually uses; a jump there can land outside the joint limits or in collision. For a held transfer,
jump to the saved carry's last row. After any jump, a failure of the next part may be your doing: label it a
consequence, not a finding. The same goes for drives out of a pocket the robot was teleported into.

Untick Clearance only when a jump needs it, and tick it again straight after.

## The log

One entry per stop, written when it happens, in `REPORT.md`: time, part, what the monitor said, what the planner's
note said, what you tried, how it ended (ran after the fix, skipped by jump, teleported), and whether it is a finding
or a consequence of an earlier skip. Add each diagnosis when it comes back. Also log what ran cleanly, in passing, so
the report can say what works.

Say plainly, every time, that a skipped part was not exercised. "Done" in the guide after a skip proves nothing
about the real robots.

## After the last action

1. **Numbers.** `timings.py` turns the monitor log into per-action and per-part outcomes, planning and execution
   seconds, and the list of stops. It cannot see teleports or arm jumps; those come from your log.
2. **Retests, if asked.** To test the failed steps another way (for example with the Transfer workaround), start a new
   run and walk the schedule in order: run the target bars in God mode, mark every other action done without running
   it, so the scene holds exactly the bars built before each target. `retest_driver.py` does that; the mark button
   is labelled `<ACTION> done`. Note the limits: support robots are not at their hold positions, and a bar marked built
   can appear around a robot that is standing there.
3. **The report.** Written for the people who will stand in the lab: what to change today first, then a per-bar
   lookup, then timings and diagnoses, then method and limits. Separate what was observed, what was diagnosed offline,
   and what is a guess. Build the page from the log and the numbers, not from memory.
4. **Close out.** Stop both loops on purpose. Leave the simulation running if the user asked. List every uncommitted
   change and local branch you leave behind. Save a memory of the run with the folder path.

## Pitfalls

- A branch without a needed fix looks like a slow machine or a hard case. Check for newer branches first.
- A browser probe can crash the monitor.
- Helper scripts that match their own shell with `pgrep`/`pkill`, and waiters that return at once.
- A background command with a 10 minute timeout cannot run for two hours. Detach long-running drivers
  (`setsid nohup ... &`).
- A waiter that misses its log line costs the five minutes until the stall alert.
- A jump to authored joints can leave a wrist outside its limits.
- Stepping back one part too far in the guide re-runs a finished move.
- After several hours the monitor's loop can be busy enough that another robot's signals look stale for a moment and
  a part is refused; press again.

## The files in `tasks/2026-12-08_overnight_god_sim/`

| File | What it is |
|---|---|
| `PLAN.md` | the user's rules and the run's state notes |
| `REPORT.md` | the running log of every stop |
| `watch.sh`, `progress.sh`, `glog` | error watch, progress check, filtered log tail |
| `sr`, `env.sh`, `simctl.py` | remote panel client, the fake lab's ROS environment, teleport and arm jumps |
| `done2`, `skippart`, `skippartA`, `skipJ`, `skiprestA`, `tpdrive` | the skip recipes |
| `retest_driver.py`, `retest_targets.txt` | the retest walk through the schedule |
| `timings.py` | per-action and per-part numbers from the monitor log |
| `diag/` | three diagnoses, as examples of what a diagnosis should answer |
