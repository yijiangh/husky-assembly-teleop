# Overnight God-mode sim run, 8 Dec (user's instructions, 01:50)

Sim: tmux `birrt_sim`, domain 76, router 127.0.0.1:7476, page 8096, FAKE_LAB_HOME=~/husky_fake_lab_birrt,
overlay workspace/overlays/birrt-guide/install, teleop worktree worktrees/birrt-guide (branch jg/sim-remote),
tamp worktrees/tamp-birrt-tip, core worktrees/core-0395b55. Process: data_design_study/261207_sides_and_move_fix.
Carries: BiRRT batch into the mock Drive (scratchpad birrt_batch2; summary.txt).

User's rules:
- Build the tools first (remote GUI control, teleport).
- tighten_s 8 on the simulated tools.
- Bars without a carry: skip the J action (teleport to its end, mark done), go on.
- Fixes only by changing settings and controlling the sim as a human would; no code fixes to teleop/tamp for the run.
- Structure placement: 75 cm towards -x, 1.5 cm lower. CDFM planner birrt. Transfer workaround off.
- Drive failures: often solvable by hand tomorrow; teleport if it is a tight squeeze, not a major bug.
- Two loops: 30 s error watch (on a failure: subagent investigates; skip the failing part with remote + teleport,
  exercise the next feasible step); 30 min watchdog that checks things really progress. Stop the 30 min loop only
  when fully done on purpose.
- Run until finished or the user prompts again.
- Never point a browser at the monitor (viser crash). Never touch domain 80 / the real Drive (read only).
Report: REPORT.md in this folder, written as the run goes.

## User's answers (01:55)
- Station stays at (-1.3, -1.9, 180) unless it blocks something; then move this one station to free space.
- Arm teleport through bars: untick Clearance in the monitor first (else holds + soft stop); allowed only after a
  failure, when it is the only way to exercise the next steps. Tick it again after.
- No-carry bars: skip right away; look for solutions only after all other bars and problems are done.
- Leave the sim running at the end. Produce a proper report artifact: timings, working and failing steps, diagnosis,
  quick fix / skip per failure.
- CDFM (birrt) is what is tested. The real lab falls back to the Transfer workaround: if time is left at the end,
  retest every failed CDFM step with the Transfer workaround on (rewind robots AND bars to the correct state first).

## State 01:50
Sim restarted with remote 8098 + base teleport (/a200_080X/husky_sim/teleport, Pose2D). tighten_s 8 set on Cindy's
tools (runtime param: set again after any sim restart). Process loaded, build placed -0.75, 0, -0.015, workaround off,
planner birrt, run runs/20261208_014937. Helpers here: ./sr (remote), ./glog (log tail).

## Loops (armed 02:00)
- 30 s watch: Monitor task running ./watch.sh (30 min max per arming: re-arm at expiry).
- 30 min watchdog: cron job 734bb95f (13,43 past the hour). Delete only when fully done.
- Tools: ./sr (remote), ./simctl.py (after `source env.sh`: state/base/arms/end/arms-to), ./glog, ./progress.sh.
- Skip recipe: God ends on a failure -> subagent diagnoses (background) -> if arm part: (untick "Assembly guide /
  Clearance" only if needed) `simctl.py arms-to <movement>`; if drive: `simctl.py base 0806 x y yaw` (guide text
  shows the target); then `sr press "Assembly guide / Done"` (twice if it asks), re-tick Clearance, Mode God.
CINDY_RESUME_ID=bd1ef67a-f6ea-40b1-a206-4caeb068853e
03:01 station moved to (-1.3, -3.6, 180) in worktrees/birrt-guide/data/lab/main.json (uncommitted; revert at the end or report).
Skip helpers: ./done2 (Done + Skip?). A skipped insert => skip its servo too. Cindy Resume: sr press --id bd1ef67a-f6ea-40b1-a206-4caeb068853e Resume
05:57 station moved to (2.5, -3.5, 0)

## END PHASE (06:40): workaround retest
Main run finished 06:39 (80 of 80; timings_main_run.json/.md). New run runs/20261208_064012, Transfer workaround ON.
Driver: retest_driver.py (detached; log retest_driver.log; targets in retest_targets.txt): marks non-target actions done
(button "Assembly / <ACTION> done"), God on for target bars' J and R. On a God stop it waits: I skip (skippart /
tpdrive; note skipJ and arms-to transfer use the CARRY: for workaround use `simctl.py arms-to <mov>` only for
insert/home, or done2) and press God; the driver goes on. If the driver died: restart it the same way (setsid nohup ...).
Then: report artifact (REPORT.md + timings + diag/*.md), keep sim running, delete cron 734bb95f when all done.
Optional: retest B34 insert / B36 transfer at build z 0.
Report artifact: https://claude.ai/artifact/Y4uhTNaQtE9fnwAbGUQvMN (file report.html; gen_report.py; retest section id=retest still a placeholder)
