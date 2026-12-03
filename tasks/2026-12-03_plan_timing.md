# Plans come timed: the planner times, a new motion time stretches, Exec sends

Branch `hs/plan-timing` (local, off `hs/topp-retime`), worktree `~/Code/ros2_ws_next/worktrees/husky-plan-timing`.
Follows `2026-12-02_topp_timing.md`.

## Why

A planned move was timed three times: by the guide or the steps panel for the preview (on the monitor's loop,
~40-60 ms with TOPP-RA), by Exec to log it, and by Exec again in the tick that sends. The plan and what is sent could
differ, a path that can't be timed failed only at Exec, and every timing blocked the loop.

## Design

- A planner times the path it found once, at full speed, on its worker: `RouteResult.timing` (motion planner),
  `ArmPath.timing` (arm planner). A path that can't be timed has none, and says why where it is previewed.
- A motion time is a stretch of that timing, `Retimed.lasting(seconds)`: the same samples, velocities divided by
  the stretch. The controller's cubic through them traces the same curve, slower (its shape doesn't depend on time),
  so the full-speed checks (corner cut, acceleration, limits) still hold; only the 300 s limit is checked again.
  Instant, so no retime service or thread is needed when the operator changes the motion time.
- Exec sends the plan's timing stretched to the motion time. Where the arms are not exactly at the plan's start (up to
  STALE_ARM, 2°), a short move to the start goes first, timed alone (two rows, a few ms), at the same sample spacing.
- Moves built live at Exec (insert, retreat, servo passes) keep `motion_command`, timed where they are made.

## Milestones (each reviewed by a subagent until GOOD)

- M1 `Retimed.lasting`; `retime(path, duration)` is the full-speed timing stretched; `RouteResult.timing`,
  `timed_route` uses it.
- M2 The motion planner times its routes on its worker; Exec sends the planned timing (`planned_command`), with the
  move to the start when needed; Exec's sendability check uses the same.
- M3 The arm planner times with `retime` instead of `joint_path_move` (TOPP-RA, no rests at rounded corners), its
  `set_duration` stretches, and the guide's arm-planner routes carry its timing.

## Status

- [x] M1 (320aa7fd), reviewed GOOD: the stretch checked numerically on a stop-and-go path up to 37x (cubic points
  within 6e-17, speeds /r, accelerations /r^2). Its findings went into M2: a motion time that is not a number is
  refused, a timing whose ends are not its route's is not used (`planned_timing`), the "not timed again" test
  checks it.
- [x] M2 (064e3842), reviewed NEEDS WORK: a lead move timed at a 20x stretched spacing broke the corner-cut bound,
  so Exec refused slow plans with the arms a hair off the start. Fixed: the lead is timed at full speed and stretched
  with the plan (the whole command is the full-speed one, stretched); minimum counts the lead at full speed; a fault in
  the timing leaves a plan untimed. Round 2 GOOD; its follow-up: lead and plan are stretched together to the motion
  time (a lead stretched by the plan's factor made a 0.2 s plan at 90 s take 337 s), and a timing handed in already
  slowed is taken at full speed first. Open (low): `planned_timing` compares ends and width only; a path slowed in the
  arm planner panel past 300 s is refused only when sent (as before).
- [x] M3 (da8f86a7), reviewed GOOD: `ArmPath.along` times with `retime` and keeps the timing; `slowed` stretches as before; the guide's
  arm-planner routes carry it (`arm_path_route(timing=...)`); docs say so.
- [x] Ghosts (93211a04): a playing preview keeps its ghosts past `ghost_timeout` (`RecentUse.keep`) without taking
  them from another plugin.
- Per-pair clearance (a commit's stop distance per pair, not the plan's smallest for everything): `hs/pair-clearance`,
  `2026-12-03_pair_clearance.md`; not part of this landing.

