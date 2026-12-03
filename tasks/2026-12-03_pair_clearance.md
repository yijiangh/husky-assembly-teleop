# Pair clearance: only what a plan keeps closer stops closer

Branch `hs/pair-clearance` (local, off `hs/topp-retime` at a80e6c9e), worktree
`~/Code/ros2_ws_next/worktrees/husky-pair-clearance`.

## Spec

A committed plan ran under one stop distance for the whole robot: the usual one (arm 5 mm, base 5 cm), or half the
plan's single closest approach for everything once the plan kept less anywhere. In the lab a Cindy left-arm plan kept
0.5 mm between `left_ur_arm_wrist_1_link` and her own left tool (a clamp) and 1 cm elsewhere; its clearance became
0.25 mm against bars, robots and the floor too. One tight spot of a base path lowered the 5 cm stop the same way.

Now the clearance keeps the usual stop for everything, and only the parts the plan knows it keeps closer get their own:
`MoveKind.stop_for(what they keep)`, half of it, at most the usual one.

- Arm: the clamped pairs of `PlanMargins` (`close_parts`), by the planner's ids. Everything else keeps
  `stop_for(PlanMargins.unclamped)` (the default and the rules, the floor's 5 cm).
- Base: every object in `BasePath.close` (by id now, with its label), each against anything of the robot (a key of one
  id). Everything else keeps `stop_for(request's Margin)`.
- The world (`BaseCollisionWorld.collision_hit`, `self_hit`) checks each contact at `pair_margin`: a key names a
  contact's narrowest ids (`Contact.pair`) exactly, or by a robot id for its links and mounted tools (`covers`); where
  several keys name one contact, the largest margin; never above the usual.
- Texts: `MoveKind.close_note(plan_margin, close)` names the closest part with its own stop and says everything else
  keeps the usual one; the amber "small clearance" chip, calibration's Go prompt.

## Decisions (safe option taken; confirm)

- A key naming nothing in the scene (a body gone, a link the model lacks, a stand-in renamed) keeps the usual stop,
  the stricter one, and `ctx.clearance` logs a warning at the start (`unmatched_pairs`). A real near miss there then
  refuses the start (refuse_first) or trips; it is never silently laxer.
- Base keys are one id (that object against the robot, its links, tools and what it holds), not pairs: the base planner
  measures per object, not per link.
- `BasePath.close` was incomplete: `narrowed` noted only the nearest object at each leg's closest pose. With per-object
  stops an object left out would trip the usual 5 cm in a narrow passage, so `narrowed` now notes every object closer
  than the margin anywhere it measures (`close_objects` over the leg's poses). `close_objects` measures the closest
  contact that is not allowed (`_contact`), as the clearance does.
- A base path whose `margin` is below the request's but whose `close` is empty (no planner output does this) gets the
  usual stop for everything: stricter.
- The pair self-hit of a tool and its own arm still counts only on contact (unchanged), so the lab's wrist_1/tool clamp
  changes nothing there: the planner marks such clamps (`Clamp.contact_only`, `tool_arms`), their stop is 0 and the
  chip says "checks for contact only". A self pair between links does take its own stop.
- ! A pair's own stop holds wherever its parts are during the motion (another robot's too, if it moves); no stale
  check looks at other robots moving. Documented, not guarded.
- The chip leaves out a part not in the scene now (`PlannerService.close_note`), so it never claims a smaller stop the
  clearance will not apply.

## Status

Review follow-ups (GOOD verdict): contact-only texts, the `!` rule, unmatched parts out of the chip, one `cm_text`,
tests for the monitor, `ctx.clearance`, the watches, a real planner's clamp ids, other self pairs and a held bar.

Done: world, context, monitor, planner service and contract, both planners, panels' watches and hints, calibration's
Go watch, docs (plugins.md Clearance and both planner panels, glossary), tests (`test/world/test_clearance.py`,
arm planner plugin, base planner lattice and commit, plan margins).
