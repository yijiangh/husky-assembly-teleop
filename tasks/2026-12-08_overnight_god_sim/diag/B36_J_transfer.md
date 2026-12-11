# B36_J_transfer refused, 8 Dec 03:03 (sim): the saved carry's end posture is in the floor at the placed build

Read-only diagnosis, replayed offline from the run's `check_goal` event (events.jsonl line 666), the saved carry and
the process, with the monitor's own `check_goal` / `solve_ik` / `Route.held_search` (birrt-guide worktree). The replay
reproduces the log exactly: goal rank 7 of 64, the same goal joints, tamp's `ends_on_different_ik_solutions` in 0.6 s.
Scripts and outputs: `diag/b36_replay/`.

## 1. What differs, and why

**The right arm, on all three labels.** The left arm is fine.

| | left arm | right arm (shoulder / elbow half turn / wrist_2 half turn) | right measures |
|---|---|---|---|
| Live start = carry's first row (no whole-turn shift) | `-++` (0, 0) | `-+-` (0, -1) | -0.556 m, 0.981, -0.911 |
| Carry's own end row | `-++` (0, 0) | `-+-` (0, -1) | -0.562 m, 0.955, -0.659 |
| Goal the monitor passed (IK rank 7) | `-++` (0, 0) | **`+-+` (-1, 0)** | +0.576 m, -0.931, +0.912 |

Right arm goal joints passed: pan -2.051, lift -3.074, elbow -1.198, wrist1 1.297, wrist2 1.994, wrist3 0.289 rad
(the carry ends at 0.655, -0.131, 1.268, 1.762, -0.720, 0.407). That is the authored goal's right-arm solution, 169°
away from the carry's end.

**Cause: (a), the placement height.** The monitor does solve the goal next to the carry's end
(`Route.ik_goal`, `near = carry.end`), and the nearest solution (rank 1, 5.8° from the carry's end) is on the carry's
labels. But `solve_ik` refuses it: **right forearm in the floor** (`right_ur_arm_forearm_link` vs `obstacles/floor`,
the event's `ik.colliding`). Ranks 2 to 6 hit the robot's own base. The first free one, rank 7, is the right arm
flipped over. tamp then rightly says the two ends cannot be joined, and that no goal on the start's solutions is
free (`goal_on_start_solutions: collides, 1 pair`).

Right forearm to floor, at the goal solution next to the carry's end:

| Case | targets vs the robot | gap |
|---|---|---|
| As tamp planned the carry (base at design z -15.55 mm, tamp's floor at the base's height) | design | **+15.6 mm** |
| Build placed in x only, robot on the floor at z 0 | 15.5 mm lower | **+1.0 mm** (free, rank 1) |
| Live: build placed z -15 mm, robot on the floor at z 0 | 30.5 mm lower | **-13.4 mm** (overlap) |

The robot stands 15.5 mm higher than in the design (live base z 0, design base z -0.0156) and the build is placed
15 mm lower: the two add up to 30.5 mm, more than the 15.6 mm of room the design has under the forearm. The posture
fails from a placement of about -1 mm on; -5 mm already fails.

Ruled out:
- Base offset: the live base is 0.2 mm and 0.3° from the placed design base. Moving the base ±3, ±6 cm or ±3° does
  not free rank 1 (table in `run3.py`'s output); it is the height.
- (b) `SavedCarry.near`: no joint was shifted; the live start equals the file's first row, the end the file's last.
- (c) Singularity: no measure is near its margin (smallest 0.51 m / 0.64 against 0.06 / 0.05); the differences are
  clear, so tamp refuses.
- (d) The carry: first and last row are on the same labels (the offline log says `same: True`).
- "goal within 6.3128 rad of the authored one" is not a sign of trouble by itself: B20 and B22 show the same 6.31
  (a whole turn of the right pan) and planned. The telling number is **rank 7** (every earlier bar: rank 1).

## 2. At the unplaced design base?

No refusal: with the build at its design height and the robot on the floor, rank 1 is free and on the start's
labels. But only by 1.0 mm (the robot already stands 15.5 mm higher than tamp planned for). The -15 mm placement is
the trigger; B36's approach posture has almost no room below the forearm to begin with.

Same check over all 27 saved carries at this placement (other robots left out, so rough): 25 are fine,
**B36** fails (floor), and **B47** fails too: the solution next to its carry's end has the left upper arm in the
bulkhead (`dual_arm_bulkhead_link`), first free is rank 19 on other labels. Expect the same refusal at B47_J.

## 3. What the operator can do, no code change

1. **Loading pose › Class › "back" or "horizontal" › Plan carry again. Likely to work.** I ran the same planner
   command offline (BiRRT, seed 1, station -1.3, -3.6, 180°). Both found a carry (back 83 s, horizontal 20 s) whose
   end is free at the live placed scene as rank 1 and on its own start's labels:
   - back: right arm `+-+` (-1, 0), left `-++` (0, 0); forearm clear.
   - horizontal: right `-++` (0, 0), left `-+-` (0, -1).
   "vertical" again most likely returns the same carry and the same refusal. Horizontal is the quicker plan; its goal
   has the right wrist 1 only 2.7 mm from the right tool (back: left wrist 1 0.9 mm from the left tool, as today).
   The arms must then travel to load again (new loading posture) before the bar is mounted.
2. **Transfer workaround: the goal is fine.** Its goal is solved next to the authored one: rank 1, free, 5.7° away
   (right arm `+-+`). The free search without the bar may change solution, so the label rule does not apply. I did
   not run its search.
3. **Re-driving the base does not help**: it was already on the design pose; shifts of up to 6 cm and 3° leave the
   forearm in the floor, 10 cm gives no free solution near the carry.
4. Not for the lab, but for the sim: a placement height of 0 (or above about -1 mm) makes B36 plan as saved.

## 4. Proposed code fix (not applied)

1. **Say what happened.** In `Route._transfer_held` (or `ik_goal` with a carry): when the IK next to `carry.end`
   is not rank 1, or the goal's labels differ from the start's (`ik_labels.same_solutions`), refuse before calling
   tamp with: "the saved carry's end posture collides here (right forearm with the floor): plan the carry again,
   class back or horizontal". Today the operator sees `ends_on_different_ik_solutions` and a hint about 6.3 rad.
   tamp's `info["ik_solutions"]["goal_on_start_solutions"]` (reason `collides`) is already there and is dropped.
2. **Plan carries for where the build is.** `plan_process_carry.py` plans at the design base with tamp's floor at
   the base's height; the monitor checks with the robot on the floor at z 0 and the build placed. Pass the placement
   and the base height to the carry planner (`CarryReplan` has neither), or make the planner keep the monitor's floor
   margin at the goal. A carry saved for one placement should record it, and `read_carry` should warn on another.
3. **Check the design/live base height.** The design base at z -15.55 mm against a live base at z 0 costs 15.5 mm
   on every bar before any placement. Either the placement should carry +15.5 mm, or the base projection should keep
   the authored height. Worth a look at whether the placement of -15 mm was meant to cancel it (it doubles it).
4. Optional: in `solve_ik` with a carry reference, prefer free solutions on the start's labels over nearer ones on
   other labels (no gain here: none is free).

## 5. Not verified

- That the BiRRT finds a live path with the replanned back / horizontal carry: only the goal check was replayed
  (rank 1, free, same labels), not the 120 s search, the insert or the drive in from the live station.
- The Transfer workaround's free search (only its goal).
- The replay has only the floor from the lab (no border, lab obstacles or temporary shapes), and Alice and Belle at
  their 03:01 poses from the travel-to-load record. The result matches the log, so they did not matter for B36.
- The B47 prediction: built bars are as the process orders them, other robots left out.
- Whether the real lab's floor sits 30 mm closer to the targets as in this sim; if the real placement is measured
  like this, the forearm would really touch the floor with the vertical carry.
- The operator replan uses the station the guide holds; I used -1.3, -3.6, 180° (the last drive to load).
