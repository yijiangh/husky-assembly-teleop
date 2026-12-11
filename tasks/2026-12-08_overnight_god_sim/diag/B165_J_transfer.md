# B165_J_transfer: no path, 8 Dec 03:35-03:44 (sim): the search goes round the right wrist the other way, and the three seeds never change

Read-only diagnosis, replayed offline from the run's `check_goal` event (events.jsonl line 1154), the saved carry and
the process, with the monitor's own `Route.ik_goal` / `Route.held_search` (birrt-guide worktree). The replay
reproduces the log: goal rank 1 of 64, the same goal joints, and tamp's `goal_on_other_whole_turns` (seed 19946 in
4 s, as in the log's 7 s). Scripts and outputs: `diag/b165_replay/` (`run1.py <mode> <seeds> [max_time]`, `out_*.txt`).

## 1. What `goal_on_other_whole_turns` means here

**The goal is fine. The search reaches the goal posture, but with two right-arm wrist joints one whole turn off,
in opposite directions.** The left arm and the other right joints arrive exactly on the goal.

| right arm joint | start (loading posture) | saved carry's end | goal the monitor pinned | where the search arrives | limit |
|---|---|---|---|---|---|
| wrist 1 | +78.7° | +129.4° | **+132.9°** | **-227.1°** (one turn below) | ±240° |
| wrist 2 | +57.9° | +47.6° | +46.8° | +46.8° | ±240° |
| wrist 3 | +47.6° | -206.9° | **-205.5°** | **+154.5°** (one turn above) | ±240° |

Same on every failing seed, in the live scene and at the design height.

Why: the two answers are two ways round the right wrist's singularity (wrist 2 near 0°, where wrist 1 and wrist 3
turn about the same line and one can trade a turn for the other; the sum of the two is the same in both columns,
-72.6°). Wrist 2 stays positive on both, so the IK labels are equal (`same: True`, `+-+ (-1, 0)` both arms) and
tamp's label check cannot tell them apart.

- Way A, the saved carry's: wrist 1 turns +54°, wrist 3 turns -254°. The carry passes wrist 2 = 17.8°.
- Way B, what the live search finds: wrist 1 turns -306°, wrist 3 turns +107°. It passes wrist 2 = 6 to 10°.

Both stay inside the joint limits. The monitor pins the goal joints on way A's turns (the carry's end, the posture
the insert was checked from). tamp's BiRRT is a fresh random search in bar space; it does not follow the carry. When
its start tree happens to go round on way B, the path arrives on B's turns, tamp counts that as a miss, and after 3
such misses (`GOAL_WHOLE_TURN_MISSES`) it stops the search early by its rule of thumb.

Which way a search goes is seed luck. Live scene, same goal, one search per seed:

| seeds | result |
|---|---|
| 0, 9973, 19946 (the monitor's three, always these) | all three fail, way B |
| 3, 4, 5, 6, 29919 | fail, way B |
| 1, 2, 7, 8, 39892, 49865 | **path found on the pinned turns** (26 to 96 s) |

6 of 14 seeds plan. The monitor's three tries always use seeds 0, 9973, 19946 (`SEED_STEP * attempt`), and the
guide's "planning again" starts from seed 0 again in the same scene, so its three rounds were the same nine
searches three times over (the log's times repeat: 134 / 41 / 7 s).

Checked and ruled out:
- **IK rank**: rank 1 of 64, 6.2° from the carry's end, free, on the carry's labels. Not the B36 case (rank 7).
- **The pinned turns**: they are the carry's own end turns, which its path does reach (wrist 3 runs +47.6° to
  -206.9° in the file); 34° of room to the wrist 3 limit.
- **`SavedCarry.near`**: shifted nothing; the live start equals the file's first row, the end its last row.
- **Joint limits**: neither way is cut off by a limit (B ends 13° from wrist 1's -240°).
- **Placement height**: not the trigger, see 2.

"max |goal - authored| 3.1182 rad" in the log is unrelated: the authored goal has the right arm on another IK
solution (wrist 2 negative); the carry was planned to end on the loading posture's solution on purpose.

## 2. At the unplaced design height?

**No, it fails the same way.** Build at z 0 (and x 0), robot on the floor at the design x, y, yaw: seeds 19946,
9973 and 0 all end `goal_on_other_whole_turns` with the same two joints (-228.7° / +153.7°), in 3 s, 7 s and 124 s.
Moving the live base 1 cm / 0.5 cm changes nothing either (three seeds, same failure). The 30 mm height offset is
not involved for this bar.

## 3. What the operator can do, no code change

There is no setting that changes the seeds of the held search (the Tries slider does not reach it; it is fixed at
3), so pressing plan again, or driving in again, gives the same failure.

1. **Loading pose > Class > "back" or "horizontal" > Plan carry again. Not tested for B165; maybe 50 to 75 %.**
   A new carry has another loading posture and end, so the three fixed seeds meet a new problem. If the new carry
   also passes near the right wrist singularity the same coin is tossed again (about 4 in 10 per seed here). The
   bar has to come out and the arms travel to load again. "vertical" most likely returns the same carry and the
   same failure.
2. **Transfer workaround**: its goal check passes (rank 1, free, 4° from the authored goal), but that goal has the
   right arm on another IK solution (wrist 2 flipped, `+--`) than the loading posture. It plans each arm freely,
   without the bar; with the bar clamped in both tools the arms cannot change solution. Usable in the sim to get
   past the bar, not something for the real robots with a bar in hand. Its search was not run.
3. **Roadmap planner ("prm" in Advanced planning)** would follow the saved carry, but B165 has no
   `roadmap.json.gz` (only `carry.json`): it would refuse.
4. Skip B165 for the night and come back with the fix.

## 4. Proposed code fix (not applied)

1. **Monitor, cheapest: different seeds on a retry.** In `Route._transfer_held`, do not reuse 0 / 9973 / 19946
   when the guide plans again (carry a round counter into the seed), and after a `goal_on_other_whole_turns` move
   straight to the next seed (it already does; the failure costs 3 to 10 s, except seed 0's 134 s). With 6 tries
   on new seeds the chance here is about 95 %.
2. **tamp: do not give up on the rule of thumb for this case.** Three misses on the same turns stop the search
   although way A exists and other seeds find it in under a minute. Better: on a miss, keep the start tree, drop
   or penalise the branch that went round the wrong way, and go on; or seed the start tree with a few rows of the
   saved carry (the monitor has them and already passes them to the roadmap backend as `seed_path`).
3. **Monitor: use `info["path_arrives_on"]`**, which is dropped today. Log it ("arrives with right wrist 1 one turn
   below, wrist 3 one turn above the goal") so the operator line says what happened. As a fallback, re-pin the goal
   on the arrived turns when they are inside the limits and the insert and retreat still fit: replayed, that
   plans in 28 s on seeds 0 and 19946. For B165 it is tight: the transfer ends with wrist 1 at -227°, the insert
   would take it to about -234° (6° from the limit), and the path passes wrist 2 = 6°, close to the singularity.
   So a fallback only, with the room checked.
4. **Carry planner**: prefer carries that keep wrist 2 further from 0° (this one passes 17.8°), so the live search
   has one way round, not two. The offline log's `near_singularity: []` does not see this.

## 5. Not verified

- That a replanned back / horizontal carry plans live for B165: no replan was run; the percentage is a guess from
  the seed statistics of this carry.
- The insert and retreat after way B's end (only the joint values were compared with the limits).
- The Transfer workaround's search.
- Seeds 1 to 8 ran with a 40 s limit, 29919 / 39892 / 49865 with 60 s (the monitor: 120 s); a seed's outcome
  should not depend on the limit, but this was not cross-checked.
- The replay scene: floor only from the lab (no border or temporary shapes), Alice and Belle at their 03:33 poses
  from the travel-to-load record (the transfer's own record has no basis). The failure reproduces exactly, so they
  did not matter.
- Why the offline carry planner (`birrt_carry`, goal given as poses with free turns) went way A: not looked into.
- Housekeeping: one mistyped replay (wrong joint shifted) kept running beside two others for about 6 minutes before
  I killed it, so three offline processes ran at once for that time instead of two.
