# A follower model per drive, measured by a calibration wiggle

Status (2026-11-30): step 1 done (crl-husky `hs/drive-model` 3c257c2, not pushed); study part 1 done; step 2 next.

## Why

The onboard follower (crl-husky `pure_pursuit_node`) takes one robot model at launch (`model:=`, e.g. `cindy_tiles`:
xICR -0.017 m, fitted with the arms stowed). A drive with the bar on the arms (the held carry,
`tasks/2026-11-20_held_carry_sequence.md`) moves the arms' and bar's weight forward or up, which may move the turning
centre. The base planner checks every path for xICR +-5 cm around the model (`XICR_SPREAD`); a model measured in the
carry posture lets both the follower and that check use the right one.

What one 180 deg spin gives (Cindy, `cindy_model_calib`, 13 spins, stowed): steering efficiency 0.96-1.01 and delay
0.03-0.16 s well (turn fit R2 0.93-0.99), xICR -0.026..-0.002 m (sideways fit R2 0-0.26): about +-8 mm per spin; the 13
together -0.012, all 61 runs -0.017. Speed efficiency needs driving, so a wiggle keeps the stowed value.

## Decisions (user, 2026-11-30)

- Models are stored, per robot and carry; a wiggle procedure fills them, and later drives reuse them.
- The wiggle: turns on the spot, a configurable angle range; default +-30 deg, 2 cycles (+30, -60, +60, -30: about
  8 s of turning at 30 deg/s, a 1.6 m bar's tip sweeps ~0.8 m).
- A study decides how big the angle range must be to fit xICR (below).
- A robot whose follower takes no model with its path: the loaded drive is refused (Plan > Base by hand still works).
- Side branches only, nothing pushed or uploaded to a robot until the user says.

## Where

- crl-husky: worktree `~/Code/ros2_ws_next/worktrees/crl-husky-drive-model`, branch `hs/drive-model` off `jg/ros2`
  15d61ab. ! The main checkout `src/crl-husky` is what `upload.sh` copies to the robots: it stays untouched.
- Monitor: `hs/cdfm-review` (worktree `husky-cdfm-review`), where the drive with the bar lives.

## Steps

1. **crl-husky: a model with the path.** New `crl_husky_msgs/BasePathModel` on its own topic `base_path_model` (as
   `BasePathScaled`: old and new builds keep exchanging plain paths): the path, its speed scales (may be empty), the
   four model values (`x_icr`, `speed_efficiency`, `steering_efficiency`, `cmd_delay_sec`) and a name for the log.
   The follower applies them to that path only; the next plain path goes back to the launch model. Tests in
   `crl_husky/test/test_pure_pursuit.py`; the simulator (`husky_sim`) keeps its own true model.
2. **Monitor: send it.** `BaseInterface.send_path(..., model=None)`: with a model, a `BasePathModel` if the follower
   listens on `base_path_model`, else `ValueError` (nothing sent). `BasePlanRequest.model`: the base planner checks
   the path with it (follower simulation, xICR spread around it) and sends it.
3. **Monitor: the model store.** One JSON file per robot and carry: the four values, how they were measured (wiggle
   angle, cycles, R2 per channel, samples, date, run folder) and the carry it belongs to (process, bar, loading
   posture). ? Where: on the Drive under `data_experiment/` (the user creates the folder) or in the repo's `data/lab/`.
   Until decided, a mock Drive.
4. **Monitor: the wiggle.** A base_exp template "Wiggle" (angle, cycles) turning on the spot about the robot's
   position, checked for collisions with what the robot holds before it is sent; the run is recorded as base_exp
   records every run (commands and mocap), then fitted with `identify` (`commands -> motion`) and, on a second press,
   stored for the robot and carry shown. Speed efficiency and the platform limits come from the launch model.
5. **Monitor: the drive with the bar uses it.** The guide's carried drive (`GuidePart.carrying`) asks for the stored
   model of its robot and carry: with one, the drive plans and sends with it; with none, the drive says to run the
   wiggle first; with an old follower, it is refused.
6. **Simulator check.** `husky_sim` with a sim model whose xICR differs from the launch model: the wiggle finds it
   within the study's tolerance, and a drive sent with it follows better than with the launch model.

Tests while iterating: the touched test files; `pytest` before each commit; crl-husky's own tests in its worktree.

## Study: how wide must the wiggle be?

Question: the smallest angle range (and cycles) whose fitted xICR is repeatable to a tolerance that matters for the
drive (proposed: +-5 mm, a tenth of the planner's +-5 cm spread), in a carry posture.

1. **From data we have (no robot time).** Cut each of the 13 real 180 deg spins of `cindy_model_calib` into windows
   of 20, 30, 45, 60, 90, 120 and 180 deg of turning; fit xICR, steering efficiency and delay per window. Spread of xICR
   per window size, and its bias against the 61-run fit. A spin turns one way only, so this bounds a wiggle from
   below (no reversals).
2. **Simulator.** `husky_sim` with xICR set to -0.05, -0.017 and +0.03, with the fake Motive's noise: wiggles of
   +-10, 15, 20, 30, 45, 60, 90 deg, 1-3 cycles, 5 runs each. Error and spread of the fitted xICR against the true one
   per angle and cycles; which part comes from mocap noise.
3. **Real, Cindy at the station.** Stowed, then one posture per carry class (horizontal, vertical, back), empty tools
   first, then with a bar on one. Per posture: 3 runs each of +-15, 30, 60 deg (2 cycles) and 3 spins of +-180 deg as
   the reference. Clear circle: the posture's farthest point plus 0.3 m.
4. **Read off:** per posture, the reference xICR and its spread; per angle range, the error against it; the smallest
   range within +-5 mm on every posture is the default. Also: does the posture move xICR more than that at all? If
   not, one model per robot is enough and the wiggle becomes a check.

### Part 1 result (2026-11-30, the 13 real spins of `cindy_model_calib`, stowed)

Each spin cut into windows of W degrees of turning (one direction), xICR fitted per window (`identify`, commands ->
motion; script in the session scratchpad, `wiggle_windows.py`):

| W (deg) | fits | xICR median (m) | spread, std (m) | p10..p90 (m) | steering eff. std |
|---|---|---|---|---|---|
| 20 | 104 | -0.013 | 0.017 | -0.035..+0.008 | 0.031 |
| 30 | 65 | -0.013 | 0.015 | -0.032..+0.003 | 0.021 |
| 45 | 39 | -0.012 | 0.013 | -0.031..+0.001 | 0.015 |
| 60 | 26 | -0.009 | 0.013 | -0.030..0.000 | 0.012 |
| 90 | 13 | -0.011 | 0.010 | -0.023..-0.002 | 0.010 |
| 180 | 13 | -0.009 | 0.008 | -0.023..-0.004 | 0.010 |

- The spread falls slower than 1/sqrt(W): beyond ~90 deg it stays near 1 cm, so slip from spin to spin, not mocap
  noise, sets the floor. A +-5 mm tolerance needs several wiggles averaged, not a wider one.
- The +-30 deg, 2 cycle default turns 180 deg in all: expect about +-1 cm per wiggle (reversals untested yet).
- Spins give a smaller |xICR| (-0.009..-0.013) than all 61 runs with curves and drives (-0.017): a wiggle may be
  biased by ~5 mm against what the drive meets. Part 2 (simulator) cannot show this; part 3 must compare a wiggle with
  a short drive in the same posture.
- The delay is poorly fitted from one-way windows (median 0-0.2 s); the wiggle should keep the launch model's delay
  unless its reversals fit it well.
- So a wiggle can tell a turning centre that moved by 2 cm or more from one that did not, against the planner's
  +-5 cm check; it will not pin it to millimetres.

## Open

- Where the model store lives (step 3).
- What a "carry" key is: the bar's saved carry (`carry.json`, one per process and bar), or the loading posture
  rounded, so bars sharing a carry pose share a model (22 of 27 do, `tasks/2026-11-30_cdfm_review.md`).
