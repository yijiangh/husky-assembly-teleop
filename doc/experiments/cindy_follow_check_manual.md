# Cindy follow check: does she follow paths with the new base model?

A 10 minute check after crl-husky 6bd818c or later went onto the robots (16 Dec 2026): Cindy drives the standard paths
of `base_exp` once, and the numbers are compared with her October runs on the old model. How `base_exp` works, its
panel and its reports: [base_exp_manual.md](base_exp_manual.md).

What changed in her model (`crl_husky/config/base_models/cindy_tiles.yaml`):

| value | October | now |
|---|---|---|
| speed efficiency | 0.995 | 0.97 (from the 49 drives of 8 Dec) |
| xICR | -0.0171 m, sideways travel per commanded radian | -0.0175 m, where the base turns about |

! This checks Cindy with her arms stowed and no bar. The 17 to 20 cm swing of 8 Dec came with a bar loaded, where
the path brings the wiggle's model: that is checked on the first loaded drive of an assembly run, not here.

## 1. Set up

**1.1 Cindy.** Her launch runs (pane cindy, `scripts/real_lab/robot.sh cindy`), her arms are stowed, and she stands on
open floor, at least 1 m from anything. `scripts/real_lab/check_robots.sh cindy` shows no FAIL and no note that her
crl-husky differs from this PC's.

**1.2 Monitor.** A monitor with `base_exp`, on a port of its own so the assembly monitor can stay up (press nothing
in the other one while this runs):

```bash
source scripts/real_lab/env.sh          # domain 80, the workspace, the Drive root
ros2 launch husky_assembly_teleop monitor.launch.py robots:="alice belle cindy" \
  plugins:="base_exp obstacles robot_control" viser_port:=8095
```

Open <http://localhost:8095>. In `robot_control`, Cindy's `platform_velocity_controller` is on.

## 2. Drive

> **Safety.** Clear the floor, keep the e-stop in reach, watch every run.

In the **Base exp** folder:

1. **Robot:** `a200-0806`. The status line reads `tracked` and `follower idle`.
2. **Experiment:** `cindy_tiles_stowed_v020_1216`. Its folder is made under `data_experiment/base_exp/` on the Drive.
3. **Automation:** `Controller: standard paths`. **Auto runs:** `20`.
4. **Start auto.** About 6 minutes. Some paths are driven twice before all ten are done: the round is complete when
   the `paths` line reads `round 2`.

A run that pauses (guard stop, lost mocap) says why in the panel: drive her clear and press Start auto again.

## 3. Analyse

```bash
python3 scripts/analyze_base_exp.py --experiment cindy_tiles_stowed_v020_1216
```

It writes `summary.md` and `robot_model.md` to the experiment's `_analysis/` folder.

## 4. What to look for

**4.1 She runs the new model.** In `summary.md`, the scenario table reads `pure_pursuit, assuming cindy_tiles: xICR
-0.0175 m, speed efficiency 0.97, ...`. With -0.0171 and 0.995 her follower still has the old files: upload and
rebuild crl-husky on her, restart her launch.

**4.2 She follows as well as in October.** `summary.md`, section 1 "Headline", against her 30 runs of October on the
old model (`cindy_tiles_stowed_v020`) and the simulator's dry run of this check:

| | every run done | end position | moving position |
|---|---|---|---|
| October, all ten paths | 30 of 30 | 0.8 ± 1.3 cm | 1.2 ± 1.3 cm |
| October, without the turns on the spot | 23 of 23 | 0.5 ± 0.3 cm | 0.8 ± 0.3 cm |
| simulator, new model, all ten paths | 16 of 16 | 0.1 cm | 0.7 cm |
| **pass, without the turns on the spot** | all | 1 cm or less | 1.5 cm or less |

The turns on the spot are judged apart: in October they ended up to 3.6 cm off and moved up to 3.8 cm off the path
(section 2, "Path by path"); more than 5 cm is worth a look.

**4.3 Which speed efficiency is right.** `robot_model.md`, section 1 "The model", fits her values to these runs.
October's fit read 0.99, the drives of 8 Dec 0.97: note what this one reads. Near 0.97 confirms the new file; near
0.99 says the 0.97 belongs to driving with a bar, and the file should go back.

Tell the result with the three numbers of the pass row and the fitted speed efficiency.
