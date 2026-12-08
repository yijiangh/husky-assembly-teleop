# Stow study

An offline study of where Cindy's arms should go after a bar's retreat, instead of the process home posture. Nothing
here talks to a robot or a simulation; the scripts read a process folder and one recorded run, and write pickles.

## Why

In the God-mode sim run of `261207_sides_and_move_fix` (8 Dec), the arm plan to home failed often. Home has the elbows
on the opposite side from the working postures, so both elbows have to pass through straight, and home itself is a
tight pocket (wrist_1 sits 0.5–5.5 mm from the arm's own tool). The question here: is there a compact posture close to
where the arms already are, reached by a short move?

## Scripts

| Script | What it does |
|---|---|
| `stow_study.py [--out NAME] [BAR ...]` | Per bar: the scene at `<bar>_R_home`, arms at the end of the recorded retreat. Proposes a stow per arm and checks the move to it. |
| `stow_view.py [port]` | A viser page (default port 8110) to look at each bar: after the retreat, the proposed stow, today's home, and the move between them. |
| `fixed_set.py cover BAR ...` / `pick` / `pairs N` | Tests whether a small fixed set of stow postures would do for every bar. |

How a stow is proposed, per arm:

- The elbow and wrist_2 keep their side, wrist_3 stays where it is.
- Candidates: elbow at ±150°, ±130° or ±110°, lift every 20°, wrist_1 every 30°, wrist_2 at ±90° or ±60°, pan at 0° or
  ±30° from where it is.
- Kept are those free with the arm planner's margins (clamped at the start); a tool keeps 0.5 mm from its own arm.
- Ranked by horizontal reach from the base, most compact first.
- Taken is the most compact pair a straight joint move reaches (checked every 0.005 rad). Failing that, the most
  compact free pair with an arm search (2 tries of 20 s).

## Settings

Paths come from the environment; the defaults fit the 8 Dec run on the mock Drive.

| Variable | Meaning | Default |
|---|---|---|
| `STOW_PROCESS` | Process folder | `~/husky_fake_lab_birrt/drive/data_design_study/261207_sides_and_move_fix` |
| `STOW_RUN` | Run under `runs/` whose retreats give the start postures | `20261208_014937` |
| `STOW_DATA` | The repo's `data` folder | `data` |
| `STOW_OUT` | Where the pickles go | `temp/stow_study` (not in git) |

The structure placement of that run (75 cm towards −x, 1.5 cm lower) is the constant `PLACEMENT` in `stow_study.py`.

Run them from the repo root environment, with the repo, tamp and core on `PYTHONPATH`. One bar takes about a minute;
`fixed_set.py cover` over all 34 bars takes about an hour on 6 processes.

## Results, 8 Dec, 34 bars

Stow chosen per bar:

| Outcome | Bars |
|---|---|
| Reached by a straight joint move | 28 |
| Reached by one arm search | 3 (B43, B52, B55) |
| A free stow exists, no path found | 2 (B42, B56) |
| No stow found | 1 (B41, left arm) |

The stows reach 0.20–0.63 m from the base; home reaches 0.38 m.

A fixed set instead, one arm at a time, counting bars a straight move reaches:

| Fixed postures per arm | Left arm | Right arm |
|---|---|---|
| 1 | 15 | 16 |
| 2 | 21 | 20 |
| 4 | 26 | 25 |
| 9–10 | 32 | 31 |

Today's home, same test: free in all 34 scenes, reached by a straight move for 12, per arm.

A fixed set of four per arm, both arms moving together: a straight move for 21 bars, a free pair that needs a search
for 11, no free pair for 2 (B54, B56).

So a small fixed set covers about 60 % of the bars; a stow computed per bar covers 82 % by a straight move.

## Limits

- One run, one process, one structure placement, simulation only.
- The fixed-set pool holds only postures that were best for some bar; a posture designed to be reachable from many
  bars was not searched for.
- The searches for the 11 "free pair" bars of the fixed set were not run.
- Whether a per-bar stow is acceptable for driving (footprint, cables) was not looked at.
