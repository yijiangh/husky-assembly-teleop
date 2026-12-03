# Cindy's two arms together: the arm relay on the real robot

This is the operator manual for one real-lab session that checks the new two-arm motion on Cindy before it lands:
both arms start together, stop together, and a hold brakes both with one braking time. Branch `yh/dual_arm_sync` of
both repos (this monitor and crl-husky). Alice and Belle have one arm each, do not run the relay and are not tested.

> **?** Written from the code and the runs on fake hardware (speed scaling fixed at 100 %). Nothing here has run on
> real arms yet. Log lines are quoted from the code; `...` stands for what varies. Tell me where the panes, the page
> or the robot differ (Part 6).

How to read the steps: as in [real_lab_test_manual.md](real_lab_test_manual.md) (its first page). In short:
- `- [ ]` is one thing to do; controls are in `code`, what you read is in *italic*.
- **Expect:** only the lines a terminal pane should print, with the pane named. What the page or the robot shows is
  in a line without a label, or in a `by eye:` step.
- **`▶ pane NAME`** above a block says where to paste it. Paste the block as it is; its last line, `###`, does nothing
  and marks where the output begins.
- "test manual 2.b" means that section of [real_lab_test_manual.md](real_lab_test_manual.md).

| badge | means |
|---|---|
| `[SETUP — once]` | builds and files; nothing moves |
| `[ROBOTS ON — nothing moves]` | powering and launching Cindy |
| `[CHECK — nothing moves]` | read-only checks |
| `[TEST — arms move, no bar]` | Part 2: both arms move with empty tools |
| `[TEST — arms move, bar gripped]` | Part 3: both arms hold one bar |

---

## 0. Start here

### 0.1 What is tested

Cindy (serial 0806) carries a bar with both arms. Until now the monitor sent each arm its half of a motion and its
own hold. New, on the robot: the **arm relay** (`MultiArmRelay`, in her launch).

- It gives both halves of a motion one start time on the robot's clock, 50 ms ahead, so both arms start in the same
  control cycle.
- It refuses a motion when the two arms' speed scaling differs (more than 0.5 %), is missing or older than 0.1 s, or
  is 0 on both arms.
- It brakes both arms if their speed scaling comes apart while moving, or if one arm's controller gives up.
- Its hold brakes both arms together over one braking time. After a brake it keeps the motion open until both arms
  are at rest.

New in the monitor: a two-arm motion is one goal to the relay. The monitor prints how the relay ended it. A hold goes
to the relay while a two-arm motion runs; in every other case, or when the relay does not answer within 0.3 s, each
arm gets its own hold as before.

What we do not know yet, and watch for:
- **A jump at a start.** A controller that takes its half after the start time runs it from that time on.
- **The relay's load on Cindy's PC.** It reads both arms' joint states, 500 a second each (22 % of one core on a
  desktop PC).
- **False stops.** The relay brakes at the first reading where the two factors differ; it does not wait for a second.

### 0.2 Roadmap

| # | what | part | does anything move? |
|---|---|---|---|
| 1 | both branches on this PC and on Cindy, built | 1.a, 1.b | no |
| 2 | Cindy on, a pane on her, her versions, the relay, its load, the speed scaling, the recording tools | 1.c–1.h | no |
| 3 | the monitor, the two poses | 1.i, 2.0 | no |
| 4 | steps 1–15: starts, speed sliders, holds, the relay killed, stops, restarts | 2 | both arms, no bar |
| 5 | steps 16–18: one bar (B20), a hold with the bar gripped | 3 | arms with a bar, Cindy's base |
| 6 | the results table, what to send back | 4, 6 | no |

Plan about half a day. Part 3 only when Part 2 passed without a stop from Part 5.

### 0.3 What you need

Everything in test manual 0.3, for Cindy only. In addition:

| what | note |
|---|---|
| both branches `yh/dual_arm_sync`, pushed | **!** Precondition: crl-husky's is not pushed yet; without the push only the PC it was written on has it (1.a) |
| both of Cindy's teach pendants in reach | steps 4–6 move their speed sliders |
| two people | one at the page, one at Cindy with her remote e-stop |
| free space around Cindy | both arms swing between their stow pose and a pose in front of her (2.0) |
| the bar B20 and her base target clear | Part 3 only |

Alice and Belle may stay off. Another monitor in domain 80 is no reason to stop: tell its operator that Cindy's arms
are under test.

### 0.4 How it connects

```text
  this PC: monitor ── one goal (both halves) ──► Cindy: MultiArmRelay ─┬─► left arm's controller
           (Wi-Fi)  ◄── feedback 20 a second,                          └─► right arm's controller
                        then how it ended                (one start time; one hold for both)
  hold:  monitor ──► MultiArmRelay/hold      while a two-arm motion runs and its feedback is fresh
         monitor ──► each arm's own hold     otherwise, or when the relay does not answer within 0.3 s
```

### 0.5 Safety first

Test manual 0.5 holds. For this session:

- **!** Cindy's remote e-stop is in someone's hand for every motion. Stand clear of both arms.
- **!** Stop the session when one of these happens (what to do then: Part 5):
  - an arm stops dead at speed (a bang, no braking);
  - one arm moves while the other does not;
  - an arm jumps at a start.
- **!** The pendants' speed sliders go back to **100 %** after steps 4, 5 and 6, both of them.
- **!** Never zero a force sensor (`Zero force`) while a bar is gripped, also not after a hold or a stop.
- **!** Never step Cindy's clock while she runs. A clock problem: stop, note it, ask.
- **!** `Ctrl-C` in pane CINDY only while she holds nothing (step 8 does it, in Part 2).
- **!** The relay's own check script (`check_multi_arm_relay.py`) is **not** run in this session (1.j).

### 0.6 Words

Test manual 0.6, and:

| word | meaning |
|---|---|
| **arm relay** | `MultiArmRelay` on Cindy: starts, runs and stops both arms together. Not the mocap relay (pane RELAY) |
| **two-arm motion** | one motion for both arms, sent to the arm relay as one goal |
| **hold** | "stop and stay". The robot's hold asks the arm relay while a two-arm motion runs; else each arm gets its own |
| **speed scaling** | how fast an arm runs its trajectory, in percent: the pendant's speed slider, less when its safety slows it |
| **start margin** | how long before the start time an arm's controller took its half; it must never be negative |
| **start skew** | how far apart the two arms really started |
| **bag** | a recording of ROS topics, made on Cindy with `ros2 bag record` |

### 0.7 Panes

The six panes of test manual 0.7 (`scripts/real_lab/tmux.sh`), and one more, **ONBOARD**: a shell on Cindy, for the
checks and recordings that must run on the robot (1.c makes it).

| pane | here it shows |
|---|---|
| MONITOR | the monitor's lines: how each motion and hold went |
| CINDY | her launch, and with it the arm relay's own lines (*two-arm goal ...*, *hold: ...*) and the free drive buttons' |
| ONBOARD | a shell on Cindy: versions, load, recordings |
| CHECKS | `check_robots.sh` and `ros2` commands from this PC |
| RELAY | the mocap relay; nothing new |

The relay prints nothing when it starts and nothing when a motion begins: its first line for a motion is how it
ended.

### 0.8 The page

Test manual 0.8. This session uses:
- `Plan` › `Arm`: the two-arm motions of Part 2 (button `0806`, row `Arm`: `Both`).
- **Health** (top left): `Stop all (Esc)`, and Cindy's row `Robot`: `Unlock`, `Resume`, `Parked`.
- `Control` › `0806`: the joint jog, each arm's controller, each arm's **Live plots** (force and torque).
- `Stop recovery`: `Go back`.
- `Assembly`: Part 3.

---

## 1. Prepare  [SETUP — once]

Nothing moves in Part 1.

### 1.a Both branches on this PC  [SETUP — once]

The monitor imports the new action from `crl_husky_msgs` and does not start without it, so crl-husky is built here
too.

- [ ] Ask whoever else works in this workspace's `src/` first: the block switches both checkouts. It checks the
      branch out detached, so nothing is committed here by accident.

**▶ any terminal on this PC**
```bash
cd ~/Code/ros2_ws_next/src/crl-husky && git status --short && git fetch origin \
  && git switch --detach origin/yh/dual_arm_sync && git log -1 --oneline
cd ~/Code/ros2_ws_next/src/husky-assembly-teleop && git status --short && git fetch origin \
  && git switch --detach origin/yh/dual_arm_sync && git log -1 --oneline
###
```

**Expect:** twice *HEAD is now at ...* and one commit line each, and no file listed before them. Write both commit
lines down (Part 4).

**If not:**
- a file is listed (` M ...`): the checkout has changes of someone's. Stop and ask.
- *invalid reference: origin/yh/dual_arm_sync*: the branch is not pushed (0.3).

**▶ the same terminal**
```bash
cd ~/Code/ros2_ws_next && source venv/bin/activate && source /opt/ros/humble/setup.bash
python3 -m colcon build --symlink-install --packages-select crl_husky_msgs crl_husky husky_assembly_teleop
source install/setup.bash
ros2 interface show crl_husky_msgs/action/FollowMultiArmTrajectory | head -1
###
```

**Expect:** *Summary: 3 packages finished [...]*, then
*# One motion for both arms of a robot, started in the same control cycle (multi_arm_relay).*

**If not:** *Duplicate package names not supported*: test manual 1.f.

### 1.b The branch on Cindy  [SETUP — once]

As test manual 1.g: copy this PC's crl-husky to her, build it there. Her launch stopped, nothing in her tools.

**▶ any terminal on this PC**
```bash
cd ~/Code/ros2_ws_next/src/crl-husky && ./upload.sh 192.168.0.115
###
```

**Expect:** *Uploading tracked files from crl-husky to 192.168.0.115...*, then *Uploaded to 192.168.0.115*.

- [ ] Log in to her (`ssh administrator@192.168.0.115`) and build, in the shell on her:

**▶ the same terminal, now on Cindy**
```bash
cd ~/workspace && colcon build --symlink-install --packages-select crl_husky_msgs crl_husky
ros2 interface show crl_husky_msgs/action/FollowMultiArmTrajectory | head -1
###
```

**Expect:** *Summary: 2 packages finished [...]*, then the same first line as in 1.a.

- [ ] `exit`: back on this PC.

Alice and Belle keep their crl-husky. If `check_robots.sh` is run for them, it says *her crl_husky_msgs differ from
this PC's (...)*: that is the new action file, and they are not part of this test.

### 1.c Cindy on, and a pane on her  [ROBOTS ON — nothing moves]

- [ ] The panes: test manual 0.7 (`tmux.sh`). The mocap relay runs in pane RELAY.
- [ ] Both pendants: on, brakes released, **Remote**, speed slider **100 %** (test manual 2.a).
- [ ] pane CINDY: Enter (test manual 2.b).
  - **Expect:** pane CINDY: *real lab: ros2 launch crl_husky crl_arms_and_base.launch.py gripper:=scaffolding_v3*,
    then her launch's *Configured and activated ...* lines.
- [ ] pane CHECKS: `check_robots.sh cindy`
  - **Expect:** pane CHECKS: every line *OK*, among them *her crl-husky: the same code and messages as this PC's*.
  - **If not:** test manual Part 3.
- [ ] The new pane: click pane CHECKS, press `Ctrl-b` then `"`, and paste into the pane that opens:

**▶ the new pane**
```bash
tmux set-option -p @name ONBOARD
tmux pipe-pane -o "cat >> ~/husky_real_lab/logs/onboard_$(date +%Y%m%d_%H%M%S).log"
source env.sh && real_lab_robot cindy && ssh administrator@$ROBOT_IP
###
```

**Expect:** pane ONBOARD: her login banner with *rmw_zenoh_cpp (domain 80)*, and the prompt
*administrator@cpr-a200-0806*.

From here on, `▶ pane ONBOARD` blocks run on Cindy. If the pane's login ends, paste the last line of the block again.

### 1.d Cindy's versions  [CHECK — nothing moves]

**▶ pane ONBOARD**
```bash
dpkg -l | grep -E "ros-humble-(ur-controllers|joint-trajectory-controller|ur-robot-driver|rclpy)"
###
```

**Expect:** four lines starting *ii  ros-humble-...*, each with its version. They go into Part 4 (the pane is logged).

### 1.e The arm relay is up  [CHECK — nothing moves]

Asked from this PC, as the monitor will.

**▶ pane CHECKS**
```bash
ros2 action list | grep MultiArmRelay
ros2 service list | grep MultiArmRelay/hold
###
```

**Expect:** */a200_0806/MultiArmRelay/follow_trajectory*, then */a200_0806/MultiArmRelay/hold*.

**If not:** nothing listed: pane CINDY, look for a line with *multi_arm_relay* and *process has died*; then 1.b
again (was the build on her run?), and her launch again.

### 1.f The relay's load on Cindy's PC  [CHECK — nothing moves]

**▶ pane ONBOARD**
```bash
top -b -d 5 -n 2 -c -w 200 | awk '/^top -/{n++} n==2' | grep -E "multi_arm_relay|ur_ros2_control_node"
###
```

**Expect:** after 5 s, three lines: one whose command ends in *multi_arm_relay ...*, and one *ur_ros2_control_node*
per arm.

- The ninth column is the load in percent of one core, over those 5 s. Write the three numbers down as "at rest"
  (Part 4).
- Step 1 runs the block again while the arms move.

### 1.g Both arms' speed scaling  [CHECK — nothing moves]

**▶ pane ONBOARD**
```bash
for arm in left_ur5e right_ur5e; do
  topic=/a200_0806/$arm/speed_scaling_state_broadcaster/speed_scaling
  ros2 topic echo --once $topic
  timeout 6 ros2 topic hz $topic
done
###
```

**Expect,** per arm: *data: 100.0*, then lines *average rate: ...*. Write both rates down.

**If not:**
- *data: 0.0*: that arm's program does not play (test manual 2.a; the monitor's *arm* chip says why).
- another number: that pendant's speed slider is not at 100 %.
- no *average rate* line: the topic does not update. The relay would refuse every motion; stop here and note it.

### 1.h The recording tools on Cindy  [SETUP — once]

Two small files in her home folder: one records her arms' topics into a bag, one reads a bag. They are recorded on
the robot because over the Wi-Fi joint states get lost.

**▶ pane ONBOARD**
```bash
ros2 bag record --help | grep -c include-hidden-topics
cat > ~/arm_sync_record.sh <<'SH'
#!/bin/bash
# Record Cindy's two arms on the robot until Ctrl-C:  arm_sync_record.sh <name> [scaling]
# With "scaling" only the speed scaling (small, for many motions); without it also the joint states and when each
# arm's controller took its goals.
ns=/a200_0806
topics=()
for arm in left_ur5e right_ur5e; do
    topics+=("$ns/$arm/speed_scaling_state_broadcaster/speed_scaling")
    [ "${2:-}" = scaling ] && continue
    topics+=("$ns/$arm/joint_states"
             "$ns/$arm/scaled_joint_trajectory_controller/follow_joint_trajectory/_action/status")
done
mkdir -p ~/arm_sync_bags && cd ~/arm_sync_bags
exec ros2 bag record --include-hidden-topics -o "${1:?a name}_$(date +%H%M%S)" "${topics[@]}"
SH
chmod +x ~/arm_sync_record.sh
cat > ~/arm_sync_read.py <<'PY'
"""Read a bag recorded on the robot during two-arm motions: when each arm started, and the speed scaling."""
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
joints, scaling, accepted = {}, {}, {}
while reader.has_next():
    topic, data, received = reader.read_next()
    message = deserialize_message(data, types[topic])
    arm = 'left' if '/left_ur5e/' in topic else 'right'
    if topic.endswith('/joint_states'):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        joints.setdefault(arm, []).append([stamp, *message.position[:6]])
    elif topic.endswith('/speed_scaling'):
        scaling.setdefault(arm, []).append([received * 1e-9, message.data])
    elif topic.endswith('/_action/status'):
        for goal in message.status_list:
            accepted.setdefault(arm, set()).add(goal.goal_info.stamp.sec + goal.goal_info.stamp.nanosec * 1e-9)

onsets = {}
for arm, rows in sorted(joints.items()):
    rows = np.array(rows)
    time, angles = rows[:, 0], rows[:, 1:]
    rest = np.median(angles[:100], axis=0)
    noise = np.abs(angles[:100] - rest).max()
    limit = max(5 * noise, 1e-4)
    off = np.abs(angles - rest).max(axis=1) > limit
    moving = np.flatnonzero(off[:-5] & off[5:])
    if not len(moving):
        print(f'{arm}: {len(time)} joint states, never left its start pose (noise {noise * 1e3:.3f} mrad)')
        continue
    first = moving[0]
    # The joint that moves most at the start: sqrt(angle moved) grows as a line from the true start, if it starts
    # at a steady acceleration; the line's zero is the start.
    window = slice(first, first + 150)
    joint = np.abs(angles[window] - rest).max(axis=0).argmax()
    moved = np.abs(angles[window, joint] - rest[joint])
    early = (moved >= limit) & (moved <= 20 * limit)
    slope, zero = np.polyfit(time[window][early], np.sqrt(moved[early]), 1)
    onsets[arm] = -zero / slope
    steps = np.abs(np.diff(angles[first - 1:first + 100], axis=0)).max(axis=1)
    print(f'{arm}: first joint state off the start pose at {time[first]:.4f} s (over {limit * 1e3:.2f} mrad); '
          f'start by the fit {onsets[arm]:.4f} s; first step {steps[0] * 1e3:.3f} mrad, '
          f'largest step in the first 0.2 s {steps.max() * 1e3:.3f} mrad')
    before = [stamp for stamp in accepted.get(arm, ()) if stamp <= time[first]]
    if before:
        print(f'{arm}: its controller accepted the goal {(onsets[arm] - max(before)) * 1e3:.1f} ms before that start')
if len(onsets) == 2:
    print(f"start skew, left minus right: {(onsets['left'] - onsets['right']) * 1e3:.1f} ms")

for arm, rows in sorted(scaling.items()):
    rows = np.array(rows)
    print(f'{arm}: {len(rows)} speed scaling readings, {(len(rows) - 1) / (rows[-1, 0] - rows[0, 0]):.0f} Hz, '
          f'min {rows[:, 1].min():.2f} %, max {rows[:, 1].max():.2f} %, '
          f'longest gap {np.diff(rows[:, 0]).max() * 1e3:.0f} ms')
if len(scaling) == 2:
    merged = sorted([(time, 0, value) for time, value in scaling['left']]
                    + [(time, 1, value) for time, value in scaling['right']])
    latest, apart_since, stretches = [None, None], None, []
    for time, arm, value in merged:
        latest[arm] = value
        apart = None not in latest and abs(latest[0] - latest[1]) > 0.5
        if apart and apart_since is None:
            apart_since = time
        elif not apart and apart_since is not None:
            stretches.append(time - apart_since)
            apart_since = None
    longest = f', the longest {max(stretches) * 1e3:.0f} ms' if stretches else ''
    print(f'the two factors were over 0.5 % apart {len(stretches)} time(s){longest}')
PY
ls -l ~/arm_sync_record.sh ~/arm_sync_read.py
###
```

**Expect:** *1* on the first line, and at the end both files listed.

**If not:** *0*, or *ros2: ... invalid choice: 'bag'*: `ros2 bag` is not installed on Cindy. Install nothing on a
robot without asking Jakob. Without it, steps 2 and 3 and the recordings of steps 4 and 16 are left out; say so in
Part 4.

**?** The reader was tried on a made-up bag only. Its numbers on real arms are a first reading, not a verdict:
- the *start by the fit* assumes the arm starts at a steady acceleration; trust it to a few milliseconds;
- it reads the first motion in a bag only: one motion per bag (the speed scaling lines cover the whole bag).

### 1.i The monitor  [CHECK — nothing moves]

- [ ] Start it and load the process: test manual 4.a, 4.b, 4.c.
  - **Expect:** pane MONITOR: *started in ... ms*, and after `Load`: *loaded .../261103_SRD in ...; 76 actions, 269
    movements*.
  - **If not:** an *ImportError* naming *FollowMultiArmTrajectory*: `crl_husky_msgs` was not built here (1.a).
- [ ] Alice and Belle off: in Health, each one's row `Robot`: `Parked`. Else `Commit` and `Exec` ask for a second
      press each time, because they cannot see where those robots are.
- [ ] by eye: Cindy's chips green, both arms *signal*, *arm*, *scaffolding_v3*.

### 1.j The relay's own check script: not run  [CHECK — nothing moves]

`crl_husky/scripts/check_multi_arm_relay.py` is for fake hardware only; its first line says *Never run it on real
arms*. Against a robot it swings both shoulders by 17° several times, opposite ways, without a collision check and
without the monitor knowing, and it sends one arm a hold and a goal of its own on purpose. Steps 1, 2 and 7 cover on
the real arms what it checks on fake hardware (same start, a hold stops both).

---

## 2. Arms free, no bar  [TEST — arms move, no bar]

Empty tools, nothing near Cindy. Her remote e-stop in a hand for every motion.

### 2.0 The motion and the hold used in every step  [TEST — arms move, no bar]

The simplest two-arm motion an operator can repeat is a plan for both arms in `Plan` › `Arm`: two buttons, checked
for collisions in the live scene, sent through the arm relay, nothing marked in a run. It swings between two poses:

- **pose A**: `Load: Stow`, her arms stowed;
- **pose B**: `Load: Step joints`, with the row `1. B20_J` and its first movement picked in `Assembly` › ACTIONS: the
  arms in front of her, as the process has them at the insert start.

**Motion M** (from A to B, or from B to A):
- [ ] `Plan` › `Arm`: button `0806` → row `Arm`: `Both` → `Load: Step joints` (to B) or `Load: Stow` (to A)
      → button `Path: Plan`
- [ ] button `Path: Play`
- [ ] by eye: the preview keeps clear of people and of things the scene does not know
- [ ] row `Slow down`: `×1`, unless the step says otherwise → hand on the e-stop → button `Commit`
  - **Expect:** pane MONITOR:
    - *a200-0806 ...: sending a path of ... s, ... rests on the way*;
    - *a200-0806: moving left_ur_arm, right_ur_arm, ... s*;
    - *robot a200-0806: two-arm motion done: both arms finished their trajectories*;
    - *a200-0806 ...: arrived, end within ...°*.
  - **Expect:** pane CINDY: *two-arm goal ended: both arms finished their trajectories*.
  - **If not:**
    - the panel says *starts too close* (a red chip): untick `Clearance` for this commit.
    - *robot a200-0806: no MultiArmRelay action server; two-arm motions go out on the old topic, without the
      relay's answer*: the monitor does not see the relay's action. The motion ran the old way. Note it, then 1.e.
    - *two-arm motion not sent, no arm relay on a200-0806: ...*: nothing moved; 1.e.
  - Both arms start together, move and stop together.

**Hold H** (while a motion M runs):
- [ ] button `Cancel` (red, under `Commit`)
  - **Expect:** pane MONITOR, in order:
    - *a200-0806: cancelled: holding every arm*;
    - *robot a200-0806: hold: asking MultiArmRelay to brake both arms together*;
    - *robot a200-0806: MultiArmRelay holds both arms: both arms braking to rest over ... s*;
    - *robot a200-0806: two-arm motion ended (status 5): stopped by the hold service; both arms were braked*.
  - **Expect:** pane CINDY: *hold: both arms braking to rest over ... s*, then *two-arm goal ended: stopped by the
    hold service; both arms were braked*.
  - Both arms slow down and come to rest at the same moment, without a bang.
- After a hold the plan is used up: Motion M again plans from where the arms stand.

Not the hold of this test: `Control` › `0806` › an arm's `Move: Hold` holds that one arm by itself. During a two-arm
motion the relay then brakes the other arm and ends the motion (*... was sent a trajectory from elsewhere; the other
arm was braked*).

### Step 1 — Start margin: 20 motions  [TEST — arms move, no bar]

- [ ] Start the speed scaling recording for step 3; it runs through all 20 motions:

**▶ pane ONBOARD**
```bash
~/arm_sync_record.sh scaling_100 scaling
###
```

**Expect:** pane ONBOARD: rosbag's own lines, among them *Subscribed to topic
'/a200_0806/left_ur5e/speed_scaling_state_broadcaster/speed_scaling'* and the same for *right_ur5e*.

- [ ] Motion M, 20 times: A to B, B to A, and so on. Watch each start.
  - by eye: at every start both arms begin to move in the same moment, smoothly. A jump: Part 5.
- [ ] During one of the motions, the load again: click the CHECKS pane, `Ctrl-b` then `"`, log in to Cindy as in 1.c
      (its last line), and paste the block of 1.f while the arms move. Write the three numbers down as "moving".
      Close that pane afterwards (`exit` twice).
- [ ] After the 20th: pane ONBOARD: `Ctrl-C` (the recording stops).
- [ ] Count how the relay ended them:

**▶ pane CHECKS**
```bash
C=$(ls -t ~/husky_real_lab/logs/cindy_*.log | head -1)
grep -c "two-arm goal ended: both arms finished their trajectories" "$C"
grep -c "did not answer before the start" "$C"
grep -c "the relay stood still for" "$C"
grep "two-arm goal refused\|two-arm goal ended" "$C" | grep -v "both arms finished"
###
```

**Expect:** *20* (more if you ran more), then *0*, then *0*, then no line.

- The relay lets no arm pass the start unless both controllers took their halves before it. So a motion that ended
  *both arms finished their trajectories* had both halves taken in time; one that did not ends *the ... arm's
  controller did not answer before the start; nothing moved*.
- **?** The relay does not print how many milliseconds were to spare. Step 2 reads that from a recording, for the
  motions recorded there.
- *the relay stood still for ... s*: the relay itself was held up on her PC. Any count above 0 is a finding.

### Step 2 — Start skew and margin from Cindy's joint states  [TEST — arms move, no bar]

One recording per motion, three motions.

- [ ] pane ONBOARD: start the recording, then wait 3 s (the reader needs the arms at rest first):

**▶ pane ONBOARD**
```bash
~/arm_sync_record.sh start
###
```

- [ ] Motion M once.
- [ ] pane ONBOARD: `Ctrl-C`, then read it:

**▶ pane ONBOARD**
```bash
python3 ~/arm_sync_read.py $(ls -dt ~/arm_sync_bags/start_* | head -1)
###
```

**Expect:** pane ONBOARD:
- per arm *left: first joint state off the start pose at ... s (over ... mrad); start by the fit ... s; first step
  ... mrad, largest step in the first 0.2 s ... mrad* (and *right: ...*);
- per arm *its controller accepted the goal ... ms before that start*;
- *start skew, left minus right: ... ms*.

- [ ] Twice more (three recordings). Write down per recording: the skew, both margins, both first steps.

How to read them:
- **Skew:** the two control loops run 500 times a second and are not aligned, so up to about 5 ms is expected. More
  than 10 ms in every recording: a finding.
- **Margin** (*accepted ... ms before*): between 0 and 50 ms. Under 10 ms: note it, the 50 ms may be too short.
  Negative: the controller took its half late; with a jump seen: Part 5.
- **First step:** small, and no larger than the steps after it. A first step that is the largest of the first 0.2 s
  is a jump.

### Step 3 — Speed scaling at 100 %  [TEST — arms move, no bar]

Read the recording of step 1.

**▶ pane ONBOARD**
```bash
python3 ~/arm_sync_read.py $(ls -dt ~/arm_sync_bags/scaling_100_* | head -1)
###
```

**Expect:** pane ONBOARD:
- per arm *... speed scaling readings, ... Hz, min ... %, max ... %, longest gap ... ms*;
- *the two factors were over 0.5 % apart 0 time(s)*.

Write down both minima, both longest gaps and the last line. They decide two settings of the relay:
- a minimum under 100 % or a count above 0 while all 20 motions ran through: the arms' safety slows them for a
  moment. How long (*the longest ... ms*) says whether the stop should wait for a second reading.
- a longest gap near 100 ms: the relay calls a factor older than 0.1 s stale and refuses.

### Step 4 — Both sliders at 50 %  [TEST — arms move, no bar]

- [ ] by hand: both pendants' speed sliders to **50 %**.
- [ ] Check, with the block of 1.g.
  - **Expect:** pane ONBOARD: *data: 50.0* for both arms.
- [ ] pane ONBOARD: `~/arm_sync_record.sh slider_50` → wait 3 s → Motion M → **Hold H** about half way.
  - **Expect:** the lines of Hold H.
  - by eye: the arms run at half speed and stay together; the braking takes about twice as long as at 100 %, and
    ends softly: no dead stop at its end. A dead stop there: Part 5.
- [ ] pane ONBOARD: `Ctrl-C` → `python3 ~/arm_sync_read.py $(ls -dt ~/arm_sync_bags/slider_50_* | head -1)`
  - Write down the skew and the margins at 50 %.
- [ ] Motion M again, to its end.
  - **Expect:** a path of under 5 s: the lines of Motion M. A longer one: pane MONITOR *a200-0806: not at the end
    ... s after sending: holding every arm*, then the hold's lines, then *...: not at the end ... s after sending;
    every arm held*.
  - The monitor waits the planned time plus 5 s; at 50 % a motion takes twice its planned time. A longer path is
    therefore held on the way, by the relay. That is as written here, not a failure; write down which of the two
    you saw.
- [ ] by hand: both sliders back to **100 %**; check with the block of 1.g (*data: 100.0* twice).

### Step 5 — Sliders unequal: refused  [TEST — arms move, no bar]

- [ ] by hand: the right pendant's slider to **90 %**, the left stays at 100 %.
- [ ] Motion M.
  - **Expect:** pane CINDY: *two-arm goal refused: the arms run at different speeds: left 100.0 %, right 90.0 %
    (speed sliders or a safety slow-down); nothing moved*.
  - **Expect:** pane MONITOR:
    - *robot a200-0806: two-arm motion ended (status 1): the arms run at different speeds: ...; nothing moved*;
    - *a200-0806 ...: 0806's arm relay refused the motion: the arms run at different speeds: ...*.
  - by eye: neither arm moves. The page answers the commit as not sent, and the plan stays ready.
- [ ] The right slider one step below 100 % (99 %) → button `Commit` again.
  - **Expect:** the same lines, with *right 99.0 %*.
- [ ] by hand: the right slider back to **100 %** → button `Commit`: the motion runs (the lines of Motion M).

### Step 6 — One slider moved during a motion  [TEST — arms move, no bar]

- [ ] Both sliders at 100 %. Row `Slow down`: `×3`, so there is time. Motion M.
- [ ] by hand, while the arms move: the right pendant's slider down to about 50 %.
  - **Expect:** pane CINDY: *two-arm goal ended: the arms run at different speeds: left ... %, right ... % (speed
    sliders or a safety slow-down); both arms were braked*.
  - **Expect:** pane MONITOR:
    - *robot a200-0806: two-arm motion ended (status 4): the arms run at different speeds: ...; both arms were
      braked*;
    - *a200-0806: the arm relay stopped the motion: ...: holding every arm*;
    - *arm left_ur_arm: hold sent* and *arm right_ur_arm: hold sent*;
    - *a200-0806 ...: the arm relay stopped the motion: ...; every arm held*.
  - by eye: both arms brake at once. The slowed arm may take longer to come to rest; write down if you see it.
  - One arm goes on while the other stops: e-stop, Part 5.
- [ ] by hand: the slider back to **100 %**; check with the block of 1.g. Row `Slow down`: `×1`.

### Step 7 — Hold at full planned speed, 10 times  [TEST — arms move, no bar]

- [ ] Row `Slow down`: `×1`. Motion M → **Hold H** when the arms are at their fastest.
  - **Expect:** the lines of Hold H, in both panes.
  - by eye: both arms stop together; neither stops dead, neither runs on.
- [ ] Ten times in all, at different moments of the motion: early, in the middle, just before the end.
- [ ] Count:

**▶ pane CHECKS**
```bash
M=$(ls -t ~/husky_real_lab/logs/monitor_*.log | head -1)
C=$(ls -t ~/husky_real_lab/logs/cindy_*.log | head -1)
grep -c "MultiArmRelay holds both arms" "$M"
grep -c "did not answer the hold within" "$M"
grep -c "HOLD NOT SENT" "$M"
grep "hold: both arms braking to rest over" "$C" | tail -10
###
```

**Expect:** *10* or more, then *0*, then *0*, then the relay's ten lines with their braking times.

- A *did not answer the hold within 0.3 s* line: the relay's answer took too long over the Wi-Fi, and each arm got
  its own hold instead. It works, but it is the finding this step looks for: write down how often.
- A hold pressed in the last moment may find the motion over: then pane MONITOR shows *arm left_ur_arm: hold sent*
  and *arm right_ur_arm: hold sent* without the relay's lines. That is right.

### Step 8 — The relay killed during a motion  [TEST — arms move, no bar]

**!** Part 2 only: the way back is to restart her launch, and that is never done while she holds a bar. Her launch
does not start the relay again by itself.

- [ ] Type into pane ONBOARD, but do not press Enter yet: `pkill -KILL -f "crl_husky/multi_arm_relay"`
- [ ] Row `Slow down`: `×3`. Motion M → while the arms move: pane ONBOARD: Enter → at once button `Cancel`.
  - **Expect:** pane CINDY: a line with *multi_arm_relay* and *process has died*.
  - **Expect:** pane MONITOR: *a200-0806: cancelled: holding every arm*, then *arm left_ur_arm: hold sent* and *arm
    right_ur_arm: hold sent*.
  - Pressed within 0.3 s of the kill, two lines may come before those: *robot a200-0806: hold: asking MultiArmRelay
    to brake both arms together*, then *robot a200-0806: MultiArmRelay did not answer the hold within 0.3 s; holding
    each arm by itself*.
  - by eye: after the kill both arms keep following their paths (the controllers have them) until `Cancel`; then
    both brake. Each arm brakes by itself now: write down if one visibly stops later than the other.
- [ ] With the relay gone: Motion M.
  - **Expect:** pane MONITOR: *robot a200-0806: two-arm motion not sent, no arm relay on a200-0806: neither its
    action server nor a reader of the old topic*.
  - by eye: nothing moves.
- [ ] Bring the relay back: pane CINDY: `Ctrl-C` once (she holds nothing) → wait for *real lab: the session on cindy
      ended ...* → Up, Enter (test manual 2.b). Then the block of 1.e.
  - **Expect:** pane CHECKS: both names of 1.e again.
- [ ] by eye: Cindy's chips green again. Then Motion M once.
  - **Expect:** the lines of Motion M. A first *no arm relay* right after the restart: `Commit` again.

### Step 9 — Stop all (Esc) during a motion  [TEST — arms move, no bar]

- [ ] Row `Slow down`: `×1`. Motion M → while the arms move: key `Esc` (the page in front), or button `Stop all`.
  - **Expect:** pane MONITOR:
    - *SOFT STOP: stopping every robot and cancelling the plugin tasks that may move one*;
    - *robot a200-0806: SOFT STOP: Stop all*;
    - *robot a200-0806: stop arms*;
    - *a200-0806: cancelled: holding every arm*.
  - **Expect:** pane CINDY: one line *two-arm goal ended: ...*. Which one is not known on real arms: write it down
    whole.
  - by eye: both arms stop together. One stopping clearly before the other: write it down; one running on: e-stop.
- [ ] Health, Cindy's row `Robot`: `Resume`.
  - **Expect:** pane MONITOR: *robot a200-0806: resume arms*.
  - Her *arm* chips turn green. A Stop recovery window opens: button `Done`.
- [ ] Motion M once.
  - **Expect:** the lines of Motion M.

### Step 10 — A protective stop on one arm, if one occurs  [TEST — arms move, no bar]

Do not provoke one: the manuals have no safe way to. If an arm goes into a protective stop during any motion of this
session, read it as this step.

- [ ] by eye: the other arm stops too.
  - **Expect:** pane CINDY: *two-arm goal ended: ...; both arms were braked*, with one of two reasons: *the ... arm's
    controller gave its trajectory up (...)* or *the arms run at different speeds: ...*.
  - **Expect:** pane MONITOR: *robot a200-0806: two-arm motion ended (status 3): ...* (or *(status 4)*), then
    *a200-0806: the arm relay stopped the motion: ...: holding every arm*, and *Cindy stopped (...); its pose before
    is in Stop recovery*.
  - The other arm running on: e-stop, Part 5.
- [ ] Find and clear the cause → Health, Cindy's row `Robot`: `Unlock`.
  - **Expect:** pane MONITOR: *robot a200-0806: unlock protective stop*.
- [ ] The Stop recovery window: `Go back`, twice, if the arms moved off; then `Done`. Then Motion M once.

### Step 11 — Ctrl-C on the monitor during a motion  [TEST — arms move, no bar]

- [ ] Motion M → while the arms move: pane MONITOR: `Ctrl-C` once, and wait.
  - **Expect:** pane MONITOR:
    - *a200-0806: cancelled: holding every arm*;
    - *robot a200-0806: hold: asking MultiArmRelay to brake both arms together*;
    - then one of: *robot a200-0806: MultiArmRelay holds both arms: both arms braking to rest over ... s*, or *robot
      a200-0806: the monitor shuts down before MultiArmRelay answered the hold; holding each arm by itself* with *arm
      ...: hold sent* for both arms;
    - last, *(viser) Server stopped*.
  - **Expect:** pane CINDY: *hold: both arms braking to rest over ... s*, then *two-arm goal ended: stopped by the
    hold service; both arms were braked*.
  - by eye: both arms are at rest before the monitor's pane returns to its prompt.
  - The monitor exits and the arms move on: e-stop, Part 5.
- [ ] pane MONITOR: Up, Enter → reload the page → `Assembly`: button `Load` (test manual 4.a, 4.c). Then Motion M
      once.

### Step 12 — The Wi-Fi drops during a motion, if it does  [TEST — arms move, no bar]

The manuals have no way to drop the link on purpose, so none is given here. If the link drops during a motion (the
*signal* chips turn red), read it as this step.

- [ ] by eye: both arms finish their motion: it runs on the robot.
  - **Expect:** pane MONITOR: *lost a200-0806 joint states: the arm runs the trajectory it has; e-stop if needed*.
  - If the link stays down past the planned time plus 5 s: *a200-0806: not at the end ... s after sending: holding
    every arm*, then *HOLD NOT SENT on ...: stop 0806 with the teach pendant or the e-stop (...)*. That line is right
    here: no hold can reach her, and her arms had finished.
  - **Expect:** pane CINDY, once the link is back: *two-arm goal ended: both arms finished their trajectories*.
- [ ] Once her chips are green: Motion M once.

### Step 13 — Free drive buttons during a two-arm motion  [TEST — arms move, no bar]

- [ ] Row `Slow down`: `×5`. Motion M → while the arms move: by hand, on the left tool, B1 and B2 together for a
      second. Keep clear of the arm; do not push it.
  - **Expect:** pane CINDY: *left_ur5e: C12 pressed, no free drive: the arm is moving*, or *left_ur5e: C12 pressed, no
    free drive: someone is sending the arm joint trajectories*.
  - by eye: the arm keeps following its path.
  - *left_ur5e: C12 pressed, free drive while held*: let go at once, e-stop, Part 5.
- [ ] The motion over, the arms at rest for 2 s: B1 and B2 together again, a second, then let go.
  - **Expect:** pane CINDY: *left_ur5e: C12 pressed, free drive while held*, then *left_ur5e: C12 released, ending
    free drive*.
  - `Control` › `0806` › the left arm shows `Joint` again.
  - **If not:** *... no free drive: someone is sending the arm joint trajectories* at rest: the controller still
    counts a goal as running. Note it; say whether the last motion ended by a hold.
- [ ] The same at rest right after a Hold H (a motion ended by the relay's hold).

**?** Which of the two refusals comes depends on the moment: the first check that fails is the arm's own motion. The
new one (a running goal) shows only when the arm is nearly still while its motion is not over.

### Step 14 — A jog, a two-arm motion, a move back  [TEST — arms move, no bar]

- [ ] `Control` › `0806` › the left arm: joint jog, one `+` button held for about a second.
  - by eye: only that joint of the left arm turns, and stops when you let go.
- [ ] Motion M once.
  - **Expect:** the lines of Motion M.
- [ ] The jog again, about 2° (under 3°).
- [ ] `Stop recovery` › Cindy: `Pose`: the one before the jog (the second in the list) → `Go back` → `Go back?`
  - **Expect:** pane MONITOR: *Cindy: moving back to ... over ... s; ...*, *robot a200-0806: two-arm motion done:
    both arms finished their trajectories*, then *Cindy: back at ...; force off by ... N*.
  - **Expect:** pane CINDY: *two-arm goal ended: both arms finished their trajectories*.
  - A slow move of both arms together (the right arm has nowhere to go).

### Step 15 — The monitor restarted, a two-arm motion at once  [TEST — arms move, no bar]

- [ ] pane MONITOR: `Ctrl-C` once → wait for *(viser) Server stopped* → Up, Enter → as soon as the page is back
      (reload it): `Plan` › `Arm`: `0806`, `Both`, `Load: Stow` (or, with the arms stowed, `Load` the process and
      `Load: Step joints`) → `Path: Plan` → `Commit`. Do not wait in between.
  - **Expect:** the lines of Motion M.
  - At worst, once: pane MONITOR *robot a200-0806: two-arm motion not sent, no arm relay on a200-0806: ...*: the
    monitor had not found the relay yet. `Commit` again: it runs.
  - *no MultiArmRelay action server; two-arm motions go out on the old topic, ...*: it found the old topic before
    the action. The motion ran the old way: note it.

---

## 3. With a bar gripped  [TEST — arms move, bar gripped]

Only after Part 2 without a stop from Part 5. One bar, the ground bar B20: actions `1. B20_J` and `2. B20_R`, as in
test manual 6.2 and 6.3. Its insert runs under the joint controller from start to end (5 s), so the whole insert is a
two-arm motion through the arm relay.

- **!** Never `Zero force` with the bar gripped.
- **!** No `Ctrl-C` in pane CINDY from the moment the bar is clamped.
- **?** There is no transfer with the bar in the tools in this process: with `Transfer workaround` ticked (as it must
  be, test manual 4.c) the transfer runs with empty tools and the bar is placed by hand at the insert start. The
  motions with the bar gripped are the servo's passes and the insert. Step 16 therefore holds in the insert.
- **?** A hold in the middle of an insert or a retreat, and going on from there, has not been run before. If `Plan`
  or `Exec` refuses afterwards: note the line, and take the bar out as test manual 8.a says (`Reopen`).

The hold here is the Assembly tab's `Cancel` (red).
- **Expect** for it: pane MONITOR: *Cancel: stopping ...*, then the four lines of Hold H's hold (from *holding every
  arm* on); pane CINDY: as in Hold H.

### Step 16 — The first motions with the bar: the servo and a hold in the insert  [TEST — arms move, bar gripped]

- [ ] A run of its own: test manual 6.0. Note the time (HH:MM): step 18 needs it.
- [ ] `Control` › `0806`: open both arms' **Live plots**.
- [ ] Test manual 6.2 a) the base, and b) the transfer (empty tools). In the transfer: `Cancel` half way → button
      `Plan` → button `Exec` again.
  - **Expect:** the hold's lines; after the second `Exec`: *B20_J_transfer: arrived, end within ...°*.
- [ ] Test manual 6.2 c): the bar placed and clamped by hand, `Confirm`.
- [ ] Test manual 6.2 d): the servo. Each pass is a small two-arm motion with the bar.
  - **Expect:** pane MONITOR, per pass: *robot a200-0806: two-arm motion done: both arms finished their
    trajectories*.
  - by eye, on the Live plots: no step in either arm's force at the start of a pass.
- [ ] Test manual 6.2 e): `Plan` → hand on the e-stop → `Exec` → about 2 s later: `Cancel`.
  - **Expect:** the hold's lines.
  - by eye: both tools slow down together; the bar does not twist. On the Live plots: no spike in either arm's
    force at the start and at the hold. Write down the largest force you see at each.
- [ ] The numbers, afterwards (give the insert's start and end time):

**▶ pane CHECKS**
```bash
python $REAL_LAB_REPO/scripts/observer_logs.py rerun HH:MM HH:MM
###
```

  - The Rerun viewer opens: Cindy's plots, per arm *wrench* and its peak. Read both arms' force at the start of the
    insert and at the hold.
  - Compare with a B20 insert from before this change:
    - a copy of an earlier session on the Drive, `data_experiment/assembly_observer/<name>/<stamp>/`:
      `observer_logs.py rerun --folder <that folder>`;
    - an earlier run's insert record in the process folder, `runs/<date>_<time>/movements/B20_J/`, against this
      run's: the peak force, also in pane MONITOR's *insert: RIGID_DONE: ...; peak ...* line.
  - Write down: this run's forces at the start and at the hold, and the earlier run's at its start and its peak.

### Step 17 — The rest of the bar, a hold in each part  [TEST — arms move, bar gripped]

- [ ] The insert, on: button `Plan` → `Exec`, to its end, then the servo after it and the foundation (test manual
      6.2 e, f, g).
  - **Expect:** pane MONITOR: *insert: RIGID_DONE: ...*, later *Exec B20_J_insert: done*, and after the foundation
    *B20_J marked done in run ...*.
- [ ] The retreat: test manual 6.3 a). After the line *screw-out done after ... s ...; now the rest of the way out.*:
      `Cancel` → button `Plan` → `Exec` again.
  - **Expect:** the hold's lines; after the second `Exec`: *retreat: RETREATED: ...*.
  - Hold only after that line: before it the screws still open, and the tools are not free of the bar.
- [ ] Home: test manual 6.3 b), with one `Cancel` half way → `Plan` → `Exec` again. Then 6.3 c).
  - **Expect:** the hold's lines; then *B20_R_home: arrived, end within ...°* and *B20_R marked done in run ...*.

### Step 18 — The holds in the record  [CHECK — nothing moves]

Every hold asked of the arm relay is an `arm relay hold` event of the monitor's own recording
(`~/.ros/assembly_observer/<YYYYMMDD>/<stamp>_session/events.jsonl`), not of the run's folder on the Drive.

**▶ pane CHECKS** (HH:MM: when step 16 began)
```bash
python $REAL_LAB_REPO/scripts/observer_logs.py events HH:MM now --event "arm relay hold" --json
###
```

**Expect:** per hold of steps 16 and 17 two lines: one with *"answer": "asked"*, then one with *"answer": "held"*
and the relay's *both arms braking to rest over ... s*.

- *"answer": "not held"* with a reason: each arm got its own hold instead. Write the reason down.
- To keep the recording: `Copy to Drive` in the observer's panel (`doc/lab/plugins.md`, `assembly_observer`).

---

## 4. Results

Fill in and send back (Part 6).

Versions: crl-husky commit ........ monitor commit ........ Cindy's four packages (1.d): in pane ONBOARD's log.

| step | what | pass / fail | numbers and notes |
|---|---|---|---|
| 1.e | the relay's action and hold service listed | | |
| 1.f | load at rest, % of a core | | relay ...; left control node ...; right ... |
| 1.g | speed scaling at rest | | left ... %, ... Hz; right ... %, ... Hz |
| 1 | 20 motions, all taken before the start | | finished ...; *did not answer* ...; *stood still* ...; load moving: relay ..., left ..., right ... |
| 2 | start skew and margin, 3 recordings | | skew ... / ... / ... ms; margins left ... / ... / ..., right ... / ... / ... ms; first steps ... |
| 3 | speed scaling over 20 motions | | min left ... %, right ... %; longest gaps ... / ... ms; apart ... time(s), longest ... ms |
| 4 | both sliders 50 % | | hold: smooth end? ...; skew ... ms; margins ...; second motion arrived / timed out |
| 5 | sliders 100 / 90 and 100 / 99: refused | | |
| 6 | a slider moved mid-motion: both braked | | left ... %, right ... % in the relay's line; did one arm stop later? |
| 7 | 10 holds at full speed | | held by the relay ... of 10; *did not answer* ...; braking times ... s |
| 8 | the relay killed, each arm's own hold, the restart | | did one arm stop later? |
| 9 | Stop all, Resume, a motion | | the relay's line: ... |
| 10 | a protective stop (if one occurred) | | the relay's line: ... |
| 11 | Ctrl-C on the monitor | | held by the relay / by each arm's own |
| 12 | the Wi-Fi dropped (if it did) | | |
| 13 | free drive buttons refused while moving, working at rest | | the refusal's reason: ... |
| 14 | jog, motion, Go back | | |
| 15 | a motion right after a restart | | *no arm relay* seen? old topic used? |
| 16 | the servo and a hold in the insert, with the bar | | force at the start L ... R ... N, at the hold L ... R ... N; earlier run: ... |
| 17 | the rest of B20, a hold in each part | | |
| 18 | `arm relay hold` events | | asked ...; held ...; not held ... |

---

## 5. Stop the session when

> **Stop the session when**
> - **an arm stops dead at speed**: a bang, no braking, in a hold or at the end of one;
> - **one arm moves while the other does not**, at a start, during a motion or in a hold;
> - **an arm jumps at a start**.

Then:
1. The remote e-stop, if anything still moves.
2. Nothing further on the arms. No Part 3. With a bar gripped: leave everything as it is, do not zero the force
   sensors, do not restart her launch; get the bar out by hand with the tools' buttons once the arms stand.
3. Write down the step, what you saw, and the time.
4. Save what Part 6 lists; a recording that still runs: `Ctrl-C` in pane ONBOARD first.

Not reasons to stop, but to note: a *did not answer the hold within 0.3 s* line (each arm was held by itself), a
refused motion with its reason, a *no arm relay* right after a restart.

---

## 6. After the session

- [ ] Both pendants' sliders at 100 %.
- [ ] Stop as in test manual 6.7, the monitor first.
- [ ] Fetch the recordings from Cindy:

**▶ any terminal on this PC**
```bash
mkdir -p ~/husky_real_lab/arm_sync && scp -r administrator@192.168.0.115:arm_sync_bags ~/husky_real_lab/arm_sync/
ls ~/husky_real_lab/arm_sync/arm_sync_bags
###
```

**Expect:** the bags' folders: *scaling_100_...*, three *start_...*, *slider_50_...*.

- [ ] Back to the usual branches in this workspace's `src/` (ask what they were), build again (test manual 1.f), and
      Cindy's crl-husky back as well if the branch does not stay on her (1.b, from the other checkout).

Send back:
- the results table (Part 4), with the two commit lines;
- the step numbers that did not go as written, and what you saw;
- `~/husky_real_lab/logs/`: the monitor's log (`monitor_...log`), Cindy's pane with the arm relay's lines
  (`cindy_...log`) and pane ONBOARD (`onboard_...log`: her versions, the load, the readers' lines);
- `~/husky_real_lab/arm_sync/arm_sync_bags/`: the bags;
- Part 3: the run's folder `.../261103_SRD/runs/<date>_<time>/` and the observer's copy (step 18).

I read the panes and the logs myself; I never type into the session.
