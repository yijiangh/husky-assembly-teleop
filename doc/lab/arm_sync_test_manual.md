# Real lab: Cindy's two arms through the arm relay

Checks branch `yh/dual_arm_sync` on the real robot before it lands: both arms start at one time, stop together on a
hold, and refuse to run at different speeds. Only Cindy takes part. Start, page and safety are those of
[real_lab_short_manual.md](real_lab_short_manual.md) ("short manual" below); this page only adds what is new.
Plan half a day: section 4 with empty tools, section 5 with one bar.

## What is new

| what | where | how you see it |
|---|---|---|
| arm relay `MultiArmRelay` | Cindy's PC, started by her launch | its lines in her launch terminal: `two-arm goal ...`, `hold: ...` |
| one goal for both arms, with one start time | monitor → relay → both arm controllers | monitor: `two-arm motion done: ...` or `two-arm motion ended (status N): ...` |
| hold through the relay | monitor → `MultiArmRelay/hold` | monitor: `MultiArmRelay holds both arms: ...` |

When the relay does not answer a hold within 0.3 s, the monitor holds each arm by itself (`did not answer the hold
within 0.3 s`). That works; note how often it happens.

## 1. Prepare (nothing moves)

**1.1 The branch on this PC and on Cindy.** Both branches are local, not pushed. Her launch stopped, her tools empty:

```bash
cd <workspace>/src/crl-husky && git switch --detach yh/dual_arm_sync
cd <workspace>/src/husky-assembly-teleop && git switch --detach yh/dual_arm_sync
cd <workspace> && crl_ros_source 80 && python3 -m colcon build --symlink-install
cd <workspace>/src/crl-husky && ./upload.sh 192.168.0.115
ssh administrator@192.168.0.115 'cd ~/workspace && colcon build --symlink-install --packages-select crl_husky_msgs crl_husky'
```

**1.2 Start** Cindy's launch, the mocap relay and the monitor as in the short manual (2.0–2.4), the monitor with
`2>&1 | tee -i ~/monitor_$(date +%F_%H%M).log`. Alice and Belle may stay off: Health › their row › **Parked**.
**Load** the process.

**1.3 The relay is up.** On this PC:

```bash
crl_ros_source 80 && ros2 action list | grep MultiArmRelay && ros2 service list | grep MultiArmRelay/hold
```

You should see `/a200_0806/MultiArmRelay/follow_trajectory` and `/a200_0806/MultiArmRelay/hold`. If not: her
launch terminal shows why (`multi_arm_relay` ... `process has died`), or her build (1.1) did not run.

**1.4 On Cindy** (a second ssh login, kept open for the whole session): her versions, the load at rest, the speed
scaling.

```bash
dpkg -l | grep -E "ros-humble-(ur-controllers|joint-trajectory-controller|ur-robot-driver)"
top -b -d 5 -n 2 -c -w 200 | awk '/^top -/{n++} n==2' | grep -E "multi_arm_relay|ur_ros2_control_node"
for arm in left_ur5e right_ur5e; do
  ros2 topic echo --once /a200_0806/$arm/speed_scaling_state_broadcaster/speed_scaling
done
```

Both arms must show `data: 100.0`. `0.0`: that arm's program does not play. Another number: its pendant's speed
slider is not at 100 %. The ninth column of the `top` lines is the load in percent of one core: note the three.

**1.5 The recording tools.** Copy them to Cindy from this PC; they record her arms on the robot, where no joint state
is lost to the Wi-Fi:

```bash
cd <workspace>/src/husky-assembly-teleop/scripts/real_lab && scp arm_sync_record.sh arm_sync_read.py administrator@192.168.0.115:
```

- `~/arm_sync_record.sh <name>` on Cindy records until `Ctrl-C`; start it 3 s before the motion, one motion per
  recording.
- `python3 ~/arm_sync_read.py ~/arm_sync_bags/<name>_*` prints when each arm started, the **start skew** (left minus
  right) and the speed scaling. ? It was only tried on made-up data: its numbers are a first reading.
- `ros2 bag` missing on Cindy: leave the recordings out and say so. Install nothing on a robot without asking.

## 2. Safety

The short manual's section 3, and:

- ! Stop the session when an arm stops dead at speed (a bang), when one arm moves while the other does not, or when
  an arm jumps at a start. E-stop if anything still moves, nothing further on the arms, note the test and the time.
- ! Both pendants' speed sliders go back to **100 %** after tests 3–5.
- ! Never **Zero force** with a bar gripped, also not after a hold or a stop.
- ! `Ctrl-C` on Cindy's launch only while she holds nothing. Her launch does not start a dead relay again.
- ! Never run crl-husky's `check_multi_arm_relay.py` on the real arms: it swings them without a collision check.

## 3. The motion and the hold

**M: a two-arm motion.** Plan › Arm, button `0806`, **Arm: Both**, then **Load: Stow** or **Load: Step joints**
(with `1. B20_J` selected in Assembly) → **Plan** → **Play** → hand on the e-stop → **Commit**. Alternate between
the two poses. If the panel says `starts too close`, untick **Clearance** for that commit.

- Monitor: `two-arm motion done: both arms finished their trajectories`, then `arrived, end within …°`.
- Cindy: `two-arm goal ended: both arms finished their trajectories`.
- Both arms start together, smoothly.

**H: a hold.** While M runs: the panel's red **Cancel**. Not Control › **Move: Hold**, which holds one arm only.

- Monitor: `MultiArmRelay holds both arms: both arms braking to rest over … s`, then `two-arm motion ended
  (status 5): stopped by the hold service; both arms were braked`.
- Cindy: `hold: both arms braking to rest over … s`.
- Both arms slow down and stop at the same moment, without a bang. After a hold, Plan again.

## 4. Tests without a bar

Empty tools, nothing near Cindy. Run them in order and note what differs from "should".

| # | test | do | should |
|---|---|---|---|
| 1 | starts | M ten times. Record three of them (1.5). During one, the `top` line of 1.4 again | every start together, no jump. Skew under about 5 ms; over 10 ms every time is a finding. No `did not answer before the start` or `the relay stood still` on Cindy |
| 2 | hold at speed | M, then H at the fastest moment. Five times, at different moments | as H, every time. Count the `did not answer the hold within 0.3 s` lines |
| 3 | both sliders 50 % | both pendants to 50 %, M, H half way. Sliders back to 100 % | half speed, together. The braking takes about twice as long and ends softly |
| 4 | sliders unequal | right pendant to 90 %, M. Then 99 %, **Commit** again. Then 100 %, **Commit** | twice refused, nothing moves: `the arms run at different speeds: left 100.0 %, right 90.0 % …; nothing moved`. At 100 % it runs |
| 5 | slider moved on the way | **Slow down ×3**, M, and on the way the right slider to about 50 %. Back to 100 %, **×1** | both arms brake at once: `two-arm motion ended (status 4): … both arms were braked`. One arm running on: e-stop |
| 6 | Stop all | M, then **Esc**. Then Health › **Resume**, and M once | both stop together. Note Cindy's `two-arm goal ended: …` line whole |
| 7 | monitor quits | M, then `Ctrl-C` once in the monitor's terminal. Start it again, **Load**, M once | both arms at rest before the terminal returns; `MultiArmRelay holds both arms` or `holding each arm by itself` |
| 8 | free drive buttons | **Slow down ×5**, M, and on the way B1 and B2 together on the left tool for a second. Again at rest | moving: `no free drive: …` on Cindy, the arm keeps its path. At rest: `free drive while held`, then `ending free drive` |
| 9 | jog and go back | Control › `0806` › left arm: jog a joint about 2°. Stop recovery › Cindy › the pose before the jog › **Go back** twice | a slow move of both arms; `back at …` |
| 10 | relay killed (last: it needs her launch restarted) | **Slow down ×3**, M, on Cindy `pkill -KILL -f crl_husky/multi_arm_relay`, at once **Cancel**. Then M. Then `Ctrl-C` her launch, start it again, 1.3, M | both arms keep their paths until Cancel, then each brakes by itself (`hold sent` twice). Next M: `not sent, no arm relay`, nothing moves. After the restart M runs |

A protective stop or a Wi-Fi drop cannot be provoked safely. If one happens during a motion, note both terminals'
lines and whether the other arm stopped too.

## 5. With bar B20

Only when section 4 ran without a stop from section 2. Actions `1. B20_J` and `2. B20_R` in a run of their own
(**New run** twice), as procedures B, J and R of the short manual (section 6), with a hold in each part. The hold is
Assembly's red **Cancel**; after it **Plan** and **Exec** again. Open both arms' **Live plots** (Control › `0806`)
and watch the force.

1. Base, then the transfer with empty tools: **Cancel** half way, **Plan**, **Exec**.
2. Place and clamp the bar by hand, **Confirm**. The servo: each pass is a two-arm motion with the bar. No step in
   either arm's force at the start of a pass.
3. The insert: **Plan** → **Exec** → **Cancel** about 2 s later. Both tools slow down together, the bar does not
   twist, no spike in either force. Note the largest force at the start and at the hold. Then **Plan** → **Exec** to
   the end, the second servo, the foundation, **Mark done**.
4. The retreat: **Cancel** only after `screw-out done …; now the rest of the way out`, then **Plan** → **Exec**.
   Home with one **Cancel** half way. **Mark done**.

? Going on after a Cancel inside the insert or the retreat was never run. If Plan or Exec refuses: note the line,
**Reopen** the action, and take the bar out by hand with the tool buttons.

## 6. Afterwards

- Both sliders at 100 %. Stop as in the short manual (section 7).
- Fetch the recordings: `scp -r administrator@192.168.0.115:arm_sync_bags ~/`.
- Keep: the monitor's log, Cindy's launch terminal (copy the relay's lines), the readers' output, the run folder of
  section 5, and per test "as it should" or what you saw.
- Switch both checkouts back to their branches, build, and upload crl-husky to Cindy again if the branch should not
  stay on her.

## 7. If something goes wrong

| what | do |
|---|---|
| `two-arm motion not sent, no arm relay on a200-0806` | nothing moved. 1.3; right after a restart of the monitor or her launch, **Commit** again |
| `no MultiArmRelay action server; two-arm motions go out on the old topic` | the motion ran the old way, without the relay's answer. Note it, then 1.3 |
| an `ImportError` naming `FollowMultiArmTrajectory` when the monitor starts | `crl_husky_msgs` is not built on this PC (1.1) |
| a motion at 50 % ends `not at the end … s after sending` | expected: the monitor waits the planned time plus 5 s, and the relay then holds both arms |
| `HOLD NOT SENT on …` | that arm did not get its hold: stop it with the pendant or the e-stop |
| free drive refused at rest: `someone is sending the arm joint trajectories` | the controller still counts a goal as running. Note whether the last motion ended by a hold |
| anything else | the short manual's section 8 |
