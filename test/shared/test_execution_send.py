"""Sending a motion to fake arms that follow it: arrived, refused, timed out, stopped short, cancelled, a dry run.

Cindy's motions go out on the old topic and each arm holds by itself, unless the lab has a relay (`Lab(relay=True)`):
then they are goals, and the relay holds both arms of a goal it runs.
"""

from __future__ import annotations

import asyncio

import numpy as np
import pytest
from crl_husky_msgs.action import FollowMultiArmTrajectory
from plugin_fakes import ArmDriver, FakeContext, RelayDriver, fake_arm, fake_node, fake_robot, lease_to_test

from husky_assembly_teleop.robot_interface.robot_lease import take_lease
from husky_assembly_teleop.shared.execution.send import (ARRIVED, ARRIVE_MARGIN, DRY_RUN, ENDED, HOLD_NOT_SENT,
                                                         REFUSED, RESULT_WAIT, STOPPED, TIMEOUT, motion_command,
                                                         planned_command, send_motion)
from husky_assembly_teleop.robot_interface.arm import JOINT_MOVE_MAX_SPEED
from husky_assembly_teleop.shared.execution.retime import (SPLIT_ACCELERATION, executed_limits, retime,
                                                           sampled_limits)
from husky_assembly_teleop.shared.assembly_planning.joints import arm_joint_names

pytestmark = pytest.mark.safety

Result = FollowMultiArmTrajectory.Result
START = np.array([0.0, -1.5, 1.5, 0.0, 0.5, 0.0])
CINDY_ARMS = ("left_ur_arm", "right_ur_arm")


class Lab:
    """Cindy (two arms) and Alice (one), at START, each arm driven by an `ArmDriver`; `relay` is Cindy's, if any."""

    def __init__(self, relay: bool = False, **driver):
        """Build the robots; `driver` options go to every arm's driver (follow, silent_from, speed)."""
        self.ctx = FakeContext(step=self.tick)
        node = fake_node(self.ctx.now, self.ctx.logs)
        # * Leased to the test, as a plugin's task has the robot's lease while it sends.
        self.cindy = lease_to_test(fake_robot(node, "a200-0806", [fake_arm(node, name, START) for name in CINDY_ARMS]))
        self.alice = lease_to_test(fake_robot(node, "a200-0804", [fake_arm(node, "ur_arm", START)]))
        self.drivers = [ArmDriver(arm, robot, **driver) for robot in (self.cindy, self.alice)
                        for arm in robot.arms.values()]
        self.relay = RelayDriver(self.cindy) if relay else None
        # * The holds the monitor itself sent each of Cindy's arms: the relay's braking is not among them.
        self.own_holds = {name: [] for name in CINDY_ARMS}
        for name, arm in self.cindy.arms.items():
            arm.trajectories_sent.attach(lambda record, name=name: record.hold and self.own_holds[name].append(record))

    def tick(self, t: float) -> None:
        """The relay answers, then every arm moves and reports."""
        if self.relay is not None:
            self.relay.tick(t)
        for driver in self.drivers:
            driver.tick(t)

    def ticks(self, count: int) -> None:
        """Let `count` more ticks pass after a send returned."""
        for _ in range(count):
            self.ctx.t += 0.1
            self.tick(self.ctx.t)

    def run(self, robot, command, **options):
        """Send and wait, inside an event loop."""
        async def scenario():
            return await send_motion(self.ctx, robot, command, **options)
        return asyncio.run(scenario())

    def holds(self, robot) -> list[int]:
        """How many single-point (hold) trajectories each arm of `robot` got."""
        return [sum(len(message.points) == 1 for message in arm._trajectory.messages) for arm in robot.arms.values()]


def cindy_path(arms=CINDY_ARMS) -> tuple[list[str], np.ndarray]:
    """A three-row path for Cindy's arms from START, its columns in tamp's order (left arm, then right)."""
    names = [name for arm in arms for name in arm_joint_names(arm)]
    rows = np.tile(START, (3, len(arms)))
    rows[1, 0] += 0.3
    rows[2, 0] += 0.3
    rows[2, 2] -= 0.2
    return names, rows


def test_both_arms_arrive_through_one_multi_arm_message_with_velocities():
    """A two-arm command goes out once, with each arm's velocities, and arrives within 0.5°."""
    lab = Lab()
    names, rows = cindy_path()
    command = motion_command("a200-0806", CINDY_ARMS, names, rows, 3.0)
    outcome = lab.run(lab.cindy, command)
    assert outcome.status == ARRIVED and outcome.ok and max(outcome.end_error.values()) < np.radians(0.5)
    message, = lab.cindy._multi_arm.messages
    assert np.allclose([point.velocities for point in message.trajectory1.points], command.arms[0].velocities)
    assert not any(arm._trajectory.messages for arm in lab.cindy.arms.values())
    assert outcome.seconds >= command.duration and np.allclose(outcome.end["left_ur_arm"], rows[-1, :6], atol=1e-6)


def test_one_arm_goes_alone_and_columns_are_matched_by_name():
    """Alice's path, its columns shuffled, is put into UR order and sent on her arm's own trajectory topic."""
    lab = Lab()
    names = arm_joint_names("ur_arm")
    target = START + [0.2, 0.0, -0.1, 0.0, 0.0, 0.1]
    order = [5, 3, 1, 0, 2, 4]
    command = motion_command("a200-0804", ("ur_arm",), [names[i] for i in order],
                             np.array([START, target])[:, order], 1.0)
    assert np.allclose(command.arms[0].positions[-1], target)
    assert lab.run(lab.alice, command).status == ARRIVED
    assert len(lab.alice.arms["ur_arm"]._trajectory.messages) == 1


def test_a_planned_timing_is_sent_stretched_and_a_move_to_its_start_goes_first():
    """The plan's samples at the motion time; arms 1° off its start first move there, resting where the two meet."""
    names, rows = cindy_path()
    timing = retime(rows)
    command = planned_command("a200-0806", CINDY_ARMS, names, timing, 2.0 * timing.duration, rows[0])
    assert command.duration == 2.0 * timing.duration and command.minimum == timing.minimum
    assert np.array_equal(command.arms[0].positions, timing.positions[:, :6])
    assert np.allclose(command.arms[1].velocities, timing.velocities[:, 6:] / 2.0)
    here = rows[0].copy()
    here[1] += np.radians(1.0)
    led = planned_command("a200-0806", CINDY_ARMS, names, timing, 2.0 * timing.duration, here)
    lead = len(led.arms[0].positions) - len(timing.positions)
    assert lead > 0 and np.array_equal(led.arms[0].positions[0], here[:6])
    assert np.array_equal(led.arms[0].positions[lead:], timing.positions[:, :6])
    assert not np.any(led.arms[0].velocities[lead]) and not np.any(led.arms[1].velocities[lead])
    assert led.duration == command.duration, "the motion time asked, the move to the start included"
    assert np.isclose(led.minimum, timing.minimum + lead * timing.duration / (len(timing.positions) - 1))
    # * A timing handed in already slowed is taken at full speed first: the same command.
    assert np.allclose(planned_command("a200-0806", CINDY_ARMS, names, timing.lasting(30.0), 2.0 * timing.duration,
                                       here).arms[0].velocities, led.arms[0].velocities)
    # * Columns are matched by name, as `motion_command`'s: the right arm's first, each arm still gets its own.
    order = [*range(6, 12), *range(6)]
    swapped = planned_command("a200-0806", CINDY_ARMS, [names[i] for i in order], retime(rows[:, order]), 0.0,
                              rows[0, order])
    assert np.allclose(swapped.arms[0].positions, command.arms[0].positions)


@pytest.mark.parametrize("gap_deg", [0.001, 0.1, 2.0])
def test_a_move_to_the_start_of_a_plan_slowed_20_times_is_slowed_with_it(gap_deg):
    """A plan slowed 20x and arms a little off its start: lead and plan, at full speed, stretched together."""
    names, rows = cindy_path()
    timing = retime(rows)
    here = rows[0].copy()
    here[1] += np.radians(gap_deg)
    command = planned_command("a200-0806", CINDY_ARMS, names, timing, 20.0 * timing.duration, here)
    positions = np.hstack([motion.positions for motion in command.arms])
    velocities = np.hstack([motion.velocities for motion in command.arms])
    stretch = command.duration / command.minimum
    assert command.duration == 20.0 * timing.duration and stretch > 10.0
    assert np.array_equal(positions[0], here) and np.array_equal(positions[-1], rows[-1])
    step = command.duration / (len(positions) - 1)
    speed, acceleration = sampled_limits(positions, command.duration, velocities)
    cubic, cubic_speed = executed_limits(positions, velocities, step)
    assert max(speed, cubic_speed) <= JOINT_MOVE_MAX_SPEED / stretch + 1e-9
    assert max(acceleration, float(np.max(cubic))) <= SPLIT_ACCELERATION / stretch ** 2 + 1e-9


def test_a_tiny_plan_slowed_to_90_s_with_the_arms_2_degrees_off_takes_90_s():
    """The motion time covers the move to the start too: it never grows past what was asked (or 300 s)."""
    names = arm_joint_names("ur_arm")
    rows = np.array([START, START + [0.003, 0.0, 0.0, 0.0, 0.0, 0.0]])
    timing = retime(rows)
    here = START + [0.0, np.radians(2.0), 0.0, 0.0, 0.0, 0.0]
    command = planned_command("a200-0804", ("ur_arm",), names, timing, 90.0, here)
    assert timing.duration < 0.5 and command.duration == 90.0


def test_arms_at_the_start_within_a_hair_start_from_where_they_are_without_a_lead():
    """Under SAME_ROW off the start: no move first, the first sample is where the arms are."""
    names, rows = cindy_path()
    timing = retime(rows)
    here = rows[0] + 5e-6
    command = planned_command("a200-0806", CINDY_ARMS, names, timing, 0.0, here)
    assert len(command.arms[0].positions) == len(timing.positions)
    assert np.array_equal(command.arms[0].positions[0], here[:6]) and np.array_equal(timing.positions[0], rows[0])


@pytest.mark.parametrize("arms, names, why", [
    (CINDY_ARMS, [*arm_joint_names("left_ur_arm"), "base_joint"], "belong to no arm"),
    (CINDY_ARMS, arm_joint_names("left_ur_arm")[:4], "only partly"),
    (("ur_arm",), arm_joint_names("left_ur_arm"), "belong to no arm"),
])
def test_joints_that_are_not_the_robots_arms_are_refused(arms, names, why):
    """A joint of no configured arm, or an arm only partly named, never makes a command."""
    rows = np.zeros((2, len(names)))
    rows[1, 0] = 0.1
    with pytest.raises(ValueError, match=why):
        motion_command("a200-0806", arms, names, rows, 1.0)


def test_a_refused_trajectory_sends_nothing():
    """With the trajectory controller off, the arms refuse; nothing is published, nothing held."""
    lab = Lab()
    for arm in lab.cindy.arms.values():
        arm.state.controllers.active = None
    names, rows = cindy_path()
    outcome = lab.run(lab.cindy, motion_command("a200-0806", CINDY_ARMS, names, rows, 1.0))
    assert outcome.status == REFUSED and not outcome.ok and outcome.end is None
    assert not lab.cindy._multi_arm.messages and lab.holds(lab.cindy) == [0, 0]


def test_a_two_arm_send_fires_each_arms_trajectories_sent():
    """Recordings and message streams see a two-arm motion: one `trajectories_sent` record per arm, with its end."""
    lab = Lab()
    names, rows = cindy_path()
    records = {}
    for name, arm in lab.cindy.arms.items():
        arm.trajectories_sent.attach(lambda record, name=name: records.setdefault(name, []).append(record))
    command = motion_command("a200-0806", CINDY_ARMS, names, rows, 1.0)
    outcome = lab.run(lab.cindy, command)
    assert outcome.status == ARRIVED and len(lab.cindy._multi_arm.messages) == 1
    for motion in command.arms:
        sent, = records[motion.arm]
        assert sent.hold == 0 and sent.duration == command.duration and sent.waypoints == len(motion.positions)
        assert np.allclose(sent.target, motion.positions[-1])


def test_a_soft_stopped_or_unleased_robot_refuses_and_nothing_goes_out():
    """Soft stopped (until Resume), or leased to another plugin: REFUSED, saying why; nothing published or held.

    Cindy's two arms together and Alice's one arm, for real and in a dry run (`MotionRefused`, raised by the robot).
    """
    names, rows = cindy_path()
    for serial, why in (("a200-0806", "soft stopped"), ("a200-0804", "soft stopped"),
                        ("a200-0806", "is leased by another plugin: teleop")):
        lab = Lab()
        robot = lab.cindy if serial == "a200-0806" else lab.alice
        if why == "soft stopped":
            robot.soft_stop_latch.stopped = True
        else:
            robot.lease_slot.lease = None
            take_lease([robot.lease_slot], "another plugin: teleop")
        command = (motion_command(serial, CINDY_ARMS, names, rows, 1.0) if robot is lab.cindy else
                   motion_command(serial, ("ur_arm",), arm_joint_names("ur_arm"), rows[:, :6], 1.0))
        for dry_run in (False, True):
            outcome = lab.run(robot, command, dry_run=dry_run)
            assert outcome.status == REFUSED and why in outcome.reason and "not sent" not in outcome.reason
        sent = sum(len(arm._trajectory.messages) for arm in robot.arms.values())
        assert sent == 0 and (robot._multi_arm is None or not robot._multi_arm.messages)


def test_a_command_for_another_robot_is_refused():
    """Cindy's command sent to Alice sends nothing."""
    lab = Lab()
    names, rows = cindy_path()
    outcome = lab.run(lab.alice, motion_command("a200-0806", CINDY_ARMS, names, rows, 1.0))
    assert outcome.status == REFUSED and "not 0804" in outcome.reason
    assert not lab.alice.arms["ur_arm"]._trajectory.messages


def test_too_slow_times_out_and_holds_every_arm():
    """Arms running at half speed are still moving duration + 5 s after sending: TIMEOUT, every arm held."""
    lab = Lab(speed=0.3)
    names, rows = cindy_path()
    command = motion_command("a200-0806", CINDY_ARMS, names, rows, 8.0)
    outcome = lab.run(lab.cindy, command)
    assert outcome.status == TIMEOUT and outcome.seconds >= command.duration + ARRIVE_MARGIN - 1e-6
    assert lab.holds(lab.cindy) == [1, 1]


def test_stopped_half_way_holds():
    """Arms that stop at half the path are STOPPED a second after the time is up, with what remains, and held."""
    lab = Lab(follow=0.5)
    names, rows = cindy_path()
    outcome = lab.run(lab.cindy, motion_command("a200-0806", CINDY_ARMS, names, rows, 2.0))
    assert outcome.status == STOPPED and "short of the end" in outcome.reason
    assert max(outcome.end_error.values()) > np.radians(5.0) and lab.holds(lab.cindy) == [1, 1]


def test_lost_joint_states_are_said_once_then_the_unsent_hold_is_the_outcome():
    """Joint states stopping mid-motion: one error line, a timeout, then the unsent holds are the outcome.

    The arms refuse to hold on stale joints: HOLD_NOT_SENT, naming the arms and the pendant / e-stop, never "held".
    """
    lab = Lab(silent_from=10.5)
    names, rows = cindy_path()
    outcome = lab.run(lab.cindy, motion_command("a200-0806", CINDY_ARMS, names, rows, 2.0))
    lost = [line for line in lab.ctx.lines("error") if line.startswith("lost a200-0806 joint states")]
    assert outcome.status == HOLD_NOT_SENT and not outcome.ok and len(lost) == 1
    assert outcome.reason.startswith("HOLD NOT SENT on left_ur_arm, right_ur_arm") and "e-stop" in outcome.reason
    assert "not at the end" in outcome.reason and "; held" not in outcome.reason
    assert sum("HOLD NOT SENT" in line for line in lab.ctx.lines("error")) >= 2


def test_until_ends_the_motion_early_and_holds_every_arm():
    """`until` true a second in: ENDED, both arms held though only the left one moves; never true: ARRIVED."""
    lab = Lab()
    names, rows = cindy_path(("left_ur_arm",))
    command = motion_command("a200-0806", CINDY_ARMS, names, rows, 4.0)
    start = lab.ctx.t
    outcome = lab.run(lab.cindy, command, until=lambda: lab.ctx.t >= start + 0.95)
    assert outcome.status == ENDED and not outcome.ok and outcome.reason.endswith("every arm held")
    assert outcome.seconds == pytest.approx(1.0) and outcome.end_error["left_ur_arm"] > np.radians(1.0)
    assert lab.holds(lab.cindy) == [1, 1]
    lab = Lab()
    assert lab.run(lab.cindy, command, until=lambda: False).status == ARRIVED and lab.holds(lab.cindy) == [0, 0]


def test_a_cancel_holds_every_arm_and_is_raised():
    """Cancelling the waiting task holds both arms in the same step, then raises CancelledError."""
    lab = Lab()
    names, rows = cindy_path()
    command = motion_command("a200-0806", CINDY_ARMS, names, rows, 4.0)

    async def scenario():
        task = asyncio.ensure_future(send_motion(lab.ctx, lab.cindy, command))
        while lab.ctx.t < 11.0 and not task.done():
            await asyncio.sleep(0)
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(scenario())
    assert lab.holds(lab.cindy) == [1, 1]


def test_a_dry_run_runs_every_check_and_publishes_nothing():
    """A dry run builds each trajectory (an arm off its start refuses) and sends nothing either way."""
    lab = Lab()
    names, rows = cindy_path()
    command = motion_command("a200-0806", CINDY_ARMS, names, rows, 2.0)
    outcome = lab.run(lab.cindy, command, dry_run=True)
    assert outcome.status == DRY_RUN and outcome.ok
    banners = [line for line in lab.ctx.lines("warn") if "DRY RUN a200-0806" in line]
    assert len(banners) == 2 and all("NOT SENT" in line for line in banners)
    lab.cindy.arms["right_ur_arm"].state.joint_positions["right_ur_arm_elbow_joint"] += 0.2
    assert lab.run(lab.cindy, command, dry_run=True).status == REFUSED
    assert not lab.cindy._multi_arm.messages and not any(arm._trajectory.messages for arm in lab.cindy.arms.values())


def test_the_record_is_json():
    """A command and an outcome go through JSON."""
    import json
    lab = Lab()
    names, rows = cindy_path()
    command = motion_command("a200-0806", CINDY_ARMS, names, rows, 2.0)
    outcome = lab.run(lab.cindy, command)
    record = json.loads(json.dumps({"command": command.as_record(), "outcome": outcome.as_record()}))
    assert record["command"]["arms"] == list(CINDY_ARMS) and record["outcome"]["status"] == ARRIVED
    assert command.travel == pytest.approx(0.3)


# --- --- --- --- --- THROUGH THE RELAY --- --- --- --- ---

def test_with_a_relay_both_arms_arrive_through_one_goal():
    """The motion is one goal, nothing on the old topic; the relay's SUCCESSFUL and the joints at the end: ARRIVED."""
    lab = Lab(relay=True)
    names, rows = cindy_path()
    command = motion_command("a200-0806", CINDY_ARMS, names, rows, 3.0)
    outcome = lab.run(lab.cindy, command)
    assert outcome.status == ARRIVED and max(outcome.end_error.values()) < np.radians(0.5)
    sent, = lab.relay.client.goals
    assert np.allclose([point.velocities for point in sent.goal.trajectory1.points], command.arms[0].velocities)
    assert np.allclose(sent.goal.trajectory2.points[-1].positions, command.arms[1].positions[-1])
    assert not lab.cindy._multi_arm.messages and lab.relay.held == 0


def test_arriving_waits_for_the_relays_result_so_the_next_motion_is_taken():
    """The relay ends its goal a tick after the arms arrive: ARRIVED only then, and a motion sent at once runs."""
    lab = Lab(relay=True)
    names, rows = cindy_path()
    start = lab.ctx.t
    outcome = lab.run(lab.cindy, motion_command("a200-0806", CINDY_ARMS, names, rows, 3.0))
    assert outcome.status == ARRIVED and lab.cindy.multi_arm_goal.status == Result.SUCCESSFUL
    for arm in lab.cindy.arms.values():  # * the arm's own "still moving" guard is not what this test is about
        arm.state.is_executing, arm.state.last_motion_time = False, None
    # * The relay takes the goal a tick after the send, so its result comes two to three ticks after the time is up.
    assert 3.0 + RelayDriver.END_LAG <= lab.ctx.t - start < 3.0 + RESULT_WAIT
    back = motion_command("a200-0806", CINDY_ARMS, names, rows[::-1], 3.0)
    assert lab.run(lab.cindy, back).status == ARRIVED and len(lab.relay.client.goals) == 2


def test_arriving_waits_only_so_long_for_a_result_that_never_comes():
    """A result lost on the way: ARRIVED by the joints once RESULT_WAIT has passed, as on the old topic."""
    lab = Lab(relay=True)
    lab.relay.END_LAG = 60.0
    names, rows = cindy_path()
    outcome = lab.run(lab.cindy, motion_command("a200-0806", CINDY_ARMS, names, rows, 3.0))
    assert outcome.status == ARRIVED and lab.cindy.multi_arm_goal.status is None
    assert 3.0 + RESULT_WAIT <= outcome.seconds < 3.0 + 2 * RESULT_WAIT


def test_a_result_that_is_not_successful_with_the_arms_at_the_end_is_the_cut_short_case():
    """The relay ends the goal ARM_ABORTED while its result is waited for: STOPPED and held, not ARRIVED."""
    lab = Lab(relay=True)
    lab.relay.END_LAG = 60.0
    names, rows = cindy_path()
    start = lab.ctx.t

    def cut() -> str:
        """Not a watch: the relay ends the goal just after the motion's time is up."""
        if lab.ctx.t >= start + 3.15 and lab.relay.held == 0:
            lab.relay.end(Result.ARM_ABORTED, "the right arm gave up")
        return ""

    outcome = lab.run(lab.cindy, motion_command("a200-0806", CINDY_ARMS, names, rows, 3.0), watch=cut)
    assert outcome.status == STOPPED and "the arm relay stopped the motion: the right arm gave up" in outcome.reason
    assert max(outcome.end_error.values()) < np.radians(0.5)


def test_on_sent_waits_for_the_relays_first_feedback():
    """With a relay the motion counts as sent once the relay feeds it, a tick after sending, not at the send."""
    lab = Lab(relay=True)
    names, rows = cindy_path()
    start, said = lab.ctx.t, []
    outcome = lab.run(lab.cindy, motion_command("a200-0806", CINDY_ARMS, names, rows, 3.0),
                      on_sent=lambda: said.append(lab.ctx.t - start))
    assert outcome.status == ARRIVED and said == [pytest.approx(0.1)]


def test_on_sent_is_at_the_send_on_the_old_topic_and_for_one_arm():
    """No goal to wait for: sent is said before the first tick."""
    lab = Lab()
    names, rows = cindy_path()
    start, said = lab.ctx.t, []
    lab.run(lab.cindy, motion_command("a200-0806", CINDY_ARMS, names, rows, 1.0),
            on_sent=lambda: said.append(lab.ctx.t - start))
    lab.run(lab.alice, motion_command("a200-0804", ("ur_arm",), arm_joint_names("ur_arm"),
                                      np.array([START, START + 0.1]), 1.0), on_sent=lambda: said.append("alice"))
    assert said == [0.0, "alice"]


def test_on_sent_is_called_for_a_goal_never_fed_once_it_ends_otherwise_than_refused():
    """Feedback lost: an arrival by the joints still says sent, once, before the outcome."""
    lab = Lab(relay=True)
    lab.relay.feeds = False
    names, rows = cindy_path()
    said = []
    outcome = lab.run(lab.cindy, motion_command("a200-0806", CINDY_ARMS, names, rows, 3.0),
                      on_sent=lambda: said.append(1))
    assert outcome.status == ARRIVED and said == [1]


@pytest.mark.parametrize("status", [None, Result.SPEED_SCALING_DIFFERS, Result.ARM_REJECTED, Result.INVALID])
def test_a_goal_the_relay_refuses_is_refused_with_its_line_within_a_tick(status):
    """Not taken (None), or ended at once with a refusing status: REFUSED a tick after sending, nothing held or sent."""
    lab = Lab(relay=True)
    lab.relay.accept, lab.relay.refuse = status is not None, status
    names, rows = cindy_path()
    start, said = lab.ctx.t, []
    outcome = lab.run(lab.cindy, motion_command("a200-0806", CINDY_ARMS, names, rows, 3.0),
                      on_sent=lambda: said.append(1))
    assert outcome.status == REFUSED and not outcome.ok and outcome.end is None and not outcome.holds
    assert "arm relay refused the motion" in outcome.reason and not said
    assert (RelayDriver.REFUSED if status is not None else "did not take the goal") in outcome.reason
    assert lab.ctx.t - start == pytest.approx(0.1) and lab.relay.held == 0 and not lab.relay.holds.calls
    assert outcome.seconds == pytest.approx(0.1) and not any(lab.own_holds.values())


def test_a_goal_sent_while_the_relay_still_brakes_is_refused_as_busy():
    """Right after a hold the relay is busy: the motion is REFUSED with its line, nothing moves."""
    lab = Lab(relay=True)
    names, rows = cindy_path()
    command = motion_command("a200-0806", CINDY_ARMS, names, rows, 4.0)
    start = lab.ctx.t
    assert lab.run(lab.cindy, command, until=lambda: lab.ctx.t >= start + 0.95).status == ENDED
    lab.ticks(1)
    for arm in lab.cindy.arms.values():
        arm.state.is_executing, arm.state.last_motion_time = False, None
    here = np.concatenate([arm.joint_vector() for arm in lab.cindy.arms.values()])
    outcome = lab.run(lab.cindy, motion_command("a200-0806", CINDY_ARMS, names, np.array([here, rows[-1]]), 2.0))
    assert outcome.status == REFUSED and RelayDriver.BUSY in outcome.reason


def test_with_neither_the_action_server_nor_a_reader_of_the_old_topic_the_motion_is_refused():
    """No arm relay on the robot: REFUSED at once with that reason, not "stopped short" after the motion's time."""
    lab = Lab(relay=True)
    lab.relay.client.ready, lab.cindy._multi_arm.subscribers = False, 0
    names, rows = cindy_path()
    start, said = lab.ctx.t, []
    outcome = lab.run(lab.cindy, motion_command("a200-0806", CINDY_ARMS, names, rows, 3.0),
                      on_sent=lambda: said.append(1))
    assert outcome.status == REFUSED and "no arm relay on a200-0806" in outcome.reason
    assert lab.ctx.t == start and not said and not lab.cindy._multi_arm.messages


@pytest.mark.parametrize("status", [Result.ARM_ABORTED, Result.SPEED_SCALING_DIVERGED, Result.HELD])
def test_a_goal_the_relay_cuts_short_stops_at_once_with_its_line_and_is_held_again(status):
    """The relay ends the goal a second in: STOPPED in that tick with its line, not a timeout; each arm held again.

    The goal is over, so the relay is not asked: each arm's own hold goes out at once.
    """
    lab = Lab(relay=True)
    names, rows = cindy_path()
    start = lab.ctx.t

    def cut() -> str:
        """Not a watch: the relay ends the goal once a second has passed."""
        if lab.ctx.t >= start + 0.95 and lab.relay.held == 0:
            lab.relay.end(status, "the left arm gave up")
        return ""

    outcome = lab.run(lab.cindy, motion_command("a200-0806", CINDY_ARMS, names, rows, 4.0), watch=cut)
    assert outcome.status == STOPPED and not outcome.ok
    assert "the arm relay stopped the motion: the left arm gave up; every arm held" == outcome.reason
    assert outcome.seconds == pytest.approx(1.0) and outcome.holds == {"left_ur_arm": True, "right_ur_arm": True}
    assert not lab.relay.holds.calls and [len(holds) for holds in lab.own_holds.values()] == [1, 1]
    assert outcome.end_error["left_ur_arm"] > np.radians(1.0)


def test_a_successful_goal_whose_arms_are_short_of_the_end_is_still_stopped():
    """The relay's SUCCESSFUL does not count as arriving: arms short of the end are STOPPED and held, as before."""
    lab = Lab(relay=True, follow=0.5)
    names, rows = cindy_path()
    outcome = lab.run(lab.cindy, motion_command("a200-0806", CINDY_ARMS, names, rows, 2.0))
    assert lab.cindy.multi_arm_goal.status == Result.SUCCESSFUL
    assert outcome.status == STOPPED and "short of the end" in outcome.reason
    assert not lab.relay.holds.calls and [len(holds) for holds in lab.own_holds.values()] == [1, 1]


def test_with_a_relay_an_ended_motion_is_held_by_one_request():
    """`until` true a second in: one hold asked of the relay, which brakes both arms; the monitor sends no hold."""
    lab = Lab(relay=True)
    names, rows = cindy_path()
    start = lab.ctx.t
    outcome = lab.run(lab.cindy, motion_command("a200-0806", CINDY_ARMS, names, rows, 4.0),
                      until=lambda: lab.ctx.t >= start + 0.95)
    assert outcome.status == ENDED and outcome.holds == {"left_ur_arm": True, "right_ur_arm": True}
    lab.ticks(4)
    assert len(lab.relay.holds.calls) == 1 and lab.relay.held == 1 and not any(lab.own_holds.values())
    assert lab.cindy.multi_arm_goal.status == Result.HELD
    stopped = [arm.joint_vector() for arm in lab.cindy.arms.values()]
    lab.ticks(5)
    assert np.allclose(stopped, [arm.joint_vector() for arm in lab.cindy.arms.values()], atol=1e-6)


@pytest.mark.parametrize("answer, ticks", [(False, 1), (None, 3)])
def test_a_hold_the_relay_refuses_or_never_answers_reaches_each_arm(answer, ticks):
    """After a cancel-like end, a relay that refuses the hold (next tick) or stays silent (0.3 s): each arm's own."""
    lab = Lab(relay=True)
    lab.relay.hold_answer = answer
    names, rows = cindy_path()
    start = lab.ctx.t
    outcome = lab.run(lab.cindy, motion_command("a200-0806", CINDY_ARMS, names, rows, 4.0),
                      until=lambda: lab.ctx.t >= start + 0.95)
    assert outcome.status == ENDED and not any(lab.own_holds.values())
    lab.ticks(ticks)
    assert [len(holds) for holds in lab.own_holds.values()] == [1, 1] and lab.relay.held == 0
