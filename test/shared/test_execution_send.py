"""Sending a motion to fake arms that follow it: arrived, refused, timed out, stopped short, cancelled, a dry run."""

from __future__ import annotations

import asyncio

import numpy as np
import pytest
from plugin_fakes import ArmDriver, FakeContext, fake_arm, fake_node, fake_robot, lease_to_test

from husky_assembly_teleop.robot_interface.robot_lease import take_lease
from husky_assembly_teleop.shared.execution.send import (ARRIVED, ARRIVE_MARGIN, DRY_RUN, ENDED, HOLD_NOT_SENT,
                                                         REFUSED, STOPPED, TIMEOUT, motion_command, planned_command,
                                                         send_motion)
from husky_assembly_teleop.robot_interface.arm import JOINT_MOVE_MAX_SPEED
from husky_assembly_teleop.shared.execution.retime import (SPLIT_ACCELERATION, executed_limits, retime,
                                                           sampled_limits)
from husky_assembly_teleop.shared.assembly_planning.joints import arm_joint_names

pytestmark = pytest.mark.safety

START = np.array([0.0, -1.5, 1.5, 0.0, 0.5, 0.0])
CINDY_ARMS = ("left_ur_arm", "right_ur_arm")


class Lab:
    """Cindy (two arms) and Alice (one), at START, each arm driven by an `ArmDriver`."""

    def __init__(self, **driver):
        """Build the robots; `driver` options go to every arm's driver (follow, silent_from, speed)."""
        self.ctx = FakeContext(step=self.tick)
        node = fake_node(self.ctx.now, self.ctx.logs)
        # * Leased to the test, as a plugin's task has the robot's lease while it sends.
        self.cindy = lease_to_test(fake_robot(node, "a200-0806", [fake_arm(node, name, START) for name in CINDY_ARMS]))
        self.alice = lease_to_test(fake_robot(node, "a200-0804", [fake_arm(node, "ur_arm", START)]))
        self.drivers = [ArmDriver(arm, robot, **driver) for robot in (self.cindy, self.alice)
                        for arm in robot.arms.values()]

    def tick(self, t: float) -> None:
        """Every arm moves and reports."""
        for driver in self.drivers:
            driver.tick(t)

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
