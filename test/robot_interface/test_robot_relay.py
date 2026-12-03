"""A two-arm robot's motion and hold through its on-board relay, and the fallbacks without it, without ROS."""

from __future__ import annotations

import numpy as np
import pytest
from crl_husky_msgs.action import FollowMultiArmTrajectory
from plugin_fakes import RelayDriver, fake_arm, fake_node, fake_robot, lease_to_test

from husky_assembly_teleop.robot_interface.arm import FREE_DRIVE_CONTROLLER, SCALED_JOINT_TRAJECTORY_CONTROLLER
from husky_assembly_teleop.robot_interface.robot import HOLD_ANSWER_DEADLINE

pytestmark = pytest.mark.safety

Result = FollowMultiArmTrajectory.Result
START = np.array([0.0, -1.5, 1.5, 0.0, 0.5, 0.0])
ARMS = ("left_ur_arm", "right_ur_arm")


class Lab:
    """Cindy with a relay (or Alice, one arm, without), at START, at a time the test moves on.

    Attributes:
        robot: The robot, leased to the test.
        relay: Its `RelayDriver`, or None for one arm.
        logs: (level, line) of everything logged.
        sent: Arm name -> the `trajectories_sent` records of what the monitor itself sent that arm.
    """

    def __init__(self, arms=ARMS):
        """Build the robot; every arm measured now."""
        self.t, self.logs = 10.0, []
        node = fake_node(lambda: self.t, self.logs)
        self.robot = lease_to_test(fake_robot(node, "a200-0806", [fake_arm(node, name, START) for name in arms]))
        self.relay = RelayDriver(self.robot) if len(arms) == 2 else None
        self.sent = {name: [] for name in arms}
        for name, arm in self.robot.arms.items():
            arm.trajectories_sent.attach(self.sent[name].append)

    def tick(self, seconds: float = 0.1) -> None:
        """Move time on and let the relay answer."""
        self.t += seconds
        self.relay.tick(self.t)

    def send(self) -> bool:
        """Send a short two-arm motion from rest: the left arm's first joint, the right arm's second."""
        for arm in self.robot.arms.values():
            arm.state.is_executing, arm.state.last_motion_time = False, None
        ends = {"left_ur_arm": START + [0.1, 0, 0, 0, 0, 0], "right_ur_arm": START + [0, 0.1, 0, 0, 0, 0]}
        return self.robot.send_multi_arm_trajectory({name: [START, end] for name, end in ends.items()}, 2.0)

    def holds_sent(self) -> list[int]:
        """How many holds the monitor itself sent each arm."""
        return [sum(record.hold for record in records) for records in self.sent.values()]

    def lines(self, level: str) -> str:
        """Every logged line of `level`."""
        return "\n".join(line for kept, line in self.logs if kept == level)


# --- --- --- --- --- THE MOTION --- --- --- --- ---

def test_a_two_arm_motion_is_one_goal_with_each_arms_half_in_arm_order():
    """The goal carries the left arm's trajectory first; nothing goes out on the old topic, recordings see both."""
    lab = Lab()
    assert lab.send()
    sent, = lab.relay.client.goals
    assert sent.goal.trajectory1.points[-1].positions[0] == pytest.approx(0.1)
    assert sent.goal.trajectory2.points[-1].positions[1] == pytest.approx(-1.4)
    assert not lab.robot._multi_arm.messages
    assert [len(records) for records in lab.sent.values()] == [1, 1] and lab.holds_sent() == [0, 0]
    assert all(arm.state.is_executing for arm in lab.robot.arms.values())


def test_the_goals_answers_arrive_later_and_are_kept():
    """Nothing is known at the send; then the relay takes the goal, feeds it, and ends it."""
    lab = Lab()
    lab.send()
    goal = lab.robot.multi_arm_goal
    assert goal.accepted is None and goal.status is None and not goal.refused and not goal.cut_short
    lab.tick()
    assert goal.accepted is True and goal.feedback.speed_scaling1 == 1.0 and goal.status is None
    lab.tick(2.0)
    assert goal.status == Result.SUCCESSFUL and goal.message == "both arms arrived" and goal.error_codes == (0, 0)
    assert not goal.refused and not goal.cut_short


def test_without_the_action_server_the_motion_goes_out_on_the_old_topic_said_once():
    """A robot not yet updated: the old message, both halves, no goal to watch; the log says so once."""
    lab = Lab()
    lab.relay.client.ready = False
    assert lab.send() and lab.send()
    assert lab.robot.multi_arm_goal is None and not lab.relay.client.goals
    first, _second = lab.robot._multi_arm.messages
    assert first.trajectory1.points[-1].positions[0] == pytest.approx(0.1) and len(first.trajectory2.points) == 2
    assert lab.lines("warn").count("old topic") == 1
    assert [len(records) for records in lab.sent.values()] == [2, 2]


def test_a_goal_after_the_topic_is_watched_again():
    """The relay's action server appearing later is used at the next send."""
    lab = Lab()
    lab.relay.client.ready = False
    lab.send()
    lab.relay.client.ready = True
    lab.send()
    assert lab.robot.multi_arm_goal is not None and len(lab.relay.client.goals) == 1


def test_a_goal_the_relay_does_not_take_is_refused():
    """Not taken at all: refused, with a line saying so."""
    lab = Lab()
    lab.relay.accept = False
    lab.send()
    lab.tick()
    goal = lab.robot.multi_arm_goal
    assert goal.accepted is False and goal.refused and not goal.cut_short and "did not take" in goal.message
    assert "refused" in lab.lines("error")


@pytest.mark.parametrize("status, refused, cut_short", [
    (Result.SUCCESSFUL, False, False),
    (Result.SPEED_SCALING_DIFFERS, True, False),
    (Result.ARM_REJECTED, True, False),
    (Result.INVALID, True, False),
    (Result.ARM_ABORTED, False, True),
    (Result.SPEED_SCALING_DIVERGED, False, True),
    (Result.HELD, False, True),
    (99, False, True),
])
def test_each_result_status_reads_as_refused_cut_short_or_neither(status, refused, cut_short):
    """The refusing statuses never ran; every other unsuccessful one, even one not known here, was cut short."""
    lab = Lab()
    lab.send()
    sent, = lab.relay.client.goals
    sent.accept()
    sent.finish(Result(status=status, message="why", error_code1=-4, error_code2=0))
    goal = lab.robot.multi_arm_goal
    assert (goal.status, goal.refused, goal.cut_short) == (status, refused, cut_short)
    assert goal.message == "why" and goal.error_codes == (-4, 0)


def test_an_older_goals_answers_do_not_touch_the_newest():
    """Each goal keeps its own answers: the first one's result arriving after a second send leaves the second open."""
    lab = Lab()
    lab.send()
    first = lab.robot.multi_arm_goal
    lab.send()
    older, _newer = lab.relay.client.goals
    older.accept()
    older.finish(Result(status=Result.HELD, message="replaced"))
    assert first.cut_short and lab.robot.multi_arm_goal.accepted is None and lab.robot.multi_arm_goal.status is None


# --- --- --- --- --- THE HOLD --- --- --- --- ---

def test_the_relay_holds_both_arms_with_one_request_and_no_lease():
    """Both arms under the trajectory controller: one request, no trajectory from the monitor, the wrench zeroed."""
    lab = Lab()
    lab.robot.lease_slot.lease = None
    assert lab.robot.hold() == {"left_ur_arm": True, "right_ur_arm": True}
    assert len(lab.relay.holds.calls) == 1 and lab.holds_sent() == [0, 0]
    assert all(len(arm._target_wrench.messages) == 1 for arm in lab.robot.arms.values())
    lab.tick()
    lab.tick(HOLD_ANSWER_DEADLINE)
    assert lab.relay.held == 1 and lab.holds_sent() == [0, 0] and not lab.relay.timer.running
    assert "holds both arms" in lab.lines("info") and not lab.lines("error")


def test_a_hold_the_relay_refuses_goes_to_each_arm_at_its_answer():
    """`success=False`: each arm's own hold goes out in the tick the answer arrives, said as an error."""
    lab = Lab()
    lab.relay.hold_answer = False
    assert lab.robot.hold() == {"left_ur_arm": True, "right_ur_arm": True}
    assert lab.holds_sent() == [0, 0]
    lab.tick(0.05)
    assert lab.holds_sent() == [1, 1] and RelayDriver.STALE in lab.lines("error")
    lab.tick(HOLD_ANSWER_DEADLINE)
    assert lab.holds_sent() == [1, 1] and not lab.relay.timer.running


def test_a_hold_the_relay_never_answers_goes_to_each_arm_at_the_deadline():
    """No answer: nothing until the deadline, then each arm's own hold, once; an answer after it changes nothing."""
    lab = Lab()
    lab.relay.hold_answer = None
    assert lab.robot.hold() == {"left_ur_arm": True, "right_ur_arm": True}
    lab.tick(HOLD_ANSWER_DEADLINE - 0.05)
    assert lab.holds_sent() == [0, 0]
    lab.tick(0.05)
    assert lab.holds_sent() == [1, 1] and "did not answer the hold" in lab.lines("error")
    lab.relay.hold_answer = False
    lab.tick(HOLD_ANSWER_DEADLINE)
    assert lab.holds_sent() == [1, 1] and len(lab.relay.holds.calls) == 1


def test_a_second_hold_before_the_answer_asks_once_and_keeps_the_deadline():
    """Holding again while the relay is silent neither asks again nor pushes the deadline back."""
    lab = Lab()
    lab.relay.hold_answer = None
    lab.robot.hold()
    lab.tick(HOLD_ANSWER_DEADLINE - 0.05)
    assert lab.robot.hold() == {"left_ur_arm": True, "right_ur_arm": True} and len(lab.relay.holds.calls) == 1
    lab.tick(0.05)
    assert lab.holds_sent() == [1, 1]


def test_a_one_arm_robot_holds_its_arm_itself():
    """No relay on one arm: the arm's own hold, at once."""
    lab = Lab(arms=("ur_arm",))
    assert lab.robot.hold() == {"ur_arm": True} and lab.holds_sent() == [1]


def test_an_arm_under_another_controller_makes_each_arm_hold_itself():
    """The relay's hold only covers the trajectory controller: with one arm in free drive nothing is asked of it."""
    lab = Lab()
    left, right = lab.robot.arms.values()
    left.state.controllers.active = FREE_DRIVE_CONTROLLER
    assert lab.robot.hold() == {"left_ur_arm": True, "right_ur_arm": True}
    assert not lab.relay.holds.calls and lab.holds_sent() == [0, 1]
    assert left.controllers.switches == [SCALED_JOINT_TRAJECTORY_CONTROLLER]


def test_without_the_hold_service_each_arm_holds_itself():
    """A relay without the hold service (a robot not yet updated), or gone: the arms' own holds, at once."""
    lab = Lab()
    lab.relay.holds.ready = False
    assert lab.robot.hold() == {"left_ur_arm": True, "right_ur_arm": True}
    assert not lab.relay.holds.calls and lab.holds_sent() == [1, 1]


def test_a_request_that_raises_still_holds_each_arm():
    """The hold never raises: a client that fails leaves each arm its own hold."""
    lab = Lab()
    lab.relay.holds.call_async = lambda _request: 1 / 0
    assert lab.robot.hold() == {"left_ur_arm": True, "right_ur_arm": True}
    assert lab.holds_sent() == [1, 1] and "ZeroDivisionError" in lab.lines("error")


def test_an_arm_whose_own_hold_could_not_go_out_is_not_called_held():
    """Stale joints here: the relay is still asked (its joint states may be fresh), but that arm's entry is False.

    When the relay then refuses, the arm with fresh joints gets its own hold and the other says HOLD NOT SENT.
    """
    lab = Lab()
    lab.relay.hold_answer = False
    lab.robot.arms["left_ur_arm"].state.last_update_time -= 1.0
    assert lab.robot.hold() == {"left_ur_arm": False, "right_ur_arm": True}
    assert len(lab.relay.holds.calls) == 1
    lab.tick(0.05)
    assert lab.holds_sent() == [0, 1] and "HOLD NOT SENT" in lab.lines("error")
