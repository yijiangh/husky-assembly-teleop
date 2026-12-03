"""A two-arm robot's motion and hold through its on-board relay, and the fallbacks without it, without ROS.

The relay holds only a goal it runs and has just fed (`Lab().moving()`); every other hold is each arm's own.
"""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest
from crl_husky_msgs.action import FollowMultiArmTrajectory
from plugin_fakes import RelayDriver, fake_arm, fake_node, fake_robot, lease_to_test

from rclpy.clock import ClockType

from husky_assembly_teleop.robot_interface.connections import RosConnections
from husky_assembly_teleop.robot_interface.robot import (ASKED, FEEDBACK_FRESH, HELD, HOLD_ANSWER_DEADLINE, NOT_HELD,
                                                         RELAY)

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
        asked: The `holds_asked` records.
        stale: The arms whose joint states stopped coming; every other arm is measured at each tick.
    """

    def __init__(self, arms=ARMS):
        """Build the robot; every arm measured now."""
        self.t, self.logs = 10.0, []
        node = fake_node(lambda: self.t, self.logs)
        self.robot = lease_to_test(fake_robot(node, "a200-0806", [fake_arm(node, name, START) for name in arms]))
        self.relay = RelayDriver(self.robot) if len(arms) == 2 else None
        self.sent, self.asked, self.stale = {name: [] for name in arms}, [], set()
        self.robot.holds_asked.attach(self.asked.append)
        for name, arm in self.robot.arms.items():
            arm.trajectories_sent.attach(self.sent[name].append)

    def tick(self, seconds: float = 0.1) -> None:
        """Move time on, measure the arms and let the relay answer."""
        self.t += seconds
        for name, arm in self.robot.arms.items():
            if name not in self.stale:
                arm.state.last_update_time = self.t
        self.relay.tick(self.t)

    def send(self) -> bool:
        """Send a short two-arm motion from rest: the left arm's first joint, the right arm's second."""
        for arm in self.robot.arms.values():
            arm.state.is_executing, arm.state.last_motion_time = False, None
        ends = {"left_ur_arm": START + [0.1, 0, 0, 0, 0, 0], "right_ur_arm": START + [0, 0.1, 0, 0, 0, 0]}
        return self.robot.send_multi_arm_trajectory({name: [START, end] for name, end in ends.items()}, 2.0)

    def moving(self) -> "Lab":
        """Send, and let the relay take and feed the goal: a two-arm motion runs. Returns the lab."""
        self.send()
        self.tick()
        return self

    def answers(self) -> list[str]:
        """The `answer` of each `holds_asked` record."""
        return [record.answer for record in self.asked]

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
    assert goal.accepted is True and goal.fed == pytest.approx(lab.t) and goal.started and goal.status is None
    lab.tick(2.0)
    assert goal.status is None and goal.fed == pytest.approx(lab.t)
    lab.tick()
    assert goal.status == Result.SUCCESSFUL and goal.message == "both arms arrived"
    assert not goal.refused and not goal.cut_short


def test_without_the_action_server_the_motion_goes_out_on_the_old_topic_someone_reads():
    """A robot not yet updated: the old message, both halves, no goal to watch; said when the path changes."""
    lab = Lab()
    lab.relay.client.ready = False
    assert lab.send() and lab.send()
    assert lab.robot.multi_arm_goal is None and not lab.relay.client.goals
    first, _second = lab.robot._multi_arm.messages
    assert first.trajectory1.points[-1].positions[0] == pytest.approx(0.1) and len(first.trajectory2.points) == 2
    assert lab.lines("warn").count("old topic") == 1
    assert [len(records) for records in lab.sent.values()] == [2, 2]


def test_each_change_between_the_action_and_the_topic_is_said():
    """The action server appearing later is used at the next send, and going again is said again."""
    lab = Lab()
    lab.send()
    assert "old topic" not in lab.lines("warn") and "goals again" not in lab.lines("info")
    lab.relay.client.ready = False
    lab.send()
    lab.relay.client.ready = True
    lab.send()
    assert lab.robot.multi_arm_goal is not None and len(lab.relay.client.goals) == 2
    assert lab.lines("info").count("goals again") == 1
    lab.relay.client.ready = False
    lab.send()
    assert lab.lines("warn").count("old topic") == 2


def test_with_no_action_server_and_nobody_on_the_old_topic_the_motion_is_refused():
    """No relay at all: nothing goes out or is recorded as sent, and the refusal names the robot."""
    lab = Lab()
    lab.relay.client.ready, lab.robot._multi_arm.subscribers = False, 0
    assert not lab.send()
    assert not lab.robot._multi_arm.messages and not lab.relay.client.goals and not any(lab.sent.values())
    assert "no arm relay on a200-0806" in lab.robot.last_refusal.reason
    assert "no arm relay on a200-0806" in lab.lines("error")
    assert not any(arm.state.is_executing for arm in lab.robot.arms.values())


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
    assert goal.message == "why" and goal.started == (not refused)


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

def test_the_relay_holds_both_arms_of_a_running_goal_with_one_request_and_no_lease():
    """A goal runs and was just fed: one request, no trajectory from the monitor, the wrench zeroed, both recorded."""
    lab = Lab().moving()
    lab.robot.lease_slot.lease = None
    assert lab.robot.hold() == {"left_ur_arm": True, "right_ur_arm": True}
    assert len(lab.relay.holds.calls) == 1 and lab.holds_sent() == [0, 0] and lab.robot.hold_pending
    assert all(len(arm._target_wrench.messages) == 1 for arm in lab.robot.arms.values())
    lab.tick()
    lab.tick(HOLD_ANSWER_DEADLINE)
    assert lab.relay.held == 1 and lab.holds_sent() == [0, 0] and not lab.relay.timer.running
    assert lab.robot.multi_arm_goal.status == Result.HELD and not lab.robot.hold_pending
    assert "holds both arms" in lab.lines("info") and "holding each arm by itself" not in lab.lines("error")
    asked, held = lab.asked
    assert (asked.answer, asked.update_time) == (ASKED, pytest.approx(10.1))
    assert (held.answer, held.message, held.update_time) == (HELD, RelayDriver.HOLDS, pytest.approx(10.2))


@pytest.mark.parametrize("state", ["no goal", "not answered", "never fed", "feedback stale", "ended", "on the topic"])
def test_without_a_goal_just_fed_each_arm_holds_itself_at_once(state):
    """The relay is asked only while a running goal's fresh feedback shows it alive: else no request, no wait."""
    lab = Lab()
    if state == "not answered":
        lab.send()
    elif state == "never fed":
        lab.relay.feeds = False
        lab.moving()
    elif state == "feedback stale":
        lab.moving()
        lab.t += FEEDBACK_FRESH + 0.01
    elif state == "ended":
        lab.moving()
        lab.relay.end(Result.ARM_ABORTED, "an arm gave up")
    elif state == "on the topic":
        lab.moving()
        lab.relay.client.ready = False
        lab.send()
    assert lab.robot.hold() == {"left_ur_arm": True, "right_ur_arm": True}
    assert not lab.relay.holds.calls and lab.holds_sent() == [1, 1]
    assert not lab.asked and not lab.robot.hold_pending and not lab.relay.timer.running


def test_feedback_a_little_older_than_a_few_ticks_still_shows_the_relay_alive():
    """Just inside FEEDBACK_FRESH the relay is asked."""
    lab = Lab().moving()
    lab.t += FEEDBACK_FRESH - 0.01
    lab.robot.hold()
    assert len(lab.relay.holds.calls) == 1 and lab.holds_sent() == [0, 0]


def test_a_hold_the_relay_refuses_goes_to_each_arm_at_its_answer():
    """`success=False`: each arm's own hold goes out in the tick the answer arrives, said as an error, recorded."""
    lab = Lab().moving()
    lab.relay.hold_answer = False
    assert lab.robot.hold() == {"left_ur_arm": True, "right_ur_arm": True}
    assert lab.holds_sent() == [0, 0]
    lab.tick(0.05)
    assert lab.holds_sent() == [1, 1] and RelayDriver.STALE in lab.lines("error")
    assert lab.answers() == [ASKED, NOT_HELD] and RelayDriver.STALE in lab.asked[-1].message
    lab.tick(HOLD_ANSWER_DEADLINE)
    assert lab.holds_sent() == [1, 1] and not lab.relay.timer.running


def test_a_hold_the_relay_never_answers_goes_to_each_arm_at_the_deadline():
    """No answer: nothing until the deadline, then each arm's own hold, once; an answer after it changes nothing."""
    lab = Lab().moving()
    lab.relay.hold_answer = None
    assert lab.robot.hold() == {"left_ur_arm": True, "right_ur_arm": True}
    lab.tick(HOLD_ANSWER_DEADLINE - 0.05)
    assert lab.holds_sent() == [0, 0]
    lab.tick(0.05)
    assert lab.holds_sent() == [1, 1] and "did not answer the hold" in lab.lines("error")
    assert lab.answers() == [ASKED, NOT_HELD] and "did not answer" in lab.asked[-1].message
    lab.relay.hold_answer = False
    lab.tick(HOLD_ANSWER_DEADLINE)
    assert lab.holds_sent() == [1, 1] and len(lab.relay.holds.calls) == 1 and lab.answers() == [ASKED, NOT_HELD]


def test_a_second_hold_before_the_answer_asks_once_and_keeps_the_deadline():
    """Holding again while the relay still feeds the goal neither asks again nor pushes the deadline back."""
    lab = Lab().moving()
    lab.relay.hold_answer = None
    lab.robot.hold()
    lab.tick(HOLD_ANSWER_DEADLINE - 0.05)
    assert lab.robot.hold() == {"left_ur_arm": True, "right_ur_arm": True} and len(lab.relay.holds.calls) == 1
    assert lab.holds_sent() == [0, 0]
    lab.tick(0.05)
    assert lab.holds_sent() == [1, 1] and lab.answers() == [ASKED, NOT_HELD]


def test_a_second_hold_once_the_feedback_stopped_does_not_wait_for_the_deadline():
    """The relay went silent after it was asked: the next hold sends each arm's own at once, and the wait is over."""
    lab = Lab().moving()
    lab.relay.hold_answer, lab.relay.feeds = None, False
    lab.robot.hold()
    lab.tick(0.1)
    lab.t += FEEDBACK_FRESH
    assert lab.robot.hold() == {"left_ur_arm": True, "right_ur_arm": True}
    assert lab.holds_sent() == [1, 1] and not lab.robot.hold_pending and lab.answers() == [ASKED, NOT_HELD]
    lab.tick(HOLD_ANSWER_DEADLINE)
    assert lab.holds_sent() == [1, 1]


def test_a_one_arm_robot_holds_its_arm_itself():
    """No relay on one arm: the arm's own hold, at once."""
    lab = Lab(arms=("ur_arm",))
    assert lab.robot.hold() == {"ur_arm": True} and lab.holds_sent() == [1]


def test_without_the_hold_service_each_arm_holds_itself():
    """A relay whose hold service is gone while its goal runs: the arms' own holds, at once."""
    lab = Lab().moving()
    lab.relay.holds.ready = False
    assert lab.robot.hold() == {"left_ur_arm": True, "right_ur_arm": True}
    assert not lab.relay.holds.calls and lab.holds_sent() == [1, 1]


def test_a_request_that_raises_still_holds_each_arm():
    """The hold never raises: a client that fails leaves each arm its own hold, and the log says what raised."""
    lab = Lab().moving()
    lab.relay.holds.call_async = lambda _request: 1 / 0
    assert lab.robot.hold() == {"left_ur_arm": True, "right_ur_arm": True}
    assert lab.holds_sent() == [1, 1] and f"the hold through {RELAY} raised ZeroDivisionError" in lab.lines("error")


def test_an_arm_whose_own_hold_could_not_go_out_is_not_called_held():
    """Stale joints here: the relay is still asked (its joint states may be fresh), but that arm's entry is False.

    When the relay then refuses, the arm with fresh joints gets its own hold and the other says HOLD NOT SENT.
    """
    lab = Lab().moving()
    lab.relay.hold_answer = False
    lab.stale.add("left_ur_arm")
    lab.robot.arms["left_ur_arm"].state.last_update_time -= 1.0
    assert lab.robot.hold() == {"left_ur_arm": False, "right_ur_arm": True}
    assert len(lab.relay.holds.calls) == 1
    lab.tick(0.05)
    assert lab.holds_sent() == [0, 1] and "HOLD NOT SENT on left_ur_arm" in lab.lines("error")


def test_joints_gone_stale_by_the_deadline_are_said_loudly_for_the_robot():
    """Fresh when the relay was asked, so the map said True; silent relay, stale joints at the deadline: not held."""
    lab = Lab().moving()
    lab.relay.hold_answer = None
    assert lab.robot.hold() == {"left_ur_arm": True, "right_ur_arm": True}
    lab.stale.add("left_ur_arm")
    lab.robot.arms["left_ur_arm"].state.last_update_time -= 1.0
    lab.tick(HOLD_ANSWER_DEADLINE)
    assert lab.holds_sent() == [0, 1]
    assert "robot a200-0806: HOLD NOT SENT on left_ur_arm" in lab.lines("error")
    assert "teach pendant or the e-stop" in lab.lines("error")


def test_a_pending_hold_is_settled_with_each_arms_own_and_a_settled_one_is_left():
    """`settle_hold` (a reconnect, the monitor shutting down): each arm's own hold now, once; nothing without one."""
    lab = Lab().moving()
    lab.robot.settle_hold("the monitor shuts down")
    assert lab.holds_sent() == [0, 0]
    lab.relay.hold_answer = None
    lab.robot.hold()
    lab.robot.settle_hold("the monitor shuts down")
    assert lab.holds_sent() == [1, 1] and not lab.robot.hold_pending and not lab.relay.timer.running
    assert f"the monitor shuts down before {RELAY} answered the hold" in lab.lines("error")
    assert lab.answers() == [ASKED, NOT_HELD]
    lab.robot.settle_hold("the monitor shuts down")
    assert lab.holds_sent() == [1, 1]


def test_the_hold_deadline_is_a_timer_on_the_steady_clock():
    """A step of the ROS clock must not put the fallback off: the robot asks for a steady timer, and gets one."""
    lab, made, asked = Lab(), [], []
    node = SimpleNamespace(create_timer=lambda period, callback, clock=None: made.append((period, clock)))
    RosConnections(node).timer(HOLD_ANSWER_DEADLINE, print, steady=True)
    RosConnections(node).timer(1.0, print)
    (period, steady), (_period, plain) = made
    assert period == HOLD_ANSWER_DEADLINE and steady.clock_type == ClockType.STEADY_TIME and plain is None

    def entity(*_args, **_options):
        return SimpleNamespace(cancel=lambda: None)

    lab.robot.config.ros_namespace, lab.robot.simulated = "a200_0806", SimpleNamespace(heard=None)
    lab.robot._ros = SimpleNamespace(subscription=entity, client=entity, publisher=entity, action_client=entity,
                                     timer=lambda period, callback, **options: asked.append((period, options))
                                     or entity())
    lab.robot._connect()
    assert asked == [(HOLD_ANSWER_DEADLINE, {"steady": True})]


# --- --- --- --- --- THE FAKE RELAY, AS THE REAL ONE --- --- --- --- ---

def test_the_fake_relay_is_busy_while_it_brakes_and_a_goal_sent_meanwhile_moves_nothing():
    """After a hold the relay ends a new goal INVALID for its brake time, nothing sent to the arms; then it runs one."""
    lab = Lab().moving()
    lab.robot.hold()
    lab.tick()
    sent = [len(arm._trajectory.messages) for arm in lab.robot.arms.values()]
    lab.send()
    lab.tick()
    busy = lab.robot.multi_arm_goal
    assert busy.status == Result.INVALID and busy.refused and not busy.started
    assert sent == [len(arm._trajectory.messages) for arm in lab.robot.arms.values()]
    lab.tick(RelayDriver.BRAKE)
    lab.send()
    lab.tick()
    assert lab.robot.multi_arm_goal.started and lab.robot.multi_arm_goal.status is None
