"""The executor on the purged process with fake robots that follow what they are sent.

Refusals, the lease, prompts, cancels, records, the transfer workaround's parts, the dry run, and the compliant parts:
the insert, the retreat with its ungrasp, the Robotiq handoff.
"""

from __future__ import annotations

import asyncio
import json
from contextlib import contextmanager
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from sensor_msgs.msg import JointState
import pytest
from planning_fixtures import purged_process, step
from plugin_fakes import FakeContext, from_outside
from robot_lab import LEFT, FakeRun, RobotLab, ShowsCurrent

from husky_assembly_teleop.config import short_serial
from husky_assembly_teleop.monitor import HuskyMonitor
from husky_assembly_teleop.plugin_api.context import PluginContext
from husky_assembly_teleop.plugins.movement_exec import plugin as exec_module
from husky_assembly_teleop.plugins.movement_exec import sequences as sequences_module
from husky_assembly_teleop.plugins.movement_exec.servo_measure import GIVE_UP, TOOL0_SERVO
from husky_assembly_teleop.plugins.movement_exec.plugin import MovementExecPlugin
from husky_assembly_teleop.plugins.movement_exec.sequences import PartOperator
from husky_assembly_teleop.robot_interface.base import BaseState, FollowerState
from husky_assembly_teleop.robot_interface.end_effectors import ScaffoldingV3
from husky_assembly_teleop.robot_interface.robot_lease import NotLeased
from husky_assembly_teleop.robot_interface.soft_stop import STOP_ALL_REASON
from husky_assembly_teleop.shared.execution.basis import basis_of
from husky_assembly_teleop.shared.runs.finished import ZERO_EVENT
from husky_assembly_teleop.shared.runs.runs import record_event
from husky_assembly_teleop.shared.execution.retreat import TAIL_STEP
from husky_assembly_teleop.shared.execution.stream import arm_base_in_world
from husky_assembly_teleop.shared.execution.tools import ROBOTIQ_CLOSE, ROBOTIQ_OPEN
from husky_assembly_teleop.shared.movement_exec_contract import (CANCELLED, DEFAULT_TRAJ_TIME, DONE, DRY_RUN, FAILED,
                                                                 HANDOFF_PART, HOLD_NOT_SENT, INSERT_PART, LATER,
                                                                 REFUSED, REFUSED_PART, RETREAT_PART, SERVO_INDEX,
                                                                 SERVO_PART,
                                                                 WITH_MOTION_PART, Carried, ExecRequest, ExecResult,
                                                                 PartPlan, part_plan, step_parts)
from husky_assembly_teleop.shared.assembly_planning.joints import arm_joint_names
from husky_assembly_teleop.shared.assembly_planning.movement import Routine
from husky_assembly_teleop.shared.assembly_planning.step_plan import with_timing
from husky_assembly_teleop.shared.assembly_planning.route_result import RouteResult
from husky_assembly_teleop.shared.assembly_planning.servo_route import ServoStep
from husky_assembly_teleop.shared.assembly_planning.steps import operator_steps
from husky_assembly_teleop.shared.runs.runs import RunSettings
from husky_assembly_teleop.ui.css import group_buttons
from husky_assembly_teleop.ui.second_press import DOUBLE_CLICK_SECONDS, SECOND_PRESS_SECONDS
from husky_assembly_teleop.world.tcp import tool0_in_base_link
from scaffolding_assembly_core.geometry import Pose, compose
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.process.solutions import MovementResult, Trajectory
from scaffolding_assembly_core.urdf import UR_JOINT_NAMES


#: Cindy, the assembly robot the requests run on.
CINDY = "a200-0806"
#: Wall-clock seconds a scenario may take: a guard missing makes a test wait forever, this makes it fail instead.
WALL_LIMIT = 30.0


def run_guarded(scenario):
    """Run a scenario in a new event loop, failing (not hanging) after WALL_LIMIT seconds of wall clock."""
    return asyncio.run(asyncio.wait_for(scenario, WALL_LIMIT))


def nothing_left(request) -> asyncio.Future:
    """A servo pass answered at once with nothing left to plan: a step's servo part is done without a move."""
    future = asyncio.get_running_loop().create_future()
    future.set_result(ServoStep(RouteResult(MovementResult("not_planned", "nothing left to plan"), None,
                                            planner="stub"), {}, True))
    return future


class Lab(RobotLab):
    """The three robots live and following commands, the run at `current`, movement_exec set up on them."""

    def __init__(self, current=("B20_R", 2), **driver):
        """Build everything; `driver` options go to every arm's driver."""
        super().__init__(**driver)
        self.loaded = purged_process()
        self.run = FakeRun(self.loaded, current)
        self.ctx.plugins = {"assembly_run": self.run, "process": ShowsCurrent(self.run),
                            "motion_planner": SimpleNamespace(request_servo_step=nothing_left)}
        self.plugin = MovementExecPlugin()
        self.plugin.setup(self.ctx)

    def free(self) -> bool:
        """Whether every robot is given back: none leased."""
        return all(robot.lease_slot.lease is None for robot in self.ctx.world.robots.values())

    def request(self, movement: str = "B20_R_home", serial: str = "a200-0806", delta: float = 0.2,
                route_movement: int | None = None, **changes) -> ExecRequest:
        """A request for the step holding `movement`, its plan moving each arm's first joint by `delta`."""
        at = step(self.loaded, movement)
        action = at.action.id
        steps = operator_steps(self.loaded.process, at.action, True)
        operator = next(each for each in steps if at.movement_index in (each.primary, *each.after_motion))
        robot = self.robots[serial]
        arms = list(robot.arms)
        names = [name for arm in arms for name in arm_joint_names(arm)]
        start = np.concatenate([robot.arms[arm].joint_vector() for arm in arms])
        goal = start.copy()
        goal[::6] += delta
        rows = np.array([start, (start + goal) / 2, goal])
        acting = at.action.robot
        route = RouteResult(MovementResult("solved", trajectory=Trajectory(acting, tuple(names),
                                                                           tuple(map(tuple, rows.tolist())))),
                            Routine.FREE_HOME, planner="fake")
        primary = next(each for each in self.loaded.steps if each.action.id == action
                       and each.movement_index == operator.primary)
        basis = basis_of(self.ctx.scene.snapshot, self.loaded, primary, serial, tuple(names),
                         dict(zip(names, start.tolist())), True, self.run.view.statuses, False,
                         self.ctx.t)
        request = ExecRequest(self.loaded, action, operator,
                              step_parts(self.loaded, action, operator, self.configs, True), serial,
                              self.loaded.process.robots[acting].name, route,
                              operator.primary if route_movement is None else route_movement, basis, 2.0,
                              primary.movement.id)
        return replace(request, **changes)


async def answer(lab: Lab, ok: bool = True, count: int = 1) -> None:
    """Answer the next `count` prompts, each a little over 0.5 s after it opened; stop early once nothing runs."""
    for _ in range(count):
        while lab.plugin.prompt is None:
            if not lab.plugin.active:
                return
            await asyncio.sleep(0)
        prompt = lab.plugin.prompt
        while lab.ctx.t - prompt.opened_at < 0.6:
            await asyncio.sleep(0)
        lab.plugin.request_confirm() if ok else lab.plugin.request_cancel()
        while lab.plugin.prompt is prompt:
            await asyncio.sleep(0)


async def settle(lab: Lab, seconds: float = 2.5) -> None:
    """Let ROS time pass, the arms still."""
    until = lab.ctx.t + seconds
    while lab.ctx.t < until:
        await lab.ctx.next_tick()


def said(lab: Lab) -> list[str]:
    """Every line a motion logged in place of a prompt: "<robot> (<serial>): <movement> — <what it does>"."""
    return [line for _level, line in lab.ctx.logs if " — " in line and line.split(": ", 1)[0].endswith(")")]


def execute(lab: Lab, request: ExecRequest, *answers: bool, during=None):
    """Run a request to its end, answering its prompts in order; `during(lab)` runs once the answers are given.

    A motion asks nothing: give it no answer, or `during` waits for the request to end first.
    """
    async def scenario():
        future = lab.plugin.request_execute(request)
        held = lab.robot_lease = lab.cindy.lease_slot.lease
        for ok in answers:
            await answer(lab, ok)
        if during is not None:
            await during(lab)
        result = await future
        await asyncio.sleep(0)
        return result, held
    return run_guarded(scenario())


@pytest.mark.safety
def test_a_motion_is_sent_on_exec_arrives_and_is_recorded():
    """B20_R_home: no prompt, its line logged, one multi-arm message, arrived; done, every robot leased, given back."""
    lab = Lab()
    result, held = execute(lab, lab.request())
    assert result.status == DONE and result.done == (2,), result.reason
    assert held is not None and set(held.serials) == set(lab.ctx.world.robots) and lab.free()
    assert lab.robot_lease.holder == "movement_exec: exec B20_R_home" and not lab.robot_lease.active
    assert len(lab.cindy._multi_arm.messages) == 1
    events = [event for event, _fields in lab.run.records]
    assert events == ["exec"] and lab.plugin.prompt is None
    line, = said(lab)
    assert line.startswith("cindy (0806): B20_R_home — move left_ur_arm, right_ur_arm along the planned path, "
                           "2 s, largest joint travel 11°")
    assert ("info", line) in lab.ctx.logs
    record, = lab.run.files()
    assert json.loads(json.dumps(record))["outcome"]["status"] == "ARRIVED"
    assert record["basis"]["serial"] == "a200-0806" and record["plan"]["planner"] == "fake"
    assert np.allclose(result.end["left_ur_arm_shoulder_pan_joint"], LEFT[0] + 0.2, atol=1e-3)
    # * Where the robot stood and when, at the part's start and end.
    assert record["exec"]["ros_time_start"] < record["exec"]["ros_time_end"]
    assert len(record["exec"]["base_at_start"]) == 7 and len(record["exec"]["base_at_end"]) == 7


def test_a_plan_timed_where_it_was_made_is_sent_stretched_and_not_timed_again(monkeypatch):
    """A route with its timing (`with_timing`): Exec sends its samples at the motion time and times nothing itself."""
    lab = Lab()
    request = lab.request()
    request = replace(request, route=with_timing(request.route), traj_time=4.0)

    def timed_again(*_args, **_kwargs):
        raise AssertionError("the plan was timed again at Exec")
    monkeypatch.setattr(sequences_module, "motion_command", timed_again)
    monkeypatch.setattr(exec_module, "motion_command", timed_again)
    result, _held = execute(lab, request)
    assert result.status == DONE, result.reason
    message, = lab.cindy._multi_arm.messages
    left = message.trajectory1.points
    assert np.allclose([point.positions for point in left], request.route.timing.positions[:, :6], atol=1e-12)
    assert left[-1].time_from_start.sec + left[-1].time_from_start.nanosec * 1e-9 == pytest.approx(4.0)


def test_arms_half_a_degree_off_a_timed_plans_start_move_there_first_then_run_it():
    """The plan starts 0.5° from the arms: the first sample is the arms now, then the plan's own samples."""
    lab = Lab()
    request = lab.request()
    trajectory = request.route.result.trajectory
    rows = np.array(trajectory.positions)
    rows[0, 1] += np.radians(0.5)
    route = with_timing(replace(request.route, result=replace(request.route.result, trajectory=replace(
        trajectory, positions=tuple(map(tuple, rows.tolist()))))))
    here = np.array(trajectory.positions[0])
    result, _held = execute(lab, replace(request, route=route))
    assert result.status == DONE, result.reason
    message, = lab.cindy._multi_arm.messages
    left = np.array([point.positions for point in message.trajectory1.points])
    lead = len(left) - len(route.timing.positions)
    assert lead > 0 and np.allclose(left[0], here[:6], atol=1e-12)
    assert np.allclose(left[lead:], route.timing.positions[:, :6], atol=1e-12)


def test_a_restart_reads_the_finished_movements_back_from_the_run(tmp_path):
    """The exec event carries its keys; a new executor on the same run folder finds them finished, once read back."""
    lab = Lab()
    result, _held = execute(lab, lab.request())
    assert result.status == DONE
    (_event, fields), = [record for record in lab.run.records if record[0] == "exec"]
    assert fields["data"]["keys"] == [[2, 2]]
    record_event(tmp_path, "exec", 1.0, action=fields["action"], movement=fields["movement"], data=fields["data"])

    again = Lab()
    again.run.view.folder = tmp_path
    loaded = again.run.view.process
    assert again.plugin.finished(loaded, "B20_R") == frozenset(), "nothing before the log is read"

    async def read_back():
        again.plugin.update(again.ctx)
        for _ in range(50):
            await again.ctx.next_tick()
            await asyncio.sleep(0.01)
            if again.plugin.finished(loaded, "B20_R"):
                return

    run_guarded(read_back())
    assert again.plugin.finished(loaded, "B20_R") == {(2, 2)}
    assert any("read back from the run's log" in line for _level, line in again.ctx.logs)


def test_a_forget_is_written_into_the_run_only_once_it_exists(tmp_path):
    """Before the run's first record nothing is written (it would start a run); then each forget, exactly."""
    lab = Lab()
    lab.plugin.request_forget("B20_R", {(2, 2)})
    assert lab.run.records == []
    lab.run.view.folder = tmp_path
    lab.plugin.request_forget("B20_R", {(2, 2), (1, 0)})
    lab.plugin.request_forget("B20_J")
    assert [(event, fields["action"], fields["data"]) for event, fields in lab.run.records] == [
        ("forget", "B20_R", {"done": [[1, 0], [2, 2]]}), ("forget", "B20_J", {"done": None})]


@pytest.mark.safety
def test_every_robot_is_back_when_the_result_arrives():
    """The result resolves with every robot given back already, so its caller may start the next step at once."""
    lab = Lab()

    async def scenario():
        future = lab.plugin.request_execute(lab.request())
        result = await future
        return result, lab.free()

    result, free = run_guarded(scenario())
    assert result.status == DONE and free


@pytest.mark.safety
def test_a_request_whose_task_cannot_start_gives_every_robot_back(monkeypatch):
    """Spawning the step's task raises, as a closing plugin's context does: every robot is given back, then raised.

    Else every other plugin would be refused every lease until a restart.
    """
    lab = Lab()

    def closed(_label, work, survives_soft_stop=False):
        work.close()
        raise RuntimeError("plugin 'movement_exec' is stopped; no new tasks")

    monkeypatch.setattr(lab.ctx, "spawn", closed)

    async def scenario():
        with pytest.raises(RuntimeError, match="no new tasks"):
            lab.plugin.request_execute(lab.request())

    run_guarded(scenario())
    assert lab.free() and lab.plugin.active == "" and lab.published() == 0
    other = FakeContext(name="robot_control")
    other.world = lab.ctx.world
    assert other.take_lease(["a200-0805"], "teleop").holder == "robot_control: teleop"


@pytest.mark.safety
def test_a_refused_lease_is_busy_and_leases_nothing(monkeypatch):
    """The robots' lease refused: busy, naming the lease, nothing leased or sent."""
    lab = Lab()

    def refused(_serials, _label, moves=None):
        raise NotLeased("robot 0806 is leased by a plugin: teleop")

    monkeypatch.setattr(lab.ctx, "take_lease", refused)
    result, held = execute(lab, lab.request())
    assert result.status == REFUSED and result.reason == "busy: robot 0806 is leased by a plugin: teleop"
    assert held is None and lab.free() and lab.published() == 0


@pytest.mark.safety
def test_a_second_request_is_busy():
    """While one request runs, another is refused at once."""
    lab = Lab()

    async def scenario():
        first = lab.plugin.request_execute(lab.request())
        second = await lab.plugin.request_execute(lab.request())
        lab.plugin.request_cancel()
        return second, await first

    second, first = run_guarded(scenario())
    assert second.status == REFUSED and "busy" in second.reason and first.status == CANCELLED
    assert lab.published() == 0 and lab.free()


@pytest.mark.parametrize("changes, words", [
    (dict(serial="a200-0804"), "B20_R is for 0806, not 0804"),
    (dict(route_movement=1), "the plan is for movement 1"),
    (dict(route=None), "no plan"),
])
@pytest.mark.safety
def test_a_request_for_another_robot_or_movement_is_refused(changes, words):
    """The wrong robot, a plan for another movement, or no plan: refused, nothing sent, no lease."""
    lab = Lab()
    result, held = execute(lab, lab.request(**changes))
    assert result.status == REFUSED and words in result.reason
    assert held is None and lab.published() == 0 and lab.run.records == []


def test_a_failure_stays_on_its_step_until_the_next_request_starts():
    """A refusal stays while the step does; the next Exec takes it away as it starts, and its own end is said."""
    lab = Lab()
    lab.plugin.update(lab.ctx)
    result, _held = execute(lab, lab.request(route=None))
    assert result.status == REFUSED and lab.plugin._last_failed and "no plan for the motion" in lab.plugin._last
    lab.plugin.update(lab.ctx)
    assert lab.plugin._last_failed and "no plan for the motion" in lab.plugin._last
    seen = []

    async def look(lab):
        seen.append((lab.plugin._last, lab.plugin._last_failed))

    result, _held = execute(lab, lab.request(), during=look)
    assert result.status == DONE and seen == [("", False)]
    assert "every part done" in lab.plugin._last and not lab.plugin._last_failed


def test_a_failure_goes_with_its_step_and_a_hold_not_sent_does_not():
    """Moving on drops a failure but keeps a result that did not fail; a hold not sent stays: the arm may still move."""
    lab = Lab()
    lab.plugin.update(lab.ctx)
    lab.plugin._finished(lab.ctx, None, ExecResult(REFUSED, "the arm is not operational"))
    lab.run.request_set_current("B20_R", 0)
    lab.plugin.update(lab.ctx)
    assert lab.plugin._last == "" and not lab.plugin._last_failed
    lab.plugin._finished(lab.ctx, None, ExecResult(DONE, "every part done"))
    lab.run.request_set_current("B20_R", 2)
    lab.plugin.update(lab.ctx)
    assert "every part done" in lab.plugin._last
    lab.plugin._finished(lab.ctx, None, ExecResult(HOLD_NOT_SENT, "HOLD NOT SENT on left_ur_arm"))
    lab.run.request_set_current("B20_R", 0)
    lab.plugin.update(lab.ctx)
    assert "HOLD NOT SENT" in lab.plugin._last and lab.plugin._last_failed


@pytest.mark.safety
def test_a_base_moved_3_mm_since_planning_is_refused_at_the_request():
    """The base 3 mm from where the plan was made: refused by the request's own check, before any prompt."""
    lab = Lab()
    request = lab.request()
    lab.bases["a200-0806"] = Pose((3.003, 1.0, 0.0))
    lab.tick(lab.ctx.t)
    result, held = execute(lab, request)
    assert result.status == REFUSED and held is None and lab.published() == 0
    assert "0806's base is 3.0 mm" in result.reason and "from where the plan was made" in result.reason


@pytest.mark.safety
def test_a_base_moved_3_mm_as_exec_runs_is_refused_before_the_send():
    """The base is 3 mm off in the tick of Exec, after the request's check: refused by the check before the send."""
    lab = Lab()

    async def scenario():
        future = lab.plugin.request_execute(lab.request())
        lab.bases["a200-0806"] = Pose((3.003, 1.0, 0.0))
        lab.tick(lab.ctx.t)
        return await future

    result = run_guarded(scenario())
    assert result.status == REFUSED and "0806's base moved 3.0 mm" in result.reason
    assert "since planning" in result.reason and lab.published() == 0


@pytest.mark.safety
def test_a_plan_gone_stale_as_exec_runs_is_refused_before_the_send():
    """Belle is 1.1 cm off in the tick of Exec, after the request's check: refused before the send, nothing sent."""
    lab = Lab()

    async def scenario():
        future = lab.plugin.request_execute(lab.request())
        lab.bases["a200-0805"] = Pose((1.011, 0.0, 0.0))
        lab.tick(lab.ctx.t)
        return await future

    result = run_guarded(scenario())
    assert result.status == REFUSED and "a200-0805 moved since planning" in result.reason and lab.published() == 0


@pytest.mark.safety
def test_a_cancel_at_the_prompt_sends_nothing():
    """Cancel at a prompt (Belle's Robotiq open): cancelled, nothing sent, a cancel event and the part's record."""
    lab = Lab(current=("B35_H", 1))
    result, _held = execute(lab, lab.request("B35_H_open", serial="a200-0805", route=None), False)
    assert result.status == CANCELLED and result.done == () and lab.published() == 0
    assert lab.belle.arms["ur_arm"].end_effector._action.goals == []
    assert [event for event, _fields in lab.run.records] == ["prompt", "cancel", "exec"]
    assert lab.free()


@pytest.mark.safety
def test_a_cancel_during_the_motion_holds_every_arm():
    """Cancel while the arms move: every arm held, cancelled by the operator, the lease given back."""
    lab = Lab()

    async def cancel_soon(lab):
        while not lab.cindy._multi_arm.messages:
            await asyncio.sleep(0)
        lab.plugin.request_cancel()

    result, _held = execute(lab, lab.request(), during=cancel_soon)
    assert result.status == CANCELLED and "operator" in result.reason
    holds = [sum(len(message.points) == 1 for message in arm._trajectory.messages) for arm in lab.cindy.arms.values()]
    assert holds == [1, 1] and lab.free()
    (event, fields), (last, _fields) = lab.run.records[-2:]
    assert (event, last, fields["data"]["reason"]) == ("cancel", "exec", "operator")


@pytest.mark.safety
@pytest.mark.parametrize("ticked", [True, False])
def test_a_motion_keeps_a_contact_clearance_only_while_execs_clearance_is_ticked(ticked):
    """Ticked, the motion runs under an arm clearance at the assembly planner's margin, contact only; else none."""
    lab = Lab()
    result, _held = execute(lab, lab.request(clearance=ticked))
    assert result.status == DONE, result.reason
    assert [(clearance.serials, clearance.margin, clearance.refuse_first) for clearance in lab.ctx.clearances] == \
        ([(("a200-0806",), 0.0, True)] if ticked else [])


@pytest.mark.safety
def test_a_motion_starting_in_contact_is_refused_and_one_that_trips_fails():
    """A clearance that refuses the start sends nothing (REFUSED); one tripping mid-motion holds every arm (FAILED)."""
    for refuse in (True, False):
        lab = Lab()
        problem = "robot 0806 came within 0 cm of wall"
        if refuse:
            asked = lab.ctx.clearance

            @contextmanager
            def unchecked(*args, **kwargs):
                """The clearance asked for, not checked yet: the part waits for its first check."""
                with asked(*args, **kwargs) as clearance:
                    clearance.checked = False
                    yield clearance
            lab.ctx.clearance = unchecked

        async def trip(lab):
            while not (lab.ctx.clearances if refuse else lab.cindy._multi_arm.messages):
                await asyncio.sleep(0)
            lab.ctx.clearances[-1].problem, lab.ctx.clearances[-1].refused = problem, refuse
            lab.plugin._task.cancel()

        result, _held = execute(lab, lab.request(), during=trip)
        if refuse:
            assert result.status == REFUSED and problem in result.reason and "nothing sent" not in result.reason
            assert not lab.cindy._multi_arm.messages
        else:
            assert result.status == FAILED and f"soft stopped: {problem}" in result.reason
        assert lab.free()


@pytest.mark.safety
def test_a_request_cancelled_before_it_starts_gives_the_robot_back():
    """A task cancelled before its first step (a soft stop in the same tick): cancelled, the lease given back."""
    lab = Lab()

    async def scenario():
        future = lab.plugin.request_execute(lab.request())
        lab.plugin._task.cancel()
        return await future

    result = run_guarded(scenario())
    assert result.status == CANCELLED and lab.free() and lab.plugin.prompt is None


@pytest.mark.safety
def test_an_error_inside_holds_and_gives_the_robot_back(monkeypatch):
    """A part that raises: failed, every arm held, the lease given back; the part recorded with the error."""
    lab = Lab()

    async def broken(job, run):
        raise RuntimeError("a bug")

    monkeypatch.setattr(exec_module, "run_part", broken)

    async def scenario():
        future = lab.plugin.request_execute(lab.request())
        result = await future
        await asyncio.sleep(0)
        return result

    result = run_guarded(scenario())
    assert result.status == FAILED and "a bug" in result.reason and lab.free()
    assert all(len(arm._trajectory.messages) == 1 for arm in lab.cindy.arms.values())
    record, = lab.run.files()
    assert record["outcome"]["result"] == "failed" and "RuntimeError('a bug')" in record["outcome"]["reason"]
    assert [event for event, _fields in lab.run.records] == ["exec", "error"]


def test_the_transfer_with_the_workaround_runs_motion_then_the_bar_placed_and_grasped_by_hand():
    """B20_J's transfer step: the motion, the bar placed and clamped as one part (also 2), the servo.

    Cancel at the bar's prompt leaves done = (3,), the force sensors not zeroed (only Zero force zeroes them); the
    part's record is named after its first movement.
    """
    lab = Lab(current=("B20_J", 3))
    request = lab.request("B20_J_transfer")
    assert [(part.index, part.kind, part.also) for part in request.parts] == [
        (3, "motion", ()), (1, "operator", (2,)), (SERVO_INDEX, "servo", ())]
    result, _held = execute(lab, request, False)
    assert result.status == CANCELLED and result.done == (3,)
    assert all(not arm._zero_ft.calls for arm in lab.cindy.arms.values()) and not lab.plugin._ft_zero
    assert [file["movement"] for file in lab.run.files()] == ["B20_J_transfer", "B20_J_place_bar"]


def test_zero_force_with_no_request_zeroes_every_arm_under_its_own_lease_and_records_it():
    """Each arm zeroed once, the lease given back, the run's event with what each arm's reading was."""
    lab = Lab(current=("B20_J", 1))

    async def scenario():
        return await lab.plugin.request_zero_force(CINDY, "assembly tab", "B20_J", "B20_J_place_bar")

    assert run_guarded(scenario()) == ""
    assert all(len(arm._zero_ft.calls) == 1 for arm in lab.cindy.arms.values()) and lab.free()
    (_event, fields), = [record for record in lab.run.records if record[0] == ZERO_EVENT]
    assert (fields["action"], fields["movement"]) == ("B20_J", "B20_J_place_bar")
    data = fields["data"]
    assert (data["robot"], data["by"], data["during"]) == (CINDY, "assembly tab", None)
    assert set(data["arms"]) == set(lab.cindy.arms) and all("wrench_before" in arm for arm in data["arms"].values())
    assert lab.plugin._ft_zero[CINDY]["reason"] == "Zero force (assembly tab)"


def test_zero_force_is_refused_while_a_part_runs_and_zeroes_at_the_prompt_under_the_requests_lease():
    """The transfer's motion runs: refused, nothing zeroed. At the bar's prompt: zeroed, and the event says during."""
    lab = Lab(current=("B20_J", 3))
    request = lab.request("B20_J_transfer")

    async def scenario():
        future = lab.plugin.request_execute(request)
        refused = await lab.plugin.request_zero_force(CINDY, "assembly tab")
        zeroed_early = sum(len(arm._zero_ft.calls) for arm in lab.cindy.arms.values())
        while lab.plugin.prompt is None:
            await asyncio.sleep(0)
        await settle(lab)
        why = await lab.plugin.request_zero_force(CINDY, "assembly tab", "B20_J", "B20_J_place_bar")
        await answer(lab, False)
        return refused, zeroed_early, why, await future

    refused, zeroed_early, why, result = run_guarded(scenario())
    assert "runs a part" in refused and zeroed_early == 0
    assert why == "" and all(len(arm._zero_ft.calls) == 1 for arm in lab.cindy.arms.values())
    (_event, fields), = [record for record in lab.run.records if record[0] == ZERO_EVENT]
    assert "B20_J" in fields["data"]["during"] and result.status == CANCELLED and lab.free()


def test_the_whole_transfer_step_ends_with_the_grasp_and_its_servo():
    """The motion runs on Exec; Confirm the bar placed and clamped; the servo has nothing left: done + SERVO_INDEX.

    This lab's planner answers every servo pass with nothing left to plan, so the servo part is done without a move,
    still recorded, and its line stays on the panel.
    """
    lab = Lab(current=("B20_J", 3))
    # * Two Confirms: the bar placed and clamped, then the servo's "no usable mocap fit of B20" (no fake Motive).
    result, _held = execute(lab, lab.request("B20_J_transfer"), True, True)
    assert result.status == DONE and result.done == (3, 1, 2, SERVO_INDEX), result.reason
    prompts = [fields["data"]["text"] for event, fields in lab.run.records if event == "prompt"]
    assert any("SERVO by bar: no usable mocap fit of B20: " in text for text in prompts), prompts
    files = lab.run.files()
    assert files[1]["outcome"]["status"] == "confirmed"
    assert files[-2]["kind"] == "transfer" and files[-2]["outcome"]["status"] == DONE
    assert files[-1]["part"]["kind"] == "servo" and files[-1]["outcome"]["status"] == "nothing left"
    assert lab.plugin._servo_line.startswith("servo done: nothing left to plan"), lab.plugin._servo_line


@pytest.mark.safety
def test_a_dry_run_never_gives_done_and_sends_nothing():
    """Dry run of B20_J's transfer step: every check, the motion built, nothing sent, the bar's prompt says DRY RUN.

    No part is done, and turning the dry run off while the step runs is refused.
    """
    lab = Lab(current=("B20_J", 3))
    lab.plugin.request_dry_run(True)

    async def scenario():
        future = lab.plugin.request_execute(lab.request("B20_J_transfer"))
        while lab.plugin.prompt is None:
            await asyncio.sleep(0)
        lab.plugin.request_dry_run(False)
        assert lab.plugin.prompt.text.startswith("DRY RUN — B20_J_place_bar + B20_J_grasp — ")
        await answer(lab, True)
        await answer(lab, True)  # the servo's bar prompt: no usable mocap fit of B20 (no fake Motive)
        return await future

    result = run_guarded(scenario())
    assert result.status == DRY_RUN and result.done == () and lab.published() == 0
    assert lab.plugin.dry_run and any("Dry run not changed" in line for line in lab.ctx.lines("warn"))
    assert any("DRY RUN a200-0806 left_ur_arm" in line for line in lab.ctx.lines("warn"))
    assert said(lab)[0].startswith("cindy (0806): DRY RUN — B20_J_transfer — move left_ur_arm, right_ur_arm")
    assert lab.run.files()[0]["outcome"]["dry_run"] is True


@pytest.mark.safety
def test_a_requests_own_dry_run_sends_nothing_with_the_dry_run_box_off():
    """A request's own dry run (a rehearsal) of B20_J's transfer step: every check, nothing sent, nothing finished.

    The executor's Dry run box stays off and the requester's preview is never asked to show the motion.
    """
    lab = Lab(current=("B20_J", 3))
    shown = []

    async def scenario():
        request = lab.request("B20_J_transfer", dry_run=True, preview=lambda *args: shown.append(args))
        future = lab.plugin.request_execute(request)
        while lab.plugin.prompt is None:
            await asyncio.sleep(0)
        assert lab.plugin.prompt.text.startswith("DRY RUN — ")
        await answer(lab, True)
        await answer(lab, True)  # the servo's bar prompt: no usable mocap fit of B20 (no fake Motive)
        return await future

    result = run_guarded(scenario())
    assert result.status == DRY_RUN and result.done == () and lab.published() == 0
    assert not lab.plugin.dry_run
    assert lab.plugin.finished(lab.loaded, "B20_J") == frozenset()
    assert all(route is None for route, _basis, _seconds in shown), "no motion previewed"


@pytest.mark.safety
def test_robotiq_and_refused_parts():
    """Belle's open is a Robotiq part that reaches 0.426; B20_J's transfer with the bar held is a motion (M7)."""
    lab = Lab(current=("B35_H", 1))
    request = lab.request("B35_H_open", serial="a200-0805", route=None)
    assert [part.kind for part in request.parts] == ["robotiq_open"]
    result, _held = execute(lab, request, True)
    assert result.status == DONE and result.done == (1,) and lab.published() == 0
    assert lab.run.files()[0]["outcome"]["status"] == "reached"
    lab = Lab(current=("B20_J", 3))
    held = step_parts(lab.loaded, "B20_J", operator_steps(lab.loaded.process, lab.loaded.process.actions["B20_J"])[2],
                      lab.configs, False)
    assert (held[0].kind, held[0].routine) == ("motion", Routine.TRANSFER_HELD) and held[-1].kind == "servo"


@pytest.mark.safety
def test_the_first_row_sent_is_where_the_arms_are():
    """Arms 1° off the plan's start: the trajectory starts at the live joints; 3° off: refused, nothing sent."""
    lab = Lab()
    request = lab.request()
    for arm in lab.cindy.arms.values():
        arm.state.joint_positions[f"{arm.config.name}_elbow_joint"] += np.radians(1.0)
    run_guarded(settle(lab, 2.5))  # * a move just seen refuses the lease for 2 s
    result, _held = execute(lab, request)
    assert result.status == DONE
    first = lab.cindy._multi_arm.messages[0].trajectory1.points[0].positions
    assert np.isclose(first[2], LEFT[2] + np.radians(1.0)) and not np.isclose(first[2], LEFT[2])

    lab = Lab()
    request = lab.request()
    lab.cindy.arms["left_ur_arm"].state.joint_positions["left_ur_arm_elbow_joint"] += np.radians(3.0)
    run_guarded(settle(lab))
    result, _held = execute(lab, request)
    assert result.status == REFUSED and "arm moved 3.0°" in result.reason and lab.published() == 0


@pytest.mark.safety
def test_a_plan_for_another_robot_is_refused():
    """A route whose trajectory is Alice's, asked for Cindy's step: refused, nothing sent."""
    lab = Lab()
    request = lab.request()
    trajectory = replace(request.route.result.trajectory, robot="robots/alice")
    route = replace(request.route, result=replace(request.route.result, trajectory=trajectory))
    result, _held = execute(lab, replace(request, route=route))
    assert result.status == REFUSED and "the plan is for robots/alice" in result.reason and lab.published() == 0


@pytest.mark.safety
def test_stop_all_mid_motion_holds_every_arm_and_is_recorded_as_a_soft_stop():
    """Stop all mid-motion: every arm held, recorded where the arms stopped and when, and a soft_stop event.

    Cancelled by a plugin stop or shutdown, the reason says that instead.
    """
    lab = Lab()

    async def stop_all_soon(lab):
        while not lab.cindy._multi_arm.messages:
            await asyncio.sleep(0)
        for _ in range(5):
            await lab.ctx.next_tick()
        lab.plugin._task.cancel()

    result, _held = execute(lab, lab.request(), during=stop_all_soon)
    assert result.status == CANCELLED and "Stop all" in result.reason and lab.free()
    holds = [sum(len(message.points) == 1 for message in arm._trajectory.messages) for arm in lab.cindy.arms.values()]
    assert holds == [1, 1]
    events = [event for event, _fields in lab.run.records]
    assert events[-3:] == ["cancel", "exec", "soft_stop"]
    outcome = lab.run.files()[-1]["outcome"]
    assert outcome["status"] == "cancelled" and outcome["holds"] == {"left_ur_arm": True, "right_ur_arm": True}
    assert outcome["seconds"] > 0.0 and set(outcome["end"]) == {"left_ur_arm", "right_ur_arm"}

    lab = Lab()

    async def plugin_stopped(lab):
        while not lab.cindy._multi_arm.messages:
            await asyncio.sleep(0)
        lab.ctx.closed = True
        lab.plugin._task.cancel()

    result, _held = execute(lab, lab.request(), during=plugin_stopped)
    assert "plugin stop or shutdown" in result.reason and "soft_stop" not in [e for e, _f in lab.run.records]
    assert lab.free()


@pytest.mark.safety
def test_a_confirm_clicked_in_the_tick_of_stop_all_runs_after_it_and_moves_nothing():
    """Confirm (the bar's prompt) and Stop all in one tick: Cindy latched, the step cancelled, then the Confirm runs.

    The Confirm moves nothing. Stop all keeps queued clicks. The step is recorded as cancelled by the soft stop,
    nothing goes out after the transfer's own motion, and every robot is given back.
    """
    lab = Lab(current=("B20_J", 3))
    # * The plugin's intent queue as the monitor keeps it, and the monitor's own soft stop working on it: it latches
    #   every robot (`HuskyRobotInterface.soft_stop`) and cancels the plugin's tasks but its survivors.
    queued = PluginContext("movement_exec", SimpleNamespace(), view=None, scene=None, kinematics=None)
    latch = lab.cindy.soft_stop_latch

    def soft_stop(reason: str = "") -> None:
        """As `HuskyRobotInterface.soft_stop`: latch Cindy, keeping the reason."""
        latch.stopped, latch.reason = True, reason

    cindy = SimpleNamespace(soft_stop=soft_stop)
    monitor = SimpleNamespace(_world=SimpleNamespace(robots={"a200-0806": cindy}), log_warn=lab.ctx.log_warn,
                              log_error=lab.ctx.log_error,
                              _loaded={"movement_exec": SimpleNamespace(name="movement_exec", ctx=queued)})

    async def scenario():
        future = lab.plugin.request_execute(lab.request("B20_J_transfer"))
        while lab.plugin.prompt is None:
            await asyncio.sleep(0)
        prompt = lab.plugin.prompt
        while lab.ctx.t - prompt.opened_at < 0.6:
            await lab.ctx.next_tick()
        queued._tasks.add(lab.plugin._task)  # * the step's task, as the plugin's context keeps it
        queued._survivors |= lab.ctx.survivors
        queued.submit("exec confirm", lab.plugin.request_confirm)  # clicked; it runs at the plugin's next step
        HuskyMonitor._soft_stop(monitor)  # Stop all, first in the same tick
        queued._drain_intents()  # the plugin's step later in the tick: the Confirm runs, after the stop
        return await future

    result = run_guarded(scenario())
    assert queued._intents.empty() and lab.cindy.soft_stopped and latch.reason == STOP_ALL_REASON
    assert result.status == CANCELLED and "Stop all" in result.reason and result.done == (3,) and lab.free()
    events = [event for event, _fields in lab.run.records]
    assert "confirm" not in events and events[-1] == "soft_stop" and len(lab.cindy._multi_arm.messages) == 1
    assert all(len(message.points) == 1 for arm in lab.cindy.arms.values() for message in arm._trajectory.messages)


@pytest.mark.safety
def test_a_soft_stop_latched_as_exec_runs_refuses_the_step_saying_resume():
    """Cindy soft stopped in the tick of Exec, the step not cancelled: refused before the send, saying Resume.

    As after a clearance trip, or for a task that survived the stop. Nothing is sent, every robot is given back.
    """
    lab = Lab()

    async def scenario():
        future = lab.plugin.request_execute(lab.request())
        lab.cindy.soft_stop_latch.stopped = True
        return await future

    result = run_guarded(scenario())
    assert result.status == REFUSED and result.reason == ("B20_R_home: cindy (0806) is soft stopped; press "
                                                          "Resume first")
    assert lab.published() == 0 and lab.free()


@pytest.mark.safety
def test_a_hold_not_sent_on_cancel_is_the_result_record_and_panel_line():
    """Cindy's joint states stop mid-motion, then Cancel: the result, record and panel say HOLD NOT SENT.

    The arms refuse to hold on stale joints, so nothing may say "cancelled, held".
    """
    lab = Lab()

    async def drop_then_cancel(lab):
        while not lab.cindy._multi_arm.messages:
            await asyncio.sleep(0)
        for driver in lab.drivers:
            if getattr(driver, "robot", None) is lab.cindy:
                driver.silent_from = lab.ctx.t
        for _ in range(10):
            await lab.ctx.next_tick()
        lab.plugin.request_cancel()

    result, _held = execute(lab, lab.request(delta=0.6), during=drop_then_cancel)
    assert result.status == HOLD_NOT_SENT and "HOLD NOT SENT on left_ur_arm, right_ur_arm" in result.reason
    outcome = lab.run.files()[-1]["outcome"]
    assert outcome["status"] == "hold_not_sent" and outcome["holds"] == {"left_ur_arm": False, "right_ur_arm": False}
    assert outcome["end_stale"] and all(age > 0.5 for age in outcome["end_age"].values())
    lab.plugin.draw(lab.ctx)
    assert any("HOLD NOT SENT" in widget.content for widget in lab.ctx.gui.of_kind("html"))
    panel = lab.plugin._panel
    assert all(line.content.count('class="chip-line"') == 1 for line in (panel._status, panel._phone_status))


@pytest.mark.safety
def test_a_robot_not_live_or_another_current_action_is_refused():
    """Cindy not live: refused at once; the current action changed in the tick of Exec: refused before the send.

    Nothing is sent either time.
    """
    lab = Lab()
    request = lab.request()
    lab.live = False
    lab.tick(lab.ctx.t)
    result, _held = execute(lab, request)
    assert result.status == REFUSED and "is not live" in result.reason and lab.run.records[0][0] == "exec"

    lab = Lab()

    async def scenario():
        future = lab.plugin.request_execute(lab.request())
        lab.run.view.current = ("B21_J", 3)
        return await future

    result = run_guarded(scenario())
    assert result.status == REFUSED and "no longer B20_R" in result.reason and lab.published() == 0


# --- --- --- --- --- one motion at a time across every robot (review H1) --- --- --- --- ---

@pytest.mark.safety
def test_robot_control_cannot_move_another_robot_while_a_step_runs():
    """Cindy's step running: robot_control's Start on Belle is refused by the executor's lease; Cindy goes on."""
    from husky_assembly_teleop.plugins.robot_control.plugin import RobotControlPlugin
    lab = Lab()
    control = RobotControlPlugin()
    control._ctx = lab.ctx
    belle = lab.belle.arms["ur_arm"]

    async def scenario():
        future = lab.plugin.request_execute(lab.request())
        control._start_move(lab.ctx, "a200-0805", belle, "cartesian move", control._stream_cartesian_move,
                            belle.state.tcp_position, belle.state.tcp_orientation)
        await asyncio.gather(*control._trajectory_tasks.values(), return_exceptions=True)
        return await future

    result = run_guarded(scenario())
    assert result.status == DONE and not belle._trajectory.messages and len(lab.cindy._multi_arm.messages) == 1
    assert any("0805 is leased by movement_exec: exec B20_R_home" in line for line in lab.ctx.lines("warn"))
    assert lab.free()


@pytest.mark.safety
def test_exec_is_busy_while_another_plugin_leases_any_robot():
    """robot_control's teleop lease on Belle, or a planner's commit lease on Cindy herself: Exec is refused at once.

    Nothing is sent, no robot is leased by movement_exec, and the reason names the lease.
    """
    for serial, holder in (("a200-0805", "robot_control"), ("a200-0806", "base_planner")):
        lab = Lab()
        other = FakeContext(name=holder)
        other.world = lab.ctx.world
        lease = other.take_lease([serial], "teleop" if holder == "robot_control" else "commit plan 1")
        result, held = execute(lab, lab.request())
        expected = f"busy: robot {short_serial(serial)} is leased by {lease.holder}"
        assert result.status == REFUSED and result.reason == expected
        # ? `held` is Cindy's lease right after the request: the commit's own, when the commit leases her.
        assert held in (None, lease) and lab.ctx.world.robots[serial].lease_slot.lease is lease
        assert lab.published() == 0 and lab.run.records == []


@pytest.mark.safety
def test_no_other_plugin_gets_a_lease_while_a_step_runs():
    """Cindy's step running: robot_control gets no lease on Belle, nor on Cindy; Cindy's motion goes on.

    movement_exec holds every robot's lease the whole step, from Exec on.
    """
    lab = Lab()
    control = FakeContext(name="robot_control")
    control.world = lab.ctx.world
    refusals = []

    async def scenario():
        future = lab.plugin.request_execute(lab.request())
        assert lab.cindy.lease_slot.lease.holder == "movement_exec: exec B20_R_home"
        for serial in ("a200-0805", "a200-0806"):
            try:
                control.take_lease([serial], "teleop")
            except NotLeased as refused:
                refusals.append(str(refused))
        return await future

    result = run_guarded(scenario())
    assert result.status == DONE and lab.free() and lab.belle.lease_slot.lease is None
    assert refusals == [f"robot {short_serial(serial)} is leased by movement_exec: exec B20_R_home"
                        for serial in ("a200-0805", "a200-0806")]


@pytest.mark.safety
def test_a_path_check_during_a_step_moves_nothing_and_leases_nothing(monkeypatch):
    """The arm planner checks a joint path for Belle while Cindy's step waits at the bar's prompt.

    It answers, sends nothing and leases nothing; every robot stays leased to the step until it ends.
    """
    from husky_assembly_teleop.plugins.arm_planner import planner_plugin as arm_plugin
    lab = Lab(current=("B20_J", 3))
    planner = arm_plugin.ArmPlannerPlugin()
    planner.setup(lab.ctx)
    checked = []
    planner._world = SimpleNamespace(sync=lambda _snapshot, _serial: "mirror", close=lambda: None)
    monkeypatch.setattr(arm_plugin, "path_hit",
                        lambda _world, _mirror, arm, waypoints, _margin: checked.append((arm, waypoints.shape)))

    async def scenario():
        future = lab.plugin.request_execute(lab.request("B20_J_transfer"))
        while lab.plugin.prompt is None:
            await asyncio.sleep(0)
        belle = lab.belle.arms["ur_arm"].joint_vector()
        found = await planner.check_path("a200-0805", "ur_arm", [belle, belle + 0.1])
        during = (lab.cindy.lease_slot.lease, lab.belle.lease_slot.lease, lab.published())
        lab.plugin.request_cancel()
        return found, during, await future

    found, (robot_lease, belle_lease, published), result = run_guarded(scenario())
    planner._executor.shutdown()
    assert found is None and checked == [("ur_arm", (2, 6))]
    assert robot_lease.holder == "movement_exec: exec B20_J_transfer" and belle_lease is robot_lease
    # * The transfer's own motion is all that went out.
    assert published == 1 and result.status == CANCELLED and result.done == (3,) and lab.free()


@pytest.mark.safety
def test_another_robot_moving_when_exec_runs_refuses_it():
    """Belle starts a trajectory from outside the plugins in the tick of Exec: refused before the send, nothing sent."""
    lab = Lab()
    belle = lab.belle.arms["ur_arm"]

    async def scenario():
        future = lab.plugin.request_execute(lab.request())
        with from_outside(lab.belle):
            belle.send_joint_move(belle.joint_vector() + np.radians([30, 0, 0, 0, 0, 0]))
        return await future

    result = run_guarded(scenario())
    assert result.status == REFUSED and "0805 ur_arm is running a trajectory" in result.reason
    assert not lab.cindy._multi_arm.messages


@pytest.mark.safety
def test_another_robot_starting_to_move_during_the_motion_holds_the_acting_robots_arms():
    """Belle starts moving while Cindy's arms move: Cindy's arms hold, the part fails naming Belle."""
    lab = Lab()
    belle = lab.belle.arms["ur_arm"]

    async def start_belle(lab):
        while not lab.cindy._multi_arm.messages:
            await asyncio.sleep(0)
        for _ in range(3):
            await lab.ctx.next_tick()
        with from_outside(lab.belle):
            belle.send_joint_move(belle.joint_vector() + np.radians([30, 0, 0, 0, 0, 0]))

    result, _held = execute(lab, lab.request(delta=0.6), during=start_belle)
    assert result.status == FAILED and "0805 ur_arm is running a trajectory" in result.reason
    holds = [sum(len(message.points) == 1 for message in arm._trajectory.messages) for arm in lab.cindy.arms.values()]
    assert holds == [1, 1] and lab.run.files()[-1]["outcome"]["status"] == "INTERRUPTED"


@pytest.mark.safety
def test_a_robot_whose_link_dropped_while_moving_refuses_the_request():
    """Belle's joint states stop while she moves: Cindy's Exec is refused at once, "can't tell"."""
    lab = Lab()
    belle = lab.belle.arms["ur_arm"]
    driver = next(driver for driver in lab.drivers if getattr(driver, "arm", None) is belle)

    async def scenario():
        with from_outside(lab.belle):
            belle.send_joint_move(belle.joint_vector() + np.radians([30, 0, 0, 0, 0, 0]))
        for _ in range(5):
            await lab.ctx.next_tick()
        driver.silent_from = lab.ctx.t
        for _ in range(8):
            await lab.ctx.next_tick()
        return await lab.plugin.request_execute(lab.request())

    result = run_guarded(scenario())
    assert result.status == REFUSED and "can't tell whether 0805 ur_arm is moving" in result.reason
    assert result.reason.endswith("until they come back (check its link in Health) or the monitor restarts")
    assert lab.free() and not lab.cindy._multi_arm.messages


async def belle_link_drops(lab) -> None:
    """Belle's joint states stop while she moves: she counts as moving for good ("can't tell")."""
    belle = lab.belle.arms["ur_arm"]
    driver = next(driver for driver in lab.drivers if getattr(driver, "arm", None) is belle)
    with from_outside(lab.belle):
        belle.send_joint_move(belle.joint_vector() + np.radians([30, 0, 0, 0, 0, 0]))
    for _ in range(5):
        await lab.ctx.next_tick()
    driver.silent_from = lab.ctx.t
    for _ in range(8):
        await lab.ctx.next_tick()


@pytest.mark.safety
def test_a_robot_parked_in_health_does_not_refuse_the_request():
    """Belle's link dropped, but she is parked in Health: Cindy's motion runs, Belle left out of the freeze too."""
    lab = Lab()

    async def scenario():
        await belle_link_drops(lab)
        lab.belle.parked = True
        future = lab.plugin.request_execute(lab.request())
        while lab.plugin.prompt is None and not future.done():
            await asyncio.sleep(0)
        if not future.done():
            await answer(lab, True)
        return await future

    result = run_guarded(scenario())
    assert result.status == DONE, result.reason
    assert lab.belle.parked, "every robot leased, only Cindy moved: Belle stays parked"


@pytest.mark.safety
def test_a_part_by_hand_runs_while_another_robot_cannot_be_told_still():
    """Belle's link dropped, not parked: the bar placed by hand still runs (it sends nothing); a motion is refused."""
    lab = Lab(current=("B20_J", 3))
    request = lab.request("B20_J_transfer")
    mount = request.parts[1]

    async def scenario():
        await belle_link_drops(lab)
        refused = await lab.plugin.request_execute(request)
        future = lab.plugin.request_execute(replace(request, parts=(mount,)))
        while lab.plugin.prompt is None and not future.done():
            await asyncio.sleep(0)
        await answer(lab, True)
        return refused, await future

    refused, result = run_guarded(scenario())
    assert refused.status == REFUSED and "can't tell whether 0805 ur_arm is moving" in refused.reason
    assert result.status == DONE and result.done == (1, 2), result.reason


@pytest.mark.safety
def test_a_robot_let_be_unknown_by_the_second_press_does_not_refuse_the_request():
    """Belle's joint states stop while she moves, but Exec's second press let her be unknown: Cindy's motion runs."""
    lab = Lab()
    belle = lab.belle.arms["ur_arm"]
    driver = next(driver for driver in lab.drivers if getattr(driver, "arm", None) is belle)

    async def scenario():
        with from_outside(lab.belle):
            belle.send_joint_move(belle.joint_vector() + np.radians([30, 0, 0, 0, 0, 0]))
        for _ in range(5):
            await lab.ctx.next_tick()
        driver.silent_from = lab.ctx.t
        for _ in range(8):
            await lab.ctx.next_tick()
        return await lab.plugin.request_execute(lab.request(unknown_robots=frozenset({robot_id("a200-0805")})))

    result = run_guarded(scenario())
    assert result.status == DONE, result.reason
    assert lab.cindy._multi_arm.messages


# --- --- --- --- --- a base step and the pendant's speed (review L7, L8) --- --- --- --- ---

def test_a_base_step_says_how_to_drive_while_the_panels_refuse():
    """A base drive by hand: the prompt says to drive with the joystick or the command line, or Cancel first.

    The monitor's D-pad and base planner refuse while the step has the robot's lease.
    """
    from husky_assembly_teleop.plugins.movement_exec.sequences import Job, PartRun, run_part
    from husky_assembly_teleop.shared.movement_exec_contract import BASE_PART, PartPlan
    lab = Lab()
    request = lab.request()
    part = PartPlan(0, "B20_R_drive", Routine.BASE_ONLY, BASE_PART, (), "drive the base for B20_R_drive by hand")
    job = Job(lab.ctx, request, lab.cindy, lab.run, lab.plugin._prompts, False, lambda *_args: None)
    run = PartRun(part)
    lines = []

    async def scenario():
        task = asyncio.ensure_future(run_part(job, run))
        while lab.plugin.prompt is None:
            await asyncio.sleep(0)
        lines.append(lab.plugin.prompt.line)
        lab.ctx.t += 1.0
        lab.plugin._prompts.answer(True, lab.ctx.t)
        await task

    run_guarded(scenario())
    assert "joystick or the command line" in lines[0] and "D-pad and the base planner refuse" in lines[0]
    assert run.result == DONE


def test_exec_says_the_pendant_speed_slider_must_be_at_100():
    """Every motion's Exec logs that the pendant's speed slider must be at 100 % (slower, it times out and holds)."""
    lab = Lab()
    execute(lab, lab.request())
    assert any("speed slider" in line and "100 %" in line for line in lab.ctx.lines("info") + lab.ctx.lines("warn"))


# --- --- --- --- --- the watch's timing, and the tool parts' re-check (re-review F1, F3) --- --- --- --- ---

@pytest.mark.safety
def test_the_acting_robots_arms_hold_in_the_tick_another_robot_starts_and_moves_no_further():
    """Belle starts moving mid-motion: Cindy's hold goes out within a tick, and her arm makes no progress after it."""
    lab = Lab()
    belle, left = lab.belle.arms["ur_arm"], lab.cindy.arms["left_ur_arm"]
    holds, started = [], {}
    publish = left._trajectory.publish

    def recorded(message):
        if len(message.points) == 1:
            holds.append((lab.ctx.t, left.joint_vector().copy()))
        publish(message)

    left._trajectory.publish = recorded

    async def start_belle(lab):
        while not lab.cindy._multi_arm.messages:
            await asyncio.sleep(0)
        for _ in range(3):
            await lab.ctx.next_tick()
        started["t"], started["at"] = lab.ctx.t, left.joint_vector().copy()
        with from_outside(lab.belle):
            belle.send_joint_move(belle.joint_vector() + np.radians([30, 0, 0, 0, 0, 0]))

    result, _held = execute(lab, lab.request(delta=0.6), during=start_belle)
    (held_at, where), = holds
    assert result.status == FAILED and held_at - started["t"] <= 0.1 + 1e-9
    assert np.allclose(left.joint_vector(), where, atol=1e-9)
    assert np.max(np.abs(where - started["at"])) < np.radians(5.0)


@pytest.mark.safety
def test_another_robot_moving_at_a_robotiq_prompt_refuses_it_after_confirm():
    """Alice starts moving while Belle's open waits for Confirm: refused after Confirm, no gripper goal."""
    lab = Lab(current=("B35_H", 1))
    alice = lab.alice.arms["ur_arm"]

    async def scenario():
        future = lab.plugin.request_execute(lab.request("B35_H_open", serial="a200-0805", route=None))
        while lab.plugin.prompt is None:
            await asyncio.sleep(0)
        with from_outside(lab.alice):
            alice.send_joint_move(alice.joint_vector() + np.radians([20, 0, 0, 0, 0, 0]))
        await answer(lab, True)
        return await future

    result = run_guarded(scenario())
    assert result.status == REFUSED and "0804 ur_arm is running a trajectory" in result.reason
    assert lab.belle.arms["ur_arm"].end_effector._action.goals == []


@pytest.mark.safety
def test_the_bar_placed_and_clamped_by_hand_is_one_prompt_and_sends_the_tools_nothing():
    """Placing the bar and the grasp are one part, one prompt with both texts; Confirm ends both, nothing sent.

    The part has the first movement's index, the folded one in `also`, the tools of both; its record is named after
    the first movement.
    """
    lab = Lab(current=("B20_J", 3))
    request = lab.request("B20_J_transfer")
    mount = request.parts[1]
    assert (mount.index, mount.also, mount.movement) == (1, (2,), "B20_J_place_bar + B20_J_grasp")
    assert mount.tools == ("left_ur_arm", "right_ur_arm")

    async def scenario():
        future = lab.plugin.request_execute(replace(request, parts=(mount,)))
        while lab.plugin.prompt is None:
            await asyncio.sleep(0)
        assert ("B20_J_place_bar + B20_J_grasp — Operator places the bar by hand; clamp it: tighten the gripper "
                "screws of left_ur_arm, right_ur_arm with the tools' buttons until they stall, then Confirm"
                ) in lab.plugin.prompt.text
        await answer(lab, True)
        return await future

    result = run_guarded(scenario())
    assert result.status == DONE and result.done == (1, 2), result.reason
    assert all(not tool._command.messages for tool in lab.tools.values())
    record, = lab.run.files()
    assert record["movement"] == "B20_J_place_bar" and record["part"]["also"] == [2]


@pytest.mark.safety
def test_a_carried_bar_is_placed_and_clamped_in_one_step_with_one_confirm():
    """Without the workaround the grasp goes with the bar placed by hand: one step, one prompt, both finished."""
    lab = Lab(current=("B20_J", 1))
    placing = operator_steps(lab.loaded.process, lab.loaded.process.actions["B20_J"])[1]
    assert (placing.primary, placing.after_motion) == (1, (2,))
    parts = step_parts(lab.loaded, "B20_J", placing, lab.configs, False)
    assert [(part.kind, part.index, part.also) for part in parts] == [("operator", 1, (2,))]

    async def scenario():
        future = lab.plugin.request_execute(replace(lab.request("B20_J_transfer"), step=placing, parts=parts))
        while lab.plugin.prompt is None:
            await asyncio.sleep(0)
        assert "places the bar by hand; clamp it: tighten the gripper screws" in lab.plugin.prompt.text
        await answer(lab, True)
        return await future

    result = run_guarded(scenario())
    assert result.status == DONE and result.done == (1, 2), result.reason
    assert lab.plugin.finished(lab.loaded, "B20_J") >= {(1, 1), (1, 2)}
    record, = lab.run.files()
    assert record["movement"] == "B20_J_place_bar" and record["part"]["also"] == [2]


@pytest.mark.safety
def test_the_acting_robots_own_base_driving_during_its_motion_holds_its_arms():
    """Cindy's own wheels start turning while her arms move: her arms are held, the part fails naming her base."""
    lab = Lab()
    base = lab.cindy.base.state

    async def drive_soon(lab):
        while not lab.cindy._multi_arm.messages:
            await asyncio.sleep(0)
        base.joint_states_update_time, base.wheel_velocities = lab.ctx.t, {"front_left_wheel_joint": 0.4}

    result, _held = execute(lab, lab.request(delta=0.6), during=drive_soon)
    assert result.status == FAILED and "a200-0806 base" in result.reason
    assert lab.run.files()[-1]["outcome"]["status"] == "INTERRUPTED"


@pytest.mark.safety
def test_a_base_path_sent_just_before_the_lease_holds_the_acting_robots_arms_once_the_follower_reports_it():
    """Belle's base got a path just before the lease was taken; her follower reports "following": Cindy's arms hold.

    ? The monitor keeps no send time for a path, so the watch learns of it from the follower's report or the wheels.
    """
    lab = Lab()

    async def follow_soon(lab):
        while not lab.cindy._multi_arm.messages:
            await asyncio.sleep(0)
        lab.belle.base.state.follower = FollowerState(
            controller="pure_pursuit", state="following", reason="", path_id=7, timed=False, piece=0, piece_count=3,
            turning=False, progress=0.0, reference=np.zeros(3), lookahead=np.zeros(2), cross_track_error=0.0,
            along_track_error=np.nan, yaw_error=0.0, command=np.zeros(2), update_time=lab.ctx.t, stamp=lab.ctx.t)

    result, _held = execute(lab, lab.request(delta=0.6), during=follow_soon)
    assert result.status == FAILED and "0805 base is following a path" in result.reason
    assert lab.run.files()[-1]["outcome"]["status"] == "INTERRUPTED"


def track_base(lab: Lab, serial: str) -> SimpleNamespace:
    """Give a robot's base rigid body 9, a live mocap pose at the origin every tick until `mocap.lost` is set.

    Returns:
        SimpleNamespace: `state`, the base's state, and `lost`.
    """
    mocap = SimpleNamespace(state=BaseState(), lost=False)
    lab.robots[serial].base = SimpleNamespace(mocap_id=9, state=mocap.state)
    step = lab.ctx.step

    def tick(t):
        step(t)
        state = mocap.state
        if state.position is None:
            state.position, state.orientation = np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0])
        state.last_update_time = t
        if not mocap.lost:
            state.tracked = state.tracking_valid = True
            state.marker_errors.append((t, 0.0))
            state.last_fix_time = t

    lab.ctx.step = tick
    tick(lab.ctx.t)
    return mocap


@pytest.mark.safety
def test_a_base_driving_or_pushed_during_the_motion_holds_the_acting_robots_arms():
    """Belle's tracked base moves 2 cm while Cindy's arms move, its wheels still (a push): the freeze holds Cindy.

    The watch sees a robot's first activity (wheels, follower, joints); the freeze sees displacement, whatever moved it.
    """
    lab = Lab()
    mocap = track_base(lab, "a200-0805")

    async def push_soon(lab):
        while not lab.cindy._multi_arm.messages:
            await asyncio.sleep(0)
        mocap.state.position = np.array([0.02, 0.0, 0.0])

    result, _held = execute(lab, lab.request(delta=0.6), during=push_soon)
    assert result.status == FAILED and "robot 0805 base moved 20 mm" in result.reason
    assert "Stop all" not in result.reason and lab.free()
    holds = [sum(len(message.points) == 1 for message in arm._trajectory.messages) for arm in lab.cindy.arms.values()]
    assert holds == [1, 1] and lab.run.files()[-1]["outcome"]["status"] == "INTERRUPTED"
    (_event, fields), = [record for record in lab.run.records if record[0] == "cancel"]
    assert fields["data"]["reason"] == "freeze broken: robot 0805 base moved 20 mm, 0.0 deg"


@pytest.mark.safety
def test_another_robot_lost_by_mocap_during_the_motion_holds_the_acting_robots_arms():
    """Belle's base pose is lost while Cindy's arms move: it may move unseen, so Cindy is held."""
    lab = Lab()
    mocap = track_base(lab, "a200-0805")

    async def hide_soon(lab):
        while not lab.cindy._multi_arm.messages:
            await asyncio.sleep(0)
        mocap.lost = True

    result, _held = execute(lab, lab.request(delta=0.6), during=hide_soon)
    assert result.status == FAILED and "robot 0805 base: no valid mocap pose" in result.reason


@pytest.mark.safety
def test_another_robot_lost_by_mocap_when_exec_runs_refuses_it():
    """Belle's base pose, tracked before, is lost as Exec is clicked: refused before the send, nothing sent.

    The request's own checks do not read the mocap; the freeze taken before the send does.
    """
    lab = Lab()
    mocap = track_base(lab, "a200-0805")

    async def scenario():
        mocap.lost = True
        await settle(lab, 1.0)
        return await lab.plugin.request_execute(lab.request())

    result = run_guarded(scenario())
    assert result.status == REFUSED and "can't tell whether the other robots stand still: robot 0805 base" \
        in result.reason
    assert not lab.cindy._multi_arm.messages and lab.free()


# --- --- --- --- --- the safety sync (multi_arm_safety_sync) --- --- --- --- ---

@pytest.mark.safety
def test_an_arm_the_safety_sync_does_not_vouch_for_is_refused_before_the_prompt():
    """Cindy's right arm without a recent sync status: refused before any prompt, the line names the arm and why."""
    lab = Lab()
    request = lab.request()
    arm = lab.cindy.arms["right_ur_arm"]
    next(driver for driver in lab.drivers if getattr(driver, "arm", None) is arm).synced = False
    arm.state.status_update_time = lab.ctx.t - 5.0
    result, held = execute(lab, request, True)
    assert result.status == REFUSED and lab.published() == 0 and lab.run.records[0][0] == "exec"
    assert result.reason == ("B20_R_home: cindy (0806) right_ur_arm: its safety is not known: no recent status "
                             "from multi_arm_safety_sync; start it on the robot")


@pytest.mark.safety
def test_a_program_stopped_as_exec_runs_is_refused_before_the_send():
    """Cindy's programs stopped in the tick of Exec: refused before the send, saying Resume; nothing sent."""
    lab = Lab()

    async def scenario():
        future = lab.plugin.request_execute(lab.request())
        for arm in lab.cindy.arms.values():
            arm.state.program_playing = False
        return await future

    result = run_guarded(scenario())
    assert result.status == REFUSED and lab.published() == 0
    assert result.reason == ("B20_R_home: cindy (0806) left_ur_arm: its program is stopped (Stop all, or the sync "
                             "stopped it); press Resume")


def test_confirm_and_cancel_are_buttons_of_their_own_in_the_assembly_tab():
    """Confirm and Cancel are two buttons, on the desktop as on the phone; the desktop's reach the plugin."""
    lab = Lab()
    buttons = lab.ctx.gui.of_kind("button")
    assert [(button.label, button.color) for button in buttons if button.label not in (GIVE_UP, TOOL0_SERVO)] == [
        ("Confirm", "green"), ("Cancel", "red"), ("As-built: record now", None), ("Confirm", "green"),
        ("Cancel", "red")]
    assert not [group for group in lab.ctx.gui.of_kind("button_group") if "Confirm" in group.value]
    buttons[0].callback()
    assert lab.plugin._last == "nothing to answer"
    buttons[1].callback()
    assert lab.ctx.lines("info")[-1] == "Cancel: nothing to cancel"


# --- --- --- --- --- the compliant parts: insert, retreat and its ungrasp, Robotiq handoff (M6) --- --- --- --- ---

#: Cindy's joint names, left arm first; each insert's and retreat's path moves her elbows (as the shared tests').
CINDY_NAMES = tuple(arm_joint_names("left_ur_arm") + arm_joint_names("right_ur_arm"))
INSERT_STEP = np.array([0, 0, 0.03, 0, 0, 0, 0, 0, -0.03, 0, 0, 0])
RETREAT_STEP = np.array([0.0, -0.03, 0.06, -0.03, 0.0, 0.0] * 2)


def parts_of(lab: Lab, action: str, primary: int) -> tuple[PartPlan, ...]:
    """The parts of an action's step, by its primary movement, with the transfer workaround."""
    steps = operator_steps(lab.loaded.process, lab.loaded.process.actions[action], True)
    return step_parts(lab.loaded, action, next(each for each in steps if each.primary == primary), lab.configs, True)


def compliant_lab(current, settings: RunSettings | None = None) -> Lab:
    """The lab at `current`, Cindy with her URDF frames, her base seen by mocap and her F/T sensors reading 0."""
    lab = Lab(current=current)
    lab.track("a200-0806")
    for arm in lab.cindy.arms.values():
        arm.state.wrench = np.zeros(6)
    if settings is not None:
        lab.run.view.settings = settings
    return lab


def along(lab: Lab, movement: str, step: np.ndarray, goals: bool = False) -> ExecRequest:
    """Cindy's request for `movement`, its plan from her joints now along `step` in 20 rows.

    With `goals`, the plan holds each flange's world goal (`RouteResult.goals`), as a retreat's does.
    """
    start = np.concatenate([arm.joint_vector() for arm in lab.cindy.arms.values()])
    rows = np.linspace(start, start + step, 21)
    route = RouteResult(MovementResult("solved", trajectory=Trajectory("robots/cindy", CINDY_NAMES,
                                                                       tuple(map(tuple, rows.tolist())))),
                        Routine.RETREAT_LINEAR if goals else Routine.INSERT, planner="fake",
                        goals={f"robots/cindy/{arm}_tool0": compose(
                            arm_base_in_world(lab.cindy, arm),
                            tool0_in_base_link(lab.cindy.config.model.urdf, arm, dict(zip(CINDY_NAMES, rows[-1]))))
                            for arm in lab.cindy.arms} if goals else {})
    return lab.request(movement, route=route)


class TailPlanner:
    """The motion planner as the retreat asks it for its tail: from Cindy's joints now to `end`, or a failure.

    Attributes:
        requests: Every request asked.
    """

    def __init__(self, lab: Lab, end: np.ndarray, solved: bool = True):
        """Answer at once."""
        self.lab, self.end, self.solved, self.requests = lab, end, solved, []

    def request_plan(self, request):
        """The tail, answered at once."""
        self.requests.append(request)
        future = asyncio.get_running_loop().create_future()
        start = np.concatenate([arm.joint_vector() for arm in self.lab.cindy.arms.values()])
        rows = np.linspace(start, self.end, 20)
        result = MovementResult("solved", trajectory=Trajectory("robots/cindy", CINDY_NAMES, tuple(
            map(tuple, rows.tolist())))) if self.solved else MovementResult("failed", "no tail")
        future.set_result(RouteResult(result, Routine.RETREAT_LINEAR, planner="fake", waypoints=20))
        return future


def commands(lab: Lab, arm: str) -> list[tuple[int, int]]:
    """(motor, direction) of every command sent to one of Cindy's tools."""
    return [(command.motor, command.direction) for command in lab.tools[arm]._command.messages]


def prompts(lab: Lab) -> list[str]:
    """Every prompt's line, as recorded."""
    return [fields["data"]["text"] for event, fields in lab.run.records if event == "prompt"]


@pytest.mark.safety
def test_the_purged_process_gives_each_compliant_part_its_arms():
    """Each insert, retreat, ungrasp and Robotiq close of the purged process becomes its part, on its arms.

    B20's insert is a ground bar's (no tool); B21's tightens the left screw, B22's both; B20_R's ungrasp goes with its
    retreat on the same arms, any other arms refused; B21_H's close is the handoff; the ground bar's insert ends with
    its servo (M7).
    """
    lab = Lab()
    both = ("left_ur_arm", "right_ur_arm")
    assert [(part.kind, part.tools) for part in parts_of(lab, "B20_J", 4)] == [(INSERT_PART, ()), (SERVO_PART, both)]
    assert [(part.kind, part.tools) for part in parts_of(lab, "B21_J", 4)] == [(INSERT_PART, ("left_ur_arm",))]
    assert [(part.kind, part.tools) for part in parts_of(lab, "B22_J", 4)] == [
        (INSERT_PART, ("left_ur_arm", "right_ur_arm"))]
    assert [(part.index, part.kind, part.tools) for part in parts_of(lab, "B20_R", 1)] == [
        (1, RETREAT_PART, both), (0, WITH_MOTION_PART, both)]
    left = PartPlan(1, "B20_R_retreat", Routine.RETREAT_LINEAR, RETREAT_PART, ("left_ur_arm",), "")
    ungrasp = part_plan(lab.loaded, "B20_R", 0, lab.configs, True, during=left)
    assert ungrasp.kind == REFUSED_PART and "but B20_R_retreat moves left_ur_arm" in ungrasp.text
    assert [(part.kind, part.tools) for part in parts_of(lab, "B21_H", 3)] == [(HANDOFF_PART, ("ur_arm",))]
    assert not LATER
    assert DEFAULT_TRAJ_TIME[Routine.INSERT] == DEFAULT_TRAJ_TIME[Routine.RETREAT_LINEAR] == 5.0


@pytest.mark.safety
def test_b21s_insert_tightens_the_left_screw_only_and_ends_when_it_stalls():
    """B21_J_insert: no prompt, its line names Cindy; the left joint screw tightens, rigid then compliant, to the stall.

    The right screw only STOPs. The panel's live line shows the compliant part; the record is JSON.
    """
    lab = compliant_lab(("B21_J", 4), RunSettings(insert_split_mm=5.0))
    next(driver for driver in lab.drivers if getattr(driver, "tool", None) is lab.tools["left_ur_arm"]) \
        .screw_stall_after = 4.0
    lines = []

    async def watch_panel(lab):
        while lab.plugin.active:
            recorder = lab.plugin._job.recorder
            if recorder is not None and recorder.phase == "compliant" and recorder.samples:
                lab.plugin.draw(lab.ctx)
                lines.append(lab.plugin._panel._live.content)
                return
            await asyncio.sleep(0)

    result, _held = execute(lab, along(lab, "B21_J_insert", INSERT_STEP), during=watch_panel)
    assert result.status == DONE and result.done == (4,), result.reason
    assert not prompts(lab) and said(lab)[0].startswith("cindy (0806): B21_J_insert — INSERT: rigid ")
    joint = ScaffoldingV3.JOINT_MOTOR
    assert (joint, 1) in commands(lab, "left_ur_arm") and (joint, 1) not in commands(lab, "right_ur_arm")
    assert commands(lab, "right_ur_arm")[0] == (0, 0)
    record = json.loads(json.dumps(lab.run.files()[-1]))
    assert record["part"]["kind"] == "insert" and record["outcome"]["status"] == "STALLED"
    assert record["outcome"]["settings"] == record["command"]["settings"] == {
        "split_mm": 5.0, "spiral": False, "spiral_seconds": 20.0, "spiral_turns": 4, "retreat_compliant": False,
        "cancel_weight": True, "push_n": 4.0, "stiffness": [1000.0, 1000.0, 500.0]}
    assert [phase["name"] for phase in record["outcome"]["phases"]] == ["rigid", "switch", "compliant"]
    assert record["plan"]["planner"] == "fake" and result.end is not None
    line, = lines
    assert "compliant · e " in line and "|F| left_ur_arm 0.0 N, right_ur_arm 0.0 N" in line
    lab.plugin.draw(lab.ctx)
    assert "no compliant part running" in lab.plugin._panel._live.content


@pytest.mark.safety
def test_an_inserts_rigid_part_whose_hold_is_refused_is_hold_not_sent():
    """Cindy's joint states stop during B21's rigid part, then the screw stalls: the hold is refused on stale joints.

    The result, the record and the panel say HOLD NOT SENT, as a motion's; the pendant line is logged once, then the
    Exec banner.
    """
    lab = compliant_lab(("B21_J", 4), RunSettings(insert_split_mm=5.0))
    next(driver for driver in lab.drivers if getattr(driver, "tool", None) is lab.tools["left_ur_arm"]) \
        .screw_stall_after = 2.0

    async def drop(lab):
        while not lab.cindy._multi_arm.messages:
            await asyncio.sleep(0)
        for driver in lab.drivers:
            if getattr(driver, "robot", None) is lab.cindy:
                driver.silent_from = lab.ctx.t

    result, _held = execute(lab, along(lab, "B21_J_insert", INSERT_STEP), during=drop)
    assert result.status == HOLD_NOT_SENT and "HOLD NOT SENT on left_ur_arm, right_ur_arm" in result.reason
    outcome = lab.run.files()[-1]["outcome"]
    assert outcome["status"] == "HOLD_NOT_SENT" and outcome["phases"][0]["end"] == "HOLD_NOT_SENT"
    lab.plugin.draw(lab.ctx)
    assert any("HOLD NOT SENT" in widget.content for widget in lab.ctx.gui.of_kind("html"))
    lines = [line for _level, line in lab.ctx.logs if "HOLD NOT SENT on" in line]
    assert len(lines) == 2 and lines[0].startswith("HOLD NOT SENT on left_ur_arm, right_ur_arm: stop 0806")
    assert lines[1].startswith("Exec ")


@pytest.mark.safety
def test_the_insert_settings_are_read_once_and_reach_its_plan():
    """The split reaches the plan (its line, in a dry run); a spiral too fast is refused before it, nothing sent.

    The spiral's seconds and turns reach B22's line (two mating joints) and B21's (one); a split over 30 mm is taken
    as 30.
    """
    def dry(current, settings: RunSettings) -> Lab:
        lab = compliant_lab(current, settings)
        lab.plugin.request_dry_run(True)
        return lab

    lab = dry(("B21_J", 4), RunSettings())
    execute(lab, along(lab, "B21_J_insert", INSERT_STEP))
    assert "then COMPLIANT 12.0 mm" in said(lab)[0]  # * the default: compliant before the joint touches

    lab = dry(("B21_J", 4), RunSettings(insert_split_mm=8.0))
    result, _held = execute(lab, along(lab, "B21_J_insert", INSERT_STEP))
    assert result.status == DRY_RUN and lab.published() == 0 and not prompts(lab)
    assert said(lab)[0].startswith("cindy (0806): DRY RUN — B21_J_insert — INSERT: rigid ")
    assert "then COMPLIANT 8.0 mm" in said(lab)[0]
    assert lab.run.files()[-1]["command"]["settings"]["split_mm"] == 8.0

    lab = compliant_lab(("B22_J", 4), RunSettings(spiral=True, spiral_seconds=3.0))
    result, _held = execute(lab, along(lab, "B22_J_insert", INSERT_STEP))
    assert result.status == REFUSED and "spiral too fast" in result.reason and "need ≥ 7.6 s" in result.reason
    assert [event for event, _fields in lab.run.records] == ["exec"] and lab.published() == 0 and not said(lab)
    assert all(not tool._command.messages for tool in lab.tools.values())

    lab = dry(("B22_J", 4), RunSettings(spiral=True, spiral_seconds=30.0, spiral_turns=6, insert_split_mm=40.0))
    result, _held = execute(lab, along(lab, "B22_J_insert", INSERT_STEP))
    assert result.status == DRY_RUN and "spiral 15 mm, 30 s, 6 turns, pitch 2.5 mm" in said(lab)[0]
    assert lab.run.files()[-1]["command"]["settings"]["split_mm"] == 30.0

    lab = dry(("B21_J", 4), RunSettings(spiral=True, spiral_seconds=30.0, spiral_turns=6))
    result, _held = execute(lab, along(lab, "B21_J_insert", INSERT_STEP))
    assert result.status == DRY_RUN and "spiral 15 mm, 30 s, 6 turns, pitch 2.5 mm" in said(lab)[0]
    command = lab.run.files()[-1]["command"]
    assert command["settings"]["spiral"] is True and command["plan"]["spiral"]["turns"] == 6


@pytest.mark.parametrize("solved", [True, False])
@pytest.mark.safety
def test_b20s_retreat_opens_the_screws_replans_its_tail_and_its_ungrasp_is_done(solved):
    """B20_R's step with "Retreat compliant": no prompt; the screws open, the tail replanned and run; both done.

    The replan asks for the plan's goals in 1 mm steps. A tail not planned fails the retreat (A4): no tail, the
    ungrasp not done.
    """
    lab = compliant_lab(("B20_R", 1), RunSettings(retreat_compliant=True))
    request = along(lab, "B20_R_retreat", RETREAT_STEP, goals=True)
    start = np.array(request.route.result.trajectory.positions[0])
    planner = lab.ctx.plugins["motion_planner"] = TailPlanner(lab, start + RETREAT_STEP, solved)
    result, _held = execute(lab, request)
    asked, = planner.requests
    assert asked.goal_poses == request.route.goals and asked.linear_step == TAIL_STEP
    assert asked.step.movement.id == "B20_R_retreat" and asked.snapshot is not None
    assert not prompts(lab) and len(said(lab)) == 1 and said(lab)[0].startswith(
        "cindy (0806): B20_R_retreat — RETREAT: the gripper screws of left_ur_arm + right_ur_arm OPEN")
    for arm in lab.tools:
        assert (ScaffoldingV3.GRIPPER_MOTOR, -1) in commands(lab, arm)
    files = [json.loads(json.dumps(file)) for file in lab.run.files()]
    if solved:
        assert result.status == DONE and result.done == (1, 0), result.reason
        assert [(file["movement"], file["outcome"]["status"]) for file in files] == [
            ("B20_R_retreat", "RETREATED"), ("B20_R_ungrasp", "opened")]
        assert files[0]["outcome"]["tail"]["planner"] == "fake" and files[0]["outcome"]["checks"]
    else:
        assert result.status == FAILED and result.done == () and "the tail's replan failed" in result.reason
        assert [file["movement"] for file in files] == ["B20_R_retreat"] and "tail" not in files[0]["outcome"]


@pytest.mark.safety
def test_b21_hs_close_is_the_compliant_handoff():
    """B21_H_close: the prompt names Alice and the handoff; Confirm closes the Robotiq with her arm compliant, CLOSED.

    Cancel at the prompt sends nothing.
    """
    lab = Lab(current=("B21_H", 3))
    lab.track("a200-0804")
    request = lab.request("B21_H_close", serial="a200-0804", route=None)
    gripper = lab.alice.arms["ur_arm"].end_effector
    result, _held = execute(lab, request, False)
    assert result.status == CANCELLED and gripper._action.goals == [] and lab.alice.arms["ur_arm"].controllers \
        .switches == []
    assert prompts(lab)[0].startswith("alice (0804): B21_H_close — CLOSE + compliant handoff on ur_arm")
    run_guarded(settle(lab))
    result, _held = execute(lab, request, True)
    assert result.status == DONE and result.done == (3,), result.reason
    assert [goal.command.position for goal in gripper._action.goals] == [ROBOTIQ_CLOSE]
    record = json.loads(json.dumps(lab.run.files()[-1]))
    assert record["part"]["kind"] == "robotiq_handoff" and record["outcome"]["status"] == "CLOSED"


@pytest.mark.safety
def test_b21_hs_close_takes_the_runs_grasp_controller_joint():
    """The run's Grasp controller joint: the prompt says STIFF, the command records the controller.

    Confirm closes the Robotiq with Alice's arm left under joint control (no switch, no stiffness set): CLOSED.
    """
    lab = Lab(current=("B21_H", 3))
    lab.run.view.settings = RunSettings(grasp_controller="joint")
    lab.track("a200-0804")
    request = lab.request("B21_H_close", serial="a200-0804", route=None)
    arm = lab.alice.arms["ur_arm"]
    result, _held = execute(lab, request, True)
    assert result.status == DONE and result.done == (3,), result.reason
    assert prompts(lab)[0].startswith("alice (0804): B21_H_close — CLOSE + STIFF grasp on ur_arm")
    assert [goal.command.position for goal in arm.end_effector._action.goals] == [ROBOTIQ_CLOSE]
    assert arm.controllers.switches == [] and arm.stiffness_service.sets == []
    record = json.loads(json.dumps(lab.run.files()[-1]))
    assert record["outcome"]["status"] == "CLOSED" and record["command"]["controller"] == "joint"
    assert not record["command"]["compliant"]


@pytest.mark.safety
def test_b21_hs_close_sets_the_runs_grasp_stiffness():
    """The run's Grasp stiffness reaches the arm for the compliant close, and the one it had goes back."""
    lab = Lab(current=("B21_H", 3))
    lab.run.view.settings = RunSettings(grasp_stiffness=2000.0)
    lab.track("a200-0804")
    arm = lab.alice.arms["ur_arm"]
    result, _held = execute(lab, lab.request("B21_H_close", serial="a200-0804", route=None), True)
    assert result.status == DONE, result.reason
    assert arm.stiffness_service.sets == [[2000.0] * 3, [500.0] * 3]


@pytest.mark.safety
def test_b21_hs_close_asks_again_once_the_grasp_stiffness_changed():
    """A stiffness changed while the close waits: asked again once it settled, and only that question's value is set.

    A Confirm for the old question while the slider still moves closes nothing; a Cancel then still cancels.
    """
    lab = Lab(current=("B21_H", 3))
    lab.track("a200-0804")
    arm = lab.alice.arms["ur_arm"]

    async def opened(text: str):
        while lab.plugin.prompt is None or text not in lab.plugin.prompt.text:
            await asyncio.sleep(0)
        return lab.plugin.prompt

    async def scenario(ok: bool):
        lab.run.view.settings = RunSettings(grasp_stiffness=1500.0)
        future = lab.plugin.request_execute(lab.request("B21_H_close", serial="a200-0804", route=None))
        first = await opened("COMPLIANT at 1500 N/m")
        while lab.ctx.t - first.opened_at < 0.6:
            await asyncio.sleep(0)
        lab.run.view.settings = RunSettings(grasp_stiffness=2000.0)
        (lab.plugin.request_confirm if ok else lab.plugin.request_cancel)()
        if not ok:
            return await future
        await opened("COMPLIANT at 2000 N/m")
        assert arm.end_effector._action.goals == []
        lab.run.view.settings = RunSettings(grasp_stiffness=2500.0)
        await opened("COMPLIANT at 2500 N/m")
        await answer(lab)
        return await future

    assert run_guarded(scenario(False)).status == CANCELLED and arm.stiffness_service.sets == []
    result = run_guarded(scenario(True))
    assert result.status == DONE, result.reason
    assert arm.stiffness_service.sets == [[2500.0] * 3, [500.0] * 3]
    record = json.loads(json.dumps(lab.run.files()[-1]))
    assert record["command"]["stiffness"] == 2500.0


def test_a_compliant_parts_question_names_the_robot_and_is_recorded():
    """The spiral's warning, asked through the job's prompts, names the robot and the movement first.

    The prompt and the Confirm are recorded once answered; closed unanswered, nothing more.
    """
    from husky_assembly_teleop.plugins.movement_exec.sequences import Job
    lab = Lab()
    events = []
    job = Job(lab.ctx, lab.request(), lab.cindy, lab.run, lab.plugin._prompts, False,
              lambda *args: events.append(args))
    operator = PartOperator(job, "B21_J_insert")
    prompt = operator.open("Spiral complete without a stall", warn=True)
    assert prompt.line == "cindy (0806): B21_J_insert — Spiral complete without a stall" and prompt.warn
    assert operator.poll(prompt) is None
    lab.ctx.t += 1.0
    lab.plugin.request_confirm()
    assert operator.poll(prompt) is True and lab.plugin.prompt is None
    assert [event for event, _movement, _data in events] == ["prompt", "confirm"]
    operator.close(operator.open("again"))
    assert lab.plugin.prompt is None and len(events) == 3


@pytest.mark.safety
def test_b20s_retreat_backs_out_stiff_by_default_and_its_ungrasp_is_done():
    """B20_R's step: no prompt, no planner; the jaws LOOSEN as the 12 mm lead goes out, then the rest; both done.

    The whole step runs under the joint controller: no switch, no force zero, no tail replan.
    """
    lab = compliant_lab(("B20_R", 1))
    request = along(lab, "B20_R_retreat", RETREAT_STEP, goals=True)
    start = np.array(request.route.result.trajectory.positions[0])
    lab.ctx.plugins["motion_planner"] = TailPlanner(lab, start + RETREAT_STEP)
    result, _held = execute(lab, request)
    assert result.status == DONE and result.done == (1, 0), result.reason
    assert not lab.ctx.plugins["motion_planner"].requests, "no tail replan: the rest is the plan's own rows"
    assert not prompts(lab) and said(lab)[0].startswith(
        "cindy (0806): B20_R_retreat — RETREAT, stiff: the M1 screws of left_ur_arm + right_ur_arm LOOSEN while "
        "both tools back straight out 12.0 mm at 2.40 mm/s (5.0 s, joint controller), then ")
    files = [json.loads(json.dumps(file)) for file in lab.run.files()]
    assert [(file["movement"], file["outcome"]["status"]) for file in files] == [
        ("B20_R_retreat", "RETREATED"), ("B20_R_ungrasp", "opened")]
    outcome = files[0]["outcome"]
    assert outcome["plan"]["stiff"] and outcome["plan"]["screw_out_s"] == pytest.approx(5.0, abs=0.05)
    assert [(phase["name"], phase["end"]) for phase in outcome["phases"]] == [("screw-out", "ARRIVED"),
                                                                              ("rigid", "ARRIVED")]
    loosening = {"left_ur_arm": "LOOSENING", "right_ur_arm": "LOOSENING"}
    assert any(entry["states"] == loosening for entry in outcome["motor_states"][:3]), outcome["motor_states"]
    assert "ft_zero" not in outcome and "tail" not in outcome and outcome["checks"]
    for arm in lab.tools:
        sent = commands(lab, arm)
        assert sent[0][1] == 0 and sent[1] == (ScaffoldingV3.GRIPPER_MOTOR, -1) and sent[-1][1] == 0, sent
    for arm in lab.cindy.arms.values():
        assert arm.controllers.switches == []
    assert len(lab.cindy._multi_arm.messages) == 2, "the lead, then the rest"
    live = np.concatenate([arm.joint_vector() for arm in lab.cindy.arms.values()])
    np.testing.assert_allclose(live, start + RETREAT_STEP, atol=np.radians(0.5))  # a send arrives within 0.5°
    assert any("screw-out done after 5." in line for line in lab.ctx.lines("info"))
    assert any(line.startswith("a200-0806: retreat: RETREATED: retreated ") for line in lab.ctx.lines("info"))


@pytest.mark.safety
def test_a_stiff_retreat_whose_arms_moved_over_half_a_degree_since_the_plan_is_refused():
    """The arms 0.6° from the plan's start: refused before anything is sent (the insert's limit stays 2°)."""
    lab = compliant_lab(("B20_R", 1))
    request = along(lab, "B20_R_retreat", RETREAT_STEP, goals=True)
    left = lab.cindy.arms["left_ur_arm"]
    joints = left.joint_vector().copy()
    joints[2] += np.radians(0.6)
    state = JointState(name=list(UR_JOINT_NAMES), position=[float(value) for value in joints])
    left._on_joint_state(state)
    lab.ctx.t += 2.5  # long enough ago that the arm does not count as moving
    lab.tick(lab.ctx.t)
    result, _held = execute(lab, request)
    assert result.status == REFUSED and "from the plan's start (over 0.57°): replan" in result.reason, result.reason
    assert lab.published() == 0
    for arm in lab.tools:
        assert commands(lab, arm) == []


@pytest.mark.safety
def test_a_zero_force_is_remembered_for_its_action_over_a_restart_and_dropped_by_a_new_run(tmp_path):
    """From the press on; whoever asked; read back from the run's log; another run starts with none."""
    lab = Lab(current=("B20_J", 1))
    lab.run.view.folder = tmp_path / "runs" / "1"
    lab.run.view.folder.mkdir(parents=True)

    async def scenario():
        zeroing = lab.plugin.request_zero_force(CINDY, "assembly tab", "B20_J", "B20_J_place_bar")
        pressed = lab.plugin.zeroed("B20_J")
        await zeroing
        return pressed

    assert run_guarded(scenario()) and lab.plugin.zeroed("B20_J") and not lab.plugin.zeroed("B21_J")
    lab.plugin.request_forget("B20_J")
    assert lab.plugin.zeroed("B20_J"), "redone with the bar still in the tools: the next zero asks too"
    record_event(lab.run.view.folder, ZERO_EVENT, 1.0, action="B22_J", data={"arms": {"left_ur_arm": {"sent": True}}})

    async def replay():
        fresh = MovementExecPlugin()
        fresh.setup(lab.ctx)
        fresh.update(lab.ctx)
        for _ in range(200):
            await asyncio.sleep(0.01)
            if fresh.zeroed("B22_J"):
                return fresh
        raise AssertionError("not read back")

    run_guarded(replay())
    lab.run.view.folder = tmp_path / "runs" / "2"
    assert not lab.plugin.zeroed("B20_J")


@pytest.mark.safety
def test_the_carry_goes_with_its_servo_redone_or_another_run():
    """Reopened, or its servo to do again: dropped; only the insert to do again: kept. Another run: dropped."""
    lab = Lab(current=("B20_J", 4))
    at = step(lab.loaded, "B20_J_insert").movement_index
    carried = Carried(lab.loaded, "B20_J", at, CINDY, 1.0)
    for done, kept in (({(4, 4)}, True), ({(3, SERVO_INDEX)}, False), (None, False)):
        lab.plugin._carried = carried
        lab.plugin.request_forget("B20_J", done)
        assert (lab.plugin.carried is not None) == kept, done
    lab.plugin._carried = carried
    lab.run.view.folder = Path("runs/1")
    lab.plugin._replayed = (lab.loaded, Path("runs/1"))
    lab.plugin.update(lab.ctx)
    assert lab.plugin.carried is carried
    lab.run.view.folder = Path("runs/2")

    async def another_run():
        lab.plugin.update(lab.ctx)

    run_guarded(another_run())
    assert lab.plugin.carried is None


# --- --- --- --- --- the gripper buttons --- --- --- --- ---

def grip_lab(current) -> Lab:
    """The lab at `current` with a run begun, so a gripper button can be recorded, every robot standing still."""
    lab = Lab(current=current)
    lab.run.view.folder = Path("runs/1")
    return lab


def zeros(lab: Lab, serial: str = "a200-0804") -> list:
    """The force sensor zeros sent to a support robot's arm."""
    return lab.ctx.world.robots[serial].arms["ur_arm"]._zero_ft.calls


def later(lab: Lab, seconds: float) -> None:
    """Let `seconds` pass, the robots reporting at the end."""
    lab.ctx.t += seconds
    lab.tick(lab.ctx.t)


def press_grip(lab: Lab, grip: str, serial: str = "a200-0804", during=None) -> None:
    """Press a gripper button of Alice's arm, twice if it asks, and wait until it ended; `during(lab)` runs after."""
    async def scenario():
        lab.plugin.request_manual_grip(serial, "ur_arm", grip)
        if lab.plugin._grip_press.key:
            later(lab, DOUBLE_CLICK_SECONDS + 0.05)
            lab.plugin.request_manual_grip(serial, "ur_arm", grip)
        if during is not None:
            await during(lab)
        if lab.plugin.active:
            await asyncio.wait([lab.plugin._task])
        await asyncio.sleep(0)
    run_guarded(scenario())


def grip_events(lab: Lab) -> list[dict]:
    """What the run recorded for the gripper buttons."""
    return [fields for event, fields in lab.run.records if event == "manual_grip"]


@pytest.mark.safety
def test_a_gripper_button_opens_and_is_recorded_at_the_current_step():
    """Open at B21_H's to_grasp: 0.426 sent, the lease given back, one event with the fingers before and after."""
    lab = grip_lab(("B21_H", 2))
    gripper = lab.alice.arms["ur_arm"].end_effector
    gripper.state.position = 0.667
    press_grip(lab, "open")
    assert [goal.command.position for goal in gripper._action.goals] == [ROBOTIQ_OPEN]
    assert lab.free()
    event = grip_events(lab)
    assert len(event) == 1 and event[0]["action"] == "B21_H" and event[0]["movement"] == "B21_H_to_grasp"
    data = event[0]["data"]
    assert (data["serial"], data["arm"], data["grip"], data["before"]) == ("a200-0804", "ur_arm", "open", 0.667)
    assert data["status"] == "reached" and data["after"] == pytest.approx(ROBOTIQ_OPEN, abs=0.02)


@pytest.mark.safety
def test_a_gripper_button_closes_with_the_arm_compliant():
    """Close from open is the handoff: the arm under compliance, CLOSED; the samples stay out of the event."""
    lab = grip_lab(("B21_H", 3))
    lab.track("a200-0804")
    arm = lab.alice.arms["ur_arm"]
    arm.end_effector.state.position = ROBOTIQ_OPEN
    press_grip(lab, "close")
    assert [goal.command.position for goal in arm.end_effector._action.goals] == [ROBOTIQ_CLOSE]
    assert arm.controllers.switches
    data = grip_events(lab)[0]["data"]
    assert data["status"] == "CLOSED", data["reason"]
    assert data["detail"]["grasp"]["stiffness"] == RunSettings().grasp_stiffness
    assert "stream" not in data["detail"] and "anchor" in data["detail"]
    json.dumps(data)
    assert lab.free()


@pytest.mark.safety
@pytest.mark.parametrize("position", [0.667, None])
def test_a_gripper_button_will_not_close_fingers_not_known_open(position):
    """Closed already, or not measured: nothing sent and no switch (its zero would tare a held bar); recorded."""
    lab = grip_lab(("B21_H", 3))
    arm = lab.alice.arms["ur_arm"]
    arm.end_effector.state.position = position
    press_grip(lab, "close")
    assert arm.end_effector._action.goals == [] and arm.controllers.switches == [] and zeros(lab) == []
    data = grip_events(lab)[0]["data"]
    assert data["status"] == REFUSED and "a bar may be in them" in data["reason"]
    assert lab.free()


@pytest.mark.safety
@pytest.mark.parametrize("why", ["soft stopped", "not measured now", "reactivates", "running a trajectory"])
def test_a_gripper_button_will_not_close_when(why):
    """Soft stopped, the fingers' angle old, reactivating, another robot moving: no zero, switch or goal; recorded."""
    lab = grip_lab(("B21_H", 3))
    lab.track("a200-0804")
    arm = lab.alice.arms["ur_arm"]
    gripper = arm.end_effector
    gripper.state.position = ROBOTIQ_OPEN
    if why == "soft stopped":
        lab.alice.soft_stop_latch.stopped = True
    elif why == "not measured now":
        for driver in lab.drivers:
            driver.reports = False
        later(lab, 1.5)
    elif why == "reactivates":
        gripper.state.reactivating = True
    else:
        lab.cindy.arms["left_ur_arm"].state.is_executing = True
    press_grip(lab, "close")
    assert gripper._action.goals == [] and arm.controllers.switches == [] and zeros(lab) == []
    data = grip_events(lab)[0]["data"]
    assert data["status"] == REFUSED and why in data["reason"], data["reason"]
    assert lab.free()


@pytest.mark.safety
def test_a_step_never_grasps_with_the_fingers_closed_already():
    """After a Close by hand the step's own grasp is refused: its zero would tare the bar in the fingers."""
    lab = Lab(current=("B21_H", 3))
    lab.track("a200-0804")
    gripper = lab.alice.arms["ur_arm"].end_effector
    gripper.state.position = 0.667
    result, _held = execute(lab, lab.request("B21_H_close", serial="a200-0804", route=None), True)
    assert result.status != DONE and "open them first" in result.reason
    assert gripper._action.goals == [] and zeros(lab) == []
    assert lab.alice.arms["ur_arm"].controllers.switches == []


@pytest.mark.safety
def test_a_close_asked_under_other_grasp_settings_asks_again():
    """The question names the grasp settings; changed before the second press, that press only asks."""
    lab = grip_lab(("B21_H", 3))
    lab.track("a200-0804")
    gripper = lab.alice.arms["ur_arm"].end_effector
    gripper.state.position = ROBOTIQ_OPEN
    lab.plugin.request_manual_grip("a200-0804", "ur_arm", "close")
    assert "arm compliant, 1500 N/m" in lab.plugin._last
    lab.run.request_settings(grasp_controller="joint")
    later(lab, 1.0)
    lab.plugin.request_manual_grip("a200-0804", "ur_arm", "close")
    assert "arm STIFF" in lab.plugin._last and gripper._action.goals == [] and zeros(lab) == []
    press_grip(lab, "close")
    assert len(gripper._action.goals) == 1 and lab.alice.arms["ur_arm"].controllers.switches == []
    assert grip_events(lab)[0]["data"]["detail"]["grasp"]["controller"] == "joint"


def test_a_gripper_button_never_hides_a_hold_not_sent():
    """Asked or refused, the line saying an arm's hold was not sent stays."""
    lab = grip_lab(("B21_H", 3))
    lab.plugin._last, lab.plugin._last_failed, lab.plugin._hold_lost = "HOLD NOT SENT", True, True
    lab.alice.arms["ur_arm"].end_effector.state.position = 0.667
    press_grip(lab, "close")
    lab.plugin.request_manual_grip("a200-0804", "ur_arm", "open")
    assert lab.plugin._last == "HOLD NOT SENT" and lab.plugin._hold_lost


@pytest.mark.safety
@pytest.mark.parametrize("grip", ["open", "close"])
def test_a_gripper_button_in_a_dry_run_sends_nothing(grip):
    """Every check, no goal, no switch, no zero; recorded as a dry run."""
    lab = grip_lab(("B21_H", 3))
    lab.track("a200-0804")
    arm = lab.alice.arms["ur_arm"]
    arm.end_effector.state.position = ROBOTIQ_OPEN
    lab.plugin.request_dry_run(True)
    press_grip(lab, grip)
    assert arm.end_effector._action.goals == [] and arm.controllers.switches == [] and zeros(lab) == []
    assert grip_events(lab)[0]["data"]["dry_run"] and lab.free()


@pytest.mark.safety
def test_a_close_cancelled_stops_the_fingers_and_gives_the_robots_back():
    """Cancel while the fingers close: the goal cancelled, the stiffness set back, recorded, every lease given back."""
    lab = grip_lab(("B21_H", 3))
    lab.track("a200-0804")
    gripper = lab.alice.arms["ur_arm"].end_effector
    gripper.state.position = ROBOTIQ_OPEN

    async def cancel(lab):
        while not gripper._action.goals:
            await asyncio.sleep(0)
        lab.plugin.request_cancel()
    press_grip(lab, "close", during=cancel)
    assert gripper._action.goals[0].cancelled
    assert grip_events(lab)[0]["data"]["status"] == CANCELLED and lab.free()


@pytest.mark.safety
def test_a_gripper_button_is_refused_while_a_step_runs():
    """A press at a step's prompt sends nothing, is recorded refused, and leaves the step its lease."""
    lab = grip_lab(("B35_H", 1))
    gripper = lab.belle.arms["ur_arm"].end_effector

    async def scenario():
        future = lab.plugin.request_execute(lab.request("B35_H_open", serial="a200-0805", route=None))
        while lab.plugin.prompt is None:
            await asyncio.sleep(0)
        lease = lab.belle.lease_slot.lease
        lab.plugin.request_manual_grip("a200-0805", "ur_arm", "open")
        assert lab.belle.lease_slot.lease is lease
        await answer(lab, False)
        await future
    run_guarded(scenario())
    assert gripper._action.goals == []
    assert grip_events(lab)[0]["data"]["status"] == REFUSED


@pytest.mark.safety
@pytest.mark.parametrize("missing", ["process", "folder"])
def test_a_gripper_button_before_a_run_sends_nothing(missing):
    """No process, or no run begun (nor one chosen): nothing could record it, nothing sent, the panel says why."""
    lab = grip_lab(("B21_H", 3))
    setattr(lab.run.view, missing, None)
    gripper = lab.alice.arms["ur_arm"].end_effector
    gripper.state.position = 0.667
    press_grip(lab, "open")
    assert gripper._action.goals == [] and grip_events(lab) == []
    assert "no run has begun" in lab.plugin._last and lab.free()


def test_a_cancelled_gripper_button_is_recorded():
    """Cancel while the fingers move: they stop, the event says who cancelled, the lease is given back."""
    lab = grip_lab(("B21_H", 3))
    gripper = lab.alice.arms["ur_arm"].end_effector
    gripper.state.position = 0.667

    async def cancel(lab):
        await asyncio.sleep(0)
        lab.plugin.request_cancel()
    press_grip(lab, "open", during=cancel)
    data = grip_events(lab)[0]["data"]
    assert data["status"] == CANCELLED and "operator" in data["reason"]
    assert lab.free()


@pytest.mark.safety
def test_a_gripper_buttons_first_press_only_asks():
    """Nothing sent, leased or recorded; a double click still only asks; the second press within the window goes."""
    lab = grip_lab(("B21_H", 2))
    gripper = lab.alice.arms["ur_arm"].end_effector
    lab.plugin.request_manual_grip("a200-0804", "ur_arm", "open")
    later(lab, DOUBLE_CLICK_SECONDS / 2)
    lab.plugin.request_manual_grip("a200-0804", "ur_arm", "open")
    assert gripper._action.goals == [] and grip_events(lab) == [] and lab.free() and not lab.plugin.active
    assert "Press it again" in lab.plugin._last
    press_grip(lab, "open")
    assert [goal.command.position for goal in gripper._action.goals] == [ROBOTIQ_OPEN]
    assert len(grip_events(lab)) == 1


@pytest.mark.parametrize("meanwhile", ["too late", "other button", "cancel"])
def test_a_gripper_buttons_first_press_is_forgotten(meanwhile):
    """Past its window, after the other button, or after Cancel, the next press only asks again."""
    lab = grip_lab(("B21_H", 2))
    gripper = lab.alice.arms["ur_arm"].end_effector
    lab.plugin.request_manual_grip("a200-0804", "ur_arm", "open")
    if meanwhile == "too late":
        later(lab, SECOND_PRESS_SECONDS + 0.1)
    elif meanwhile == "other button":
        later(lab, 1.0)
        lab.plugin.request_manual_grip("a200-0805", "ur_arm", "open")
        later(lab, 1.0)
    else:
        lab.plugin.request_cancel()
        later(lab, 1.0)
    lab.plugin.request_manual_grip("a200-0804", "ur_arm", "open")
    assert gripper._action.goals == [] and grip_events(lab) == [] and lab.free()


def test_a_gripper_button_waiting_is_amber_with_its_question_mark():
    """Only the pressed button, on the laptop and the phone; its "?" label still works; it rests once answered."""
    lab = grip_lab(("B21_H", 2))
    gripper = lab.alice.arms["ur_arm"].end_effector
    rows = [widget for widget in lab.ctx.view.gui.widgets if widget.label == "Gripper 0804"]
    others = [widget for widget in lab.ctx.view.gui.widgets if widget.label == "Gripper 0805"]
    assert len(rows) == 2 and len(others) == 2

    def draw():
        lab.plugin.draw(lab.ctx)
        return {tuple(row.options) for row in rows}, {tuple(row.options) for row in others}

    rows[0].callback("Open")
    assert draw() == ({("Open?", "Close")}, {("Open", "Close")})
    assert any(group_buttons(rows[0]._impl.uuid, 0) in widget.content
               for widget in lab.ctx.view.gui.widgets if widget.kind == "html")

    async def scenario():
        later(lab, 1.0)
        rows[1].callback("Open?")
        await asyncio.wait([lab.plugin._task])
        await asyncio.sleep(0)
    run_guarded(scenario())
    assert [goal.command.position for goal in gripper._action.goals] == [ROBOTIQ_OPEN]
    assert draw() == ({("Open", "Close")}, {("Open", "Close")})
    assert not any("!important" in widget.content for widget in lab.ctx.view.gui.widgets if widget.kind == "html")


def test_the_exec_panel_has_gripper_buttons_for_every_robotiq():
    """Alice and Belle have Robotiqs, on the laptop and the phone; Cindy's scaffolding tools get none."""
    lab = Lab()
    labels = [widget.label for widget in lab.ctx.view.gui.widgets if widget.kind == "button_group"]
    assert labels.count("Gripper 0804") == 2 and labels.count("Gripper 0805") == 2
    assert "Gripper 0806" not in labels
