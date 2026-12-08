"""The step panel on the purged process: walking the steps, planning, Exec, and the goal check.

The quick tests plan through a fake planner and Exec through a fake executor; the goal check's come from the old
goal_check plugin. The slow test walks B20_J and B21_H with the real motion planner and executor, on fake robots.
"""

from __future__ import annotations

import asyncio
import json
import math
import threading
from copy import copy
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from planning_fixtures import ALICE, BELLE, CINDY, design_scene, purged_process, robot_config, step
from robot_lab import FakeRun, RobotLab, ShowsCurrent

from husky_assembly_teleop.colors import WARN, rgb
from husky_assembly_teleop.plugins.assembly_steps.diagnosis import tool0_line
from husky_assembly_teleop.plugins.assembly_steps.panel import StepsPanel, exec_line
from husky_assembly_teleop.plugins.assembly_steps.plugin import PLAN_TIME_MARGIN, AssemblyStepsPlugin
from husky_assembly_teleop.plugins.motion_planner.plugin import MotionPlannerPlugin
from husky_assembly_teleop.plugins.movement_exec.plugin import MovementExecPlugin
from husky_assembly_teleop.shared.movement_exec_contract import (CANCELLED, DONE, DRY_RUN, FAILED,
                                                                 SERVO_INDEX, SERVO_PART, Carried, ExecResult,
                                                                 serial_of)
from husky_assembly_teleop.shared.assembly_planning.ik import IkResult
from husky_assembly_teleop.shared.assembly_planning.joints import arm_joint_names
from husky_assembly_teleop.shared.assembly_planning.movement import Routine, classify
from husky_assembly_teleop.shared.assembly_planning.route_result import (GoalCheck, RouteResult, goal_line,
                                                                         live_line_goal)
from husky_assembly_teleop.shared.assembly_planning.route_search import FreeSearch
from husky_assembly_teleop.shared.assembly_tab.ik_choice import NEXT_SOLUTION, IkChoice
from husky_assembly_teleop.shared.execution.servo import flange_poses, tool0_errors
from husky_assembly_teleop.ui.ghost import RecentUse
from husky_assembly_teleop.shared.bars.pose import apply_authored_move
from scaffolding_assembly_core.geometry import Pose
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.process.solutions import MovementResult, Trajectory
from scaffolding_assembly_core.urdf import UR_JOINT_NAMES

NAMES = [f"{arm}_{joint}" for arm in ("left_ur_arm", "right_ur_arm") for joint in UR_JOINT_NAMES]
RAW = dict(zip(NAMES, [0.1 * index for index in range(12)]))
AUTHORED = {**RAW, "right_ur_arm_elbow_joint": RAW["right_ur_arm_elbow_joint"] + 0.0015}
BASE = Pose((1.0, -2.5, 0.0), (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)))


def cindy_check(ok: bool = True) -> GoalCheck:
    """A check of Cindy's transfer, IK 0.0015 rad off the authored goal at one joint."""
    pair = ("robots/a200-0806/base_link", "process/bars/B20")
    ik = IkResult(dict(RAW), 0.0015, 1, 64, "ssik", ("left", "right"), pair)
    return GoalCheck("B20_J_transfer", Routine.TRANSFER_FREE, ok, "" if ok else "no IK", "robots/a200-0806", BASE,
                     dict(RAW), ik, dict(RAW), AUTHORED, {"robots/a200-0804": "live"}, ("a warning",), 1.5)


class FakePlanner:
    """The motion planner: plans move each acting arm's first joint by 0.1 rad; goals are `check`.

    `fails`: the reasons the next plans fail with, one each.
    """

    def __init__(self, lab: RobotLab):
        """No request yet."""
        self.lab, self.plans, self.goals, self.check, self.fails = lab, [], [], None, []

    def request_plan(self, request):
        """Answer at once from the snapshot's start, or fail with the next of `fails`."""
        self.plans.append(request)
        if self.fails:
            return _answered(RouteResult(MovementResult("failed", self.fails.pop(0)), Routine.SUPPORT_APPROACH))
        serial = serial_of(request.loaded, request.step.action.id, self.lab.configs)
        robot = request.snapshot.robots[robot_id(serial)]
        names = [name for arm in self.lab.robots[serial].arms for name in arm_joint_names(arm)]
        start = np.array([robot.joints[name] for name in names])
        goal = start.copy()
        goal[::6] += 0.1
        trajectory = Trajectory(request.step.action.robot, tuple(names), (tuple(start), tuple((start + goal) / 2),
                                                                          tuple(goal)))
        return _answered(RouteResult(MovementResult("solved", trajectory=trajectory), Routine.FREE_HOME,
                                     planner="fake", waypoints=3))

    def request_ik(self, request):
        """Answer with `check`."""
        self.goals.append(request)
        return _answered(self.check)


class FakeExecutor:
    """movement_exec: keeps each request; the test resolves its future."""

    active = ""
    carried = None
    prompt = None

    def __init__(self):
        """No request yet."""
        self.requests, self.futures, self.zeroes = [], [], []

    def request_zero_force(self, serial, by, action=None, movement=None, bar_looked_clamped=None):
        """Keep what was asked; zeroed at once."""
        self.zeroes.append((serial, by, action, movement))
        return _answered("")

    def request_execute(self, request):
        """Keep the request; answer later."""
        self.requests.append(request)
        self.futures.append(asyncio.get_running_loop().create_future())
        return self.futures[-1]


def _answered(value):
    """A future already holding `value`."""
    future = asyncio.get_running_loop().create_future()
    future.set_result(value)
    return future


def fake_process(run, transfer_as_free: bool = True) -> SimpleNamespace:
    """The process plugin as the step panel sees it, its live scene showing the run's current movement.

    Its two boxes, and the joints carried forward (`carries`).
    """
    process = ShowsCurrent(run, obstacles_collide=True, transfer_as_free=transfer_as_free, carries=[])
    process.request_carry = process.carries.append
    return process


class Steps(RobotLab):
    """The robots live, the run at `current`, the step panel on a fake planner and executor.

    The process plugin is only its "Rhino obstacles collide" box, ticked, its "Transfer workaround" box, and the joints
    carried forward; a test flips `process.obstacles_collide` or `process.transfer_as_free`.
    """

    def __init__(self, current, transfer_as_free: bool = True):
        """Build everything and take the current step."""
        super().__init__()
        self.loaded = purged_process()
        self.run = FakeRun(self.loaded, current)
        self.planner, self.executor = FakePlanner(self), FakeExecutor()
        self.process = fake_process(self.run, transfer_as_free)
        self.ctx.plugins = {"assembly_run": self.run, "motion_planner": self.planner, "movement_exec": self.executor,
                            "process": self.process}
        self.ctx.kinematics = SimpleNamespace(base_pose=lambda serial: self.bases[serial],
                                              joints=lambda serial: {})
        self.plugin = AssemblyStepsPlugin()
        self.plugin._ctx = self.ctx
        self.plugin._panel = StepsPanel(self.ctx, self.plugin)
        self.plugin._choice = IkChoice(self.ctx.view)
        self.plugin._used = RecentUse(0.0)
        self.plugin._path_ghosts = {}
        self.update()

    def update(self) -> None:
        """One tick of the plugin: update and draw."""
        self.plugin.update(self.ctx)
        self.plugin.draw(self.ctx)

    def html(self) -> str:
        """Every line the panel shows."""
        return " ".join(widget.content for widget in self.ctx.gui.of_kind("html"))

    async def plan(self) -> None:
        """Plan, and wait for the answer."""
        self.plugin._on_path(self.ctx, "Plan")
        if self.plugin._plan_task is not None:
            await self.plugin._plan_task


def test_steps_follow_the_run():
    """B20_J (workaround): place and grasp after the transfer, the load skipped; the insert once the run is there.

    The run follows the process panel's selection; B20's insert runs rigid (a ground bar). B20_R's ungrasp goes with
    its move.
    """
    lab = Steps(("B20_J", 3))
    assert lab.plugin.position == (1, 2) and lab.plugin.traj_time == 10.0
    assert lab.plugin._panel._status.content.count('class="chip-line"') == 1
    assert "then: B20_J_place_bar, B20_J_grasp · skipped: B20_J_load" in lab.html()
    assert "moves left_ur_arm, right_ur_arm; then waits for B20_J_place_bar + B20_J_grasp by hand" in lab.html()
    lab.run.view.current = ("B20_J", 4)
    lab.update()
    assert lab.plugin.position == (2, 2) and "cindy (0806) inserts rigid (ground bar)" in lab.html()
    lab.run.view.current = ("B20_J", 3)
    lab.update()
    assert lab.plugin.position == (1, 2) and lab.run.selected == []
    lab = Steps(("B20_R", 1))
    assert "with: B20_R_ungrasp" in lab.html()
    assert ("retreats left_ur_arm, right_ur_arm, the jaws loosening as it backs out; then opens the gripper screws on "
            "left_ur_arm, right_ur_arm in the retreat") in lab.html()


def test_zero_force_is_live_on_the_step_placing_the_bar_and_asks_first_then_has_the_executor_zero():
    """B20_J (workaround): the transfer step places the bar, so Zero force is live there and grey on the insert.

    The first press only asks; the second hands the zero to the executor with the step's action and its part placing
    the bar, and the line says it was recorded.
    """
    lab = Steps(("B20_J", 3))
    zero = lab.plugin._panel._zero
    assert not zero.disabled

    async def scenario():
        lab.plugin.zero_force(lab.ctx)
        lab.update()
        assert lab.executor.zeroes == [] and zero.label == "Zero force?" and "Press again" in lab.html()
        lab.ctx.t += 0.5
        lab.plugin.zero_force(lab.ctx)
        await asyncio.sleep(0)
        lab.update()

    asyncio.run(scenario())
    assert lab.executor.zeroes == [("a200-0806", "assembly tab", "B20_J", "B20_J_place_bar + B20_J_grasp")]
    assert "zeroed, recorded in the run" in lab.html() and zero.label == "Zero force"
    lab.run.view.current = ("B20_J", 4)
    lab.update()
    assert zero.disabled


def test_save_base_asks_first_then_has_the_process_plugin_save_the_steps_robot():
    """Save base: the first press asks; the second saves the step's robot for its action, recorded in the run."""
    lab = Steps(("B20_J", 3))
    saves = []
    lab.process.request_save_base = lambda *asked: saves.append(asked) or (f"kept {asked[1]}'s base for {asked[0]}",
                                                                           {"action": asked[0]})
    button = lab.plugin._panel._save
    lab.plugin.save_base(lab.ctx)
    lab.update()
    assert saves == [] and button.label == "Save base?" and "Press again" in lab.html()
    lab.ctx.t += 0.5
    lab.plugin.save_base(lab.ctx)
    lab.update()
    assert saves == [("B20_J", "a200-0806")]
    assert "base for B20_J" in lab.html() and button.label == "Save base"


def test_live_ik_says_which_start_it_solves():
    """The transfer's goal is the insert start, the approach's the linear move's start; other moves have none."""
    labels = {current: Steps(current).ctx.gui.of_kind("button")[0].label
              for current in (("B20_J", 3), ("B21_H", 0), ("B20_R", 2))}
    assert labels == {("B20_J", 3): "Live IK: insert start", ("B21_H", 0): "Live IK: linear start",
                      ("B20_R", 2): "Live IK (transfer or approach only)"}


def test_a_plan_fills_the_plots_and_carries_its_end_until_another_action():
    """A plan fills both plots and opens their window, and the process panel draws the action on from its last row.

    The window starts minimized and comes forward once per plan (not for a retime); Clear empties the plots; another
    movement of the action keeps the carried joints, another action drops them.
    """
    lab = Steps(("B20_R", 2))
    window, _popup = lab.ctx.panels
    assert window.calls == ["minimize"] and window.placed["y"] < 0 < window.placed["x"]
    asyncio.run(lab.plan())
    lab.update()
    assert window.calls == ["minimize", "expand"], "a new plan brings the window forward"
    values, steps = lab.ctx.gui.of_kind("uplot")
    trajectory = lab.plugin.route.result.trajectory
    assert len(values.data) == 1 + len(trajectory.joint_names) and len(values.data[0]) == len(lab.plugin.path.times)
    assert [series["label"] for series in values.series[1:4]] == ["L pan", "L lift", "L elbow"]
    assert list(steps.data[0]) == [1.0, 2.0] and steps.data[1][0] == pytest.approx(math.degrees(0.05))
    carry, = lab.process.carries[1:]
    assert (carry.action_id, carry.movement_id, carry.robot) == ("B20_R", "B20_R_home", "robots/cindy")
    assert carry.joints == dict(zip(trajectory.joint_names, trajectory.positions[-1]))
    assert carry.base == lab.plugin._basis.base, "drawn where it was planned from"
    lab.plugin.set_traj_time(20.0)
    lab.update()
    assert len(values.data[0]) == len(lab.plugin.path.times) and window.calls.count("expand") == 1, "a retime only"
    lab.plugin._on_path(lab.ctx, "Clear")
    lab.update()
    # * Emptied to one blank point: a plot sent no rows never draws again in an open page (viser 1.1.1).
    assert all(len(column) == 1 and math.isnan(column[0]) for column in values.data[1:] + steps.data[1:])
    assert window.calls.count("expand") == 1, "never minimized or opened again by code"
    lab.run.view.current = ("B20_R", 1)
    lab.update()
    assert lab.process.carries[-1] is carry
    lab.run.view.current = ("B21_H", 0)
    lab.update()
    assert lab.process.carries[-1] is None


def test_a_plan_with_warnings_says_the_first_and_logs_each(monkeypatch):
    """The plan line, amber, says the first warning and how many there are; the console has every one."""
    lab = Steps(("B20_R", 2))
    answer = lab.planner.request_plan

    def warned(request):
        route = answer(request).result()
        return _answered(replace(route, warnings=("the start touches: tool vs bar", "a mismatched grasp")))

    monkeypatch.setattr(lab.planner, "request_plan", warned)
    asyncio.run(lab.plan())
    assert lab.plugin._message.endswith("; 2 warnings (console): the start touches: tool vs bar")
    warns = [line for level, line in lab.ctx.logs if level == "warn"]
    assert any("the start touches: tool vs bar" in line for line in warns)
    assert any("a mismatched grasp" in line for line in warns)


def test_the_path_ghost_stays_while_there_is_a_plan_whatever_the_panel_was_last_used():
    """The path ghost shows while there is a plan, no timeout, and opens at the plan's end.

    A plan arriving is no click, so the panel's use does not gate it; without a step it hides. The selected movement's
    own robot is the process panel's drawing, not a ghost of this plugin.
    """
    lab = Steps(("B20_J", 3))
    calls: list[str] = []

    def ghost(kind: str) -> SimpleNamespace:
        """A ghost noting each show and hide as "<kind> shown" / "<kind> hidden"."""
        return SimpleNamespace(show=lambda base, joints, parts=None: calls.append(f"{kind} shown"),
                               hide=lambda: calls.append(f"{kind} hidden"))

    lab.plugin._path_ghosts = {"a200-0806": ghost("path")}
    RecentUse._latest = None
    lab.update()
    assert calls == ["path hidden"], "no plan yet"
    RecentUse._latest = None
    asyncio.run(lab.plan())
    assert RecentUse._latest is lab.plugin._used, "a plan arriving counts as use"
    RecentUse._latest, calls[:] = None, []
    lab.update()
    assert calls == ["path shown"] and lab.plugin._t == lab.plugin.path.duration, "at the motion's end"
    lab.plugin._on_path(lab.ctx, "Play")
    assert lab.plugin._t == 0.0 and lab.plugin._playing, "Play runs from the start"
    lab.run.view.current = None
    calls[:] = []
    lab.update()
    assert calls == ["path hidden"]


def test_exec_shows_the_motion_its_confirm_starts_and_then_nothing():
    """A servo pass replaces the plan in the preview at its own time, at its end; None empties the preview."""
    lab = Steps(("B20_J", 3))
    asyncio.run(lab.plan())
    plugin = lab.plugin
    route, basis, key = plugin.route, plugin._basis, plugin._key
    plugin.traj_time = 10.0
    plugin._preview_motion(key, None, None, 0.0)
    assert plugin.path is None and plugin.route is None and plugin._basis is None
    plugin._preview_motion(key, route, basis, 3.0)
    assert plugin.route is route and plugin._basis is basis and plugin._path_serial == plugin.serial
    assert plugin._t == plugin.path.duration and not plugin._playing
    timed_at_three = plugin.path.duration
    plugin._preview_motion((*key[:2], "another step", key[3]), None, None, 0.0)
    assert plugin.path is not None, "another step's Exec leaves this step's preview alone"
    plugin._preview_motion(key, None, None, 0.0)
    assert plugin.path is None and timed_at_three > 0.0


def test_toggling_the_workaround_moves_to_the_steps_primary():
    """B20_J at its travel to load without the workaround; ticked in the process panel, the transfer is current."""
    lab = Steps(("B20_J", 0), transfer_as_free=False)
    lab.process.transfer_as_free = True
    lab.update()
    assert lab.run.selected == [("B20_J", 3)]


def test_the_preview_slider_follows_only_the_operator():
    """Draw writes the Preview time slider every tick, and viser calls back for that too: only a drag scrubs."""
    lab, asked = Steps(("B20_R", 2)), {}

    def defer_value(label, run, operator_only=False):
        asked[label] = operator_only
        return run

    lab.ctx.defer_value = defer_value
    StepsPanel(lab.ctx, lab.plugin)
    assert asked["scrub"] is True


def test_plan_on_a_movement_with_nothing_to_plan_moves_on_and_plans_nothing():
    """The ungrasp runs during its retreat: Plan on it plans nothing, says so and selects the retreat; Plan then plans it.

    With the workaround, the grasp comes after the transit's motion: Plan moves on to the insert. The travel to load is
    skipped for the transit: Plan moves on to the transit.
    """
    lab = Steps(("B20_R", 0))
    lab.plugin._on_path(lab.ctx, "Plan")
    assert lab.planner.plans == [] and lab.run.selected == [("B20_R", 1)]
    assert lab.plugin._message == "B20_R_ungrasp: nothing to plan; moved on to B20_R_retreat: click Plan again"
    lab.update()
    assert lab.plugin._message == "B20_R_ungrasp: nothing to plan; moved on to B20_R_retreat: click Plan again"
    asyncio.run(lab.plan())
    assert [plan.step.movement.id for plan in lab.planner.plans] == ["B20_R_retreat"]
    for selected, following in ((2, 4), (0, 3)):
        lab = Steps(("B20_J", selected))
        lab.plugin._on_path(lab.ctx, "Plan")
        assert lab.planner.plans == [] and lab.run.selected == [("B20_J", following)], selected


def test_a_plan_asks_with_the_runs_advanced_planning_settings():
    """The run's plan_* settings reach the request as its search and size the wait; the folder shows and asks them."""
    lab = Steps(("B20_R", 2))
    assert lab.plugin.make_search(lab.ctx, threading.Event()).time_limit == 3 * 120.0 + PLAN_TIME_MARGIN
    lab.run.request_settings(plan_tries=1, plan_max_time=10.0, plan_swept_check=False, plan_held_margin_mm=8.0)
    lab.update()
    asyncio.run(lab.plan())
    request, = lab.planner.plans
    assert request.search == FreeSearch(max_time=10.0, tries=1, swept_check=False, cdfm_planner="birrt",
                                        held_margin=0.008)
    # * Never under a held transfer's own budget (3 tries of 120 s), whatever the settings say.
    assert lab.plugin.make_search(lab.ctx, threading.Event()).time_limit == 3 * 120.0 + PLAN_TIME_MARGIN
    sliders = {widget.label: widget for widget in lab.ctx.gui.of_kind("slider")}
    swept, = [widget for widget in lab.ctx.gui.of_kind("checkbox") if widget.label == "Swept check"]
    assert (sliders["Max time s"].value, sliders["Tries"].value, swept.value) == (10.0, 1, False)
    assert (sliders["Max iterations"].value, sliders["Joint resolution rad"].value) == (50, 0.1)
    assert sliders["Held margin mm"].value == 8.0
    sliders["Max iterations"].callback(80.0)
    swept.callback(True)
    assert (lab.run.view.settings.plan_max_iterations, lab.run.view.settings.plan_swept_check) == (80.0, True)


def test_a_plan_asks_with_the_runs_cdfm_planner_and_roadmap_root():
    """The CDFM planner and the roadmap root reach the request's search; an empty root is the Drive's benchmark folder.

    The folder's dropdown and text box show the run's values and ask for changes.
    """
    lab = Steps(("B20_R", 2))
    lab.run.request_settings(plan_cdfm_planner="prm", plan_roadmap_root="/roadmaps")
    lab.update()
    asyncio.run(lab.plan())
    request, = lab.planner.plans
    assert (request.search.cdfm_planner, request.search.roadmap_root) == ("prm", "/roadmaps")
    dropdown, = lab.ctx.gui.of_kind("dropdown")
    text, = lab.ctx.gui.of_kind("text")
    assert (dropdown.label, dropdown.value, text.label, text.value) == ("CDFM planner", "prm", "Roadmap root",
                                                                        "/roadmaps")
    lab.run.request_settings(plan_roadmap_root="")
    lab.ctx.config.drive_root = Path("/drive")
    assert lab.plugin.free_search(lab.ctx).roadmap_root == "/drive/data_experiment/cdfm_planner_benchmark"
    lab.ctx.config.drive_root = None
    assert lab.plugin.free_search(lab.ctx).roadmap_root == ""
    dropdown.callback("birrt")
    text.callback("/oth")
    text.callback("/other")
    lab.update()
    assert lab.run.view.settings.plan_roadmap_root == "", "typed text is not a setting until the typing pauses"
    lab.ctx.t += 1.5
    lab.update()
    settings = lab.run.view.settings
    assert (settings.plan_cdfm_planner, settings.plan_roadmap_root) == ("birrt", "/other")


def test_a_plan_request_carries_the_run_and_the_checked_goal():
    """Alice's approach: the run's workaround, Ignore built bars, and the goal checked at this base.

    A base moved 3 mm since the check solves the goal again.
    """
    lab = Steps(("B21_H", 0))
    lab.plugin.set_ignore_built(True)
    goal = dict(zip(arm_joint_names("ur_arm"), [1.0, -1.0, 1.0, -1.0, 1.0, 0.0]))
    lab.planner.check = GoalCheck("B21_H_approach", Routine.SUPPORT_APPROACH, True, base=lab.bases["a200-0804"],
                                  goal_joints=goal, ik=IkResult(goal, 0.0, 1, 8, "ssik", ("alice",), None))

    async def scenario():
        await lab.plugin.checked_goal(lab.ctx)
        await lab.plan()
        lab.bases["a200-0804"] = Pose((0.003, 0.0, 0.0))
        lab.tick(lab.ctx.t)
        await lab.plan()

    asyncio.run(scenario())
    first, second = lab.planner.plans
    assert first.transfer_as_free and first.ignore_built
    assert first.goal_joints == goal and second.goal_joints is None
    assert lab.plugin.traj_time == 15.0 and lab.plugin.plan_state == "ready"
    assert [event for event, _fields in lab.run.records] == ["check_goal", "plan", "plan"]


def test_goal_and_plan_carry_the_rhino_obstacles_box_and_a_goal_checked_otherwise_is_not_reused():
    """Alice's approach, the box unticked: the goal check and the plan carry it, and the plan reuses the goal.

    Ticked, the goal checked unticked is neither shown nor reused; unticked again, it is.
    """
    lab = Steps(("B21_H", 0))
    lab.process.obstacles_collide = False
    goal = dict(zip(arm_joint_names("ur_arm"), [1.0, -1.0, 1.0, -1.0, 1.0, 0.0]))
    lab.planner.check = GoalCheck("B21_H_approach", Routine.SUPPORT_APPROACH, True, base=lab.bases["a200-0804"],
                                  goal_joints=goal, ik=IkResult(goal, 0.0, 1, 8, "ssik", ("alice",), None))
    shown = []

    async def scenario():
        await lab.plugin.checked_goal(lab.ctx)
        await lab.plan()
        lab.process.obstacles_collide = True
        shown.append(lab.plugin.goal)
        await lab.plan()
        lab.process.obstacles_collide = False
        shown.append(lab.plugin.goal)
        await lab.plan()

    asyncio.run(scenario())
    check, = lab.planner.goals
    first, ticked, unticked = lab.planner.plans
    assert not check.obstacles_collide and not first.obstacles_collide and not lab.plugin._basis.obstacles_collide
    assert ticked.obstacles_collide and not unticked.obstacles_collide
    assert shown == [None, lab.planner.check]
    assert first.goal_joints == goal and ticked.goal_joints is None and unticked.goal_joints == goal
    assert [(event, fields["data"]["obstacles_collide"]) for event, fields in lab.run.records] == [
        ("check_goal", False), ("plan", False), ("plan", True), ("plan", False)]


@pytest.mark.safety
def test_the_basis_keeps_the_box_the_plan_was_asked_with():
    """Ticked while the plan is on its way: the plan was asked unticked, so it is stale as soon as it is ready."""
    lab = Steps(("B20_R", 2))
    lab.process.obstacles_collide = False
    answers, pending = [], []

    def held_back(request):
        """The fake planner's answer, kept back until the test gives it."""
        answers.append(FakePlanner.request_plan(lab.planner, request).result())
        pending.append(asyncio.get_running_loop().create_future())
        return pending[-1]

    lab.planner.request_plan = held_back

    async def scenario():
        lab.plugin._on_path(lab.ctx, "Plan")
        while not pending:
            await asyncio.sleep(0)
        lab.process.obstacles_collide = True
        pending[0].set_result(answers[0])
        await lab.plugin._plan_task

    asyncio.run(scenario())
    assert not lab.planner.plans[0].obstacles_collide and not lab.plugin._basis.obstacles_collide
    lab.update()
    assert lab.plugin.plan_state == "stale" and "the Rhino obstacles were switched on since planning" in lab.html()


@pytest.mark.safety
def test_switching_the_rhino_obstacles_makes_the_plan_stale_on_the_panel():
    """A plan made with the box unticked goes stale once it is ticked, the reason on the panel."""
    lab = Steps(("B20_R", 2))
    lab.process.obstacles_collide = False
    asyncio.run(lab.plan())
    assert lab.plugin.plan_state == "ready" and not lab.plugin._basis.obstacles_collide
    lab.process.obstacles_collide = True
    lab.update()
    assert lab.plugin.plan_state == "stale" and "the Rhino obstacles were switched on since planning" in lab.html()


@pytest.mark.safety
def test_no_plan_is_asked_while_the_robot_is_not_live():
    """Cindy's joints not fresh: Plan asks nothing and says why."""
    lab = Steps(("B20_R", 2))
    lab.live = False
    lab.tick(lab.ctx.t)
    asyncio.run(lab.plan())
    assert lab.planner.plans == [] and lab.plugin.plan_state == "none" and "is not live" in lab.plugin._message


@pytest.mark.safety
def test_a_plan_goes_stale_on_the_panel():
    """Cindy's base moving 3 mm after planning makes the plan stale, the reason on the panel."""
    lab = Steps(("B20_R", 2))
    asyncio.run(lab.plan())
    assert lab.plugin.plan_state == "ready" and not math.isnan(lab.plugin.minimum)
    lab.bases["a200-0806"] = Pose((3.003, 1.0, 0.0))
    lab.tick(lab.ctx.t)
    lab.update()
    assert lab.plugin.plan_state == "stale" and "base moved 3.0 mm" in lab.html()


def test_exec_moves_on_to_the_next_step():
    """Belle's open: Exec asks without a plan; once done, the next step (to grasp) is current."""
    lab = Steps(("B35_H", 1))

    async def scenario():
        lab.plugin._commit(lab.ctx)
        request, = lab.executor.requests
        assert [part.kind for part in request.parts] == ["robotiq_open"] and request.route is None
        lab.executor.futures[0].set_result(ExecResult(DONE, "every part done", (1,)))
        await asyncio.sleep(0)

    asyncio.run(scenario())
    assert lab.run.selected == [("B35_H", 2)]


def test_the_last_step_suggests_mark_done():
    """Belle's close, the action's last step, done: the panel says to Mark done (assembly_run's button, below)."""
    lab = Steps(("B35_H", 3))

    async def scenario():
        lab.plugin._commit(lab.ctx)
        lab.executor.futures[0].set_result(ExecResult(DONE, "every part done", (3,)))
        await asyncio.sleep(0)

    asyncio.run(scenario())
    lab.update()
    assert lab.run.selected == [] and lab.plugin.offer == "B35_H"
    assert "every step of B35_H done: Mark done below" in lab.html() and lab.run.marked == []


def test_the_panels_line_goes_with_its_step():
    """A refusal stays while the step does, and a new step starts without it."""
    lab = Steps(("B20_R", 2))
    lab.plugin._commit(lab.ctx)
    lab.update()
    assert "Plan first" in lab.plugin._message and lab.plugin._message_failed
    lab.run.request_set_current("B20_R", 0)
    lab.update()
    assert lab.plugin._message == "" and not lab.plugin._message_failed


@pytest.mark.safety
def test_exec_needs_a_ready_plan_and_uses_it_once():
    """No plan: nothing to Exec. A plan goes with Exec once; a dry run gives it back, a real run clears it."""
    lab = Steps(("B20_R", 2))

    async def scenario():
        lab.plugin._commit(lab.ctx)
        assert lab.executor.requests == [] and "Plan first" in lab.plugin._message
        await lab.plan()
        lab.plugin._commit(lab.ctx)
        request, = lab.executor.requests
        assert request.route is lab.plugin.route and request.basis.serial == "a200-0806"
        assert request.route_movement == 2 and request.traj_time == lab.plugin.traj_time
        assert lab.plugin.plan_state == "sent"
        lab.plugin._commit(lab.ctx)
        assert len(lab.executor.requests) == 1 and "Exec refused" in lab.plugin._message
        lab.executor.futures[0].set_result(ExecResult(DRY_RUN, "dry run: every check passed, nothing sent"))
        await asyncio.sleep(0)
        assert lab.run.selected == [] and lab.plugin.plan_state == "ready" and lab.plugin.path is not None
        lab.plugin._commit(lab.ctx)
        lab.executor.futures[1].set_result(ExecResult(CANCELLED, "B20_R_home: cancelled (operator)"))
        await asyncio.sleep(0)

    asyncio.run(scenario())
    assert lab.run.selected == [] and lab.plugin.path is None and lab.plugin.plan_state == "none"


def test_exec_asks_for_a_second_press_while_another_robot_is_unknown():
    """Alice's base lost: the first Exec only asks and turns Exec amber, the chip counts her; a second press sends."""
    lab = Steps(("B20_R", 2))

    async def scenario():
        await lab.plan()
        lab.ctx.scene.snapshot.robots[robot_id(lab.alice.config.serial)].base_tracked = False
        lab.plugin._commit(lab.ctx)
        assert lab.executor.requests == [] and lab.plugin.plan_state == "ready"
        assert lab.plugin._message == "press Exec again within 5 s to move with 1 other robot unknown"
        lab.update()
        assert lab.plugin._confirm.button.color == rgb(WARN) and ">1 robot unknown<" in lab.html()
        assert lab.plugin._confirm.button.label == "Exec?"
        lab.ctx.t += 1.0
        lab.plugin._commit(lab.ctx)
        assert len(lab.executor.requests) == 1 and lab.plugin.plan_state == "sent"
        assert lab.executor.requests[0].unknown_robots == {robot_id(lab.alice.config.serial)}
        lab.update()
        assert (lab.plugin._confirm.button.color, lab.plugin._confirm.button.label) == ("blue", "Exec")

    asyncio.run(scenario())


def test_the_exec_line_names_the_servo_after_the_motion():
    """The transfer step ends with its servo onto the insert start, Alice's approach with one onto the approach pose."""
    assert exec_line("cindy (0806)", Steps(("B20_J", 3)).plugin.parts()).endswith(
        "; then waits for B20_J_place_bar + B20_J_grasp by hand; then servos left_ur_arm, "
        "right_ur_arm onto the insert start")
    assert exec_line("alice (0804)", Steps(("B21_H", 0)).plugin.parts()) == (
        "Exec: alice (0804) moves ur_arm; then servos ur_arm onto the approach pose")


def test_a_servo_left_alone_runs_again_without_a_plan():
    """The transfer step's motion, mount and grasp done, its servo not: Exec runs the servo alone, no plan asked for.

    Not converged, the step stays; converged (SERVO_INDEX done), the next step is current.
    """
    lab = Steps(("B20_J", 3))
    lab.plugin._done = {3, 1, 2}

    async def scenario():
        lab.plugin._commit(lab.ctx)
        request, = lab.executor.requests
        assert [part.kind for part in request.parts] == [SERVO_PART]
        assert (request.route, request.route_movement, request.basis) == (None, None, None)
        lab.executor.futures[0].set_result(ExecResult(FAILED, "ran all 8 passes without converging"))
        await asyncio.sleep(0)
        assert lab.run.selected == [] and [part.kind for part in lab.plugin.parts()] == [SERVO_PART]
        lab.plugin._commit(lab.ctx)
        lab.executor.futures[1].set_result(ExecResult(DONE, "every part done", (SERVO_INDEX,)))
        await asyncio.sleep(0)

    asyncio.run(scenario())
    assert lab.run.selected == [("B20_J", 4)] and lab.plugin.parts() == ()


def test_the_insert_is_planned_from_where_the_servo_left_the_flanges(monkeypatch):
    """B20_J_insert after the transfer's bar servo: its goals are the authored move from the live flanges (spec 0.6).

    Logged, and recorded as `goal_carried`; a carry for another action or a process loaded again is not used.
    """
    insert = step(purged_process(), "B20_J_insert")
    lab = Steps(("B20_J", insert.movement_index))
    lab.executor.carried = Carried(lab.loaded, "B20_J", insert.movement_index, "a200-0806", lab.ctx.t)

    async def scenario():
        await lab.plan()
        lab.executor.carried = Carried(lab.loaded, "B21_J", insert.movement_index, "a200-0806", lab.ctx.t)
        await lab.plan()
        lab.executor.carried = Carried(copy(lab.loaded), "B20_J", insert.movement_index, "a200-0806", lab.ctx.t)
        await lab.plan()

    asyncio.run(scenario())
    carried, *uncarried = [plan.goal_poses for plan in lab.planner.plans]
    assert uncarried == [None, None]
    starts = step(lab.loaded, "B20_J_transfer").movement.target.robots["robots/cindy"].link_poses
    ends = insert.movement.target.robots["robots/cindy"].link_poses
    live = flange_poses(lab.ctx.scene.snapshot.robots[robot_id("a200-0806")], ends)
    assert set(carried) == set(ends) == {"robots/cindy/left_ur_arm_tool0", "robots/cindy/right_ur_arm_tool0"}
    for flange, goal in carried.items():
        expected = apply_authored_move(starts[flange].matrix(), ends[flange].matrix(), live[flange].matrix())
        assert np.allclose(goal.matrix(), expected, atol=1e-9)
    assert [(event, fields["data"]["goal_carried"]) for event, fields in lab.run.records] == [
        ("plan", True), ("plan", False), ("plan", False)]
    first = lab.run.records[0][1]["data"]["goal_poses"]
    assert set(first) == set(carried) and np.allclose(first["robots/cindy/left_ur_arm_tool0"], [
        *carried["robots/cindy/left_ur_arm_tool0"].position, *carried["robots/cindy/left_ur_arm_tool0"].orientation])
    lines = [line for line in lab.ctx.lines("info") if line.startswith("[insert plan]")]
    line, = lines
    assert line.startswith("[insert plan] servo correction carried: B20_J_insert left goal ")
    assert line.endswith(" from the authored end")


def test_the_retreat_is_planned_along_the_live_tool_axis():
    """B20_R_retreat: the plan's goals are each live flange backed out along its own -z; off with the setting."""
    lab = Steps(("B20_R", 1))
    asyncio.run(lab.plan())
    goals = lab.planner.plans[-1].goal_poses
    spec = classify(lab.loaded.process, *[(s.action, s.movement) for s in lab.loaded.steps
                                          if s.movement.id == "B20_R_retreat"][0])
    live = flange_poses(lab.ctx.scene.snapshot.robots[robot_id("a200-0806")], [part.flange for part in spec.arms])
    assert set(goals) == {part.flange for part in spec.arms}
    for part in spec.arms:
        expected = live_line_goal(live[part.flange], part.line.distance)
        assert np.allclose(goals[part.flange].matrix(), expected.matrix(), atol=1e-9)
    (record,) = [fields["data"] for event, fields in lab.run.records if event == "plan"]
    assert record["goal_live"] and set(record["goal_poses"]) == set(goals)
    for flange, pose in goals.items():
        assert np.allclose(record["goal_poses"][flange], [*pose.position, *pose.orientation])
    line, = [line for line in lab.ctx.lines("info") if line.startswith("[retreat live] B20_R_retreat")]
    assert "goals = the live tool0 poses moved 50 mm back along their own -z (encoders): left along (" in line
    lab.run.request_settings(retreat_live_axis=False)
    asyncio.run(lab.plan())
    assert lab.planner.plans[-1].goal_poses is None


# --- --- --- --- --- Check tool0 and the visual diagnosis --- --- --- --- ---

def test_check_tool0_draws_the_live_flanges_against_the_targets_and_records_the_gap():
    """On B20_J's transfer with Cindy tracked: the line, two frames and a gap line per flange, and the record."""
    lab = Steps(("B20_J", 3))
    lab.track("a200-0806")
    lab.update()
    lab.plugin.check_tool0(lab.ctx)
    lab.update()
    step_ = step(lab.loaded, "B20_J_transfer")
    targets = step_.movement.target.robots["robots/cindy"].link_poses
    live = flange_poses(lab.ctx.scene.snapshot.robots[robot_id("a200-0806")], targets)
    expected = tool0_line(tool0_errors(live, targets))
    assert lab.plugin._message == expected and expected.startswith("tool0 live minus target: left ")
    short = tool0_line(tool0_errors(live, targets), axes=False)
    assert "(" not in short and any(line == f"[tool0 check] B20_J_transfer: {short}" for line in lab.ctx.lines("info"))
    scene = lab.ctx.view.scene
    assert len([node for node in scene.of_kind("frame") if "/diagnosis/tool0/" in node.name
                and node.name.endswith(("/target", "/live"))]) == 4
    assert len([node for node in scene.of_kind("label") if "/diagnosis/tool0/" in node.name]) == 4
    assert len([node for node in scene.of_kind("line_segments") if node.name.endswith("/gap")]) == 2
    (event, fields), = [(event, fields) for event, fields in lab.run.records if event == "check_tool0"]
    assert fields["movement"] == "B20_J_transfer" and set(fields["data"]) == {"left", "right"}
    assert fields["data"]["left"]["pos_norm_mm"] == pytest.approx(
        tool0_errors(live, targets)["left"]["pos_norm_mm"])
    lab.bases["a200-0806"] = Pose(tuple(np.add(lab.bases["a200-0806"].position, (0.01, 0.0, 0.0))),
                                  lab.bases["a200-0806"].orientation)
    lab.tick(lab.ctx.t + 0.1)
    lab.plugin.check_tool0(lab.ctx)
    moved = tool0_errors(flange_poses(lab.ctx.scene.snapshot.robots[robot_id("a200-0806")], targets), targets)
    assert moved["left"]["pos_err_mm"][0] - tool0_errors(live, targets)["left"]["pos_err_mm"][0] == \
        pytest.approx(10.0, abs=1e-6)


def test_check_tool0_refuses_without_a_live_robot():
    """Cindy not live: refused with a red line, nothing drawn, nothing recorded."""
    lab = Steps(("B20_J", 3))
    lab.live = False
    lab.tick(lab.ctx.t + 0.1)
    lab.plugin.check_tool0(lab.ctx)
    assert lab.plugin._message_failed and "not live" in lab.plugin._message
    assert not [node for node in lab.ctx.view.scene.of_kind("frame") if "/diagnosis/" in node.name]
    assert not [event for event, _fields in lab.run.records if event == "check_tool0"]


def test_the_visual_diagnosis_is_off_at_start():
    """Only the operator turns it on: the box starts unticked and no robot is faded, also after a tick."""
    lab = Steps(("B20_J", 3))
    lab.update()
    box, = [widget for widget in lab.ctx.gui.of_kind("checkbox") if widget.label == "Visual diagnosis"]
    assert box.value is False and not lab.plugin.visual_diagnosis and not lab.ctx.view.faded


def test_the_visual_diagnosis_fades_the_robots_and_draws_an_insert_plans_tool0_path():
    """On: every robot with arms at 0.3; an insert plan then draws its path, frames and gaps, and logs them."""
    insert = step(purged_process(), "B20_J_insert")
    lab = Steps(("B20_J", insert.movement_index))
    lab.track("a200-0806")
    lab.plugin.set_visual_diagnosis(lab.ctx, True)
    with_arms = [config.serial for config in lab.ctx.config.robots if config.arms]
    assert sorted(lab.ctx.view.faded) == sorted((serial, 0.3) for serial in with_arms)
    asyncio.run(lab.plan())
    lab.update()
    scene = lab.ctx.view.scene
    path_nodes = [node for node in scene.of_kind("line_segments") if node.name.endswith("/path")]
    assert len(path_nodes) == 2 and all(node.points.shape == (2, 2, 3) for node in path_nodes), "3 rows, 2 segments"
    frames = [node.name.rsplit("/", 1)[-1] for node in scene.of_kind("frame") if "/diagnosis/path/" in node.name]
    assert frames.count("plan_start") == 2 and frames.count("plan_end") == 2
    assert frames.count("rhino_end") == 2 and frames.count("rhino_start") == 2
    line, = [line for line in lab.ctx.lines("info") if line.startswith("[visual diagnosis] B20_J_insert")]
    assert "left_ur_arm: Rhino start→plan start" in line and line.endswith("; 3 waypoints")
    lab.plugin.set_visual_diagnosis(lab.ctx, False)
    assert ("a200-0806", None) in lab.ctx.view.faded[-3:]


def test_the_visual_diagnosis_draws_nothing_for_a_free_move():
    """A plan of a free move (B20_R_home) draws no path: only inserts and retreats have one."""
    lab = Steps(("B20_R", 2))
    lab.track("a200-0806")
    lab.plugin.set_visual_diagnosis(lab.ctx, True)
    asyncio.run(lab.plan())
    assert not [line for line in lab.ctx.lines("info") if line.startswith("[visual diagnosis]")]
    assert not [node for node in lab.ctx.view.scene.of_kind("line_segments") if node.name.endswith("/path")]


# --- --- --- --- --- the goal check (from the goal_check plugin) --- --- --- --- ---

def test_the_record_is_json():
    """A check's record goes through JSON as it is, the raw gap included."""
    record = json.loads(json.dumps(cindy_check().as_record(), allow_nan=False))
    assert record["routine"] == "transfer_free" and record["base"][:3] == [1.0, -2.5, 0.0]
    assert record["ik"]["colliding"] == ["robots/a200-0806/base_link", "process/bars/B20"]
    assert abs(record["max_from_authored"] - 0.0015) < 1e-12


def test_the_log_line():
    """The line names the movement, the base and the gap, no joint lists (the record has them); a failure its reason."""
    assert goal_line(cindy_check()) == ("B20_J_transfer at the live base 1.000 -2.500 m 90.0 deg: goal within 0.0015 "
                                        "rad of the authored one")
    assert goal_line(cindy_check(ok=False)) == "B20_J_transfer: no goal at the live base: no IK"


def test_a_failed_live_ik_is_warned_once():
    """The goal check's failure is logged by `solve`; the panel line says it again without a second warning."""
    lab = Steps(("B20_J", 3))
    lab.planner.check = cindy_check(ok=False)
    asyncio.run(lab.plugin.checked_goal(lab.ctx))
    line = goal_line(lab.planner.check)
    assert lab.plugin._message == line and lab.plugin._message_failed
    assert [warned for warned in lab.ctx.lines("warn") if warned == line] == [line]


def test_a_failed_live_ik_of_an_approach_offers_the_next_ik_solution():
    """Alice's approach without a goal at solution 1: the pop-up; Next solves solution 2, the plan takes it, slower."""
    lab = Steps(("B21_H", 0))
    goal = dict(zip(arm_joint_names("ur_arm"), [1.0, -1.0, 1.0, -1.0, 1.0, 0.0]))
    lab.planner.check = GoalCheck("B21_H_approach", Routine.SUPPORT_APPROACH, False,
                                  "no IK for the goal (ssik): all 8 solutions collide")

    async def scenario():
        await lab.plugin.checked_goal(lab.ctx)
        offered = lab.plugin._choice._popup._text.content
        lab.planner.check = GoalCheck("B21_H_approach", Routine.SUPPORT_APPROACH, True, base=lab.bases["a200-0804"],
                                      goal_joints=goal, ik=IkResult(goal, 0.0, 2, 8, "ssik", ("alice",), None))
        lab.plugin.next_ik_solution(lab.ctx)
        await lab.plugin._goal.task
        await lab.plan()
        return offered

    offered = asyncio.run(scenario())
    assert "IK solution 1 (the one nearest the process's joints) failed" in offered and "all 8 solutions" in offered
    assert [request.ik_skip for request in lab.planner.goals] == [0, 1] and not lab.plugin._choice.is_open
    plan, = lab.planner.plans
    assert plan.goal_joints == goal and plan.ik_skip == 1, "solution 2's goal, reused by the plan"
    assert lab.plugin.traj_time == 30.0 and "The goal is IK solution 2" in lab.plugin._message
    records = dict(lab.run.records)
    assert records["check_goal"]["data"]["ik_solution"] == 2 and records["plan"]["data"]["ik_solution"] == 2


def test_a_failed_plan_of_an_approach_offers_the_choice_until_the_step_changes():
    """No solution left: Next greyed; Move the grasp says where; a new step closes the pop-up, back at solution 1."""
    lab = Steps(("B21_H", 0))
    lab.planner.fails = ["no IK for the goal (ssik): no more solutions: 3 of 8 are clear of collisions, all "
                         "passed over"]
    asyncio.run(lab.plan())
    assert lab.plugin._choice.is_open and lab.plugin._choice.buttons[NEXT_SOLUTION].disabled
    lab.plugin.move_grasp()
    assert not lab.plugin._choice.is_open and "Slide mm" in lab.plugin._message
    lab.planner.fails = ["arm.plan_arm: no path in 30 s (3 tries)"]
    asyncio.run(lab.plan())
    assert lab.plugin._choice.is_open and not lab.plugin._choice.buttons[NEXT_SOLUTION].disabled
    lab.plugin._ik_skip = 2
    lab.run.view.current = ("B20_J", 3)
    lab.update()
    assert not lab.plugin._choice.is_open and lab.plugin._ik_skip == 0


def test_check_goal_asks_with_the_run_and_records_the_answer():
    """The request carries the run's workaround and the tick's snapshot; the answer is logged and recorded.

    The process panel draws it, at the live base it was solved at, through the carry.
    """
    lab = Steps(("B20_J", 3))
    lab.planner.check = cindy_check()
    answer = asyncio.run(lab.plugin.checked_goal(lab.ctx))
    request, = lab.planner.goals
    assert request.loaded is lab.loaded and request.step.movement.id == "B20_J_transfer"
    assert request.snapshot is lab.ctx.scene.snapshot
    assert request.transfer_as_free and request.label == "check goal B20_J_transfer"
    (event, fields), = lab.run.records
    assert event == "check_goal" and (fields["action"], fields["movement"]) == ("B20_J", "B20_J_transfer")
    assert fields["data"] == {**answer.as_record(), "ik_solution": 1, "obstacles_collide": True}
    assert goal_line(answer) in lab.ctx.lines("info")
    carry = lab.process.carries[-1]
    assert (carry.action_id, carry.movement_id, carry.robot, carry.joints) == ("B20_J", "B20_J_transfer",
                                                                               "robots/cindy", RAW)
    assert carry.base == answer.base == BASE, "drawn at the live base it was solved at"


def test_a_late_live_ik_answer_carries_nothing_once_the_step_changed():
    """The run moves to another action while Live IK waits: its answer is refused (solved among another step's bars).

    Nothing is carried or recorded; its line says why.
    """
    lab = Steps(("B20_J", 3))

    async def scenario():
        answer = asyncio.get_running_loop().create_future()
        lab.planner.request_ik = lambda request: answer
        task = asyncio.ensure_future(lab.plugin.checked_goal(lab.ctx))
        await asyncio.sleep(0)
        lab.run.view.current = ("B21_H", 0)
        lab.update()
        answer.set_result(cindy_check())
        return await task

    assert asyncio.run(scenario()) is None
    assert all(carry is None for carry in lab.process.carries)
    assert not [event for event, _fields in lab.run.records if event == "check_goal"]
    assert lab.plugin._message == "Live IK for B20_J_transfer came after the step changed: not used"


def test_a_live_ik_answer_is_refused_in_red_when_the_scene_changed_under_the_same_step():
    """The live scene stops showing B20_J's transfer while Live IK waits, the step unchanged: refused, said in red."""
    lab = Steps(("B20_J", 3))

    async def scenario():
        answer = asyncio.get_running_loop().create_future()
        lab.planner.request_ik = lambda request: answer
        task = asyncio.ensure_future(lab.plugin.checked_goal(lab.ctx))
        await asyncio.sleep(0)
        lab.process.held = ("B21_H", "B21_H_transfer")
        answer.set_result(cindy_check())
        return await task

    assert asyncio.run(scenario()) is None
    assert all(carry is None for carry in lab.process.carries)
    assert lab.plugin._message.startswith("Live IK: the live scene changed while B20_J_transfer was planned")


def test_check_goal_refuses_routines_without_an_ik_goal():
    """Live IK on the way home (joints, not IK) says so and asks nothing."""
    lab = Steps(("B20_R", 2))
    lab.plugin.check_goal(lab.ctx)
    assert "only a transfer (the move before the insert) or an approach" in lab.plugin._message
    assert lab.planner.goals == []


# --- --- --- --- --- the slow walk: the real motion planner and executor --- --- --- --- ---

class Walk(RobotLab):
    """The robots where the design has them at a movement's start, the run there, the real planner and executor.

    Robots absent from the design stand far away.
    """

    def __init__(self, movement: str):
        """Build everything at `movement`'s start."""
        loaded = purged_process()
        scene, at = design_scene(loaded, movement), step(loaded, movement)
        acting = serial_of(loaded, at.action.id, tuple(robot_config(digits) for digits in (ALICE, BELLE, CINDY)))
        joints = {}
        for serial in ("a200-0804", "a200-0805", "a200-0806"):
            robot = scene.robots.get(robot_id(serial))
            if robot is not None:
                arms = ("left_ur_arm", "right_ur_arm") if serial == "a200-0806" else ("ur_arm",)
                joints[serial] = {arm: [robot.joints[name] for name in arm_joint_names(arm)] for arm in arms}
        if at.assumed_from == "own target":
            # * No authored start: the acting robot comes with its arms stowed (as the M3 check plans it).
            config = next(config for config in (robot_config(digits) for digits in (ALICE, BELLE, CINDY))
                          if config.serial == acting)
            joints[acting] = {arm.name: list(arm.stow_joints) for arm in config.arms}
        super().__init__(joints)
        for number, serial in enumerate(self.robots):
            robot = scene.robots.get(robot_id(serial))
            self.bases[serial] = robot.base if robot is not None else Pose((20.0 + 3.0 * number, 20.0, 0.0))
        self.tick(self.ctx.t)
        self.loaded = loaded
        self.run = FakeRun(loaded, (at.action.id, at.movement_index))
        self.planner = MotionPlannerPlugin()
        self.planner._log = self.planner._pool.log = lambda _line: None
        self.executor = MovementExecPlugin()
        # * The Rhino obstacles count, as the walk was planned before their box.
        self.ctx.plugins = {"assembly_run": self.run, "motion_planner": self.planner, "movement_exec": self.executor,
                            "process": fake_process(self.run)}
        self.executor.setup(self.ctx)
        self.ctx.kinematics = SimpleNamespace(base_pose=lambda serial: self.bases[serial], joints=lambda serial: {})
        self.steps = AssemblyStepsPlugin()
        self.steps._ctx = self.ctx
        self.steps._panel = StepsPanel(self.ctx, self.steps)
        self.steps._used = RecentUse(0.0)
        self.steps._path_ghosts = {}
        self.steps.update(self.ctx)

    async def settle(self, seconds: float = 2.5) -> None:
        """Let ROS time pass, the robots still (a lease needs every arm still for 2 s)."""
        until = self.ctx.t + seconds
        while self.ctx.t < until:
            await self.ctx.next_tick()

    async def run_step(self) -> int:
        """Plan the step's motion if it has one, Exec, Confirm every prompt until the Exec ends; how many there were.

        The step panel follows the run after. A servo part may ask for its first pass, or have nothing left to plan.
        """
        steps = self.steps
        if any(part.kind == "motion" for part in steps.parts()):
            steps._on_path(self.ctx, "Plan")
            await steps._plan_task
            assert steps.plan_state == "ready", steps._message
        steps._commit(self.ctx)
        confirmed = 0
        while steps._executing is not None:
            prompt = self.executor.prompt
            if prompt is not None:
                while self.ctx.t - prompt.opened_at < 0.6:
                    await self.ctx.next_tick()
                self.executor.request_confirm()
                confirmed += 1
                while self.executor.prompt is prompt:
                    await asyncio.sleep(0)
            await asyncio.sleep(0.01)
        await self.settle()
        steps.update(self.ctx)
        return confirmed


@pytest.mark.slow
def test_walking_b21_h_and_b20_j_with_the_real_planner_and_executor():
    """B21_H and B20_J's transfer step, planned for real, run on fake robots that follow, every part recorded.

    Alice's B21_H: approach (planned, sent on Exec), its servo (the arm is on its target: nothing left to plan), open
    (Confirm), to grasp (planned), the compliant close (Confirm), then Mark done offered. Cindy's B20_J transfer step
    with the workaround: the free transfer (planned), the bar placed and clamped by hand (one Confirm), the servo
    (nothing left, the bar recorded without markers); then the insert, a ground bar's. Cindy ends where the transfer's
    plan ends.
    """
    walk = Walk("B21_H_approach")
    walk.track("a200-0804")  # * the handoff needs Alice's frames

    async def b21():
        prompts = [await walk.run_step() for _ in range(4)]
        return walk.steps.offer, prompts

    try:
        offer, prompts = asyncio.run(b21())
    finally:
        walk.planner.teardown(None)
    files = [file for file in walk.run.files() if "part" in file]
    assert offer == "B21_H", walk.steps._message
    assert prompts == [0, 1, 0, 1]
    assert [file["movement"] for file in files] == ["B21_H_approach", "B21_H_approach", "B21_H_open",
                                                    "B21_H_to_grasp", "B21_H_close"]
    assert [file["outcome"]["status"] for file in files] == ["ARRIVED", "nothing left", "reached", "ARRIVED",
                                                             "CLOSED"]
    assert files[1]["part"]["kind"] == "servo" and files[3]["plan"]["planner"].startswith("single_arm.plan_linear")

    walk = Walk("B20_J_transfer")

    async def b20():
        prompts = await walk.run_step()
        return walk.steps.position, walk.steps.parts(), prompts

    try:
        position, parts, prompts = asyncio.run(b20())
    finally:
        walk.planner.teardown(None)
    files = [file for file in walk.run.files() if "part" in file]
    servos = [file for file in walk.run.files() if "servoing_data" in file]
    assert prompts == 2, "the bar placed and clamped, then the servo's 'no usable MoCap fit of B20' (no markers)"
    assert [file["movement"] for file in files] == ["B20_J_transfer", "B20_J_place_bar", "B20_J_transfer"]
    assert [file["outcome"]["status"] for file in files] == ["ARRIVED", "confirmed", "nothing left"]
    assert files[0]["plan"]["planner"] == "tamp.plan_free_dual_arm"
    assert len(servos) == 1 and servos[0]["servo_feedback"] == "tool0" and servos[0]["bar_name"] == "bars/B20"
    assert position == (2, 2) and (parts[0].kind, parts[0].tools) == ("insert", ())
    end = files[0]["plan"]["rows"][-1]
    names = files[0]["plan"]["joint_names"]
    measured = {name: value for arm in walk.cindy.arms.values()
                for name, value in zip(arm_joint_names(arm.config.name), arm.joint_vector())}
    assert max(abs(measured[name] - value) for name, value in zip(names, end)) < math.radians(0.5)


# --- --- --- --- --- "Ignore built bars" against the setting now (review M2) --- --- --- --- ---

class Executed(Steps):
    """The step panel with the real executor."""

    def __init__(self, current):
        """Build everything; plan B20_R's way home ignoring the built bars, the arms then left still."""
        super().__init__(current)
        self.executor = MovementExecPlugin()
        self.ctx.plugins["movement_exec"] = self.executor
        self.executor.setup(self.ctx)

    async def planned_ignoring_built(self) -> None:
        """Plan with Ignore built bars ticked, then let 2.5 s pass (a lease needs still arms)."""
        self.plugin.set_ignore_built(True)
        await self.plan()
        assert self.plugin.plan_state == "ready" and self.plugin._basis.ignore_built
        for _ in range(25):
            await self.ctx.next_tick()
        self.update()

    async def planned_without_rhino_obstacles(self) -> None:
        """Plan with the Rhino obstacles box unticked, then let 2.5 s pass (a lease needs still arms)."""
        self.process.obstacles_collide = False
        await self.plan()
        assert self.plugin.plan_state == "ready" and not self.plugin._basis.obstacles_collide
        for _ in range(25):
            await self.ctx.next_tick()
        self.update()

    async def planned_with_the_workaround(self) -> None:
        """Plan with the transfer workaround on, then let 2.5 s pass (a lease needs still arms)."""
        await self.plan()
        assert self.plugin.plan_state == "ready" and self.plugin._basis.transfer_as_free
        for _ in range(25):
            await self.ctx.next_tick()
        self.update()

    async def confirm(self) -> None:
        """Confirm the prompt a little over 0.5 s after it opened."""
        while self.executor.prompt is None and self.executor.active:
            await asyncio.sleep(0)
        if self.executor.prompt is not None:
            opened = self.executor.prompt.opened_at
            while self.ctx.t - opened < 0.6:
                await self.ctx.next_tick()
            self.executor.request_confirm()
        while self.executor.active:
            await self.ctx.next_tick()


@pytest.mark.safety
def test_unticking_ignore_built_bars_with_exec_sends_nothing():
    """Unticked in the same tick as Exec (both intents before the update): the plan made ignoring them is not sent."""
    lab = Executed(("B20_R", 2))

    async def scenario():
        await lab.planned_ignoring_built()
        lab.plugin.set_ignore_built(False)
        lab.plugin._commit(lab.ctx)
        await lab.confirm()

    asyncio.run(scenario())
    assert not lab.cindy._multi_arm.messages and "ignore built bars" in lab.plugin._message
    assert lab.plugin.plan_state == "stale"


@pytest.mark.safety
def test_unticking_ignore_built_bars_as_exec_runs_is_refused_before_the_send():
    """Unticked in the tick of Exec, after its own check: refused before the send, nothing sent.

    Left ticked, the motion's line says the built bars are ignored.
    """
    lab = Executed(("B20_R", 2))

    async def scenario():
        await lab.planned_ignoring_built()
        lab.plugin._commit(lab.ctx)
        lab.plugin.set_ignore_built(False)
        await lab.confirm()

    asyncio.run(scenario())
    assert not lab.cindy._multi_arm.messages and "ignore built bars" in lab.executor._last

    lab = Executed(("B20_R", 2))

    async def ticked():
        await lab.planned_ignoring_built()
        lab.plugin._commit(lab.ctx)
        await lab.confirm()

    asyncio.run(ticked())
    assert any("(built bars ignored)" in line for _level, line in lab.ctx.logs) and lab.cindy._multi_arm.messages


@pytest.mark.safety
def test_switching_the_rhino_obstacles_with_exec_sends_nothing():
    """Ticked in the same tick as Exec (both intents before the update): the plan made without them is not sent."""
    lab = Executed(("B20_R", 2))

    async def scenario():
        await lab.planned_without_rhino_obstacles()
        lab.process.obstacles_collide = True
        lab.plugin._commit(lab.ctx)
        await lab.confirm()

    asyncio.run(scenario())
    assert not lab.cindy._multi_arm.messages and "Rhino obstacles were switched on" in lab.plugin._message
    assert lab.plugin.plan_state == "stale"


@pytest.mark.safety
def test_switching_the_rhino_obstacles_as_exec_runs_is_refused_before_the_send():
    """Ticked in the tick of Exec, after its own check: refused before the send, nothing sent.

    Left unticked, the motion's line says the Rhino obstacles are not checked.
    """
    lab = Executed(("B20_R", 2))

    async def scenario():
        await lab.planned_without_rhino_obstacles()
        lab.plugin._commit(lab.ctx)
        lab.process.obstacles_collide = True
        await lab.confirm()

    asyncio.run(scenario())
    assert not lab.cindy._multi_arm.messages and "Rhino obstacles were switched on" in lab.executor._last

    lab = Executed(("B20_R", 2))

    async def unticked():
        await lab.planned_without_rhino_obstacles()
        lab.plugin._commit(lab.ctx)
        await lab.confirm()

    asyncio.run(unticked())
    assert any("(Rhino obstacles not checked)" in line for _level, line in lab.ctx.logs)
    assert lab.cindy._multi_arm.messages


@pytest.mark.safety
def test_switching_the_transfer_workaround_with_exec_sends_nothing():
    """Unticked in the process panel in the same tick as Exec: the plan made with it on is not sent."""
    lab = Executed(("B20_R", 2))

    async def scenario():
        await lab.planned_with_the_workaround()
        lab.process.transfer_as_free = False
        lab.plugin._commit(lab.ctx)
        await lab.confirm()

    asyncio.run(scenario())
    assert not lab.cindy._multi_arm.messages and "transfer workaround" in lab.plugin._message
    assert lab.plugin.plan_state == "stale"


@pytest.mark.safety
def test_switching_the_transfer_workaround_as_exec_runs_is_refused_before_the_send():
    """Workaround changed in the tick of Exec, after its own check: refused before the send, nothing sent.

    The process panel refuses the change while a step runs.
    """
    lab = Executed(("B20_R", 2))

    async def scenario():
        await lab.planned_with_the_workaround()
        lab.plugin._commit(lab.ctx)
        lab.process.transfer_as_free = False
        await lab.confirm()

    asyncio.run(scenario())
    assert not lab.cindy._multi_arm.messages and "transfer workaround" in lab.executor._last


# --- --- --- --- --- the reused goal's base, and a plan given back stale (review L4, L5) --- --- --- --- ---

@pytest.mark.safety
def test_a_plan_on_a_reused_goal_goes_stale_once_the_base_leaves_where_the_goal_was_solved():
    """A plan reusing a checked goal goes stale 2 mm from where the goal was solved, though 1.5 mm from the plan's base.

    Goal checked at the base; 1.5 mm off, the plan reuses it; 1.5 mm further: stale, and Exec refused.
    """
    lab = Steps(("B21_H", 0))
    base = lab.bases["a200-0804"]
    goal = dict(zip(arm_joint_names("ur_arm"), [1.0, -1.0, 1.0, -1.0, 1.0, 0.0]))
    lab.planner.check = GoalCheck("B21_H_approach", Routine.SUPPORT_APPROACH, True, base=base, goal_joints=goal,
                                  ik=IkResult(goal, 0.0, 1, 8, "ssik", ("alice",), None))

    async def scenario():
        await lab.plugin.checked_goal(lab.ctx)
        lab.bases["a200-0804"] = Pose((0.0015, 0.0, 0.0))
        lab.tick(lab.ctx.t)
        await lab.plan()
        assert lab.planner.plans[-1].goal_joints == goal and lab.plugin.plan_state == "ready"
        lab.bases["a200-0804"] = Pose((0.003, 0.0, 0.0))
        lab.tick(lab.ctx.t)
        lab.plugin._commit(lab.ctx)

    asyncio.run(scenario())
    assert lab.executor.requests == [] and lab.plugin.plan_state == "stale"
    assert "from where its goal was solved" in lab.plugin._message


@pytest.mark.safety
def test_a_plan_given_back_is_checked_for_staleness_first():
    """A dry run's plan comes back stale, not ready, when the base moved meanwhile."""
    lab = Steps(("B20_R", 2))

    async def scenario():
        await lab.plan()
        lab.plugin._commit(lab.ctx)
        lab.bases["a200-0806"] = Pose((3.003, 1.0, 0.0))
        lab.tick(lab.ctx.t)
        lab.executor.futures[0].set_result(ExecResult(DRY_RUN, "dry run: every check passed, nothing sent"))
        await asyncio.sleep(0)

    asyncio.run(scenario())
    assert lab.plugin.plan_state == "stale" and "base moved 3.0 mm" in lab.plugin._message


def test_a_new_run_on_the_same_step_starts_it_clean():
    """Parts done in one run are to do again in the next, the step kept; a run's first record changes nothing."""
    lab = Steps(("B20_J", 3))
    parts = len(lab.plugin.parts())
    lab.plugin._done = {3}
    lab.run.view.folder = "runs/1"
    lab.update()
    assert len(lab.plugin.parts()) == parts - 1, "from no folder to one is the same run"
    lab.plugin.set_traj_time(40.0)
    lab.run.view.folder = "runs/2"
    lab.update()
    assert len(lab.plugin.parts()) == parts and lab.plugin.traj_time == 10.0


def test_a_step_starts_with_ignore_built_bars_off_and_clearance_on_for_another_robot():
    """Cindy's next step: the box off, Clearance as set; Alice's step: Clearance ticked again."""
    lab = Steps(("B21_J", 3))
    lab.plugin.ignore_built, lab.plugin.clearance.value = True, False
    lab.run.view.current = ("B21_J", 4)
    lab.update()
    assert not lab.plugin.ignore_built and not lab.plugin.clearance.value
    lab.run.view.current = ("B21_H", 0)
    lab.update()
    assert lab.plugin.serial == "a200-0804" and lab.plugin.clearance.value


def test_an_insert_retried_ends_where_the_first_try_was_to_end(monkeypatch):
    """The arms stand part way in: the goal is from where the first insert started, not the whole move on from here."""
    insert = step(purged_process(), "B20_J_insert")
    lab = Steps(("B20_J", insert.movement_index))
    robot = lab.ctx.scene.snapshot.robots[robot_id("a200-0806")]
    ends = insert.movement.target.robots["robots/cindy"].link_poses
    start = {**robot.joints, "left_ur_arm_elbow_joint": robot.joints["left_ur_arm_elbow_joint"] + 0.05}
    lab.executor.carried = Carried(lab.loaded, "B20_J", insert.movement_index, "a200-0806", lab.ctx.t, start)
    asyncio.run(lab.plan())
    goals = lab.planner.plans[-1].goal_poses
    starts = step(lab.loaded, "B20_J_transfer").movement.target.robots["robots/cindy"].link_poses
    first = flange_poses(replace(robot, joints=start), ends)
    flange = "robots/cindy/left_ur_arm_tool0"
    assert not np.allclose(first[flange].matrix(), flange_poses(robot, ends)[flange].matrix(), atol=1e-3)
    assert np.allclose(goals[flange].matrix(), apply_authored_move(starts[flange].matrix(), ends[flange].matrix(),
                                                                   first[flange].matrix()), atol=1e-9)
