"""The guide on fakes: the part shown, Redo from here, Done and Skip, out of order, the modes, a part by hand.

The executor is a fake that finishes a part at once, or asks a question first for a part by hand; the process plugin
a fake selection the run moves; the base planner a fake whose commit puts the base on the goal.
"""

from __future__ import annotations

import asyncio
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from planning_fixtures import purged_process, robot_config
from robot_lab import FakeRun, RobotLab

from husky_assembly_teleop.shared.process_scene.live_scene import SceneNotShown
from husky_assembly_teleop.plugins.assembly_guide import plugin as guide_module
from husky_assembly_teleop.plugins.assembly_guide.parts import DRIVE, HAND, INSERT, MARK, MOVE, NOTHING_TO_MOVE, \
    PARK, RETREAT, WIGGLE, floor_pose
from husky_assembly_teleop.shared.base_wiggle.store import Holding
from husky_assembly_teleop.world.checks import INFO, WARN
from husky_assembly_teleop.plugins.assembly_guide.plugin import AUTO, AUTO_PLAN_TRIES, GOD, OFF, PREPARE_ZERO, REDO, \
    SAVE_BASE, SAVE_STATION, AssemblyGuidePlugin, simulation_problem
from husky_assembly_teleop.shared.assembly_planning.carry_plan import SavedCarry
from husky_assembly_teleop.shared.assembly_tab.ik_choice import FALLBACK_SLOWDOWN, NEXT_SOLUTION
from husky_assembly_teleop.shared.assembly_planning.joints import arm_joint_names
from husky_assembly_teleop.shared.assembly_planning.route_search import Refused
from husky_assembly_teleop.shared.assembly_planning.steps import as_run
from husky_assembly_teleop.shared.execution.force_sensors import zero_force_sensors
from husky_assembly_teleop.shared.execution.operator import Prompt
from husky_assembly_teleop.shared.assembly_planning.movement import Routine
from husky_assembly_teleop.shared.movement_exec_contract import BY_HAND_PART, DEFAULT_TRAJ_TIME, DONE as EXEC_DONE, \
    MOTION_KINDS, ExecResult
from husky_assembly_teleop.shared.assembly_planning.route_result import GoalCheck
from husky_assembly_teleop.plugins.arm_planner.planner import ArmPath
from husky_assembly_teleop.shared.planner.plan import Plan
from husky_assembly_teleop.shared.planner.plan_progress import PlanProgress, hear_planner_line
from husky_assembly_teleop.shared.planner.timed_path import TimedPath
from husky_assembly_teleop.shared.assembly_planning.steps import first_step
from husky_assembly_teleop.shared.process_contract import Carry, Selection, StationPick, offset_drive, offset_target
from husky_assembly_teleop.shared.runs.runs import DONE
from husky_assembly_teleop.world.checks import BAD, Check
from husky_assembly_teleop.world.measured import WorldState
from scaffolding_assembly_core.geometry import Pose
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.urdf import UR_JOINT_NAMES

CINDY = "a200-0806"
CARTESIAN_COMPLIANCE_CONTROLLER = "cartesian_compliance_controller"


def answered(value):
    """A future already holding `value`."""
    future = asyncio.get_running_loop().create_future()
    future.set_result(value)
    return future


def idle_motion_planner(**offers) -> SimpleNamespace:
    """A motion planner that plans nothing, with an idle progress line; `offers` are its request methods."""
    return SimpleNamespace(plan_progress=PlanProgress("motion planner", 40.0), **offers)


class Process:
    """The process plugin: its boxes and its selection."""

    obstacles_collide = transfer_as_free = True
    placement = Pose()

    def __init__(self, loaded, movement: str):
        """Select `movement`."""
        self.authored, self.shown = loaded.process, as_run(loaded.process, True)
        self.movements = list(self.authored.movements())
        self.base_offsets, self.saves, self.saved_carries = {}, [], []
        #: Its own loading stations; the robots' bases a save reads (the lab's, set by `Guide`).
        self.stations, self.open_stations, self.station_saves, self.bases = {}, {}, [], {}
        self.at_target = False
        self.request_select(next(index for index, (_a, m) in enumerate(self.movements) if m.id == movement))

    def request_show(self, at_target: bool) -> None:
        """Draw at the target or the start."""
        self.at_target = at_target

    def request_saved_carry(self, action_id, carries) -> None:
        """Keep what the panel is asked to draw."""
        self.saved_carries.append((action_id, tuple(carries)))

    def drive_target(self, action_id, rhino):
        """The contract's rule, on the base offsets (`ProcessContract.base_offsets`)."""
        return offset_drive(self.base_offsets, action_id, rhino)

    def request_base_offsets(self, offsets):
        """Keep them."""
        self.base_offsets = dict(offsets)

    def request_save_base(self, action_id, serial):
        """Keep the request; say it was kept."""
        self.saves.append((action_id, serial))
        return f"{serial}'s base kept for {action_id}", {"action": action_id, "serial": serial}

    def request_save_station(self, action_id, serial):
        """Keep the robot's base as the action's own station, as the process plugin does; say it was kept."""
        self.station_saves.append((action_id, serial))
        self.stations = {**self.stations, action_id: StationPick(*floor_pose(self.bases[serial]))}
        return f"{serial}'s base kept as {action_id}'s loading station", {"action": action_id, "serial": serial}

    def request_set_station(self, action_id, pick):
        """Keep a pick as the action's own station."""
        self.stations = {**self.stations, action_id: pick}
        return f"{action_id}: kept"

    def request_open_station(self, action_id, pick):
        """Note, or forget, the guide's open choice."""
        self.open_stations.pop(action_id, None)
        if pick is not None:
            self.open_stations[action_id] = pick

    def request_reset_station(self, action_id):
        """Drop it."""
        self.stations = {action: station for action, station in self.stations.items() if action != action_id}
        return f"{action_id}: the guide chooses its loading station again"

    def request_select(self, index: int) -> None:
        """Select the authored movement `index`, shown as the panel shows it."""
        action, movement = self.movements[index]
        shown = self.shown.actions[action.id]
        movement = next((each for each in shown.movements if each.id == movement.id), shown.movements[0])
        self.selection = Selection(self.authored, index, shown, movement)
        # * The live scene shows it at once here; a test may hold it back.
        self.scene_shows = (action.id, movement.id)


class Run(FakeRun):
    """The run: marks, reopens and moves its current step at once, selecting it in the process plugin."""

    def __init__(self, loaded, current, process: Process):
        """Every action pending."""
        super().__init__(loaded, current)
        self.process, self.reopened = process, []

    def request_mark_done(self, action_id=None):
        """Mark it done, then make the first pending action current at its first step, as the real run does."""
        super().request_mark_done(action_id)
        self.view.statuses[action_id] = DONE
        process = self.view.process.process
        following = next((each for each in process.schedule if self.view.statuses[each] != DONE), None)
        if following is not None:
            self.request_set_current(following, first_step(process, process.actions[following], True))

    def request_reopen(self, action_id=None):
        """Put it back to pending, and select its first movement."""
        self.reopened.append(action_id)
        self.view.statuses[action_id] = "pending"
        self.request_set_current(action_id, 0)

    def request_set_current(self, action_id, movement_index=None):
        """Make it current and select it."""
        super().request_set_current(action_id, movement_index)
        self.process.request_select(self.view.process.index_of(action_id, movement_index or 0))


class Executor:
    """The executor: finishes a part at once; a part by hand asks first and finishes on Confirm."""

    def __init__(self, ctx):
        """Nothing finished."""
        self.ctx, self.done, self.requests, self.forgot, self.cancelled = ctx, {}, [], [], 0
        self.prompt, self.active, self.carried, self.dry_run = None, "", None, False
        self._waiting, self.zeroes = None, []

    def finished(self, loaded, action):
        """What was finished for `action`."""
        return frozenset(self.done.get(action, ()))

    def zeroed(self, action):
        """Whether a Zero force was made for `action`."""
        return any(zero[2] == action for zero in self.zeroes)

    def request_forget(self, action, done=None):
        """Forget some or all of it."""
        self.forgot.append((action, frozenset(done or ())))
        kept = self.done.get(action, set())
        kept.difference_update(done if done is not None else set(kept))

    def request_execute(self, request):
        """Finish it, or ask first for a part by hand."""
        self.requests.append(request)
        future = asyncio.get_running_loop().create_future()
        if any(plan.kind == BY_HAND_PART for plan in request.parts):
            self.prompt = Prompt(len(self.requests), "cindy", "place the bar", False, self.ctx.now())
            self._waiting = (request, future)
        else:
            self._finish(request, future)
        return future

    def request_confirm(self):
        """Finish the part asked about."""
        request, future = self._waiting
        self.prompt, self._waiting = None, None
        self._finish(request, future)

    def request_cancel(self):
        """Answer the question Cancel: the request ends cancelled."""
        self.cancelled += 1
        if self._waiting is not None:
            _request, future = self._waiting
            self.prompt, self._waiting = None, None
            future.set_result(ExecResult("CANCELLED", "the prompt is answered Cancel"))

    def request_dry_run(self, on):
        """Keep it."""
        self.dry_run = on

    def request_zero_force(self, serial, by, action=None, movement=None, bar_looked_clamped=None):
        """Zero every arm under a lease of its own, as the real one does with no request running."""
        self.zeroes.append((serial, by, action, movement, bar_looked_clamped))
        future = asyncio.get_running_loop().create_future()

        async def zero():
            with self.ctx.lease_robots([serial], "zero force"):
                zeroed = await zero_force_sensors(self.ctx, list(self.ctx.world.robots[serial].arms.values()), by)
            failed = [name for name, result in zeroed.items() if not result["sent"]]
            future.set_result(f"{', '.join(failed)} NOT zeroed: the zero service is not available" if failed else "")

        self.ctx.spawn("zero force", zero())
        return future

    def _finish(self, request, future):
        """Every movement of the request done; nothing in a dry run."""
        if request.dry_run:
            future.set_result(ExecResult("DRY_RUN", "dry run: every check passed, nothing sent"))
            return
        indices = [index for plan in request.parts for index in (plan.index, *plan.also)]
        self.done.setdefault(request.action, set()).update((request.step.primary, index) for index in indices)
        future.set_result(ExecResult(EXEC_DONE, "every part done", tuple(indices)))


class BasePlanner:
    """Plans at once; its commit puts the base on the goal."""

    #: No search of its own runs: the guide's progress line reads it.
    progress = PlanProgress("fake planner", 15.0)

    #: What a drive without settings of its own is planned with (`drive_settings`).
    DRIVE = {"margin": 0.1, "narrow_margin": 0.05, "lead": 0.5, "x_icr_spread": 0.03, "x_icr": -0.017}

    def __init__(self, bases):
        """No plan yet."""
        self.bases, self.plan, self.requests = bases, None, []

    def drive_settings(self, ctx, serial):
        """The same for every robot."""
        return dict(self.DRIVE)

    def request_plan(self, request):
        """A path that stands at the goal."""
        self.requests.append(request)
        goal = np.asarray(request.goal, dtype=float)
        self.plan = Plan(1, request, "ready", TimedPath(np.array([0.0, 2.0]), np.array([goal, goal])), "found")
        return answered(self.plan)

    def commit(self, plan_id, unknown_robots=(), clearance=True):
        """Put the base on the goal."""
        x, y, yaw = self.plan.request.goal
        self.bases[self.plan.request.serial] = Pose((x, y, 0.0), (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)))
        return answered((True, "sent"))

    def cancel_commit(self, serial=None):
        """Nothing runs."""
        return False

    def run_check(self, _ctx, _serial):
        """Every run ended where it went."""
        return None


class Guide(RobotLab):
    """Cindy far from B20_J's start, the guide at its transfer, on fakes."""

    def __init__(self, monkeypatch, movement: str = "B20_J_transfer"):
        """Build the robots, the fakes and the guide, without ghosts."""
        super().__init__()
        monkeypatch.setattr(guide_module, "robot_ghosts", lambda *_args: {})
        loaded = purged_process()
        self.bases[CINDY] = Pose((3.0, 1.0, 0.0))
        self.tick(self.ctx.t)
        self.process = Process(loaded, movement)
        self.process.bases = self.bases
        self.run = Run(loaded, None, self.process)
        self.executor = Executor(self.ctx)
        self.base_planner = BasePlanner(self.bases)
        self.ctx.plugins = {"process": self.process, "assembly_run": self.run, "movement_exec": self.executor,
                            "base_planner": self.base_planner, "motion_planner": idle_motion_planner(),
                            "arm_planner": SimpleNamespace(progress=PlanProgress("arm planner", 15.0))}
        self.ctx.config.ghost_timeout = 0.0
        self.ctx.world.mocap_relay = None
        self.ctx.kinematics = SimpleNamespace(base_pose=lambda serial: self.bases[serial], joints=lambda serial: {})
        # * Cindy's own model: the grasp of what she holds is measured on it for the plots.
        self.cindy.config.model = robot_config("0806").model
        self.guide = AssemblyGuidePlugin()
        self.guide.setup(self.ctx)
        self.guide.park_idle = False  # * parking has its own tests (test_park_*)

    async def ticks(self, count: int = 3) -> None:
        """Let the guide's tasks run, updating and drawing it each tick."""
        for _ in range(count):
            await self.ctx.next_tick()
            self.guide.update(self.ctx)
            self.guide.draw(self.ctx)

    def finish(self, label: str) -> None:
        """The executor finishes the current part, as if run from the Assembly tab."""
        part = self.guide.part
        assert part.label == label
        self.executor.done.setdefault(part.action, set()).update(part.done_keys)

    @property
    def label(self) -> str:
        """str: The current part's label."""
        return self.guide.part.label


def test_a_drive_runs_through_the_base_planner_and_done_goes_on(monkeypatch):
    """Prepare plans, Go commits, the base at its goal: Off stays on the drive until Done; then the move."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        assert lab.guide.part.kind == DRIVE
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.guide.procedure.prompt.startswith("Drive cindy (0806)")
        lab.guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert lab.guide.part.kind == DRIVE and lab.guide.procedure.outcome.label == "done", "Off stays"
        assert lab.guide._done_button.label == "Done: next part"
        lab.guide.done(lab.ctx)
        await lab.ticks()
        assert lab.guide.part.kind == MOVE and lab.process.selection.movement.id == "B20_J_transfer"

    asyncio.run(walk())


def test_a_drive_goes_to_the_base_offset_where_the_action_has_one(monkeypatch):
    """With a base offset the drive plans there and counts as done there; with it reset it goes to Rhino's."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        part = lab.guide.part
        assert part.kind == DRIVE
        lab.process.base_offsets[part.action] = (69.0, -6.0, 0.0)
        saved = offset_target(part.base, (69.0, -6.0, 0.0))
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.base_planner.requests[-1].goal == saved
        lab.guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert lab.guide.procedure.outcome.label == "done" and lab.guide.at_end(lab.ctx, part)
        lab.process.request_base_offsets({})
        assert not lab.guide.at_end(lab.ctx, part), "7 cm from Rhino's base: over the follower's 6 cm"
        assert lab.guide.drive_base(part) == part.base

    asyncio.run(walk())


def test_save_base_asks_first_then_saves_the_shown_actions_robot(monkeypatch):
    """Save base: the first press asks, the second asks the process plugin to save the action's robot's base."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        action = lab.guide.part.action
        lab.guide.save_base(lab.ctx)
        await lab.ticks()
        assert lab.process.saves == [] and lab.guide._save.label != SAVE_BASE, "waits for its second press"
        lab.ctx.t += 1.0
        lab.guide.save_base(lab.ctx)
        await lab.ticks()
        assert lab.process.saves == [(action, CINDY)]
        data = next(fields["data"] for event, fields in lab.run.records if event == "save_base")
        assert data["from"] == "guide" and data["serial"] == CINDY
        assert lab.guide._save.label == SAVE_BASE

    asyncio.run(walk())


def test_a_drive_sent_from_the_base_planner_panel_while_the_guide_asks_counts(monkeypatch):
    """Commit in Plan › Base sends the guide's plan: Go waits for that drive instead of sending it again."""
    lab = Guide(monkeypatch)
    commits = []
    send = lab.base_planner.commit

    def counted(plan_id, unknown_robots=(), clearance=True):
        commits.append(plan_id)
        return send(plan_id, unknown_robots, clearance)

    lab.base_planner.commit = counted

    async def walk():
        await lab.ticks()
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.guide.procedure.prompt.startswith("Drive cindy (0806)")
        plan = lab.base_planner.plan
        await send(plan.id)  # * the panel's Commit
        lab.base_planner.plan = Plan(plan.id, plan.request, "sent", plan.path, "sent to 0806's follower")
        lab.guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert commits == [], "not sent twice"
        assert lab.guide.procedure.outcome.label == "done"

    asyncio.run(walk())


def test_a_part_finished_in_the_assembly_tab_counts(monkeypatch):
    """The executor's finished movements count, whoever sent them: Off stays on the part, one Done goes on."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        lab.guide.done(lab.ctx)
        lab.ctx.t += 0.5
        lab.guide.done(lab.ctx)  # * skip the drive: no result, a second press
        await lab.ticks()
        lab.finish("B20_J_transfer: transfer, empty tools")
        await lab.ticks()
        assert lab.label == "B20_J_transfer: transfer, empty tools"
        assert [check.label for check in lab.guide._results(lab.ctx, lab.guide.index)] == ["executor finished"]
        lab.guide.done(lab.ctx)
        await lab.ticks()
        assert lab.label == "B20_J_place_bar: by hand"
        assert lab.process.selection.movement.id == "B20_J_place_bar"

    asyncio.run(walk())


def test_done_goes_on_at_once_at_the_end_and_asks_twice_without_a_result(monkeypatch):
    """The base put on its goal by hand: one Done. Nothing there: Done asks, a second one skips; Redo undoes it."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        lab.guide.done(lab.ctx)
        assert lab.guide.part.kind == DRIVE
        lab.ctx.t += 0.5
        lab.guide.done(lab.ctx)
        assert lab.guide.part.kind == MOVE
        events = [fields["data"]["event"] for event, fields in lab.run.records if event == "guide"]
        assert events == ["skipped"]
        lab.guide.look(lab.ctx, -1)
        lab.guide.redo(lab.ctx)
        lab.ctx.t += 0.5
        lab.guide.redo(lab.ctx)
        await lab.ticks()
        assert lab.guide.part.kind == DRIVE and not lab.guide.is_done(lab.ctx, lab.guide.part, 0)
        part = lab.guide.part
        lab.bases[CINDY] = Pose((part.base[0], part.base[1], 0.0),
                                (0.0, 0.0, math.sin(part.base[2] / 2), math.cos(part.base[2] / 2)))
        await lab.ticks()
        lab.guide.done(lab.ctx)
        assert lab.guide.part.kind == MOVE, "at its end: one press"

    asyncio.run(walk())


def test_a_drive_counts_as_done_once_a_later_part_of_its_action_ran(monkeypatch):
    """After a restart the guide's own record of the drive is gone; the executor's of the move after it says it."""
    lab = Guide(monkeypatch)

    async def look():
        await lab.ticks()
        index = next(i for i, part in enumerate(lab.guide.parts) if part.action == "B20_J" and part.kind == DRIVE)
        drive, move = lab.guide.parts[index], lab.guide.parts[index + 1]
        assert move.kind == MOVE and not lab.guide.is_done(lab.ctx, drive, index), "Cindy is far from its start"
        lab.executor.done["B20_J"] = set(move.done_keys)
        assert lab.guide.is_done(lab.ctx, drive, index)
        assert [check.label for check in lab.guide._results(lab.ctx, index)] == ["driven"]

    asyncio.run(look())


def test_back_and_next_show_another_part_and_act_on_nothing(monkeypatch):
    """Back and Next move the part shown, and its selection; they plan, send and mark nothing."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        lab.guide.look(lab.ctx, 2)
        await lab.ticks()
        assert lab.guide.index == 2 and lab.process.selection.movement.id == "B20_J_place_bar"
        lab.guide.look(lab.ctx, -5)
        await lab.ticks()
        assert lab.guide.index == 0
        assert lab.base_planner.requests == [] and lab.executor.requests == []
        assert all(status != DONE for status in lab.run.view.statuses.values())

    asyncio.run(walk())


def test_redo_from_a_marked_action_reopens_every_later_one(monkeypatch):
    """B20_J done and marked, then back to its insert: Redo reopens B20_J, the executor forgets the insert on."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        while lab.guide.part.action == "B20_J":
            part = lab.guide.part
            if part.kind == DRIVE:
                lab.guide.done(lab.ctx)
                lab.ctx.t += 0.5
            elif part.kind == "mark done":
                lab.run.request_mark_done("B20_J")
            else:
                lab.finish(part.label)
            lab.guide.done(lab.ctx)
            await lab.ticks()
        assert lab.run.view.statuses["B20_J"] == DONE
        while lab.guide.part.label != "B20_J_insert: insert":
            lab.guide.look(lab.ctx, -1)
        lab.guide.redo(lab.ctx)
        lab.ctx.t += 0.5
        lab.guide.redo(lab.ctx)
        await lab.ticks()
        assert lab.run.reopened == ["B20_J"]
        assert lab.guide.part.label == "B20_J_insert: insert"
        assert (lab.process.selection.action.id, lab.process.selection.movement.id) == ("B20_J", "B20_J_insert")
        assert ("B20_J", frozenset({(4, 4), (4, -1)})) in lab.executor.forgot
        assert ("B20_R", frozenset()) in lab.executor.forgot, "every later action entirely"

    asyncio.run(walk())


def test_a_part_by_hand_is_done_once_every_box_is_ticked(monkeypatch):
    """Go stays grey, Prepare only zeroes; one Done is refused until every box is ticked, then records it; the servo."""
    lab = Guide(monkeypatch)

    async def walk():
        await to_the_bar_by_hand(lab)
        guide, boxes = lab.guide, lab.guide.kinds[HAND].boxes
        assert [box.label for box in boxes[:3]] == ["Bar placed", "Screws clamped", "Hands clear"]
        assert guide._prepare.label == PREPARE_ZERO and not guide._prepare.disabled
        assert guide._go.disabled and not guide._done_button.disabled
        guide.prepare(lab.ctx)
        guide.done(lab.ctx)
        await lab.ticks()
        assert lab.executor.requests == [], "nothing before every box is ticked"
        assert guide.refusal(lab.ctx.t).label == "done: press again"
        assert "0 of 3 boxes ticked" in guide._guide_line.content
        lab.ctx.t += 10.0
        for box in boxes[:2]:
            box.value = True
        guide.done(lab.ctx)
        await lab.ticks()
        assert lab.executor.requests == [], "one box left"
        lab.ctx.t += 10.0
        boxes[2].value = True
        guide.done(lab.ctx)
        await lab.ticks(15)
        assert len(lab.executor.requests) == 1 and lab.executor.prompt is None
        assert lab.label == "B20_J_transfer: servo"

    asyncio.run(walk())


def test_zero_force_on_placing_the_bar_asks_first_then_zeroes_every_arm(monkeypatch):
    """Grey on the transfer; live on the bar placed by hand; the first press asks, the second zeroes each arm once."""
    lab = Guide(monkeypatch)

    async def walk():
        hand = lab.guide.kinds[HAND]
        await lab.ticks()
        assert hand._zero.disabled, "grey on any other part"
        await to_the_bar_by_hand(lab)
        arms = list(lab.ctx.world.robots[CINDY].arms.values())
        assert not hand._zero.disabled and arms
        hand._press_zero(lab.ctx)
        await lab.ticks()
        assert all(not arm._zero_ft.calls for arm in arms), "the first press only asks"
        assert lab.guide.refusal(lab.ctx.t).label.endswith("press again") and hand._zero.label.endswith("?")
        lab.ctx.t += 0.5
        hand._press_zero(lab.ctx)
        await lab.ticks(10)
        assert all(len(arm._zero_ft.calls) == 1 for arm in arms)
        assert lab.ctx.world.robots[CINDY].lease_slot.lease is None, "the lease is given back"
        (serial, by, action, _movement, clamped), = lab.executor.zeroes
        assert (serial, by, action, clamped) == (CINDY, "guide", "B20_J", False), "the executor zeroes and records it"

    asyncio.run(walk())


def test_prepare_on_placing_the_bar_zeroes_at_once_and_asks_again_once_a_box_is_ticked(monkeypatch):
    """Tools empty: one Prepare zeroes each arm; with a box ticked the first only asks (Prepare?), the second zeroes."""
    lab = Guide(monkeypatch)

    async def walk():
        await to_the_bar_by_hand(lab)
        guide, hand = lab.guide, lab.guide.kinds[HAND]
        arms = list(lab.ctx.world.robots[CINDY].arms.values())
        guide.prepare(lab.ctx)
        await lab.ticks(10)
        assert all(len(arm._zero_ft.calls) == 1 for arm in arms), "one press while no box is ticked"
        assert [(by, clamped) for _serial, by, _action, _movement, clamped in lab.executor.zeroes] == \
            [("guide Prepare", False)]
        assert not lab.executor.requests and guide.owner is None, "nothing else runs"
        hand.boxes[0].value = True
        guide.prepare(lab.ctx)
        await lab.ticks()
        assert all(len(arm._zero_ft.calls) == 1 for arm in arms), "a box ticked: the first press only asks"
        assert "looks clamped" in guide.refusal(lab.ctx.t).detail and guide._prepare.label.endswith("?")
        lab.ctx.t += 0.5
        guide.prepare(lab.ctx)
        await lab.ticks(10)
        assert all(len(arm._zero_ft.calls) == 2 for arm in arms)
        assert lab.executor.zeroes[-1][-1] is True, "recorded as zeroed with the bar looking clamped"

    asyncio.run(walk())


def test_the_process_draws_a_part_going_to_a_goal_at_its_target_every_other_at_its_start(monkeypatch):
    """The drive at its start; the transfer, and the servo after the bar placed by hand, at the target."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        assert lab.guide.part.kind == DRIVE and not lab.process.at_target
        await to_the_bar_by_hand(lab)
        assert not lab.process.at_target, "a part by hand at its start"
        lab.process.at_target = True  # * the operator's Show › Target stays while the part shows
        await lab.ticks()
        assert lab.process.at_target
        lab.process.at_target = False
        lab.guide.kinds[HAND].tick_all()
        lab.guide.done(lab.ctx)
        await lab.ticks(15)
        assert lab.label == "B20_J_transfer: servo" and lab.process.at_target, "the guide asked for the target"
        lab.process.at_target = False  # * the operator's Show › Start: selecting the same part again keeps it
        lab.guide._select(lab.ctx, lab.guide.part)
        assert not lab.process.at_target

    asyncio.run(walk())


def test_god_needs_a_full_simulation_and_auto_on_real_robots_a_second_press(monkeypatch):
    """No simulated relay: God is refused; Auto asks twice; a pick in the process panel ends it."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        assert simulation_problem(lab.ctx) == "no mocap relay runs"
        lab.guide.set_mode(lab.ctx, GOD)
        assert lab.guide.mode == OFF
        lab.guide.set_mode(lab.ctx, AUTO)
        assert lab.guide.mode == OFF
        lab.ctx.t += 0.5
        lab.guide.set_mode(lab.ctx, AUTO)
        assert lab.guide.mode == AUTO
        await lab.ticks()
        assert lab.guide.procedure.prompt.startswith("Drive"), "Auto waits at a real robot's drive"
        lab.process.request_select(lab.process.selection.index + 1)
        await lab.ticks()
        assert lab.guide.mode == OFF

    asyncio.run(walk())


def test_the_gate_counts_every_part_of_every_robot():
    """A simulated relay, bases, arms and tools: open; one real tool closes it."""
    simulated = SimpleNamespace(kind="sim")
    arm = SimpleNamespace(simulation=simulated, config=SimpleNamespace(end_effector_namespace="/a/gripper"))
    robot = SimpleNamespace(base=SimpleNamespace(simulation=simulated), arms={"ur_arm": arm},
                            simulated=SimpleNamespace(get=lambda part: simulated))
    ctx = SimpleNamespace(world=WorldState(mocap_relay=SimpleNamespace(state=SimpleNamespace(simulated=True)),
                                           robots={"a200-0804": robot}))
    assert simulation_problem(ctx) == ""
    robot.simulated = SimpleNamespace(get=lambda part: None)
    assert simulation_problem(ctx) == "a200-0804 ur_arm's tool is real"


async def to_the_bar_by_hand(lab: Guide) -> None:
    """Skip the drive, finish the transfer, Done: the part by hand is current."""
    await lab.ticks()
    lab.guide.done(lab.ctx)
    lab.ctx.t += 0.5
    lab.guide.done(lab.ctx)
    await lab.ticks()
    lab.finish("B20_J_transfer: transfer, empty tools")
    lab.guide.done(lab.ctx)
    await lab.ticks()
    assert lab.guide.part.kind == HAND


async def ask_by_hand(lab: Guide) -> None:
    """Every box ticked, Done: the executor's question is open, not yet answered."""
    lab.guide.kinds[HAND].tick_all()
    lab.guide.done(lab.ctx)
    await lab.ticks(2)
    assert lab.executor.prompt is not None


def test_cancel_at_the_executors_question_answers_it_and_ends_auto(monkeypatch):
    """Cancel while the executor asks: it is told to cancel, and nothing is left asking."""
    lab = Guide(monkeypatch)

    async def walk():
        await to_the_bar_by_hand(lab)
        await ask_by_hand(lab)
        lab.guide.cancel(lab.ctx)
        await lab.ticks()
        assert lab.executor.cancelled == 1 and lab.executor.prompt is None
        assert not lab.guide.procedure.running and lab.guide.part.kind == HAND

    asyncio.run(walk())


def test_redo_is_refused_while_another_part_runs(monkeypatch):
    """The executor asks for the part by hand; Redo on the transfer shown says where it runs and does nothing."""
    lab = Guide(monkeypatch)

    async def walk():
        await to_the_bar_by_hand(lab)
        await ask_by_hand(lab)
        lab.guide.look(lab.ctx, -1)
        lab.guide.redo(lab.ctx)
        assert lab.guide.refusal(lab.ctx.t).label == "redo from here refused"
        assert lab.executor.forgot == []

    asyncio.run(walk())


def test_what_runs_belongs_to_its_part(monkeypatch):
    """The drive waits for Go; shown elsewhere, the guide line names it, and Go there is refused."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        before = lab.bases[CINDY]
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.guide.procedure.prompt and "▶1" in lab.guide._overview.content
        lab.guide.look(lab.ctx, 1)
        await lab.ticks()
        assert "B20_J part 1 waits for Go" in lab.guide._guide_line.content
        lab.guide.press_go(lab.ctx)
        assert lab.guide.refusal(lab.ctx.t).label == "go refused" and lab.bases[CINDY] is before

    asyncio.run(walk())


def test_out_of_order_asks_twice(monkeypatch):
    """The bar by hand shown, the drive and transfer before it not done: the first Done is refused, the second goes."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        lab.guide.look(lab.ctx, 2)
        await lab.ticks()
        assert lab.guide.part.kind == HAND and lab.guide.undone_before(lab.ctx, 2) == [0, 1]
        lab.guide.kinds[HAND].tick_all()
        lab.guide.done(lab.ctx)
        await lab.ticks()
        assert lab.executor.requests == [] and "out of order" in lab.guide.refusal(lab.ctx.t).detail
        assert lab.guide._done_button.label == "Done?"
        lab.ctx.t += 0.5
        lab.guide.done(lab.ctx)
        await lab.ticks(15)
        assert len(lab.executor.requests) == 1

    asyncio.run(walk())


def test_auto_works_on_the_next_part_to_do(monkeypatch):
    """B20_J and B20_R marked: Auto shows B21_J's first part, the next part to do, and waits there at the drive's Go."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        lab.run.request_mark_done("B20_J")
        lab.run.request_mark_done("B20_R")
        await lab.ticks()
        lab.guide.set_mode(lab.ctx, AUTO)
        lab.ctx.t += 0.5
        lab.guide.set_mode(lab.ctx, AUTO)
        await lab.ticks(5)
        assert lab.guide.mode == AUTO and lab.guide.part.action == "B21_J" and lab.guide.part.kind == DRIVE
        assert lab.guide.procedure.prompt.startswith("Drive cindy (0806)")
        assert lab.guide.index == lab.guide.next_to_do(lab.ctx)

    asyncio.run(walk())


def test_a_new_run_forgets_what_the_guide_judged_done(monkeypatch):
    """The drive skipped in one run is to do again in the next."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        lab.run.view.folder = "runs/1"
        await lab.ticks()
        lab.guide.done(lab.ctx)
        lab.ctx.t += 0.5
        lab.guide.done(lab.ctx)
        await lab.ticks()
        assert lab.guide.is_done(lab.ctx, lab.guide.parts[0], 0)
        lab.run.view.folder = "runs/2"
        await lab.ticks()
        assert not lab.guide.is_done(lab.ctx, lab.guide.parts[0], 0)

    asyncio.run(walk())


def test_every_part_of_an_action_the_run_marked_is_done(monkeypatch):
    """A run continued after a restart: B20_J marked, the executor's memory empty; all its parts are done."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        lab.run.request_mark_done("B20_J")
        await lab.ticks()
        parts = [(index, part) for index, part in enumerate(lab.guide.parts) if part.action == "B20_J"]
        assert all(lab.guide.is_done(lab.ctx, part, index) for index, part in parts)
        assert [check.label for check in lab.guide._results(lab.ctx, parts[1][0])] == ["action marked"]

    asyncio.run(walk())


class ArmPlanner:
    """The arm planner: solves any goal, and finds a two-row path to it, or none."""

    #: No search of its own runs: the guide's progress line reads it.
    progress = PlanProgress("fake planner", 15.0)

    def __init__(self, finds: bool, turned: dict[str, float] | None = None, refuses: int = 0, ends: str = "failed",
                 solutions: int = 8):
        """Whether it finds paths, joints its IK turns (radians), how many first goals end and how, IK solutions."""
        self.finds, self.requests, self.solved, self.turned = finds, [], [], turned or {}
        self.refuses, self.ends, self.skips, self.solutions = refuses, ends, [], solutions

    def solve_goals(self, serial, targets, reference=None, skip=0):
        """The reference itself as the goal of every arm, turned where asked, and by 0.1 rad more per skip."""
        self.solved.append((serial, tuple(targets)))
        self.skips.append(skip)
        if skip >= self.solutions:
            return answered((None, "no goal at the live base: no more solutions: 2 of 8 are clear of collisions, "
                                   "all passed over"))
        goal = {name: value + self.turned.get(name, 0.0) + 0.1 * skip for name, value in (reference or {}).items()}
        return answered((goal, f"goal by IK at the live base (ssik, rank {skip + 1} of 8)"))

    def request_plan(self, request):
        """A path from zeros to the goal, or a failed plan."""
        self.requests.append(request)
        if len(self.requests) <= self.refuses:
            return answered(Plan(len(self.requests), request, self.ends, None,
                                 "no plan: the target is past the joint limits: ur_arm_shoulder_lift_joint"))
        if not self.finds:
            return answered(Plan(len(self.requests), request, "failed", None, "no path in 10 s"))
        rows = np.array([(0.0,) * len(request.goals), request.goals])
        # * As the real planner's: its samples and full-speed timing, and its waypoints apart from them.
        path = ArmPath.along([f"j{i}" for i in range(len(request.goals))], rows)
        return answered(Plan(len(self.requests), request, "ready", path, "found"))


def test_a_one_arm_move_is_planned_by_the_arm_planner_and_fails_without_a_path(monkeypatch):
    """Alice's approach: the arm planner's path becomes a route for the executor; no path fails, no motion planner."""
    lab = Guide(monkeypatch, "B21_H_approach")
    lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=True)

    async def plan():
        await lab.ticks()
        part = next(each for each in lab.guide.parts if each.label == "B21_H_approach: approach")
        loaded = lab.run.view.process
        step = loaded.steps[loaded.index_of(part.action, part.step.primary)]
        return await lab.guide._plan_on_arm_planner(lab.ctx, part, "a200-0804", step)

    route, basis, path, warned = asyncio.run(plan())
    assert route.ok and route.planner == "arm_planner.rrt_connect" and not warned
    # * The arm planner's own full-speed timing goes with the route: Exec stretches it, times nothing again.
    rows = route.result.trajectory.positions
    assert route.timing is not None and np.array_equal(route.timing.positions[-1], rows[-1])
    assert len(route.result.trajectory.positions) == 2, "the planner's two waypoints, not its 0.2 s samples"
    assert route.result.trajectory.robot == "robots/alice" and len(route.result.trajectory.joint_names) == 6
    assert (basis.serial, basis.action) == ("a200-0804", "B21_H") and path.duration > 0.0
    assert lab.ctx.plugins["arm_planner"].solved == [("a200-0804", ("ur_arm",))], "the approach's goal: IK at the base"
    held = lab.run.view.process.process.actions["B21_H"].movements[3].start.robots["robots/alice"].joints
    assert route.goal_joints == held, "IK near where the hold grasps: the fake answers its reference"

    lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=False)
    with pytest.raises(RuntimeError, match="no path \\(arm planner\\)"):
        asyncio.run(plan())
    assert len(lab.ctx.plugins["arm_planner"].requests) == 1, "Off: one search, no motion planner after it"
    assert lab.guide._choice.is_open, "the pop-up asks what next"
    lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=False)
    lab.guide.mode = AUTO
    with pytest.raises(RuntimeError, match="no path"):
        asyncio.run(plan())
    assert len(lab.ctx.plugins["arm_planner"].requests) == 3, "Auto searches again before it gives up"
    lab.guide.mode = OFF
    lab.guide.arm_planner_moves = False
    lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=True)
    assert asyncio.run(plan()) is None and lab.ctx.plugins["arm_planner"].requests == [], "the box off"


def _approach(lab):
    """Plan Alice's B21_H approach on the arm planner, shown as the guide's part; (route, basis, path, warned)."""
    async def plan():
        await lab.ticks()
        part = next(each for each in lab.guide.parts if each.label == "B21_H_approach: approach")
        if lab.guide.part is not part:
            lab.guide._show(lab.ctx, lab.guide.parts.index(part), select=False)
        loaded = lab.run.view.process
        step = loaded.steps[loaded.index_of(part.action, part.step.primary)]
        return await lab.guide._plan_on_arm_planner(lab.ctx, part, "a200-0804", step)

    return asyncio.run(plan())


def test_an_approach_refused_asks_and_next_plans_the_next_ik_solution_slower(monkeypatch):
    """Alice's approach past the limits at IK solution 1: the pop-up; Next prepares solution 2, slower, warning."""
    lab = Guide(monkeypatch, "B21_H_approach")
    planner = lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=True, refuses=1)
    prepared = []
    monkeypatch.setattr(lab.guide, "prepare", lambda ctx: prepared.append(lab.guide.part))
    with pytest.raises(RuntimeError, match="past the joint limits"):
        _approach(lab)
    choice = lab.guide._choice
    assert choice.is_open and "IK solution 1 (the one nearest the process's joints) failed" in \
        choice._popup._text.content
    part = lab.guide._ik_failed
    lab.guide.next_ik_solution(lab.ctx)
    assert prepared == [part] and not choice.is_open, "Next prepares the part again"
    route, _basis, path, warned = _approach(lab)
    assert planner.skips == [0, 1] and route.ok and warned
    warning, = route.warnings
    assert "IK solution 2" in warning and "Play the preview" in warning
    slower = FALLBACK_SLOWDOWN * DEFAULT_TRAJ_TIME[Routine.SUPPORT_APPROACH]
    assert lab.guide.traj_time == slower and path.duration == pytest.approx(slower)
    assert "IK solution 2" in lab.guide.goal_text


def test_an_approach_without_solutions_left_greys_next_and_a_cancel_asks_nothing(monkeypatch):
    """IK has no third solution: Next greyed, Move the grasp says where in the notes; a cancelled search: no pop-up."""
    lab = Guide(monkeypatch, "B21_H_approach")
    lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=True, solutions=2)
    asyncio.run(lab.ticks())
    part = next(each for each in lab.guide.parts if each.label == "B21_H_approach: approach")
    lab.guide._ik_skip = (part, 2)
    with pytest.raises(RuntimeError, match="no more solutions"):
        _approach(lab)
    assert lab.guide._choice.is_open and lab.guide._choice.buttons[NEXT_SOLUTION].disabled
    lab.guide.move_grasp()
    assert not lab.guide._choice.is_open and "Slide mm" in lab.guide._notes_html(lab.ctx, lab.ctx.now())
    lab.guide._ik_skip = (None, 0)
    lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=True, refuses=1, ends="cancelled")
    with pytest.raises(RuntimeError, match="no path"):
        _approach(lab)
    assert not lab.guide._choice.is_open, "a search cancelled asks nothing"


def test_motion_time_times_the_plan_waiting_for_go_again(monkeypatch):
    """While Go waits, a new Motion time re-times the preview and the question; the slider greys only while moving."""
    lab = Guide(monkeypatch, "B21_H_approach")
    lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=True)
    route, _basis, path, _warned = _approach(lab)
    part = lab.guide.part
    lab.guide._waiting = (part, route, lambda timed: f"Run: {timed.duration:.1f} s")
    lab.guide.procedure.preview_path = path
    lab.guide.set_traj_time(40.0)
    assert lab.guide.procedure.preview_path.duration == pytest.approx(40.0)
    assert lab.guide.procedure.prompt == "Run: 40.0 s" and lab.guide.traj_time == 40.0
    kind = lab.guide.kinds[MOVE]
    kind.show(lab.ctx, part)
    assert not kind._time.disabled, "changeable while the plan waits for Go"
    lab.guide.moving = part
    kind.show(lab.ctx, part)
    assert kind._time.disabled, "greyed while the move runs"


def test_a_motion_time_never_carries_over_to_the_next_part(monkeypatch):
    """A transfer slowed to 40 s: the insert, the retreat and the next transfer take their own default again."""
    lab = Guide(monkeypatch, "B21_J_transfer")
    assert DEFAULT_TRAJ_TIME[Routine.INSERT] == DEFAULT_TRAJ_TIME[Routine.RETREAT_LINEAR] == 5.0

    async def walk():
        await lab.ticks()
        guide, parts = lab.guide, lab.guide.parts
        for part in parts:
            if any(plan.kind in MOTION_KINDS for plan in part.plans):
                assert part.routine in DEFAULT_TRAJ_TIME, f"{part.label}: no default of its own"
        transfer, insert, retreat = (next(each for each in parts if each.action == action and each.kind == kind)
                                     for action, kind in (("B21_J", MOVE), ("B21_J", INSERT), ("B21_R", RETREAT)))
        guide._show(lab.ctx, parts.index(transfer), select=False)
        guide.set_traj_time(40.0)
        await lab.ticks()
        assert guide.traj_time == 40.0, "the operator's, kept while the part is shown"
        guide._show(lab.ctx, parts.index(insert), select=False)
        assert guide.traj_time == 5.0
        guide._show(lab.ctx, parts.index(transfer), select=False)
        assert guide.traj_time == 10.0
        # * Next while the transfer runs, as after Go: its slider greyed there, the transfer's time kept to its end.
        started, go_on = [], asyncio.Event()

        async def run_part(_ctx, part, _index, _rehearse):
            started.append((part, guide.traj_time))
            await go_on.wait()

        monkeypatch.setattr(guide, "_run_part", run_part)
        guide.set_traj_time(40.0)
        guide._start(lab.ctx, transfer)
        await lab.ticks()
        home = next(each for each in parts if each.action == "B21_R" and each.kind == MOVE)
        for shown in (home, insert):
            guide._show(lab.ctx, parts.index(shown), select=False)
            await lab.ticks()
            assert guide.traj_time == 40.0
        guide.kinds[MOVE].show(lab.ctx, home)
        assert guide.kinds[MOVE]._time.disabled and guide.kinds[MOVE]._time.value == 10.0
        go_on.set()
        await lab.ticks()
        assert guide.owner is None and guide.traj_time == 5.0, "the insert, shown since, has its own again"
        # * One waiting for Go is replaced by the part shown, with that part's time.
        guide._start(lab.ctx, retreat)
        await lab.ticks()
        assert started == [(transfer, 40.0), (retreat, 5.0)]

    asyncio.run(walk())


def test_a_transfer_that_finds_no_path_plans_the_same_goal_again_in_auto_only(monkeypatch):
    """Cindy's transfer without a path: Off one search, Auto three, all to the nearest IK solution."""
    lab = Guide(monkeypatch, "B21_J_transfer")

    async def plan():
        await lab.ticks()
        part = next(each for each in lab.guide.parts if each.movement == "B21_J_transfer" and each.kind != DRIVE)
        loaded = lab.run.view.process
        step = loaded.steps[loaded.index_of(part.action, part.step.primary)]
        return await lab.guide._plan_on_arm_planner(lab.ctx, part, "a200-0806", step)

    for mode, searches in ((OFF, 1), (AUTO, AUTO_PLAN_TRIES)):
        lab.guide.mode = mode
        planner = lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=False)
        with pytest.raises(RuntimeError, match="no path \\(arm planner\\): no path in 10 s"):
            asyncio.run(plan())
        assert planner.skips == [0] and len(planner.requests) == searches
        assert len({request.goals for request in planner.requests}) == 1


def test_a_transfer_without_a_path_tries_a_long_turn_the_other_way_round(monkeypatch):
    """Cindy's transfer, a pan 170° from its goal: Auto's second search goes -190° to it, the third as the first."""
    pan = "right_ur_arm_shoulder_pan_joint"
    names = [name for arm in ("left_ur_arm", "right_ur_arm") for name in arm_joint_names(arm)]

    def pans(turned: float) -> tuple[list[float], float]:
        """The pan's goal in each search Auto asks for when IK turns it by `turned`, and the pan now."""
        lab = Guide(monkeypatch, "B21_J_transfer")
        lab.guide.mode = AUTO
        planner = lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=False, turned={pan: turned})

        async def plan():
            await lab.ticks()
            part = next(each for each in lab.guide.parts if each.movement == "B21_J_transfer" and each.kind != DRIVE)
            loaded = lab.run.view.process
            step = loaded.steps[loaded.index_of(part.action, part.step.primary)]
            return await lab.guide._plan_on_arm_planner(lab.ctx, part, "a200-0806", step)

        with pytest.raises(RuntimeError, match="no path"):
            asyncio.run(plan())
        now = lab.ctx.scene.snapshot.robots[robot_id("a200-0806")].joints[pan]
        return [request.goals[names.index(pan)] for request in planner.requests], now

    # * First where the goal has the pan; then IK answers it 170° from the arm now, on the side with room for both.
    (authored, *_), now = pans(0.0)
    long_turn = np.radians(170.0) * (1.0 if now > 0.0 else -1.0)
    goals, _ = pans(now + long_turn - authored)
    other = now + long_turn - np.sign(long_turn) * 2 * np.pi
    assert goals == pytest.approx([now + long_turn, other, now + long_turn])


def test_a_transfer_goal_turns_each_joint_to_the_value_nearest_the_arms_now(monkeypatch):
    """Cindy's B21_J transfer, IK a whole turn off on one wrist: the search gets it a turn back, as motion planner."""
    wrist = "left_ur_arm_wrist_3_joint"
    lab = Guide(monkeypatch, "B21_J_transfer")
    planner = lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=True, turned={wrist: 2 * np.pi})

    async def plan():
        await lab.ticks()
        part = next(each for each in lab.guide.parts if each.movement == "B21_J_transfer" and each.kind != DRIVE)
        loaded = lab.run.view.process
        step = loaded.steps[loaded.index_of(part.action, part.step.primary)]
        return await lab.guide._plan_on_arm_planner(lab.ctx, part, "a200-0806", step)

    asyncio.run(plan())
    request, = planner.requests
    names = [*arm_joint_names(request.arm), *(name for arm, _goal in request.also for name in arm_joint_names(arm))]
    goal = dict(zip(names, request.goals))
    now = lab.ctx.scene.snapshot.robots[robot_id("a200-0806")].joints
    assert planner.solved == [("a200-0806", ("left_ur_arm", "right_ur_arm"))], "a transfer's goal: IK at the base"
    assert abs(goal[wrist] - now[wrist]) <= np.pi, "the turn nearest the arm now, not the one IK answered"


def test_the_needs_line_names_the_planner_and_turns_amber_on_a_fallback(monkeypatch):
    """A drive says base planner, a free move arm planner, then motion planner in amber once that planned it."""
    lab = Guide(monkeypatch, "B21_H_approach")
    asyncio.run(lab.ticks())
    approach = next(each for each in lab.guide.parts if each.label == "B21_H_approach: approach")
    drive = next(each for each in lab.guide.parts if each.kind == DRIVE)
    assert lab.guide._planner_check(drive).label == "base planner"
    assert (lab.guide._planner_check(approach).label, lab.guide._planner_check(approach).level) == ("arm planner", INFO)
    lab.guide._planned = (approach, "motion planner")
    assert (lab.guide._planner_check(approach).label, lab.guide._planner_check(approach).level) == ("motion planner",
                                                                                                    WARN)
    lab.guide.arm_planner_moves = False
    assert (lab.guide._planner_check(approach).label, lab.guide._planner_check(approach).level) == ("motion planner",
                                                                                                    INFO)


def test_done_goes_on_past_parts_done_already_and_next_steps_one(monkeypatch):
    """By hand and the servo ran from the Assembly tab: Done on the transfer shows the insert; Back shows the servo."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        for part in lab.guide.parts:
            if part.label in ("B20_J_place_bar: by hand", "B20_J_transfer: servo"):
                lab.executor.done.setdefault(part.action, set()).update(part.done_keys)
        lab.guide.done(lab.ctx)
        lab.ctx.t += 0.5
        lab.guide.done(lab.ctx)
        await lab.ticks()
        assert lab.label == "B20_J_transfer: transfer, empty tools"
        lab.finish("B20_J_transfer: transfer, empty tools")
        lab.guide.done(lab.ctx)
        await lab.ticks()
        assert lab.label == "B20_J_insert: insert"
        assert any("B20_J_place_bar: by hand, B20_J_transfer: servo done already" in line
                   for line in lab.ctx.lines("info"))
        lab.guide.look(lab.ctx, -1)
        assert lab.label == "B20_J_transfer: servo"

    asyncio.run(walk())


def test_redo_unticks_the_boxes_of_a_part_by_hand(monkeypatch):
    """Two boxes ticked, then Redo from the transfer: the part by hand shows its boxes unticked again."""
    lab = Guide(monkeypatch)

    async def walk():
        await to_the_bar_by_hand(lab)
        boxes = lab.guide.kinds[HAND].boxes
        boxes[0].value = boxes[1].value = True
        await lab.ticks()
        lab.guide.look(lab.ctx, -1)
        assert lab.label == "B20_J_transfer: transfer, empty tools"
        lab.guide.redo(lab.ctx)
        lab.ctx.t += 0.5
        lab.guide.redo(lab.ctx)
        await lab.ticks()
        assert not lab.guide.is_done(lab.ctx, lab.guide.part, lab.guide.index)
        lab.guide.look(lab.ctx, 1)
        await lab.ticks()
        assert lab.guide.part.kind == HAND and lab.guide.kinds[HAND].count == (0, 3)

    asyncio.run(walk())


def test_redo_makes_a_park_standing_at_its_end_to_do_until_its_robot_left_and_came_back(monkeypatch):
    """Belle parked already: done. Redo from Alice's park: Belle's park is to do though she stands parked.

    Once she drove off and back it counts again.
    """
    lab = Guide(monkeypatch, "B25_J_transfer")
    lab.guide.park_idle = True
    belle = robot_config("a200-0805")
    x, y, yaw = belle.park_pose
    parked = Pose((x, y, 0.0), (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)))
    lab.bases["a200-0805"] = parked
    lab.belle.arms["ur_arm"].state.joint_positions.update(
        {f"ur_arm_{name}": float(value) for name, value in zip(UR_JOINT_NAMES, belle.arms[0].stow_joints)})

    async def walk():
        await lab.ticks()
        assert (lab.guide.part.kind, lab.guide.part.robot) == (PARK, "a200-0804")
        index = lab.guide.index + 1
        belle_part = lab.guide.parts[index]
        assert belle_part.robot == "a200-0805" and lab.guide.is_done(lab.ctx, belle_part, index)
        lab.guide.redo(lab.ctx)
        lab.ctx.t += 0.5
        lab.guide.redo(lab.ctx)
        await lab.ticks()
        assert not lab.guide.is_done(lab.ctx, belle_part, index), "redone, though she stands parked"
        live = guide_module.is_live
        monkeypatch.setattr(guide_module, "is_live", lambda robot, now: False)
        await lab.ticks()
        monkeypatch.setattr(guide_module, "is_live", live)
        await lab.ticks()
        assert not lab.guide.is_done(lab.ctx, belle_part, index), "a reading not live says nothing about where she is"
        lab.bases["a200-0805"] = Pose((x + 1.0, y, 0.0), parked.orientation)
        await lab.ticks()
        lab.bases["a200-0805"] = parked
        await lab.ticks()
        assert lab.guide.is_done(lab.ctx, belle_part, index), "parked again after the redo"

    asyncio.run(walk())


def test_done_accepts_a_redone_park_standing_at_its_end_without_a_skip(monkeypatch):
    """Belle parked, her park redone: one Done leaves it done, not skipped, with no "not parked" warning."""
    lab = Guide(monkeypatch, "B25_J_transfer")
    lab.guide.park_idle = True
    belle = robot_config("a200-0805")
    x, y, yaw = belle.park_pose
    lab.bases["a200-0805"] = Pose((x, y, 0.0), (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)))
    lab.belle.arms["ur_arm"].state.joint_positions.update(
        {f"ur_arm_{name}": float(value) for name, value in zip(UR_JOINT_NAMES, belle.arms[0].stow_joints)})

    async def walk():
        await lab.ticks()
        index = lab.guide.index + 1
        lab.guide.look(lab.ctx, 1)
        lab.guide.redo(lab.ctx)
        lab.ctx.t += 0.5
        lab.guide.redo(lab.ctx)
        await lab.ticks()
        assert lab.guide.index == index and not lab.guide.is_done(lab.ctx, lab.guide.part, index)
        lab.guide.done(lab.ctx)
        await lab.ticks()
        assert lab.guide.is_done(lab.ctx, lab.guide.parts[index], index) and index not in lab.guide._skipped
        assert not any("is not parked" in line for line in lab.ctx.lines("warn"))

    asyncio.run(walk())


def test_redo_on_a_part_by_hand_with_boxes_ticked_unticks_them(monkeypatch):
    """Nothing done from the part by hand on, two boxes ticked: Redo is allowed and unticks them."""
    lab = Guide(monkeypatch)

    async def walk():
        await to_the_bar_by_hand(lab)
        boxes = lab.guide.kinds[HAND].boxes
        assert lab.guide._cannot(lab.ctx, REDO)
        boxes[0].value = boxes[1].value = True
        assert not lab.guide._cannot(lab.ctx, REDO)
        lab.guide.redo(lab.ctx)
        lab.ctx.t += 0.5
        lab.guide.redo(lab.ctx)
        await lab.ticks()
        assert lab.guide.part.kind == HAND and lab.guide.kinds[HAND].count == (0, 3)

    asyncio.run(walk())


def test_redo_only_with_a_done_part_from_there_on(monkeypatch):
    """Nothing done from the part shown on: nothing to redo; B20_J marked, Redo on its first part reopens it."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        assert lab.guide._cannot(lab.ctx, REDO) == "nothing from this part on is done: nothing to redo"
        lab.run.request_mark_done("B20_J")
        await lab.ticks()
        lab.guide.look(lab.ctx, -lab.guide.index)
        assert lab.guide.index == 0 and not lab.guide._cannot(lab.ctx, REDO)
        lab.guide.redo(lab.ctx)
        lab.ctx.t += 0.5
        lab.guide.redo(lab.ctx)
        await lab.ticks()
        assert lab.run.reopened == ["B20_J"] and lab.guide.index == 0
        assert not lab.guide.is_done(lab.ctx, lab.guide.part, 0)

    asyncio.run(walk())


def test_both_arms_go_home_in_one_arm_planner_search(monkeypatch):
    """Cindy's B20_R way home: one request for both arms, their goals from the design, one route of twelve joints."""
    lab = Guide(monkeypatch, "B20_R_home")
    planner = lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=True)

    async def plan():
        await lab.ticks()
        part = next(each for each in lab.guide.parts if each.label == "B20_R_home: home")
        loaded = lab.run.view.process
        step = loaded.steps[loaded.index_of(part.action, part.step.primary)]
        return await lab.guide._plan_on_arm_planner(lab.ctx, part, "a200-0806", step)

    route, _basis, _path, _warned = asyncio.run(plan())
    request, = planner.requests
    assert (request.arm, [arm for arm, _goal in request.also]) == ("left_ur_arm", ["right_ur_arm"])
    assert len(request.goals) == 12 and planner.solved == [], "home is a joint goal: no IK"
    assert len(route.result.trajectory.joint_names) == 12 and route.planner == "arm_planner.rrt_connect"


def test_a_way_home_without_a_path_tries_the_long_turn_the_other_way_round_on_the_next_prepare(monkeypatch):
    """Cindy's B20_R way home, her left pan 186° from it: in Mode Off the second Prepare searches a whole turn off."""
    pan = "left_ur_arm_shoulder_pan_joint"

    def lab_at(finds: bool, from_home: float | None = None):
        """A guide at the way home and its planning call; Cindy's left pan `from_home` radians from the goal's."""
        lab = Guide(monkeypatch, "B20_R_home")
        planner = lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=finds)

        async def plan():
            await lab.ticks()
            part = next(each for each in lab.guide.parts if each.label == "B20_R_home: home")
            loaded = lab.run.view.process
            step = loaded.steps[loaded.index_of(part.action, part.step.primary)]
            if from_home is not None:
                lab.ctx.scene.snapshot.robots[robot_id("a200-0806")].joints[pan] = home + from_home
            return await lab.guide._plan_on_arm_planner(lab.ctx, part, "a200-0806", step)

        return planner, plan

    home = 0.0
    planner, plan = lab_at(finds=True)
    asyncio.run(plan())
    home = planner.requests[0].goals[0]
    planner, plan = lab_at(finds=False, from_home=np.radians(186.0))
    for _press in range(3):
        with pytest.raises(RuntimeError, match="no path"):
            asyncio.run(plan())
    planner.finds = True
    route, _basis, _path, _warned = asyncio.run(plan())
    pans = [request.goals[0] for request in planner.requests]
    assert pans == pytest.approx([home, home + 2 * np.pi, home, home + 2 * np.pi]), "the left arm's pan is first"
    assert route.goal_joints[pan] == pytest.approx(home + 2 * np.pi), "the route ends where it was planned to"
    # * A path found starts over: the next plan goes to the process's joints first.
    asyncio.run(plan())
    assert planner.requests[-1].goals[0] == pytest.approx(home)


def test_the_arm_planner_waits_until_the_live_scene_shows_the_part(monkeypatch):
    """The live scene still shows the retreat (its bars, its contacts): nothing is planned until it shows the home."""
    lab = Guide(monkeypatch, "B20_R_home")
    planner = lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=True)

    async def plan():
        await lab.ticks()
        part = next(each for each in lab.guide.parts if each.label == "B20_R_home: home")
        lab.process.scene_shows = ("B20_R", "B20_R_retreat")
        task = asyncio.ensure_future(lab.guide._plan(lab.ctx, part, "a200-0806"))
        await lab.ticks(3)
        assert planner.requests == planner.solved == [] and not task.done(), "not in the retreat's scene"
        lab.process.scene_shows = None
        await lab.ticks(3)
        assert planner.requests == planner.solved == [], "not while the bodies swap"
        lab.process.scene_shows = ("B20_R", "B20_R_home")
        return await task

    route, _basis, _path, _warned = asyncio.run(plan())
    assert route.ok and len(planner.requests) == 1


def test_a_plan_is_refused_when_the_live_scene_changes_meanwhile(monkeypatch):
    """Another movement selected while the arm planner works: its path was planned among the wrong bars, never used."""
    lab = Guide(monkeypatch, "B20_R_home")
    planner = lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=True)
    asked = planner.request_plan

    async def meanwhile(request):
        lab.process.scene_shows = ("B20_R", "B20_R_retreat")
        return await asked(request)

    planner.request_plan = meanwhile

    async def plan():
        await lab.ticks()
        part = next(each for each in lab.guide.parts if each.label == "B20_R_home: home")
        await lab.guide._plan(lab.ctx, part, "a200-0806")

    with pytest.raises(SceneNotShown, match="changed while B20_R_home was planned"):
        asyncio.run(plan())


class StowPlanner:
    """Plans at once; its commit puts the arms on their goals."""

    #: No search of its own runs: the guide's progress line reads it.
    progress = PlanProgress("fake planner", 15.0)

    def __init__(self, robots):
        """No plan yet."""
        self.robots, self.plan, self.requests = robots, None, []

    def request_plan(self, request):
        """A path that stands at the goal."""
        self.requests.append(request)
        goal = np.asarray(request.goals, dtype=float)
        self.plan = Plan(2, request, "ready", TimedPath(np.array([0.0, 2.0]), np.array([goal, goal])), "found")
        return answered(self.plan)

    def commit(self, plan_id, unknown_robots=(), clearance=True):
        """Put each planned arm on its goal."""
        request = self.plan.request
        for arm, goal in zip(request.arms, np.reshape(request.goals, (-1, 6))):
            state = self.robots[request.serial].arms[arm].state
            state.joint_positions.update({f"{arm}_{name}": float(value) for name, value in zip(UR_JOINT_NAMES, goal)})
        return answered((True, "sent"))

    def cancel_commit(self, serial=None):
        """Nothing runs."""
        return False


def test_park_stows_the_arm_then_drives_and_a_parked_robot_has_nothing_to_do(monkeypatch):
    """A park part stows its robot's arms, then drives it to its parked pose; one parked already is done.

    B25_J parks Alice, then Belle: Prepare plans the stow, Go stows, the drive's Go parks. Belle, parked already, is
    done without moving, and the next part is Cindy's drive.
    """
    lab = Guide(monkeypatch, "B25_J_transfer")
    lab.guide.park_idle = True
    planner = lab.ctx.plugins["arm_planner"] = StowPlanner(lab.robots)
    # * Alice's arm out of its stow, Belle parked and stowed already.
    lab.alice.arms["ur_arm"].state.joint_positions["ur_arm_shoulder_pan_joint"] = 0.5
    belle = robot_config("a200-0805")
    x, y, yaw = belle.park_pose
    lab.bases["a200-0805"] = Pose((x, y, 0.0), (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)))
    lab.belle.arms["ur_arm"].state.joint_positions.update(
        {f"ur_arm_{name}": float(value) for name, value in zip(UR_JOINT_NAMES, belle.arms[0].stow_joints)})

    async def walk():
        await lab.ticks()
        assert (lab.guide.part.kind, lab.guide.part.robot) == (PARK, "a200-0804")
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.guide.procedure.prompt.startswith("Stow alice (0804)'s arms")
        lab.guide.press_go(lab.ctx)
        await lab.ticks()
        assert lab.guide.procedure.prompt.startswith("Drive alice (0804), park alice (0804)")
        lab.guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert lab.guide.procedure.outcome.label == "done"
        assert lab.guide.at_end(lab.ctx, lab.guide.part)
        belle_part = lab.guide.parts[lab.guide.index + 1]
        assert belle_part.robot == "a200-0805" and lab.guide.is_done(lab.ctx, belle_part, lab.guide.index + 1)
        lab.guide.done(lab.ctx)
        await lab.ticks()
        return lab.guide.next_to_do(lab.ctx, lab.guide.index)

    following = asyncio.run(walk())
    assert [request.serial for request in planner.requests] == ["a200-0804"]
    assert lab.base_planner.requests[0].goal == tuple(robot_config("a200-0804").park_pose)
    assert lab.guide.parts[following].kind == DRIVE and lab.guide.parts[following].robot == ""


class ArmByArm(StowPlanner):
    """Finds no path for both arms together; for one arm alone it fails as often as `blocked` says, then finds one."""

    def __init__(self, robots, blocked=None):
        """No plan yet; arm -> how many searches for it alone find no path."""
        super().__init__(robots)
        self.blocked = dict(blocked or {})

    def request_plan(self, request):
        """No path for both arms, nor for an arm still blocked; else a path that stands at the goal."""
        if request.also or self.blocked.get(request.arm, 0) > 0:
            if not request.also:
                self.blocked[request.arm] -= 1
            self.requests.append(request)
            return answered(Plan(1, request, "failed", None, "no path in 60 s"))
        return super().request_plan(request)


@pytest.mark.safety
@pytest.mark.parametrize("blocked, order, failure", [
    ({}, ["left_ur_arm", "right_ur_arm"], ""),
    ({"left_ur_arm": 1}, ["right_ur_arm", "left_ur_arm"], ""),
    ({"left_ur_arm": 2}, ["right_ur_arm"], "right_ur_arm went home alone, then left_ur_arm found no path"),
    ({"left_ur_arm": 1, "right_ur_arm": 1}, [], "nor for either alone: left_ur_arm: no path in 60 s; right_ur_arm"),
])
def test_a_way_home_without_a_path_for_both_arms_goes_home_one_arm_at_a_time(monkeypatch, blocked, order, failure):
    """Cindy's B20_R way home, Off: once every way found no path, one arm goes home alone, then the other.

    The left arm first; the right first when the left finds no path alone; a failure names the arm without a path.
    """
    lab = Guide(monkeypatch, "B20_R_home")
    planner = lab.ctx.plugins["arm_planner"] = ArmByArm(lab.robots, blocked)
    cindy = robot_id("a200-0806")

    async def walk():
        await lab.ticks()
        guide = lab.guide
        assert guide.part.label == "B20_R_home: home"
        index = guide.index
        guide._done.update(range(guide._action_span("B20_R")[0], index))  # * in order: Go needs one press
        home = guide._authored_goal(lab.ctx, guide.part)
        for press in range(guide_module.AUTO_PLAN_TRIES - 1):
            guide.prepare(lab.ctx)
            await lab.ticks()
            assert "no path (arm planner)" in guide.procedure.outcome.detail, "Off: one way per Prepare"
        guide.prepare(lab.ctx)
        await lab.ticks()
        for arm in order:
            assert guide.procedure.prompt.startswith(f"Run B20_R_home: home, {arm} alone")
            lab.guide.press_go(lab.ctx)
            await lab.ticks(5)
            joints = lab.ctx.scene.snapshot.robots[cindy].joints
            assert all(joints[name] == pytest.approx(home[name]) for name in arm_joint_names(arm)), f"{arm} home"
        if failure:
            outcome = guide.procedure.outcome
            assert outcome.level == BAD and failure in outcome.detail and not guide.is_done(lab.ctx, guide.part, index)
            return
        assert guide.procedure.outcome.label == "done" and guide.is_done(lab.ctx, guide.part, index)
        assert guide.goal_text == f"goal: home one arm at a time, {order[0]} first, then {order[1]}"
        assert any(f"went home one arm at a time, {order[0]} first" in line for line in lab.ctx.lines("info"))
        assert not guide._no_path, "a path found starts over"

    asyncio.run(walk())
    together = [request for request in planner.requests if request.also]
    assert len(together) == guide_module.AUTO_PLAN_TRIES, "both arms first, every way"


class NoStow(StowPlanner):
    """Finds no stow path."""

    def request_plan(self, request):
        """A failed plan."""
        self.requests.append(request)
        return answered(Plan(2, request, "failed", None, "no path in 10 s"))


def test_a_park_that_fails_warns_and_holds_nothing_back(monkeypatch):
    """A park that fails warns and is left, one Done leaves another, and the drive after them goes on its first Go.

    Alice's stow finds no path: "not parked"; Belle's park is left by one Done; then Cindy's drive.
    """
    lab = Guide(monkeypatch, "B25_J_transfer")
    lab.guide.park_idle = True
    lab.ctx.plugins["arm_planner"] = NoStow(lab.robots)
    lab.alice.arms["ur_arm"].state.joint_positions["ur_arm_shoulder_pan_joint"] = 0.5

    async def walk():
        await lab.ticks()
        alice = lab.guide.index
        assert (lab.guide.part.kind, lab.guide.part.robot) == (PARK, "a200-0804")
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.guide.procedure.outcome.label == "not parked" and lab.guide.is_done(lab.ctx, lab.guide.part, alice)
        assert lab.guide._state(lab.ctx, alice).label == "not parked"
        assert any("not parked (no stow path" in line for line in lab.ctx.lines("warn"))
        lab.guide.done(lab.ctx)
        await lab.ticks()
        assert (lab.guide.part.kind, lab.guide.part.robot) == (PARK, "a200-0805")
        lab.guide.done(lab.ctx)
        await lab.ticks()
        assert lab.guide._results(lab.ctx, alice + 1)[0].label == "skipped"
        assert lab.guide.part.kind == DRIVE and lab.guide.part.robot == ""
        assert lab.guide.undone_before(lab.ctx, lab.guide.index) == []
        needs = {check.label: check for check in lab.guide._needs(lab.ctx, lab.guide.index)}
        assert "not parked" not in needs, "both parks were left: nothing left to do there"
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        lab.guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert lab.guide.procedure.outcome.label == "done"

    asyncio.run(walk())


def test_no_goal_at_the_live_base_flags_the_drive_before_and_it_drives_again(monkeypatch):
    """The transfer finds no goal where Cindy's drive ended: the drive is flagged not good, and Prepare drives again.

    The base stands at its goal, so without the flag the drive would have nothing to do.
    """
    lab = Guide(monkeypatch)
    lab.guide.arm_planner_moves = False
    lab.ctx.plugins["motion_planner"] = idle_motion_planner(request_ik=lambda request: answered(
        GoalCheck("B20_J_transfer", None, False, "left_ur_arm: ssik finds no solution")))

    async def walk():
        await lab.ticks()
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        lab.guide.press_go(lab.ctx)
        await lab.ticks(5)
        lab.guide.done(lab.ctx)
        await lab.ticks()
        assert lab.guide.part.kind == MOVE
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        outcome = lab.guide.procedure.outcome
        assert outcome.level == BAD and "no goal at the live base" in outcome.detail and "flagged" in outcome.detail
        assert lab.guide._state(lab.ctx, 0).label == "not good"
        assert not lab.guide.is_done(lab.ctx, lab.guide.parts[0], 0)
        assert lab.guide.next_to_do(lab.ctx) == 0
        lab.guide.look(lab.ctx, -1)
        assert lab.guide.at_end(lab.ctx, lab.guide.part)
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert len(lab.base_planner.requests) == 2 and lab.guide.procedure.prompt.startswith("Drive cindy (0806)")
        lab.guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert lab.guide.is_done(lab.ctx, lab.guide.part, 0) and 0 not in lab.guide._flagged

    asyncio.run(walk())


def test_a_part_by_hand_does_not_wait_for_every_robot_to_stand_still(monkeypatch):
    """Another robot counts as moving for good (its link dropped): the part by hand is sent at once all the same."""
    lab = Guide(monkeypatch)

    async def walk():
        await to_the_bar_by_hand(lab)
        monkeypatch.setattr(guide_module, "moving_reason", lambda *_args, **_kwargs: "can't tell whether 0805 moves")
        lab.guide.kinds[HAND].tick_all()
        lab.guide.done(lab.ctx)
        await lab.ticks(2)
        assert len(lab.executor.requests) == 1 and lab.executor.prompt is not None
        assert lab.guide.procedure.doing != "waiting for every robot to stand still"

    asyncio.run(walk())


def test_done_twice_confirms_a_part_by_hand_with_its_boxes_unticked(monkeypatch):
    """Trust me: the second Done ticks every box, warns and records the part."""
    lab = Guide(monkeypatch)

    async def walk():
        await to_the_bar_by_hand(lab)
        lab.guide.done(lab.ctx)
        await lab.ticks()
        assert lab.executor.requests == [] and lab.guide._done_button.label == "Done?"
        lab.ctx.t += 0.5
        lab.guide.done(lab.ctx)
        await lab.ticks(15)
        assert len(lab.executor.requests) == 1 and lab.label == "B20_J_transfer: servo"
        assert any("Done anyway (only 0 of 3 boxes ticked" in line for line in lab.ctx.lines("warn"))

    asyncio.run(walk())


def test_prepare_twice_does_a_done_drive_again_and_keeps_later_parts(monkeypatch):
    """A done drive: one Prepare is refused, the second plans the drive again though the base stands at its goal."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        lab.guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert lab.guide.is_done(lab.ctx, lab.guide.part, 0) and len(lab.base_planner.requests) == 1
        lab.ctx.t += 10.0
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert len(lab.base_planner.requests) == 1 and "press Prepare again" in lab.guide.refusal(lab.ctx.t).detail
        assert lab.guide._prepare.label == "Prepare?"
        lab.ctx.t += 0.5
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert len(lab.base_planner.requests) == 2 and lab.guide.procedure.prompt.startswith("Drive cindy (0806)")
        lab.guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert lab.guide.is_done(lab.ctx, lab.guide.part, 0)

    asyncio.run(walk())


def test_done_twice_marks_an_action_whose_robot_is_not_live(monkeypatch):
    """Cindy not live: one Done on Mark done is refused, the second asks the run twice (it assumes the export's end)."""
    lab = Guide(monkeypatch)
    monkeypatch.setattr(guide_module, "is_live", lambda robot, now: False)

    async def walk():
        await lab.ticks()
        mark = next(index for index, part in enumerate(lab.guide.parts) if part.kind == MARK)
        lab.guide._show(lab.ctx, mark)
        lab.guide.done(lab.ctx)
        await lab.ticks()
        assert lab.run.marked == [] and "cindy (0806) is not live" in lab.guide.refusal(lab.ctx.t).detail
        lab.ctx.t += 0.5
        lab.guide.done(lab.ctx)
        await lab.ticks(5)
        action = lab.guide.parts[mark].action
        assert lab.run.marked == [action, action] and lab.run.view.statuses[action] == DONE

    asyncio.run(walk())


# --- --- --- --- --- review fixes (6 Nov): what is checked, and what the operator sees --- --- --- --- ---


def guide_events(lab: Guide) -> list[dict]:
    """The guide's events in the run, their data."""
    return [fields["data"] for event, fields in lab.run.records if event == "guide"]


async def auto_on_real_robots(lab: Guide) -> None:
    """Auto on real robots: two presses."""
    lab.guide.set_mode(lab.ctx, AUTO)
    assert lab.guide.refusal(lab.ctx.t).label == "mode: press again"
    lab.guide.draw(lab.ctx)
    assert lab.guide._mode._labels == (OFF, "Auto?", GOD), "Auto's second press looks like every other"
    lab.ctx.t += 0.5
    lab.guide.set_mode(lab.ctx, AUTO)
    assert lab.guide.mode == AUTO


def test_prepare_twice_runs_a_part_of_a_marked_action_and_the_mark_stays(monkeypatch):
    """B20_J marked: Prepare on its drive asks once (no Redo needed), the second plans it; the run keeps the mark."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        lab.run.request_mark_done("B20_J")
        lab.guide._show(lab.ctx, 0)
        await lab.ticks()
        lab.guide.prepare(lab.ctx)
        refusal = lab.guide.refusal(lab.ctx.t)
        assert refusal.label == "prepare: press again" and "marked done" in refusal.detail
        lab.ctx.t += 0.5
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.guide.procedure.prompt.startswith("Drive cindy (0806)")
        assert lab.run.view.statuses["B20_J"] == DONE and lab.run.reopened == []

    asyncio.run(walk())


def test_done_drops_a_plan_waiting_for_go_and_auto_goes_on(monkeypatch):
    """Auto waits at the drive's Go (real robots): Done twice (Skip) drops that plan; Auto plans the transfer next."""
    lab = Guide(monkeypatch)
    lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=True)

    async def walk():
        await lab.ticks()
        await auto_on_real_robots(lab)
        await lab.ticks()
        assert lab.guide.part.kind == DRIVE and lab.guide.procedure.waiting
        lab.guide.done(lab.ctx)
        assert lab.guide.refusal(lab.ctx.t).label == "done: press again", "no result yet: Skip asks"
        lab.ctx.t += 0.5
        lab.guide.done(lab.ctx)
        await lab.ticks(4)
        assert lab.guide.mode == AUTO, "dropping the plan on purpose is no reason to end Auto"
        assert lab.guide.part.label == "B20_J_transfer: transfer, empty tools"
        assert lab.guide.procedure.prompt.startswith("Run B20_J_transfer"), "Auto waits at a real robot's move"
        assert lab.bases[CINDY] == Pose((3.0, 1.0, 0.0)), "the drive never went"

    asyncio.run(walk())


def test_prepare_on_another_part_replaces_a_plan_waiting_for_go(monkeypatch):
    """Off, the drive waits for Go: Prepare on the transfer plans that instead (nothing refused), Auto unaffected."""
    lab = Guide(monkeypatch)
    lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=True)

    async def walk():
        await lab.ticks()
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.guide.procedure.waiting
        lab.guide.look(lab.ctx, 1)
        lab.guide.prepare(lab.ctx)
        await lab.ticks(3)
        assert lab.guide.refusal(lab.ctx.t) is None
        assert lab.guide.owner is lab.guide.part and lab.guide.procedure.prompt.startswith("Run B20_J_transfer")
        assert lab.guide._state(lab.ctx, 0).label == "to do", "the drive's cancel is no failure"

    asyncio.run(walk())


def test_why_auto_stopped_stays_on_the_guide_line_and_in_the_run(monkeypatch):
    """Alice soft stopped: Auto ends at once, the guide line and a warning below the buttons say why; the run too."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        lab.alice.soft_stop_latch.stopped = True
        await auto_on_real_robots(lab)
        await lab.ticks()
        assert lab.guide.mode == OFF
        assert "auto stopped" in lab.guide._guide_line.content
        assert "alice (0804) is soft stopped" in lab.guide._notes.content
        assert guide_events(lab)[-1]["event"] == "mode" and "soft stopped" in guide_events(lab)[-1]["why"]
        lab.ctx.t += 10.0
        await lab.ticks()
        assert "auto stopped" in lab.guide._guide_line.content, "it stays until the mode is chosen again"
        lab.alice.soft_stop_latch.stopped = False
        await auto_on_real_robots(lab)
        await lab.ticks()
        assert "auto stopped" not in lab.guide._guide_line.content

    asyncio.run(walk())


class FailingBasePlanner(BasePlanner):
    """Finds no path."""

    def request_plan(self, request):
        """No path: the start is in collision."""
        self.requests.append(request)
        return answered(Plan(1, request, "failed", None, "no plan: the start is in collision"))


def test_a_failure_outlives_showing_another_part(monkeypatch):
    """The drive fails: Next and Back keep its red "failed" and why; Prepare again clears it."""
    lab = Guide(monkeypatch)
    lab.ctx.plugins["base_planner"] = FailingBasePlanner(lab.bases)

    async def walk():
        await lab.ticks()
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.guide._state(lab.ctx, 0).label == "failed"
        lab.guide.look(lab.ctx, 1)
        await lab.ticks()
        lab.guide.look(lab.ctx, -1)
        await lab.ticks()
        assert lab.guide._state(lab.ctx, 0).label == "failed"
        assert "no plan: the start is in collision" in lab.guide._notes.content
        assert "no path: no plan" not in lab.guide._notes.content, "one prefix"
        lab.ctx.plugins["base_planner"] = lab.base_planner
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.guide._state(lab.ctx, 0).label == "to do"

    asyncio.run(walk())


class StuckBasePlanner(BasePlanner):
    """Sends, but the base stays where it is; the run ended with `ended`."""

    def __init__(self, bases, ended):
        """No plan yet."""
        super().__init__(bases)
        self.ended = ended

    def commit(self, plan_id, unknown_robots=(), clearance=True):
        """Sent; nothing moves."""
        return answered((True, "sent"))

    def run_check(self, _ctx, _serial):
        """How the run ended."""
        return self.ended


@pytest.mark.parametrize("ended, says", [
    (Check("aborted", BAD, "path refused: velocity controller gone (no wheel odometry for 0.5 s)"),
     "the drive aborted: path refused: velocity controller gone"),
    (None, "cm and"),
])
def test_a_drive_that_ends_away_says_why(monkeypatch, ended, says):
    """The drive ends short: the guide quotes how the run ended, else how far off it stands; never a guess."""
    lab = Guide(monkeypatch)
    lab.ctx.plugins["base_planner"] = StuckBasePlanner(lab.bases, ended)

    async def walk():
        await lab.ticks()
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        lab.guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert lab.guide._state(lab.ctx, 0).label == "failed"
        assert says in lab.guide._notes.content
        assert "not live" not in lab.guide._notes.content

    asyncio.run(walk())


def test_auto_never_marks_past_a_doubt(monkeypatch):
    """Auto switched on at B20_J's Mark done, its parts not done: it ends and says why; nothing is marked."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        mark = next(index for index, part in enumerate(lab.guide.parts) if part.kind == MARK)
        lab.guide._show(lab.ctx, mark)
        await lab.ticks()
        await auto_on_real_robots(lab)
        await lab.ticks()
        assert lab.guide.mode == OFF and lab.run.marked == []
        assert "out of order" in lab.guide._auto_end.detail and "Done twice" in lab.guide._auto_end.detail

    asyncio.run(walk())


def test_parts_built_again_end_auto_and_wait_for_what_runs(monkeypatch):
    """Park idle robots switched on: not while the drive waits for Go (its index must hold); once it ends, Auto ends."""
    lab = Guide(monkeypatch)

    async def walk():
        await to_the_bar_by_hand(lab)
        await auto_on_real_robots(lab)
        await lab.ticks()
        assert lab.guide.mode == AUTO and "auto waits: tick the boxes" in lab.guide._guide_line.content
        lab.guide.look(lab.ctx, -1)
        await lab.ticks()
        assert "auto waits at B20_J part 3" in lab.guide._guide_line.content
        lab.guide.look(lab.ctx, 1)
        count = len(lab.guide.parts)
        lab.guide.park_idle = True
        await lab.ticks()
        assert len(lab.guide.parts) > count, "Belle and Alice park first"
        assert lab.guide.mode == OFF and "built again" in lab.guide._auto_end.detail

    asyncio.run(walk())


def test_parts_are_not_built_again_while_a_part_runs(monkeypatch):
    """Park idle robots switched on while the drive waits for Go: the parts stay until it ends; the guide says so."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        parts = lab.guide.parts
        assert "Cancel applies it" not in lab.guide._notes.content
        lab.guide.park_idle = True
        await lab.ticks(3)
        assert lab.guide.parts is parts and lab.guide.procedure.waiting
        # * Said below the buttons while it waits, and warned once in the log.
        assert "Cancel applies it to the parts" in lab.guide._notes.content
        assert [level for level, line in lab.ctx.logs if "Cancel applies it" in line] == ["warn"]
        lab.guide.cancel(lab.ctx)
        await lab.ticks()
        assert lab.guide.parts is not parts and "Cancel applies it" not in lab.guide._notes.content

    asyncio.run(walk())


def test_out_of_order_go_with_an_unknown_robot_takes_one_second_press(monkeypatch):
    """The transfer before the drive, Alice unknown: the first Go asks for both, the second goes."""
    from husky_assembly_teleop.shared.guide import procedure as procedure_module
    from husky_assembly_teleop.shared.planner import planner_panel
    lab = Guide(monkeypatch)
    lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=True)
    unknown = lambda _snapshot, _acting: frozenset({"robots/alice"})  # noqa: E731
    monkeypatch.setattr(planner_panel, "unknown_robots", unknown)
    monkeypatch.setattr(procedure_module, "unknown_robots", unknown)

    async def walk():
        await lab.ticks()
        lab.guide.look(lab.ctx, 1)
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.guide.procedure.prompt.startswith("Run B20_J_transfer")
        lab.guide.press_go(lab.ctx)
        detail = lab.guide.refusal(lab.ctx.t).detail
        assert "out of order" in detail and "1 other robot unknown" in detail and lab.executor.requests == []
        lab.ctx.t += 0.5
        lab.guide.press_go(lab.ctx)
        await lab.ticks()
        assert len(lab.executor.requests) == 1 and lab.executor.requests[0].unknown_robots == {"robots/alice"}
        assert guide_events(lab)[-1]["event"] in ("out of order", "done")
        assert "out of order" in [event["event"] for event in guide_events(lab)]

    asyncio.run(walk())


def test_a_goal_solved_at_one_base_says_nothing_at_another(monkeypatch):
    """The transfer's goal was solved where Cindy stands: at its end there; 1 cm away it is to do, not the design's."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        transfer = next(part for part in lab.guide.parts if part.label == "B20_J_transfer: transfer, empty tools")
        joints = dict(lab.ctx.scene.snapshot.robots[f"robots/{CINDY}"].joints)
        names = [name for name in joints if name.startswith("left_ur_arm_")]
        lab.guide._goal = (transfer, {name: joints[name] for name in names}, lab.bases[CINDY])
        assert lab.guide.at_end(lab.ctx, transfer, NOTHING_TO_MOVE)
        lab.bases[CINDY] = Pose((3.01, 1.0, 0.0))
        await lab.ticks()
        assert not lab.guide.at_end(lab.ctx, transfer) and lab.guide._move_goal(lab.ctx, transfer) is None

    asyncio.run(walk())


def test_mark_done_waits_only_for_its_robot_and_done_twice_marks_one_never_still(monkeypatch):
    """Cindy's wheel states stale (counts as moving): the mark fails after the wait; Done twice then marks it."""
    lab = Guide(monkeypatch)
    monkeypatch.setattr(guide_module, "STILL_WAIT", 0.3)
    monkeypatch.setattr(guide_module, "robot_moving", lambda serial, robot, now: (
        "can't tell whether 0806 base is moving" if serial == CINDY else ""))

    async def walk():
        await lab.ticks()
        mark = next(index for index, part in enumerate(lab.guide.parts) if part.kind == MARK)
        for index in range(mark):
            lab.guide._done.add(index)
        lab.guide._show(lab.ctx, mark)
        lab.guide.done(lab.ctx)
        await lab.ticks(6)
        assert lab.run.marked == [] and "Done twice marks it anyway" in lab.guide._notes.content
        lab.guide.done(lab.ctx)
        assert "can't tell whether 0806 base is moving" in lab.guide.refusal(lab.ctx.t).detail
        lab.ctx.t += 0.5
        lab.guide.done(lab.ctx)
        await lab.ticks(3)
        assert lab.run.marked == ["B20_J"]

    asyncio.run(walk())


def test_a_drive_planned_before_the_scene_changed_is_refused_at_go(monkeypatch):
    """The drive waits for Go; another movement shows in the live scene meanwhile: Go refuses, nothing drives."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        lab.process.scene_shows = ("B20_J", "B20_J_insert")
        lab.guide.press_go(lab.ctx)
        await lab.ticks()
        assert lab.bases[CINDY] == Pose((3.0, 1.0, 0.0))
        assert lab.guide._state(lab.ctx, 0).label == "failed" and "changed" in lab.guide._notes.content

    asyncio.run(walk())


class LiveArmPlanner(ArmPlanner):
    """Its paths start where the arms stand, as the real one's."""

    def __init__(self, lab: Guide):
        """Finds every path."""
        super().__init__(finds=True)
        self.lab = lab

    def request_plan(self, request):
        """From the live joints to the goal."""
        self.requests.append(request)
        joints = self.lab.ctx.scene.snapshot.robots[f"robots/{request.serial}"].joints
        arms = [request.arm, *(arm for arm, _goal in request.also)]
        start = [joints[name] for arm in arms for name in arm_joint_names(arm)]
        rows = np.array([start, list(request.goals)])
        return answered(Plan(len(self.requests), request, "ready", TimedPath(np.array([0.0, 3.0]), rows), "found"))


def test_a_plan_waiting_for_go_turns_stale_when_the_base_moves(monkeypatch):
    """The transfer waits for Go; Cindy's base moves 1 cm: the needs line says the plan is stale, as Go would."""
    lab = Guide(monkeypatch)
    lab.ctx.plugins["arm_planner"] = LiveArmPlanner(lab)

    async def walk():
        await lab.ticks()
        lab.guide.look(lab.ctx, 1)
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.guide.procedure.waiting and "plan stale" not in lab.guide._chips.content
        lab.bases[CINDY] = Pose((3.01, 1.0, 0.0))
        await lab.ticks()
        assert "plan stale" in lab.guide._chips.content

    asyncio.run(walk())


def test_a_robot_holding_a_bar_at_its_actions_start_has_no_drive(monkeypatch):
    """B20_R: Cindy holds B20, so its parts start with the retreat; texts by hand follow the part."""
    lab = Guide(monkeypatch)
    asyncio.run(lab.ticks())
    release = [part for part in lab.guide.parts if part.action == "B20_R"]
    assert DRIVE not in [part.kind for part in release]
    hand = next(part for part in lab.guide.parts if part.kind == HAND)
    assert lab.guide.kinds[HAND].goal_of(hand).startswith("Place the bar")


class SoftStoppingStow(StowPlanner):
    """Its commit soft stops the robot before the arms get there (a clearance trip)."""

    def commit(self, plan_id, unknown_robots=(), clearance=True):
        """Soft stop the robot; the arms stay."""
        self.robots[self.plan.request.serial].soft_stop_latch.stopped = True
        return answered((True, "sent"))


def test_a_park_stopped_by_a_soft_stop_stops_and_is_no_mere_warning(monkeypatch):
    """Alice's stow trips a soft stop: the park fails (red), it is not left "not parked" for Auto to go past."""
    lab = Guide(monkeypatch, "B25_J_transfer")
    lab.guide.park_idle = True
    lab.ctx.plugins["arm_planner"] = SoftStoppingStow(lab.robots)
    monkeypatch.setattr(guide_module, "STOW_SETTLE", 0.2)
    lab.alice.arms["ur_arm"].state.joint_positions["ur_arm_shoulder_pan_joint"] = 0.5

    async def walk():
        await lab.ticks()
        alice = lab.guide.index
        assert (lab.guide.part.kind, lab.guide.part.robot) == (PARK, "a200-0804")
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        lab.guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert lab.guide._state(lab.ctx, alice).label == "failed" and alice not in lab.guide._flagged

    asyncio.run(walk())


def _zero_twice(lab: Guide) -> None:
    """Press Zero force, and again a moment later."""
    hand = lab.guide.kinds[HAND]
    hand._press_zero(lab.ctx)
    lab.ctx.t += 0.5
    hand._press_zero(lab.ctx)


@pytest.mark.parametrize("stop", ["moving", "compliant"])
def test_zero_force_is_refused_on_an_arm_moving_or_not_under_the_joint_controller(monkeypatch, stop):
    """A tare in motion is wrong, and under compliance the arm would move: neither press counts."""
    lab = Guide(monkeypatch)

    async def walk():
        await to_the_bar_by_hand(lab)
        arms = list(lab.ctx.world.robots[CINDY].arms.values())
        if stop == "moving":
            arms[0].state.is_executing = True
        else:
            arms[0].state.controllers.active = CARTESIAN_COMPLIANCE_CONTROLLER
        _zero_twice(lab)
        await lab.ticks(10)
        assert all(not arm._zero_ft.calls for arm in arms)

    asyncio.run(walk())


def test_zero_force_with_the_bar_clamped_asks_louder_and_gives_way_on_the_second_press(monkeypatch):
    """A ticked box says the bar is in the tools: the question says so, the second press still zeroes, warned."""
    lab = Guide(monkeypatch)

    async def walk():
        await to_the_bar_by_hand(lab)
        arms = list(lab.ctx.world.robots[CINDY].arms.values())
        hand = lab.guide.kinds[HAND]
        hand.boxes[0].value = True
        hand._press_zero(lab.ctx)
        assert "looks clamped" in lab.guide.refusal(lab.ctx.t).detail
        lab.ctx.t += 0.5
        hand._press_zero(lab.ctx)
        await lab.ticks(10)
        assert all(len(arm._zero_ft.calls) == 1 for arm in arms)
        assert any("looks clamped" in line for line in lab.ctx.lines("warn"))

    asyncio.run(walk())


def test_a_box_ticked_after_the_first_zero_press_asks_again(monkeypatch):
    """The louder question must be seen: a press answering the plain one does not zero a bar now clamped."""
    lab = Guide(monkeypatch)

    async def walk():
        await to_the_bar_by_hand(lab)
        arms = list(lab.ctx.world.robots[CINDY].arms.values())
        hand = lab.guide.kinds[HAND]
        hand._press_zero(lab.ctx)
        hand.boxes[0].value = True
        lab.ctx.t += 0.5
        hand._press_zero(lab.ctx)
        await lab.ticks(10)
        assert all(not arm._zero_ft.calls for arm in arms)
        assert "looks clamped" in lab.guide.refusal(lab.ctx.t).detail

    asyncio.run(walk())


def test_zero_force_holds_the_lease_while_zeroing_and_says_a_zero_not_sent(monkeypatch):
    """Every zero goes out under the robot's lease; a service that is down is said on the panel."""
    lab = Guide(monkeypatch)

    async def walk():
        await to_the_bar_by_hand(lab)
        robot = lab.ctx.world.robots[CINDY]
        arms = list(robot.arms.values())
        leased = []
        arms[0]._zero_ft.call_async = lambda request: leased.append(robot.lease_slot.lease is not None)
        arms[1]._zero_ft.service_is_ready = lambda: False
        _zero_twice(lab)
        await lab.ticks(10)
        assert leased == [True]
        assert "NOT zeroed" in lab.guide.refusal(lab.ctx.t).detail

    asyncio.run(walk())


def test_a_first_zero_press_counts_only_for_the_part_and_robot_it_asked_about(monkeypatch):
    """The waiting press names this part and its robot, so on another part the press asks again."""
    lab = Guide(monkeypatch)

    async def walk():
        await to_the_bar_by_hand(lab)
        hand = lab.guide.kinds[HAND]
        hand._press_zero(lab.ctx)
        assert hand._zero_press.key == f"zero {CINDY} {lab.guide.index} False"

    asyncio.run(walk())


def test_a_second_prepare_zero_for_the_action_asks_even_with_no_box_ticked(monkeypatch):
    """The sensors zeroed once for the action (from either tab): Prepare only asks, the second press zeroes."""
    lab = Guide(monkeypatch)

    async def walk():
        await to_the_bar_by_hand(lab)
        guide, hand = lab.guide, lab.guide.kinds[HAND]
        arms = list(lab.ctx.world.robots[CINDY].arms.values())
        guide.prepare(lab.ctx)
        await lab.ticks(10)
        assert all(len(arm._zero_ft.calls) == 1 for arm in arms), "the first zero: one press"
        lab.ctx.t += 0.5
        guide.prepare(lab.ctx)
        await lab.ticks(10)
        assert hand.count[0] == 0 and all(len(arm._zero_ft.calls) == 1 for arm in arms), "the bar may be mounted by now"
        assert "zeroed for this action already" in guide.refusal(lab.ctx.t).detail
        assert guide._prepare.label.endswith("?")
        lab.ctx.t += 0.5
        guide.prepare(lab.ctx)
        await lab.ticks(10)
        assert all(len(arm._zero_ft.calls) == 2 for arm in arms)
        lab.executor.zeroes[:] = [(CINDY, "assembly tab", "B20_J", "B20_J_place_bar", None)]
        lab.ctx.t += 0.5
        guide.prepare(lab.ctx)
        await lab.ticks(10)
        assert all(len(arm._zero_ft.calls) == 2 for arm in arms), "a zero from the Assembly tab counts too"

    asyncio.run(walk())


def test_a_part_starts_with_ignore_built_bars_off_its_own_goal_line_and_clearance_on_for_another_robot(monkeypatch):
    """What was set for one part is gone at the next; Clearance stays as set until another robot's part."""
    lab = Guide(monkeypatch, "B21_J_transfer")

    async def walk():
        await lab.ticks()
        guide, parts = lab.guide, lab.guide.parts
        transfer, insert = (next(each for each in parts if each.action == "B21_J" and each.kind == kind)
                            for kind in (MOVE, INSERT))
        approach = next(each for each in parts if each.label == "B21_H_approach: approach")
        guide._show(lab.ctx, parts.index(transfer), select=False)
        guide.ignore_built, guide.goal_text, guide.procedure.clearance.value = True, "goal: IK", False
        await lab.ticks()
        assert guide.ignore_built and guide.goal_text and guide._ignore.value, "kept while the part is shown"
        guide._show(lab.ctx, parts.index(insert), select=False)
        await lab.ticks()
        assert not guide.ignore_built and not guide.goal_text and not guide._ignore.value
        assert not guide.procedure.clearance.value, "the same robot"
        guide._show(lab.ctx, parts.index(approach), select=False)
        assert guide.procedure.clearance.value, "Alice's part"

    asyncio.run(walk())


class Replan:
    """A carry planned again, on no process of its own: the test ends it, with a carry or with why there is none."""

    made: list = []

    def __init__(self, _root, _process, action, station, loading_class, planner="prm", drive=None):
        """Not started."""
        self.bar, self.action, self.station, self.loading_class = action.split("_")[0], action, station, loading_class
        self.planner, self.drive = planner, drive
        self.target, self.log_file, self.last, self.seconds = Path("carry.json"), Path("replan.log"), "", 120.0
        self.running, self.code, self.result = False, None, None
        # Its progress line on a clock the test sets (`now`, seconds).
        self.now, self.progress = 0.0, PlanProgress("carry planner", 120.0, clock=lambda: self.now)
        Replan.made.append(self)

    def start(self):
        """It runs."""
        self.running = True
        self.progress.begin(f"{self.bar}'s carry", budget=600.0)

    def poll(self):
        """Its exit code once the test ended it."""
        return self.code

    def stop(self):
        """Ended early."""
        self.end(-15, Refused("stopped"))

    def end(self, code, result):
        """End it with the carry it found, or the refusal `adopt` raises."""
        self.running, self.code, self.result = False, code, result
        self.progress.end()

    def adopt(self):
        """The carry found, or why there is none."""
        if isinstance(self.result, Exception):
            raise self.result
        return self.result


#: Each robot's one loading station in `carried`'s lab, unless a test gives others.
ONE_STATION = {"S1": (3.0, 0.5, 0.0)}


def carried(monkeypatch, stations=None) -> tuple[Guide, dict]:
    """The guide on B20_J with the transfer workaround off and loading stations: Cindy carries the bar in.

    The wiggle has room at every station but those in `lab.rooms` (name -> why not), and `lab.room_checks` counts
    the checks; they answer within the tick. The floor has no free spot but those in `lab.spots` (name -> pose).

    Args:
        monkeypatch: The test's.
        stations: Each robot's stations by name; ONE_STATION if None.

    Returns:
        tuple[Guide, dict]: The lab, and `saved`: the class of each action's saved carry as `read_carry` gives it.
    """
    saved = {"B20_J": "horizontal"}

    def read(_root, _process, action, _planner="prm"):
        if action not in saved:
            raise Refused(f"no saved carry for {action}")
        return SavedCarry(Path("carry.json"), ("joint",), ((0.0,),), None, (0.0,) * 7, saved[action])

    rooms, checks, spots = {}, [], {}

    def room(_snapshot, _serial, named, joints):
        checks.append(joints)
        return {name: rooms.get(name, "") for name in named}

    monkeypatch.setattr(guide_module, "stations_of", lambda *_args: dict(stations or ONE_STATION))
    monkeypatch.setattr(guide_module, "room_problems", room)
    monkeypatch.setattr(guide_module, "free_spots", lambda _snapshot, _serial, _target, _joints: dict(spots))
    monkeypatch.setattr(guide_module, "read_carry", read)
    monkeypatch.setattr(guide_module, "CarryReplan", Replan)
    Replan.made = []
    lab = Guide(monkeypatch)
    lab.rooms, lab.room_checks, lab.spots = rooms, checks, spots
    monkeypatch.setattr(lab.ctx, "run_in_thread", at_once)
    lab.process.transfer_as_free = False
    lab.process.shown = as_run(lab.process.authored, False)
    lab.process.request_select(next(index for index, (_a, movement) in enumerate(lab.process.movements)
                                    if movement.id == "B20_J_transfer"))
    return lab, saved


def test_loading_pose_shows_only_for_an_action_that_carries_its_bar(monkeypatch):
    """With the workaround on nothing is carried: the folder is hidden. Carried: shown, with the saved carry's class."""
    lab = Guide(monkeypatch)

    async def hidden():
        await lab.ticks()
        assert not lab.guide._carry_folder.visible

    asyncio.run(hidden())
    lab, _saved = carried(monkeypatch)

    async def shown():
        await lab.ticks()
        assert lab.label == "drive to B20_J's start with the bar" and lab.guide.part.carrying
        assert lab.guide._carry_folder.visible and "class horizontal" in lab.guide._carry_line.content
        assert lab.guide._carry_stop.disabled and not lab.guide._carry_plan.disabled
        assert "Loading pose" in guide_module.description(lab.guide.kinds[DRIVE], lab.guide.part)

    asyncio.run(shown())


def test_a_way_home_first_searches_back_to_its_bars_loading_posture(monkeypatch):
    """Cindy's B20_R way home, B20 carried in: Off, the first Prepare searches to the carry's first row, then home."""
    lab, _saved = carried(monkeypatch)
    names = tuple(name for arm in ("left_ur_arm", "right_ur_arm") for name in arm_joint_names(arm))
    rows = {}

    def read(_root, _process, action, _planner="prm"):
        if action not in rows:
            raise Refused(f"no saved carry for {action}")
        return SavedCarry(Path("carry.json"), names, (rows[action],), None, (0.0,) * 7, "back")

    monkeypatch.setattr(guide_module, "read_carry", read)
    lab.process.request_select(next(index for index, (_a, movement) in enumerate(lab.process.movements)
                                    if movement.id == "B20_R_home"))
    planner = lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=False)

    async def plan():
        await lab.ticks()
        part = next(each for each in lab.guide.parts if each.label == "B20_R_home: home")
        loaded = lab.run.view.process
        step = loaded.steps[loaded.index_of(part.action, part.step.primary)]
        return await lab.guide._plan_on_arm_planner(lab.ctx, part, "a200-0806", step)

    async def now():
        await lab.ticks()
        joints = lab.ctx.scene.snapshot.robots[robot_id("a200-0806")].joints
        return [joints[name] for name in names]

    # * Saved a whole turn off on one wrist: searched to on the turn nearest the arms now.
    near = [value + 0.2 for value in asyncio.run(now())]
    rows["B20_J"] = (*near[:5], near[5] + 2 * np.pi, *near[6:])
    for _press in range(2):
        with pytest.raises(RuntimeError, match="no path"):
            asyncio.run(plan())
    loading, home = (request.goals for request in planner.requests)
    assert loading == pytest.approx(near) and home != pytest.approx(near), "then the process's home"
    planner.finds = True
    route, _basis, _path, _warned = asyncio.run(plan())
    assert [route.goal_joints[name] for name in names] == pytest.approx(near), "the third press: the loading posture"
    assert "loading posture" in lab.guide.goal_text
    # * The box off, or no saved carry: home, as the process has it.
    for off in ("box", "carry"):
        lab.guide.home_to_loading = off != "box"
        rows.pop("B20_J") if off == "carry" else None
        asyncio.run(plan())
        assert planner.requests[-1].goals == pytest.approx(home)


def test_only_the_robot_that_carried_the_bar_in_goes_home_to_its_loading_posture(monkeypatch):
    """Alice supports B21, which Cindy carried in: Cindy's way home may end in the loading posture, Alice's never."""
    lab, _saved = carried(monkeypatch)
    names = tuple(name for arm in ("left_ur_arm", "right_ur_arm") for name in arm_joint_names(arm))
    row = tuple(0.1 * index for index in range(len(names)))
    monkeypatch.setattr(guide_module, "read_carry", lambda _root, _process, action, _planner="prm": SavedCarry(
        Path("carry.json"), names, (row,), None, (0.0,) * 7, "back"))

    async def ways():
        await lab.ticks()
        parts = {part.label: part for part in lab.guide.parts}
        return [lab.guide._loading_way(lab.ctx, parts[label], names)
                for label in ("B21_R_home: home", "B21_HR_leave: leave")]

    cindys, alices = asyncio.run(ways())
    assert cindys is not None and alices is None


def test_the_loading_posture_takes_the_whole_turns_nearest_the_process_home_not_the_arms_now(monkeypatch):
    """B20's travel to load and way home end on the carry's turn nearest Cindy's process home; else the arms'."""
    lab, _saved = carried(monkeypatch)
    names = tuple(name for arm in ("left_ur_arm", "right_ur_arm") for name in arm_joint_names(arm))
    wrist = names.index("right_ur_arm_wrist_3_joint")
    rows = {}

    def read(_root, _process, action, _planner="prm"):
        if action not in rows:
            raise Refused(f"no saved carry for {action}")
        return SavedCarry(Path("carry.json"), names, (rows[action],), None, (0.0,) * 7, "back")

    monkeypatch.setattr(guide_module, "read_carry", read)
    planner = lab.ctx.plugins["arm_planner"] = ArmPlanner(finds=True)

    async def goals():
        """The travel to load's search goal and the way home's loading posture."""
        await lab.ticks()
        # * The right wrist a whole turn past the saved one, as after bars loaded from where the last one was.
        lab.ctx.scene.snapshot.robots[robot_id("a200-0806")].joints[names[wrist]] = rows["B20_J"][wrist] + 2 * np.pi
        guide, loaded = lab.guide, lab.run.view.process
        load = next(each for each in guide.parts if each.label == "B20_J_load: travel to load")
        step = loaded.steps[loaded.index_of(load.action, load.step.primary)]
        await guide._plan_on_arm_planner(lab.ctx, load, "a200-0806", step)
        way_home = next(each for each in guide.parts if each.label == "B20_R_home: home")
        return planner.requests[-1].goals, guide._loading_way(lab.ctx, way_home, names)

    async def home():
        await lab.ticks()
        return lab.guide._home_joints(lab.ctx, "B20_J")

    process_home = asyncio.run(home())
    homed = lab.process.authored.actions["B20_R"].movements[-1].target.joints["robots/cindy"]
    assert process_home == pytest.approx(dict(homed)), "the joints B20's way home ends on"
    # * Saved with the right wrist 69° off home; its other turn, 291° off, is within the wrist's ±240° too.
    rows["B20_J"] = tuple(process_home[name] - (1.2 if index == wrist else 0.0) for index, name in enumerate(names))
    load, way = asyncio.run(goals())
    assert load == pytest.approx(rows["B20_J"]) and way == pytest.approx(rows["B20_J"]), "home's turn, both"
    # * No home for the robot in the process: the turn nearest the arms now.
    lab.guide._homes["B20_J"] = None
    load, way = asyncio.run(goals())
    assert load[wrist] == pytest.approx(rows["B20_J"][wrist] + 2 * np.pi) and way == pytest.approx(load)


def test_the_process_panel_draws_the_shown_action_with_its_saved_carry(monkeypatch):
    """Its first row from the travel to load's end, its last from the transfer's; given again only once read again."""
    lab, _saved = carried(monkeypatch)
    rows = {"B20_J": ((0.1,), (0.15,), (0.2,))}

    def read(_root, _process, action, _planner="prm"):
        if action not in rows:
            raise Refused(f"no saved carry for {action}")
        return SavedCarry(Path("carry.json"), ("joint",), rows[action], None, (0.0,) * 7, "back")

    monkeypatch.setattr(guide_module, "read_carry", read)

    async def walk():
        await lab.ticks()
        assert lab.process.saved_carries == [("B20_J", (
            Carry("B20_J", "B20_J_load", "robots/cindy", {"joint": 0.1}, "saved carry"),
            Carry("B20_J", "B20_J_transfer", "robots/cindy", {"joint": 0.2}, "saved carry")))], "once"
        del rows["B20_J"]
        lab.guide._saved_carry(lab.ctx, "B20_J", again=True)
        await lab.ticks()
        assert lab.process.saved_carries[1:] == [("B20_J", ())], "none any more: drawn as authored"

    asyncio.run(walk())


def test_plan_carry_again_asks_first_then_plans_for_the_class_picked_and_keeps_the_carry_found(monkeypatch):
    """The second press plans for the class picked, with the run's planner; a carry found is read again and said."""
    lab, saved = carried(monkeypatch)
    lab.run.request_settings(plan_cdfm_planner="birrt")

    async def walk():
        await lab.ticks()
        lab.guide.loading_class = "back"
        lab.guide.plan_carry(lab.ctx)
        await lab.ticks()
        assert not Replan.made[-1].running and lab.guide._replan is None, "the first press only asks"
        assert lab.guide._carry_plan.label == "Plan carry again?"
        assert "replaces carry.json" in lab.guide.refusal(lab.ctx.t).detail
        assert "with the BiRRT: up to 10 min" in lab.guide.refusal(lab.ctx.t).detail
        idle = lab.guide._plan_line.content
        lab.ctx.t += 0.5
        lab.guide.plan_carry(lab.ctx)
        await lab.ticks()
        job = lab.guide._replan
        assert job.running and (job.action, job.loading_class, job.station) == ("B20_J", "back", (3.0, 0.5, 0.0))
        assert job.planner == "birrt" and job.drive == BasePlanner.DRIVE, "the base planner's settings go along"
        assert lab.guide._carry_plan.disabled and not lab.guide._carry_stop.disabled
        assert "planning B20" in lab.guide._carry_line.content
        # * Its progress line, in the folder and on the guide's own line: the script's last line, the time of its limit.
        job.now = 100.0
        hear_planner_line(job.progress, "[carry] vertical: the drive in takes 2 of 4 loading pose(s) asked")
        job.now = 120.0
        await lab.ticks(1)
        line = ("120 of 600 s · vertical: the drive in takes 2 of 4 loading pose(s) asked · carry planner: "
                "B20&#x27;s carry")
        assert line in lab.guide._carry_line.content
        # * The guide's plan line is two lines high: the progress, and under it what the planner last reported.
        assert "120 of 600 s · carry planner: B20&#x27;s carry" in lab.guide._plan_line.content
        assert "vertical: the drive in takes 2 of 4 loading pose(s) asked" in lab.guide._plan_line.content
        assert "width:20%" in lab.guide._plan_line.content and "⚠" not in lab.guide._plan_line.content
        # * No line for over two minutes: it says so, with a warning sign, on the same one line.
        job.now = 221.0
        await lab.ticks(1)
        assert "221 of 600 s · carry planner" in lab.guide._plan_line.content
        assert "no sign of life for 121 s · vertical" in lab.guide._plan_line.content
        assert "⚠" in lab.guide._plan_line.content and "⚠" in lab.guide._carry_line.content
        assert lab.guide._plan_line.content.count("<div") == idle.count("<div"), "as high as the empty line"
        # * While it plans, another press is refused.
        lab.guide.plan_carry(lab.ctx)
        assert "still being planned" in lab.guide.refusal(lab.ctx.t).detail and len(Replan.made) == 2
        saved["B20_J"] = "back"
        job.end(0, SavedCarry(Path("carry.json"), ("joint",), ((0.0,),), None, (0.0,) * 7, "back"))
        await lab.ticks()
        assert lab.guide._replan_end.label == "new carry" and "Redo from here" in lab.guide._replan_end.detail
        assert lab.guide._plan_line.content == idle and "no plan running" in idle
        assert "class back" in lab.guide._carry_line.content and lab.guide._carry_stop.disabled
        assert [fields["data"]["event"] for _event, fields in lab.run.records][-2:] == [
            "carry_replan_started", "carry_replan_saved"]

    asyncio.run(walk())


async def at_once(function, *args, **kwargs):
    """`run_in_thread` in place: the turn's check answers within the tick, however busy the machine."""
    return function(*args, **kwargs)


class Wiggles:
    """The wiggle plugin: a wiggle ends at once with `outcome`; one done holds from then on."""

    def __init__(self, outcome: str = "done → 20261207_180000_wiggle_sim"):
        """No wiggle yet."""
        self.outcome, self.calls, self.measured = outcome, [], False

    def holding(self, _ctx, _serial):
        """It holds once a wiggle was done."""
        wiggle = SimpleNamespace(estimate=SimpleNamespace(text="turning centre -5.0 cm"))
        return Holding(wiggle, "") if self.measured else Holding(None, "no wiggle stored")

    async def wiggle(self, _ctx, serial, unknown_robots=()):
        """End at once with the outcome given."""
        self.calls.append(serial)
        self.measured = self.outcome.startswith("done")
        return SimpleNamespace(outcome=self.outcome, estimate=SimpleNamespace(text="turning centre -5.0 cm"))


def test_the_wiggle_comes_after_the_travel_to_load_and_turns_on_go_once_its_turn_is_clear(monkeypatch):
    """Before the bar goes on: a turn not clear fails at Prepare, nothing sent; clear, Go wiggles, and it is done."""
    lab, _saved = carried(monkeypatch)
    wiggles = lab.ctx.plugins["base_wiggle"] = Wiggles()
    blocked = ["the turn comes within 25 cm of wall"]
    monkeypatch.setattr(guide_module, "sweep_problem", lambda *_args: blocked[0] if blocked else "")
    monkeypatch.setattr(lab.ctx, "run_in_thread", at_once)

    async def walk():
        await lab.ticks()
        guide = lab.guide
        index = next(index for index, part in enumerate(guide.parts) if part.action == "B20_J" and part.kind == WIGGLE)
        assert guide.parts[index - 1].routine is Routine.FREE_TO_LOAD and guide.parts[index + 1].kind == HAND
        guide._done.update(range(guide._action_span("B20_J")[0], index))  # * the drive and the travel to load
        guide._show(lab.ctx, index, select=False)
        await lab.ticks()
        assert "no wiggle stored" in guide.kinds[WIGGLE].live(lab.ctx, guide.part)[0].detail
        guide.prepare(lab.ctx)
        await lab.ticks()
        outcome = guide.procedure.outcome
        assert outcome.level == BAD and "no wiggle here: the turn comes within 25 cm of wall" in outcome.detail
        assert wiggles.calls == [] and not guide.is_done(lab.ctx, guide.part, index)
        blocked.clear()
        guide.prepare(lab.ctx)
        await lab.ticks()
        assert guide.procedure.prompt.startswith("Wiggle cindy (0806)") and wiggles.calls == []
        guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert wiggles.calls == [CINDY] and guide.procedure.outcome.label == "done"
        assert guide.is_done(lab.ctx, guide.part, index)
        assert guide.kinds[WIGGLE].live(lab.ctx, guide.part)[0].label == "wiggled"

    asyncio.run(walk())


def test_a_wiggle_that_measures_nothing_fails_its_part(monkeypatch):
    """A wiggle stopped short fails the part with its outcome: the drive with the bar would have no turning centre."""
    lab, _saved = carried(monkeypatch)
    lab.ctx.plugins["base_wiggle"] = Wiggles("aborted: mocap lost")
    monkeypatch.setattr(guide_module, "sweep_problem", lambda *_args: "")
    monkeypatch.setattr(lab.ctx, "run_in_thread", at_once)

    async def walk():
        await lab.ticks()
        guide = lab.guide
        index = next(index for index, part in enumerate(guide.parts) if part.kind == WIGGLE)
        guide._done.update(range(guide._action_span("B20_J")[0], index))
        guide._show(lab.ctx, index, select=False)
        await lab.ticks()
        guide.prepare(lab.ctx)
        await lab.ticks()
        guide.press_go(lab.ctx)
        await lab.ticks(5)
        outcome = guide.procedure.outcome
        assert outcome.level == BAD and "the wiggle ended aborted: mocap lost" in outcome.detail
        assert not guide.is_done(lab.ctx, guide.part, index)

    asyncio.run(walk())


def _station_drive(guide, action: str = "B20_J"):
    """An action's drive to the loading station."""
    return next(part for part in guide.parts if part.action == action and guide.at_station(part))


def _show_station_drive(lab: Guide, action: str = "B20_J"):
    """Show an action's drive to the loading station; the part."""
    part = _station_drive(lab.guide, action)
    lab.guide._show(lab.ctx, lab.guide.parts.index(part), select=False)
    return part


def test_a_base_offset_moves_the_drive_with_the_bar_never_the_drive_to_the_station(monkeypatch):
    """The station is where the bar is mounted, the offset is the action's: Save base there keeps no base offset."""
    lab, _saved = carried(monkeypatch)

    async def walk():
        await lab.ticks()
        guide = lab.guide
        station, carried_in = (next(part for part in guide.parts if part.action == "B20_J" and part.kind == DRIVE
                                    and part.carrying is carrying) for carrying in (False, True))
        lab.process.base_offsets["B20_J"] = (50.0, 0.0, 0.0)
        assert guide.drive_base(station) == station.base
        assert guide.drive_base(carried_in) != carried_in.base
        guide._show(lab.ctx, guide.parts.index(station), select=False)
        guide.save_base(lab.ctx)
        lab.ctx.t += 1.0
        guide.save_base(lab.ctx)
        assert lab.process.saves == [] and lab.process.station_saves == [("B20_J", CINDY)]

    asyncio.run(walk())


def test_save_base_on_the_station_drive_keeps_where_the_robot_stands_as_the_actions_own_station(monkeypatch):
    """The second press saves it for that action only; its drive is rebuilt at its end, the part stays shown."""
    lab, _saved = carried(monkeypatch)

    async def walk():
        await lab.ticks()
        guide = lab.guide
        part = _show_station_drive(lab)
        others = [each for each in guide.parts if each is not part]
        index, travel = guide.index, guide.parts[guide.index + 1]
        await lab.ticks()
        assert part.base == (3.0, 0.5, 0.0) and not guide.at_end(lab.ctx, part), "Cindy stands 0.5 m from the lab's"
        assert "station S1 (3.00, 0.50, 0°) · guide: nearest with room" in guide._carry_line.content
        assert guide._save.label == SAVE_STATION
        assert "Save base twice" in guide_module.description(guide.kinds[DRIVE], part)
        guide.save_base(lab.ctx)
        await lab.ticks()
        assert lab.process.station_saves == [] and guide._save.label == f"{SAVE_STATION}?", "waits for its second press"
        assert "the loading station of B20_J here: x +3.000 y +1.000 yaw +0.0°" in guide._notes.content
        lab.ctx.t += 1.0
        guide.save_base(lab.ctx)
        await lab.ticks()
        assert lab.process.station_saves == [("B20_J", CINDY)] and lab.process.saves == [], "no base offset"
        data = next(fields["data"] for event, fields in lab.run.records if event == "save_station")
        assert data["from"] == "guide" and data["serial"] == CINDY
        moved = guide.part
        assert guide.index == index and moved.label == part.label and moved is not part, "built again, still shown"
        assert moved.base == (3.0, 1.0, 0.0) and guide.at_end(lab.ctx, moved)
        assert "at its end" in [check.label for check in guide._results(lab.ctx, index)]
        assert "station of B20_J (3.00, 1.00, 0°) · operator, saved here" in guide._carry_line.content
        assert "station of B20_J · operator, saved here" in guide.kinds[DRIVE]._where.content
        assert guide._station_row.options == ("Auto", "S1", "custom") and guide._station_row.value == "custom"
        assert guide.parts[index + 1] is travel and [each for each in guide.parts if each is not moved] == others
        # * Every other carried action still drives to its robot's station.
        later = [each for each in guide.parts if guide.at_station(each) and each.action != "B20_J"]
        assert later and all(each.base == (3.0, 0.5, 0.0) for each in later)

    asyncio.run(walk())


def test_a_station_saved_or_reset_keeps_what_the_other_parts_left_and_makes_its_drive_to_do_again(monkeypatch):
    """A moved station redoes its drive and the parts up to the wiggle; reset, the drive goes to the lab file's."""
    lab, _saved = carried(monkeypatch)

    async def walk():
        await lab.ticks()
        guide = lab.guide
        _show_station_drive(lab)
        index = guide.index
        other = next(each for each, part in enumerate(guide.parts) if part.action != "B20_J")
        assert guide.parts[index + 2].kind == WIGGLE
        guide._done.update((other, index, index + 2))
        lab.bases[CINDY] = Pose((2.0, -1.0, 0.0))
        guide.save_base(lab.ctx)
        lab.ctx.t += 1.0
        guide.save_base(lab.ctx)
        await lab.ticks()
        assert guide._done == {other}, "another action's part stays; the drive and the wiggle went with the old station"
        assert guide.part.base == (2.0, -1.0, 0.0) and guide.at_end(lab.ctx, guide.part)
        assert lab.process.request_reset_station("B20_J") == "B20_J: the guide chooses its loading station again"
        await lab.ticks()
        assert guide.index == index and guide.part.base == (3.0, 0.5, 0.0), "the lab file's again, still shown"
        assert not guide.at_end(lab.ctx, guide.part)
        assert "station S1 (3.00, 0.50, 0°) · guide" in guide._carry_line.content

    asyncio.run(walk())


def test_save_station_refuses_what_would_load_the_bar_elsewhere_than_the_guide_shows(monkeypatch):
    """Not on another part, not while its drive waits for Go, not with the bar placed, not for a robot not live."""
    lab = Guide(monkeypatch)

    async def workaround_on():
        await lab.ticks()
        assert lab.guide.part.kind == DRIVE and not lab.guide.at_station(lab.guide.part)
        lab.guide.save_station(lab.ctx)
        assert "no drive to a loading station" in lab.guide.refusal(lab.ctx.t).detail
        lab.guide.save_base(lab.ctx)
        lab.ctx.t += 1.0
        lab.guide.save_base(lab.ctx)
        assert lab.process.saves == [("B20_J", CINDY)] and lab.process.station_saves == [], "the base offset, as ever"

    asyncio.run(workaround_on())
    lab, _saved = carried(monkeypatch)

    async def walk():
        await lab.ticks()
        guide = lab.guide
        _show_station_drive(lab)
        guide.prepare(lab.ctx)
        await lab.ticks()
        assert guide.procedure.waiting
        guide.save_base(lab.ctx)
        assert "waits for Go: Cancel it first" in guide.refusal(lab.ctx.t).detail
        guide.cancel(lab.ctx)
        await lab.ticks()
        # * The process plugin refuses a robot not live: nothing is kept, the parts stay.
        parts = guide.parts
        lab.process.request_save_station = lambda action, serial: ("not saved: 0806's state is 3.0 s old", {})
        guide.save_base(lab.ctx)
        lab.ctx.t += 1.0
        guide.save_base(lab.ctx)
        await lab.ticks()
        assert guide.parts is parts and "not saved: 0806&#x27;s state is 3.0 s old" in guide._notes.content
        del lab.process.request_save_station
        # * The bar placed: it was loaded at the station there is.
        placing = next(each for each in guide.parts if each.action == "B20_J" and guide._zeroes(each))
        lab.executor.done.setdefault("B20_J", set()).update(placing.done_keys)
        lab.ctx.t += 10.0
        guide.save_base(lab.ctx)
        assert "bar may be in the tools" in guide.refusal(lab.ctx.t).detail
        lab.ctx.t += 1.0
        guide.save_base(lab.ctx)
        assert lab.process.station_saves == [] and lab.process.stations == {}

    asyncio.run(walk())


def test_a_station_reset_while_its_drive_waits_for_go_is_not_driven_and_the_parts_wait(monkeypatch):
    """The parts are built again only once the drive ended; Go on the plan to the old station drives nowhere."""
    lab, _saved = carried(monkeypatch)
    lab.process.stations = {"B20_J": StationPick(2.0, -1.0, 0.0)}

    async def walk():
        await lab.ticks()
        guide = lab.guide
        part = _show_station_drive(lab)
        assert part.base == (2.0, -1.0, 0.0)
        guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.base_planner.requests[-1].goal == (2.0, -1.0, 0.0)
        before, parts = lab.bases[CINDY], guide.parts
        lab.process.request_reset_station("B20_J")
        await lab.ticks()
        assert guide.parts is parts and guide.procedure.waiting, "not built again while it waits"
        guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert lab.bases[CINDY] is before and "loading station" in guide.procedure.outcome.detail
        assert guide.part.base == (3.0, 0.5, 0.0) and guide.part.label == part.label

    asyncio.run(walk())


def test_plan_carry_again_plans_from_the_actions_own_station_and_says_a_carry_is_from_another(monkeypatch):
    """The carry is planned from the station the action loads at; one checked from elsewhere is flagged."""
    lab, _saved = carried(monkeypatch)
    monkeypatch.setattr(guide_module, "read_carry", lambda *_args: SavedCarry(
        Path("carry.json"), ("joint",), ((0.0,),), (3.0, 0.5, 0.0), (0.0,) * 7, "back"))

    async def walk():
        await lab.ticks()
        assert "carry from another station" not in lab.guide._carry_line.content
        lab.process.stations = {"B20_J": StationPick(1.0, -2.0, 0.5)}
        await lab.ticks()
        assert "carry from another station" in lab.guide._carry_line.content
        warned = lab.guide._carry_line.content
        # * At the guide's own free spot the same chip is only a note, in another colour.
        lab.process.stations = {"B20_J": StationPick(1.0, -2.0, 0.5, "", "guide: nearest free spot")}
        await lab.ticks()
        assert "carry from another station" in lab.guide._carry_line.content
        assert lab.guide._carry_line.content.count("#e67700") < warned.count("#e67700")
        lab.process.stations = {"B20_J": StationPick(1.0, -2.0, 0.5)}
        await lab.ticks()
        assert lab.guide.station(lab.ctx, "B20_J") == (1.0, -2.0, 0.5)
        other = next(action for action in lab.guide._station_parts if action != "B20_J")
        assert lab.guide.station(lab.ctx, other) == (3.0, 0.5, 0.0) and lab.guide.station(lab.ctx, "B20_R") is None
        lab.guide.plan_carry(lab.ctx)
        lab.ctx.t += 0.5
        lab.guide.plan_carry(lab.ctx)
        await lab.ticks()
        assert lab.guide._replan.running and lab.guide._replan.station == pytest.approx((1.0, -2.0, 0.5))

    asyncio.run(walk())


@pytest.mark.safety
def test_with_the_build_placed_the_carry_is_planned_and_compared_in_the_process_frame(monkeypatch):
    """The process as authored is what tamp plans in: the station goes there in that frame, and back for the chip."""
    lab, _saved = carried(monkeypatch)
    # * The build stands 1 m along x and a quarter turn on: the lab's station (3.0, 0.5, 0) is (0.5, -2.0, -90°) in it.
    lab.process.placement = Pose((1.0, 0.0, 0.0), tuple(Rotation.from_euler("z", math.pi / 2).as_quat()))
    monkeypatch.setattr(guide_module, "read_carry", lambda *_args: SavedCarry(
        Path("carry.json"), ("joint",), ((0.0,),), (0.5, -2.0, -math.pi / 2), (0.0,) * 7, "back"))

    async def walk():
        await lab.ticks()
        assert "carry from another station" not in lab.guide._carry_line.content, "the same spot, in the world"
        lab.guide.plan_carry(lab.ctx)
        lab.ctx.t += 0.5
        lab.guide.plan_carry(lab.ctx)
        await lab.ticks()
        assert lab.guide._replan.station == pytest.approx((0.5, -2.0, -math.pi / 2))

    asyncio.run(walk())


#: Four stations of each robot; from B20_J's drive with the bar (0.53, -3.07): S8 1.95 m, S5 1.98 m, S4, S6.
FOUR = {"S4": (2.4, -0.15, math.radians(-140.0)), "S5": (-1.45, -3.1, math.radians(30.0)),
        "S6": (0.1, 0.7, math.radians(-110.0)), "S8": (2.45, -3.4, math.radians(165.0))}
NO_ROOM_AT_S8 = "the turn comes within 25 cm of bars/B34"


def test_the_guide_chooses_the_nearest_station_with_room_when_the_station_drive_is_shown(monkeypatch):
    """Provisional, the nearest unchecked, until its turn; then checked once, in the loading posture; open till sent."""
    lab, _saved = carried(monkeypatch, FOUR)
    lab.rooms["S8"] = NO_ROOM_AT_S8

    async def walk():
        await lab.ticks()
        guide = lab.guide
        assert not guide.at_station(guide.part) and lab.room_checks == [], "nothing is checked up front"
        assert "station S8 (2.45, -3.40, 165°) · guide: nearest, not checked yet" in guide._carry_line.content
        assert _station_drive(guide).base == FOUR["S8"]
        assert guide._station_row.options == ("Auto", "S4", "S5", "S6", "S8") and guide._station_row.value == "Auto"
        assert guide._station_row._labels[0] == "Auto: S8"
        _show_station_drive(lab)
        await lab.ticks(6)
        assert lab.room_checks == [{"joint": 0.0}], "once, with the saved carry's first row"
        assert "station S5 (-1.45, -3.10, 30°) · guide: nearest with room" in guide._carry_line.content
        assert f"S8: {NO_ROOM_AT_S8}" in guide._carry_line.content, "what was passed over, on hover"
        assert guide.part.base == FOUR["S5"] and guide._station_row._labels[0] == "Auto: S5"
        assert lab.process.stations == {} and lab.process.open_stations["B20_J"].name == "S5", "still open"
        later = [each for each in guide.parts if guide.at_station(each) and each.action != "B20_J"]
        assert later and lab.room_checks == [{"joint": 0.0}], "no other action was checked"
        # * No station has room: the nearest, with why, and a warning; never a refusal.
        lab.rooms.update({name: f"the turn comes within 25 cm of {name}'s wall" for name in ("S4", "S5", "S6")})
        guide.pick_station(lab.ctx, "Auto")
        await lab.ticks()
        assert len(lab.room_checks) == 2, "Auto asks again"
        assert (f"station S8 (2.45, -3.40, 165°) · guide: nearest, no station has room to wiggle (S8: {NO_ROOM_AT_S8})"
                in guide._carry_line.content)
        assert guide.part.base == FOUR["S8"] and any("loads at S8" in line for line in lab.ctx.lines("warn"))
        guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.base_planner.requests[-1].goal == FOUR["S8"] and guide.procedure.waiting

    asyncio.run(walk())


def test_the_guide_chooses_a_free_spot_before_any_named_station_and_the_operators_pick_still_wins(monkeypatch):
    """Auto is the nearest free spot the wiggle has room at, kept like a station once its drive is sent.

    A spot without room is passed over; with none left the named stations are chosen from as before. A station the
    operator picks by name stays the action's own, and Auto looks for a spot again.
    """
    lab, _saved = carried(monkeypatch, FOUR)
    spot, second = (1.0, -2.0, 0.5), (1.5, -1.5, 1.0)
    lab.spots.update({"free spot 1": spot, "free spot 2": second})

    async def walk():
        await lab.ticks()
        guide = lab.guide
        assert "station S8 (2.45, -3.40, 165°) · guide: nearest, not checked yet" in guide._carry_line.content, \
            "no map is made up front: the nearest named station until its turn"
        _show_station_drive(lab)
        await lab.ticks(6)
        assert "station of B20_J (1.00, -2.00, 29°) · guide: nearest free spot" in guide._carry_line.content
        assert guide.part.base == spot and guide._station_row._labels[0] == "Auto: spot"
        assert guide._station_row.options == ("Auto", "S4", "S5", "S6", "S8") and guide._station_row.value == "Auto"
        assert lab.process.stations == {} and lab.process.open_stations["B20_J"].pose == spot, "still open"
        assert any("loads at a free spot (1.00, -2.00, 29°)" in line for line in lab.ctx.lines("info"))
        # * The first spot has no room now: the next one, and what was passed over on hover.
        lab.rooms["free spot 1"] = NO_ROOM_AT_S8
        guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.base_planner.requests[-1].goal == second and guide.procedure.waiting
        assert f"free spot 1: {NO_ROOM_AT_S8}" in guide._carry_line.content
        guide.press_go(lab.ctx)
        await lab.ticks(5)
        kept = StationPick(*second, "", "guide: nearest free spot")
        assert lab.process.stations == {"B20_J": kept} and guide.at_end(lab.ctx, guide.part)
        chosen = next(event for event in guide_events(lab) if event["event"] == "station chosen")
        assert (chosen["station"], chosen["base"], chosen["why"]) == ("", list(second), "nearest free spot")
        assert guide._station_row.value == "Auto" and guide._station_row._labels[0] == "Auto: spot"
        # * The operator's pick by name, as ever; then Auto again, no spot with room left: the named stations.
        guide.pick_station(lab.ctx, "S6")
        await lab.ticks()
        assert lab.process.stations == {"B20_J": StationPick(*FOUR["S6"], "S6", "operator")}
        assert guide._station_row.value == "S6" and guide._station_row._labels[0] == "Auto"
        lab.rooms["free spot 2"] = NO_ROOM_AT_S8
        guide.pick_station(lab.ctx, "Auto")
        await lab.ticks()
        assert "station S8 (2.45, -3.40, 165°) · guide: nearest with room" in guide._carry_line.content
        assert "no free spot has room (free spot 1: " in guide._carry_line.content
        assert guide.part.base == FOUR["S8"] and guide._station_row._labels[0] == "Auto: S8"

    asyncio.run(walk())


def test_the_guides_choice_is_kept_once_its_drive_is_sent_and_a_restart_keeps_it(monkeypatch):
    """Checked again before the drive is planned; from Go on it is the action's own, whatever the scene does."""
    lab, _saved = carried(monkeypatch, FOUR)

    async def walk():
        await lab.ticks()
        guide = lab.guide
        _show_station_drive(lab)
        await lab.ticks()
        lab.rooms["S8"] = NO_ROOM_AT_S8
        guide.prepare(lab.ctx)
        await lab.ticks()
        assert len(lab.room_checks) == 2 and lab.base_planner.requests[-1].goal == FOUR["S5"], "the scene as it is now"
        assert lab.process.stations == {}, "open until it is sent"
        guide.press_go(lab.ctx)
        await lab.ticks(5)
        kept = StationPick(*FOUR["S5"], "S5", "guide: nearest with room")
        assert lab.process.stations == {"B20_J": kept} and guide.at_end(lab.ctx, guide.part)
        assert guide.is_done(lab.ctx, guide.part, guide.index), "its result stays: the station did not move"
        chosen = next(event for event in guide_events(lab) if event["event"] == "station chosen")
        assert chosen["station"] == "S5" and chosen["why"] == "nearest with room"
        # * The scene changes, the part is shown again, the monitor restarts: S5 stays.
        del lab.rooms["S8"]
        lab.rooms["S5"] = "the turn comes within 25 cm of bars/B20"
        guide.look(lab.ctx, 1)
        await lab.ticks()
        guide.look(lab.ctx, -1)
        await lab.ticks()
        assert len(lab.room_checks) == 2 and guide.station(lab.ctx, "B20_J") == FOUR["S5"]
        assert "station S5 (-1.45, -3.10, 30°) · guide: nearest with room" in guide._carry_line.content
        assert guide._station_row.value == "Auto" and guide._station_row._labels[0] == "Auto: S5"
        lab.guide = AssemblyGuidePlugin()
        lab.guide.setup(lab.ctx)
        lab.guide.park_idle = False
        await lab.ticks()
        _show_station_drive(lab)
        await lab.ticks()
        assert lab.guide.station(lab.ctx, "B20_J") == FOUR["S5"] and len(lab.room_checks) == 2
        assert "station S5 (-1.45, -3.10, 30°) · guide: nearest with room" in lab.guide._carry_line.content

    asyncio.run(walk())


def test_done_at_the_station_keeps_the_guides_choice_without_a_drive(monkeypatch):
    """The robot stands at the chosen station already: Done on its drive makes the choice the action's own."""
    lab, _saved = carried(monkeypatch, FOUR)
    lab.bases[CINDY] = Pose((2.45, -3.4, 0.0), (0.0, 0.0, math.sin(math.radians(82.5)), math.cos(math.radians(82.5))))

    async def walk():
        await lab.ticks()
        _show_station_drive(lab)
        await lab.ticks()
        assert lab.guide.at_end(lab.ctx, lab.guide.part) and lab.process.stations == {}
        lab.guide.done(lab.ctx)
        await lab.ticks()
        assert lab.process.stations == {"B20_J": StationPick(*FOUR["S8"], "S8", "guide: nearest with room")}

    asyncio.run(walk())


def test_a_park_before_the_station_drive_keeps_no_station_and_the_drive_goes_to_the_one_checked(monkeypatch):
    """B50, 10 Dec: Alice's park drive, sent before Cindy's drive to the station, made the unchecked nearest her own.

    Now the park keeps nothing; the station drive's Prepare checks, and only its Go keeps the station checked.
    """
    lab, _saved = carried(monkeypatch, FOUR)
    lab.guide.park_idle = True
    lab.ctx.plugins["arm_planner"] = StowPlanner(lab.robots)
    lab.rooms["S8"] = NO_ROOM_AT_S8
    alice = robot_config("a200-0804")
    lab.alice.arms["ur_arm"].state.joint_positions.update(
        {f"ur_arm_{name}": float(value) for name, value in zip(UR_JOINT_NAMES, alice.arms[0].stow_joints)})

    async def walk():
        await lab.ticks()
        guide = lab.guide
        park = next(index for index, each in enumerate(guide.parts)
                    if each.action == "B20_J" and each.kind == PARK and each.robot == "a200-0804")
        guide._show(lab.ctx, park, select=False)
        await lab.ticks()
        guide.prepare(lab.ctx)
        await lab.ticks()
        assert guide.procedure.prompt.startswith("Drive alice (0804), park alice (0804)")
        guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert guide.is_done(lab.ctx, guide.parts[park], park) and lab.base_planner.requests[-1].goal == tuple(
            alice.park_pose)
        assert lab.process.stations == {} and lab.room_checks == [], "the park's drive keeps no station"
        assert not any(event["event"] == "station chosen" for event in guide_events(lab))
        # * The station drive's Prepare, at once in the tick it is shown (Auto, God): it checks before it plans.
        _show_station_drive(lab)
        guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.room_checks and lab.base_planner.requests[-1].goal == FOUR["S5"], "S8 has no room"
        guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert lab.process.stations == {"B20_J": StationPick(*FOUR["S5"], "S5", "guide: nearest with room")}

    asyncio.run(walk())


def test_a_station_changed_after_its_travel_to_load_makes_the_drive_and_the_parts_up_to_the_wiggle_to_do_again(
        monkeypatch):
    """B50, 10 Dec: driven to S8, loaded, no room to wiggle; Station › Auto chose S5: drive, travel, wiggle again."""
    lab, _saved = carried(monkeypatch, FOUR)

    async def walk():
        await lab.ticks()
        guide = lab.guide
        _show_station_drive(lab)
        index = guide.index
        await lab.ticks()
        guide.prepare(lab.ctx)
        await lab.ticks()
        guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert lab.process.stations["B20_J"].name == "S8"
        load, wiggle = guide.parts[index + 1], guide.parts[index + 2]
        assert load.routine is Routine.FREE_TO_LOAD and wiggle.kind == WIGGLE
        lab.executor.done.setdefault("B20_J", set()).update(load.done_keys)
        guide._outcomes[index + 2] = Check("failed", BAD, "no wiggle here: the turn comes within 25 cm of bars/B34")
        assert guide.is_done(lab.ctx, guide.part, index) and guide.is_done(lab.ctx, load, index + 1)
        assert guide.next_to_do(lab.ctx, index) == index + 2
        lab.rooms["S8"] = NO_ROOM_AT_S8
        guide.pick_station(lab.ctx, "Auto")
        await lab.ticks()
        assert guide.station(lab.ctx, "B20_J") == FOUR["S5"]
        assert not guide.is_done(lab.ctx, guide.part, index) and not guide.is_done(lab.ctx, load, index + 1)
        assert lab.executor.forgot[-1] == ("B20_J", load.done_keys) and index + 2 not in guide._outcomes
        assert guide.next_to_do(lab.ctx, index) == index, "God goes on from the drive, not the old wiggle failure"
        assert any("loading station changed" in line for line in lab.ctx.lines("info"))

    asyncio.run(walk())


def test_the_station_row_picks_a_named_station_for_the_shown_action_and_auto_gives_it_back(monkeypatch):
    """One press on the station drive: the action loads there, Prepare drives there; Auto lets the guide choose."""
    lab = Guide(monkeypatch)

    async def none():
        await lab.ticks()
        assert lab.guide._station_row.options == ("—",) and lab.guide._station_row.value is None, "always there"
        lab.guide.pick_station(lab.ctx, "—")
        assert "loads no bar at one" in lab.guide.refusal(lab.ctx.t).detail

    asyncio.run(none())
    lab, _saved = carried(monkeypatch, FOUR)

    async def walk():
        await lab.ticks()
        guide = lab.guide
        guide.pick_station(lab.ctx, "S4")
        assert "show drive to the loading station for B20_J first" in guide.refusal(lab.ctx.t).detail
        assert lab.process.stations == {}
        part = _show_station_drive(lab)
        index = guide.index
        await lab.ticks()
        guide.pick_station(lab.ctx, "S4")
        await lab.ticks()
        assert lab.process.stations == {"B20_J": StationPick(*FOUR["S4"], "S4", "operator")}, "this action only"
        assert guide.index == index and guide.part.label == part.label, "still shown"
        assert "station S4 (2.40, -0.15, -140°) · operator" in guide._carry_line.content
        assert guide._station_row.value == "S4" and guide._station_row._labels[0] == "Auto"
        assert all(each.base == FOUR["S8"] or each.action == "B20_J" or not guide.at_station(each)
                   for each in guide.parts if each.action in ("B20_J", "B21_J")), "no other action moved"
        checks = len(lab.room_checks)
        guide.prepare(lab.ctx)
        await lab.ticks()
        assert lab.base_planner.requests[-1].goal == FOUR["S4"] and len(lab.room_checks) == checks, "no choice to make"
        # * While its drive waits for Go the station stays.
        guide.pick_station(lab.ctx, "S5")
        assert "waits for Go: Cancel it first" in guide.refusal(lab.ctx.t).detail
        guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert guide.at_end(lab.ctx, guide.part) and guide.is_done(lab.ctx, guide.part, index)
        # * Auto: the guide chooses again, and the drive is to do again for the station it chooses.
        guide.pick_station(lab.ctx, "Auto")
        await lab.ticks()
        assert lab.process.stations == {} and len(lab.room_checks) == checks + 1
        assert "station S8 (2.45, -3.40, 165°) · guide: nearest with room" in guide._carry_line.content
        assert guide._station_row.value == "Auto" and not guide.is_done(lab.ctx, guide.part, index)
        # * A spot kept with Save base shows as custom, and custom picks nothing.
        guide.save_base(lab.ctx)
        lab.ctx.t += 1.0
        guide.save_base(lab.ctx)
        await lab.ticks()
        assert guide._station_row.options[-1] == "custom" and guide._station_row.value == "custom"
        guide.pick_station(lab.ctx, "custom")
        assert "pick a station by name" in guide.refusal(lab.ctx.t).detail
        # * The bar placed: it was loaded at the station there is.
        placing = next(each for each in guide.parts if each.action == "B20_J" and guide._zeroes(each))
        lab.executor.done.setdefault("B20_J", set()).update(placing.done_keys)
        guide.pick_station(lab.ctx, "S6")
        assert "bar may be in the tools" in guide.refusal(lab.ctx.t).detail and lab.process.stations["B20_J"].name == ""

    asyncio.run(walk())


def _travel_to_load(lab: Guide, monkeypatch) -> list:
    """Show B20_J's travel to load, its move made to run nowhere; the parts it ran."""
    ran = []

    async def execute(_ctx, part, _rehearse):
        ran.append(part.label)

    monkeypatch.setattr(lab.guide, "_execute", execute)
    monkeypatch.setattr(lab.guide, "at_end", lambda *_args: False)
    index = next(index for index, part in enumerate(lab.guide.parts)
                 if part.action == "B20_J" and part.routine is Routine.FREE_TO_LOAD)
    lab.guide._show(lab.ctx, index, select=False)
    return ran


def test_the_travel_to_load_asks_whether_the_tools_are_empty_until_the_operator_says_so(monkeypatch):
    """The first Prepare only asks; the second moves and is recorded. Asked again once the bar may be in the tools."""
    lab, _saved = carried(monkeypatch)

    async def walk():
        await lab.ticks()
        ran = _travel_to_load(lab, monkeypatch)
        guide, load = lab.guide, lab.guide.part
        guide.prepare(lab.ctx)
        await lab.ticks()
        assert ran == [] and "both tools empty" in guide.refusal(lab.ctx.t).detail
        assert guide._prepare.label == "Prepare?"
        lab.ctx.t += 0.5
        guide.prepare(lab.ctx)
        await lab.ticks()
        assert ran == [load.label]
        assert ("guide", "tools empty") in [(event, fields["data"]["event"]) for event, fields in lab.run.records
                                            if event == "guide"]
        lab.ctx.t += 10.0
        guide.prepare(lab.ctx)
        await lab.ticks()
        assert ran == [load.label] * 2, "said once for the action: no question"
        # * A box of the part placing the bar ticked: the bar may be in the tools again.
        place = next(index for index, part in enumerate(guide.parts) if part.action == "B20_J" and guide._zeroes(part))
        guide._show(lab.ctx, place, select=False)
        await lab.ticks()
        guide._hand.boxes[0].value = True
        await lab.ticks()
        guide._show(lab.ctx, guide.parts.index(load), select=False)
        lab.ctx.t += 10.0
        guide.prepare(lab.ctx)
        await lab.ticks()
        assert ran == [load.label] * 2 and "both tools empty" in guide.refusal(lab.ctx.t).detail

    asyncio.run(walk())


def test_auto_stops_at_a_travel_to_load_the_operator_did_not_confirm_empty_and_god_answers(monkeypatch):
    """Auto never answers the question itself: it ends there, saying what to do. God, in a full simulation, does."""
    lab, _saved = carried(monkeypatch)

    async def walk():
        await lab.ticks()
        ran = _travel_to_load(lab, monkeypatch)
        lab.guide.mode = AUTO
        lab.guide.prepare(lab.ctx)
        lab.ctx.t += 0.5
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert ran == [] and lab.guide.mode == OFF
        assert "both tools empty" in lab.guide._auto_end.detail and "Prepare twice" in lab.guide._auto_end.detail
        lab.guide.mode = GOD
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        assert ran == [lab.guide.part.label] and "B20_J" in lab.guide._tools_empty

    asyncio.run(walk())


def test_a_base_target_changed_while_the_drive_waits_for_go_is_not_driven(monkeypatch):
    """The drive planned to the base offset; it is reset while Go waits: Go drives nowhere and says to prepare again."""
    lab = Guide(monkeypatch)

    async def walk():
        await lab.ticks()
        part = lab.guide.part
        lab.process.base_offsets[part.action] = (200.0, 0.0, 0.0)
        before = lab.bases[CINDY]
        lab.guide.prepare(lab.ctx)
        await lab.ticks()
        lab.process.request_base_offsets({})
        lab.guide.press_go(lab.ctx)
        await lab.ticks(5)
        assert lab.bases[CINDY] is before and "changed while" in lab.guide.procedure.outcome.detail

    asyncio.run(walk())


def test_a_carry_planned_again_that_finds_none_or_is_stopped_leaves_the_saved_carry(monkeypatch):
    """No carry found: a warning with tamp's reason, the saved carry's class as it was; Stop planning: the same."""
    lab, _saved = carried(monkeypatch)

    async def press_twice():
        lab.guide.plan_carry(lab.ctx)
        lab.ctx.t += 0.5
        lab.guide.plan_carry(lab.ctx)
        await lab.ticks()

    async def walk():
        await lab.ticks()
        lab.guide.loading_class = "vertical"
        await press_twice()
        lab.guide._replan.end(2, Refused("no loading pose of this class is reached from the insert start"))
        await lab.ticks()
        end = lab.guide._replan_end
        assert (end.label, end.level) == ("no new carry", WARN) and "class vertical" in end.detail
        assert "no loading pose of this class" in end.detail and "class horizontal" in lab.guide._carry_line.content
        lab.ctx.t += 10.0
        await press_twice()
        assert lab.guide._replan.running and lab.guide._replan_end is None
        lab.guide.stop_carry(lab.ctx)
        await lab.ticks()
        assert "stopped" in lab.guide._replan_end.detail and not lab.guide._carry_plan.disabled

    asyncio.run(walk())


def test_a_park_never_goes_to_the_base_offset_of_the_action(monkeypatch):
    """Alice's park before Cindy's action: to her parked pose, though that action has a base offset."""
    lab = Guide(monkeypatch)
    lab.guide.park_idle = True

    async def walk():
        await lab.ticks()
        part = next(each for each in lab.guide.parts if each.kind == PARK)
        lab.process.base_offsets[part.action] = (300.0, 0.0, 0.0)
        monkeypatch.setattr(lab.guide, "at_end", lambda *_args: False)
        lab.guide._owner = part
        task = asyncio.ensure_future(lab.guide._drive(lab.ctx, part))
        await lab.ticks()
        task.cancel()
        assert lab.base_planner.requests[-1].goal == part.base

    asyncio.run(walk())


def test_a_new_run_or_a_reopened_action_starts_its_parts_afresh(monkeypatch):
    """Boxes ticked, how a part ended and the IK solution passed over are gone; another action's stay."""
    lab = Guide(monkeypatch)

    async def walk():
        await to_the_bar_by_hand(lab)
        guide, hand = lab.guide, lab.guide.kinds[HAND]
        lab.run.view.folder = "runs/1"
        await lab.ticks()

        def leave() -> None:
            """What a try leaves."""
            hand.tick_all()
            guide._outcomes[guide.index] = Check("failed", WARN, "it failed")
            guide._ik_skip = (guide.part, 1)

        leave()
        assert hand.ticked and guide.ik_skip(guide.part) == 1
        lab.run.view.folder = "runs/2"
        await lab.ticks()
        assert not hand.count[0] and not guide._outcomes and guide.ik_skip(guide.part) == 0
        leave()
        lab.run.view.statuses["B20_J"] = DONE
        await lab.ticks()
        lab.run.view.statuses["B20_J"] = "pending"
        await lab.ticks()
        assert not hand.count[0] and not guide._outcomes and guide.ik_skip(guide.part) == 0

    asyncio.run(walk())


def test_a_drive_flagged_by_a_part_that_then_ran_is_good_again(monkeypatch):
    """The approach found no goal (the drive flagged), then ran, e.g. to another IK solution: the flag goes."""
    lab = Guide(monkeypatch, "B21_H_approach")

    async def walk():
        await lab.ticks()
        guide = lab.guide
        part = next(each for each in guide.parts if each.label == "B21_H_approach: approach")
        guide._show(lab.ctx, guide.parts.index(part), select=False)
        assert "not good" in guide._flag_drive_before(part, "no goal")
        drive, = guide._flagged
        assert drive in guide.undone_before(lab.ctx, guide.index)

        async def execute(_ctx, each, _rehearse):
            lab.executor.done.setdefault(each.action, set()).update(each.done_keys)

        monkeypatch.setattr(guide, "_execute", execute)
        monkeypatch.setattr(guide, "at_end", lambda *_args: False)
        guide._start(lab.ctx, part)
        await lab.ticks()
        assert not guide._flagged and guide.is_done(lab.ctx, guide.parts[drive], drive)

    asyncio.run(walk())


class Ghost:
    """A preview robot that keeps the joints it shows and what hangs on it."""

    def __init__(self):
        """Hidden, holding nothing."""
        self.shown, self.held = None, {}

    def show(self, _base, joints, parts=None):
        """Keep the joints."""
        self.shown = dict(joints)

    def hide(self):
        """Hidden."""
        self.shown = None

    def hold(self, bodies):
        """Keep what hangs on it; every link exists."""
        self.held = dict(bodies)
        return []


def test_a_previewed_carry_shows_the_bar_on_the_preview_robot_and_its_grasp_in_the_plots(monkeypatch):
    """The bar and its joint halves ride on the preview robot; the plots get the path, the grasp and the time's line."""
    lab, _saved = carried(monkeypatch)
    ghost = lab.guide._ghosts[CINDY] = Ghost()
    names = tuple(arm_joint_names("left_ur_arm") + arm_joint_names("right_ur_arm"))
    rows = np.zeros((4, 12))
    rows[:, 0] = (0.0, 0.2, 0.4, 0.6)  # only the left shoulder turns: the two tools drift apart
    path = TimedPath(np.array([0.0, 1.0, 2.0, 3.0]), rows)

    async def walk():
        await lab.ticks()
        values, _steps, position, axes = lab.ctx.gui.of_kind("uplot")[-4:]
        assert lab.guide._plots_panel.calls == ["minimize"] and len(values.data[0]) == 1, "empty, minimized"
        part = next(part for part in lab.guide.parts if part.label == "B20_J_transfer: transfer with the bar")
        waiting = asyncio.ensure_future(asyncio.sleep(1000.0))
        lab.guide.procedure._task, lab.guide._owner = waiting, part
        lab.guide._previewing = ("joints", CINDY, names, lab.bases[CINDY])
        lab.guide.procedure.preview_path, lab.guide.procedure.preview = path, 1.5
        await lab.ticks()
        await asyncio.sleep(0.5)  # the grasp is measured on a worker thread
        await lab.ticks()
        assert "bars/B20" in ghost.held and any(body.startswith("joints/") for body in ghost.held)
        assert all(link.endswith("_tool0") or "tool" in link for link, _pose, _shape in ghost.held.values())
        assert ghost.shown[names[0]] == pytest.approx(0.3), "halfway between the second and third waypoint"
        assert lab.guide._plots_panel.calls[-1] == "expand" and len(values.data) == 13 and len(values.data[0]) == 4
        at_waypoints, between = position.data[1], position.data[2]
        assert list(position.data[0]) == [0.0, 1.0, 2.0, 3.0] and at_waypoints[0] == 0.0 and at_waypoints[-1] > 100.0
        assert np.all(between >= at_waypoints) and between[0] > 0.0, "the first waypoint's neighbours drift already"
        assert max(axis[-1] for axis in axes.data[1:]) > 10.0, "the tool's axes have turned with the shoulder"
        for plot in (values, position, axes):
            assert plot.axes[-1]["splits"] == (1.5,), "the line at the Preview time"
        # * The preview over: the bar is off the preview robot, the plots are empty and have no line.
        lab.guide.procedure.preview_path = None
        await lab.ticks()
        assert ghost.held == {} and ghost.shown is None and len(values.data[0]) == 1 and len(values.axes) == 2
        waiting.cancel()

    asyncio.run(walk())
