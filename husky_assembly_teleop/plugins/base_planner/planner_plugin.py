"""
The headless base planner: plans a base path on request, sends it to the onboard follower, and records both.

Its panel is `panel.BasePlannerPanel`; other plugins use it as `BasePlannerContract`.

- Commit sends the path to the robot's onboard path follower (crl_husky `pure_pursuit`), geometric, capped at the
  planning speeds, and follows the run until the follower is done.
- A robot with its arms out of stow uses its newest wiggle, if that holds (`BaseWiggleContract`): a follower that
  takes a model with a path drives with the wiggle's turning centre as xICR, its left offset as yICR and its
  steering efficiency (planned so, sent with the path); else it keeps its own model and the path as followed is
  checked around the wiggle's turning centre and left offset. Without base_wiggle loaded, the model's.
- With `record` in the request, every plan attempt is saved under the experiment's name, found or not, and a
  committed plan's run is added to it once the follower is done (`recording`,
  doc/experiments/base_planner_manual.md). An attempt counts for the request's task when it starts at the task's
  start and aims at its target.
"""

from __future__ import annotations

import asyncio
import math
import threading
import time
from contextlib import nullcontext
from dataclasses import asdict, dataclass, replace
from typing import TYPE_CHECKING, Any, Callable

import numpy as np
from crl_husky.follower_path import FollowerPath

from ...config import short_serial
from ...drive import drive_folder, folder_name, started_at
from ...plugin_api import signals
from ...plugin_api.concurrency import WaitTimeout
from ...plugin_api.context import PluginContext
from ...plugin_api.plugin import register
from ...plugin_api.trace import Trace
from ...robot_interface.base import BaseInterface
from ...robot_interface.soft_stop import MotionRefused
from ...shared.base_planner_contract import BasePlanRequest
from ...shared.base_wiggle.store import Holding
from ...shared.base_wiggle.wiggle import WiggleSettings
from ...shared.planner.planner_search import PlanResult, TIME_LIMIT
from ...shared.planner.plan import Plan
from ...shared.planner.planner_search import Search, WAIT_MARGIN, unmeasured, with_guesses
from ...shared.planner.planner_service import PlannerService
from ...ui.pose_input import yaw_from_xyzw
from ...ui.style import hover
from ...world.checks import BAD, GOOD, WARN, Check
from ...world.clearance import ALL_ARMS, BASE_DRIVE, BASE_PLAN_DISTANCE, ClosePart
from ...world.follower import path_check
from ...world.freeze import take_basis
from ...world.kinematics import STOW_TOLERANCE, from_stow
from scaffolding_assembly_core.ids import robot_id
from .path import MAX_LINEAR_SPEED, BasePath, slowed, turn_cap
from .algorithms import ALGORITHMS, Algorithm, Debug
from .algorithms.base import planned_model
from ...shared.recordings.runs import load_description, save_recording, write_description
from .recording import RECORDING_FOLDER, attempt_folder, save_plan
from .tasks import BY_NAME, TASK_ORIGIN
# * The search and its steps live in `search`; their names stay importable from here.
from .search import (ARRIVAL_SLACK, GOAL_GIVE, GOAL_SHIFT, GOAL_STEP, GOAL_TURN,  # noqa: F401
                     GOAL_TURN_STEP, NARROW_STEP, TRACE_AHEAD, TRACE_TURN, end_margins, kept_margin,
                     narrowed, roomier_goal, search_base, trace_indices)
from .world import PlanningWorld

if TYPE_CHECKING:
    from ...shared.base_wiggle_contract import BaseWiggleContract
    from ...shared.process_contract import ProcessContract

#: The plan goes stale once the base moves this far from its planned start.
STALE_POSITION = 0.05              # m
STALE_YAW = math.radians(3.0)      # rad
#: The plan is for the arms as they are: it goes stale once a joint moves this far from where it was planned.
STALE_JOINT = math.radians(2.0)    # rad

#: A run ends after the planned duration times RUN_FACTOR plus RUN_MARGIN seconds, done or not; the recording then
#: goes on for SETTLE seconds, while the robot comes to a stop.
RUN_FACTOR = 2.0
RUN_MARGIN = 10.0
SETTLE = 2.0

#: The experiment name for an empty one.
DEFAULT_EXPERIMENT = "default"
#: How a plan made with a wiggle drives, for its plan line, run chip and record (`wiggle_mode`).
WIGGLE_MODEL = "the follower drives with the wiggle's model"
OWN_MODEL = "the follower keeps its own model (it takes none with a path)"
#: An attempt counts for its task when it starts this close to the task's start and aims at the task's target.
TASK_POSITION = 0.10           # m
TASK_YAW = math.radians(10.0)  # rad


def send_to_onboard_follower(base: BaseInterface, path: BasePath) -> int:
    """Hand a path to a robot's onboard path follower, replacing the one it follows.

    ? Geometric: the follower sets its own pace, capped at the planning speeds so it is never faster than the preview.

    Args:
        base: The robot's base.
        path: The path to follow.

    Returns:
        int: The path's id, as in the follower's reports.

    Raises:
        ValueError: If the path holds a value that is not finite, or it was planned with a robot model for the follower
            (`BasePath.follower_model`) and the follower takes none now; nothing is sent.
    """
    if path.follower_model is not None and not base.takes_model:
        raise ValueError("planned for a follower that takes the wiggle's model, but it takes none now: plan again")
    return base.send_path(*path.points.T, None, MAX_LINEAR_SPEED, path.turn_speed, path.speed_scale,
                          model=path.follower_model)


@dataclass(eq=False)
class Run:
    """The last commit to one robot, for its panel: the path sent, the robot's samples, and how it ended.

    Nothing sent (refused): no path, and `ended` says why.
    """

    #: The follower's cut of the path sent, its id, and the ROS time it went out.
    path: FollowerPath | None = None
    path_id: int | None = None
    sent_at: float = 0.0
    trace: Trace | None = None
    #: How the run ended, once it did; until then the follower's reports tell (`path_check`).
    ended: Check | None = None
    #: The ROS time it ended, once it did.
    ended_at: float | None = None


@register
class BasePlannerPlugin(PlannerService[BasePlanRequest]):
    """Plans base paths in a private PyBullet world, sends them to the onboard follower, and records them."""

    name = "base_planner"
    experimental = True
    worker_name = "base-plan"
    progress_name = "base planner"
    # * The follower takes a new path at any time: a new commit to a driving robot replaces its path.
    replaces_running = True
    kind = BASE_DRIVE
    # * For the selected process step, recorded with each attempt and needed for a process task to count.
    requires = ("process",)
    # * A robot's turning centre with its arms out of stow, if wiggled.
    uses = ("base_wiggle",)

    def __init__(self):
        """No plan and nothing sent yet."""
        super().__init__()
        # ! Worker thread only (sync, search, close).
        self._world = PlanningWorld()
        self._algorithms: list[Algorithm] = [algorithm() for algorithm in ALGORITHMS]
        #: The last commit to each robot, by serial, for its run chip and floor drawing; none before a commit.
        self._runs: dict[str, Run] = {}
        # The last search's debug record, once it returned.
        self._debug: Debug | None = None
        #: The panel's Debug view box: while ticked, every search records, whoever asked for it (e.g. the guide).
        self.debug_view = False
        #: The panel's settings widgets by algorithm label, set by the panel: a request plans with them where it
        #: brings no value of its own, whoever asked (e.g. the guide). None without a panel: the defaults.
        self.panel_settings: Callable[[str], dict[str, Any]] | None = None
        # The ready plan's setup, planning time and recorded folder (None if not recorded), for its run.
        self._plan_record: dict | None = None
        # The ready plan's path and the joints it was planned with, for `stale_reason`; `forget` drops them.
        self._start_joints: tuple[BasePath, dict[str, float]] | None = None
        # The ready plan's path and the wiggle asked about for it (`wiggle_used`); `forget` drops them.
        self._wiggle: tuple[BasePath, Holding | None] | None = None
        # Where attempts are recorded; None if the Drive folder is missing.
        self._recordings = None

    def setup(self, ctx: PluginContext) -> None:
        """Find the folder attempts are recorded in."""
        super().setup(ctx)
        try:
            self._recordings = drive_folder(ctx.config.drive_root, RECORDING_FOLDER)
        except FileNotFoundError as error:
            ctx.log_warn(f"base planner: runs cannot be recorded: {error}")

    # --- --- --- --- --- PLANNER SERVICE --- --- --- --- ---

    def make_search(self, ctx: PluginContext, request: BasePlanRequest, abort: threading.Event) -> Search:
        """Search from the robot's current pose to the request's goal, in the tick's snapshot."""
        serial, start, goal = request.serial, floor_pose(ctx, request.serial), tuple(request.goal)
        try:
            algorithm, settings = self._algorithm(request)
        except ValueError as error:
            reason = str(error)
            return Search(label=f"plan {short_serial(serial)}", message=f"planning for {short_serial(serial)}…",
                          work=lambda: PlanResult(None, reason, 0.0), time_limit=WAIT_MARGIN,
                          accepted=lambda _result: ("", False))
        # * Settings off their defaults go in the plan's line: a changed panel setting is never silent.
        changed = _changed_note(settings, self._defaults(algorithm))

        def heard(note: str) -> None:
            """The search's notes as its progress: a direction is a step of TIME_LIMIT, the others a sign of life."""
            if abort.is_set():
                return
            direction, _, again = note.partition(" again, ")
            if not note.startswith("search "):
                self.progress.alive()
            elif again:
                self.progress.note(f"again, {again.split(':')[0]}")
            else:
                self.progress.step(direction, TIME_LIMIT)

        debug = Debug(on=request.debug or self.debug_view, heard=heard)
        # * Take the snapshot here, on the main thread; the worker syncs from it.
        # * The robot is planned as it is: its arms, and what it holds.
        snapshot, guessed = with_guesses(ctx.scene.snapshot, robot_id(serial))
        config = next(robot for robot in ctx.config.robots if robot.serial == serial)
        # * Without a follower model chosen, plan with the one the robot's follower assumes.
        settings = replace(settings, follower_model=settings.follower_model or config.base_model)
        away = from_stow(snapshot.robots[robot_id(serial)], config)
        settings, wiggle = self._wiggled(ctx, serial, settings, away)
        follower_model = None if settings.follower_wiggle is None else _sent_model(settings, wiggle.wiggle.time)
        if request.record and away > STOW_TOLERANCE:
            guessed = guessed + [f"arm {math.degrees(away):.0f}° from its stow pose, where experiments hold it"]
        guess = f" (guessed: {'; '.join(guessed)})" if guessed else ""
        if guessed:
            ctx.log_warn(f"planning for {serial} from a guess: {'; '.join(guessed)}")
        # * With `record`, the attempt gets its folder now; the worker saves it, found or not.
        environment, task = self._environment(ctx, serial), self._task_of(ctx, request.task, start, goal)
        setup = {"experiment": folder_name(request.experiment, DEFAULT_EXPERIMENT), "task": task, "robot": serial,
                 "environment": environment, "started": started_at(),
                 "conditions": {"task_origin": list(TASK_ORIGIN), "process_step": self._process_index(ctx),
                                "arm_from_stow": math.degrees(away),
                                "wiggle": _wiggle_record(wiggle, follower_model, settings),
                                "speed_caps": {"linear": MAX_LINEAR_SPEED, "angular": turn_cap(settings)}},
                 "algorithm": algorithm.label, "settings": asdict(settings), "start": list(start),
                 "goal": list(goal), "guessed": guessed}
        folder = None
        if request.record and self._recordings is not None:
            try:
                folder = attempt_folder(self._recordings, setup["experiment"], serial, task, environment)
            except OSError as error:
                ctx.log_error(f"base planner: attempt not recorded: {error}")
        # The worker's error saving the attempt, for the main thread to log.
        not_saved: list[str] = []
        # The other robots not measured and their stand-ins, from the worker (`search_base`).
        others: list[str] = []
        # How the target moved for room, from the worker (`roomier_goal`); empty if it did not.
        moved: list[str] = []
        # A failed search's full story, from the worker, for the log; the plan's message keeps only its headline.
        detail: list[str] = []

        def work() -> PlanResult:
            # * Only an absent robot is left with problems; an untracked base or unknown joints were guessed.
            problems = snapshot.robots[robot_id(serial)].acting_problems()
            if problems:
                why = f"{short_serial(serial)} can't be planned for: {'; '.join(problems)}"
                result, world = PlanResult(None, why, 0.0), None
            else:
                world = self._world
                found = search_base(world, snapshot, serial, start, goal, algorithm, settings, abort, debug)
                result = found.result
                if result.path is not None and follower_model is not None:
                    result = replace(result, path=replace(result.path, follower_model=follower_model))
                others[:] = setup["stand_ins"] = list(found.stand_ins)
                moved[:] = [found.moved] if found.moved else []
                setup["goal_planned"] = list(found.goal)
                setup["close"] = dict(found.close)
                detail[:] = [result.detail] if result.path is None and result.detail else []
            if folder is not None:
                try:
                    save_plan(folder, world, robot_id(serial), setup, result, debug.notes, debug.layers)
                except OSError as error:
                    not_saved.append(str(error))
            return result

        def finished() -> None:
            self._debug = debug
            for line in others:
                ctx.log_warn(f"planning for {serial}: {line}")
            if not_saved:
                ctx.log_error(f"base planner: plan not saved: {not_saved[0]}")
            if detail:
                ctx.log_warn(f"no path for {short_serial(serial)}: {detail[0]}")

        def accepted(result: PlanResult) -> tuple[str, bool]:
            self._plan_record = {"folder": folder, "setup": setup, "seconds": result.seconds}
            self._start_joints = (result.path, dict(snapshot.robots[robot_id(serial)].joints))
            self._wiggle = (result.path, wiggle)
            path, how = result.path, algorithm.label + (" (straight)" if result.direct else "")
            stand_ins = f" ({unmeasured(others)})" if others else ""
            shift = f"; {moved[0]}" if moved else ""
            slow = ("" if settings.turn_speed is None else
                    f", turns at most {math.degrees(settings.turn_speed):.0f}°/s as the wiggle did")
            wiggled = (f"; xICR {_wiggle_x_icr(settings) * 100:+.1f} cm from the wiggle, {wiggle_mode(path)}{slow}"
                       if wiggle is not None and wiggle.holds else "")
            found_with = f"; {result.detail}" if result.detail else ""
            return (f"{how}: {path.length:.2f} m, {path.duration:.1f} s, found in {result.seconds:.1f} s{guess}"
                    f"{stand_ins}{shift}{wiggled}{changed}{found_with}{close_note(path, settings.margin)}"), \
                bool(guessed or others or path.close or moved)

        return Search(label=f"plan {serial}", message=f"planning for {short_serial(serial)}…{guess}", work=work,
                      # * The lattice searches both ways, each up to TIME_LIMIT; twice when the target as asked has
                      #   no path and it is tried moved for room (`search_base`).
                      time_limit=4.0 * TIME_LIMIT + WAIT_MARGIN, accepted=accepted, finished=finished)

    def stale_reason(self, ctx: PluginContext, plan: Plan[BasePlanRequest]) -> str:
        """Stale once the base moves away from the plan's start, or an arm moves from where it was planned."""
        moved, turned = _offset(floor_pose(ctx, plan.request.serial), plan.path.start)
        if moved > STALE_POSITION or turned > STALE_YAW:
            return (f"the robot moved {moved * 100:.1f} cm, {math.degrees(turned):.1f}° since planning (replans beyond "
                    f"{STALE_POSITION * 100:.0f} cm or {math.degrees(STALE_YAW):.0f}°)")
        if self._start_joints is not None and self._start_joints[0] is plan.path:
            now = ctx.kinematics.joints(plan.request.serial)
            if any(abs(math.remainder(now[name] - value, math.tau)) > STALE_JOINT
                   for name, value in self._start_joints[1].items() if name in now):
                return f"the arm moved since planning (replans beyond {math.degrees(STALE_JOINT):.0f}°)"
        return ""

    def forget(self, plan: Plan[BasePlanRequest]) -> None:
        """The debug record goes with the plan; a sent path keeps driving (Stop all stops it), and stays drawn."""
        self._debug = None
        self._plan_record = None
        self._start_joints = None
        self._wiggle = None

    def commit_refused(self, plan: Plan[BasePlanRequest], message: str) -> None:
        """A commit refused before `execute` ran (e.g. another plugin holds the lease): its run chip says refused."""
        self._refused(self._ctx, plan.request.serial, message)

    def wiggle_used(self, plan: Plan[BasePlanRequest]) -> Holding | None:
        """The wiggle asked about when `plan` was made: it was checked with its turning centre if it held.

        None if none was asked about: the arms were stowed, or base_wiggle is not loaded.
        """
        return self._wiggle[1] if self._wiggle is not None and self._wiggle[0] is plan.path else None

    def wiggle_holding(self, ctx: PluginContext, serial: str) -> Holding | None:
        """Whether `serial`'s newest wiggle holds now, for its arms as they are; None without the base_wiggle plugin.

        ! `ctx`'s plugin must name base_wiggle in its `uses`.
        """
        try:
            wiggles: BaseWiggleContract = ctx.require("base_wiggle")
        except KeyError:
            return None
        return wiggles.holding(ctx, serial)

    def run_check(self, ctx: PluginContext, serial: str) -> Check | None:
        """The run chip of `serial`'s last commit: how it ended, else how the follower does; None before a commit."""
        run = self._runs.get(serial)
        if run is None:
            return None
        return run.ended or self._path_check(ctx, serial, run.path_id, run.sent_at)

    # --- --- --- --- --- RUN (task) --- --- --- --- ---

    async def execute(self, ctx: PluginContext, plan: Plan[BasePlanRequest],
                      answer: Callable[[bool, str], None]) -> None:
        """Send the plan to the follower, then record the robot until the follower is done; save it if recorded.

        Recording and, committed with Clearance ticked, a clearance start before the send (`commit_clearance`): a
        soft stop within STOP_DISTANCE, or half the plan's margin when that is below BASE_PLAN_DISTANCE, and within
        half of what the path keeps from each object it comes closer to (`close_parts`), so a path followed a little off
        does not trip it; a start already that close refuses it. Not checked against itself: the arms stand still.
        Refused while the base may not follow a path.
        With the robot itself in `unknown_allowed` (Commit's second press), its unknown arms are checked where last
        seen, else stowed.

        ? The margin is no stopping distance: at the planning speed the robot rolls ~10 cm after a trip. Revisit
          with the speed-aware clearance (tasks/2026-10-21_collision_view.md, follow-ups).
        """
        request, path, record = plan.request, plan.path, self._plan_record
        serial = request.serial
        robot, allowed = ctx.world.robots[serial], self.unknown_allowed(plan)
        # * The last run's chip goes: every way out below sets this run's, or none for a replaced commit.
        self._runs.pop(serial, None)
        if problem := robot.base.follow_problem():
            answer(False, f"{short_serial(serial)}: {problem}")
            self._refused(ctx, serial, f"{short_serial(serial)}: {problem}")
            return
        sent_id, sent_at, started = None, ctx.now(), started_at()
        outcome, rec, clearance, run = "stopped", None, None, None
        try:
            with ctx.record(signals.base_floor_pose(robot), signals.follower_position_error(robot),
                            signals.follower_yaw_error(robot), signals.follower_command(robot),
                            signals.follower_progress(robot), signals.follower_command(robot, every_message=True),
                            signals.follower_state(robot, every_message=True),
                            signals.base_floor_pose(robot, every_message=True),
                            signals.wheel_odometry(robot, every_message=True)) as rec, \
                    self.commit_clearance(ctx, plan, unknown_arms=ALL_ARMS if robot_id(serial) in allowed else (),
                                          check_self=False) as clearance, \
                    self._arms_still(ctx, request):
                await self.first_check(ctx, clearance)
                try:
                    sent_id = send_to_onboard_follower(robot.base, path)
                except ValueError as error:
                    answer(False, f"{short_serial(serial)}: {error}")
                    self._refused(ctx, serial, f"{short_serial(serial)}: {error}")
                    return
                sent_at = ctx.now()
                run = self._runs[serial] = Run(FollowerPath.from_poses(*path.points.T, None, path.speed_scale), sent_id,
                                               sent_at, rec)
                scaled_as = getattr(robot.base, "scaled_as", "")
                line = (f"base path {sent_id} sent to {serial}: {path.length:.2f} m, {len(path.points)} waypoints"
                        + (f", slowed {scaled_as}" if scaled_as else "")
                        + (f", model {path.follower_model['name']}" if path.follower_model is not None else ""))
                # * An old follower drives the whole path at the slowest scale: it takes that long.
                whole = path.speed_scale is not None and scaled_as.startswith("whole path")
                (ctx.log_warn if whole else ctx.log_info)(line)
                answer(True, f"sent to {short_serial(serial)}'s follower (path {sent_id})")
                duration = (slowed(path, np.full(len(path.points), path.speed_scale.min())).duration if whole
                            else path.duration)
                limit = duration * RUN_FACTOR + RUN_MARGIN
                try:
                    # * Under way is WARN (sent or following); done, aborted, replaced or silent ends the run.
                    await ctx.wait_until(lambda: self._path_check(ctx, serial, sent_id, sent_at).level != WARN,
                                         timeout_s=limit, description="the follower to finish")
                    check = self._path_check(ctx, serial, sent_id, sent_at)
                    # * A finished run's outcome is "done" alone: the analysis counts it by that word.
                    outcome = check.label if check.level == GOOD else f"{check.label}: {check.detail}"
                except WaitTimeout:
                    outcome = "timed out: still following"
                    check = Check("timed out", BAD, f"{short_serial(serial)} still followed the path after "
                                                    f"{limit:.0f} s; its path was stopped")
                    robot.base.stop_path()
                self._end(ctx, serial, run, check)
                await ctx.sleep(SETTLE)
        except asyncio.CancelledError:
            if refusal := self.start_refusal(clearance):
                answer(False, refusal)
                ctx.log_warn(f"not sent: {refusal}")
            # ! Stop the path, unless a new commit replaces this run: its path replaces this one on the follower.
            # * Cancelled while settling, the run had ended: its outcome and chip stay.
            if run is None or run.ended is None:
                outcome = "replaced by a new commit" if self.replaced() else "stopped"
                if clearance is not None and clearance.problem:
                    outcome = f"{'refused' if clearance.refused else 'soft stopped'}: {clearance.problem}"
                if not self.replaced():
                    self._end(ctx, serial, run, self.cancelled_check(ctx, serial, serial, clearance,
                                                                     "the commit was cancelled; the follower stopped"))
            if sent_id is not None and not self.replaced():
                robot.base.stop_path()
            raise
        except Exception as error:
            if run is None and isinstance(error, MotionRefused):  # e.g. the clearance cannot check the robot
                self._refused(ctx, serial, str(error))
            else:
                self._end(ctx, serial, run, Check("failed", BAD, hover(f"{short_serial(serial)}: {error}")))
            raise
        finally:
            if sent_id is not None:
                ctx.log_info(f"base path {sent_id} on {serial}: {outcome}")
                if request.record and self._recordings is not None and rec is not None and len(rec):
                    self._save(ctx, request, path, rec, outcome, started, sent_at, record or {})

    def _arms_still(self, ctx: PluginContext, request: BasePlanRequest):
        """A freeze on the robot's own arms for a drive that carries something (`arms_still`); else nothing.

        ! An arm that moves cancels the commit, which stops the path: the clearance never checks the robot against
          itself, and what the arms carry was planned where they stood.
        """
        if not request.arms_still:
            return nullcontext()
        arms = [(request.serial, name) for name in ctx.world.robots[request.serial].arms]
        return ctx.freeze(take_basis(ctx.world, ctx.now(), arms=arms))

    def _save(self, ctx: PluginContext, request: BasePlanRequest, path: BasePath, rec: Trace, outcome: str,
              started: str, sent_at: float, plan: dict) -> None:
        """Add a run to its plan's attempt: recording.npz (per tick and per message, and the path), and the run.

        The run goes into the attempt's experiment.json.

        A plan not recorded, or committed a second time, gets a folder of its own with what is known of the plan.
        """
        serial = request.serial
        follower = ctx.world.robots[serial].base.state.follower
        run = {"started": started, "outcome": outcome, "sent_at": sent_at,
               "controller": follower.controller if follower is not None else "unknown"}
        folder = plan.get("folder")
        description = load_description(folder) if folder is not None and folder.is_dir() else None
        try:
            if description is None or description.get("run") is not None:
                setup = plan.get("setup") or {"experiment": folder_name(request.experiment, DEFAULT_EXPERIMENT),
                                              "task": None, "robot": serial,
                                              "environment": self._environment(ctx, serial)}
                known = description["plan"] if description is not None else {
                    "found": True, "seconds": plan.get("seconds"), "length": path.length, "duration": path.duration}
                description = {**setup, "plan": known, "plan_folder": folder.name if folder is not None else None}
                folder = attempt_folder(self._recordings, setup["experiment"], serial, setup["task"],
                                        setup["environment"])
            save_recording(folder, rec, serial, {"path_poses": path.points, "path_t": path.times},
                           ctx.config.recording_format)
            write_description(folder, {**description, "run": run})
        except OSError as error:
            ctx.log_error(f"base planner: run not saved: {error}")
            return
        ctx.log_info(f"base planner: run saved to {folder}")

    def _refused(self, ctx: PluginContext, serial: str, message: str) -> None:
        """Show a commit to `serial` that sent nothing on its "refused" run chip, `message` saying why; logged too."""
        ctx.log_warn(f"not sent: {message}")  # * the hover may be cut
        self._runs[serial] = Run(ended=Check("refused", BAD, hover(message)))

    def _end(self, ctx: PluginContext, serial: str, run: Run | None, check: Check) -> None:
        """End `run` (None: nothing sent) with `check`, unless a newer commit to `serial` took its place."""
        if run is None:
            self._runs[serial] = Run(ended=check, ended_at=ctx.now())
        elif self._runs.get(serial) is run:
            run.ended, run.ended_at = check, ctx.now()

    # --- --- --- --- --- READING --- --- --- --- ---

    def plan_margin(self, plan: Plan[BasePlanRequest]) -> float | None:
        """What the path keeps from everything but its `close_parts` as planned, whatever the panel shows now.

        None without a path.
        """
        return None if plan.path is None else plan.path.margin

    def close_parts(self, plan: Plan[BasePlanRequest]) -> tuple[ClosePart, ...]:
        """The objects the path keeps less from (`BasePath.close`), each against anything of the robot."""
        if plan.path is None:
            return ()
        return tuple(ClosePart(frozenset((object_id,)), kept, f"the robot and {label}")
                     for object_id, label, kept in plan.path.close)

    def drive_settings(self, ctx: PluginContext, serial: str) -> dict[str, float | None]:
        """See `BasePlannerContract.drive_settings`."""
        config = next(robot for robot in ctx.config.robots if robot.serial == serial)
        snapshot, _guessed = with_guesses(ctx.scene.snapshot, robot_id(serial))
        settings, _wiggle = self._wiggled(ctx, serial, self._algorithm(BasePlanRequest(serial, (0.0, 0.0, 0.0)))[1],
                                          from_stow(snapshot.robots[robot_id(serial)], config))
        driven = settings.follower_wiggle
        return {"margin": settings.margin, "narrow_margin": settings.narrow_margin, "lead": settings.lead,
                "x_icr_spread": settings.x_icr_spread, "x_icr": _wiggle_x_icr(settings), "y_icr": settings.true_y_icr,
                "steering_efficiency": None if driven is None else driven[1]}

    def _wiggled(self, ctx: PluginContext, serial: str, settings: Any, away: float) -> tuple[Any, Holding | None]:
        """`settings` with the wiggle's values a search plans with, and the wiggle asked about (None if none was).

        - Arms out of stow (`away` radians, over STOW_TOLERANCE), the newest wiggle holding: a follower that takes a
          model with a path drives with the wiggle's turning centre, left offset and steering efficiency, and is
          simulated so; else it keeps its own model and the path as followed is checked around the wiggle's turning
          centre and left offset.
        - A wiggle turned slower than the default rate caps the path's turn rate at its own (`turn_speed`).
        - ! A wiggle's values come only from here, never with the request (e.g. replayed settings): what is sent must
          match what was planned.
        """
        settings = replace(settings, true_x_icr=None, follower_wiggle=None, true_y_icr=None, turn_speed=None)
        wiggle = self.wiggle_holding(ctx, serial) if away > STOW_TOLERANCE else None
        if wiggle is None or not wiggle.holds:
            return settings, wiggle
        found = wiggle.wiggle.estimate
        if getattr(ctx.world.robots[serial].base, "takes_model", False):
            settings = replace(settings, follower_wiggle=(found.turning_centre, found.steering_efficiency))
        else:
            settings = replace(settings, true_x_icr=found.turning_centre)
        if math.isfinite(found.left_offset):
            settings = replace(settings, true_y_icr=found.left_offset)
        # * A wiggle turned slower than usual measured the base at that rate only: the path turns no faster.
        if wiggle.wiggle.settings.rate < WiggleSettings().rate:
            settings = replace(settings, turn_speed=wiggle.wiggle.settings.rate)
        return settings, wiggle

    def _algorithm(self, request: BasePlanRequest) -> tuple[Algorithm, Any]:
        """The request's algorithm (the default for "") and its settings: the panel's, with the request's values.

        Raises:
            ValueError: If the algorithm or a setting is unknown.
        """
        label = request.algorithm or self._algorithms[0].label
        algorithm = next((algorithm for algorithm in self._algorithms if algorithm.label == label), None)
        if algorithm is None:
            raise ValueError(f"unknown algorithm {label!r}")
        try:
            # * What the request leaves out is the panel's, so every caller plans the same way; a panel left alone
            #   holds the defaults, as does a monitor without one.
            panel = self.panel_settings(label) if self.panel_settings is not None else {}
            return algorithm, replace(self._defaults(algorithm), **{**panel, **dict(request.settings)})
        except TypeError as error:
            raise ValueError(f"bad settings for {label}: {error}") from None

    @staticmethod
    def _defaults(algorithm: Algorithm) -> Any:
        """The algorithm's default settings at the margin the panel starts at."""
        return replace(algorithm.settings(), margin=BASE_PLAN_DISTANCE)

    def _path_check(self, ctx: PluginContext, serial: str, sent_id: int, sent_at: float) -> Check:
        """How `serial`'s follower does with path `sent_id`, sent at ROS time `sent_at`."""
        return path_check(ctx.world.robots[serial].base.state.follower, sent_id, sent_at, ctx.now())

    def _task_of(self, ctx: PluginContext, name: str | None, start, goal) -> str | None:
        """Task `name` if an attempt from `start` to `goal` counts for it, else None.

        It counts when it starts at the task's start, aims at its target, and a process task's step is selected.
        """
        task = BY_NAME.get(name)
        if task is None:
            return None
        moved, turned = _offset(start, task.start_in_lab())
        aimed, aimed_turn = _offset(goal, task.target_in_lab())
        if moved > TASK_POSITION or turned > TASK_YAW or aimed > 0.01 or aimed_turn > math.radians(1.0):
            return None
        if not task.virtual and self._process_index(ctx) != task.process_step:
            return None
        return task.name

    def _process_index(self, ctx: PluginContext) -> int | None:
        """The step selected in the process plugin; None if no process is loaded."""
        process: ProcessContract = ctx.require("process")
        selection = process.selection
        return selection.index if selection is not None else None

    def _environment(self, ctx: PluginContext, serial: str) -> str:
        """Whether `serial`'s base is simulated ("sim": its simulator announces itself) or real ("real")."""
        return "sim" if ctx.world.robots[serial].base.simulation is not None else "real"


def wiggle_mode(path: BasePath) -> str:
    """How a path planned with a wiggle drives: WIGGLE_MODEL if it goes out with the wiggle's model, else OWN_MODEL."""
    return WIGGLE_MODEL if path.follower_model is not None else OWN_MODEL


#: How a setting off its default reads in a plan's line, by name; others read "name value".
CHANGED_TEXT = {"x_icr_spread": "xICR ± {:.3g} m", "lead": "lead {:.2f} m", "margin": "margin {:.3g} m",
                "narrow_margin": "narrow margin {:.3g} m", "turn_weight": "turn cost {:.1f} m/rad",
                "curves": "curves {}"}


def _changed_note(settings, defaults) -> str:
    """The settings that differ from `defaults`, as "; planned with xICR ± 0.03 m, lead 1.00 m"; "" for none."""
    theirs, usual = asdict(settings), asdict(defaults)
    changed = [CHANGED_TEXT.get(name, name.replace("_", " ") + " {}").format(value)
               for name, value in theirs.items() if value != usual[name]]
    return f"; planned with {', '.join(changed)}" if changed else ""


def _wiggle_x_icr(settings) -> float | None:
    """The xICR a wiggle gave the search: the follower's (`follower_wiggle`), else the true one; None without."""
    return settings.follower_wiggle[0] if settings.follower_wiggle is not None else settings.true_x_icr


def _sent_model(settings, wiggled: float) -> dict | None:
    """The robot model a wiggled path goes out with (`BaseInterface.send_path`); None if it cannot be loaded.

    The search then fails on the same model and says why.
    """
    try:
        model = planned_model(settings)
    except (FileNotFoundError, ValueError):
        return None
    when = time.strftime("%Y-%m-%d %H:%M", time.localtime(wiggled)) if math.isfinite(wiggled) else "of unknown time"
    return {"name": f"{settings.follower_model}, wiggle {when}", "x_icr": model["xICR"], "y_icr": model["yICR"],
            "speed_efficiency": model["speed_efficiency"], "steering_efficiency": model["steering_efficiency"],
            "cmd_delay_sec": model["cmd_delay_sec"]}


def _wiggle_record(wiggle: Holding | None, follower_model: dict | None, settings) -> dict | None:
    """What a plan records of the wiggle it was checked with; None if none held.

    Its time, folder and estimate, how the follower drives, and the xICR the search used.
    """
    if wiggle is None or not wiggle.holds:
        return None
    measured, found = wiggle.wiggle, wiggle.wiggle.estimate
    return {"started": measured.started, "folder": None if measured.folder is None else measured.folder.name,
            "turning_centre": found.turning_centre, "steering_efficiency": found.steering_efficiency,
            "arms_moved_deg": math.degrees(wiggle.moved),
            "mode": OWN_MODEL if follower_model is None else WIGGLE_MODEL, "model_sent": follower_model,
            "left_offset": found.left_offset, "x_icr_used": _wiggle_x_icr(settings), "y_icr_used": settings.true_y_icr,
            "turn_speed": settings.turn_speed}


def floor_pose(ctx: PluginContext, serial: str) -> tuple[float, float, float]:
    """Where a robot's base is now: x, y in metres and yaw in radians, world frame.

    ? From kinematics (last mocap fix, else the default pose), for drawing and as the plan's start.
    """
    base = ctx.kinematics.base_pose(serial)
    return float(base.position[0]), float(base.position[1]), yaw_from_xyzw(base.orientation)


def differs(pose, reference) -> bool:
    """Whether two (x, y, yaw) floor poses differ by more than STALE_POSITION or STALE_YAW."""
    moved, turned = _offset(pose, reference)
    return moved > STALE_POSITION or turned > STALE_YAW


def _offset(pose, reference) -> tuple[float, float]:
    """How far apart two (x, y, yaw) floor poses are: metres, and radians of turn (at most pi)."""
    dx, dy = pose[0] - reference[0], pose[1] - reference[1]
    return math.hypot(dx, dy), abs(math.atan2(math.sin(pose[2] - reference[2]), math.cos(pose[2] - reference[2])))


def close_note(path: BasePath, margin: float) -> str:
    """The plan line's note on a path keeping less from some things; "" if it keeps the margin.

    E.g. "; keeps only 3.5 cm from bars/B25 (the start or target is that close, or a narrow passage); 10 cm from
    everything else; at 25 % speed over 1.2 m".
    """
    if not path.close:
        return ""
    _object_id, label, kept = path.close[0]
    more = f" (and {len(path.close) - 1} more)" if len(path.close) > 1 else ""
    slow = ""
    if path.speed_scale is not None:
        legs = np.hypot(*np.diff(path.points[:, :2], axis=0).T)
        slow_m = float(legs[np.minimum(path.speed_scale[:-1], path.speed_scale[1:]) < 1.0].sum())
        slow = f"; at {path.speed_scale.min() * 100:.0f} % speed or more over {slow_m:.1f} m"
    return (f"; keeps only {kept * 100:g} cm from {label}{more} (the start or target is that close, or a "
            f"narrow passage); {margin * 100:g} cm from everything else{slow}")
