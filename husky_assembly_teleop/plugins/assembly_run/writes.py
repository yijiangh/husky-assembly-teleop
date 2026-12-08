"""
The assembly_run plugin's writing half: marking, starting runs, the run's state, refusals, and the writer thread.

`RunWrites` is mixed into `AssemblyRunPlugin` (plugin.py), which holds every attribute used here (its `__init__`).
It is split off only to keep each file short, and is never used on its own.
"""

from __future__ import annotations


import asyncio
import math
from dataclasses import fields, replace
from pathlib import Path
from typing import TYPE_CHECKING, Any, Callable, Coroutine, Mapping

from ...drive import SIM, simulating
from ...plugin_api.context import PluginContext
from ...shared.runs.as_built import KIND as AS_BUILT_KIND, append_record, as_built_path, day_of, with_saved_robots
from ...shared.assembly_run_contract import exported_end, first_pending, is_live, live_record
from ...shared.assembly_planning.steps import first_step
from ...shared.movement_exec_contract import step_running
from ...shared.process_contract import station_problem
from ...shared.process_scene.scene_bodies import live_ids
from ...shared.runs.runs import (BASE_SHIFT_RANGE, BASE_TURN_RANGE, CDFM_PLANNERS, DONE, GRASP_CONTROLLERS,
                                 GRASP_ROLL_RANGE, GRASP_SLIDE_RANGE, PLAN_HELD_MARGIN_RANGE, PLAN_ITERATIONS_RANGE,
                                 PLAN_RESOLUTION_RANGE, PLAN_TIME_RANGE, PLAN_TRIES_RANGE, PUSH_RANGE,
                                 SPIRAL_SECONDS_RANGE, SPIRAL_TURNS_RANGE, SPLIT_RANGE, STIFFNESS_RANGE, Progress,
                                 RobotRecord, Run, RunError, RunSettings, file_hashes, mark_done, new_run, read_run,
                                 record_event, record_movement, save_info, save_progress, settings_for, stamp,
                                 with_current)

if TYPE_CHECKING:
    from scaffolding_assembly_core.ids import IdMap

    from ...shared.assembly_planning.process_steps import LoadedProcess
    from ...shared.process_contract import ProcessContract

#: What waits for its second press (`AssemblyRunPlugin.again`): a new run, marking an action ("mark <action id>"), or
#: taking a run's settings ("take <run name>").
AGAIN_NEW_RUN, AGAIN_MARK, AGAIN_TAKE = "new run", "mark", "take"
#: Each number setting: what a refusal calls it, its range and its unit.
NUMBER_SETTINGS = {"insert_split_mm": ("the insert split", SPLIT_RANGE, "mm"),
                   "spiral_seconds": ("the spiral's duration", SPIRAL_SECONDS_RANGE, "s"),
                   "spiral_turns": ("the spiral's turns", SPIRAL_TURNS_RANGE, "whole turns"),
                   "insert_push_n": ("the insert's push", PUSH_RANGE, "N"),
                   "insert_stiffness_across": ("the insert's stiffness across the tool", STIFFNESS_RANGE, "N/m"),
                   "insert_stiffness_along": ("the insert's stiffness along the tool", STIFFNESS_RANGE, "N/m"),
                   "grasp_stiffness": ("the grasp's stiffness", STIFFNESS_RANGE, "N/m"),
                   "plan_max_time": ("the search's time per try", PLAN_TIME_RANGE, "s"),
                   "plan_max_iterations": ("the search's iterations", PLAN_ITERATIONS_RANGE, "whole iterations"),
                   "plan_joint_resolution": ("the search's joint resolution", PLAN_RESOLUTION_RANGE, "rad"),
                   "plan_tries": ("the search's tries", PLAN_TRIES_RANGE, "whole tries"),
                   "plan_held_margin_mm": ("the held transfer's margin", PLAN_HELD_MARGIN_RANGE, "mm")}
#: Each text setting with a fixed set of values: what a refusal calls it, and its values.
CHOICE_SETTINGS = {"plan_cdfm_planner": ("the CDFM planner", CDFM_PLANNERS)}
#: Each setting's type, its default's: a request is converted to it.
SETTING_TYPES = {each.name: type(each.default) for each in fields(RunSettings)}
#: Settings a step running does not refuse: the close asks its question again under them, then keeps what it asked.
GRASP_SETTINGS = frozenset(("grasp_controller", "grasp_stiffness"))
#: How far the loaded process's runs were read; only OPEN allows writes.
NO_PROCESS, OPENING, OPEN, NOT_OPENED = "", "opening", "open", "not opened"


def grasp_offsets_problem(value: Any) -> str:
    """What is wrong with a grasp offsets setting ([[hold action, slide mm, roll degrees], ...]), or ""."""
    try:
        offsets = [(str(hold), float(slide), float(roll)) for hold, slide, roll in value]
    except (TypeError, ValueError):
        return f"the grasp offsets must be [hold action, slide mm, roll degrees] each, not {value!r}"
    for hold, slide, roll in offsets:
        if not GRASP_SLIDE_RANGE[0] <= slide <= GRASP_SLIDE_RANGE[1] or not \
                GRASP_ROLL_RANGE[0] <= roll <= GRASP_ROLL_RANGE[1]:
            return (f"{hold}'s grasp offset must slide {GRASP_SLIDE_RANGE[0]:g} to {GRASP_SLIDE_RANGE[1]:g} mm and "
                    f"roll {GRASP_ROLL_RANGE[0]:g} to {GRASP_ROLL_RANGE[1]:g}°, not {slide:g} mm, {roll:g}°")
    return ""


def base_offsets_problem(value: Any) -> str:
    """What is wrong with a base offsets setting ([[action, forward mm, left mm, turn degrees], ...]), or ""."""
    try:
        offsets = [(str(action), float(forward), float(left), float(turn)) for action, forward, left, turn in value]
    except (TypeError, ValueError):
        return f"the base offsets must be [action, forward mm, left mm, turn degrees] each, not {value!r}"
    for action, forward, left, turn in offsets:
        if not (BASE_SHIFT_RANGE[0] <= forward <= BASE_SHIFT_RANGE[1] and BASE_SHIFT_RANGE[0] <= left
                <= BASE_SHIFT_RANGE[1] and BASE_TURN_RANGE[0] <= turn <= BASE_TURN_RANGE[1]):
            return (f"{action}'s base offset must be within {BASE_SHIFT_RANGE[1]:g} mm and {BASE_TURN_RANGE[1]:g}° "
                    f"of Rhino's, not {forward:g} mm, {left:g} mm, {turn:g}°")
    return ""


def stations_problem(value: Any) -> str:
    """What is wrong with a loading stations setting ([[action, x m, y m, yaw radians, name, by], ...]), or ""."""
    try:
        stations = [(str(action), float(x), float(y), float(yaw)) for action, x, y, yaw, *_who in value]
        if any(len(each) > 6 for each in value):
            raise ValueError
    except (TypeError, ValueError):
        return f"the loading stations must be [action, x m, y m, yaw radians, name, by] each, not {value!r}"
    for action, x, y, yaw in stations:
        if problem := station_problem((x, y, yaw)):
            return f"{action}'s loading station {problem}"
    return ""


def placement_problem(value: Any) -> str:
    """What is wrong with a placement setting ([x, y, z, qx, qy, qz, qw], a unit quaternion), or ""."""
    try:
        numbers = [float(each) for each in value]
    except (TypeError, ValueError):
        return f"the placement must be 7 numbers, not {value!r}"
    if len(numbers) != 7 or not all(math.isfinite(each) for each in numbers):
        return f"the placement must be 7 finite numbers, not {value!r}"
    if abs(math.hypot(*numbers[3:]) - 1.0) > 1e-3:
        return f"the placement's quaternion is not a unit one: {numbers[3:]}"
    return ""


def _record_file(folder: Path, event: str, ros_time: float, action: str, movement: str,
                 payload: Mapping[str, Any], data: Mapping[str, Any] | None, kind: str = "movements",
                 figure: Callable[[Mapping[str, Any], Path], None] | None = None,
                 reserved: Path | None = None) -> None:
    """Write a `kind` record, draw its figure beside it, then write an event naming it. Writer thread.

    Args:
        folder: The run's folder.
        event: The event's name.
        ros_time: The monitor's clock.
        action: The action id.
        movement: The movement id.
        payload: The record's JSON values.
        data: The event's data, or None.
        kind: A key of `runs.KINDS`: "movements" or "servo".
        figure: Draws the record's plot, called as `figure(payload, <record>.png)`; None draws nothing.
        reserved: The file `reserve_record` took for the record, or None.
    """
    path = record_movement(folder, action, movement, payload, kind, reserved)
    if figure is not None:
        try:
            figure(payload, path.with_suffix(".png"))
        except Exception as error:
            # ! A failed plot never loses the record: the JSON stays, and the event's data says what went wrong.
            data = {**(data or {}), "figure_error": repr(error)}
    record_event(folder, event, ros_time, action=action, movement=movement, file=str(path.relative_to(folder)),
                 **({"data": dict(data)} if data else {}))


def _append_as_built(folder: Path, ros_time: float, action: str | None, movement: str | None, record: Mapping[str, Any],
                     data: Mapping[str, Any] | None, drive_root: Path | None, saved: Mapping[str, RobotRecord]) -> Path:
    """Append an as-built record to the day's file on the Drive, then write an event naming it. Writer thread.

    Raises:
        FileNotFoundError: The Drive's runs folder is not there (`as_built_path`).
    """
    record = with_saved_robots(dict(record), saved)
    path = append_record(as_built_path(drive_root, record["problem"], day_of(record["stamp"])), record)
    record_event(folder, AS_BUILT_KIND, ros_time, action=action, movement=movement, file=str(path),
                 **({"data": dict(data)} if data else {}))
    return path


class RunWrites:
    """Marking, starting runs, the current action, refusals and writes of `AssemblyRunPlugin` (module docstring)."""

    # --- --- --- --- --- MARKING --- --- --- --- ---

    def _mark_refusal(self, ctx: PluginContext, action_id: str | None) -> str:
        """Why an action can't be marked done now, or ""."""
        refusal = self._unknown(action_id) or self._busy() or self._offered_first()
        if refusal:
            return refusal
        if self.view.statuses[action_id] == DONE:
            return f"{action_id} is already done"
        refusal = self._step_running(ctx)
        if refusal:
            return refusal
        acting = self._acting(ctx, action_id)
        if acting is not None and self._moving(ctx, acting):
            return f"an arm of {acting} is still moving: wait until it stops"
        return ""

    async def _mark_assumed(self, ctx: PluginContext, action_id: str, acting: str, robot: str) -> None:
        """Mark an action whose robot is not live done with the export's end, assumed (the second press)."""
        end = exported_end(self._loaded, action_id, at=stamp())
        if end is None:
            self._say(f"{action_id} not marked: the export leaves {robot}'s base or joints open", failed=True)
            return
        await self._mark(ctx, action_id, {**self._live_ends(ctx), acting: end}, True)

    async def _mark(self, ctx: PluginContext, action_id: str, ends: Mapping[str, RobotRecord],
                    assumed: bool) -> None:
        """Mark an action done once there is a run to write into."""
        if await self._ensure_run(ctx) is not None:
            self._apply_mark(ctx, action_id, ends, assumed)

    def _apply_mark(self, ctx: PluginContext, action_id: str, ends: Mapping[str, RobotRecord], assumed: bool) -> None:
        """Mark an action done, make the next pending one after it current, then write both."""
        if self._refused("Mark done", self._step_running(ctx)):
            return  # ? a step started while the run was being started
        try:
            run = mark_done(self._run, action_id, ends, assumed)
        except RunError as refused:
            self._refused("Mark done", str(refused))
            return
        self._run = run
        following = first_pending(run.progress, self._loaded.process.schedule, action_id)
        if following is not None:
            self._set_current(ctx, following)
        else:
            self._save_current(ctx, None)
        self._write(ctx, "record the mark", record_event, run.folder, "mark_done", ctx.now(), action=action_id,
                    assumed=assumed, ends=sorted(ends))
        moving = sorted(live for live in ctx.scene.snapshot.robots if self._moving(ctx, live))
        left_out = f"; not recorded while moving: {', '.join(moving)}" if moving else ""
        self._say(f"{action_id} done{' (end assumed)' if assumed else ''}; next: {following or 'none, all done'}"
                  f"{left_out}")
        ctx.log_info(f"{action_id} marked done in run {run.info.name}{' (end assumed)' if assumed else ''}; "
                     f"recorded {', '.join(sorted(ends)) or 'no robot'}{left_out}")

    def _live_ends(self, ctx: PluginContext) -> dict[str, RobotRecord]:
        """Where every live robot is now, by live id; a robot whose arm moves is left out."""
        snapshot, now, at = ctx.scene.snapshot, ctx.now(), stamp()
        return {live: live_record(robot, at) for live, robot in snapshot.robots.items()
                if is_live(robot, now) and not self._moving(ctx, live)}

    def _moving(self, ctx: PluginContext, live: str) -> bool:
        """Whether an arm of a robot runs a trajectory we sent."""
        robot = ctx.world.robots.get(live.split("/", 1)[-1])
        return robot is not None and any(arm.state.is_executing for arm in robot.arms.values())

    # --- --- --- --- --- STARTING RUNS --- --- --- --- ---

    async def _ensure_run(self, ctx: PluginContext) -> Run | None:
        """The run to write into, started if there is none yet; None (said why) before the open or during an offer."""
        if self._run is not None or self._loaded is None:
            return self._run
        if self._refused("Writing", self._not_open() or self._offered_first()):
            return None
        return await self._start(ctx, None)

    async def _start(self, ctx: PluginContext, continued_from: Run | None) -> Run | None:
        """Start a run on the writer thread; a second caller waits for the same one. None if it failed."""
        if self._starting is None:
            loaded = self._loaded
            self._starting = asyncio.wrap_future(self._writer.submit(
                new_run, loaded.process, ctx.config.robots, self._settings, continued_from=continued_from,
                root=ctx.config.drive_root, transfer_as_free=ctx.require("process").transfer_as_free,
                simulated=simulating(ctx.world.robots, getattr(ctx.world, "mocap_relay", None))))
            self._starting.add_done_callback(lambda done: self._started(ctx, loaded, done))
        try:
            await asyncio.shield(self._starting)
        except Exception:
            return None  # `_started` said why
        return self._run

    def _started(self, ctx: PluginContext, loaded: LoadedProcess, done: asyncio.Future) -> None:
        """Take a run the writer started, unless another process was loaded meanwhile."""
        if self._starting is done:
            self._starting = None
        if done.cancelled() or loaded is not self._loaded:
            return
        if done.exception() is not None:
            self._save_error = f"could not start a run: {done.exception()}"
            self._say(self._save_error, failed=True)
            ctx.log_error(f"could not start a run in {loaded.source}: {done.exception()!r}")
            return
        self._run, self._offer, self._match = done.result(), None, None
        self._runs.append(self._run)
        self._changed()
        info = self._run.info
        since = f"; changed since {info.continued_from}: {', '.join(info.changed_since) or 'nothing'}" \
            if info.continued_from else ""
        self._say(f"run {info.name} started")
        ctx.log_info(f"started run {self._run.folder}{since}")

    async def _new_run(self, ctx: PluginContext) -> None:
        """Start a new run (the second press); then the first action is current."""
        if self._refused("New run", self._step_running(ctx)):
            return
        self._starting = None
        kept = self._settings
        # ! What moves a robot differently for one run's bars never goes over by itself (Take settings brings it):
        #   the holds' grasps, the bases and the loading stations are as the process panel shows them without a run,
        #   else as authored and the lab's; the retreat stiff.
        process = ctx.require("process")
        offsets = () if self._run is not None else tuple(
            (hold, slide, roll) for hold, (slide, roll) in sorted(process.grasp_offsets.items()))
        bases = () if self._run is not None else tuple(
            (action, *offset) for action, offset in sorted(process.base_offsets.items()))
        stations = () if self._run is not None else tuple(
            (action, *station) for action, station in sorted(process.stations.items()))
        self._settings = replace(kept, grasp_offsets=offsets, base_offsets=bases, stations=stations,
                                 retreat_compliant=False)
        if await self._start(ctx, None) is None:
            self._settings = kept
            return
        dropped = [what for what, gone in (("grasp offsets", kept.grasp_offsets != offsets),
                                           ("base offsets", kept.base_offsets != bases),
                                           ("loading stations", kept.stations != stations),
                                           ("Retreat compliant", kept.retreat_compliant)) if gone]
        if dropped:
            ctx.log_info(f"new run: {' and '.join(dropped)} not taken over from the last run")
        self._say(f"new run {self._run.info.name}")
        self._set_current(ctx, self._loaded.process.schedule[0])

    async def _continue(self, ctx: PluginContext, run: Run) -> None:
        """Write on in an offered run made on these files, or carry another export's run into a new one; then go on."""
        if run is self._match:
            self._adopt(ctx, run)
        else:
            # * Made on another export: an offset of an action changed since no longer fits it.
            self._settings, dropped = settings_for(self._settings, run.info.action_hashes, self._hashes,
                                                   self._loaded.process)
            if dropped:
                ctx.log_warn(f"continuing run {run.info.name}: {', '.join(dropped)} dropped, their actions changed")
            if await self._start(ctx, run) is None:
                return
            self._say(f"run {self._run.info.name} continues {run.info.name}")
            was, now = run.progress.current, self._run.progress.current
            if was is not None and now is not None and was != now:
                ctx.log_warn(f"{was[0]} has no movement {was[1]} in this export: it starts at its first step")
        point = self._resume_point()
        if point is not None:
            self._set_current(ctx, *point)

    async def _take_settings(self, ctx: PluginContext, folder: Path) -> None:
        """Take every setting a run holds into this one (the second press of Take settings), then say what was not.

        Not taken: the offsets of actions changed since that run (`settings_for`), the placement once an action is
        done here, and a value out of range; each is named, with why.
        """
        loaded = self._loaded
        try:
            source = await asyncio.wrap_future(self._writer.submit(read_run, folder))
            hashes = (await asyncio.wrap_future(self._writer.submit(file_hashes, loaded.process)))[1]
        except Exception as error:
            self._say(f"Take settings: could not read run {folder.name} ({error})", failed=True)
            return
        if loaded is not self._loaded or self._refused("Take settings", self._step_running(ctx)):
            return
        info = source.info
        settings, dropped = settings_for(info.settings, info.action_hashes, hashes, loaded.process)
        not_taken = {line: "its action changed since that run" for line in dropped}
        done = any(status == DONE for status in self.view.statuses.values())
        changes, same = {}, []
        for name in sorted(info.settings_given):
            value = getattr(settings, name)
            problem = ("actions are marked done at this placement" if name == "placement" and done
                       else self._settings_problem({name: value}))
            if problem:
                not_taken[name] = problem
            elif value != getattr(self._settings, name):
                changes[name] = value
            else:
                same.append(name)
        if changes:
            self.request_settings(**changes)
        self.request_record("take_settings", data={"from": info.name, "environment": info.environment,
                                                   "taken": sorted(changes), "same": same, "not_taken": not_taken})
        line = (f"took {len(changes)} settings from {info.name} ({info.environment}), {len(same)} were the same"
                + (f"; not taken: {'; '.join(f'{what} ({why})' for what, why in not_taken.items())}" if not_taken
                   else ""))
        self._say(line)
        ctx.log_info(f"Take settings: {line}")

    def _environment_problem(self, run: Run | None) -> str:
        """Why this monitor may not write on in `run`: it was simulated and nothing here simulates now; else ""."""
        ctx = self._ctx
        relay = getattr(ctx.world, "mocap_relay", None)
        if run is None or run.info.environment != SIM or simulating(ctx.world.robots, relay):
            return ""
        return (f"run {run.info.name} was simulated: continue it in a simulation, or start a New run and take its "
                f"settings (Take settings)")

    async def _save_settings(self, ctx: PluginContext, changes: Mapping[str, Any]) -> None:
        """Write the settings into the run, starting one if needed."""
        run = await self._ensure_run(ctx)
        if run is None:
            return
        self._run = replace(run, info=replace(run.info, settings=self._settings))
        self._write(ctx, "save the settings", save_info, self._run)
        self._write(ctx, "record the settings", record_event, run.folder, "settings", ctx.now(), changes=dict(changes))

    async def _record_later(self, ctx: PluginContext, event: str, action: str | None, movement: str | None,
                            data: Mapping[str, Any] | None, file: Mapping[str, Any] | None, kind: str,
                            figure: Callable[[Mapping[str, Any], Path], None] | None,
                            reserved: Path | None = None) -> None:
        """Record once there is a run."""
        if await self._ensure_run(ctx) is not None:
            self._queue_record(ctx, event, action, movement, data, file, kind, figure, reserved)

    def _queue_record(self, ctx: PluginContext, event: str, action: str | None, movement: str | None,
                      data: Mapping[str, Any] | None, file: Mapping[str, Any] | None, kind: str,
                      figure: Callable[[Mapping[str, Any], Path], None] | None,
                      reserved: Path | None = None) -> None:
        """Queue a record's writes: a `kind` record with its figure and the event naming it, or the event alone."""
        folder = self._run.folder
        if file is not None and kind == AS_BUILT_KIND:
            # * On the Drive, not in the run folder: one file per lab day, every robot's monitor appending.
            head = f"[as-built] {movement or '(no step loaded)'} {(data or {}).get('phase', '')}".rstrip()
            done = asyncio.wrap_future(self._writer.submit(_append_as_built, folder, ctx.now(), action, movement, file,
                                                           data, ctx.config.drive_root, self._run.progress.robots))
            done.add_done_callback(lambda job: self._as_built_written(ctx, head, job))
        elif file is not None:
            self._write(ctx, f"record {event}", _record_file, folder, event, ctx.now(), action, movement, file, data,
                        kind, figure, reserved)
        else:
            self._write(ctx, f"record {event}", record_event, folder, event, ctx.now(), action=action,
                        movement=movement, **({"data": dict(data)} if data else {}))

    # --- --- --- --- --- STATE --- --- --- --- ---

    def _set_current(self, ctx: PluginContext, action_id: str, movement_index: int | None = None) -> None:
        """Make an action's movement current (its first step if None or one it lacks), save it, and select it.

        ? Refused while a step runs: a prompt, a run starting or the wait for a live robot may have let one start.
        """
        if self._refused("Select", self._step_running(ctx)):
            return
        movement = self._movement(ctx, action_id, movement_index)
        self._save_current(ctx, (action_id, movement))
        selector: ProcessContract = ctx.require("process")
        selector.request_select(self._loaded.index_of(action_id, movement))
        # * Read back, not the index asked for: a movement the panel doesn't list selects another, not to be followed.
        self._selected = selector.selection.index

    def _movement(self, ctx: PluginContext, action_id: str, movement_index: int | None) -> int:
        """A movement index the action has: the one given, else its first step (warned when one was given)."""
        process = self._loaded.process
        action = process.actions[action_id]
        if type(movement_index) is int and 0 <= movement_index < len(action.movements):  # ? not True, not "1"
            return movement_index
        first = first_step(process, action, ctx.require("process").transfer_as_free)
        if movement_index is not None:
            ctx.log_warn(f"{action_id} has no movement {movement_index} (it has {len(action.movements)}): "
                         f"it starts at its first step, {action.movements[first].id}")
        return first

    def _save_current(self, ctx: PluginContext, current: tuple[str, int] | None, write: bool = True) -> None:
        """Make `current` current, and write the run's progress with it.

        Args:
            ctx: The plugin's context.
            current: (action id, movement index), or None.
            write: Write progress.json now; False leaves it to the caller (a pick followed in the process panel is
                written once the picking stops, `FOLLOW_SAVE_AFTER`).
        """
        if self._failed and current != self._current:
            self._say("")  # * a failure from the step before is over
        self._current = current
        if self._run is not None:
            self._run = with_current(self._run, current)
            if write:
                self._write(ctx, "save the progress", save_progress, self._run)
        self._changed()

    def _progress(self) -> Progress:
        """The run's progress, or an empty one (every action pending) before there is a run."""
        return self._run.progress if self._run is not None else Progress({}, None, {}, "")

    def _current_action(self) -> str | None:
        """The current action's id, or None."""
        return self._current[0] if self._current is not None else None

    def _acting(self, ctx: PluginContext, action_id: str) -> str | None:
        """The live id of the configured robot an action is for, or None."""
        robot = self._loaded.process.actions[action_id].robot
        return self._live(ctx).get(robot) if robot else None

    def _live(self, ctx: PluginContext) -> IdMap:
        """The loaded process's ids -> live ids (`live_ids`), worked out once per process."""
        if self._ids is None:
            self._ids = live_ids(self._loaded.process, ctx.config.robots, "")[0]
        return self._ids

    # --- --- --- --- --- REFUSALS --- --- --- --- ---

    @staticmethod
    def _step_running(ctx: PluginContext) -> str:
        """Why nothing that moves the current step or the robots may change now: a step runs on them; else "".

        ? A step runs while movement_exec has the robots' leases (`step_running`).
        """
        return step_running(ctx.world.robots)

    def _not_open(self) -> str:
        """Why nothing may be written yet: no process, or its runs not read; else ""."""
        if self._loaded is None:
            return "no process loaded"
        if self._state == OPENING:
            return "the run is not open yet: its folder is still being read"
        if self._state == NOT_OPENED:
            return "the run is not open: reading its folder failed or was stopped, it is read again"
        return ""

    def _busy(self) -> str:
        """Why nothing that writes may start now: the run is not open, or a run is being started; else "".

        ? Being started includes a Continue still running: a second Continue would race the first.
        """
        starting = self._starting is not None or (self._continuing is not None and not self._continuing.done())
        return self._not_open() or ("a run is being started: wait a moment" if starting else "")

    def _offered_first(self) -> str:
        """Why nothing is written while runs are offered; else ""."""
        if self._run is not None or self._offer is None:
            return ""
        return f"{self._offer_line()}: Continue or New run first"

    def _offer_line(self) -> str:
        """What is offered, as a line: another export's run (and one made on these files), or one on these files.

        The second while a newer run folder can't be read: it may be the run used last.
        """
        if self._offer is self._match:
            return (f"a newer run folder can't be read (see the log); run {self._match.info.name} was made on these "
                    f"files")
        older = f"; run {self._match.info.name}, older, was made on these files" if self._match is not None else ""
        return f"run {self._offer.info.name} was made on another export{older}"

    def _no_run(self) -> str:
        """Why there is nothing done to reopen without a run; else ""."""
        return "" if self._run is not None else self._offered_first() or "no run yet: nothing is done"

    def _settings_problem(self, changes: Mapping[str, Any]) -> str:
        """What is wrong with requested settings, or "": a number out of range or not whole, a bad text or choice."""
        for name, value in changes.items():
            if name not in SETTING_TYPES:
                return f"there is no setting {name!r}"
            if name in ("placement", "grasp_offsets", "base_offsets", "stations"):
                problem = {"placement": placement_problem, "grasp_offsets": grasp_offsets_problem,
                           "base_offsets": base_offsets_problem, "stations": stations_problem}[name](value)
                if problem:
                    return problem
            elif name in NUMBER_SETTINGS:
                what, (low, high), unit = NUMBER_SETTINGS[name]
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not low <= value <= high \
                        or (SETTING_TYPES[name] is int and value != int(value)):
                    return f"{what} must be {low:g} to {high:g} {unit}, not {value!r}"
            elif name == "grasp_controller":
                if value not in GRASP_CONTROLLERS:
                    return f"the grasp's controller must be {' or '.join(GRASP_CONTROLLERS)}, not {value!r}"
            elif SETTING_TYPES[name] is str:
                if not isinstance(value, str):
                    return f"{name} must be text, not {value!r}"
                if name in CHOICE_SETTINGS and value not in CHOICE_SETTINGS[name][1]:
                    what, choices = CHOICE_SETTINGS[name]
                    return f"{what} must be one of {', '.join(choices)}, not {value!r}"
            elif not isinstance(value, bool):
                return f"{name} must be True or False, not {value!r}"
        return ""

    def _unknown(self, action_id: str | None) -> str:
        """Why an action id names no scheduled action, or ""."""
        if self._loaded is None:
            return "no process loaded"
        if action_id not in self._loaded.process.schedule:
            return f"no action {action_id!r} in the schedule" if action_id else "no current action"
        return ""

    def _refused(self, what: str, refusal: str) -> bool:
        """Say and log why something was refused; False if `refusal` is empty."""
        if refusal:
            self._say(f"{what} refused: {refusal}", failed=True)
            self._ctx.log_warn(self._message)
        return bool(refusal)

    # --- --- --- --- --- PLUMBING --- --- --- --- ---

    def _write(self, ctx: PluginContext, what: str, function: Callable[..., Any], *args: Any, **kwargs: Any) -> None:
        """Queue a write after every earlier one; a failure shows in the panel and the log."""
        done = asyncio.wrap_future(self._writer.submit(function, *args, **kwargs))
        done.add_done_callback(lambda job: self._written(ctx, what, job))

    def _as_built_written(self, ctx: PluginContext, head: str, job: asyncio.Future) -> None:
        """Say where an as-built record went, or that it did not (the Drive not mounted): the step goes on."""
        if job.cancelled():
            return
        if job.exception() is not None:
            ctx.log_error(f"{head} NOT recorded: {job.exception()!r}")
            return
        ctx.log_info(f"{head}: recorded -> {job.result()}")

    def _written(self, ctx: PluginContext, what: str, job: asyncio.Future) -> None:
        """Report a write that failed."""
        if not job.cancelled() and job.exception() is not None:
            self._save_error = f"could not {what}: {job.exception()}"
            ctx.log_error(f"could not {what}: {job.exception()!r}")
            self._changed()

    def _pressed_again(self, ctx: PluginContext, key: str, message: str) -> bool:
        """Whether this press is the second one `key` waits for (`SecondPress`); else it asks, saying `message`.

        Args:
            ctx: The plugin's context, for the clock.
            key: What waits: AGAIN_NEW_RUN, or AGAIN_MARK and the action id.
            message: What a second press does, for the message line.
        """
        if self._press.press(ctx.now(), key):
            return True
        self._say(message)
        return False

    def _spawn(self, ctx: PluginContext, label: str, work: Coroutine) -> asyncio.Task:
        """Start a task of this process's run, cancelled when another process loads."""
        task = ctx.spawn(label, work)
        self._tasks.add(task)
        task.add_done_callback(self._tasks.discard)
        return task

    def _say(self, message: str, failed: bool = False) -> None:
        """Set the one line of feedback."""
        self._message, self._failed = message, failed

    def _changed(self) -> None:
        """Note a change, so `view` is rebuilt on its next read."""
        self._revision += 1
