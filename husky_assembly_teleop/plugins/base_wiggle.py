"""
The calibration wiggle's panel: turn a robot on the spot and show the turning centre measured in its arm pose.

Any plugin may run the wiggle itself (`shared/base_wiggle/`).

- Start checks the turn where the robot stands, then asks; its second press checks again and runs it under the
  robot's lease. Stop ends it.
- The arms keep their pose and must be measured; other robots not measured make Start say so, and count as stand-ins.
- Every wiggle that ends done is stored (`BaseWiggleContract`): on the Drive under data_experiment/base_wiggle/<robot>/
  (its experiment.json), read back at start; without that folder, until restart only. Record keeps each run's
  recording too, and the runs that did not end done.

Run with:  plugins:="base_wiggle"
"""

from __future__ import annotations

import asyncio
import math
import time
from dataclasses import replace
from functools import partial
from html import escape
from pathlib import Path
from typing import Collection

import viser

from scaffolding_assembly_core.ids import robot_id
from ..colors import rgb
from ..config import short_serial
from ..drive import drive_folder
from ..plugin_api.context import PluginContext
from ..plugin_api.plugin import HuskyPlugin, register
from ..robot_interface.base import PLATFORM_VELOCITY_CONTROLLER
from ..robot_interface.mocap_state import pose_lost
from ..robot_interface.robot_lease import NotLeased
from ..shared.base_wiggle.run import RECORDING_FOLDER, WiggleRun, run_wiggle, save_run, sweep_problem
from ..shared.base_wiggle.store import Holding, WiggleRecord, WiggleStore, holding, measured_arms
from ..shared.base_wiggle.wiggle import WiggleSettings
from ..ui.robot_buttons import RobotButtons
from ..ui.second_press import SECOND_PRESS_SECONDS, SecondPress, show_waiting
from ..ui.style import BUSY, FAIL, NONE, OK, SECTION_CTRL, block, chip, chip_line, hover, section, values, warning
from ..world.stand_ins import unknown_robots

#: Start's label, and Stop's while a wiggle runs.
START, STOP = "Start", "Stop"


@register
class BaseWigglePlugin(HuskyPlugin):
    """Runs the calibration wiggle on the chosen robot, stores it and shows its turning centre; `BaseWiggleContract`."""

    name = "base_wiggle"
    icon = viser.Icon.ROTATE_DOT
    experimental = True

    def __init__(self):
        """No robot, no run yet."""
        self.serial: str | None = None
        #: The run, and the check of the turn the first press of Start makes.
        self._task: asyncio.Task | None = None
        self._asking: asyncio.Task | None = None
        #: The current or last wiggle, and a question or refusal shown until the next press.
        self._run: WiggleRun | None = None
        self._note = ""
        self._press = SecondPress()
        self._recordings = None
        self._store = WiggleStore()

    @property
    def running(self) -> bool:
        """bool: Whether a wiggle is going on."""
        return self._task is not None and not self._task.done()

    def setup(self, ctx: PluginContext) -> None:
        """Build the panel."""
        serials = [robot.serial for robot in ctx.config.robots]
        try:
            self._recordings = drive_folder(ctx.config.drive_root, RECORDING_FOLDER)
            problem = ""
            ctx.log_info(f"wiggle: {self._store.load(self._recordings, ctx.log_warn)} wiggles stored on the Drive")
        except FileNotFoundError as error:
            problem = f"{error}: wiggles are stored until restart only"
        with ctx.view.ui() as gui:
            self._status = gui.add_html("")
            if not serials:
                self._status.content = block(chip("no robots configured", NONE, "Nothing to turn."))
                return
            self.serial = serials[0]
            self._robots = RobotButtons(gui, serials, self.serial)
            gui.add_html(section("wiggle", SECTION_CTRL))
            self._angle = gui.add_number("Angle °", 45.0, min=5.0, max=90.0, step=5.0,
                                         hint="Turned each way from where the robot stands")
            self._rate = gui.add_number("Turn rate °/s", 15.0, min=5.0, max=30.0, step=1.0,
                                        hint="Commanded turn rate; each turn ends at its measured heading")
            self._record = gui.add_checkbox("Record", initial_value=not problem, disabled=bool(problem),
                                            hint=problem or f"Keep each run's recording, and the runs not done, in "
                                                            f"the Drive's {RECORDING_FOLDER}/<robot>/; every wiggle "
                                                            f"that ends done is stored there anyway, simulated "
                                                            f"ones too")
            self._start = gui.add_button(START, hint=f"Check the turn where the robot stands, then turn it left, right "
                                                     f"and back, arms still; Stop ends it. {self._press.hint}")
            # ! Text that comes and goes BELOW the button.
            self._details = gui.add_html("")
        for serial, button in self._robots.buttons.items():
            button.on_click(ctx.defer("choose robot", partial(self._choose_robot, serial)))
        self._start.on_click(ctx.defer("start", lambda: self._on_start(ctx)))

    # --- --- --- --- --- INTENTS --- --- --- --- ---

    def _choose_robot(self, serial: str) -> None:
        """Wiggle another robot; refused while one runs."""
        if self.running:
            self._note = "robot not changed: a wiggle is going on"
            return
        self.serial, self._note = serial, ""
        self._press.forget()

    def _on_start(self, ctx: PluginContext) -> None:
        """Stop the running wiggle; else check the turn and ask, and on the second press start it."""
        if self.running:
            self._press.forget()
            self._task.cancel()
            return
        if self._asking is not None and not self._asking.done():
            return
        if problem := self._start_problem(ctx):
            self._note = f"not started: {problem}"
            self._press.forget()
            return
        others = unknown_robots(ctx.scene.snapshot, {robot_id(self.serial)})
        settings = WiggleSettings(angle=math.radians(float(self._angle.value)),
                                  rate=math.radians(float(self._rate.value)))
        question = f"turn {short_serial(self.serial)} ±{self._angle.value:g}° at {self._rate.value:g}°/s" + (
            f"; {len(others)} other robot{'s' if len(others) > 1 else ''} not measured: checked as stand-ins"
            if others else "")
        if self._press.waiting(ctx.now()) != question:
            self._note = "checking the turn"
            self._asking = ctx.spawn(f"check wiggle {self.serial}", self._ask(ctx, self.serial, settings, question))
        elif self._press.press(ctx.now(), question):
            self._note = ""
            self._run = WiggleRun(self.serial, settings)
            self._task = ctx.spawn(f"wiggle {self.serial}", self._wiggle(ctx, self._run, others))

    def _start_problem(self, ctx: PluginContext) -> str:
        """Why no wiggle can start now, or ""."""
        robot = ctx.world.robots[self.serial]
        if robot.lease_slot.lease is not None:
            return f"{short_serial(self.serial)} is leased by {robot.lease_slot.lease.holder}"
        return pose_lost(robot.base.mocap_id, robot.base.state, ctx.now())

    # --- --- --- --- --- TASKS --- --- --- --- ---

    async def _ask(self, ctx: PluginContext, serial: str, settings: WiggleSettings, question: str) -> None:
        """First press: check the turn where the robot stands; ask for the second press only if it is clear."""
        problem = await ctx.run_in_thread(sweep_problem, ctx.scene.snapshot, serial, settings)
        if problem:
            self._note = f"not started: {problem}"
            return
        # ! Last, after every refusal, so the second press is never asked for in vain.
        self._press.press(ctx.now(), question)
        self._note = f"Press Start again within {SECOND_PRESS_SECONDS:g} s to {question}"

    async def _wiggle(self, ctx: PluginContext, run: WiggleRun, others: frozenset[str]) -> None:
        """Hold the lease, check the turn again (the scene may have changed), run it, then store and save it."""
        run.outcome = "checking the turn"
        try:
            with ctx.lease_robots([run.serial], "wiggle"):
                if problem := await ctx.run_in_thread(sweep_problem, ctx.scene.snapshot, run.serial, run.settings):
                    run.outcome = f"not sent: {problem}"
                    return
                await run_wiggle(ctx, run, others)
        except NotLeased as refused:
            run.outcome = f"not sent: {refused}"
        except asyncio.CancelledError:
            if run.outcome == "checking the turn":
                run.outcome = "stopped"
            raise
        finally:
            self._keep(ctx, run)

    def _keep(self, ctx: PluginContext, run: WiggleRun) -> None:
        """Store a run that ended done, on the Drive if it can; save another that sent something only with Record."""
        done = run.outcome == "done"
        # * Read before saving: the folder's name joins the outcome then.
        record = WiggleRecord.from_description(run.description()) if done else None
        recorded = bool(self._record.value) and run.recording is not None
        folder = None
        if self._recordings is not None and (done or recorded and not run.outcome.startswith("not sent")):
            folder = self._save(ctx, run, recorded)
        if record is not None:
            self._store.add(replace(record, folder=folder))

    def _save(self, ctx: PluginContext, run: WiggleRun, recording: bool) -> Path | None:
        """Save the run, with its recording if `recording`; the folder's name joins its outcome. None if not saved."""
        try:
            folder = save_run(self._recordings, run, ctx.config.recording_format, recording)
        except OSError as error:
            ctx.log_error(f"wiggle: not saved: {error}")
            return None
        run.outcome += f" → {folder.name}"
        ctx.log_info(f"wiggle: saved to {folder}")
        return folder

    # --- --- --- --- --- CONTRACT --- --- --- --- ---

    async def wiggle(self, ctx: PluginContext, serial: str, unknown_robots: Collection[str] = ()) -> WiggleRun:
        """Check the turn, run the default wiggle and store it, for another plugin (`BaseWiggleContract`)."""
        run = WiggleRun(serial, WiggleSettings())
        try:
            if problem := await ctx.run_in_thread(sweep_problem, ctx.scene.snapshot, serial, run.settings):
                run.outcome = f"not sent: {problem}"
                return run
            await run_wiggle(ctx, run, unknown_robots)
        finally:
            self._keep(ctx, run)
        return run

    def holding(self, ctx: PluginContext, serial: str) -> Holding:
        """Whether robot `serial`'s newest wiggle holds now, for its arms as the scene has them (`store.holding`)."""
        robot = ctx.scene.snapshot.robots.get(robot_id(serial))
        arms = ctx.world.robots[serial].arms
        now = measured_arms(robot.joints, robot.unmeasured, arms) if robot is not None else dict.fromkeys(arms)
        # * A simulated base's wiggles never stand in for the real one's, nor the other way round.
        simulated = ctx.world.robots[serial].base.simulation is not None
        return holding(self._store.latest(serial, simulated), time.time(), now, simulated)

    # --- --- --- --- --- DRAW --- --- --- --- ---

    def draw(self, ctx: PluginContext) -> None:
        """Chips, the button, and the result below it."""
        if self.serial is None:
            return
        self._robots.show(self.serial)
        waiting = bool(self._press.waiting(ctx.now()))
        if not waiting and self._note.startswith("Press Start again"):
            self._note = ""
        show_waiting(self._start, waiting, STOP if self.running else START,
                     rgb(FAIL) if self.running else None)
        self._status.content = self._chips(ctx)
        self._details.content = self._details_html()

    def _chips(self, ctx: PluginContext) -> str:
        """One line, always the same four chips: robot, mocap, velocity controller, run."""
        base = ctx.world.robots[self.serial].base
        lost = pose_lost(base.mocap_id, base.state, ctx.now(), age=False)
        controller = base.controllers.running_problem(PLATFORM_VELOCITY_CONTROLLER)
        run = self._run if self._run is not None and self._run.serial == self.serial else None
        outcome = "running" if self.running else run.outcome.split(" → ")[0] if run is not None else "idle"
        # * Done but in doubt (e.g. left and right differ) is amber.
        doubtful = run is not None and run.estimate is not None and bool(run.estimate.problem)
        color = BUSY if self.running or doubtful else NONE if run is None else OK if outcome == "done" else FAIL
        return chip_line(
            chip(escape(short_serial(self.serial)), SECTION_CTRL, "The robot the wiggle turns.")
            + (chip("not tracked", BUSY, lost) if lost else chip("tracked", OK, "Mocap tracks the base."))
            + (chip("velocity off", BUSY, controller) if controller
               else chip("velocity on", OK, "The base takes twists."))
            + chip(escape(outcome[:40]), color, hover(outcome)))

    def _details_html(self) -> str:
        """The question or refusal, then the last run's outcome and estimate, and the chosen robot's stored wiggles."""
        run = self._run
        lines = [f"last      {escape(run.outcome) if run is not None else '—'}",
                 f"estimate  {escape(run.estimate.text) if run is not None and run.estimate else '—'}",
                 f"stored    {escape(self._stored_line())}"]
        return (warning(escape(self._note)) if self._note else "") + block(values(*lines))

    def _stored_line(self) -> str:
        """How many wiggles the chosen robot has stored, and the newest's age and values."""
        wiggles = self._store.of(self.serial)
        where = "" if self._recordings is not None else " (until restart)"
        if not wiggles:
            return f"none{where}"
        newest = wiggles[-1]
        found = newest.estimate
        measured = (f"turning centre {100 * found.turning_centre:.1f} cm, steering {found.steering_efficiency:.2f}"
                    if newest.measured else "no turning centre")
        if newest.measured and found.problem:
            measured += f", in doubt: {found.problem}"
        return f"{len(wiggles)}{where}, newest {(time.time() - newest.time) / 3600:.1f} h ago: {measured}"
