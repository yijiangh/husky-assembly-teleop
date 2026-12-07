"""
The calibration wiggle's panel: turn a robot on the spot and show the turning centre measured in its arm pose.

Any plugin may run the wiggle itself (`shared/base_wiggle/`).

- Start asks first; its second press checks the turn where the robot stands, then runs it. Stop ends it.
- The arms keep their pose and must be measured; other robots not measured make Start say so, and count as stand-ins.
- With Record on, each run that sent something is saved under the Drive's data_experiment/base_exp/wiggle/; without
  that folder Record is off and disabled.

Run with:  plugins:="base_wiggle"
"""

from __future__ import annotations

import asyncio
import math
from functools import partial
from html import escape

import viser

from scaffolding_assembly_core.ids import robot_id
from ..colors import rgb
from ..config import short_serial
from ..drive import drive_folder
from ..plugin_api.context import PluginContext
from ..plugin_api.plugin import HuskyPlugin, register
from ..robot_interface.base import PLATFORM_VELOCITY_CONTROLLER
from ..robot_interface.mocap_state import pose_lost
from ..shared.base_wiggle.run import RECORDING_FOLDER, WiggleRun, run_wiggle, save_run, sweep_problem
from ..shared.base_wiggle.wiggle import WiggleSettings
from ..ui.robot_buttons import RobotButtons
from ..ui.second_press import SECOND_PRESS_SECONDS, SecondPress, show_waiting
from ..ui.style import BUSY, FAIL, NONE, OK, SECTION_CTRL, block, chip, chip_line, hover, section, values, warning
from ..world.stand_ins import unknown_robots

#: Start's label, and Stop's while a wiggle runs.
START, STOP = "Start", "Stop"


@register
class BaseWigglePlugin(HuskyPlugin):
    """Runs the calibration wiggle on the chosen robot, records it and shows its turning centre."""

    name = "base_wiggle"
    icon = viser.Icon.ROTATE_DOT
    hidden = True
    experimental = True

    def __init__(self):
        """No robot, no run yet."""
        self.serial: str | None = None
        self._task: asyncio.Task | None = None
        #: The current or last wiggle, and a question or refusal shown until the next press.
        self._run: WiggleRun | None = None
        self._note = ""
        self._press = SecondPress()
        self._recordings = None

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
        except FileNotFoundError as error:
            problem = str(error)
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
            self._rate = gui.add_number("Turn rate °/s", 15.0, min=5.0, max=45.0, step=1.0,
                                        hint="Commanded turn rate, open loop")
            self._record = gui.add_checkbox("Record", initial_value=not problem, disabled=bool(problem),
                                            hint=problem or f"Save each run to the Drive's {RECORDING_FOLDER}/wiggle/")
            self._start = gui.add_button(START, hint=f"Turn the robot left, right and back where it stands, arms "
                                                     f"still; Stop ends it. {self._press.hint}")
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
        """Stop the running wiggle, or ask, and start one on the second press."""
        if self.running:
            self._press.forget()
            self._task.cancel()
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
        if not self._press.press(ctx.now(), question):
            self._note = f"Press Start again within {SECOND_PRESS_SECONDS:g} s to {question}"
            return
        self._note = ""
        self._run = WiggleRun(self.serial, settings)
        self._task = ctx.spawn(f"wiggle {self.serial}", self._wiggle(ctx, self._run, others))

    def _start_problem(self, ctx: PluginContext) -> str:
        """Why no wiggle can start now, or ""."""
        robot = ctx.world.robots[self.serial]
        if robot.lease_slot.lease is not None:
            return f"{short_serial(self.serial)} is leased by {robot.lease_slot.lease.holder}"
        return pose_lost(robot.base.mocap_id, robot.base.state, ctx.now())

    # --- --- --- --- --- RUN (task) --- --- --- --- ---

    async def _wiggle(self, ctx: PluginContext, run: WiggleRun, others: frozenset[str]) -> None:
        """Check the turn where the robot stands, run it, and save it if Record is on and anything was sent."""
        run.outcome = "checking the turn"
        try:
            problem = await ctx.run_in_thread(sweep_problem, ctx.scene.snapshot, run.serial, run.settings)
        except asyncio.CancelledError:
            run.outcome = "stopped"
            raise
        if problem:
            run.outcome = f"not sent: {problem}"
            return
        try:
            await run_wiggle(ctx, run, others)
        finally:
            if self._record.value and run.recording is not None and not run.outcome.startswith("not sent"):
                self._save(ctx, run)

    def _save(self, ctx: PluginContext, run: WiggleRun) -> None:
        """Save the run; the folder's name joins its outcome."""
        try:
            folder = save_run(self._recordings, run, ctx.config.recording_format)
        except OSError as error:
            ctx.log_error(f"wiggle: not saved: {error}")
            return
        run.outcome += f" → {folder.name}"
        ctx.log_info(f"wiggle: saved to {folder}")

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
        # * Done but not to be trusted (e.g. "repeat the wiggle") is amber.
        doubtful = run is not None and run.estimate is not None and bool(run.estimate.problem)
        color = BUSY if self.running or doubtful else NONE if run is None else OK if outcome == "done" else FAIL
        return chip_line(
            chip(escape(short_serial(self.serial)), SECTION_CTRL, "The robot the wiggle turns.")
            + (chip("not tracked", BUSY, lost) if lost else chip("tracked", OK, "Mocap tracks the base."))
            + (chip("velocity off", BUSY, controller) if controller
               else chip("velocity on", OK, "The base takes twists."))
            + chip(escape(outcome[:40]), color, hover(outcome)))

    def _details_html(self) -> str:
        """The question or refusal, then the last run's outcome and estimate."""
        run = self._run
        lines = [f"last      {escape(run.outcome) if run is not None else '—'}",
                 f"estimate  {escape(run.estimate.text) if run is not None and run.estimate else '—'}"]
        return (warning(escape(self._note)) if self._note else "") + block(values(*lines))
