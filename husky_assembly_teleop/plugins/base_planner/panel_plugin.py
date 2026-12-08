"""
The base planner's panel: pick a target for a husky base, ask `base_planner` for a path, scrub through it, commit it.

The flow is `shared.planner.planner_panel.PlannerPanel`; this adds the planar target, the choice of algorithm
(`algorithms`) with its settings and debug view, the experiment's task and recording inputs, and the floor drawing.
The last three sit in a collapsed Advanced folder, so the panel shows only target, plan and commit.

- The floor shows the plan as the follower will cut it; the sent path and the robot's trail while the run is the
  newest of every robot's, until FLOOR_KEEP seconds after it ended.
- A task of the experiment's standard set (`tasks`) puts its virtual obstacles into the scene, under this panel's
  name; Load sets the target to its start (to drive there) or its target.
- A plan refused for a start or target in collision shows the hit in the collisions panel until a newer plan.
- Arms out of stow: an amber chip, and Commit asks twice; a calm chip and one press when the plan was checked with a
  wiggle that holds (`BasePlannerPlugin.wiggle_used`); its hover says whether the follower drives with the wiggle's
  model.
! Drive the planner through its public API (set target, plan, cancel, results) from the panel wherever you can,
  so those paths stay ready for other users such as an executor; only debug drawing and internal state reach inside.
"""

from __future__ import annotations

import math
import time
from dataclasses import asdict
from functools import partial
from html import escape

import viser
from crl_husky.follower_path import FollowerPath

from ...config import find_robot_serial, short_serial
from ...colors import TARGET, WHITE
from ...drive import drive_folder
from ...plugin_api.context import PluginContext
from ...plugin_api.plugin import register
from ...shared.base_planner_contract import BasePlanRequest
from ...shared.base_wiggle.store import JOINT_TOLERANCE
from ...shared.collisions_contract import CollisionsContract
from ...shared.process_contract import ProcessContract, pick_text
from ...shared.planner.planner_panel import PLAN_TAB, PlannerPanel, unknown_robots_chip
from ...shared.planner.plan import Plan
from ...ui.base_markers import Markers
from ...ui.ghost import RobotGhost
from ...ui.css import group_buttons
from ...ui.pose_input import PlanarPoseInput, yaw_from_xyzw
from ...ui.pybullet_window import add_pybullet_window_toggle
from ...ui.robot_buttons import RobotButtons
from ...ui.style import (BUSY, FAIL, GAP, NONE, OK, SECTION_CTRL, block, check_chip, chip, chip_line, hover,
                         section, values)
from ...robot_interface.base import live_report
from ...world.clearance import ALL_ARMS, BASE_PLAN_DISTANCE, STOP_DISTANCE
from ...world.kinematics import STOW_TOLERANCE, from_stow
from ...world.lab import stations_of
from ...world.stand_ins import unknown_parts
from scaffolding_assembly_core.geometry import Pose
from scaffolding_assembly_core.ids import robot_id
from .algorithms import ALGORITHMS, Algorithm
from .algorithms.base import add_margin_setting
from .debug_view import DebugView
from .planner_plugin import (DEFAULT_EXPERIMENT, OWN_MODEL, WIGGLE_MODEL, BasePlannerPlugin, Run, differs, floor_pose,
                             wiggle_mode)
from .recording import RECORDING_FOLDER
from .tasks import BY_NAME, TASKS

#: The Task dropdown's entry for no task.
NO_TASK = "(none)"
#: Seconds the sent path and trail stay on the floor after the run ended.
FLOOR_KEEP = 30.0


@register
class BasePlannerPanel(PlannerPanel):
    """Sets a target for a base, plans and commits a path to it with `base_planner`, and draws both."""

    name = "base_planner_panel"
    experimental = True
    planner = "base_planner"
    tab_path = (PLAN_TAB, "Base")
    icon = viser.Icon.CAR
    requires = ("base_planner", "process", "collisions")
    # * Whether a wiggle holds for the chosen robot, for its chip before a plan.
    uses = ("base_wiggle",)
    #: Its own ghost kind (`ui.ghost.KIND_COLORS`), in the one target blue.
    target_kind = "base_target"
    #: The chosen robot's arms are watched where last seen when unknown, as robot_control's D-pad; not against itself,
    #: as the commit's clearance (the arms stand still).
    watch_options = {"unknown_arms": ALL_ARMS, "check_self": False}

    def __init__(self):
        """Start with no robot chosen and no target."""
        super().__init__()
        #: The plan whose collision, if any, the collisions panel shows.
        self._reported: Plan | None = None
        # The settings' widgets; the planner keeps its own algorithms for planning.
        self._algorithms: list[Algorithm] = [algorithm() for algorithm in ALGORITHMS]
        # The plan's path as the follower will cut it, for drawing: (plan id, its cut).
        self._preview: tuple[int, FollowerPath] | None = None
        self._planner: BasePlannerPlugin | None = None

    # --- --- --- --- --- SETUP --- --- --- --- ---

    def setup(self, ctx: PluginContext) -> None:
        """Build the panel, and a target ghost and a path ghost per robot."""
        self._connect(ctx)
        # * The planner itself, only for what this panel alone shows: the debug record, the sent path and its run,
        #   and the PyBullet window. Everything else goes through `self._api`.
        self._planner = ctx.require(self.planner)
        # * The settings shown here are every caller's: a drive asked without settings (the guide's) plans with them.
        self._planner.panel_settings = self._settings_of
        self._collisions: CollisionsContract = ctx.require("collisions")
        serials = [robot.serial for robot in ctx.config.robots]
        if not serials:
            self._set_up_idle(ctx, "no robots configured: nothing to plan for")
            return
        self.serial = serials[0]
        root = ctx.view.scene_root

        with ctx.view.ui() as gui:
            self._status = gui.add_html("")
            gui.add_html(GAP)
            self._robot = RobotButtons(gui, serials, self.serial)

            gui.add_html(section("target", TARGET))
            self._target = PlanarPoseInput(ctx, gui, f"{root}/target_gizmo", label="Target",
                                           on_change=self._target_changed)
            load = gui.add_button_group("Load", ["Robot", "Park", "Station", "Step", "Task start", "Task target"],
                                        hint="Set the target to where the robot is now, to its parked pose, to its "
                                             "loading station for the action selected in the process plugin (where its "
                                             "bar is mounted, as the guide's Station row says), to its base pose in "
                                             "the step selected in the process plugin, or to the task's start or "
                                             "target")
            # * Step filled in the target blue: the one pressed at every assembly step, among the outlined ones.
            gui.add_html(f"<style>{group_buttons(load._impl.uuid, 3)} {{ background: {TARGET} !important; "
                         f"color: {WHITE} !important; border-color: {TARGET} !important; }}</style>")

            self._add_path_controls(ctx, gui,
                                    plan_hint="Plan from the robot's pose to the target around the others; Play "
                                              "previews; Clear drops the plan. A sent path keeps driving: Stop all "
                                              "stops it.",
                                    commit_hint="Send the path to the onboard follower; it drives at once if Vel "
                                                "runs. With an arm out of its stow pose and no wiggle that holds, "
                                                "press it twice too.",
                                    clearance_hint=f"Soft stop a sent path once the robot comes within "
                                                   f"{STOP_DISTANCE * 100:g} cm of anything (half the Margin below "
                                                   f"{BASE_PLAN_DISTANCE * 100:g} cm), and within half of what the "
                                                   f"path keeps from each thing it passes closer (an amber chip says "
                                                   f"so); a start that close is refused. Untick to drive out of a "
                                                   f"tight spot.",
                                    before_plan=self._add_margin)
            # ! Keep changing content BELOW the buttons, so nothing moves under the cursor.
            self._details = gui.add_html("")

            # Everything beyond plan and commit, folded away until wanted.
            with gui.add_folder("Advanced", expand_by_default=False):
                gui.add_html(section("experiment", SECTION_CTRL))
                self._experiment = gui.add_text("Experiment", initial_value=DEFAULT_EXPERIMENT,
                                                hint="Name of this data collection: recorded attempts are saved "
                                                     "under it")
                self._task = gui.add_dropdown("Task", options=[NO_TASK] + [task.name for task in TASKS],
                                              initial_value=NO_TASK,
                                              hint="A task of the standard set: puts its virtual obstacles into the "
                                                   "scene and sets the target; Load its start to drive there first")
                try:
                    drive_folder(ctx.config.drive_root, RECORDING_FOLDER)
                    problem = ""
                except FileNotFoundError as error:
                    problem = str(error)
                self._recording = gui.add_checkbox("Record", initial_value=False, disabled=bool(problem),
                                                   hint=problem or f"Save every plan attempt and each committed run "
                                                                   f"to the Drive's {RECORDING_FOLDER}/<experiment>/")

                gui.add_html(section("algorithm", SECTION_CTRL))
                labels = [algorithm.label for algorithm in self._algorithms]
                self._algorithm = gui.add_dropdown("Algorithm", options=labels, initial_value=labels[0],
                                                   hint="How the next plan is searched; its settings are below")
                # Each algorithm's settings in a folder of their own, shown while it is chosen.
                self._settings = []
                for algorithm in self._algorithms:
                    with gui.add_folder(f"{algorithm.label} settings", expand_by_default=False) as folder:
                        algorithm.add_settings(gui)
                    folder.visible = algorithm is self._algorithms[0]
                    self._settings.append(folder)

                # * Watch the planning world, and the search moving the robot around in it.
                gui.add_html(section("debug", NONE))
                add_pybullet_window_toggle(ctx, gui, self._planner._executor, self._planner._world.set_gui)
                self._debug_on = gui.add_checkbox("Debug view", initial_value=False,
                                                  hint="Record how the next searches work, also the guide's, "
                                                       "and draw them on the floor")
                self._debug_legend = gui.add_html("")
                self._debug_layers = gui.add_folder("Debug layers")
                self._debug_notes = gui.add_html("")

        for serial, button in self._robot.buttons.items():
            button.on_click(ctx.defer("choose robot", partial(self._choose_robot, serial)))
        self._task.on_update(ctx.defer_value("choose task", lambda name: self._choose_task(ctx, str(name))))
        load.on_click(ctx.defer_value("load target", lambda label: self._load_target(ctx, label)))
        self._algorithm.on_update(ctx.defer_value("choose algorithm", lambda label: self._choose_algorithm(str(label))))
        # * The box is the planner's: searches asked by others (e.g. the guide) record too.
        self._debug_on.on_update(ctx.defer_value("debug view",
                                                 lambda on: setattr(self._planner, "debug_view", bool(on))))

        self._markers = Markers(ctx)
        self._debug_view = DebugView(ctx, self._debug_legend, self._debug_layers, self._debug_notes)
        self._add_ghosts(ctx, ctx.config.robots)

    def _add_margin(self, gui: viser.GuiApi) -> None:
        """Add the Margin slider right above Plan; one for every algorithm, lowered first when a start counts as hit."""
        self._margin = add_margin_setting(gui)

    # --- --- --- --- --- COMMANDS (intents, on the main thread) --- --- --- --- ---

    def _choose_robot(self, serial: str) -> None:
        """Plan for another robot. The old plan and target, the other robot's, no longer apply."""
        self._used.touch()
        if serial != self.serial:
            self.serial = serial
            self._has_target = False
            self._clear_plan()

    def _choose_algorithm(self, label: str) -> None:
        """Show the chosen algorithm's settings; the next plan uses it."""
        self._used.touch()
        for algorithm, folder in zip(self._algorithms, self._settings):
            folder.visible = algorithm.label == label

    def _choose_task(self, ctx: PluginContext, name: str) -> None:
        """Put the task's virtual obstacles into the scene, in place of the last task's, and target its target."""
        self._used.touch()
        ctx.scene.remove_prefix(f"{self.name}/task/")
        task = BY_NAME.get(name)
        if task is None:
            self._say("no task: virtual obstacles removed")
            return
        if task.virtual:
            ctx.scene.put_many(task.bodies(f"{self.name}/task/"))
        self._target.set(*task.target_in_lab())
        self._has_target = True
        where = "" if task.virtual else f"; select step {task.process_step} in the process plugin"
        self._say(f"task {task.name}: target set; Load Task start to drive to its start{where}")

    def _target_changed(self) -> None:
        """The operator edited the target."""
        self._used.touch()
        self._has_target = True

    def _load_target(self, ctx: PluginContext, label: str) -> None:
        """Set the target from the robot's current or parked pose, the process plugin's selected step, or the task.

        Station: the loading station in force for the selected action when that action is this robot's: its own
        (`ProcessContract.stations`), else the guide's open choice (`open_stations`); else the robot's one station
        from the lab file.

        Args:
            ctx: This plugin's context.
            label: "Robot", "Park", "Station", "Step", "Task start" or "Task target".
        """
        self._used.touch()
        if label.startswith("Task"):
            task = BY_NAME.get(self._task.value)
            if task is None:
                self._say("choose a task first", FAIL)
                return
            self._target.set(*(task.start_in_lab() if label == "Task start" else task.target_in_lab()))
            self._has_target = True
            drive = ": plan and commit to drive there" if label == "Task start" else ""
            self._say(f"target set to the {label.lower()}{drive}")
            return
        if label == "Robot":
            self._target.set(*floor_pose(ctx, self.serial))
            self._has_target = True
            self._say(f"target set to where {short_serial(self.serial)} is now")
            return
        if label == "Park":
            park = next(robot for robot in ctx.config.robots if robot.serial == self.serial).park_pose
            if park is None:
                self._say(f"{short_serial(self.serial)} has no parked pose configured", FAIL)
                return
            self._target.set(*park)
            self._has_target = True
            self._say(f"target set to the parked pose of {short_serial(self.serial)}")
            return
        if label == "Station":
            named = stations_of(ctx.config.data_directory, ctx.config.lab, self.serial)
            if not named:
                self._say(f"{short_serial(self.serial)} has no loading station in the lab file", FAIL)
                return
            # * The selected action's station in force, if it is this robot's action: its own (picked, saved or
            #   the guide's kept choice), else the choice the guide shows for it now.
            process: ProcessContract = ctx.require("process")
            selection = process.selection
            robot = selection.process.robots.get(selection.action.robot) if selection is not None else None
            pick = None
            if robot is not None and find_robot_serial(ctx.config.robots, robot.serial or "") == self.serial:
                pick = process.stations.get(selection.action.id) or process.open_stations.get(selection.action.id)
            if pick is None and len(named) > 1:
                self._say(f"{short_serial(self.serial)} has {len(named)} loading stations ({', '.join(named)}): show "
                          f"an action of it that loads a bar in the guide, whose Station row says which", FAIL)
                return
            self._target.set(*(pick.pose if pick is not None else next(iter(named.values()))))
            self._has_target = True
            self._say(f"target set to {selection.action.id}'s {pick_text(selection.action.id, pick)}" if pick else
                      f"target set to the loading station of {short_serial(self.serial)}")
            return

        found = self._process_step(ctx)
        if found is None:
            return
        selection, serial, robot_name = found
        label = selection.movement.id
        # * The movement says which robot it is for; plan for that one.
        self._choose_robot(serial)
        # ? The process's base pose is the URDF root (base_footprint), as in mocap and PyBullet.
        base = selection.movement.start.robots[selection.action.robot].base
        if base is None:
            self._say(f"{label} leaves {robot_name}'s base to the planner: no target to load", FAIL)
            return
        process: ProcessContract = ctx.require("process")
        rhino = (float(base.position[0]), float(base.position[1]), yaw_from_xyzw(base.orientation))
        goal, which = process.drive_target(selection.action.id, rhino)
        self._target.set(*goal)
        self._has_target = True
        self._say(f"target from {label} ({robot_name})" + ("" if goal == rhino else f": its {which}"))

    # --- --- --- --- --- PLANNER PANEL --- --- --- --- ---

    def _settings_of(self, label: str) -> dict:
        """The settings the panel shows for the algorithm `label`, its Margin slider's value with them."""
        algorithm = next(algorithm for algorithm in self._algorithms if algorithm.label == label)
        return {**asdict(algorithm.settings()), "margin": float(self._margin.value)}

    def make_request(self, ctx: PluginContext) -> BasePlanRequest:
        """The chosen robot, target, algorithm and its settings (margin from the panel), task and recording inputs."""
        task, settings = str(self._task.value), self._settings_of(self._algorithm.value)
        return BasePlanRequest(self.serial, tuple(float(value) for value in self._target.pose), self._algorithm.value,
                               tuple(settings.items()), debug=bool(self._debug_on.value),
                               task=None if task == NO_TASK else task, record=bool(self._recording.value),
                               experiment=str(self._experiment.value))

    def take_request(self, ctx: PluginContext, request: BasePlanRequest) -> None:
        """Choose the request's robot and set the target to its goal, keeping the plan."""
        self.serial = request.serial
        self._target.set(*request.goal)
        self._has_target = True

    def target_change(self, ctx: PluginContext, plan: Plan[BasePlanRequest]) -> str:
        """Whether the target moved away from the plan's goal."""
        return "the target changed since planning" if differs(self._target.pose, plan.request.goal) else ""

    def commit_warnings(self, ctx: PluginContext, plan: Plan[BasePlanRequest]) -> list[str]:
        """An arm out of its stow pose, the plan not checked with a wiggle that holds; or arms not measured.

        Not asked with the base untracked: Commit is refused then.
        """
        out = self._out_of_stow(ctx, plan.request.serial)
        if out and (wiggle := self._planner.wiggle_used(plan)) is not None and wiggle.holds:
            out = ""
        unknown = self._unknown_arms(ctx, plan.request.serial)
        arms = f"{unknown} not measured: checked where last seen, else stowed" if unknown else ""
        return [warning for warning in (out, arms) if warning]

    def commit_unknown(self, ctx: PluginContext, plan: Plan[BasePlanRequest]) -> frozenset[str]:
        """The robot itself while `commit_warnings` names its arms: its drive checks them where last seen."""
        return frozenset({robot_id(plan.request.serial)} if self._unknown_arms(ctx, plan.request.serial) else ())

    def _unknown_arms(self, ctx: PluginContext, serial: str) -> str:
        """The robot's arms not measured while its base is tracked, e.g. "left_ur_arm, right_ur_arm"; else ""."""
        robot = ctx.scene.snapshot.robots.get(robot_id(serial))
        return unknown_parts(robot) if robot is not None and robot.base_tracked and robot.unmeasured else ""

    def _out_of_stow(self, ctx: PluginContext, serial: str) -> str:
        """How far the robot's measured arms are from their stow pose, e.g. "the arm 40° from stow"; "" if stowed."""
        config = next((robot for robot in ctx.config.robots if robot.serial == serial), None)
        robot = ctx.scene.snapshot.robots.get(robot_id(serial))
        if config is None or robot is None:
            return ""
        away = from_stow(robot, config)
        return f"the arm {math.degrees(away):.0f}° from stow" if away > STOW_TOLERANCE else ""

    def show_target(self, ctx: PluginContext, ghost: RobotGhost) -> None:
        """The robot at the target pose, arms as they are; hidden once the robot stands there, so it never covers it."""
        if differs(floor_pose(ctx, self.serial), self._target.pose):
            self._show_at(ctx, ghost, self.serial, self._target.pose)
        else:
            ghost.hide()

    def show_path(self, ctx: PluginContext, ghost: RobotGhost, plan: Plan[BasePlanRequest]) -> None:
        """The robot on the path at the slider time, arms as they are."""
        self._show_at(ctx, ghost, plan.request.serial, plan.path.sample(self._t))

    def _show_at(self, ctx: PluginContext, ghost: RobotGhost, serial: str, pose) -> None:
        """Show `ghost` at floor pose (x, y, yaw), height and arms from the live robot, as planned."""
        x, y, yaw = (float(v) for v in pose)
        z = float(ctx.kinematics.base_pose(serial).position[2])
        ghost.show(Pose((x, y, z), (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))), ctx.kinematics.joints(serial))

    # --- --- --- --- --- TICK --- --- --- --- ---

    def update(self, ctx: PluginContext) -> None:
        """Take the planner's news and advance playback; show a refused plan's collision, or take it away."""
        super().update(ctx)
        if self.idle:
            return
        plan = self._api.plan
        if plan is not self._reported:
            # * A plan refused for a collision shows it at once; any newer plan takes it away.
            self._reported = plan
            if plan is not None and plan.hit is not None:
                label = f"{short_serial(plan.request.serial)} {plan.hit.where}"
                self._collisions.replace(self.name, {label: plan.hit}, shown=(label,))
            else:
                self._collisions.clear(self.name)

    # --- --- --- --- --- DRAW --- --- --- --- ---

    def draw(self, ctx: PluginContext) -> None:
        """Pose the ghosts, redraw the path line if needed, and fill the panel."""
        if self.idle:
            return
        self._status.content = self._status_html(ctx)
        # Loading a target from the step can switch the robot; show that here.
        self._robot.show(self.serial)
        self._details.content = self._details_html()
        self._draw_slider()
        self._draw_floor(ctx)
        self._debug_view.show(self._planner._debug if self._debug_on.value else None)
        self._draw_ghosts(ctx)

    def _draw_floor(self, ctx: PluginContext) -> None:
        """The plan in blue until committed or dashed red as far as it failed, the sent path green, trail, follower."""
        run = self._floor_run(ctx)
        plan = self._api.plan
        self._markers.paths(self._preview_of(plan), None if run is None else run.path)
        self._markers.closest(plan.closest if plan is not None and plan.state == "failed" else None)
        if run is None or run.trace is None:
            self._markers.trail(None)
        else:
            self._markers.trail(run.trace.values(f"{self.serial}_floor_pose")[:, :2])
        follower = None if run is None or run.path_id is None else \
            live_report(ctx.world.robots[self.serial].base.state.follower, ctx.now())
        self._markers.follower(follower if follower is not None and follower.path_id == run.path_id else None)

    def _floor_run(self, ctx: PluginContext) -> Run | None:
        """The chosen robot's last run while no other base was sent a path since, until FLOOR_KEEP s after its end."""
        runs = self._planner._runs
        run = runs.get(self.serial)
        if run is None or run.path is None:
            return None
        if any(other.path is not None and other.sent_at > run.sent_at for other in runs.values()):
            return None
        return None if run.ended_at is not None and ctx.now() - run.ended_at > FLOOR_KEEP else run

    def _preview_of(self, plan: Plan[BasePlanRequest] | None) -> FollowerPath | None:
        """The plan's path as the follower will cut it, until it is sent; cut once per plan."""
        if plan is None or plan.path is None or plan.state == "sent":
            return None
        if self._preview is None or self._preview[0] != plan.id:
            self._preview = plan.id, FollowerPath.from_poses(*plan.path.points.T, None, plan.path.speed_scale)
        return self._preview[1]

    def _status_html(self, ctx: PluginContext) -> str:
        """One line of chips: the robot and whether it is tracked, the plan's state and the last run's."""
        tracked = ctx.scene.snapshot.robots[robot_id(self.serial)].base_tracked
        chips = chip(escape(f"{short_serial(self.serial)} {'tracked' if tracked else 'not tracked'}"),
                     OK if tracked else BUSY,
                     "mocap tracks the base: plans start from its live pose" if tracked
                     else "plans from where it was last seen; a commit needs the base tracked by mocap")
        if out := self._out_of_stow(ctx, self.serial):
            chips += self._stow_chip(ctx, out)
        # * The chosen robot's run chip replaces "sent", and stays while the next plan is made.
        plan = self._api.plan
        if plan is None or plan.state != "sent":
            chips += self._plan_chip()
        if (run := self._planner.run_check(ctx, self.serial)) is not None:
            chips += check_chip(run)
        return chip_line(chips + self.clearance_chips()
                         + unknown_robots_chip(ctx.scene.snapshot, [robot_id(self.serial)]))

    def _stow_chip(self, ctx: PluginContext, out: str) -> str:
        """The arms out of stow: calm when the plan (else the next one) is checked with a wiggle that holds."""
        plan = self._api.plan
        # * A sent or stale plan says nothing of the arms now: the wiggle that holds now does.
        planned = (plan is not None and plan.path is not None and plan.request.serial == self.serial
                   and plan.state == "ready")
        wiggle = self._planner.wiggle_used(plan) if planned else self._planner.wiggle_holding(ctx, self.serial)
        if wiggle is not None and wiggle.holds:
            # * The plan's mode, else the next plan's: whether the follower takes a model now.
            mode = (wiggle_mode(plan.path) if planned else
                    WIGGLE_MODEL if getattr(ctx.world.robots[self.serial].base, "takes_model", False) else OWN_MODEL)
            found, age = wiggle.wiggle.estimate, (time.time() - wiggle.wiggle.time) / 3600
            how = ("the follower drives with the wiggle's model" if mode == WIGGLE_MODEL else
                   "the follower keeps its own model: a path that turns much may be refused as not finished")
            return chip(f"wiggled {found.turning_centre * 100:+.1f} cm", OK,
                        hover(f"{how}; {out}, wiggled {age:.1f} h ago, arms within "
                              f"{math.degrees(JOINT_TOLERANCE):g}°"))
        if wiggle is None:
            return chip("arm not stowed", BUSY, f"{out}: the base would drive with it out, so Commit asks twice.\n"
                                                "Stow it in Plan › Arm (Load Stow).")
        return chip("arm not stowed", BUSY, hover(f"{out}, so Commit asks twice: {wiggle.problem}. Run Base wiggle, or "
                                                  f"stow it (Plan › Arm, Load Stow)."))

    def _details_html(self) -> str:
        """Numbers of the target and the plan, and the last message, in a fixed number of rows."""
        x, y, yaw = self._target.pose
        target = f"target  {x:+7.3f} {y:+7.3f} {math.degrees(yaw):+7.1f}°" if self._has_target else "target  —"
        plan = self._api.plan
        path = None if plan is None else plan.path
        if path is None:
            line = "path    —"
            at = "at t    —"
        else:
            px, py, pyaw = path.sample(self._t)
            line = f"path    {path.length:6.2f} m  {path.duration:5.1f} s  {len(path.points)} waypoints"
            at = f"at t    {px:+7.3f} {py:+7.3f} {math.degrees(pyaw):+7.1f}°"
        return block(values(target, line, at) + self._message_html())
