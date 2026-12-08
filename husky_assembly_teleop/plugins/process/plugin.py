"""
The process plugin: loads an authored process and draws the state at one movement at a time.

It serves the selected movement, and the maps between process ids and live scene ids, to plugins that declare
`requires = ("process",)`: they read `selection` and may select a movement with `request_select`
(`shared.process_contract.ProcessContract`).

Every body of the selected movement's process scene (`Process.scene_at`) goes into the scene as "process/<body id>"
(`scene_bodies.py`): the runtime draws it and planners avoid it. A body the plan holds follows the configured real
robot. The planned robots, and the bodies they hold, are drawn as an overlay (`drawing.ProcessDrawing`), with the other
bodies on request. The plugin only reads processes: it never edits one, and a placement only moves the copy it serves.

The "Transfer workaround" box (on at start, this session only) runs the transfer as a free move with empty tools
to the insert start, where the operator places the bar. While it is on, the panel lists and draws each jointing action
in that order (`steps.as_run`); `process` stays the (placed) authored process, and `Selection.index` an authored
index.

Base offsets: Save base (in the guide or the steps) keeps where a robot stands as its action's offset from Rhino's
base, and drives to the action's start go there (`drive_target`); the "base" box's Reset base removes the selected
action's. The run keeps them (`request_base_offsets`), as it keeps the grasp offsets.

Loading stations: an action may have a station of its own (`stations`, each a `StationPick`), a pose in the lab frame
the build's placement does not move, with who picked it: the guide's Station row (a named station of the lab file),
its Save base on the drive to the loading station (where the robot stands), or the guide's own choice once that drive
is sent. The "base" box's Reset station removes the selected action's, and the guide chooses again. The run keeps them
(`request_stations`).

The "build" box places the build: x, y, z and roll, pitch, yaw of the authored world frame in the world
(`placement.py`), typed or dragged with the gizmo (the bar lines under it show where the build goes), then Apply.
Bars, connector halves, obstacles and arm targets move; robot bases too, projected onto the floor plane; the floor
stays. `process` is the placed process, `authored` the one read. Apply is refused while a step runs, and asks a second
press once an action is marked done; the run keeps the placement and puts it back when it opens (`request_placement`).
A new process loads at its authored place.

The "grasp" box moves a hold's support grasp (`grasp_offset.py`): select a movement of a `_H` or `_HR` action, set
Slide (mm, along the bar) and Roll (°, about it), then Apply; Reset puts it back. The hold's flange targets move from
its approach to its release's retreat, and `process` serves them; the run keeps the offsets (`request_grasp_offsets`).

The "Rhino obstacles" list (ghost at start) says what becomes of the process's obstacles ("obstacles/<name>"): disable
hides them, ghost draws them see-through by the overlay, collide counts them in every collision check. Unless they
collide they are disabled scene bodies.

The panel is the top of the side panel's Assembly tab (`shared/assembly_tab/layout.py`), above the steps planned and
run from it. It lists a window of the schedule's actions around the selected one (`action_window`); click a row to
jump, or scroll it a page with ▲ ▼ until the selection changes. The selected action's movements are buttons coloured by
kind, the selected one ringed: click one to select it.
Each row shows the mark the run gives its action (`request_marks`: pending, done, done with its end assumed). After a
Live IK or a plan, the action's later movements are drawn with the joints found, on the live base they were found at,
and the panel turns to the target of the movement they are for (`request_carry`); the drawing only. With the
workaround off, an action whose bar has a saved carry is drawn with it under those (`request_saved_carry`, the guide's).

Process folders are given relative to the Drive root (`drive.py`), e.g. "data_design_study/<process>", or absolute;
the Folder list holds the ones found two levels below the root when the monitor starts (`process_folders`), and the
monitor's `process_directory`.
Loading an old compas_fab export converts it into `<export>_process` (reused while up to date) and loads that.
The panel warns where a process robot or its tools differ from the configured real robot (`world/model_check.py`).

! Loading a relative folder needs the Drive root (HUSKY_DRIVE_ROOT or `drive_root`).
! Loading runs on a worker thread that only returns a result; viser nodes are added on the main thread.
"""

from __future__ import annotations

import asyncio
import traceback
from dataclasses import replace
from html import escape
from pathlib import Path

from typing import TYPE_CHECKING, Mapping, Sequence

from async_timeout import timeout
import numpy as np
from ...config import short_serial
from ...colors import INK, MOVED_GRASP, rgb, rgb01
from ...drive import drive_folder
from ...plugin_api.context import PluginContext
from ...plugin_api.plugin import HuskyPlugin, register
from ...shared.assembly_tab.layout import ACTIONS_BAND, ASSEMBLY_ICON, ASSEMBLY_TAB, PROCESS_BAND
from ...ui.css import group_buttons, group_tooltips_css, one_row_css
from ...ui.pose_input import PoseInput
from ...ui.scene_view import add_shape
from ...ui.visualization import quaternion_to_wxyz
from ...ui.second_press import SECOND_PRESS_SECONDS, SecondPress, show_waiting, waiting_group_css
from ...ui.style import (BUSY, CURRENT, FAIL, NONE, OK, REFUSAL_SHOWN, RING, SECTION_CTRL, block, chip, chip_line,
                         hover, section, swatch_chip, values)
from ...world.model_check import model_differences
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.legacy.timing import Stopwatch
from scaffolding_assembly_core.geometry import Pose, compose
from scaffolding_assembly_core.process import Action, Movement, Process, State, assumed_start_all, joints_at
from scaffolding_assembly_core.process.scenes import process_model
from ...shared.assembly_run_contract import live_problem
from ...shared.process_contract import (DEFAULT_RHINO_FILE, MARK_ASSUMED, MARK_DONE, RHINO_FOLDER, BaseOffset, Carry,
                                        Selection, StationPick, offset_drive, offset_of, offset_text, pick_text,
                                        station_problem, station_text)
from ...shared.assembly_planning.labels import Kind, MovementLabel, label_movement
from ...shared.assembly_planning.movement import mating_drives
from ...shared.assembly_planning.steps import as_run
from ...shared.movement_exec_contract import step_running
from ...shared.process_scene.scene_bodies import live_ids, process_obstacles, scene_bodies
from ...shared.process_scene.colors import BAR_LINE_COLOR, BAR_LINE_WIDTH
from .drawing import ProcessDrawing, bar_lines, load_robot_models
from .loading import load_process, process_folders, rhino_files
from .grasp_offset import grasp_move, hold_of, offset_grasps
from .placement import IDENTITY, is_identity, off_floor, placed, placement_text
from ...shared.runs.runs import BASE_SHIFT_RANGE, BASE_TURN_RANGE, GRASP_ROLL_RANGE, GRASP_SLIDE_RANGE
from ...ui.pose_input import yaw_from_xyzw

if TYPE_CHECKING:
    from scaffolding_assembly_core.ids import IdMap
    from ...config import RobotConfig

#: Give up on a load after this many seconds (converting an old export takes about 15).
LOAD_TIMEOUT = 300.0

#: Shown in place of the robot for a `bar_placing` action, which no robot acts in.
BY_HAND_LABEL = "by hand"

#: The movement buttons' only button before a load.
NO_MOVEMENT = "—"

#: The Folder list's only entry when no process is found.
NO_FOLDER = "—"

#: Whether the transfer workaround is on when the monitor starts: the transfer runs as a free move with empty tools.
TRANSFER_AS_FREE = True

#: Whether the process's obstacles from Rhino count in collision checks when the monitor starts.
#: ! Off: they were never measured (the cabinet stands 0.38 m off); the `obstacles` plugin's measured ones are the room.
#: The "Rhino obstacles" list: not shown, shown see-through and left out of collision checks, counted in them.
OBSTACLES_DISABLE, OBSTACLES_GHOST, OBSTACLES_COLLIDE = "disable", "ghost", "collide"
#: The Rhino file list's entry for no room on the as-built page.
NO_RHINO_FILE = "(no room)"

#: Scene ids of the `obstacles` plugin's measured obstacles; not the process's own "process/obstacles/…".
MEASURED_PREFIX = "obstacles/"


def _load_in_background(folder: Path, data_directory: Path, report) -> tuple[Process, dict, Stopwatch, list[str]]:
    """Load a process, converting an old export first, and read its robots' URDFs with their meshes.

    Runs on the worker thread.

    Args:
        folder: Process folder, or an old export.
        data_directory: The monitor's data directory, for converting an old export.
        report: Called with a progress string.

    Returns:
        tuple: The process, each robot's yourdfpy model by robot id, the stopwatch, and the loading's warnings.
    """
    watch, warnings = Stopwatch(), []
    process = load_process(folder, data_directory, report, watch, warnings.append)
    report("reading the robots' URDFs and meshes")
    models = load_robot_models(process)
    watch.lap("robot URDFs and meshes")
    return process, models, watch, warnings


#: Hover text of a movement's controller and end chips.
CONTROLLER_HINTS = {"position": "Position control: the arms follow the path exactly.",
                    "compliant": "Compliant control: the arms give way to contact while they follow the path.",
                    "": "No arm moves in this movement."}
ENDS_ON_HINTS = {"target": "It ends when the arms reach the target and the tools are done.",
                 "tools": "It ends when the tools are done.", "operator": "It ends when the operator confirms."}


#: Rows in a panel's action list: a window of the schedule, the selected action in the middle row.
ACTION_ROWS = 7


def action_window(current: int, count: int, rows: int = ACTION_ROWS) -> int:
    """The first action shown in an action list: `current` in the middle row, except near either end of the schedule.

    Args:
        current: Index of the selected action in the schedule.
        count: How many actions the schedule has.
        rows: How many rows the list has.

    Returns:
        int: Schedule index of the top row.
    """
    return max(0, min(current - rows // 2, count - rows))


@register
class ProcessPlugin(HuskyPlugin):
    """Shows the authored state at one movement at a time and steps through the schedule."""

    name = "process"
    tab_path = (ASSEMBLY_TAB,)
    # * The Assembly tab's icon: this plugin makes the tab, since the other three require it.
    icon = ASSEMBLY_ICON

    def __init__(self):
        """Start with nothing loaded."""
        #: The loaded process as authored, or None (`ProcessContract.authored`). Replaced on load, never edited.
        self.authored: Process | None = None
        #: Where the build stands (`ProcessContract.placement`), and the authored process placed there, or None.
        self.placement: Pose = IDENTITY
        self.process: Process | None = None
        #: Hold action -> (slide mm, roll degrees) (`ProcessContract.grasp_offsets`), applied after the placement.
        self.grasp_offsets: dict[str, tuple[float, float]] = {}
        # Why the last grasp Apply was refused, and when; the hold whose offset the sliders were last set to.
        self._grasp_refused, self._grasp_refused_at, self._grasp_for = "", 0.0, None
        #: The authored process placed, before the grasp offsets; the hold's target axes and what they were drawn for.
        self._placed: Process | None = None
        self._grasp_axes: dict[str, object] = {}
        self._grasp_axes_for: tuple | None = None
        # Why the last Apply of the build box was refused, and when (ROS time); "" after a placement it made.
        self._placement_refused, self._placement_refused_at = "", 0.0
        #: Apply once an action is marked done waits for its second press; the Apply button, once built.
        self._apply_press, self._apply = SecondPress(), None
        self._grasp_press = SecondPress()
        # The authored process the gizmo's preview lines were drawn for.
        self._preview_for: Process | None = None
        self._preview = None
        #: The build box (`setup` makes it); None before.
        self._pose: PoseInput | None = None
        #: Whether the transfer workaround is on (`ProcessContract.transfer_as_free`).
        self.transfer_as_free = TRANSFER_AS_FREE
        #: Action -> its base offset from Rhino's (`ProcessContract.base_offsets`); Reset base's second press, and
        #: why it or a save was refused last and when.
        self.base_offsets: dict[str, BaseOffset] = {}
        self._base_press = SecondPress()
        self._base_said, self._base_said_at = "", 0.0
        #: Action -> its own loading station (`ProcessContract.stations`); Reset station's second press. What it
        #: said shows where Reset base's does.
        self.stations: dict[str, StationPick] = {}
        #: Action -> the station the guide would choose now (`ProcessContract.open_stations`): never kept.
        self.open_stations: dict[str, StationPick] = {}
        self._station_press = SecondPress()
        #: The process as the panel shows it: with the workaround, jointing actions in run order (`as_run`).
        self._shown: Process | None = None
        #: Every (action, movement) of the shown schedule, in order (`Process.movements`); `index` points into it.
        self._movements: tuple[tuple[Action, Movement], ...] = ()
        #: Schedule index of each movement's action, and the first movement of each action with any.
        self._action_of: tuple[int, ...] = ()
        self._first_of: dict[int, int] = {}
        #: The assumed start joints of every shown movement (`assumed_start_all`), for drawing and the panel.
        self._assumed: dict = {}
        #: Each shown movement's index in the authored `process.movements()`; and the way back, where an authored
        #: movement not shown (the workaround's travel to load) goes to its action's first shown one.
        self._authored_index: tuple[int, ...] = ()
        self._shown_index: dict[int, int] = {}

        #: Index of the selected movement in `_movements`.
        self.index = 0

        #: Show the robot at the movement's target instead of its start.
        self.at_target = False

        #: What becomes of the process's obstacles: one of the "Rhino obstacles" list's entries.
        self.obstacles_mode = OBSTACLES_GHOST
        #: The Rhino file chosen as the as-built page's room (`ProcessContract.rhino_file`).
        self.rhino_file: Path | None = None
        # Why the last "Transfer workaround" change was refused, and when (ROS time); "" after a change it made.
        self._transfer_refused, self._transfer_refused_at = "", 0.0
        # The loaded process's obstacles from Rhino, by process id (`process_obstacles`).
        self._obstacles: frozenset[str] = frozenset()

        #: Goes up whenever the process or selected movement changes; the scene bodies are put again then.
        self.revision = 0

        #: Process id -> live scene id ("bars/B1" -> "process/bars/B1", planned robot -> real robot), as the scene
        #: bodies were put; None until they are.
        self.ids: IdMap | None = None
        #: Live scene id -> process id: the way back, e.g. for a body a planner reports.
        self.process_ids: IdMap | None = None

        self._load_task: asyncio.Task | None = None
        self._build_task: asyncio.Task | None = None
        # Written by the worker thread, read by draw; plain assignment, so no lock.
        self._progress = ""
        self._error = ""
        # Where the process's robots differ from the configured ones, one line per robot (`robot_differences`).
        self._robot_differences: list[str] = []

        #: Robot id -> its yourdfpy model, for the drawing.
        self._models: dict = {}
        #: The process's viser nodes, built after a load; None until built.
        self._drawing: ProcessDrawing | None = None
        #: The panel's boxes: the overlay drawn ("Process overlay"), its robots see-through ("Ghost robots", so the
        #: real robots show through), with the bodies that do not stand in the state ("Unbuilt bars"), and every
        #: bar's pink line and name at its assembly pose ("Rhino bar lines").
        self._visible, self._ghost, self._everything, self._bar_lines = True, True, False, False
        # True when the drawing is out of date and draw must re-pose it.
        self._stale = True
        # Schedule index of the action list's top row, as last drawn; clicks on a row are read against it.
        self._window_start = 0
        # The `revision` the operator last scrolled the action list at: until it changes, the list stays where it is.
        self._scrolled_at = -1
        # The `revision` the scene's obstacles were last put for.
        self._scene_revision = -1
        #: The (action id, movement id) whose bodies were put last, and those this tick's scene snapshot holds
        #: (`scene_shows`): the snapshot is taken before any plugin's update, so a put shows from the next tick on.
        self._put_for: tuple[str, str] | None = None
        self.scene_shows: tuple[str, str] | None = None
        # What `selection` last returned, kept while nothing in it changes.
        self._selection: Selection | None = None
        #: Each action's mark in its row, by action id (`request_marks`); the joints carried forward
        #: (`request_carry`); each action's saved carry (`request_saved_carry`). All cleared when a process loads.
        self._marks: dict[str, str] = {}
        self._carry: Carry | None = None
        self._saved_carries: dict[str, tuple[Carry, ...]] = {}

    # --- --- --- --- --- WHAT OTHER PLUGINS READ --- --- --- --- ---

    @property
    def selection(self) -> Selection | None:
        """Selection | None: The selected movement (`ProcessContract`); a new object whenever it changes."""
        selected = self.selected
        if selected is None:
            return None
        action, movement = selected
        index = self._authored_index[self.index]
        last = self._selection
        # * A flip of the workaround changes the shown action, though the authored index may stay.
        if (last is None or last.process is not self.process or last.index != index or last.action is not action
                or last.movement is not movement or last.ids is not self.ids
                or last.process_ids is not self.process_ids):
            self._selection = Selection(self.process, index, action, movement, self.ids, self.process_ids)
        return self._selection

    @property
    def selected(self) -> tuple[Action, Movement] | None:
        """tuple[Action, Movement] | None: The selected movement and its action, or None before a process is loaded."""
        return self._movements[self.index] if self._movements else None

    # --- --- --- --- --- SETUP --- --- --- --- ---

    def setup(self, ctx: PluginContext) -> None:
        """Build the panel at the top of the Assembly tab, the folder filled in; nothing loads before Load."""
        folder = ctx.config.process_directory
        # * First in the Assembly tab: pick the action and movement here, then plan and run them below.
        with ctx.view.ui(band=PROCESS_BAND) as gui:
            gui.add_html(section("process", SECTION_CTRL))
            self._status = gui.add_html("")
            # * The processes found on the Drive, and the monitor's own process_directory wherever it is.
            listed = process_folders(ctx.config.drive_root)
            if folder and str(folder) not in listed:
                listed.append(str(folder))
            options = listed or [NO_FOLDER]
            self._folder = gui.add_dropdown("Folder", options, initial_value=str(folder) if folder else options[0],
                                            hint="The processes (process.json) and old compas_fab exports two "
                                                 "folders below the Drive root, as the monitor started, newest "
                                                 "first; an old export is converted into <export>_process next to it")
            load = gui.add_button("Load", hint="Load the folder picked above; an old export is converted first "
                                               "(about 15 s) unless its <export>_process copy is up to date")
            rhino = rhino_files(ctx.config.drive_root)
            chosen = DEFAULT_RHINO_FILE if DEFAULT_RHINO_FILE in rhino else NO_RHINO_FILE
            self._rhino = gui.add_dropdown("Rhino file", [NO_RHINO_FILE, *rhino], initial_value=chosen,
                                           hint=f"The Rhino file in \"{RHINO_FOLDER}\" this process was built in, as "
                                                "the monitor started, newest first: its environment layer is the "
                                                "room on the as-built page. Only the page reads it.")
            self._choose_rhino(ctx, chosen)
            self._transfer = gui.add_checkbox("Transfer workaround", initial_value=TRANSFER_AS_FREE,
                                              hint="Run the transfer as a free move with empty tools to the insert "
                                                   "start; you place the bar there. Lists and draws each jointing "
                                                   "action in that order. Replan after a change.")
            self._rhino_obstacles = gui.add_dropdown(
                "Rhino obstacles", [OBSTACLES_DISABLE, OBSTACLES_GHOST, OBSTACLES_COLLIDE],
                initial_value=OBSTACLES_GHOST,
                hint="The process's obstacles from Rhino (e.g. the cabinet). disable: not shown, not checked. ghost: "
                     "drawn see-through, not checked. collide: counted in every collision check: base and arm "
                     "planners, clearances, assembly planning. The measured obstacles (obstacles plugin) always "
                     "count. Replan after a change to or from collide.")
            # ! Always one line, so nothing below it moves.
            self._collide_status = gui.add_html("")
            gui.add_html(section("build", SECTION_CTRL))
            self._pose = PoseInput(ctx, gui, f"{ctx.view.scene_root}/process_placement", "Build", gizmo_scale=0.8,
                                   hint="Where the build stands: the authored world frame in the world. Bars, "
                                        "halves, obstacles and arm targets move; robot bases too, kept on the "
                                        "floor; the floor stays. Apply to place it.")
            place = self._apply = gui.add_button(
                "Apply", hint="Place the build at the pose above: the run keeps it. Once an action is marked done, "
                              "on a second press; refused while a step runs. Replan after.")
            # ! Always one line, so nothing below it moves.
            self._placement_status = gui.add_html("")
            gui.add_html(section("grasp", SECTION_CTRL))
            # * Always there, grey unless a hold's action is selected: shown only then, they would move what is below.
            self._slide = gui.add_slider("Slide mm", min=GRASP_SLIDE_RANGE[0], max=GRASP_SLIDE_RANGE[1], step=1.0,
                                         initial_value=0.0, disabled=True,
                                         hint="Slide the support gripper's grasp along its bar, mm (the bar's z), "
                                              "for the selected hold (_H or _HR). Apply to move it.")
            self._roll = gui.add_slider("Roll °", min=GRASP_ROLL_RANGE[0], max=GRASP_ROLL_RANGE[1], step=1.0,
                                        initial_value=0.0, disabled=True,
                                        hint="Roll the support gripper's grasp about its bar, degrees, for the "
                                             "selected hold. Apply to move it.")
            grasp = self._grasp_buttons = gui.add_button_group(
                "Grasp", ["Apply", "Reset"],
                hint="Apply: the hold's targets from its approach to its release's retreat move with the grasp, the "
                     "run keeps it. Reset: as authored. Refused while a step runs. Replan after.")
            # ! Always one line, so nothing below it moves.
            self._grasp_status = gui.add_html("")
            gui.add_html(section("base", SECTION_CTRL))
            self._reset_base = gui.add_button(
                "Reset base", hint="Drives to the selected action's start go to Rhino's base again, not to the base "
                                   "kept for it with Save base (in the guide or the steps). On a second press; refused "
                                   "while a step runs. The run keeps the change.")
            self._reset_station = gui.add_button(
                "Reset station", hint="Drop the loading station kept for the selected action (the guide's Station "
                                      "row, its Save base on the drive to the loading station, or its own choice "
                                      "once that drive was sent): the guide chooses among the robot's stations "
                                      "from the lab file again. On a second press; refused while a step runs. The "
                                      "run keeps the change.")
            # ! Always one line, so nothing below it moves.
            self._base_status = gui.add_html("")
        # * assembly_run's RUN band sits between the process and its actions (`layout.py`).
        with ctx.view.ui(band=ACTIONS_BAND) as gui:
            self._actions_title = gui.add_html(section("actions", SECTION_CTRL))
            # * A window of the schedule that follows the selection: click a row to jump to that action.
            self._action_rows = [gui.add_button("·", color=rgb(NONE)) for _ in range(ACTION_ROWS)]
            scroll = gui.add_button_group("Scroll", ["▲", "▼"],
                                          hint="Scroll the list a page up or down; the selection stays, and the list "
                                               "follows it again once it changes")
            gui.add_html(section("step", SECTION_CTRL))
            self._slider = gui.add_slider("Step", min=0, max=1, step=1, initial_value=0)
            go = gui.add_button_group("Go", ["◀ action", "◀ mv", "mv ▶", "action ▶"],
                                      hint="Previous / next movement, or jump to the previous / next action")
            show = gui.add_button_group("Show", ["Start", "Target"],
                                        hint="The robot at the movement's start state, or at its target configuration")
            # * What the process draws over the live scene at the selected movement; standing bodies are always drawn.
            overlay = gui.add_checkbox("Process overlay", initial_value=True,
                                       hint="Draw the process at this movement over the live scene: the planned "
                                            "robots in blue with their tools and the bars they hold, and the Rhino "
                                            "obstacles while they don't collide. Off: the live scene only")
            ghost = gui.add_checkbox("Ghost robots", initial_value=True,
                                     hint="The blue planned robots, their tools and the bars they hold: see-through "
                                          "when ticked, so the real robots show through; solid when not. The Rhino "
                                          "obstacles and unbuilt bars are always see-through")
            unbuilt = gui.add_checkbox("Unbuilt bars", initial_value=False,
                                       hint="Also draw the bars not built yet at this movement, with their joints, "
                                            "see-through")
            bar_lines = gui.add_checkbox("Rhino bar lines", initial_value=False,
                                         hint="Every bar's centre line and name, pink, where the design puts it "
                                              "once built: a ruler of the Rhino poses.")
            # ! The selected movement's details change with it, so they keep a fixed height: the movement buttons
            #   and the Assembly tab's buttons are below them.
            self._which = gui.add_html("")
            # * The selected action's movements by their old codes, in their kinds' colours, the selected one ringed;
            #   hovering another shows its old name and what it does (`_movement_css`). No viser hint: it would sit
            #   over those.
            self._moves = gui.add_button_group("Movement", [NO_MOVEMENT])
            self._moves_style = gui.add_html("")
            self._details = gui.add_html("")
            self._error_text = gui.add_html("")

        # ! Route every viser callback through defer so it runs on the main thread.
        load.on_click(ctx.defer("load process", lambda: self.load(ctx, Path(self._folder.value.strip()))))
        place.on_click(ctx.defer("place the build", lambda: self.apply_placement(ctx, self._pose.pose)))
        grasp.on_click(ctx.defer_value("grasp offset", lambda label: self._on_grasp(ctx, str(label))))
        self._reset_base.on_click(ctx.defer("reset base", lambda: self.reset_base(ctx)))
        self._reset_station.on_click(ctx.defer("reset station", lambda: self.reset_station(ctx)))
        self._ctx = ctx
        # ! Operator clicks only: draw writes the boxes back, and viser calls back for that too, which could undo a
        #   click queued in the same tick.
        self._transfer.on_update(ctx.defer_value("Transfer workaround",
                                                 lambda value: self.set_transfer_as_free(ctx, bool(value)),
                                                 operator_only=True))
        self._rhino.on_update(ctx.defer_value("Rhino file", lambda name: self._choose_rhino(ctx, str(name))))
        self._rhino_obstacles.on_update(ctx.defer_value("Rhino obstacles",
                                                        lambda value: self.set_obstacles_mode(ctx, str(value)),
                                                        operator_only=True))
        # ! Operator drags only: draw writes the slider back, and viser calls back for that too, late, which could
        #   select an older movement after quick clicks on ◀ mv / mv ▶.
        self._slider.on_update(ctx.defer_value("select step", lambda value: self.select(int(value)),
                                               operator_only=True))
        go.on_click(ctx.defer_value("step button", self._on_go))
        self._moves.on_click(ctx.defer_value("select movement", lambda code: self._on_movement(str(code))))
        show.on_click(ctx.defer_value("show", lambda label: self._set_at_target(label == "Target")))
        for box, name in ((overlay, "_visible"), (ghost, "_ghost"), (unbuilt, "_everything")):
            box.on_update(ctx.defer_value(box.label, lambda value, name=name: self._set_view(name, bool(value))))
        bar_lines.on_update(ctx.defer_value("Rhino bar lines", lambda value: setattr(self, "_bar_lines", bool(value))))
        for row, button in enumerate(self._action_rows):
            button.on_click(ctx.defer("select action", lambda row=row: self._on_action_row(row)))
        scroll.on_click(ctx.defer_value("scroll actions", self._on_scroll))

    # --- --- --- --- --- COMMANDS (intents, on the main thread) --- --- --- --- ---

    def load(self, ctx: PluginContext, folder: Path) -> None:
        """Start loading a process folder, replacing the current process when done.

        Args:
            ctx: This plugin's context.
            folder: The process folder (relative to the Drive root, or absolute), or an old export to convert first.
        """
        if self._load_task is not None and not self._load_task.done():
            ctx.log_info("load ignored: a process is already loading")
            return
        try:
            folder = drive_folder(ctx.config.drive_root, folder)
        except FileNotFoundError as error:
            self._error = str(error)
            ctx.log_warn(self._error)
            return
        self._load_task = ctx.spawn(f"load {folder.name}", self._load(ctx, folder), survives_soft_stop=True)

    def request_select(self, index: int) -> None:
        """Select a movement for another plugin (`ProcessContract.request_select`): `select` its shown movement.

        Args:
            index: The movement's index into the authored `process.movements()`; clamped, ignored while no process
                is loaded. One not shown selects its action's first shown movement.
        """
        if self._movements:
            self.select(self._shown_index[max(0, min(int(index), len(self._shown_index) - 1))])

    def request_placement(self, placement: Pose) -> None:
        """Place the build for the run (`ProcessContract.request_placement`): refused only while a step runs.

        Args:
            placement: The authored world frame in the world.
        """
        refusal = step_running(self._ctx.world.robots)
        if refusal:
            self._ctx.log_warn(f"the run's build placement not applied: {refusal}")
            return
        self._place(self._ctx, placement)

    def request_base_offsets(self, offsets: Mapping[str, BaseOffset]) -> None:
        """Use the run's base offsets (`ProcessContract.request_base_offsets`): refused only while a step runs."""
        if refusal := step_running(self._ctx.world.robots):
            self._ctx.log_warn(f"the run's base offsets not applied: {refusal}")
            return
        if dict(offsets) != self.base_offsets:
            self.base_offsets = dict(offsets)
            self._changed()

    def request_save_base(self, action_id: str, serial: str) -> tuple[str, dict]:
        """Keep a robot's live base as an action's base offset (`ProcessContract.request_save_base`)."""
        ctx = self._ctx
        rhino = _rhino_floor(self.process, action_id) if self.process is not None else None
        problem = self._no_save(action_id, serial, "" if rhino is not None else f"{action_id} has no base at its start")
        offset = None
        if not problem:
            offset = offset_of(rhino, self._floor(serial))
            low, high = BASE_SHIFT_RANGE
            if not (low <= offset[0] <= high and low <= offset[1] <= high
                    and BASE_TURN_RANGE[0] <= offset[2] <= BASE_TURN_RANGE[1]):
                problem = f"{offset_text(offset)}: further than {high:g} mm from Rhino's; drive closer first"
        if problem:
            ctx.log_warn(f"base not kept for {action_id}: {problem}")
            return f"not saved: {problem}", {}
        self.base_offsets = {**self.base_offsets, action_id: offset}
        self._changed()
        line = f"{short_serial(serial)}'s base kept for {action_id}: {offset_text(offset)}; the run keeps it"
        ctx.log_info(line)
        return line, self._save_record(action_id, serial, offset=list(offset))

    def _no_save(self, action_id: str, serial: str, action_problem: str = "") -> str:
        """Why a robot's live base cannot be kept for an action now; "" when it can.

        `action_problem`: what the caller has against the action itself, told before a step running or the robot.
        """
        ctx = self._ctx
        robot = ctx.scene.snapshot.robots.get(robot_id(serial))
        return ("no process loaded" if self.process is None else
                f"{action_id} is not in the process" if action_id not in self.process.actions else
                action_problem or step_running(ctx.world.robots) or
                (f"{short_serial(serial)} is not in the scene" if robot is None else live_problem(robot, ctx.now())))

    def _floor(self, serial: str) -> tuple[float, float, float]:
        """A robot's live base on the floor: (x, y, yaw), metres and radians."""
        live = self._ctx.kinematics.base_pose(serial)
        return float(live.position[0]), float(live.position[1]), yaw_from_xyzw(live.orientation)

    def _save_record(self, action_id: str, serial: str, **kept) -> dict:
        """The run's record of a live base kept for an action: `kept`, the robot, its base and its arm joints."""
        live = self._ctx.kinematics.base_pose(serial)
        robot = self._ctx.scene.snapshot.robots[robot_id(serial)]
        arms = {name: float(value) for name, value in robot.joints.items() if "ur_arm" in name}
        return {"action": action_id, "serial": serial, **kept,
                "base": [*map(float, live.position), *map(float, live.orientation)], "joints": arms}

    def request_stations(self, stations: Mapping[str, Sequence]) -> None:
        """Use the run's loading stations (`ProcessContract.request_stations`): refused only while a step runs."""
        if refusal := step_running(self._ctx.world.robots):
            self._ctx.log_warn(f"the run's loading stations not applied: {refusal}")
            return
        if dict(stations) != self.stations:
            self.stations = {action: StationPick(*pick) for action, pick in stations.items()}
            self._changed()

    def request_set_station(self, action_id: str, pick: StationPick) -> str:
        """Make `pick` an action's own loading station (`ProcessContract.request_set_station`)."""
        ctx = self._ctx
        wrong = station_problem(pick.pose)
        problem = ("no process loaded" if self.process is None else
                   f"{action_id} is not in the process" if action_id not in self.process.actions else
                   step_running(ctx.world.robots) or (f"a loading station {wrong}" if wrong else ""))
        if problem:
            ctx.log_warn(f"loading station not set for {action_id}: {problem}")
            return f"not set: {problem}"
        self.stations = {**self.stations, action_id: pick}
        self._changed()
        line = f"{action_id}: {pick_text(action_id, pick)}; the run keeps it"
        ctx.log_info(line)
        return line

    def request_save_station(self, action_id: str, serial: str) -> tuple[str, dict]:
        """Keep a robot's live base as an action's own loading station (`ProcessContract.request_save_station`)."""
        ctx = self._ctx
        problem = self._no_save(action_id, serial)
        station = None
        if not problem:
            station = self._floor(serial)
            if wrong := station_problem(station):
                problem = f"a loading station {wrong}"
        if problem:
            ctx.log_warn(f"loading station not kept for {action_id}: {problem}")
            return f"not saved: {problem}", {}
        self.stations = {**self.stations, action_id: StationPick(*station)}
        self._changed()
        line = (f"{short_serial(serial)}'s base kept as {action_id}'s loading station: {station_text(station)}; the "
                f"run keeps it")
        ctx.log_info(line)
        return line, self._save_record(action_id, serial, station=list(station))

    def request_open_station(self, action_id: str, pick: StationPick | None) -> None:
        """Note the guide's open choice for an action (`ProcessContract.request_open_station`)."""
        if pick is None:
            self.open_stations.pop(action_id, None)
        else:
            self.open_stations[action_id] = pick

    def request_reset_station(self, action_id: str) -> str:
        """Drop an action's own loading station (`ProcessContract.request_reset_station`)."""
        ctx = self._ctx
        refusal = ("no process loaded" if self.process is None else
                   f"{action_id} has no loading station of its own" if action_id not in self.stations else
                   step_running(ctx.world.robots))
        if refusal:
            return f"not reset: {refusal}"
        self.stations = {each: station for each, station in self.stations.items() if each != action_id}
        ctx.log_info(f"loading station of {action_id} reset: the guide chooses among the lab file's stations")
        self._changed()
        return f"{action_id}: the guide chooses its loading station again"

    def reset_station(self, ctx: PluginContext) -> None:
        """Reset station, from the panel: on a second press, the guide chooses the selected action's station again.

        A press that cannot reset says why at once, with no second press asked.
        """
        selected = self.selected
        action_id = selected[0].id if selected is not None else None
        ready = self.process is not None and action_id in self.stations and not step_running(ctx.world.robots)
        if ready and not self._station_press.press(ctx.now(), action_id):
            return
        self._base_said, self._base_said_at = self.request_reset_station(action_id), ctx.now()

    def reset_base(self, ctx: PluginContext) -> None:
        """Reset base, from the panel: on a second press, drives to the selected action's start go to Rhino's base."""
        selected = self.selected
        action_id = selected[0].id if selected is not None else None
        refusal = ("no process loaded" if self.process is None else
                   f"{action_id} has no base offset" if action_id not in self.base_offsets else
                   step_running(ctx.world.robots))
        if refusal:
            self._base_said, self._base_said_at = f"not reset: {refusal}", ctx.now()
            return
        if not self._base_press.press(ctx.now(), action_id):
            return
        self.base_offsets = {each: offset for each, offset in self.base_offsets.items() if each != action_id}
        self._base_said, self._base_said_at = f"{action_id}: Rhino's base again", ctx.now()
        ctx.log_info(f"base offset of {action_id} reset: drives to its start go to Rhino's base")
        self._changed()

    def drive_target(self, action_id: str, rhino: tuple[float, float, float]) -> tuple[tuple[float, float, float], str]:
        """Where a drive to an action's start goes (`ProcessContract.drive_target`)."""
        return offset_drive(self.base_offsets, action_id, rhino)

    def request_grasp_offsets(self, offsets: Mapping[str, tuple[float, float]]) -> None:
        """Move the holds' grasps for the run (`ProcessContract.request_grasp_offsets`): refused only while a step runs.

        Args:
            offsets: Hold action -> (slide mm, roll degrees); those not given are as authored.
        """
        refusal = step_running(self._ctx.world.robots)
        if refusal:
            self._ctx.log_warn(f"the run's grasp offsets not applied: {refusal}")
            return
        self._offset(self._ctx, {hold: offset for hold, offset in offsets.items() if offset != (0.0, 0.0)})

    def apply_grasp_offset(self, ctx: PluginContext, hold: str, slide_mm: float, roll_deg: float) -> None:
        """Move one hold's grasp, from the panel: refused without a process or while a step runs.

        ! Once the hold's gripper has closed on the bar the targets would no longer match where it really grips, and
          the retreat would push the open jaws against the bar: only on a second press, warned.

        Args:
            ctx: This plugin's context.
            hold: The hold's `bar_holding` action id.
            slide_mm: Along the bar, mm; with `roll_deg` 0 too: as authored.
            roll_deg: About the bar, degrees.
        """
        refusal = "no process loaded" if self.authored is None else step_running(ctx.world.robots)
        if refusal:
            self._grasp_refused, self._grasp_refused_at = refusal, ctx.now()
            ctx.log_warn(f"grasp of {hold} not moved: {refusal}")
            return
        offsets = {each: offset for each, offset in self.grasp_offsets.items() if each != hold}
        if (slide_mm, roll_deg) != (0.0, 0.0):
            offsets[hold] = (float(slide_mm), float(roll_deg))
        closed = offsets != self.grasp_offsets and self._hold_closed(hold)
        if closed and not self._grasp_press.press(ctx.now(), f"grasp {hold} {slide_mm:g} {roll_deg:g}"):
            self._grasp_refused = (f"{hold}'s gripper may already hold the bar where it was authored, and the retreat "
                                   f"would push the open jaws against it. Press again to move it")
            self._grasp_refused_at = ctx.now()
            ctx.log_warn(f"grasp of {hold} not moved: {self._grasp_refused}")
            return
        if closed:
            ctx.log_warn(f"grasp of {hold} moved though its gripper already closed on the bar")
        self._grasp_refused = ""
        self._offset(ctx, offsets)

    def _hold_closed(self, hold: str) -> bool:
        """Whether the hold's gripper may have closed on the bar.

        The run marked the hold or anything scheduled after it done, or the close or the release is selected: the guide
        stops on a finished close until Done marks it.
        """
        schedule = self.authored.schedule
        if any(self._marks.get(action) in (MARK_DONE, MARK_ASSUMED) for action in schedule[schedule.index(hold):]):
            return True
        selected = self.selected
        if selected is None:
            return False
        action, movement = selected
        return ((action.id == hold and movement.id.endswith("_close"))
                or (action.type == "bar_holding_release" and hold_of(self.authored, action.id) == hold))

    def request_marks(self, marks: Mapping[str, str]) -> None:
        """Show each action's mark in its row (`ProcessContract.request_marks`), replacing the marks given before.

        Args:
            marks: Action id -> MARK_PENDING, MARK_DONE or MARK_ASSUMED.
        """
        self._marks = dict(marks)

    def request_carry(self, carry: Carry | None) -> None:
        """Draw an action's later movements with joints found live (`ProcessContract.request_carry`); None: as authored.

        Args:
            carry: The joints, the robot and from which movement on; or None.
        """
        self._carry = carry
        # * Found for the selected movement: show its target, the goal they are, as the old monitor's goal ghost did.
        selected = self.selected
        found_for = (carry.action_id, carry.movement_id) if carry is not None else None
        if selected is not None and found_for == (selected[0].id, selected[1].id):
            self.at_target = True
        self._stale = True

    def request_saved_carry(self, action_id: str, carries: Sequence[Carry]) -> None:
        """Draw an action's movements with its bar's saved carry (`ProcessContract.request_saved_carry`)."""
        self._saved_carries[action_id] = tuple(carries)
        self._stale = True

    def request_show(self, at_target: bool) -> None:
        """Draw the selected movement at its target or its start (`ProcessContract.request_show`)."""
        self._set_at_target(at_target)

    def select(self, index: int) -> None:
        """Select a movement by index into `_movements`, clamped; ignored before a process is loaded."""
        if not self._movements:
            return
        index = max(0, min(int(index), len(self._movements) - 1))
        # * The same movement again changes nothing: the scene bodies are not put again.
        if index == self.index:
            return
        self.index = index
        self._changed()

    def set_transfer_as_free(self, ctx: PluginContext, on: bool) -> None:
        """Turn the transfer workaround on or off: the list is built again, on the same authored movement if shown.

        Refused while movement_exec has a robot's lease for a step (`step_running`): the step being run must not
        change under it; `draw` puts the box back, and a chip under the boxes says why for REFUSAL_SHOWN s.

        Args:
            ctx: This plugin's context.
            on: Whether the workaround is on.
        """
        # A repeated value (e.g. two clicks queued in one tick) changes nothing.
        if on == self.transfer_as_free:
            return
        refusal = step_running(ctx.world.robots)
        if refusal:
            self._transfer_refused, self._transfer_refused_at = refusal, ctx.now()
            ctx.log_warn(f"Transfer workaround not changed: {refusal}")
            return
        self._transfer_refused = ""
        self.transfer_as_free = on
        if self.process is not None:
            authored = self._authored_index[self.index] if self._movements else 0
            self._show()
            self.index = self._shown_index.get(authored, 0)
        self._changed()
        ctx.log_info("Transfer workaround on: jointing actions shown and run transit, place, grasp, insert" if on
                     else "Transfer workaround off: jointing actions as authored")

    def _choose_rhino(self, ctx: PluginContext, name: str) -> None:
        """Keep the path of the Rhino file picked; nothing else reads the list."""
        root = ctx.config.drive_root
        self.rhino_file = None if name == NO_RHINO_FILE or root is None else Path(root) / RHINO_FOLDER / name

    def apply_placement(self, ctx: PluginContext, placement: Pose) -> None:
        """The build box's Apply: place the build; refused while a step runs, on a second press once an action is done.

        A refusal shows as a chip under the box for REFUSAL_SHOWN s, and the box goes back to the placement there is.

        Args:
            ctx: This plugin's context.
            placement: The authored world frame in the world.
        """
        done = [action_id for action_id, mark in self._marks.items() if mark in (MARK_DONE, MARK_ASSUMED)]
        refusal = "no process loaded" if self.authored is None else step_running(ctx.world.robots)
        if not refusal and done:
            doubt = (f"{len(done)} action{'s' if len(done) > 1 else ''} marked done ({done[0]} first) where the build "
                     f"stood")
            if not self._apply_press.press(ctx.now(), "apply"):
                refusal = f"{doubt}: press Apply again within {SECOND_PRESS_SECONDS:g} s to place it anyway"
            else:
                ctx.log_warn(f"build placed anyway: {doubt}; their marks stay")
        if refusal:
            self._placement_refused, self._placement_refused_at = refusal, ctx.now()
            ctx.log_warn(f"build not placed: {refusal}")
            self._set_box(self.placement)
            return
        self._placement_refused = ""
        self._place(ctx, placement)

    def _place(self, ctx: PluginContext, placement: Pose) -> None:
        """Place the authored process at `placement`; the same movement stays selected, the overlay is drawn again."""
        self._set_box(placement)
        same = (is_identity(placement) and is_identity(self.placement)) or placement == self.placement
        if same or self.authored is None:
            self.placement = placement
            return
        self.placement = placement
        self._serve()
        lifted = " (off the floor plane: robot bases stay on the floor, the arms reach the targets by live IK)"
        ctx.log_info(f"build placed at {placement_text(placement)}{lifted if off_floor(placement) else ''}; replan")

    def _offset(self, ctx: PluginContext, offsets: dict[str, tuple[float, float]]) -> None:
        """Serve the process with these grasp offsets, each change logged."""
        if offsets == self.grasp_offsets or self.authored is None:
            self.grasp_offsets = offsets
            return
        for hold in sorted({*offsets, *self.grasp_offsets}):
            if offsets.get(hold) != self.grasp_offsets.get(hold):
                slide, roll = offsets.get(hold, (0.0, 0.0))
                ctx.log_info(f"grasp of {hold}: slid {slide:g} mm, rolled {roll:g}° from the authored one; replan")
        self.grasp_offsets = offsets
        self._serve()

    def _serve(self) -> None:
        """Serve the authored process placed and with its grasp offsets; the same movement stays selected."""
        authored = self._authored_index[self.index] if self._movements else 0
        self._placed = placed(self.authored, self.placement)
        self.process = offset_grasps(self._placed, self.grasp_offsets)
        self._show()
        self.index = self._shown_index.get(authored, 0)
        # * Found on the old process: drawn there no more.
        self._carry, self._grasp_for = None, None
        self._forget_drawing()
        self._changed()

    def _on_grasp(self, ctx: PluginContext, label: str) -> None:
        """Apply or Reset of the grasp box, for the selected movement's hold."""
        selected = self.selected
        hold = hold_of(self.authored, selected[0].id) if selected is not None and self.authored is not None else None
        if hold is None:
            self._grasp_refused, self._grasp_refused_at = "select a movement of a hold (_H or _HR)", ctx.now()
            return
        if label == "Reset":
            self._slide.value = self._roll.value = 0.0
            self.apply_grasp_offset(ctx, hold, 0.0, 0.0)
        else:
            self.apply_grasp_offset(ctx, hold, float(self._slide.value), float(self._roll.value))

    @property
    def obstacles_collide(self) -> bool:
        """bool: Whether the process's obstacles count in collision checks (`ProcessContract.obstacles_collide`)."""
        return self.obstacles_mode == OBSTACLES_COLLIDE

    def set_obstacles_mode(self, ctx: PluginContext, mode: str) -> None:
        """Hide the process's obstacles, draw them see-through, or count them in every collision check.

        Args:
            ctx: This plugin's context.
            mode: One of the "Rhino obstacles" list's entries.
        """
        # A repeated value (e.g. two clicks queued in one tick) changes nothing: the bodies are not put again.
        if mode == self.obstacles_mode:
            return
        collided = self.obstacles_collide
        self.obstacles_mode = mode
        if self.obstacles_collide == collided:
            self._stale = True  # * Only the drawing changes: the plans stand.
        else:
            self._changed()
        ctx.log_info({OBSTACLES_COLLIDE: "Rhino obstacles now count in every collision check",
                      OBSTACLES_GHOST: "Rhino obstacles are drawn only: left out of every collision check; replan",
                      OBSTACLES_DISABLE: "Rhino obstacles are hidden: left out of every collision check; replan"}[mode])

    def _set_at_target(self, at_target: bool) -> None:
        """Show the start state, or the target."""
        if at_target != self.at_target:
            self.at_target = at_target
            self._stale = True

    def _on_go(self, label: str) -> None:
        """Go to the previous or next movement or action."""
        if not self._movements:
            return
        current = self._action_of[self.index]
        if label == "◀ mv":
            self.select(self.index - 1)
        elif label == "mv ▶":
            self.select(self.index + 1)
        elif label == "◀ action":
            # First movement of this action, or of the previous action with movements if already there.
            earlier = [first for action, first in self._first_of.items() if first < self.index and action <= current]
            self.select(max(earlier) if earlier else 0)
        elif label == "action ▶":
            later = [first for first in self._first_of.values() if first > self.index]
            if later:
                self.select(min(later))

    def _on_movement(self, code: str) -> None:
        """Select the movement of the selected action with this code (a movement button); any other does nothing.

        ? Read against the action selected when it runs: a click in the same tick as a jump to another action selects
          that action's movement with the code, if it has one.
        """
        if not self._movements:
            return
        codes = [label.code for label in self._labels(self._movements[self.index][0])]
        if code in codes:
            self.select(self._first_of[self._action_of[self.index]] + codes.index(code))

    def _on_action_row(self, row: int) -> None:
        """Jump to the first movement of the action shown in a row of the list; empty rows and actions do nothing."""
        first = self._first_of.get(self._window_start + row)
        if first is not None:
            self.select(first)

    def _on_scroll(self, label: str) -> None:
        """Scroll the action list a page up ("▲") or down ("▼"), the selection kept."""
        count = len(self.process.schedule) if self.process is not None else 0
        page = ACTION_ROWS if label == "▼" else -ACTION_ROWS
        self._window_start = max(0, min(self._window_start + page, count - ACTION_ROWS))
        self._scrolled_at = self.revision

    def _set_view(self, name: str, on: bool) -> None:
        """Turn a box of the overlay on or off: "_visible", "_ghost" or "_everything"; the next draw applies it."""
        setattr(self, name, on)
        self._stale = True

    def _changed(self) -> None:
        """Note that the process or the selection changed."""
        self.revision += 1
        self._stale = True

    # --- --- --- --- --- TASKS --- --- --- --- ---

    async def _load(self, ctx: PluginContext, folder: Path) -> None:
        """Load a process on the worker thread, then swap it in; failures go to the panel and log, not raised."""
        folder = Path(folder).expanduser()
        self._error, self._progress = "", f"loading {folder}"
        try:
            async with timeout(LOAD_TIMEOUT):
                process, models, watch, warnings = await ctx.run_in_thread(
                    _load_in_background, folder, ctx.config.data_directory,
                    lambda text: setattr(self, "_progress", text))
                differences = await ctx.run_in_thread(robot_differences, process, ctx.config.robots)
        except asyncio.TimeoutError:
            self._error = f"timed out after {LOAD_TIMEOUT}s waiting for the process to load"
            ctx.log_error(self._error)
            return
        except Exception as failure:
            self._error = f"{type(failure).__name__}: {failure}"
            ctx.log_error(f"could not load {folder}:\n{traceback.format_exc()}")
            return
        finally:
            self._progress = ""

        # * Swap in on the main thread; `update` builds the new nodes on demand.
        self._forget_drawing()
        self._take(process)
        self._models = models
        # The converted copy, for an old export.
        root = ctx.config.drive_root
        source = process.folder
        self._folder.value = str(source.relative_to(root) if root and source.is_relative_to(root) else source)
        self._changed()
        ctx.log_info(f"loaded {source} in {watch.summary()}; "
                     f"{len(process.schedule)} actions, {len(self._movements)} movements")
        for line in warnings:
            ctx.log_warn(line)
        self._robot_differences = differences
        for line in differences:
            ctx.log_warn(f"a process robot differs from the configured one: {line}")

    def _take(self, process: Process) -> None:
        """Make `process` the loaded one, with its movement list and assumed starts, and select its first movement.

        The old process's marks and carried joints go with it; it stands where it was authored until a run or Apply
        places it.
        """
        self.authored, self.placement, self.grasp_offsets, self._grasp_for = process, IDENTITY, {}, None
        self.base_offsets, self.stations, self.open_stations = {}, {}, {}
        self._placed = process
        self._set_box(IDENTITY)
        self.process, self.index = process, 0
        self._marks, self._carry, self._saved_carries = {}, None, {}
        self._show()
        self._obstacles = process_obstacles(process)

    def _set_box(self, placement: Pose) -> None:
        """Show a placement in the build box, once `setup` made it."""
        if self._pose is not None:
            self._pose.set(placement)

    def _forget_drawing(self) -> None:
        """Drop the overlay (and stop one being built): `update` draws the process again."""
        if self._build_task is not None:
            self._build_task.cancel()
        if self._drawing is not None:
            self._drawing.remove()
            self._drawing = None

    def _show(self) -> None:
        """Build the shown process (`as_run`), its movement list, assumed starts and the maps to authored indices."""
        process = self.process
        self._shown = shown = as_run(process, self.transfer_as_free)
        schedule_index = {action_id: index for index, action_id in enumerate(process.schedule)}
        self._movements = tuple(shown.movements())
        self._action_of = tuple(schedule_index[action.id] for action, _ in self._movements)
        self._first_of = {}
        for index, action in enumerate(self._action_of):
            self._first_of.setdefault(action, index)
        self._assumed = assumed_start_all(shown)
        authored = {(action.id, movement.id): index for index, (action, movement) in enumerate(process.movements())}
        self._authored_index = tuple(authored[(action.id, movement.id)] for action, movement in self._movements)
        listed = {index: shown_index for shown_index, index in enumerate(self._authored_index)}
        self._shown_index = {index: listed.get(index, self._first_of[schedule_index[action_id]])
                             for (action_id, _), index in authored.items()}

    async def _build(self, ctx: PluginContext) -> None:
        """Add the process's viser nodes, spread over ticks."""
        self._progress = "drawing the process"
        watch = Stopwatch()
        drawing = ProcessDrawing(ctx.view, f"{ctx.view.scene_root}/overlay", self.process, self._models)
        drawing.set_ghost(self._ghost)
        drawing.set_bar_lines(self._bar_lines)
        try:
            for _ in drawing.build():
                await ctx.next_tick()
        except BaseException:
            drawing.remove()  # cancelled by a new load, or failed: leave nothing half-built
            raise
        finally:
            self._progress = ""
        self._drawing = drawing
        self._stale = True
        ctx.log_info(f"drew the process in {watch.summary()} (spread over ticks)")

    # --- --- --- --- --- TICK --- --- --- --- ---

    def update(self, ctx: PluginContext) -> None:
        """Put the selected movement's obstacles into the scene, and start building the process's viser nodes."""
        self.scene_shows = self._put_for
        self._update_preview(ctx)
        if self._scene_revision != self.revision:
            self._scene_revision = self.revision
            self._put_obstacles(ctx)
            # * This tick's snapshot was taken before the bodies changed: it shows the new ones from the next tick.
            self.scene_shows = None
        if self._drawing is not None:
            self._drawing.set_ghost(self._ghost)
            self._drawing.set_bar_lines(self._bar_lines)
            return
        if self.process is None:
            return
        if self._build_task is None or self._build_task.done():
            self._build_task = ctx.spawn("draw the process", self._build(ctx), survives_soft_stop=True)

    def _update_preview(self, ctx: PluginContext) -> None:
        """Under the gizmo, the authored bar lines, so a drag shows where the build would go; drawn once per process."""
        if self._preview_for is self.authored or self._pose is None:
            return
        self._preview_for = self.authored
        if self._preview is not None:
            self._preview.remove()
            self._preview = None
        segments = bar_lines(self.authored)[0] if self.authored is not None else ()
        if len(segments):  # viser needs at least one segment
            self._preview = ctx.view.scene.add_line_segments(
                f"{self._pose.gizmo_path}/preview", points=segments.astype("float32"), colors=BAR_LINE_COLOR,
                thickness=BAR_LINE_WIDTH, thickness_units="screen")

    def _put_obstacles(self, ctx: PluginContext) -> None:
        """Replace this plugin's scene bodies with the selected movement's process scene; held bodies follow the real robot.

        ! Runs only when `revision` changes: `scene_at` is too slow for every tick.
        """
        prefix = f"{self.name}/"
        ctx.scene.remove_prefix(prefix)
        self.ids = self.process_ids = None
        self._put_for = None
        selected = self.selected
        if selected is None:
            return
        movement = selected[1]
        # ? Same ids and geometry objects every movement: mirrors only move and switch bodies, never rebuild.
        robots = ctx.config.robots
        try:
            bodies = scene_bodies(self.process, movement, robots, prefix, self.obstacles_collide)
        except ValueError as refused:
            # ! A grasp the real robot can't take is a data problem: report it, put the bodies without the robots.
            self._error = f"held bodies left where planned: {refused}"
            ctx.log_error(self._error)
            robots = ()
            bodies = scene_bodies(self.process, movement, robots, prefix, self.obstacles_collide)
        ctx.scene.put_many(bodies)
        self.ids, self.process_ids = live_ids(self.process, robots, prefix)
        self._put_for = (selected[0].id, movement.id)

    def draw(self, ctx: PluginContext) -> None:
        """Pose the overlay from the selected state, and fill the panel."""
        self._status.content = self._status_html()
        self._transfer.value = self.transfer_as_free
        self._rhino_obstacles.value = self.obstacles_mode
        self._collide_status.content = self._collide_html(ctx)
        self._placement_status.content = self._placement_html(ctx)
        if self._apply is not None:
            show_waiting(self._apply, self._apply_press.waiting(ctx.now()) == "apply", "Apply", None)
        selected = self.selected
        self._draw_grasp(ctx, selected)
        self._draw_base(ctx, selected)
        # * One line, even empty: the full error on hover.
        error = " ".join(self._error.split())
        self._error_text.content = block(values(_one_line(escape(error) or "&nbsp;", error)))
        self._draw_action_list()
        if selected is None:
            self._which.content, self._details.content = _empty_details()
            self._draw_movements([], 0)
            return
        action, movement = selected
        self._slider.max = max(len(self._movements) - 1, 1)
        self._slider.value = self.index
        labels = self._labels(action)
        self._which.content, self._details.content = self._details_html(action, movement, labels)
        self._draw_movements(labels, action.movements.index(movement))

        drawing = self._drawing
        if not self._stale or drawing is None:
            return
        self._stale = False
        drawing.visible = self._visible
        if not self._visible:
            return
        try:
            joints = joints_at(self._shown, action.id, movement.id, self.at_target, self._assumed)
            state = movement.start
            for carry in self._carries_at(action, movement):
                joints[carry.robot] = {**joints.get(carry.robot, {}), **carry.joints}
                state = _with_base(state, carry.robot, carry.base)
            # * Left out of collision checks, the Rhino obstacles are drawn by the overlay, not the runtime.
            drawing.show(state, joints, self._everything,
                         self._obstacles if self.obstacles_mode == OBSTACLES_GHOST else frozenset())
        except Exception as failure:
            # ! A state that does not fit its process is a data problem: report it, do not raise.
            self._error = f"cannot draw {movement.id}: {type(failure).__name__}: {failure}"
            ctx.log_error(f"{self._error}\n{traceback.format_exc()}")
        else:
            self._error = ""

    # --- --- --- --- --- PANEL --- --- --- --- ---

    def _draw_action_list(self) -> None:
        """Label the action rows from the window around the selected action, and highlight the selected one.

        ? viser sends only props that changed, so assigning every row each draw is cheap.
        """
        count = len(self.process.schedule) if self.process is not None else 0
        current = self._action_of[self.index] if self._movements else 0
        # * Scrolled by the operator: kept until the process or the selection changes.
        if self._scrolled_at != self.revision:
            self._window_start = action_window(current, count)
        self._actions_title.content = section("actions", SECTION_CTRL, f"{current + 1}/{count}" if count else "")
        for row, button in enumerate(self._action_rows):
            index = self._window_start + row
            if index >= count:
                # ! Never hide a row: that would shift the buttons below it.
                button.label, button.color = "·", rgb(NONE)
                continue
            action = self._shown.actions[self.process.schedule[index]]
            robot = self.process.robots[action.robot].name if action.robot else BY_HAND_LABEL
            mark = self._marks.get(action.id)
            label = f"{index + 1}. {action.id} · {robot} · {len(action.movements)} mv"
            button.label = label + (f" · {'done (assumed)' if mark == MARK_ASSUMED else mark}" if mark else "")
            button.color = (rgb(CURRENT) if index == current else rgb(BUSY) if mark == MARK_ASSUMED
                            else rgb(OK) if mark == MARK_DONE else rgb(NONE))
    # ! Keep every row one line tall (`_one_line`) and the chip set fixed, so nothing shifts between steps.

    def _carries_at(self, action: Action, movement: Movement) -> list[Carry]:
        """The carries drawn at this movement of `action`, in order: its saved carry's, then the one found live."""
        saved = () if self.transfer_as_free else self._saved_carries.get(action.id, ())
        return [carry for carry in (*saved, self._carry) if self._carry_applies(carry, action, movement)]

    def _carry_applies(self, carry: Carry | None, action: Action, movement: Movement) -> bool:
        """Whether a carry's joints show at this movement of `action`.

        They do at the carry's movement shown at its target, and at every later movement of the action shown at its
        start, or at its target when that names no joints for the carry's robot: a later movement's own target joints
        stay, on the base they were authored for.

        Args:
            carry: The carry, or None.
            action: The action as shown (`as_run`).
            movement: One of its movements.

        Returns:
            bool: Whether to draw the carry's robot at its joints here.
        """
        if carry is None or carry.action_id != action.id:
            return False
        shown = [each.id for each in action.movements]
        if carry.movement_id not in shown:
            return False
        at, number = shown.index(carry.movement_id), action.movements.index(movement)
        if number == at:
            return self.at_target
        own = movement.target.joints.get(carry.robot) if movement.target is not None else None
        return number > at and not (self.at_target and own)

    def _status_html(self) -> str:
        """One line of chips: load progress or process, plus any error."""
        if self._progress:
            chips = chip(escape(self._progress), BUSY, "Reading the process files; the panel fills in when done.")
        elif self.process is not None:
            chips = chip(escape(self.process.folder.name), OK, str(self.process.folder))
            chips += chip(f"{len(self.process.schedule)} actions · {len(self._movements)} movements", NONE,
                          "The actions in the process's schedule and the movements they hold; step through them below.")
            if self._robot_differences:
                count = len(self._robot_differences)
                chips += chip("robots differ", BUSY, f"{count} difference{'s' if count > 1 else ''} from the "
                                                     f"configured robots (tools or arms).\nThe console lists each.")
        else:
            chips = chip("no process", NONE, "Pick a process folder above and load it.")
        if self._error:
            chips += chip("error", FAIL, hover(self._error))
        return chip_line(chips)

    def _collide_html(self, ctx: PluginContext) -> str:
        """One line of chips under the boxes: a refused workaround change, the Rhino obstacles, an unchecked room.

        Chips: a "Transfer workaround" change refused in the last REFUSAL_SHOWN s, first so it is never scrolled out
        of sight, its reason on hover; whether the Rhino obstacles collide; a warning when nothing in the room is
        checked.
        """
        chips = ""
        if self._transfer_refused and ctx.now() - self._transfer_refused_at < REFUSAL_SHOWN:
            chips += chip("workaround refused", FAIL,
                          hover(f"Transfer workaround not changed: {self._transfer_refused}"))
        if self.obstacles_collide:
            chips += chip("Rhino obstacles collide", OK, "counted in every collision check")
        else:
            chips += (chip("Rhino obstacles: drawn only", NONE, "left out of every collision check")
                      if self.obstacles_mode == OBSTACLES_GHOST
                      else chip("Rhino obstacles: hidden", NONE, "not shown, left out of every collision check"))
            if not any(body_id.startswith(MEASURED_PREFIX) for body_id in ctx.scene.snapshot.bodies):
                chips += chip("room unchecked", FAIL, "no measured obstacles in the scene: add 'obstacles' to the "
                                                      "plugins, or nothing in the room is checked")
        return chip_line(chips)

    def _draw_base(self, ctx: PluginContext, selected) -> None:
        """The base box: Reset base's and Reset station's waiting look, and its line of chips.

        The chips: a press waiting or what the last one said, the selected action's base, its loading station when
        it has one of its own, then how many other actions have an offset or a station.
        """
        action_id = selected[0].id if selected is not None else None
        waiting = action_id is not None and self._base_press.waiting(ctx.now()) == action_id
        show_waiting(self._reset_base, waiting, "Reset base", None)
        station_waiting = action_id is not None and self._station_press.waiting(ctx.now()) == action_id
        show_waiting(self._reset_station, station_waiting, "Reset station", None)
        chips = ""
        if waiting:
            chips += chip("press again", BUSY, f"Press Reset base again within {SECOND_PRESS_SECONDS:g} s: drives to "
                                               f"{action_id}'s start go to Rhino's base")
        elif station_waiting:
            chips += chip("press again", BUSY, f"Press Reset station again within {SECOND_PRESS_SECONDS:g} s: "
                                               f"the guide chooses {action_id}'s loading station again")
        elif self._base_said and ctx.now() - self._base_said_at < REFUSAL_SHOWN:
            failed = self._base_said.startswith("not reset")
            chips += chip("not reset" if failed else "reset", FAIL if failed else OK, hover(self._base_said))
        offset = self.base_offsets.get(action_id) if action_id is not None else None
        if offset is not None:
            chips += chip(f"{action_id} offset", OK, hover(f"Drives to {action_id}'s start go "
                                                           f"{offset_text(offset)} (Save base)."))
        elif action_id is not None:
            chips += chip(f"{action_id}: Rhino's base", NONE, "Drives to this action's start go to Rhino's base.")
        station = self.stations.get(action_id) if action_id is not None else None
        if station is not None:
            chips += chip(f"station {station.name}{' ' if station.name else ''}{station_text(station.pose)}", OK,
                          hover(f"{action_id}'s bar is loaded at {pick_text(action_id, station)}: x, y in metres "
                                f"and yaw in the lab frame. Reset station: the guide chooses again."))
        elsewhere = sorted(each for each in self.stations if each != action_id)
        if elsewhere:
            chips += chip(f"{len(elsewhere)} other station{'s' if len(elsewhere) != 1 else ''}", NONE,
                          hover("\n".join(pick_text(each, self.stations[each]) for each in elsewhere)))
        others = sorted(each for each in self.base_offsets if each != action_id)
        if others:
            chips += chip(f"{len(others)} other offset{'s' if len(others) != 1 else ''}", NONE,
                          hover("\n".join(f"{each}: {offset_text(self.base_offsets[each])}" for each in others)))
        self._base_status.content = chip_line(chips)

    def _draw_grasp(self, ctx: PluginContext, selected) -> None:
        """The grasp box live for the selected hold, its sliders set once per hold; its line of chips."""
        hold = hold_of(self.authored, selected[0].id) if selected is not None and self.authored is not None else None
        # ! Not the Apply/Reset group: viser asserts on disabling a button group; `_on_grasp` refuses without a hold.
        for widget in (self._slide, self._roll):
            if widget.disabled != (hold is None):
                widget.disabled = hold is None
        if hold != self._grasp_for:
            # * Only when another hold is selected: every frame would undo a drag not applied yet.
            self._grasp_for = hold
            self._slide.value, self._roll.value = self.grasp_offsets.get(hold, (0.0, 0.0))
        chips = ""
        if self._grasp_refused and ctx.now() - self._grasp_refused_at < REFUSAL_SHOWN:
            waiting = self._grasp_press.waiting(ctx.now())
            chips += chip("press again" if waiting else "not moved", BUSY if waiting else FAIL,
                          hover(f"Grasp not moved: {self._grasp_refused}"))
        offset = self.grasp_offsets.get(hold) if hold is not None else None
        if hold is None:
            moved = len(self.grasp_offsets)
            chips += chip(f"{moved} grasp{'s' if moved != 1 else ''} moved" if moved else "grasps as authored",
                          OK if moved else NONE, ", ".join(sorted(self.grasp_offsets)) or "No hold's grasp is moved.")
        elif offset is None:
            chips += chip(f"{hold} as authored", NONE, "This hold's grasp is where the process puts it.")
        else:
            chips += chip(f"{hold} slid {offset[0]:g} mm, rolled {offset[1]:g}°", OK,
                          "This hold's targets move with the grasp, from its approach to its release's retreat.")
        if hold is not None and (float(self._slide.value), float(self._roll.value)) != (offset or (0.0, 0.0)):
            chips += chip("not applied", BUSY, "The sliders hold another grasp than the hold's: Apply to move it.")
        # * A button group's option cannot read "Apply?": amber is how this one says it waits.
        waiting = self._grasp_press.waiting(ctx.now())
        button = 1 if waiting.endswith(" 0 0") else 0  # * no offset wanted: it was Reset that asked
        self._grasp_status.content = chip_line(chips) + (
            f"<style>{waiting_group_css(self._grasp_buttons, button)}</style>" if waiting else "")
        self._draw_grasp_axes(ctx, hold)

    def _draw_grasp_axes(self, ctx: PluginContext, hold: str | None) -> None:
        """The hold's gripper alone in MOVED_GRASP at the bar grasp where the sliders put it, applied or not.

        Shown only while the sliders differ from the authored grasp. The overlay cannot show it: it poses the arm from
        joints, and none are solved for a moved grasp.
        """
        slide, roll = float(self._slide.value), float(self._roll.value)
        key = (hold, slide, roll, self._placed)
        if key == self._grasp_axes_for:
            return
        self._grasp_axes_for = key
        moved = hold is not None and self._placed is not None and (slide, roll) != (0.0, 0.0)
        found = grasp_move(self._placed, hold, slide, roll) if moved else None
        shown = None
        if found is not None:
            flange, move = found
            robot, _, link = flange.rpartition("/")
            tool = self._placed.robots[robot].tools.get(link) if robot in self._placed.robots else None
            # * The bar grasp: the hold's last flange target (its approach ends before it).
            movements = self._placed.actions[hold].movements
            grasp = next(movement.target.link_poses[flange] for movement in reversed(movements)
                         if movement.target is not None and flange in movement.target.link_poses)
            if tool in self._placed.tools:
                shown = tool
                frame = self._grasp_axes.get(tool)
                if frame is None:
                    path = f"{ctx.view.scene_root}/grasp_target/{tool.replace('/', '_')}"
                    frame = self._grasp_axes[tool] = ctx.view.scene.add_frame(path, show_axes=False)
                    for index, shape in enumerate(self._placed.tools[tool].geometry.visual):
                        add_shape(ctx.view.scene, f"{path}/{index}", shape, rgb01(MOVED_GRASP, 0.8))
                pose = compose(move, grasp)
                frame.position = tuple(float(value) for value in pose.position)
                frame.wxyz = quaternion_to_wxyz(pose.orientation)
        for name, frame in self._grasp_axes.items():
            frame.visible = name == shown

    def _placement_html(self, ctx: PluginContext) -> str:
        """One line of chips under the build box: an Apply refused in the last REFUSAL_SHOWN s, and the placement."""
        chips = ""
        if self._placement_refused and ctx.now() - self._placement_refused_at < REFUSAL_SHOWN:
            chips += chip("not placed", FAIL, hover(f"Build not placed: {self._placement_refused}"))
        if is_identity(self.placement):
            chips += chip("as authored", NONE, "The build stands where the process puts it.")
        else:
            chips += chip(f"placed {placement_text(self.placement)}", OK,
                          "The build is moved by this pose, obstacles included; robot bases stay on the floor, "
                          "the floor stays.")
            if off_floor(self.placement):
                chips += chip("off the floor", BUSY, "A height, roll or pitch: robot bases stay on the floor, so the "
                                                     "process's joints miss the targets: use Step IK, the live IK.")
        if not np.allclose(self._pose.pose.matrix(), self.placement.matrix(), atol=1e-6):
            chips += chip("not applied", BUSY, "The box holds another pose than the build's: Apply to place it.")
        return chip_line(chips)

    def _labels(self, action: Action) -> list[MovementLabel]:
        """The labels of an action's movements, in order, as shown (`label_movement`).

        Args:
            action: An action of the shown process.
        """
        return [label_movement(self.process, action, each, self.transfer_as_free) for each in action.movements]

    def _draw_movements(self, labels: list[MovementLabel], current: int) -> None:
        """Label the movement buttons with the action's movements, coloured by kind, the `current`-th ringed.

        Args:
            labels: The action's movement labels, in order; none before a load.
            current: Index of the selected movement in `labels`.
        """
        self._moves.options = tuple(label.code for label in labels) or (NO_MOVEMENT,)
        kinds = [label.kinds[0] for label in labels]
        # * The selected movement's old name and sentence are in the details below: no tip for it.
        tips = [None if number == current else f"{label.old_name or 'not in the old monitor'}\n{label.text}"
                for number, label in enumerate(labels)]
        self._moves_style.content = f"<style>{_movement_css(self._moves._impl.uuid, kinds, current, tips)}</style>"

    def _details_html(self, action: Action, movement: Movement, labels: list[MovementLabel]) -> tuple[str, str]:
        """The selected movement's details, split around the movement buttons.

        Args:
            action: The selected action, as shown.
            movement: The selected movement.
            labels: The action's movement labels, in order.

        Returns:
            tuple[str, str]: Above the buttons, a row of chips; below them, a row of chips, four lines of text and a
                two-line description.
        """
        number = action.movements.index(movement)
        label = labels[number]
        which = chip(f"{self.index + 1}/{len(self._movements)}", NONE, "This movement among all of the process's.")
        if action.robot:
            which += chip(escape(self.process.robots[action.robot].name), SECTION_CTRL, action.robot)
        else:
            which += chip(BY_HAND_LABEL, SECTION_CTRL, "a bar_placing action: the operator places the bar")
        # * Its kinds in the action flowchart's colours: FM, LM, CDFM, CDLM, Manual, TM (dashed: runs through).
        which += "".join(_kind_chip(kind, f"{kind.name}; Rhino: {movement.label}") for kind in label.kinds)

        # ! Say so when the drawn start is not authored.
        target = movement.target.joints.get(action.robot) if movement.target is not None else None
        start = movement.start.robots.get(action.robot)
        if not action.robot:
            carries = chip("no robot acts", NONE, "A bar_placing action: the operator places the bar by hand.")
        elif start is not None and start.joints is not None:
            carries = chip("start conf", OK, "The start joints are authored in the export.")
        elif self._assumed.get((action.id, movement.id), (None, ""))[0] is not None:
            carries = chip(f"start conf from {escape(self._assumed[(action.id, movement.id)][1])}", BUSY,
                           "not authored: assumed from where the robot last was")
        else:
            carries = chip("no start conf: zero", BUSY, "No start joints authored or assumed: the robot is drawn at "
                                                        "zero joints, not where it will be.")
        if not self.at_target:
            carries += chip("showing start", NONE, "The robots are drawn at this movement's start; Show › Target for "
                                                   "its end.")
        else:
            carries += (chip("showing target", NONE, "The robots are drawn at this movement's target.") if target
                        else chip("no target: start", BUSY, "No target authored: it ends where the next movement "
                                                            "starts, so its start is drawn."))
        if drawn := self._carries_at(action, movement):
            carry = drawn[-1]
            found = "joints and base" if carry.base is not None else "joints"
            title = f"{escape(carry.robot)} drawn at the {found} found for {escape(carry.movement_id)}'s end"
            carries += chip(f"joints from {escape(carry.source)}", BUSY, title)
        carries += chip(movement.controller or "no arm moves", NONE,
                        CONTROLLER_HINTS.get(movement.controller, "The arm controller during the movement."))
        carries += chip(f"ends on {movement.ends_on}", NONE,
                        ENDS_ON_HINTS.get(movement.ends_on, "What ends the movement."))

        # * A drive the monitor never sends (e.g. a tighten on a ground half) says so.
        dropped = mating_drives(self.process, movement).dropped if movement.drives else {}
        moves = [arm.split("/")[-1] for arm in movement.arms] + [
            f"{tool.split('/')[-1]} grip {grip}" for tool, grip in movement.grip_change.items()] + [
            f"{tool.split('/')[-1]} {direction}{' (not sent)' if tool in dropped else ''}"
            for tool, direction in movement.drives.items()]
        about = f" · {action.label}" if action.label else ""
        lines = [f"action   {self._action_of[self.index] + 1}/{len(self.process.schedule)}  {action.id}{about}",
                 f"movement {number + 1}/{len(action.movements)}  {movement.id}",
                 f"old name {label.old_name or '- (not in the old monitor)'}",
                 f"moves    {', '.join(moves) or '-'}"]
        text = values(*(_one_line(escape(line)) for line in lines))
        return block(_one_line(which)), block(_one_line(carries) + text + _description(label.text))


def _kind_chip(kind: Kind, title: str) -> str:
    """A chip in a flowchart kind's colours, labelled with its abbreviation.

    Args:
        kind: The movement kind.
        title: Hover text.
    """
    return swatch_chip(escape(kind.short), kind.fill, kind.border, title, kind.fill_to, kind.dashed)


def _movement_css(uuid: str, kinds: list[Kind], current: int, tips: list[str | None]) -> str:
    """CSS for the movement buttons: one row of tall buttons in their kinds' colours, one ringed, the others with a tip.

    The row is `one_row_css`; the tip shows under the row while a button is hovered (`group_tooltips_css`).

    Args:
        uuid: The button group's uuid.
        kinds: Each button's movement kind, left to right; empty for the one button before a load.
        current: Index of the selected movement's button.
        tips: Each button's tooltip text, None for none.

    Returns:
        str: CSS rules, without the <style> element.
    """
    css = (one_row_css(uuid)
           + f"{group_buttons(uuid)} {{ height: 30px !important; font-size: 13px !important; font-weight: 700; }}"
           f"{group_buttons(uuid)}:hover {{ filter: brightness(0.93); }}")
    for index, kind in enumerate(kinds):
        fill = f"linear-gradient(90deg,{kind.fill},{kind.fill_to})" if kind.fill_to else kind.fill
        ring = f" box-shadow: inset 0 0 0 2px {RING};" if index == current else ""
        # * Dark text on the light fills, in either theme, as `swatch_chip`.
        css += (f"{group_buttons(uuid, index)} {{ background: {fill} !important; color: {INK} !important; "
                f"border: 1px {'dashed' if kind.dashed else 'solid'} {kind.border} !important;{ring} }}")
    return css + group_tooltips_css(uuid, tips)


def _with_base(state: State, robot: str, base: Pose | None) -> State:
    """`state` with `robot`'s base at `base`, e.g. where joints carried forward were found; as it is for None.

    Args:
        state: A process state.
        robot: The process robot id.
        base: Its base pose in the world, or None.
    """
    robot_state = state.robots.get(robot)
    if base is None or robot_state is None:
        return state
    return replace(state, robots={**state.robots, robot: replace(robot_state, base=base)})


def _description(text: str) -> str:
    """Two lines of wrapped text, cut with "…" past them so the panel never changes height; all of it on hover."""
    return (f'<div title="{escape(text, quote=True)}" style="font-size:11px;line-height:1.5;height:3em;'
            f'overflow:hidden;display:-webkit-box;-webkit-line-clamp:2;-webkit-box-orient:vertical;'
            f'margin-top:2px">{escape(text)}</div>')


def robot_differences(process: Process, robots: tuple[RobotConfig, ...]) -> list[str]:
    """Where each process robot differs from the configured real robot it stands for (`live_ids`). Any thread.

    Args:
        process: The loaded process.
        robots: The configured robots, `ctx.config.robots`.

    Returns:
        list[str]: One line per robot that differs, e.g. "robots/cindy (a200-0806): left_ur_arm_tool0:
            scaffolding_v3 in the process, robotiq configured".
    """
    ids, _ = live_ids(process, robots, "")
    configured = {robot_id(config.serial): config for config in robots}
    lines = []
    for planned_id in process.robots:
        config = configured.get(ids.get(planned_id))
        if config is None:
            continue  # stands for no configured robot
        differences = model_differences(process_model(process, planned_id), config.model)
        if differences:
            lines.append(f"{planned_id} ({short_serial(config.serial)}): " + "; ".join(differences))
    return lines


def _one_line(html: str, title: str = "") -> str:
    """Keep content on one line, cutting anything too wide with "…"; `pre` keeps padded columns aligned.

    Args:
        html: The content.
        title: Hover text, e.g. the whole line; none if empty.
    """
    hover = f' title="{escape(title, quote=True)}"' if title else ""
    return f'<div{hover} style="white-space:pre;overflow:hidden;text-overflow:ellipsis">{html}</div>'


def _empty_details() -> tuple[str, str]:
    """The details before a load: the same rows as `_details_html`, empty, so the first Load moves nothing below."""
    def hidden(html: str) -> str:
        return f'<span style="visibility:hidden">{html}</span>'

    swatch, plain = hidden(swatch_chip("-", NONE, NONE)), hidden(chip("-", NONE))
    loaded = chip("no process loaded", NONE, "Load a process above: its movement shows here.")
    return (block(_one_line(loaded + swatch)),
            block(_one_line(plain) + values(*[_one_line("&nbsp;")] * 4) + _description("")))


def _rhino_floor(process: Process, action_id: str) -> tuple[float, float, float] | None:
    """Rhino's base for an action's start, (x, y, yaw) on the floor: its robot's at its first movement; None if none."""
    action = process.actions.get(action_id)
    state = action.movements[0].start.robots.get(action.robot) if action and action.robot and action.movements else None
    if state is None or state.base is None:
        return None
    return float(state.base.position[0]), float(state.base.position[1]), yaw_from_xyzw(state.base.orientation)
