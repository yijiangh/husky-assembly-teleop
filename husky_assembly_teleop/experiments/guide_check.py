"""
Walk a process in the assembly guide's own order and make every planning call the guide makes in God mode, headless.

    python -m husky_assembly_teleop.experiments.guide_check PROCESS [--actions all|N|id,id] [--park on|off]
        [--workaround on|off] [--arm-planner on|off] [--perturb-base M,DEG] [--seed 0] [--out DIR] [--data DIR]
        [--verbose]

No monitor and no ROS node: one simulated world holds each robot's base and joints, starting parked with stowed arms.
A planned part moves it on; a failed one moves it on as the export has it, so the walk never stops. Exit code 0 when
nothing failed, 1 on a failed part, 2 on bad input.

! Run it with the workspace sourced: the planners' modules import `rclpy` and `crl_husky`, though nothing is started.
! --out is refused inside the process folder; never point it at the Drive.
"""

from __future__ import annotations

import argparse
import json
import math
import pickle
import random
import sys
import time
import zlib
from copy import copy
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from typing import Callable, Sequence

import numpy as np
from matplotlib.figure import Figure
from matplotlib.lines import Line2D

from scaffolding_assembly_core.geometry import Pose
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.kinematics import link_pose
from scaffolding_assembly_core.process import Movement
from scaffolding_assembly_core.robot import RobotObject
from scaffolding_assembly_core.scene import Body, Scene, world_poses

from ..config import RobotConfig, robot_config_from_serial
from ..plugins.arm_planner.problem import save_problem
from ..plugins.assembly_guide.parts import (DRIVE, INSERT, MOVE, PARK, REFUSED, RETREAT, SERVO, GuidePart,
                                            arm_arrived, base_arrived, schedule_parts)
from ..plugins.process.loading import load_process
from ..shared.assembly_planning.joints import arm_joint_names
from ..shared.assembly_planning.process_steps import LoadedProcess, loaded_process
from ..shared.assembly_planning.steps import as_run
from ..shared.movement_exec_contract import MOTION_KINDS, serial_of
from ..shared.process_scene.scene_bodies import scene_bodies
from ..world.kinematics import stow_joints
from .assembly_plan_check import DATA, TAIL, BaseOffsets, _captured, perturbed, select_actions
from .base_planner.figures import AXIS, GRID, INK, INK_2, MUTED, OTHER_COLORS, PLANNER_COLORS, SURFACE
from .guide_check_plans import Planned, Planners
from .guide_check_views import draw_view, view_file

#: The two sorts of start a failed part leaves assumed: the arms' joints, the base.
ARM, BASE = "arm", "base"
#: Where the walk puts the arms or the base after a failed part, as its later rows say.
PUT_ON = {ARM: "arms put on its authored end", BASE: "base put on its goal"}
#: A park's two rows.
PARK_STOW, PARK_DRIVE = "park: stow", "park: drive"
#: How each status reads in the progress lines and the table.
STATUS = {"solved": "ok", "failed": "FAIL", "skipped": "skip", "not_planned": "-"}
#: The timing plot's groups of row kinds, each in its colour (the base planner report's palette, in its order).
PLOT_GROUPS = {"drive": ((DRIVE, PARK_DRIVE), PLANNER_COLORS["Lattice (hybrid A*)"]),
               "arm move": ((MOVE, PARK_STOW), PLANNER_COLORS["RRT + arcs"]),
               "insert": ((INSERT,), OTHER_COLORS[0]), "retreat": ((RETREAT,), OTHER_COLORS[1])}
#: The shortest time the timing plot shows, seconds: its time axis is logarithmic.
PLOT_FLOOR = 0.05


@dataclass(frozen=True)
class Row:
    """One thing the walk planned or listed.

    Attributes:
        index: Its part's index among the parts walked, from 0 (a park's stow and drive share one).
        action: The part's action id.
        label: The part's label, as the guide shows it.
        kind: The part's kind (`parts.py`), or PARK_STOW or PARK_DRIVE.
        robot: The serial of the robot it acts on; "" by hand or not configured.
        status: "solved", "failed", "skipped" (nothing to do) or "not_planned".
        planner: What planned it.
        reason: Why it failed, was skipped or not planned.
        tries: How many searches it took.
        seconds: How long planning took.
        note: What planning gave (a drive's length, ...), and "after ... failed (... put on ...)" after a failed part.
        output: What planning printed, when captured.
        offset: The random offset of where its drive ended (dx, dy metres, dyaw radians); zeros unperturbed.
        problem: A failed arm search, for `save_problem`.
        view: What a failed call saw, to draw from above (`draw_view`).
    """

    index: int
    action: str
    label: str
    kind: str
    robot: str
    status: str
    planner: str = ""
    reason: str = ""
    tries: int = 0
    seconds: float = 0.0
    note: str = ""
    output: str = ""
    offset: tuple[float, float, float] = (0.0, 0.0, 0.0)
    problem: object | None = None
    view: object | None = None


def floor_base(goal: tuple[float, float, float], height: float = 0.0) -> Pose:
    """The base pose standing upright at floor pose `goal` (x, y, yaw), at `height`."""
    x, y, yaw = goal
    return Pose((float(x), float(y), float(height)), (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)))


def design_base(loaded: LoadedProcess, robots: tuple[RobotConfig, ...], serial: str) -> Pose | None:
    """The design base a robot has at the start of its first movement that gives one; None without any."""
    for step in loaded.steps:
        state = step.movement.start.robots.get(step.action.robot) if step.action.robot else None
        if state is not None and state.base is not None and serial_of(loaded, step.action.id, robots) == serial:
            return state.base
    return None


class World:
    """The simulated world in place of the live scene: each robot's base and joints, by serial; the walk moves them.

    A robot starts at its parked pose with stowed arms; without a parked pose at the design base of its first action
    that has one; with neither it is left out.
    """

    def __init__(self, loaded: LoadedProcess, robots: tuple[RobotConfig, ...], transfer_as_free: bool):
        """Put every robot at its start.

        Args:
            loaded: The loaded process.
            robots: The configured robots.
            transfer_as_free: The transfer workaround.
        """
        self.process, self.robots = loaded.process, robots
        #: The process as the process plugin shows it: with the workaround, jointing actions in run order.
        self.shown = as_run(loaded.process, transfer_as_free)
        self.bases: dict[str, Pose] = {}
        self.joints: dict[str, dict[str, float]] = {}
        self._bodies: dict[tuple[str, str], list[Body]] = {}
        for config in robots:
            base = (floor_base(config.park_pose) if config.park_pose is not None
                    else design_base(loaded, robots, config.serial))
            if base is not None:
                self.bases[config.serial] = base
                self.joints[config.serial] = stow_joints(config, config.model.movable_joints)

    def movement(self, part: GuidePart) -> Movement:
        """The part's movement as the process plugin shows it (`as_run`); its action's first if it is not shown."""
        movements = self.shown.actions[part.action].movements
        return next((each for each in movements if each.id == part.movement), movements[0])

    def scene(self, part: GuidePart) -> Scene:
        """The world as a scene for planning a part: the robots where they are, and its movement's process bodies.

        The bodies are put as the process plugin puts them (`scene_bodies`, ids under "process/"); one without a world
        pose (held by a robot left out) is dropped.
        """
        movement = self.movement(part)
        key = (part.action, movement.id)
        if key not in self._bodies:
            self._bodies[key] = scene_bodies(self.process, movement, self.robots, "process/")
        scene = Scene(robots={robot_id(config.serial): RobotObject(
            robot_id(config.serial), config.model, self.bases[config.serial], dict(self.joints[config.serial]))
            for config in self.robots if config.serial in self.bases})
        for body in self._bodies[key]:
            scene.put(copy(body))
        scene.world_poses = world_poses(scene.bodies, scene.robots, lambda robot, link: link_pose(
            robot.model.urdf, robot.base, robot.joints, link))
        for body_id in [body_id for body_id in scene.bodies if body_id not in scene.world_poses]:
            scene.remove(body_id)
        return scene


class Walk:
    """The walk's state: the world, and which robots start from an assumed place since a part of theirs failed."""

    def __init__(self, loaded: LoadedProcess, robots: tuple[RobotConfig, ...], planners: Planners, *,
                 transfer_as_free: bool = True, perturb: tuple[float, float] | None = None, seed: int = 0,
                 verbose: bool = True):
        """Start with every robot parked; the arguments are `run_check`'s."""
        self.loaded, self.robots, self.planners = loaded, robots, planners
        self.world = World(loaded, robots, transfer_as_free)
        self.offsets = BaseOffsets(perturb, seed)
        self.seed, self.verbose = seed, verbose
        #: (serial, ARM or BASE) -> the label of the failed part that robot's arms or base are assumed past.
        self.assumed: dict[tuple[str, str], str] = {}

    def rows(self, index: int, part: GuidePart) -> list[Row]:
        """Plan one part as the guide would and move the world on; a park gives up to two rows, the others one.

        Args:
            index: The part's index among the parts walked.
            part: The part.

        Returns:
            list[Row]: Its rows, in the order planned.
        """
        serial = part.robot or serial_of(self.loaded, part.action, self.robots) or ""
        blank = Row(index, part.action, part.label, part.kind, serial, "not_planned", note=self._assumed_note(serial))
        if part.kind == REFUSED:
            why = part.why or " ".join(plan.text for plan in part.plans) or "not supported"
            return [replace(blank, status="failed", reason=why)]
        if part.kind not in (PARK, DRIVE) and not any(plan.kind in MOTION_KINDS for plan in part.plans):
            return [replace(blank, reason="a servo pass needs measured bars" if part.kind == SERVO
                            else "nothing to plan")]
        if not serial:
            return [replace(blank, reason=f"{part.action}'s robot is not configured")]
        if serial not in self.world.bases:
            return [replace(blank, reason=f"{serial} has no parked pose and no design base to start from")]
        if part.kind == PARK:
            return self._park(blank, part)
        if part.kind == DRIVE:
            return [self._drive(blank, part) or replace(blank, status="skipped", reason="stands at its goal already")]
        return [self._motion(blank, part)]

    def _assumed_note(self, serial: str) -> str:
        """What a row of `serial` says while its start is assumed; "" otherwise."""
        return "; ".join(f"after {self.assumed[serial, sort]} failed ({PUT_ON[sort]})" for sort in (ARM, BASE)
                         if (serial, sort) in self.assumed)

    def _plan(self, blank: Row, part: GuidePart, sort: str, plan: Callable[[], Planned],
              kind: str | None = None) -> tuple[Row, Planned]:
        """Make one planning call, seeded from the run's seed and the part's label, and turn it into a row.

        Any exception inside becomes a failed result with its text. A failure marks the robot's arms or base (`sort`)
        as assumed from here on; a solved call ends that.

        Args:
            blank: The part's row so far.
            part: The part.
            sort: ARM or BASE: what the call moves.
            plan: The call; it builds its scene itself, so a scene that cannot be built fails this part only.
            kind: The row's kind, if not the part's.

        Returns:
            tuple[Row, Planned]: The row, and what planning gave.
        """
        serial = blank.robot
        note = self._assumed_note(serial)
        # * Seeded per part: one planned alone (`--actions`) searches as in the full run, given the same start.
        search_seed = zlib.crc32(f"{self.seed}/{part.label}".encode())
        random.seed(search_seed)
        np.random.seed(search_seed)
        output: list[str] = []
        started = time.monotonic()
        try:
            with _captured(output, not self.verbose):
                planned = plan()
        except Exception as error:  # ! any failure is this part's alone: the walk goes on
            planned = Planned("failed", reason=repr(error), seconds=time.monotonic() - started)
        if planned.status == "solved":
            self.assumed.pop((serial, sort), None)
        elif planned.status == "failed":
            self.assumed[serial, sort] = part.label
        row = replace(blank, kind=kind or blank.kind, status=planned.status, planner=planned.planner,
                      reason=planned.reason, tries=planned.tries, seconds=planned.seconds,
                      note="; ".join(text for text in (planned.note, note) if text), output="".join(output),
                      problem=planned.problem, view=planned.view)
        return row, planned

    def _park(self, blank: Row, part: GuidePart) -> list[Row]:
        """A park: stow the arms unless they are stowed, then drive to the parked pose unless the base stands there."""
        serial, world = blank.robot, self.world
        stow = {name: float(value) for arm, goal in part.stow for name, value in zip(arm_joint_names(arm), goal)}
        joints = world.joints[serial]
        rows = []
        # * Stowed as the guide's `stowed` counts it: every joint within ARM_ARRIVED.
        if stow and not arm_arrived([joints.get(name) for name in stow], list(stow.values())):
            row, planned = self._plan(blank, part, ARM, lambda: self.planners.stow(world.scene(part), part), PARK_STOW)
            joints.update(planned.joints if planned.status == "solved" and planned.joints else stow)
            rows.append(row)
        drive = self._drive(blank, part, PARK_DRIVE)
        if drive is not None:
            rows.append(drive)
        return rows or [replace(blank, status="skipped", reason="nothing to do")]

    def _drive(self, blank: Row, part: GuidePart, kind: str | None = None) -> Row | None:
        """Drive the base to `part.base` and put it there, moved by its random offset with `perturb`.

        Returns:
            Row | None: The row; None when the base stands at the goal already.
        """
        serial, world, goal = blank.robot, self.world, part.base
        if base_arrived(world.bases[serial], goal):
            return None
        row, planned = self._plan(blank, part, BASE,
                                  lambda: self.planners.drive(world.scene(part), part, serial, goal), kind)
        height = world.bases[serial].position[2]
        # * Keyed on the goal alone: any subset of actions gives a stand the same offset.
        offset = self.offsets(serial, floor_base(goal))
        if self.offsets.perturb is not None:
            world.bases[serial] = perturbed(floor_base(goal, height), offset)
        else:
            end = planned.base if planned.status == "solved" and planned.base is not None else goal
            world.bases[serial] = floor_base(end, height)
        return replace(row, offset=offset)

    def _motion(self, blank: Row, part: GuidePart) -> Row:
        """Plan the part's arm motion; the arms end on the path's end, or unsolved on the movement's authored end."""
        serial, world = blank.robot, self.world
        row, planned = self._plan(blank, part, ARM, lambda: self.planners.motion(world.scene(part), part, serial))
        joints = planned.joints
        if planned.status != "solved":
            target = world.movement(part).target
            joints = target.joints.get(self.loaded.process.actions[part.action].robot) if target is not None else None
        world.joints[serial].update(joints or {})
        return row


def run_check(loaded: LoadedProcess, robots: tuple[RobotConfig, ...], actions: Sequence[str] | None = None, *,
              transfer_as_free: bool = True, park: bool = True, arm_planner: bool = True,
              perturb: tuple[float, float] | None = None, seed: int = 0, planners: Planners | None = None,
              verbose: bool = True, log: Callable[[str], None] = print) -> list[Row]:
    """Walk the guide's parts of some actions in schedule order, planning each from where the last ones left the world.

    Args:
        loaded: The loaded process.
        robots: The configured robots.
        actions: Action ids; None for the whole schedule.
        transfer_as_free: The transfer workaround.
        park: Park the robots an action does not use first, as the guide's "Park idle robots".
        arm_planner: Let the arm planner plan the free moves, as the guide's box.
        perturb: (metres, degrees): each drive ends off its goal by a random offset within them, or None.
        seed: Seeds the offsets (per robot and goal) and the searches (per part).
        planners: The planning calls; made, and closed, here when None.
        verbose: Let planning print as it goes; otherwise its output is kept in `Row.output`.
        log: Gets one progress line per row as it ends.

    Returns:
        list[Row]: The rows, in the order walked.
    """
    wanted = set(loaded.process.schedule if actions is None else actions)
    parts = [part for part in schedule_parts(loaded, robots, transfer_as_free, park) if part.action in wanted]
    made = planners is None
    if made:
        # * What the planners log is printed, so it is captured with what planning prints.
        planners = Planners(loaded, robots, transfer_as_free=transfer_as_free, arm_planner=arm_planner, log=print)
    rows: list[Row] = []
    started = time.monotonic()
    try:
        walk = Walk(loaded, robots, planners, transfer_as_free=transfer_as_free, perturb=perturb, seed=seed,
                    verbose=verbose)
        for index, part in enumerate(parts):
            try:
                found = walk.rows(index, part)
            except Exception as error:  # ! as in `Walk._plan`: one part's failure never prevents the others
                found = [Row(index, part.action, part.label, part.kind, part.robot, "failed", reason=repr(error))]
            for row in found:
                rows.append(row)
                log(progress_line(row, len(parts), time.monotonic() - started))
    finally:
        if made:
            planners.close()
    return rows


def progress_line(row: Row, total: int, elapsed: float) -> str:
    """One row as a progress line: its part of the total, the time since the start, what it was and how it ended."""
    seconds = int(elapsed)
    clock = f"{seconds // 3600:02d}:{seconds // 60 % 60:02d}:{seconds % 60:02d}"
    label = f"{row.label} [{row.kind}]" if row.kind in (PARK_STOW, PARK_DRIVE) else row.label
    tail = ", ".join(text for text in (row.planner, row.reason, row.note) if text)
    return (f"[{row.index + 1:>{len(str(total))}}/{total}] {clock}  {row.action}  {label}  {STATUS[row.status]}  "
            f"{row.seconds:.1f} s  {tail}")


def format_table(rows: Sequence[Row], verbose: bool = False) -> str:
    """The rows as a text table, then the counts per status and the seconds per kind.

    Args:
        rows: The check's rows.
        verbose: List the rows not planned too; they are counted either way.
    """
    listed = [row for row in rows if verbose or row.status != "not_planned"]
    cells = [("part", "kind", "robot", "planner", "status", "tries", "s", "note")]
    cells += [(row.label, row.kind, row.robot, row.planner, STATUS[row.status], str(row.tries or ""),
               f"{row.seconds:.1f}", "; ".join(text for text in (row.reason, row.note) if text)) for row in listed]
    widths = [max(len(line[column]) for line in cells) for column in range(len(cells[0]) - 1)]
    lines = ["  ".join([*(f"{text:<{width}}" for text, width in zip(line, widths)), line[-1]]).rstrip()
             for line in cells]
    lines.append(", ".join(f"{sum(row.status == status for row in rows)} {status.replace('_', ' ')}"
                           for status in STATUS))
    kinds = {row.kind: 0.0 for row in rows if row.seconds}
    for row in rows:
        if row.seconds:
            kinds[row.kind] += row.seconds
    lines.append("seconds: " + ", ".join([*(f"{kind} {seconds:.1f}" for kind, seconds in kinds.items()),
                                          f"total {sum(kinds.values()):.1f}"]))
    return "\n".join(lines)


def format_failures(rows: Sequence[Row]) -> str:
    """Every failed row again with its reason, and the last TAIL lines its planner printed; "" without failures."""
    lines = []
    for row in rows:
        if row.status != "failed":
            continue
        lines.append(f"--- FAILED {row.label} [{row.kind}], {row.robot or 'no robot'}: {row.reason}")
        lines += row.output.rstrip().splitlines()[-TAIL:]
    return "\n".join(lines)


def out_folder(loaded: LoadedProcess, folder: Path) -> Path:
    """The folder `--out` names, checked before anything is planned.

    Raises:
        ValueError: If it is the process folder or inside it.
    """
    source, folder = loaded.source.resolve(), Path(folder).expanduser().resolve()
    if folder == source or source in folder.parents:
        raise ValueError(f"{folder} is inside the process folder {source}: write the results elsewhere")
    return folder


def plot_times(rows: Sequence[Row], path: Path) -> bool:
    """Draw how long each planning call took, in the walk's order, and the time per kind of call, as a PNG.

    Returns:
        bool: False, and nothing drawn, when no row planned anything.
    """
    planned = [row for row in rows if row.status in ("solved", "failed")]
    if not planned:
        return False
    group_of = {kind: name for name, (kinds, _color) in PLOT_GROUPS.items() for kind in kinds}
    colors = {name: color for name, (_kinds, color) in PLOT_GROUPS.items()} | {"other": MUTED}
    figure = Figure(figsize=(12, 7.5), layout="constrained", facecolor=SURFACE)
    calls, kinds = figure.subplots(2, 1, height_ratios=(3, 1.3))
    for axis in (calls, kinds):
        axis.set_facecolor(SURFACE)
        axis.set_axisbelow(True)
        for side in ("top", "right"):
            axis.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            axis.spines[side].set_color(AXIS)
        axis.tick_params(colors=INK_2, labelsize=8)
    # * Top: one mark per call, × where it failed.
    for number, row in enumerate(planned):
        color, seconds = colors[group_of.get(row.kind, "other")], max(row.seconds, PLOT_FLOOR)
        if row.status == "solved":
            calls.plot(number, seconds, "o", ms=5, color=color, markeredgecolor=SURFACE, markeredgewidth=0.8, zorder=3)
        else:
            calls.plot(number, seconds, "x", ms=8, mew=2, color=color, zorder=4)
    calls.set_yscale("log")
    calls.grid(True, axis="y", color=GRID, linewidth=0.8)
    calls.set_xlim(-1, len(planned))
    calls.set_ylabel("planning time [s]", fontsize=9, color=INK_2)
    firsts = {}
    for number, row in enumerate(planned):
        firsts.setdefault(row.action, number)
    every = max(1, math.ceil(len(firsts) / 60))
    shown = list(firsts.items())[::every]
    calls.set_xticks([number for _action, number in shown], [action for action, _number in shown], rotation=90,
                     fontsize=6)
    calls.set_xlabel("action, at its first planning call", fontsize=9, color=INK_2)
    calls.set_title("Planning time per call, in the guide's order", fontsize=11, color=INK, loc="left")
    handles = [Line2D([], [], marker="o", linestyle="", ms=7, color=color, label=name)
               for name, color in colors.items() if any(group_of.get(row.kind, "other") == name for row in planned)]
    handles += [Line2D([], [], marker="o", linestyle="", ms=7, color=MUTED, label="solved"),
                Line2D([], [], marker="x", linestyle="", ms=7, mew=2, color=MUTED, label="failed")]
    # * Beside the plot, not over it: failed calls sit at its top.
    calls.legend(handles=handles, loc="upper left", bbox_to_anchor=(1.01, 1.0), frameon=False, fontsize=8,
                 labelcolor=INK_2)
    # * Bottom: total time per kind, failed calls hatched.
    names = [name for name in colors if any(group_of.get(row.kind, "other") == name for row in planned)]
    for y, name in enumerate(names):
        mine = [row for row in planned if group_of.get(row.kind, "other") == name]
        solved = sum(row.seconds for row in mine if row.status == "solved") / 60
        failed = sum(row.seconds for row in mine if row.status == "failed") / 60
        kinds.barh(y, solved, height=0.6, color=colors[name], zorder=2)
        kinds.barh(y, failed, left=solved, height=0.6, color=SURFACE, edgecolor=colors[name], hatch="///",
                   linewidth=0.8, zorder=2)
        count = sum(row.status == "failed" for row in mine)
        median = float(np.median([row.seconds for row in mine]))
        kinds.text(solved + failed, y, f"  {len(mine)} calls, {count} failed, median {median:.1f} s", va="center",
                   fontsize=8, color=INK_2)
    kinds.set_yticks(range(len(names)), names, fontsize=8)
    kinds.invert_yaxis()
    kinds.grid(True, axis="x", color=GRID, linewidth=0.8)
    kinds.set_xlabel("planning time [min], failed calls hatched", fontsize=9, color=INK_2)
    kinds.set_title("Planning time per kind of call", fontsize=11, color=INK, loc="left")
    kinds.margins(x=0.25)
    figure.savefig(path, dpi=130, facecolor=SURFACE)
    return True


def write_out(folder: Path, rows: Sequence[Row], settings: dict, log_text: str) -> None:
    """Write a check's results into `folder`: results.json, log.txt, times.png, problems/ and failures/.

    problems/ holds the failed arm searches (`save_problem`), failures/ each failed part drawn from above
    (`draw_view`).

    Args:
        folder: Where to write; made if missing. ! Never inside the process folder (`out_folder`).
        rows: The check's rows. A record keeps what planning printed only for a failed row.
        settings: The check's settings, the seed among them.
        log_text: The progress lines and the table.
    """
    folder.mkdir(parents=True, exist_ok=True)
    records = []
    for row in rows:
        saved = None
        if row.problem is not None:
            try:
                saved = str(save_problem(row.problem, folder / "problems"))
            except (OSError, pickle.PicklingError) as error:
                print(f"{row.label}: its failed search was not saved: {error}", file=sys.stderr)
        drawn = None
        if row.view is not None:
            drawn = folder / "failures" / view_file(row.index, row.label)
            drawn.parent.mkdir(exist_ok=True)
            try:
                text = "\n".join(line for line in (row.reason, row.note) if line)
                draw_view(row.view, f"{row.label} [{row.kind}], {row.robot}", text, drawn)
            except Exception as error:  # ! a drawing that fails must not lose the results
                print(f"{row.label}: not drawn: {error!r}", file=sys.stderr)
                drawn = None
        record = asdict(replace(row, problem=None, view=None, output=row.output if row.status == "failed" else ""))
        records.append({**record, "problem": saved, "view": None if drawn is None else str(drawn)})
    (folder / "results.json").write_text(json.dumps({"settings": settings, "rows": records}, indent=1),
                                         encoding="utf-8")
    (folder / "log.txt").write_text(log_text, encoding="utf-8")
    plot_times(rows, folder / "times.png")


def parser() -> argparse.ArgumentParser:
    """The command line."""
    parse = argparse.ArgumentParser(description=__doc__.split("\n\n")[0].strip())
    parse.add_argument("process", type=Path, help="the process folder (holding process.json)")
    parse.add_argument("--actions", default="all",
                       help="all of the schedule, how many actions from its start, or their ids")
    parse.add_argument("--park", choices=("on", "off"), default="on",
                       help="park the robots an action does not use before it")
    parse.add_argument("--workaround", choices=("on", "off"), default="on",
                       help="the transfer workaround: the transfer without the bar, the travel to load skipped")
    parse.add_argument("--arm-planner", choices=("on", "off"), default="on",
                       help="plan the free moves with the arm planner, as the guide's box")
    parse.add_argument("--perturb-base", default=None, metavar="M,DEG",
                       help="end each drive off its goal by a random offset within ±M metres and ±DEG degrees")
    parse.add_argument("--seed", type=int, default=0, help="seed of the offsets and the searches")
    parse.add_argument("--out", type=Path, default=None, metavar="DIR",
                       help="write results.json, log.txt and the failed arm searches into DIR")
    parse.add_argument("--data", type=Path, default=DATA, help="the data folder: robot URDFs and tools")
    parse.add_argument("--verbose", action="store_true",
                       help="show what planning prints as it goes, and list the parts not planned")
    return parse


def main(argv: Sequence[str] | None = None) -> int:
    """Run the check from the command line.

    Returns:
        int: 0 when no part failed; 1 on a failed one; 2 on bad input.
    """
    options = parser().parse_args(argv)
    try:
        perturb = tuple(float(value) for value in options.perturb_base.split(",")) if options.perturb_base else None
        if perturb is not None and len(perturb) != 2:
            raise ValueError("--perturb-base takes metres and degrees, e.g. 0.02,2")
        loaded = loaded_process(load_process(options.process, options.data,
                                             warn=lambda line: print(line, file=sys.stderr)))
        actions = (list(loaded.process.schedule) if options.actions.strip() == "all"
                   else select_actions(loaded, options.actions))
        robots = tuple(robot_config_from_serial(spec.serial, options.data)
                       for spec in loaded.process.robots.values() if spec.serial)
        out = out_folder(loaded, options.out) if options.out is not None else None
    except (ValueError, FileNotFoundError) as error:
        print(f"bad input: {error}", file=sys.stderr)
        return 2
    progress: list[str] = []

    def log(line: str) -> None:
        """Show a progress line at once, and keep it for log.txt."""
        progress.append(line)
        print(line, file=sys.stderr, flush=True)

    rows = run_check(loaded, robots, actions, transfer_as_free=options.workaround == "on", park=options.park == "on",
                     arm_planner=options.arm_planner == "on", perturb=perturb, seed=options.seed,
                     verbose=options.verbose, log=log)
    table = format_table(rows, options.verbose)
    print(table)
    failures = format_failures(rows)
    if failures:
        print(failures)
    if out is not None:
        settings = {"process": str(options.process), "actions": list(actions), "park": options.park,
                    "workaround": options.workaround, "arm_planner": options.arm_planner,
                    "perturb_base": options.perturb_base, "seed": options.seed}
        write_out(out, rows, settings, "\n".join([*progress, "", table, failures]) + "\n")
    return 1 if any(row.status == "failed" for row in rows) else 0


if __name__ == "__main__":
    sys.exit(main())
