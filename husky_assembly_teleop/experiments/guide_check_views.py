"""
The guide check's failed parts drawn from above, as the planner saw them.

Each picture shows the world, the robot's start and goal, and for a drive how far its search got (dashed red, a red dot
where it got stuck, as the base planner panel draws it). No ROS.

! Draw in the process that planned: robot models point at URDF files it wrote.
"""

from __future__ import annotations

import math
import re
import textwrap
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping

import numpy as np
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Polygon

from scaffolding_assembly_core.geometry import Pose, shape_mesh
from scaffolding_assembly_core.kinematics import link_pose, link_poses
from scaffolding_assembly_core.robot import RobotModel
from scaffolding_assembly_core.scene import Scene, world_poses

from ..colors import FAIL
from ..plugins.assembly_guide.parts import floor_pose
from ..world.lab import DEFAULT_LAB, lab_file, read_lab
from .base_planner.figures import GRID, INK, INK_2, LAB_DATA, MUTED, OTHER_COLORS, PLANNER_COLORS, SURFACE

#: Each robot's colour by serial digits, the acting one drawn stronger; bars and other bodies.
ROBOT_COLORS = {"0804": OTHER_COLORS[0], "0805": OTHER_COLORS[1], "0806": PLANNER_COLORS["RRT + arcs"]}
BAR_COLOR = PLANNER_COLORS["Lattice (hybrid A*)"]
#: A body wider than this, metres, is floor-like (the process's ground) and not drawn: it would cover the rest.
FLOOR_SIZE = 4.0
#: Room shown around the acting robot's start, goal and way, metres; spacing of the ghosts along a drive's way.
ROOM, GHOST_STEP = 1.6, 0.75


@dataclass(frozen=True)
class View:
    """What to draw for one failed part.

    Attributes:
        scene: The world it was planned in, the acting robot at its start.
        robot: The acting robot, by id.
        goal: Where a drive should end (x, y, yaw); None for an arm move.
        way: A drive's way to where its search got closest, (x, y, yaw) rows; None if it has none.
        goal_joints: Where an arm move should end, by joint name; None if not known.
    """

    scene: Scene
    robot: str
    goal: tuple[float, float, float] | None = None
    way: np.ndarray | None = None
    goal_joints: Mapping[str, float] | None = None


def draw_view(view: View, title: str, text: str, path: Path) -> None:
    """Draw one failed part from above into a PNG.

    Args:
        view: What the planner saw.
        title: The figure's title, e.g. the part's label.
        text: Why it failed, printed under the drawing.
        path: The PNG to write.
    """
    scene, own = view.scene, view.robot
    figure = Figure(figsize=(10, 12), layout="constrained", facecolor=SURFACE)
    axis, below = figure.subplots(2, 1, height_ratios=(10, 1.8))
    below.axis("off")
    axis.set_facecolor(SURFACE)
    _border(axis)
    _bodies(axis, scene)
    for robot_id, robot in scene.robots.items():
        color = _robot_color(robot_id)
        acting = robot_id == own
        outlines = _robot_outlines(robot.model, robot.base, robot.joints)
        for outline in outlines:
            axis.add_patch(Polygon(outline, facecolor=color, edgecolor="none", alpha=0.6 if acting else 0.3,
                                   zorder=3 if acting else 2))
        centre = robot.base.position
        axis.text(centre[0], centre[1], robot_id.split("/")[-1] + ("\nstart" if acting else ""), fontsize=7,
                  color=INK, ha="center", va="center", zorder=7, clip_on=True)
    robot = scene.robots[own]
    start = np.array(floor_pose(robot.base))
    shown = [start[:2]]
    color = _robot_color(own)
    outlines = _robot_outlines(robot.model, robot.base, robot.joints)
    if view.goal is not None:
        goal = np.array(view.goal, dtype=float)
        _outline(axis, _moved(outlines, start, goal), color, "--", 1.2)
        axis.text(goal[0], goal[1], "goal", fontsize=7, color=INK, ha="center", va="center", zorder=7, clip_on=True)
        shown.append(goal[:2])
    if view.goal_joints:
        joints = {**robot.joints, **view.goal_joints}
        _outline(axis, _robot_outlines(robot.model, robot.base, joints), color, "--", 1.2)
    if view.way is not None and len(view.way):
        way = np.asarray(view.way, dtype=float)
        travelled = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(way[:, :2], axis=0).T))])
        for mark in np.arange(GHOST_STEP, travelled[-1], GHOST_STEP):
            _outline(axis, _moved(outlines, start, way[int(np.searchsorted(travelled, mark))]), color, "-", 0.4)
        _outline(axis, _moved(outlines, start, way[-1]), FAIL, "-", 0.9)
        axis.plot(way[:, 0], way[:, 1], color=FAIL, linewidth=1.8, linestyle=(0, (4, 3)), zorder=6)
        axis.plot(way[-1, 0], way[-1, 1], "o", ms=8, color=FAIL, zorder=7)
        shown.append(way[:, :2])
    reach = np.vstack(shown)
    low, high = reach.min(axis=0) - ROOM, reach.max(axis=0) + ROOM
    axis.set_xlim(low[0], high[0])
    axis.set_ylim(low[1], high[1])
    axis.set_aspect("equal")
    axis.grid(True, color=GRID, linewidth=0.6)
    axis.set_axisbelow(True)
    axis.tick_params(colors=INK_2, labelsize=8)
    axis.set_xlabel("x [m]", fontsize=9, color=INK_2)
    axis.set_ylabel("y [m]", fontsize=9, color=INK_2)
    axis.set_title(title, fontsize=11, color=INK, loc="left")
    below.legend(handles=_legend(view, color), loc="upper left", ncol=3, frameon=False, fontsize=8, labelcolor=INK_2)
    wrapped = "\n".join(textwrap.fill(line, 160) for line in text.split("\n") if line)
    below.text(0.0, 0.45, wrapped, fontsize=7, color=INK_2, va="top", ha="left", transform=below.transAxes)
    figure.savefig(path, dpi=110, facecolor=SURFACE)


def view_file(index: int, label: str) -> str:
    """A failed part's picture file name: its index, then its label made safe for a file name."""
    return f"{index:03d}_{re.sub(r'[^A-Za-z0-9]+', '_', label).strip('_')}.png"


def _legend(view: View, color: str) -> list[Line2D]:
    """What the marks mean."""
    handles = [Line2D([], [], color=color, linewidth=6, alpha=0.6, label="acting robot, at its start"),
               Line2D([], [], color=color, linestyle="--", label="at its goal"),
               Line2D([], [], color=BAR_COLOR, linewidth=6, alpha=0.55, label="bars"),
               Line2D([], [], color=MUTED, linewidth=6, alpha=0.55, label="joints, markers, other bodies")]
    if view.way is not None:
        handles += [Line2D([], [], color=FAIL, linestyle=(0, (4, 3)), marker="o",
                           label="search's way, stuck at the dot")]
    handles += [Line2D([], [], color=MUTED, linewidth=6, alpha=0.3, label="lab border (not in the check's world)")]
    return handles


def _border(axis) -> None:
    """The lab border walls, hatched: the monitor plans with them, the check without."""
    border = read_lab(lab_file(LAB_DATA, DEFAULT_LAB)).border
    if border is None:
        return
    for _name, geometry, pose in border.walls():
        for outline in _placed(geometry.collision, pose.matrix()):
            axis.add_patch(Polygon(outline, facecolor="#e1e0d9", edgecolor=MUTED, hatch="//", linewidth=0.6, zorder=1))


def _bodies(axis, scene: Scene) -> None:
    """The scene's bodies from above: bars in blue with their names, the rest grey; floor-like ones left out."""
    poses = world_poses(scene.bodies, scene.robots,
                        lambda robot, link: link_pose(robot.model.urdf, robot.base, robot.joints, link))
    for body_id, body in scene.bodies.items():
        if not body.enabled or body_id not in poses or not body.geometry.collision:
            continue
        outlines = _placed(body.geometry.collision, poses[body_id].matrix())
        if max(np.ptp(outline, axis=0).max() for outline in outlines) > FLOOR_SIZE:
            continue
        bar = "/bars/" in f"/{body_id}"
        for outline in outlines:
            axis.add_patch(Polygon(outline, facecolor=BAR_COLOR if bar else MUTED, edgecolor="none", alpha=0.55,
                                   zorder=4))
        if bar:
            centre = poses[body_id].position
            axis.text(centre[0], centre[1], body.label or body_id.split("/")[-1], fontsize=6, color=INK,
                      ha="center", va="center", zorder=7, clip_on=True)


def _robot_color(robot_id: str) -> str:
    """A robot's colour, by the digits its id ends with."""
    return next((color for digits, color in ROBOT_COLORS.items() if robot_id.endswith(digits)), MUTED)


def _robot_outlines(model: RobotModel, base: Pose, joints: Mapping[str, float]) -> list[np.ndarray]:
    """A robot's links and mounted tools from above, at `base` and `joints`."""
    geometry = model.link_geometry
    poses = link_poses(model.urdf, base, joints, list(geometry) + list(model.tools))
    outlines = []
    for link, shape in geometry.items():
        if link in poses and shape.collision:
            outlines += _placed(shape.collision, poses[link].matrix())
    for flange, tool in model.tools.items():
        if flange in poses and tool.geometry.collision:
            outlines += _placed(tool.geometry.collision, poses[flange].matrix())
    return outlines


def _placed(shapes, matrix: np.ndarray) -> list[np.ndarray]:
    """Each shape's outline from above (its convex hull), placed by a 4x4 world matrix."""
    outlines = []
    for shape in shapes:
        vertices = shape_mesh(shape).vertices
        outlines.append(_hull((vertices @ matrix[:3, :3].T + matrix[:3, 3])[:, :2]))
    return outlines


def _hull(points: np.ndarray) -> np.ndarray:
    """The convex hull of 2D points, counter-clockwise (monotone chain), on a 1 mm grid."""
    points = np.unique(np.round(points, 3), axis=0)
    if len(points) < 3:
        return points
    points = points[np.lexsort((points[:, 1], points[:, 0]))]

    def half(rows) -> list:
        chain: list = []
        for point in rows:
            while len(chain) >= 2 and _turn(chain[-2], chain[-1], point) <= 0:
                chain.pop()
            chain.append(point)
        return chain[:-1]

    return np.array(half(points) + half(points[::-1]))


def _turn(a: np.ndarray, b: np.ndarray, c: np.ndarray) -> float:
    """Twice the signed area of triangle a, b, c: positive when it turns left."""
    return float((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))


def _moved(outlines: list[np.ndarray], start: np.ndarray, to: np.ndarray) -> list[np.ndarray]:
    """Outlines of a robot standing at floor pose `start`, moved to stand at `to`."""
    turn = float(to[2] - start[2])
    rotation = np.array([[math.cos(turn), -math.sin(turn)], [math.sin(turn), math.cos(turn)]])
    return [(outline - start[:2]) @ rotation.T + to[:2] for outline in outlines]


def _outline(axis, outlines: list[np.ndarray], color: str, style, width: float) -> None:
    """Draw outlines unfilled."""
    for outline in outlines:
        axis.add_patch(Polygon(outline, facecolor="none", edgecolor=color, linestyle=style, linewidth=width,
                               zorder=5))
