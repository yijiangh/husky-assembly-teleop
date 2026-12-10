"""
RRT-Connect over the base's floor pose (x, y, yaw), then arcs for its corners, checked for a range of turning centres.

The path leaves the start and reaches the target driving straight, and its corners become arcs where they fit. It is
checked as the follower drives it with its model of the robot (crl_husky config/base_models), the true turning centre
anywhere in a range of xICR (`path.driven`).
"""

from __future__ import annotations

import itertools
import math
import threading
import time
from dataclasses import dataclass

import numpy as np

from ....shared.planner.planner_search import PlanResult, TIME_LIMIT
from ....shared.planner.rrt_connect import connect
from ..follow import XICR_SPREAD, true_xicr, turning_centre, xicr_range
from ..path import (ARC_STEP, BasePath, densify, driven, move_margins, round_corners, steer, steer_cost, steer_points,
                    timed_path)
from ..world import COLLISION_MARGIN, PlanningWorld
from .base import (LEAD, POSITION_STEP, XICR_STEP, Algorithm, Debug, add_follower_settings, follower_model,
                   planned_model, yaw_step)

#: Arc radii tried in place of a turn on the spot, widest first, metres.
ARC_RADII = (2.0, 1.0, 0.5)
#: Samples are drawn from the box around start and goal, grown by this much per side, metres.
SAMPLE_PADDING = 3.0

# * Own colours: the debug view's layers (test_colors skips this file).
#: Debug layers, back to front: name and colour (r, g, b).
SAMPLED = "samples", (173, 181, 189)
EXPLORED = "moves tried, as far as clear", (134, 142, 150)
BLOCKED = "first blocked pose of a move", (224, 49, 49)
CORNERS = "search's corners", (247, 103, 7)
LEADS = "leads", (174, 62, 201)
ARC_REFUSED = "arcs refused", (255, 135, 135)
ARC_KEPT = "arcs kept", (47, 158, 68)
DRIVEN = "path as driven, per xICR", (21, 170, 191)
FAILED_AT = "where a check failed", (201, 42, 42)


@dataclass(frozen=True)
class Settings:
    """The RRT's settings for one search.

    Attributes:
        x_icr_spread: How far the robot's true xICR may be from `true_x_icr`, either way, metres.
        follower_model: The robot model the onboard follower runs with (`model:=`), as in crl_husky config/base_models;
            "" for the planned robot's own, which the planner plugin fills in (FOLLOWER_MODEL without a robot).
        lead: Straight drive off the start and onto the target, metres; 0 for none.
        arcs: Whether corners become arcs.
        margin: Keep at least this far from everything else, metres.
        true_x_icr: The robot's true xICR, metres, as a wiggle measured it; None for the follower model's. The
            planner plugin fills it in for arms out of stow when the follower takes no model.
        follower_wiggle: (xICR m, steering efficiency) a wiggle measured, put into the follower model: the follower
            drives with them (the path goes out with that model); None for the model as it is.
    """

    x_icr_spread: float = XICR_SPREAD
    follower_model: str = ""
    lead: float = LEAD
    arcs: bool = True
    margin: float = COLLISION_MARGIN
    true_x_icr: float | None = None
    follower_wiggle: tuple[float, float] | None = None
    true_y_icr: float | None = None  # the robot's true yICR, metres; checked in the path as followed (`search`)


class RrtArcs(Algorithm):
    """RRT-Connect with turn-drive-turn moves, smoothed, corners rounded into arcs, checked for a range of xICR."""

    label = "RRT + arcs"

    def __init__(self):
        """No widgets until `add_settings`."""
        self._widgets = None

    def add_settings(self, gui) -> None:
        """Add the xICR spread, follower model, lead and arcs; the margin is the panel's."""
        self._widgets = (
            *add_follower_settings(gui),
            gui.add_slider("Lead m", min=0.0, max=1.5, step=0.05, initial_value=LEAD,
                           hint="Straight drive off the start and onto the target, where there is room"),
            gui.add_checkbox("Arcs", initial_value=True, hint="Round corners into arcs where they fit"))

    def settings(self) -> Settings:
        """The widgets' values, or the defaults."""
        if self._widgets is None:
            return Settings()
        spread, model, lead, arcs = (widget.value for widget in self._widgets)
        return Settings(float(spread), follower_model(model), float(lead), bool(arcs))

    def plan(self, world, own, start, goal, abort, settings, debug) -> PlanResult[BasePath]:
        """See `plan`."""
        return plan(world, own, start, goal, abort, settings, debug)


def plan(world: PlanningWorld, own: str, start, goal, abort: threading.Event, settings: Settings = Settings(),
         debug: Debug | None = None) -> PlanResult[BasePath]:
    """Plan a collision-free base path from start to goal. Runs on the worker thread.

    Args:
        world: The planning world, already synced.
        own: The robot to plan for, by id.
        start: (x, y, yaw) where it is.
        goal: (x, y, yaw) where it should end up.
        abort: Set from the main thread to end the search early.
        settings: The search's settings.
        debug: Where to record the search's inner workings; None records nothing.

    Returns:
        PlanResult[BasePath]: The path, or why there is none.
    """
    debug = debug or Debug()
    for layer in (SAMPLED, EXPLORED, BLOCKED, CORNERS, LEADS, ARC_REFUSED, ARC_KEPT, DRIVEN, FAILED_AT):
        debug.layer(*layer)
    started = phase = time.time()
    start, goal = tuple(map(float, start)), tuple(map(float, goal))
    margin = settings.margin

    def lap(text: str) -> None:
        """Note how long the phase since the last lap took."""
        nonlocal phase
        debug.note(f"{text} ({time.time() - phase:.2f} s)")
        phase = time.time()

    # * Report a blocked start or target explicitly; the search would only fail.
    for name, pose in (("start", start), ("target", goal)):
        other = world.hit_by(own, pose, margin)
        if other is not None:
            return PlanResult(None, f"{name} is in collision with {other}", time.time() - started,
                              hit=world.collision_hit(own, margin, name, pose))

    try:
        model = planned_model(settings)
        x_model = model["xICR"]
    except (FileNotFoundError, ValueError) as error:
        return PlanResult(None, f"follower model: {error}", time.time() - started)
    low_icr, high_icr = xicr_range(true_xicr(x_model, settings.true_x_icr), settings.x_icr_spread)
    icrs = np.linspace(low_icr, high_icr, max(int(math.ceil((high_icr - low_icr) / XICR_STEP)), 1) + 1)
    # The worst case, for the search: the farthest the turning centre may be from base_footprint.
    # ! Every length is a turning centre (xICR / steering efficiency).
    c_model = turning_centre(x_model, model)
    farthest = turning_centre(max(abs(low_icr), abs(high_icr)), model)
    turn_step = yaw_step(world, own, (turning_centre(low_icr, model), turning_centre(high_icr, model), c_model))
    # Where the last failed `clear` hit, as driven with which xICR, and what.
    failure: list = []

    def clear(poses) -> bool:
        """Whether driving through `poses` (yaw unwrapped) stays clear, for every xICR in the range."""
        for icr in icrs:
            for pose in driven(poses, turning_centre(icr, model), c_model, POSITION_STEP, turn_step):
                if abort.is_set():
                    return False
                other = world.hit_by(own, pose, margin)
                if other is not None:
                    failure[:] = [pose, icr, other]
                    return False
        return True

    def cancelled() -> PlanResult[BasePath]:
        return PlanResult(None, "cancelled", time.time() - started)

    def found(poses, direct: bool = False) -> PlanResult[BasePath]:
        for icr in icrs:
            debug.path(DRIVEN[0], driven(poses, turning_centre(icr, model), c_model, POSITION_STEP, turn_step),
                       DRIVEN[1])
        lap(f"found: {len(poses)} waypoints, checked for {len(icrs)} xICR values, {low_icr:+.3f} to {high_icr:+.3f} m, "
            f"follower model {settings.follower_model} (xICR {x_model:+.3f} m)")
        # `densify` gives the poses after the first: put the start back, or the plan starts past it.
        return PlanResult(timed_path([poses[0]] + densify(poses, ARC_STEP, math.inf)), seconds=time.time() - started,
                          direct=direct)

    # * The straight move, if it is clear.
    direct = [start] + steer(start, goal)
    if clear(direct):
        return found(direct, direct=True)
    if abort.is_set():
        return cancelled()
    lap(f"straight move blocked by {failure[2]}")
    debug.points(FAILED_AT[0], [failure[0]], FAILED_AT[1])

    # * Leave the start and reach the target driving straight, towards the other one first, where the far end of
    # * that drive has room to turn.
    def lead(pose, sign: float):
        heading = np.array([math.cos(pose[2]), math.sin(pose[2])])
        ahead = 1.0 if np.dot(heading, np.subtract(goal[:2], start[:2])) >= 0.0 else -1.0
        for side in (ahead, -ahead) if settings.lead > 0.0 else ():
            x, y = np.array(pose[:2]) + sign * side * settings.lead * heading
            end = (float(x), float(y), pose[2])
            roomy = world.hit_by(own, end, margin + 2.0 * farthest) is None
            if roomy and clear([pose, end] if sign > 0 else [end, pose]):
                debug.path(LEADS[0], [pose, end], LEADS[1])
                return end
        return pose

    depart, arrive = lead(start, 1.0), lead(goal, -1.0)
    if abort.is_set():
        return cancelled()
    lap(f"leads: {'off the start' if depart != start else 'none off the start'}, "
        f"{'onto the target' if arrive != goal else 'none onto the target'}")

    low = np.minimum(start[:2], goal[:2]) - SAMPLE_PADDING
    high = np.maximum(start[:2], goal[:2]) + SAMPLE_PADDING
    sampled: list = []

    def sample():
        x, y = np.random.uniform(low, high)
        sampled.append((x, y))
        return (float(x), float(y), float(np.random.uniform(-math.pi, math.pi)))

    # Extra margin of each pose the search has stepped through, for whichever move stepped through it.
    extra: dict[tuple, float] = {}
    # For debug: every move tried, and every pose checked (whether it hit).
    moves: list = []
    checked: dict[tuple, bool] = {}

    def extend(q1, q2):
        points = steer_points(q1, q2, POSITION_STEP, turn_step)
        for point, extra_margin in zip(points, move_margins(q1, points, farthest)):
            extra[point] = max(extra.get(point, 0.0), extra_margin)
        if debug.on:
            moves.append((q1, points))
        return points

    def collides(q) -> bool:
        hit = world.hit_by(own, q, margin + extra.get(q, 0.0)) is not None
        if debug.on:
            checked[q] = hit
        return hit

    def tried_arc(stretch) -> bool:
        ok = clear(stretch)
        name, color = ARC_KEPT if ok else ARC_REFUSED
        debug.path(name, stretch, color)
        return ok

    def rounded(poses):
        """The corners rounded, except the one before the drive onto the target: keep that straight."""
        if not settings.arcs:
            return poses
        if arrive == goal:
            return round_corners(poses, ARC_RADII, tried_arc)
        return _unwrapped(round_corners(poses[:-1], ARC_RADII, tried_arc) + poses[-1:])

    # * Join start, search and target with `steer`, round the corners, and check the whole path as it will be driven.
    # * Search again while time is left: the search checks its moves one by one, not the corners where they join.
    try:
        for attempt in itertools.count(1):
            left = TIME_LIMIT - (time.time() - started)
            if left <= 0.0:
                return PlanResult(None, f"no path found in {TIME_LIMIT:.0f} s", time.time() - started)
            corners = connect(depart, arrive, steer_cost, sample, extend, collides, abort, left)
            lap(f"search {attempt}: {'no path' if corners.states is None else f'{len(corners.states)} corners'}, "
                f"{len(moves)} moves and {len(checked)} poses checked so far")
            if corners.states is None:
                generic = corners.reason.startswith("no path found")
                reason = f"no path found in {TIME_LIMIT:.0f} s" if generic and not abort.is_set() else corners.reason
                return PlanResult(None, reason, time.time() - started)
            poses = [start] + ([depart] if depart != start else [])
            for q1, q2 in zip(corners.states[:-1], corners.states[1:]):
                poses += steer(q1, q2)
            poses = _unwrapped(poses + ([goal] if arrive != goal else []))
            debug.path(CORNERS[0], poses, CORNERS[1])
            for candidate in (rounded(poses), poses):
                if clear(candidate):
                    return found(candidate)
            if abort.is_set():
                return cancelled()
            lap(f"search {attempt}: path as driven hits {failure[2]} with xICR {failure[1]:+.3f} m; searching again")
            debug.points(FAILED_AT[0], [failure[0]], FAILED_AT[1])
    finally:
        _draw_search(debug, sampled, moves, checked)


def _draw_search(debug: Debug, sampled, moves, checked) -> None:
    """Draw the samples, and each move tried as far as it was checked clear, with the pose that stopped it."""
    if not debug.on:
        return
    debug.points(SAMPLED[0], sampled, SAMPLED[1])
    explored, blocked = [], []
    for q1, points in moves:
        last = q1
        for point in points:
            hit = checked.get(point)
            if hit is None:
                break  # never checked: smoothing only measured it
            if hit:
                blocked.append(point)
                break
            last = point
        if last is not q1:
            explored.append((q1[:2], last[:2]))
    debug.lines(EXPLORED[0], explored, EXPLORED[1])
    debug.points(BLOCKED[0], blocked, BLOCKED[1])


def _unwrapped(poses) -> list[tuple[float, float, float]]:
    """(x, y, yaw) poses with yaw unwrapped, so no step turns the long way."""
    poses = np.array(poses, dtype=float)
    poses[:, 2] = np.unwrap(poses[:, 2])
    return [tuple(pose) for pose in poses]
