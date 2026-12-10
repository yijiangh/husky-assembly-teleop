"""
One base search, start to goal, as the planner plugin runs it: `search_base`, and the steps it is made of.

Needs no monitor: a script can call it with a `PlanningWorld` of its own.

! Import nothing from `robot_interface`, `plugin_api`, `ui` or the monitor here, and no ROS.
! `search_base`, `roomier_goal` and `narrowed` use the world: call them on the thread that owns it (the plugin's
  worker).
"""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass, replace
from typing import Any

import numpy as np
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.scene import Scene

from ...shared.planner.planner_search import PlanResult, unmeasured
from ...world.stand_ins import with_stand_ins
from .algorithms import Algorithm, Debug
from .algorithms.base import planned_model
from .follow import followed, thinned, true_xicr, xicr_range
from .path import MAX_ANGULAR_SPEED, MAX_LINEAR_SPEED, BasePath, densify, slowed, speed_scales
from .world import CLEARANCE_STEP, PlanningWorld

#: Narrow passages: clearance along the path, as planned and as followed, is measured every NARROW_STEP metres (and
#: radians). A traced pose counts for the waypoint nearest it in position and heading (TRACE_TURN metres per radian)
#: within TRACE_AHEAD of progress (metres driven plus TRACE_TURN per radian turned) beyond the last one matched.
NARROW_STEP = 0.05
TRACE_TURN = 0.3   # m/rad
TRACE_AHEAD = 0.5  # m
#: A target with less room than the margin may move up to GOAL_SHIFT metres and GOAL_TURN radians, in GOAL_STEP and
#: GOAL_TURN_STEP steps, to the nearest pose with nearly the most room there (within GOAL_GIVE of it): the arms'
#: live IK takes up a few centimetres, and the guide counts a drive within 6 cm and 6 degrees as arrived.
GOAL_SHIFT, GOAL_STEP = 0.04, 0.02            # m
GOAL_TURN, GOAL_TURN_STEP = math.radians(4.0), math.radians(2.0)
GOAL_GIVE = 0.01                              # m

#: With a narrow margin, what the start or target is closer to than it keeps ARRIVAL_SLACK less than the end has (room
#: for the follower to arrive a little off), but never less than half of it.
ARRIVAL_SLACK = 0.01  # m


@dataclass(frozen=True)
class BaseSearch:
    """What one base search gave.

    Attributes:
        result: The path, slowed where it is narrow, or why there is none.
        goal: The goal planned to (x, y, yaw): the one asked for, or, with no path to it, one moved for room
            (`roomier_goal`).
        moved: How the goal moved for room, for the plan's line; "" if it did not.
        stand_ins: One line per other robot not measured and planned around as a stand-in.
        close: The margin kept from each object the start or goal is already closer to, by the object's label.
    """

    result: PlanResult
    goal: tuple[float, float, float]
    moved: str
    stand_ins: tuple[str, ...]
    close: dict[str, float]


def search_base(world: PlanningWorld, snapshot: Scene, serial: str,
                start: tuple[float, float, float], goal: tuple[float, float, float],
                algorithm: Algorithm, settings: Any, abort: threading.Event, debug: Debug) -> BaseSearch:
    """Plan a base path from `start` to `goal` in `snapshot`, slowed where it is narrow.

    ! Call it on the thread that owns `world`; it syncs `world` to the snapshot.

    Args:
        world: The planning world to search in.
        snapshot: The scene to plan in, the robot's own unknown parts already guessed (`with_guesses`).
        serial: The robot to plan for, by full serial.
        start: (x, y, yaw) where it is.
        goal: (x, y, yaw) where it should end up.
        algorithm: The algorithm to search with.
        settings: Its settings, `follower_model` filled in, and `true_x_icr` or `follower_wiggle` from a wiggle.
        abort: Set from another thread to end the search early.
        debug: Where the search records its inner workings.

    Returns:
        BaseSearch: The result and what the search was set up with.
    """
    own = robot_id(serial)
    stand_ins = with_stand_ins(snapshot, {own})
    world.sync(stand_ins.scene)
    # * Narrow passages may come as close as the narrow margin (lattice); only what the start or target
    #   is already closer to keeps less (`end_margins`).
    narrow = min(settings.margin, getattr(settings, "narrow_margin", settings.margin))

    def planned(goal_here: tuple[float, float, float]) -> tuple[PlanResult, dict[str, float]]:
        """The path to `goal_here`, slowed where it is narrow, and the margins its ends keep, by label."""
        # * The target as asked is measured too: what it is close to keeps its smaller margin on the way to a moved
        #   one, which has the most room around, so every move leaving it has less.
        close = end_margins(world.close_objects(own, (start, goal, goal_here), narrow), narrow < settings.margin)
        with world.keeping(own, narrow, close):
            result = algorithm.plan(world, own, start, goal_here, abort, settings, debug)
        if result.path is not None:
            slowed_path, unfinished = narrowed(world, own, result.path, settings.margin, close, planned_model(settings),
                                               settings.x_icr_spread, abort, settings.true_x_icr,
                                               getattr(settings, "true_y_icr", None))
            result = (replace(result, path=slowed_path) if slowed_path is not None
                      else PlanResult(None, unfinished or "cancelled", result.seconds))
        return result, {world.snapshot.label(object_id): margin for object_id, margin in close.items()}

    goal_here, moved = goal, ""
    result, labelled = planned(goal)
    if result.path is None and not abort.is_set():
        # * No path to the target as asked: one with little room is tried again moved a little to where there is
        #   more (`roomier_goal`); the first reason stays if that fails too.
        roomier, how = roomier_goal(world, own, goal, settings.margin)
        if how:
            again, close_again = planned(roomier)
            if again.path is not None:
                goal_here, moved, result, labelled = roomier, how, again, close_again
    if result.path is None and stand_ins.warnings:
        result = replace(result, reason=f"{result.reason} ({unmeasured(list(stand_ins.warnings))})")
    return BaseSearch(result, goal_here, moved, tuple(stand_ins.warnings), labelled)


def kept_margin(distance: float) -> float:
    """The margin a path keeps from something its start or target is `distance` from: just below, to CLEARANCE_STEP."""
    return max(0.0, math.floor((distance - 1e-6) / CLEARANCE_STEP) * CLEARANCE_STEP)


def trace_indices(points: np.ndarray, poses) -> list[int]:
    """For each pose of a trace of the path through `points`, in order, the index of the waypoint it is at.

    By progress, not position alone: the nearest waypoint in position and heading (TRACE_TURN metres per radian), among
    those within TRACE_AHEAD of progress beyond the last one matched, the later one on a tie. So a turn on the spot,
    whose waypoints share a spot, and a path that passes a spot twice keep their order.
    """
    points = np.asarray(points, dtype=float)
    steps = np.hypot(*np.diff(points[:, :2], axis=0).T) + TRACE_TURN * np.abs(np.diff(points[:, 2]))
    progress = np.concatenate([[0.0], np.cumsum(steps)])
    out, index = [], 0
    for pose in poses:
        last = int(np.searchsorted(progress, progress[index] + TRACE_AHEAD, side="right"))
        # * At least the next waypoint too: a sparse path (RRT) turns on the spot in one leg, more than TRACE_AHEAD.
        near = points[index:max(last, index + 2)]
        turn = np.abs(np.angle(np.exp(1j * (near[:, 2] - pose[2]))))
        cost = np.hypot(*(near[:, :2] - np.asarray(pose[:2])).T) + TRACE_TURN * turn
        index += int(len(cost) - 1 - np.argmin(cost[::-1]))
        out.append(index)
    return out


def end_margins(distances: dict[str, float], narrow: bool) -> dict[str, float]:
    """The margins kept from what the start or target is already closer to than the plan's margin, by object.

    As much as the end has (`kept_margin`); with a narrow margin (`narrow`), ARRIVAL_SLACK less, but at least half.
    """
    out = {}
    for object_id, distance in distances.items():
        kept = kept_margin(distance)
        out[object_id] = max(kept - ARRIVAL_SLACK, kept / 2.0) if narrow else kept
    return out


def roomier_goal(world: PlanningWorld, own: str, goal, margin: float) -> tuple[tuple[float, float, float], str]:
    """The target to plan to: `goal`, or the nearest pose near it with nearly the most room there.

    Only a target with less room than `margin` moves, within GOAL_SHIFT and GOAL_TURN, and only to a pose with more
    room; of the poses within GOAL_GIVE of the most room found, the nearest (a degree counts like 5 mm). True
    distances, worker thread, world synced.

    Returns:
        tuple: The pose (x, y, yaw), and how it moved for the plan's line ("" if it did not).
    """
    goal = tuple(float(value) for value in goal)
    here, _ = world.nearest(own, goal, margin)
    if here >= margin - 1e-9:
        return goal, ""
    shifts = np.arange(-GOAL_SHIFT, GOAL_SHIFT + 1e-9, GOAL_STEP)
    turns = np.arange(-GOAL_TURN, GOAL_TURN + 1e-9, GOAL_TURN_STEP)
    room = [(world.nearest(own, (goal[0] + dx, goal[1] + dy, goal[2] + turn), margin)[0], dx, dy, turn)
            for dx in shifts for dy in shifts if math.hypot(dx, dy) <= GOAL_SHIFT + 1e-9 for turn in turns]
    most = max(clear for clear, *_ in room)
    if most <= here + 1e-9:
        return goal, ""
    clear, dx, dy, turn = min((entry for entry in room if entry[0] >= most - GOAL_GIVE - 1e-9),
                              key=lambda entry: math.hypot(entry[1], entry[2]) + 0.005 * abs(math.degrees(entry[3])))
    if math.hypot(dx, dy) < 1e-9 and abs(turn) < 1e-9:
        return goal, ""
    return ((goal[0] + dx, goal[1] + dy, goal[2] + turn),
            f"target moved {math.hypot(dx, dy) * 100:.0f} cm, {math.degrees(turn):+.0f}° for room ({here * 100:.0f} "
            f"cm there, {clear * 100:.0f} cm here)")


def narrowed(world: PlanningWorld, own: str, path: BasePath, margin: float, kept: dict[str, float], model: dict,
             spread: float, abort: threading.Event | None = None,
             true_x_icr: float | None = None, true_y_icr: float | None = None) -> tuple[BasePath | None, str]:
    """`path` slowed where it comes closer than `margin`, with the smallest margin and the close objects it keeps.

    ! A path the simulated follower does not finish with some xICR of the range is refused, whichever algorithm found
      it: the follower would circle it.

    Measures the true clearance up to `margin` along each leg (every NARROW_STEP), and along the path as the follower,
    assuming its model, drives it with the true xICR and both ends of the range `spread` (`follow.followed`), each
    traced pose counting for the nearest waypoint: where the robot really drifts, it slows down too. Worker thread,
    world synced.
    ! Every object closer than `margin` anywhere measured is in `close`: each keeps its own, smaller clearance on the
      drive, the rest the usual one (`BasePlannerPlugin.close_parts`).

    Args:
        world: The planning world, synced to the plan's snapshot.
        own: The robot planned for, by id.
        path: The planned path.
        margin: The request's margin, metres.
        kept: Ids of the objects the start or target is already closer to, with the margins kept from them.
        model: The follower model the path was planned with (`crl_husky.base_model.load_model`).
        spread: How far the true xICR may be from `true_x_icr`, either way, metres.
        abort: Ends the measuring early, returning None; None: never.
        true_x_icr: The robot's true xICR (a wiggle's), metres; None for the model's.
        true_y_icr: The robot's true yICR (a wiggle's), metres; None for the model's.

    Returns:
        tuple: The path slowed, with its margin and close list, and ""; or None and why the follower does not finish it,
            or None and "" if aborted.
    """
    points = path.points
    at_points = np.full(len(points), margin)
    close = dict(kept)

    def note(poses) -> None:
        for object_id, least in world.close_objects(own, poses, margin).items():
            close[object_id] = min(close.get(object_id, margin), kept_margin(least))

    for i in range(len(points) - 1):
        if abort is not None and abort.is_set():
            return None, ""
        poses = [tuple(points[i])] + densify([points[i], points[i + 1]], NARROW_STEP, NARROW_STEP)
        least, where = world.clearance(own, poses, margin)
        if where is not None:
            at_points[i:i + 2] = np.minimum(at_points[i:i + 2], least)
            # * Every object this leg passes closer than `margin`, not only the nearest at its closest pose.
            note(poses)
    x_true = true_xicr(model["xICR"], true_x_icr)
    for icr in sorted({*xicr_range(x_true, spread), x_true}):
        trace, why = followed(points, icr, model, MAX_LINEAR_SPEED, MAX_ANGULAR_SPEED, true_y_icr)
        if why:
            return None, f"the path as followed (xICR {icr:+.3f} m) does not finish ({why})"
        poses = thinned(trace, NARROW_STEP, NARROW_STEP)
        for pose, index in zip(poses, trace_indices(points, poses)):
            if abort is not None and abort.is_set():
                return None, ""
            least, where = world.clearance(own, [tuple(pose)], margin)
            if where is not None:
                at_points[index] = min(at_points[index], least)
                note([where])
    nearest = tuple(sorted(((object_id, world.snapshot.label(object_id), kept) for object_id, kept in close.items()),
                           key=lambda item: item[2]))
    least = min([margin, *close.values()])
    return replace(slowed(path, speed_scales(points, at_points, margin)), margin=least, close=nearest), ""
