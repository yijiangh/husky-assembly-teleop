"""
What a step's motion plan is asked from, and how its answer is timed: one copy for every plugin that plans steps.

`live_goal_poses` gives the goals a step's primary movement is planned to from the live robot instead of its
authored ones: an insert from where the transfer's servo left the flanges, a retreat along each tool's live
axis. `with_timing` times a found route at full speed where it was planned (any thread); `timed_route` stretches that
timing to a motion time, instantly.

! Main thread, except `with_timing`: the snapshot is taken by the caller there.
"""

from __future__ import annotations

import math
from dataclasses import replace
from typing import TYPE_CHECKING, Callable

import numpy as np
from scaffolding_assembly_core.robot import RobotObject

from ..execution.retime import Retimed, RetimeError, retime
from ..execution.servo import carried_insert_goals, flange_poses, flange_side
from ..planner.timed_path import TimedPath
from .movement import Routine, classify
from .route_result import live_retreat_goals, pose_error

if TYPE_CHECKING:
    from scaffolding_assembly_core.geometry import Pose

    from ..movement_exec_contract import Carried
    from .process_steps import LoadedProcess, Step
    from .route_result import RouteResult


def live_goal_poses(loaded: LoadedProcess, action: str, step: Step, routine: Routine | None, live: RobotObject, *,
                    transfer_as_free: bool, carried: Carried | None, retreat_live_axis: bool,
                    log_info: Callable[[str], None], log_warn: Callable[[str], None]) -> dict[str, Pose] | None:
    """The flange goals a step's primary movement is planned to from the live robot, or None for the authored ones.

    Args:
        loaded: The loaded process.
        action: The action's id.
        step: The primary movement's step (`loaded.steps`).
        routine: The primary movement's routine.
        live: The acting robot as measured now.
        transfer_as_free: The process plugin's transfer workaround.
        carried: What the last transfer's servo left (`MovementExecContract.carried`), or None.
        retreat_live_axis: The run's "Retreat live axis": a retreat backs each tool out along its own live -z.
        log_info, log_warn: Where the carried correction and the retreat's axes are said.

    Returns:
        dict[str, Pose] | None: Process flange id -> world goal (`MotionPlanRequest.goal_poses`), or None.
    """
    if (routine is Routine.INSERT and carried is not None and carried.loaded is loaded
            and (carried.action, carried.insert) == (action, step.movement_index)):
        # * The transfer's servo left the flanges off the authored start: the insert goes from there.
        # * Retried: from where the first try started, not from where it left the bar, which would add it up.
        start = live if carried.joints is None else replace(live, joints={**live.joints, **carried.joints})
        goals = carried_insert_goals(loaded, action, carried.insert, start)
        flange, ends = next(iter(goals)), step.movement.target.robots[step.action.robot].link_poses
        distance, turn = pose_error(goals[flange], ends[flange])
        log_info(f"[insert plan] servo correction carried: {step.label} {flange_side(flange)} goal "
                 f"{distance * 1e3:.2f} mm / {math.degrees(turn):.3f}° from the authored end")
        return goals
    if routine is Routine.RETREAT_LINEAR and retreat_live_axis:
        # * The retreat backs each tool out along its own live -z.
        spec = classify(loaded.process, step.action, step.movement, transfer_as_free)
        own = step.movement.target.robots.get(step.action.robot) if step.movement.target else None
        goals, line, warnings = live_retreat_goals(step.movement.id, spec, own.link_poses if own is not None else {},
                                                   flange_poses(live, [part.flange for part in spec.arms]))
        log_info(line)
        for warning in warnings:
            log_warn(warning)
        return goals
    return None


def with_timing(route: RouteResult) -> RouteResult:
    """The route with its full-speed timing (`RouteResult.timing`); unchanged when it failed or can't be timed.

    Any thread: the planners call it on their worker. `timed_route` says why a route has no timing.
    """
    if not route.ok:
        return route
    try:
        return replace(route, timing=retime(route.result.trajectory.positions))
    except Exception:  # * Not only RetimeError: a fault in the timing must not fail a plan found; Exec times it again.
        return route


def planned_timing(route: RouteResult) -> Retimed | None:
    """The route's timing (`RouteResult.timing`), if it is still of the route's path: the same first and last rows."""
    timing, trajectory = route.timing, route.result.trajectory
    if timing is None or trajectory is None:
        return None
    rows = np.asarray(trajectory.positions, dtype=float)
    same = (timing.positions.shape[1] == rows.shape[1] and np.array_equal(timing.positions[0], rows[0])
            and np.array_equal(timing.positions[-1], rows[-1]))
    return timing if same else None


def timed_route(route: RouteResult, seconds: float) -> tuple[TimedPath, float] | str:
    """A route timed for the arms to take `seconds`, and the shortest time they allow; or why it can't be.

    Its planned timing stretched (`Retimed.lasting`, instant), else timed now (`retime`, tens of ms).
    """
    timing = planned_timing(route)
    try:
        timed = timing.lasting(seconds) if timing is not None else retime(route.result.trajectory.positions, seconds)
    except RetimeError as error:
        rows = route.result.trajectory.positions
        if rows[0] == rows[-1]:
            return "the arms are already at the goal: nothing to move"
        return f"planned, but it can't be timed for the arms: {error}"
    return TimedPath(timed.times, timed.positions), timed.minimum
