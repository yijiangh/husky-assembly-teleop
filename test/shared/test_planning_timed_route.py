"""A route timed where it was planned (`with_timing`), and stretched to a motion time (`timed_route`)."""

from __future__ import annotations

import numpy as np

from husky_assembly_teleop.shared.assembly_planning.route_result import RouteResult
from husky_assembly_teleop.shared.assembly_planning.step_plan import timed_route, with_timing
from husky_assembly_teleop.shared.execution.retime import retime
from scaffolding_assembly_core.process.solutions import MovementResult, Trajectory

NAMES = tuple(f"ur_arm_{name}_joint"
              for name in ("shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"))
ROWS = np.array([[0.0, -1.5, 1.5, -1.5, -1.5, 0.0], [0.4, -1.3, 1.4, -1.6, -1.5, 0.2],
                 [0.6, -1.0, 1.2, -1.5, -1.4, 0.3]])


def route(rows=ROWS, status: str = "solved") -> RouteResult:
    """A route of `rows` for one arm."""
    return RouteResult(MovementResult(status, trajectory=Trajectory("robots/alice", NAMES, tuple(map(tuple, rows)))),
                       None)


def test_a_planned_timing_is_stretched_to_the_motion_time_not_timed_again():
    """The preview of a timed route is its timing stretched: the same samples, the motion time asked."""
    timed = with_timing(route())
    assert timed.timing is not None and timed.timing.duration == timed.timing.minimum
    path, minimum = timed_route(timed, 20.0)
    assert path.duration == 20.0 and minimum == timed.timing.minimum
    assert np.array_equal(path.points, timed.timing.positions)
    # * The same as timing it now: stretching is what `retime` does with a duration.
    now, _minimum = timed_route(route(), 20.0)
    assert np.array_equal(now.points, path.points) and now.duration == path.duration


def test_a_failed_route_or_one_that_cannot_be_timed_has_no_timing_and_the_preview_says_why():
    """No timing for a failed route or one that does not move; the preview then says why."""
    assert with_timing(route(status="failed")).timing is None
    still = with_timing(route(np.repeat(ROWS[:1], 3, axis=0)))
    assert still.timing is None and timed_route(still, 10.0) == "the arms are already at the goal: nothing to move"
    assert retime(ROWS).duration == with_timing(route()).timing.duration
