"""Time a planned joint path for the arm's trajectory controller: as fast as every joint's limits allow.

Each corner of the planned polyline is rounded by a circular arc at most BLEND from it, TOPP-RA picks the fastest
speed along that curve that keeps every joint within its speed and acceleration limits, and the samples (even in
time, every SPACING seconds) are taken on the curve itself. The arm stops only at a corner too sharp for an arc of
MIN_RADIUS: where the path turns back on itself, or turns sharply between rows a few 1e-5 rad apart.

What the controller runs is the cubic through each sample's position and velocity. If that cubic needs more than
SPLIT_ACCELERATION or may leave the planned polyline by more than CORNER_CUT (the swept check checked the polyline),
the acceleration limit is lowered and the path is timed again.

- Columns are UR arms' joints in UR_JOINT_NAMES order, arm after arm (6 or 12 columns).
- The first and last samples are exactly the path's ends; every point the controller runs is within CORNER_CUT of
  the planned polyline.
- Pure: any thread.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass, replace
from typing import Sequence

import numpy as np
from toppra.algorithm import TOPPRA
from toppra.constraint import JointAccelerationConstraint, JointVelocityConstraint
from toppra.interpolator import AbstractGeometricPath

from ...robot_interface.arm import (JOINT_MOVE_MAX_SPEED, JOINT_MOVE_WAYPOINT_SPACING, JOINT_PATH_MAX_ACCELERATION,
                                    TRAJECTORY_MAX_DURATION, TRAJECTORY_MAX_JOINT_ACCELERATION,
                                    TRAJECTORY_MAX_JOINT_SPEED, TRAJECTORY_MAX_WAYPOINTS, UR_JOINT_LIMITS)

#: The most the controller's cubic may accelerate a joint, rad/s^2: the design acceleration, half the arm's own limit
#: (TRAJECTORY_MAX_JOINT_ACCELERATION). Over it, the path is timed again with a lower limit.
SPLIT_ACCELERATION = JOINT_PATH_MAX_ACCELERATION
#: The acceleration the timing aims at, rad/s^2: half of SPLIT_ACCELERATION, since the cubic between samples
#: accelerates up to ~1.4 times what the curve asks.
TARGET_ACCELERATION = 0.5 * SPLIT_ACCELERATION
#: The furthest any joint of the controller's cubic may be from the planned polyline, radians (max over joints).
CORNER_CUT = np.radians(0.05)
#: How far a corner's arc may be from the corner, radians (distance in joint space, so no joint is further).
BLEND = 0.5 * CORNER_CUT
#: A corner whose arc would be tighter than this, radians, is a stop: the path turns back on itself there.
MIN_RADIUS = 1e-5
#: Seconds between samples. Fine enough that the cubic follows a tight arc taken slowly (0.2 s would cut it by ~0.2°).
SPACING = 0.05
#: Largest length of curve, radians, between two of TOPP-RA's grid points; every line gets at least LINE_GRID
#: intervals (one would have only its two ends, both at rest) and every arc ARC_GRID.
GRID_STEP = 0.01
LINE_GRID = 2
ARC_GRID = 4
#: The share of the acceleration limit each try times with, until the cubic keeps SPLIT_ACCELERATION and CORNER_CUT.
SLOWER = (1.0, 0.9, 0.8, 0.7, 0.6, 0.5)
#: The cubic is measured at points at most this far apart, radians, and at least _CUT_POINTS per sample interval.
_CUT_STEP = CORNER_CUT / 5.0
_CUT_POINTS = 9
#: The most points times segments one batch of intervals measures at once, per joint (one interval may need more).
_CUT_BATCH = 60_000
#: Turns below this, radians, are straight (collinear waypoints).
_STRAIGHT = 1e-9
#: Rows within this of the last row kept, radians on every joint, repeat it: IK noise, not a corner to stop at. The
#: path without them is within SAME_ROW of the planned one, so the corner cut is held to CORNER_CUT - SAME_ROW.
SAME_ROW = 1e-5
#: Lines and grid intervals shorter than this, radians, are rounding errors and left out.
_TINY = 1e-9

# * TOPP-RA says every solve at INFO; the monitor's log needs none of it.
logging.getLogger("toppra").setLevel(logging.WARNING)


class RetimeError(ValueError):
    """A path that can't be timed within the arm's limits; the message says why."""


@dataclass(frozen=True)
class Retimed:
    """A path timed for the arm: rows evenly spaced in time, from rest to rest.

    Attributes:
        positions: Joint values per sample (M x D), radians.
        velocities: Joint velocities per sample (M x D), rad/s: zero at stops; the last row 0.
        duration: Seconds from the first sample to the last.
        minimum: The shortest duration the arm's limits allow for this path, seconds.
        stops: The path's rows (repeated rows dropped) the arm stops at, its ends included.
        acceleration: The acceleration limit the timing kept, rad/s^2 (lowered when the cubic needed it).
    """

    positions: np.ndarray
    velocities: np.ndarray
    duration: float
    minimum: float
    stops: tuple[int, ...]
    acceleration: float = TARGET_ACCELERATION

    @property
    def times(self) -> np.ndarray:
        """np.ndarray: Seconds from the start of each sample (M,)."""
        return np.linspace(0.0, self.duration, len(self.positions))

    def lasting(self, seconds: float) -> Retimed:
        """The same samples stretched to last `seconds`, at least `minimum`: velocities divided by the stretch.

        The controller's cubic through stretched samples traces the same curve, slower, so every check of this timing
        (corner cut, speed, acceleration) holds for it too; only the duration is checked again.

        Raises:
            RetimeError: If `seconds` is not a number, or it would take over TRAJECTORY_MAX_DURATION.
        """
        if not math.isfinite(seconds):
            raise RetimeError(f"a motion time of {seconds} s")
        duration = max(float(seconds), self.minimum)
        if duration > TRAJECTORY_MAX_DURATION:
            raise RetimeError(f"the move would take {duration:.1f} s, over the {TRAJECTORY_MAX_DURATION:.0f} s a "
                              f"trajectory may last")
        return replace(self, velocities=self.velocities * (self.duration / duration), duration=duration)


@dataclass(frozen=True)
class _Polyline:
    """The planned path without repeated rows: its segments' directions and arc lengths.

    Attributes:
        rows: Waypoints (N x D).
        directions: Each segment's direction, largest joint change 1 ((N - 1) x D).
        arc: Arc length (sum of each segment's largest joint change) at each waypoint (N,).
    """

    rows: np.ndarray
    directions: np.ndarray
    arc: np.ndarray


@dataclass(frozen=True)
class _Timing:
    """TOPP-RA's answer for one stretch: path speed at each grid point, constant path acceleration between them.

    Attributes:
        grid: Curve lengths of the grid points (G,).
        speed: Path speed at each, 1/s (G,).
        acceleration: Path acceleration between neighbours, 1/s^2 (G - 1,).
        times: Seconds at each grid point (G,); the last is the stretch's duration.
    """

    grid: np.ndarray
    speed: np.ndarray
    acceleration: np.ndarray
    times: np.ndarray

    def at(self, t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Curve length and path speed at times `t` (seconds from the stretch's start)."""
        i = np.clip(np.searchsorted(self.times, t, side="right") - 1, 0, len(self.acceleration) - 1)
        tau = t - self.times[i]
        s = np.clip(self.grid[i] + self.speed[i] * tau + 0.5 * self.acceleration[i] * tau ** 2, self.grid[i],
                    self.grid[i + 1])
        return s, np.maximum(self.speed[i] + self.acceleration[i] * tau, 0.0)


class _Curve(AbstractGeometricPath):
    """One stretch of the path between two stops: its segments, each inner corner rounded by an arc.

    Pieces alternate between lines and arcs. Each knows where along the planned polyline it runs (`along`, as long
    as `covers`), so a point of the curve can be compared with the few segments near it (`polyline_at`).
    """

    def __init__(self, rows: np.ndarray, first: int):
        """Build the curve through `rows`, the path's rows `first` to `first + len(rows) - 1`."""
        self.first, self.start_row, self.end_row = first, rows[0], rows[-1]
        steps = np.diff(rows, axis=0)
        lengths = np.linalg.norm(steps, axis=1)
        units = steps / lengths[:, None]
        #: Length of the polyline from the stretch's first row to each of its rows.
        self.polyline = np.concatenate([[0.0], np.cumsum(lengths)])
        kinds, starts, sizes, origins, axes, ups, radii, alongs, covers = [], [], [], [], [], [], [], [], []

        def add(arc: bool, size: float, origin: np.ndarray, axis: np.ndarray, up: np.ndarray, radius: float,
                along: float, cover: float) -> None:
            kinds.append(arc)
            starts.append(starts[-1] + sizes[-1] if sizes else 0.0)
            sizes.append(size)
            origins.append(origin)
            axes.append(axis)
            ups.append(up)
            radii.append(radius)
            alongs.append(along)
            covers.append(cover)

        # * A line runs from where the last arc left (on segment `on`) along every straight segment to the next arc.
        start, on = rows[0], 0
        for k in range(1, len(rows) - 1):
            corner = _corner(units[k - 1], units[k], lengths[k - 1], lengths[k])
            if corner is None:
                continue
            reach, radius, turn = corner
            enter, leave = rows[k] - reach * units[k - 1], rows[k] + reach * units[k]
            straight = float(np.linalg.norm(enter - start))
            # * Two arcs that meet leave a rounding error between them: no line, its direction would be noise.
            if straight > _TINY:
                add(False, straight, start, (enter - start) / straight, 0.0 * start, 0.0,
                    self.polyline[on] + float(np.linalg.norm(start - rows[on])), straight)
            inward = units[k] - units[k - 1]
            centre = rows[k] + inward / np.linalg.norm(inward) * radius / math.cos(turn / 2.0)
            add(True, radius * turn, centre, (enter - centre) / radius, units[k - 1], radius,
                self.polyline[k] - reach, 2.0 * reach)
            start, on = leave, k
        straight = float(np.linalg.norm(rows[-1] - start))
        if straight > _TINY or not sizes:
            add(False, straight, start, (rows[-1] - start) / max(straight, 1e-300), 0.0 * start, 0.0,
                self.polyline[on] + float(np.linalg.norm(start - rows[on])), straight)
        self.arcs = np.array(kinds)
        self.starts, self.sizes = np.array(starts), np.array(sizes)
        self.origins, self.axes, self.ups = np.array(origins), np.array(axes), np.array(ups)
        self.radii = np.array(radii)
        self.alongs, self.covers = np.array(alongs), np.array(covers)
        self.length = float(self.starts[-1] + self.sizes[-1])

    @property
    def dof(self) -> int:
        """int: Columns of the path."""
        return self.origins.shape[1]

    @property
    def path_interval(self) -> np.ndarray:
        """np.ndarray: The curve's first and last length, [0, length]."""
        return np.array([0.0, self.length])

    def piece(self, s: np.ndarray) -> np.ndarray:
        """The index of the piece each curve length `s` lies on."""
        return np.clip(np.searchsorted(self.starts, s, side="right") - 1, 0, len(self.starts) - 1)

    def polyline_at(self, s: np.ndarray) -> np.ndarray:
        """How far along the planned polyline (from the stretch's first row) each curve length `s` runs beside."""
        i = self.piece(s)
        share = np.clip((s - self.starts[i]) / np.maximum(self.sizes[i], _TINY), 0.0, 1.0)
        return self.alongs[i] + share * self.covers[i]

    def __call__(self, path_positions, order: int = 0) -> np.ndarray:
        """Position (order 0), or its first or second derivative by curve length, at each curve length."""
        scalar = np.ndim(path_positions) == 0
        s = np.atleast_1d(np.asarray(path_positions, dtype=float))
        i = self.piece(s)
        t = np.clip(s - self.starts[i], 0.0, self.sizes[i])[:, None]
        arc, axis, up = self.arcs[i][:, None], self.axes[i], self.ups[i]
        radius = np.where(self.arcs[i], self.radii[i], 1.0)[:, None]
        phi = t / radius
        cos, sin = np.cos(phi), np.sin(phi)
        if order == 0:
            line = self.origins[i] + t * axis
            bent = self.origins[i] + radius * (axis * cos + up * sin)
        elif order == 1:
            line, bent = axis, -axis * sin + up * cos
        elif order == 2:
            line, bent = np.zeros_like(axis), -(axis * cos + up * sin) / radius
        else:
            raise ValueError(f"order {order} is not 0, 1 or 2")
        out = np.where(arc, bent, line)
        return out[0] if scalar else out

    def grid(self) -> np.ndarray:
        """TOPP-RA's grid: every piece's ends, at most GRID_STEP apart, at least LINE_GRID or ARC_GRID per piece."""
        points = [np.zeros(1)]
        for arc, start, size in zip(self.arcs, self.starts, self.sizes):
            count = max(int(math.ceil(size / GRID_STEP)), ARC_GRID if arc else LINE_GRID)
            points.append(start + size * np.arange(1, count + 1) / count)
        grid = np.concatenate(points)
        kept = [grid[0]]
        for point in grid[1:]:
            if point - kept[-1] > _TINY:
                kept.append(point)
        kept[-1] = self.length
        return np.array(kept)


def retime(path: Sequence[Sequence[float]], duration: float = 0.0, *, max_speed: float = JOINT_MOVE_MAX_SPEED,
           max_acceleration: float = TARGET_ACCELERATION, spacing: float = SPACING) -> Retimed:
    """Time a joint path: as fast as the limits allow, or that timing stretched to last `duration` (`lasting`).

    Args:
        path: Joint rows (N x D), radians; the first is where the arm is.
        duration: Seconds the operator asks for; only longer than the minimum slows the move.
        max_speed: Fastest any joint moves, rad/s.
        max_acceleration: The acceleration any joint is timed with, rad/s^2; the controller's cubic between samples
            may reach SPLIT_ACCELERATION.
        spacing: Seconds between samples.

    Returns:
        Retimed: The timed path.

    Raises:
        RetimeError: If the path has fewer than two distinct rows, is not finite, leaves the UR joint limits, can't be
            timed, or the result would break the arm's limits, its trajectory checks or CORNER_CUT (e.g. over 300 s).
    """
    rows = _distinct(path)
    stops = _stops(rows)
    curves = [_Curve(rows[a:b + 1], a) for a, b in zip(stops[:-1], stops[1:])]
    problem = ""
    for share in SLOWER:
        acceleration = share * max_acceleration
        timings = [_topp(curve, max_speed, acceleration) for curve in curves]
        timed, where = _sample(curves, timings, stops, spacing, acceleration)
        _check_size(timed)
        problem, cut = _cubic_problem(rows, curves, timed, where, spacing)
        if not problem:
            break
    else:
        raise RetimeError(f"{problem} even at {SLOWER[-1]:.0%} of the acceleration limit")
    _check(timed, rows, cut, spacing)
    return timed.lasting(duration)


def constant_speed(path: Sequence[Sequence[float]], duration: float,
                   spacing: float = JOINT_MOVE_WAYPOINT_SPACING) -> Retimed:
    """Time a short path at one speed: samples evenly along its arc over `duration` (a retreat's screw-out).

    A rest-to-rest profile would run a 5 s, 12 mm line faster than the screws in its middle and lag them at its ends;
    this keeps the tools at the rate the whole way. Even along the joint arc is even along the tool's travel on a
    straight line. The first and last rows are exact; the end velocities are zero.

    Args:
        path: Joint rows (N x D), radians; the first is where the arm is.
        duration: Seconds for the whole path, rounded up to whole `spacing` steps.
        spacing: Seconds between samples.

    Returns:
        Retimed: The timed path, one stop at each end.

    Raises:
        RetimeError: As `retime`, for a path that does not move, is not finite or leaves the UR limits.
    """
    line = _polyline(_distinct(path))
    count = max(int(math.ceil(duration / spacing - 1e-9)), 1)
    where = np.linspace(0.0, line.arc[-1], count + 1)
    segment = np.clip(np.searchsorted(line.arc, where, side="right") - 1, 0, len(line.rows) - 2)
    positions = line.rows[segment] + (where - line.arc[segment])[:, None] * line.directions[segment]
    positions[0], positions[-1] = line.rows[0], line.rows[-1]
    velocities = np.zeros_like(positions)
    velocities[1:-1] = (positions[2:] - positions[:-2]) / (2.0 * spacing)
    seconds = count * spacing
    return Retimed(positions, velocities, seconds, seconds, (0, len(line.rows) - 1))


def sampled_limits(positions: np.ndarray, duration: float, velocities: np.ndarray | None) -> tuple[float, float]:
    """The largest speed and acceleration of a trajectory, measured exactly as the arm checks it (`_check_trajectory`).

    Args:
        positions: Waypoints (M x D), evenly spread over `duration`.
        duration: Seconds.
        velocities: Waypoint velocities (M x D), or None.

    Returns:
        tuple[float, float]: Speed (rad/s) and acceleration (rad/s^2).
    """
    positions = np.asarray(positions, dtype=float)
    step = duration / (len(positions) - 1)
    speed = float(np.max(np.abs(np.diff(positions, axis=0)))) / step
    if velocities is not None:
        speed = max(speed, float(np.max(np.abs(velocities))))
    acceleration = 0.0
    if velocities is not None:
        acceleration = float(np.max(np.abs(np.diff(velocities, axis=0)))) / step
    if len(positions) >= 3:
        acceleration = max(acceleration, float(np.max(np.abs(np.diff(positions, n=2, axis=0)))) / step ** 2)
    return speed, acceleration


def cubic_accelerations(positions: np.ndarray, velocities: np.ndarray, step: float) -> np.ndarray:
    """Each joint's largest acceleration on the controller's cubic between samples (M - 1 x D), rad/s^2.

    The cubic through (p0, v0) and (p1, v1) over `step` seconds accelerates linearly, so its ends bound it.
    """
    p, v, h = positions, velocities, step
    dp = p[1:] - p[:-1]
    start = (6 * dp - h * (4 * v[:-1] + 2 * v[1:])) / h ** 2
    end = (-6 * dp + h * (2 * v[:-1] + 4 * v[1:])) / h ** 2
    return np.maximum(np.abs(start), np.abs(end))


def executed_limits(positions: np.ndarray, velocities: np.ndarray, step: float) -> tuple[np.ndarray, float]:
    """What the controller's cubic between samples needs: each segment's largest acceleration, and the largest speed.

    The cubic through (p0, v0) and (p1, v1) over `step` seconds accelerates linearly, so its ends bound it.

    Args:
        positions: Samples (M x D).
        velocities: Their velocities (M x D).
        step: Seconds between samples.

    Returns:
        tuple[np.ndarray, float]: Per segment the largest acceleration of any joint (M - 1,), rad/s^2; the largest
            speed of any joint anywhere, rad/s.
    """
    p, v, h = positions, velocities, step
    dp = p[1:] - p[:-1]
    acceleration = np.max(cubic_accelerations(positions, velocities, step), axis=1)
    t = np.linspace(0.0, 1.0, 9)[:, None, None]
    speed = v[:-1] * (1 - 4 * t + 3 * t ** 2) + v[1:] * (3 * t ** 2 - 2 * t) + dp / h * (6 * t - 6 * t ** 2)
    return acceleration, float(np.max(np.abs(speed)))


# --- --- --- --- --- STEPS --- --- --- --- ---

def _distinct(path: Sequence[Sequence[float]]) -> np.ndarray:
    """The path without repeated rows (within SAME_ROW), checked: at least two rows, finite, within the UR joint limits.

    The last row stays exactly the path's end. Rows a hair apart would make a corner too tight to round: a stop.

    Raises:
        RetimeError: Naming what is wrong.
    """
    try:
        rows = np.array(path, dtype=float)
    except (TypeError, ValueError):
        raise RetimeError("the path is not a table of numbers") from None
    if rows.ndim != 2 or rows.shape[1] == 0:
        raise RetimeError(f"the path must be rows of joint values, got shape {rows.shape}")
    if not np.all(np.isfinite(rows)):
        raise RetimeError("the path holds NaN or infinity")
    outside = np.argwhere(np.abs(rows) > np.resize(UR_JOINT_LIMITS, rows.shape[1]))
    if len(outside):
        row, column = outside[0]
        raise RetimeError(f"row {row} puts joint {column} at {rows[row, column]:.3f} rad, past the UR limits")
    kept = [rows[0]]
    for row in rows[1:]:
        if np.max(np.abs(row - kept[-1])) > SAME_ROW:
            kept.append(row)
    if len(kept) < 2 and np.max(np.abs(rows[-1] - rows[0])) > _TINY:
        # * A move under SAME_ROW on every joint (a servo's last correction) is still a move: its two ends.
        kept.append(rows[-1])
    if len(kept) < 2:
        raise RetimeError("the path does not move")
    kept[-1] = rows[-1]
    return np.array(kept)


def _polyline(rows: np.ndarray) -> _Polyline:
    """The path's directions and arc lengths."""
    steps = np.diff(rows, axis=0)
    lengths = np.max(np.abs(steps), axis=1)
    return _Polyline(rows, steps / lengths[:, None], np.concatenate([[0.0], np.cumsum(lengths)]))


def _corner(before: np.ndarray, after: np.ndarray, length_before: float,
            length_after: float) -> tuple[float, float, float] | None:
    """The arc that rounds a corner: how far from it the arc starts on each segment, its radius and its turn.

    The arc is at most BLEND from the corner and takes at most half of each segment. None for a straight corner.
    """
    turn = 2.0 * math.asin(min(float(np.linalg.norm(after - before)) / 2.0, 1.0))
    if turn < _STRAIGHT:
        return None
    # * An arc reaching `reach` along both segments is reach * tan(turn / 4) from the corner.
    reach = min(length_before / 2.0, length_after / 2.0, BLEND / math.tan(turn / 4.0))
    return reach, reach / math.tan(turn / 2.0), turn


def _stops(rows: np.ndarray) -> list[int]:
    """The rows the arm stops at: the ends, and every corner whose arc would be tighter than MIN_RADIUS."""
    steps = np.diff(rows, axis=0)
    lengths = np.linalg.norm(steps, axis=1)
    units = steps / lengths[:, None]
    stops = [0]
    for k in range(1, len(rows) - 1):
        corner = _corner(units[k - 1], units[k], lengths[k - 1], lengths[k])
        if corner is not None and corner[1] < MIN_RADIUS:
            stops.append(k)
    return stops + [len(rows) - 1]


def _topp(curve: _Curve, speed: float, acceleration: float) -> _Timing:
    """The fastest timing of one stretch from rest to rest, every joint within `speed` and `acceleration`.

    Raises:
        RetimeError: If TOPP-RA finds none.
    """
    grid = curve.grid()
    limits = [JointVelocityConstraint(np.tile([-speed, speed], (curve.dof, 1))),
              JointAccelerationConstraint(np.tile([-acceleration, acceleration], (curve.dof, 1)))]
    solver = TOPPRA(limits, curve, gridpoints=grid, solver_wrapper="seidel")
    solver.compute_parameterization(0.0, 0.0)
    path_speed = solver.problem_data.sd_vec
    if path_speed is None or not np.all(np.isfinite(path_speed)):
        raise RetimeError(f"TOPP-RA found no timing: {solver.problem_data.return_code}")
    path_speed = np.maximum(path_speed, 0.0)
    path_speed[0] = path_speed[-1] = 0.0
    steps = np.diff(grid)
    sums = path_speed[:-1] + path_speed[1:]
    if np.any(sums <= 0.0):
        raise RetimeError("TOPP-RA's timing stands still inside the path")
    seconds = 2.0 * steps / sums
    return _Timing(grid, path_speed, (path_speed[1:] ** 2 - path_speed[:-1] ** 2) / (2.0 * steps),
                   np.concatenate([[0.0], np.cumsum(seconds)]))


def _sample(curves: list[_Curve], timings: list[_Timing], stops: list[int], spacing: float,
            acceleration: float) -> tuple[Retimed, list[np.ndarray]]:
    """Sample every stretch every `spacing` seconds at full speed, each a whole number of steps.

    Returns:
        tuple[Retimed, list[np.ndarray]]: The timed path, and each stretch's samples' curve lengths (its first sample,
            the stop shared with the stretch before, included).
    """
    fastest = np.array([timing.times[-1] for timing in timings])
    counts = [max(int(math.ceil(seconds / spacing - 1e-9)), 1) for seconds in fastest]
    positions, velocities, where = [curves[0].start_row[None]], [np.zeros((1, curves[0].dof))], []
    for curve, timing, seconds, count in zip(curves, timings, fastest, counts):
        scale = seconds / (count * spacing)
        s, path_speed = timing.at(np.arange(count + 1) * spacing * scale)
        stretch, speed = curve(s), curve(s, 1) * (path_speed * scale)[:, None]
        stretch[0], stretch[-1] = curve.start_row, curve.end_row
        speed[0] = speed[-1] = 0.0
        positions.append(stretch[1:])
        velocities.append(speed[1:])
        where.append(s)
    seconds = sum(counts) * spacing
    timed = Retimed(np.concatenate(positions), np.concatenate(velocities), seconds, seconds,
                    tuple(stops), acceleration)
    return timed, where


def _cubic_problem(rows: np.ndarray, curves: list[_Curve], timed: Retimed, where: list[np.ndarray],
                   spacing: float) -> tuple[str, float]:
    """Why the controller's cubic breaks SPLIT_ACCELERATION or CORNER_CUT ("" if neither), and how far it may cut.

    The cut is `_corner_cut`'s, or infinity when the acceleration already fails.
    """
    acceleration = float(np.max(executed_limits(timed.positions, timed.velocities, spacing)[0]))
    if acceleration > SPLIT_ACCELERATION:
        # * The corner cut is the slow check: not measured on a timing that is tried again anyway.
        return f"the controller's cubic needs {np.degrees(acceleration):.0f} deg/s^2", math.inf
    cut = _corner_cut(rows, curves, timed, where, spacing)
    if cut <= CORNER_CUT:
        return "", cut
    return f"the controller's cubic may leave the path by {np.degrees(cut):.3f}°", cut


def _corner_cut(rows: np.ndarray, curves: list[_Curve], timed: Retimed, where: list[np.ndarray],
                spacing: float) -> float:
    """How far the controller's cubic may get from the planned path, radians, the largest joint: an upper bound.

    Each interval between samples is measured at points at most about _CUT_STEP apart, against the polyline's
    segments beside its stretch of curve, with a margin. Fewer segments can only overstate the distance. Between two
    points the cubic is at most half their gap plus its bend (dt^2 * SPLIT_ACCELERATION / 8, checked first) from
    either, which is added; so is SAME_ROW, for the repeated rows `_distinct` left out. Intervals are measured a batch
    at a time, so memory stays bounded.
    """
    p, v = timed.positions, timed.velocities
    worst, sample = 0.0, 0
    for curve, s in zip(curves, where):
        beside, polyline, last = curve.polyline_at(s), curve.polyline, len(curve.polyline) - 1
        a = sample + np.arange(len(s) - 1)
        chord = np.max(np.abs(p[a + 1] - p[a]), axis=1)
        margin = np.linalg.norm(p[a + 1] - p[a], axis=1) + 2.0 * CORNER_CUT
        low = np.maximum(np.searchsorted(polyline, beside[:-1] - margin, side="right") - 1, 0)
        high = np.minimum(np.maximum(np.searchsorted(polyline, beside[1:] + margin), low + 1), last)
        counts = np.maximum(_CUT_POINTS, np.ceil(chord / _CUT_STEP)).astype(int)
        first = 0
        while first < len(a):
            # * A batch of intervals, as many as keep its arrays within _CUT_BATCH values per joint: every interval is
            #   padded to the batch's most points and widest window, so the running maxima bound its size.
            most = np.maximum.accumulate(counts[first:] + 2)
            windows = np.maximum.accumulate(high[first:] - low[first:])
            size = max(1, int(np.searchsorted(np.arange(1, len(most) + 1) * most * windows, _CUT_BATCH,
                                              side="right")))
            batch = slice(first, first + size)
            count, width = int(most[size - 1]) - 2, int(windows[size - 1])
            t = np.linspace(0.0, 1.0, count + 2)[None, :, None]
            pa, pb = p[a[batch]][:, None], p[a[batch] + 1][:, None]
            va, vb = spacing * v[a[batch]][:, None], spacing * v[a[batch] + 1][:, None]
            points = (pa * (2 * t ** 3 - 3 * t ** 2 + 1) + va * (t ** 3 - 2 * t ** 2 + t)
                      + pb * (3 * t ** 2 - 2 * t ** 3) + vb * (t ** 3 - t ** 2))
            gap = np.max(np.abs(np.diff(points, axis=1)), axis=(1, 2)) + (spacing / (count + 1)) ** 2 \
                * SPLIT_ACCELERATION / 4.0
            # * Each interval's segments, its last repeated to the batch's widest window (a repeat changes no minimum).
            segment = curve.first + np.minimum(low[batch, None] + np.arange(width), high[batch, None] - 1)
            starts, ends = rows[segment][:, None], rows[segment + 1][:, None]
            q = points[:, :, None]
            along = np.clip(np.sum((q - starts) * (ends - starts), axis=3) / np.sum((ends - starts) ** 2, axis=3),
                            0.0, 1.0)
            off = np.max(np.abs(q - (starts + along[..., None] * (ends - starts))), axis=3)
            worst = max(worst, float(np.max(np.max(np.min(off, axis=2), axis=1) + gap / 2.0)))
            first += size
        sample += len(s) - 1
    return worst + SAME_ROW


def _check_size(timed: Retimed) -> None:
    """Refuse a timed path over 300 s or 10,000 samples, before the slower checks.

    Raises:
        RetimeError: Naming the limit.
    """
    if not 0.0 < timed.duration <= TRAJECTORY_MAX_DURATION:
        raise RetimeError(f"the move would take {timed.duration:.0f} s, over the {TRAJECTORY_MAX_DURATION:.0f} s "
                          f"a trajectory may last")
    if len(timed.positions) > TRAJECTORY_MAX_WAYPOINTS:
        raise RetimeError(f"{len(timed.positions)} samples, over the {TRAJECTORY_MAX_WAYPOINTS} a trajectory may have")


def _check(timed: Retimed, rows: np.ndarray, cut: float, spacing: float) -> None:
    """The backstop: the arm's limits at the samples and on the cubic, the corner cut, rest at the end, exact ends.

    Raises:
        RetimeError: Naming the broken limit.
    """
    _check_size(timed)
    speed, acceleration = sampled_limits(timed.positions, timed.duration, timed.velocities)
    cubic, cubic_speed = executed_limits(timed.positions, timed.velocities, spacing)
    speed, acceleration = max(speed, cubic_speed), max(acceleration, float(np.max(cubic)))
    if speed > TRAJECTORY_MAX_JOINT_SPEED or acceleration > TRAJECTORY_MAX_JOINT_ACCELERATION:
        raise RetimeError(f"the timed path needs {np.degrees(speed):.0f} deg/s and {np.degrees(acceleration):.0f} "
                          f"deg/s^2, over the arm's limits")
    if cut > CORNER_CUT:
        raise RetimeError(f"the timed path leaves the planned one by {np.degrees(cut):.3f}°, over "
                          f"{np.degrees(CORNER_CUT):.2f}°")
    if np.any(timed.velocities[-1] != 0.0):
        raise RetimeError("the timed path does not end at rest")
    if not (np.array_equal(timed.positions[0], rows[0]) and np.array_equal(timed.positions[-1], rows[-1])):
        raise RetimeError("the timed path does not start and end exactly at the path's ends")
