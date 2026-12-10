"""
The wiggle's schedule of commands and its estimate of the turning centre from MoCap. Plain numpy, no ROS.

The robot stands, turns left by the angle, stands, turns right by twice the angle, stands, and turns left back, with
v = 0 throughout. The turning centre comes from the recorded poses alone, so the command delay and stalls do not enter
it; the commands only give the turn rate commanded, for the steering efficiency.

Signs follow `crl_husky.base_model`: a turning centre or xICR is how far the tracked point lies ahead of the point
the robot turns about, negative when it lies behind; left is positive ω.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

#: Seconds between the ideal poses: under 1° at the default turn rate, fine enough to check the sweep for collisions.
POSE_STEP = 0.05
#: Seconds per step of the recorded poses the estimate fits over: long, so MoCap's yaw noise, which biases the fit
#: towards 0, is small against the angle turned; the fit is exact for a step of any length about a fixed point.
STEP = 0.5
#: Steps that turn slower than this (rad/s, measured) are left out: standing, stalled or ramping.
TURNING = 0.05
#: A direction that turned less than this share of its commanded angle gives a problem.
MIN_TURN_SHARE = 0.5
#: The steering efficiency counts the steps one command held through and for this many seconds before: the steady
#: turn, after each leg's start-up (a command delay of 0.08 s and the A200's ramp to 30°/s take 0.6 s).
STEADY = 0.7
#: Turning centres left and right further apart than this (m) give a doubt. A real robot reads 1-2 cm apart every run.
AGREE = 0.03
#: Seconds a twist acts without a newer one: crl-husky's simulator then stops the base (`husky_sim`,
#: `cmd_timeout_sec`), as the platform drops a stale command.
COMMAND_TIMEOUT = 0.5


@dataclass(frozen=True)
class WiggleSettings:
    """How far and how fast the wiggle turns.

    Attributes:
        angle: Turned each way from the start heading, radians.
        rate: Commanded turn rate, rad/s.
        pause: Seconds standing between the turns.
        lead: Seconds standing before the first turn.
    """

    angle: float = math.radians(45.0)
    rate: float = math.radians(15.0)
    pause: float = 0.5
    lead: float = 0.5

    @property
    def schedule(self) -> tuple[tuple[float, float], ...]:
        """The phases in order, each (seconds, commanded ω): stand, left, stand, right twice as long, stand, left."""
        turn = self.angle / self.rate
        return ((self.lead, 0.0), (turn, self.rate), (self.pause, 0.0), (2 * turn, -self.rate), (self.pause, 0.0),
                (turn, self.rate))

    @property
    def duration(self) -> float:
        """Seconds from the start to the end of the last turn."""
        return sum(seconds for seconds, _ in self.schedule)

    @property
    def problem(self) -> str:
        """Why these settings cannot run, or ""."""
        if not (self.angle > 0 and self.rate > 0 and self.pause >= 0 and self.lead >= 0
                and math.isfinite(self.duration)):
            return "the angle and turn rate must be above 0 and the pauses not below"
        return ""


def command_at(settings: WiggleSettings, seconds: float) -> tuple[float, float]:
    """The command (v, ω) to send `seconds` after the run's start; (0, 0) before it, while standing and after it."""
    start = 0.0
    for length, w in settings.schedule:
        if start <= seconds < start + length:
            return 0.0, w
        start += length
    return 0.0, 0.0


def ideal_poses(settings: WiggleSettings, anchor) -> tuple[np.ndarray, np.ndarray]:
    """The poses an ideal robot turns through from `anchor` (x, y, yaw), every POSE_STEP and at each phase's end.

    Returns:
        tuple[np.ndarray, np.ndarray]: Seconds after the start, and the poses (n x 3, yaw unwrapped).
    """
    lengths = np.array([length for length, _ in settings.schedule])
    rates = np.array([w for _, w in settings.schedule])
    ends = np.concatenate([[0.0], np.cumsum(lengths)])
    turned = np.concatenate([[0.0], np.cumsum(lengths * rates)])
    times = np.union1d(np.arange(0.0, settings.duration, POSE_STEP), ends)
    poses = np.empty((len(times), 3))
    poses[:] = np.asarray(anchor, dtype=float)
    poses[:, 2] += np.interp(times, ends, turned)
    return times, poses


@dataclass(frozen=True)
class WiggleEstimate:
    """What a wiggle measured; NaN where it cannot tell (no turning).

    Attributes:
        turning_centre: Sideways travel of the tracked point per radian turned, metres: how far it lies ahead of the
            point the robot turns about. The offset the follower and the planner use.
        left: The same, from the left turns only (positive ω).
        right: The same, from the right turns only.
        r2: Share of the sideways travel the fit explains.
        left_offset: How far the turning centre lies to the left of the tracked point, metres: forward travel per
            radian turned, signed by the turn, so a steady forward creep both ways cancels in it. x steering efficiency
            it is the base model's yICR: the planner checks the path as followed with it.
        steering_efficiency: Turn rate per turn rate commanded while turning steadily (`STEADY`).
        x_icr: The turning centre × steering efficiency, as crl-husky's model files define xICR, metres.
        turned_left: Angle turned left, radians.
        turned_right: Angle turned right, radians.
        steps: Steps that turned, which the fit used.
        problem: Why the values should not be trusted, or "".
    """

    turning_centre: float
    left: float
    right: float
    r2: float
    left_offset: float
    steering_efficiency: float
    x_icr: float
    turned_left: float
    turned_right: float
    steps: int
    problem: str

    @property
    def text(self) -> str:
        """One line for a panel: "turning centre -1.9 cm (left -2.1, right -1.7), xICR -1.8 cm, left offset ..."."""
        line = (f"turning centre {_cm(self.turning_centre)} cm (left {_cm(self.left)}, right {_cm(self.right)}), "
                f"xICR {_cm(self.x_icr)} cm, left offset {_cm(self.left_offset)} cm")
        return f"{line}; {self.problem}" if self.problem else line


def estimate(times, poses, command_times, command_w) -> WiggleEstimate:
    """Estimate the turning centre from a recorded wiggle; never raises, NaN and a problem where data is missing.

    Args:
        times: Seconds of each pose, ascending.
        poses: The tracked point's (x, y, yaw) from MoCap, one row per time; rows with NaN are skipped.
        command_times: Seconds each command was sent, on the same clock, ascending.
        command_w: Commanded ω per command, rad/s; held until the next one.
    """
    times, poses = np.asarray(times, dtype=float).reshape(-1), np.asarray(poses, dtype=float).reshape(-1, 3)
    problems = [] if len(times) == len(poses) else [f"{len(times)} pose times for {len(poses)} poses"]
    if problems:
        times, poses = np.empty(0), np.empty((0, 3))
    kept = np.isfinite(times) & np.all(np.isfinite(poses), axis=1)
    times, poses = times[kept], poses[kept]
    forward, sideways, turn, seconds = _steps(times, poses)
    chord = 2 * np.sin(turn / 2)  # * Exact for an arc about a fixed point; about the angle turned for short steps.
    left, right = turn > 0, turn < 0
    turned_left, turned_right = float(turn[left].sum()), float(-turn[right].sum())
    commanded_left, commanded_right, gap = _commanded(times, command_times, command_w)
    centre = _slope(chord, sideways)
    residual = sideways - centre * chord
    r2 = 1 - float(residual @ residual / (sideways @ sideways)) if sideways @ sideways > 0 else math.nan
    efficiency = _steady(*seconds, turn, command_times, command_w)
    result = dict(turning_centre=centre, left=_slope(chord[left], sideways[left]),
                  right=_slope(chord[right], sideways[right]), r2=r2, left_offset=_slope(chord, forward),
                  steering_efficiency=efficiency, x_icr=centre * efficiency, turned_left=turned_left,
                  turned_right=turned_right, steps=len(turn))
    if not len(turn):
        problems.append("no turning recorded")
    for name, turned, wanted in (("left", turned_left, commanded_left), ("right", turned_right, commanded_right)):
        if len(turn) and (turned == 0 or turned < MIN_TURN_SHARE * wanted):
            problems.append(f"too little turning {name}: {math.degrees(turned):.0f}° of "
                            f"{math.degrees(wanted):.0f}° commanded")
    if len(turn) and math.isnan(efficiency):
        problems.append("no steady turn (legs too short): no steering efficiency or xICR")
    if gap > COMMAND_TIMEOUT:
        problems.append(f"commands {gap:.1f} s apart: steering efficiency and xICR are not reliable")
    if abs(result["left"] - result["right"]) > AGREE:
        problems.append(f"left and right differ by {100 * abs(result['left'] - result['right']):.1f} cm")
    return WiggleEstimate(**result, problem="; ".join(problems))


def _steps(times: np.ndarray, poses: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Per turning step: forward and sideways travel (m) at its middle heading, angle turned (rad), start and end (s).

    Steps last about STEP seconds; those that turn slower than TURNING are left out. The times come as a 2 x n array.
    """
    if len(times) < 2:
        return np.empty(0), np.empty(0), np.empty(0), np.empty((2, 0))
    index = np.unique(np.searchsorted(times, np.arange(times[0], times[-1], STEP)))
    start, end = index[:-1], index[1:]
    yaw = np.unwrap(poses[:, 2])
    turn = yaw[end] - yaw[start]
    heading = (yaw[end] + yaw[start]) / 2
    dx, dy = poses[end, 0] - poses[start, 0], poses[end, 1] - poses[start, 1]
    forward = np.cos(heading) * dx + np.sin(heading) * dy
    sideways = -np.sin(heading) * dx + np.cos(heading) * dy
    turning = np.abs(turn) > TURNING * (times[end] - times[start])
    return forward[turning], sideways[turning], turn[turning], np.stack([times[start], times[end]])[:, turning]


def _steady(start: np.ndarray, end: np.ndarray, turn: np.ndarray, command_times, command_w) -> float:
    """Turn rate per rate commanded: the median over the steps one command held through, from STEADY before them on.

    A command holds until the next one, at most COMMAND_TIMEOUT. NaN without such a step.
    """
    sent, w = np.asarray(command_times, dtype=float).reshape(-1), np.asarray(command_w, dtype=float).reshape(-1)
    if not len(sent) or len(sent) != len(w):
        return math.nan
    ratios = []
    for t0, t1, angle in zip(start, end, turn):
        first, last = np.searchsorted(sent, t0 - STEADY, "right") - 1, np.searchsorted(sent, t1, "right")
        if first < 0:
            continue
        held, gaps = w[first:last], np.diff(np.append(sent[first:last], t1))
        if held[0] != 0.0 and np.all(held == held[0]) and gaps.max() <= COMMAND_TIMEOUT:
            ratios.append(angle / (t1 - t0) / held[0])
    return float(np.median(ratios)) if ratios else math.nan


def _commanded(times: np.ndarray, command_times, command_w) -> tuple[float, float, float]:
    """Angle commanded left and right, radians, and the longest gap after a turning command, seconds.

    Each command is held until the next one or the poses' end, at most COMMAND_TIMEOUT.
    """
    sent, w = np.asarray(command_times, dtype=float).reshape(-1), np.asarray(command_w, dtype=float).reshape(-1)
    if not len(sent) or len(sent) != len(w):
        return 0.0, 0.0, 0.0
    end = max(sent[-1], times[-1]) if len(times) else sent[-1]
    gaps = np.diff(np.append(sent, end))
    held = np.minimum(gaps, COMMAND_TIMEOUT) * w
    turning = gaps[w != 0]
    return float(held[held > 0].sum()), float(-held[held < 0].sum()), float(turning.max()) if len(turning) else 0.0


def _slope(x: np.ndarray, y: np.ndarray) -> float:
    """Least squares slope of y on x through the origin, NaN without data."""
    return float(x @ y / (x @ x)) if len(x) and x @ x > 0 else math.nan


def _cm(metres: float) -> str:
    """Metres as centimetres with one decimal, "0.0" rather than "-0.0"."""
    return f"{round(100 * metres, 1) + 0.0:.1f}"
