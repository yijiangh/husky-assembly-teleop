"""
Every wiggle that ended done, per robot, and whether the newest still holds for the robot's arms now.

The store is the run folders' experiment.json files (`run.save_run`), read once at start and added to as wiggles end;
without the recordings folder it lives in memory only. Plain Python, no ROS.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Callable, Collection, Iterable

from ...drive import marked_sim
from ..assembly_planning.joints import arm_joint_names
from ..recordings.runs import DESCRIPTION
from .wiggle import WiggleEstimate, WiggleSettings

#: A wiggle holds for at most this long, seconds: floor and calibration change between lab days.
MAX_AGE = 12 * 3600.0
#: A wiggle holds while no arm joint moved more than this since it, radians.
JOINT_TOLERANCE = math.radians(3.0)


@dataclass(frozen=True)
class WiggleRecord:
    """One stored wiggle, as its experiment.json describes it.

    Attributes:
        serial: The robot.
        started: Local time of the start, e.g. "2026-12-07T15:21:36+0100".
        time: The same, seconds since the epoch.
        simulated: Whether the base was a simulation.
        settings: How far and fast it turned.
        arms: Each arm's joints at the start (URDF name -> radians), None for an arm not measured.
        outcome: "done", or why not.
        estimate: What it measured; None unless done.
        folder: Its run folder on the Drive; None if kept in memory only.
    """

    serial: str
    started: str
    time: float
    simulated: bool
    settings: WiggleSettings
    arms: dict[str, dict[str, float] | None]
    outcome: str
    estimate: WiggleEstimate | None
    folder: Path | None = None

    @classmethod
    def from_description(cls, description: dict, folder: Path | None = None) -> WiggleRecord:
        """The record of a run's experiment.json (`WiggleRun.description`); null values read as NaN.

        Raises:
            KeyError, TypeError, ValueError: If the description is not a wiggle's.
        """
        arms = description["arm_joints"]
        if not isinstance(arms, dict) or not all(isinstance(joints, (dict, type(None))) for joints in arms.values()):
            raise TypeError(f"arm_joints is not a dict of each arm's joints: {arms!r}")
        found = description["estimate"]
        # * Records from before 10 Dec 2026 also hold x_icr, the turning centre × steering efficiency: left out.
        estimate = None if found is None else WiggleEstimate(
            **{name: math.nan if value is None else value for name, value in found.items() if name != "x_icr"})
        started = description["started"]
        return cls(serial=description["robot"], started=started,
                   time=datetime.strptime(started, "%Y-%m-%dT%H:%M:%S%z").timestamp(),
                   simulated=marked_sim(description), settings=WiggleSettings(**description["settings"]),
                   arms=arms, outcome=description["outcome"], estimate=estimate, folder=folder)

    @property
    def measured(self) -> bool:
        """bool: Whether it ended done with a turning centre and a steering efficiency."""
        return (self.outcome == "done" and self.estimate is not None and math.isfinite(self.estimate.turning_centre)
                and math.isfinite(self.estimate.steering_efficiency))


@dataclass(frozen=True)
class Holding:
    """Whether a robot's newest wiggle holds now.

    Attributes:
        wiggle: The robot's newest stored wiggle; None without one.
        problem: Why it does not hold, or "" when it does.
        moved: The most any arm joint moved since it, radians; NaN where not known.
    """

    wiggle: WiggleRecord | None
    problem: str
    moved: float = math.nan

    @property
    def holds(self) -> bool:
        """bool: Whether the wiggle holds."""
        return self.wiggle is not None and not self.problem


def holding(wiggle: WiggleRecord | None, now: float, arms: dict[str, dict[str, float] | None],
            simulated: bool) -> Holding:
    """Whether `wiggle`, a robot's newest, holds for it now.

    It holds when it measured a turning centre without doubt, on a base as simulated as this one, at most MAX_AGE ago,
    and every arm is measured now and was then, no joint more than JOINT_TOLERANCE from where it was. It does not look
    at what the robot holds.

    Args:
        wiggle: The robot's newest stored wiggle, or None.
        now: Seconds since the epoch.
        arms: Each arm's joints now (URDF name -> radians), None for an arm not measured (`run.arm_joints`).
        simulated: Whether the robot's base is a simulation now.
    """
    if wiggle is None:
        return Holding(None, "no wiggle stored")
    if not wiggle.measured:
        return Holding(wiggle, "the last wiggle measured no turning centre")
    if wiggle.estimate.problem:
        return Holding(wiggle, f"the last wiggle is in doubt: {wiggle.estimate.problem}")
    if wiggle.simulated != simulated:
        return Holding(wiggle, f"the last wiggle was on a {'simulated' if wiggle.simulated else 'real'} base")
    age = now - wiggle.time
    if age > MAX_AGE:
        return Holding(wiggle, f"the last wiggle is {age / 3600:.1f} h old (at most {MAX_AGE / 3600:g} h)")
    if age < 0.0:
        return Holding(wiggle, "the last wiggle's time is later than this computer's clock")
    moved, joint, problem = arms_moved(wiggle.arms, arms)
    if problem:
        return Holding(wiggle, problem, moved)
    if moved > JOINT_TOLERANCE:
        return Holding(wiggle, f"the arms moved since the last wiggle ({_joint_label(joint)} "
                               f"{math.degrees(moved):.0f}° off)", moved)
    return Holding(wiggle, "", moved)


def arms_moved(then: dict[str, dict[str, float] | None],
               now: dict[str, dict[str, float] | None]) -> tuple[float, str, str]:
    """The most any arm joint moved from `then` to `now` (radians), which joint, and why it cannot tell ("" if it can).

    Every arm of either must be measured in both, with the same joints.
    """
    moved, most = 0.0, ""
    for arm in sorted({*then, *now}):
        if not now.get(arm):
            return math.nan, "", f"{arm} not measured now"
        if not then.get(arm):
            return math.nan, "", f"{arm} not measured at the last wiggle"
        if then[arm].keys() != now[arm].keys():
            return math.nan, "", f"{arm}'s joints differ from the last wiggle's"
        for joint, value in then[arm].items():
            if (off := abs(math.remainder(now[arm][joint] - value, math.tau))) > moved:
                moved, most = off, joint
    return moved, most, ""


def measured_arms(joints: dict[str, float], unmeasured: Collection[str],
                  arms: Iterable[str]) -> dict[str, dict[str, float] | None]:
    """Each arm's joints (URDF name -> radians) out of a robot's, None for an arm with a joint not measured."""
    return {arm: None if any(name in unmeasured or name not in joints for name in arm_joint_names(arm))
            else {name: float(joints[name]) for name in arm_joint_names(arm)} for arm in arms}


class WiggleStore:
    """The wiggles that ended done, oldest first per robot; on the Drive as their run folders' experiment.json."""

    def __init__(self):
        """Empty."""
        self._wiggles: dict[str, list[WiggleRecord]] = {}

    def load(self, recordings: Path, log_warn: Callable[[str], None]) -> int:
        """Add every done wiggle saved under `recordings`/<robot>/<run>/; returns how many.

        An experiment.json that cannot be read is skipped, with a line in the log.
        """
        count = 0
        for path in sorted(recordings.glob(f"*/*/{DESCRIPTION}")):
            try:
                record = WiggleRecord.from_description(json.loads(path.read_text()), path.parent)
            except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
                log_warn(f"wiggle store: skipped {path}: {error!r}")
                continue
            if record.outcome == "done":
                self.add(record)
                count += 1
        return count

    def add(self, record: WiggleRecord) -> None:
        """Keep a wiggle that ended done; others are not kept."""
        if record.outcome == "done":
            wiggles = self._wiggles.setdefault(record.serial, [])
            wiggles.append(record)
            wiggles.sort(key=lambda wiggle: wiggle.time)

    def of(self, serial: str) -> list[WiggleRecord]:
        """The robot's wiggles, oldest first."""
        return list(self._wiggles.get(serial, ()))

    def latest(self, serial: str, simulated: bool | None = None) -> WiggleRecord | None:
        """The robot's newest wiggle, of a simulated base or a real one if `simulated` is given; None without one."""
        wiggles = [wiggle for wiggle in self._wiggles.get(serial, ()) if simulated in (None, wiggle.simulated)]
        return wiggles[-1] if wiggles else None


def _joint_label(name: str) -> str:
    """A joint's URDF name for people, e.g. "right elbow" for "right_ur_arm_elbow_joint"."""
    return name.replace("_ur_arm_", " ").removesuffix("_joint").replace("_", " ")
