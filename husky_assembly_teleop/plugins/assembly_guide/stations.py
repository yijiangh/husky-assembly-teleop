"""
Which of a robot's named loading stations an action loads its bar at, when the operator picked none.

The rule: the nearest station to where the action's drive with the bar goes (a straight line on the floor) that has
room to wiggle, by the wiggle's own check of its turn (`base_wiggle.run.sweep_problems`): the robot at the station
with its arms in the loading posture, everything else where it is now. With room nowhere, the nearest, and why not.
Until an action's turn its choice is provisional: the nearest, not checked.

Pure but `room_problems` (blocking, a PyBullet mirror of its own: run it on a worker, `ctx.run_in_thread`).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, Mapping

from ...shared.base_wiggle.run import sweep_problems
from ...shared.base_wiggle.wiggle import WiggleSettings
from ...shared.process_contract import GUIDE, Station, StationPick

if TYPE_CHECKING:
    from scaffolding_assembly_core.scene import Scene

#: Why the guide chose a station (`StationChoice.why`), as far as the words are fixed.
WITH_ROOM, NOT_CHECKED = "nearest with room", "nearest, not checked yet"
NO_ROOM = "nearest, no station has room to wiggle"
#: What `sweep_problems` says of a robot it cannot check at all: no station was looked at then.
CANNOT_CHECK = "cannot be checked"


@dataclass(frozen=True)
class StationChoice:
    """The guide's own choice of a station for an action.

    Attributes:
        name: The station's name in the lab file.
        pose: Where the base stands there.
        why: Why this one, in a few words: WITH_ROOM, NOT_CHECKED, or NO_ROOM and what is in the way.
        checked: Whether the stations' room to wiggle was looked at; False for a provisional choice.
        room: Whether the wiggle has room there, as far as it was checked.
        detail: Each station passed over or without room, and why; "" for none.
    """

    name: str
    pose: Station
    why: str
    checked: bool = False
    room: bool = True
    detail: str = ""

    @property
    def pick(self) -> StationPick:
        """StationPick: The choice as the process plugin and the run keep it."""
        return StationPick(*self.pose, self.name, f"{GUIDE}: {self.why}")


def by_distance(stations: Mapping[str, Station], target: tuple[float, float, float]) -> list[str]:
    """The stations' names, the nearest to `target` first (a straight line on the floor); ties in file order."""
    return sorted(stations, key=lambda name: math.hypot(stations[name][0] - target[0], stations[name][1] - target[1]))


def provisional(stations: Mapping[str, Station], target: tuple[float, float, float]) -> StationChoice:
    """The nearest station to `target`, its room to wiggle not looked at: the choice until an action's turn."""
    name = by_distance(stations, target)[0]
    return StationChoice(name, stations[name], NOT_CHECKED)


def choose(stations: Mapping[str, Station], target: tuple[float, float, float],
           problems: Mapping[str, str]) -> StationChoice:
    """The nearest station to `target` with room to wiggle; with room nowhere, the nearest, and why not.

    Args:
        stations: The robot's stations by name (`world.lab.station_poses`); at least one.
        target: (x, y, yaw) where the action's drive with the bar goes.
        problems: Station name -> why the wiggle has no room there, "" where it has (`room_problems`).
    """
    names = by_distance(stations, target)
    nearest = names[0]
    without = "; ".join(f"{name}: {problems[name]}" for name in names if problems.get(name))
    if CANNOT_CHECK in problems.get(nearest, "") and len(set(problems.values())) == 1:
        return StationChoice(nearest, stations[nearest], f"nearest, room not checked ({problems[nearest]})",
                             checked=True, room=False)
    chosen = next((name for name in names if not problems.get(name)), None)
    if chosen is None:
        return StationChoice(nearest, stations[nearest], f"{NO_ROOM} ({nearest}: {problems[nearest]})", checked=True,
                             room=False, detail=without)
    passed = "; ".join(f"{name}: {problems[name]}" for name in names[:names.index(chosen)])
    return StationChoice(chosen, stations[chosen], WITH_ROOM, checked=True, detail=passed)


def room_problems(snapshot: Scene, serial: str, stations: Mapping[str, Station],
                  joints: Mapping[str, float] | None) -> dict[str, str]:
    """Why the robot's wiggle has no room at each station, "" where it has; the wiggle part's own check.

    ! Blocking: run it on a worker.

    Args:
        snapshot: The scene as it is now; other robots count where they stand.
        serial: The robot.
        stations: Its stations by name.
        joints: The loading posture, joint name -> radians; None: the arms as they are.
    """
    names = list(stations)
    return dict(zip(names, sweep_problems(snapshot, serial, WiggleSettings(), [stations[name] for name in names],
                                          joints)))
