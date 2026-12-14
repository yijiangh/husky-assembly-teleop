"""
Where an action loads its bar, when the operator picked no station: a free spot on the floor, else a named station.

- The free spot (`free_spots`, `choose`): the nearest place to where the action's drive with the bar goes, along a way
  the robot fits through, where the robot has room to turn on the spot in its loading posture. Read off a map of the
  floor as it stands now (`clearance_map`, `flood`, `nearest_spots`), then confirmed by the wiggle's own check of its
  turn (`base_wiggle.run.sweep_problems`), as a named station is.
- With no free spot, the nearest named station (a straight line on the floor) with room to wiggle; with room nowhere,
  the nearest, and why not.
- Until an action's turn its choice is provisional: the nearest named station, not checked.

Pure but `free_spots` and `room_problems` (blocking, a PyBullet mirror of their own: run them on a worker,
`ctx.run_in_thread`).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, Mapping

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import coo_matrix, csr_matrix
from scipy.sparse.csgraph import dijkstra

from scaffolding_assembly_core.ids import robot_id
from ...shared.base_wiggle.run import sweep_margin, sweep_problems, turning_scene
from ...shared.base_wiggle.wiggle import WiggleSettings
from ...shared.process_contract import GUIDE, Station, StationPick
from ...world.base_collision import FLOOR_BOTTOM, BaseCollisionWorld
from ...world.clearance import BASE_DRIVE, clearance_problem

if TYPE_CHECKING:
    from scaffolding_assembly_core.scene import Scene

#: Why the guide chose a station (`StationChoice.why`), as far as the words are fixed.
FREE_SPOT = "nearest free spot"
WITH_ROOM, NOT_CHECKED = "nearest with room", "nearest, not checked yet"
NO_ROOM = "nearest, no station has room to wiggle"
#: What `sweep_problems` says of a robot it cannot check at all: no station was looked at then.
CANNOT_CHECK = "cannot be checked"
#: What `StationChoice.detail` starts with when free spots were looked for and none was taken.
NO_SPOT = "no free spot"

#: The floor map of the free spots: its cells, metres, and how far it reaches from the target along x and y, metres.
#: The named stations lie 2 to 2.5 m from most targets: a spot further than SPOT_REACH is no better than one of them.
SPOT_CELL = 0.05
SPOT_REACH = 4.0
#: A spot is at least this far from the target along the way there, metres: room for the base planner's long drive in
#: onto the target (1 m, its LONG_LEAD) and for people to mount the bar away from the structure, and a drive long
#: enough to be seen in a time-lapse.
SPOT_MIN_DISTANCE = 1.5
#: The spot is the roomiest place up to this much further along the way than the first with room to turn, metres: that
#: first one is always tight against something.
SPOT_FURTHER = 1.0
#: The wiggle's own check looks at up to SPOT_TRIES spots, each SPOT_APART metres or more from the ones before: the map
#: is rougher than that check, so the first spot may fail it.
SPOT_TRIES, SPOT_APART = 5, 0.5
#: A spot faces the point this far back along its way to the target, metres: the drive with the bar starts ahead.
SPOT_FACES = 1.0


@dataclass(frozen=True)
class StationChoice:
    """The guide's own choice of a station for an action.

    Attributes:
        name: The station's name in the lab file; "" for a free spot.
        pose: Where the base stands there.
        why: Why this one, in a few words: FREE_SPOT, WITH_ROOM, NOT_CHECKED, or NO_ROOM and what is in the way.
        checked: Whether the stations' room to wiggle was looked at; False for a provisional choice.
        room: Whether the wiggle has room there, as far as it was checked.
        detail: Each spot and station passed over or without room, and why; "" for none.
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


def choose(stations: Mapping[str, Station], target: tuple[float, float, float], problems: Mapping[str, str],
           spots: Mapping[str, Station] | None = None) -> StationChoice:
    """The first free spot with room to wiggle; else the nearest station to `target` with room, or the nearest.

    Args:
        stations: The robot's stations by name (`world.lab.station_poses`); at least one.
        target: (x, y, yaw) where the action's drive with the bar goes.
        problems: Spot or station name -> why the wiggle has no room there, "" where it has (`room_problems`).
        spots: The free spots by name, the nearest first (`free_spots`); None: not looked for.
    """
    names = by_distance(stations, target)
    nearest = names[0]
    spot = next((name for name in spots or () if not problems.get(name)), None)
    if spot is not None:
        passed = "; ".join(f"{name}: {problems[name]}" for name in list(spots)[:list(spots).index(spot)])
        return StationChoice("", spots[spot], FREE_SPOT, checked=True, detail=passed)
    # * No free spot: the named stations, as before there were spots; the detail says so.
    no_spot = [] if spots is None else [f"{NO_SPOT} within {SPOT_REACH:g} m"] if not spots else \
        [f"{NO_SPOT} has room ({', '.join(f'{name}: {problems[name]}' for name in spots)})"]
    without = "; ".join(no_spot + [f"{name}: {problems[name]}" for name in names if problems.get(name)])
    if CANNOT_CHECK in problems.get(nearest, "") and len(set(problems.values())) == 1:
        return StationChoice(nearest, stations[nearest], f"nearest, room not checked ({problems[nearest]})",
                             checked=True, room=False)
    chosen = next((name for name in names if not problems.get(name)), None)
    if chosen is None:
        return StationChoice(nearest, stations[nearest], f"{NO_ROOM} ({nearest}: {problems[nearest]})", checked=True,
                             room=False, detail=without)
    passed = "; ".join(no_spot + [f"{name}: {problems[name]}" for name in names[:names.index(chosen)]])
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


# --- --- --- --- --- FREE SPOTS --- --- --- --- ---

def free_spots(snapshot: Scene, serial: str, target: tuple[float, float, float],
               joints: Mapping[str, float] | None) -> dict[str, Station]:
    """The free spots nearest to `target` on the floor as it stands now, the nearest first (`nearest_spots`).

    A spot is a guess from the floor map: confirm it with `room_problems` before taking it.
    ! Blocking: run it on a worker.

    Args:
        snapshot: The scene as it is now; other robots count where they stand.
        serial: The robot.
        target: (x, y, yaw) where the action's drive with the bar goes.
        joints: The loading posture, joint name -> radians; None: the arms as they are.

    Returns:
        dict[str, Station]: "free spot 1", ... -> (x, y, yaw); {} too for a robot that cannot be checked.
    """
    own = robot_id(serial)
    if clearance_problem(snapshot.robots.get(own)):
        return {}
    low = (target[0] - SPOT_REACH, target[1] - SPOT_REACH)
    cells = 2 * round(SPOT_REACH / SPOT_CELL) + 1
    world = BaseCollisionWorld()
    try:
        world.sync(turning_scene(snapshot, own, joints))
        heights = world.floor_heights(own, low, SPOT_CELL, (cells, cells), FLOOR_BOTTOM)
        shape, _ = world.robot_heights(own, SPOT_CELL, FLOOR_BOTTOM)
    finally:
        world.close()
    turning, half_width = robot_radii(np.isfinite(shape), SPOT_CELL)
    found = nearest_spots(clearance_map(np.isfinite(heights), SPOT_CELL), low, target,
                          half_width + BASE_DRIVE.plan, turning + sweep_margin(WiggleSettings()), SPOT_CELL)
    return {f"free spot {index + 1}": spot for index, spot in enumerate(found)}


def robot_radii(shape: np.ndarray, cell: float) -> tuple[float, float]:
    """How far a robot reaches from base_footprint, and to its sides: the radius it sweeps turning, and its half width.

    Args:
        shape: Where the robot is, seen from above at yaw 0: a square grid of odd size, base_footprint its centre
            cell, x along the first axis (`BaseCollisionWorld.robot_heights`).
        cell: Cell size, metres.

    Returns:
        tuple[float, float]: Both a cell more than the farthest cell's centre: the robot may fill that cell.
    """
    along, across = np.nonzero(shape)
    centre = shape.shape[0] // 2
    return (float(np.hypot(along - centre, across - centre).max() + 1) * cell,
            float(np.abs(across - centre).max() + 1) * cell)


def clearance_map(occupied: np.ndarray, cell: float) -> np.ndarray:
    """How far each floor cell is, at least, from the nearest occupied cell or the map's edge, metres; 0 where occupied.

    Half a cell's diagonal less than from centre to centre: a thing may lie anywhere in its cell.
    """
    walled = np.pad(occupied, 1, constant_values=True)
    return np.maximum(distance_transform_edt(~walled)[1:-1, 1:-1] * cell - cell * math.sqrt(0.5), 0.0)


def flood(clearance: np.ndarray, start: tuple[int, int], passing: float, cell: float) -> tuple[np.ndarray, np.ndarray]:
    """How far each cell is from `start` along a way the robot fits through, and each cell's cell before on that way.

    The way goes through cells with `passing` clearance (`_ways`). A start in a tighter place first goes to the
    nearest such cell through free cells: the way out of there, whose length counts.

    Args:
        clearance: `clearance_map`'s.
        start: The cell the flood starts at; free.
        passing: The clearance a cell needs for the robot to drive through it, metres.
        cell: Cell size, metres.

    Returns:
        tuple[np.ndarray, np.ndarray]: The distances, metres, of the map's shape (inf where the flood does not come);
        and the flat index of the cell before, negative where the way starts and where the flood does not come.
    """
    wide = clearance >= passing
    first, out = int(np.ravel_multi_index(start, clearance.shape)), 0.0
    if not wide[start]:
        leaving = np.where(wide.ravel(), dijkstra(_ways(clearance > 0, cell), indices=first), np.inf)
        first = int(np.argmin(leaving))
        out = float(leaving[first])
    distance, before = dijkstra(_ways(wide, cell), indices=first, return_predecessors=True)
    return (distance + out).reshape(clearance.shape), before.reshape(clearance.shape)


def _ways(open_cells: np.ndarray, cell: float) -> csr_matrix:
    """The steps between neighbouring open cells and their lengths, metres, as a graph over the map's cells.

    Straight or diagonal; a diagonal step needs both cells beside it open too, so no way slips through a thin wall.
    """
    index = np.arange(open_cells.size).reshape(open_cells.shape)
    nx, ny = open_cells.shape
    froms, tos, lengths = [], [], []
    for dx, dy in ((1, 0), (0, 1), (1, 1), (1, -1)):
        # * Each pair of neighbours `a` and `b` = `a` + (dx, dy), as two views of the map.
        a = (slice(0, nx - dx), slice(max(0, -dy), ny - max(0, dy)))
        b = (slice(dx, nx), slice(max(0, dy), ny - max(0, -dy)))
        joined = open_cells[a] & open_cells[b]
        if dx and dy:
            joined &= open_cells[b[0], a[1]] & open_cells[a[0], b[1]]
        froms.append(index[a][joined])
        tos.append(index[b][joined])
        lengths.append(np.full(int(joined.sum()), cell * math.hypot(dx, dy)))
    graph = coo_matrix((np.concatenate(lengths), (np.concatenate(froms), np.concatenate(tos))),
                       shape=(open_cells.size, open_cells.size))
    return (graph + graph.T).tocsr()


def nearest_spots(clearance: np.ndarray, low: tuple[float, float], target: tuple[float, float, float],
                  passing: float, turning: float, cell: float) -> list[Station]:
    """The free spots nearest to `target` along a way the robot fits through (`flood`), the nearest first.

    A spot has `turning` clearance and lies SPOT_MIN_DISTANCE or more from the target along that way: the roomiest
    place up to SPOT_FURTHER further than the first such one. It faces back along the way.
    Up to SPOT_TRIES, each SPOT_APART or more from the ones before. A target in an occupied cell
    counts as the nearest free cell.

    Args:
        clearance: `clearance_map`'s.
        low: (x, y) of the centre of cell (0, 0), metres.
        target: (x, y, yaw) where the action's drive with the bar goes.
        passing: The clearance the robot needs to drive through a cell, metres.
        turning: The clearance it needs to turn on the spot, metres.
        cell: Cell size, metres.
    """
    xy = np.stack(np.meshgrid(low[0] + cell * np.arange(clearance.shape[0]),
                              low[1] + cell * np.arange(clearance.shape[1]), indexing="ij"), axis=-1)
    if not (clearance > 0).any():
        return []
    straight = np.hypot(xy[..., 0] - target[0], xy[..., 1] - target[1])
    start = np.unravel_index(np.argmin(np.where(clearance > 0, straight, np.inf)), clearance.shape)
    distance, before = flood(clearance, start, passing, cell)
    fits = (clearance >= turning) & np.isfinite(distance) & (distance >= SPOT_MIN_DISTANCE)
    order = np.flatnonzero(fits)[np.argsort(distance[fits], kind="stable")]
    found: list[Station] = []
    while order.size and len(found) < SPOT_TRIES:
        # * Not the first place with room, which is tight: the roomiest up to SPOT_FURTHER further along the way.
        near = order[distance.ravel()[order] <= distance.ravel()[order[0]] + SPOT_FURTHER]
        at = np.unravel_index(near[np.argmax(clearance.ravel()[near])], clearance.shape)
        # * Back along the way to the target, SPOT_FACES metres: where the spot faces.
        ahead = at
        while before[ahead] >= 0 and distance[at] - distance[ahead] < SPOT_FACES:
            ahead = np.unravel_index(before[ahead], clearance.shape)
        x, y = xy[at]
        found.append((float(x), float(y), float(math.atan2(xy[ahead][1] - y, xy[ahead][0] - x))))
        cells = np.unravel_index(order, clearance.shape)
        order = order[np.hypot(xy[cells][:, 0] - x, xy[cells][:, 1] - y) >= SPOT_APART]
    return found
