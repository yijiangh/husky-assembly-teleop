"""
What the process plugin offers others: its selected movement (`Selection`), read through `ProcessContract`.

It also says whether the process's obstacles from Rhino count in collision checks (`obstacles_collide`), and whether
the transfer workaround is on (`transfer_as_free`), and where the build stands (`placement`: one rigid move of the
build, obstacles included; the floor stays, robot bases stay on it). Others may show each action's mark in its row
(`request_marks`), an action's later movements with joints found live (`request_carry`, a `Carry`), and an action's
load and transfer with its bar's saved carry (`request_saved_carry`).
An action's base offset (Save base; the run keeps it, `RunSettings.base_offsets`) moves a drive to its start from
Rhino's base (`drive_target`). An action's own loading station (a `StationPick`: one of its robot's named stations
the operator or the guide picked, or where the robot stood at Save base on the guide's drive to the loading station;
the run keeps it, `RunSettings.stations`) is where its bar is loaded; without one the guide chooses.

Users type `ctx.require("process")` with it: `process: ProcessContract = ctx.require("process")`. The process, its
actions and movements are the core's types (`scaffolding_assembly_core.process`).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping, NamedTuple, Protocol, Sequence

from scaffolding_assembly_core.geometry import Pose
from scaffolding_assembly_core.ids import IdMap
from scaffolding_assembly_core.process import Action, Movement, Process


#: An action's mark in the panel's action list (`ProcessContract.request_marks`): pending, done, or done with its end
#: assumed (its robot was not live).
MARK_PENDING, MARK_DONE, MARK_ASSUMED = "pending", "done", "assumed"


@dataclass(frozen=True)
class Carry:
    """Joints found live for one robot of an action: from `movement_id`'s end on, the panel draws `robot` at `joints`.

    Every later movement of the action shows them too, on `base` when given, as the old monitor carried a solved goal
    forward. Only the drawing: plans, runs and records never read it.

    Attributes:
        action_id: The action.
        movement_id: The movement whose end the joints are, e.g. a transfer after Live IK or a plan.
        robot: The process robot id, e.g. "robots/cindy".
        joints: Joint name -> value, radians.
        source: Where they came from, for the panel: "live IK" or "plan".
        base: The live base they were found at, drawn in place of the authored one; None keeps the authored base.
    """

    action_id: str
    movement_id: str
    robot: str
    joints: Mapping[str, float]
    source: str = "live IK"
    base: Pose | None = None


@dataclass(frozen=True)
class Selection:
    """The process plugin's selected movement, as other plugins read it; replaced whenever any field changes, never edited.

    The run (assembly_run) follows it: a movement the operator selects in the panel becomes the run's current one,
    except while movement_exec has a robot's lease for a step.

    Attributes:
        process: The loaded process, placed (`ProcessContract.placement`); `process.folder` is where it was read
            from (the converted copy of an old export).
        index: Position of the selected movement in the authored `process.movements()`, from 0.
        action: The action as the panel shows it: with the transfer workaround, a jointing action's movements in run
            order (`steps.as_run`). Its `robot` is "" for a `bar_placing` action.
        movement: The selected movement as shown, with its authored id: with the workaround, the transfer is the
            transit, from the action's start with empty tools.
        ids: Process id -> live scene id ("bars/B1" -> "process/bars/B1", planned robot -> real robot), or None
            until the movement's scene bodies are put.
        process_ids: Live scene id -> process id, or None likewise.
    """

    process: Process
    index: int
    action: Action
    movement: Movement
    ids: IdMap | None = None
    process_ids: IdMap | None = None


#: An action's base offset from Rhino's: (forward mm, left mm, turn degrees), in the frame of Rhino's base as placed.
BaseOffset = tuple[float, float, float]


def offset_of(rhino: tuple[float, float, float], base: tuple[float, float, float]) -> BaseOffset:
    """A base's offset from Rhino's, both (x, y, yaw) on the floor in metres and radians."""
    x, y, yaw = rhino
    dx, dy = base[0] - x, base[1] - y
    turn = (base[2] - yaw + math.pi) % (2 * math.pi) - math.pi
    return ((dx * math.cos(yaw) + dy * math.sin(yaw)) * 1e3, (-dx * math.sin(yaw) + dy * math.cos(yaw)) * 1e3,
            math.degrees(turn))


def offset_target(rhino: tuple[float, float, float], offset: BaseOffset) -> tuple[float, float, float]:
    """Rhino's base moved by an offset (`offset_of`'s inverse): (x, y, yaw), metres and radians."""
    x, y, yaw = rhino
    forward, left = offset[0] / 1e3, offset[1] / 1e3
    return (x + forward * math.cos(yaw) - left * math.sin(yaw), y + forward * math.sin(yaw) + left * math.cos(yaw),
            yaw + math.radians(offset[2]))


def offset_text(offset: BaseOffset) -> str:
    """An offset for people, e.g. "69 mm forward, 6 mm right, -0.4° from Rhino's"."""
    forward, left, turn = offset
    return (f"{abs(forward):.0f} mm {'forward' if forward >= 0 else 'back'}, "
            f"{abs(left):.0f} mm {'left' if left >= 0 else 'right'}, {turn:+.1f}° from Rhino's")


def offset_drive(offsets: Mapping[str, BaseOffset], action_id: str,
                 rhino: tuple[float, float, float]) -> tuple[tuple[float, float, float], str]:
    """The rule of `ProcessContract.drive_target`: Rhino's base moved by the action's offset, else Rhino's."""
    offset = offsets.get(action_id)
    return (offset_target(rhino, offset), f"base offset ({offset_text(offset)})") if offset is not None \
        else (rhino, "Rhino's base")


#: A loading station: (x m, y m, yaw radians) of the robot's base in the lab frame.
Station = tuple[float, float, float]
#: Who picked an action's station (`StationPick.by`): the operator, by name or where the robot stood; the guide's
#: own choices start with GUIDE and go on with why, e.g. "guide: nearest with room".
OPERATOR, SAVED_HERE, GUIDE = "operator", "operator, saved here", "guide"


class StationPick(NamedTuple):
    """An action's own loading station, and who picked it; as the run keeps it after the action's id.

    Attributes:
        x: Of the robot's base in the lab frame, metres.
        y: Likewise.
        yaw: Its heading, radians.
        name: The lab file's name of the station it was picked as, e.g. "S6"; "" for a spot not in the lab file.
        by: Who picked it: OPERATOR, SAVED_HERE, or GUIDE and why.
    """

    x: float
    y: float
    yaw: float
    name: str = ""
    by: str = SAVED_HERE

    @property
    def pose(self) -> Station:
        """Station: Where the base stands."""
        return self.x, self.y, self.yaw

    @property
    def by_guide(self) -> bool:
        """bool: Whether the guide chose it, not the operator."""
        return self.by.startswith(GUIDE)


def pick_text(action_id: str, pick: StationPick) -> str:
    """A pick for people, e.g. "station S6 (0.10, 0.70, -110°) · operator".

    One without a name reads "station of B35_J (...) · operator, saved here".
    """
    return f"station {pick.name or f'of {action_id}'} {station_text(pick.pose)} · {pick.by}"


#: A station lies within this of the lab's origin along x and y, metres.
STATION_RANGE = 100.0


def station_problem(station: Station) -> str:
    """What is wrong with a loading station, as "must be ..., not ..."; "" when it is one."""
    x, y, yaw = station[:3]
    if all(map(math.isfinite, (x, y, yaw))) and max(abs(x), abs(y)) <= STATION_RANGE and abs(yaw) <= math.pi:
        return ""
    return (f"must be within {STATION_RANGE:g} m of the lab's origin with a yaw of -π to π radians, not "
            f"x {x:g} m, y {y:g} m, yaw {yaw:g} rad")


def station_text(station: Station) -> str:
    """A station for people, e.g. "(2.45, -3.40, 165°)": x and y in metres, the yaw in degrees."""
    return f"({station[0]:.2f}, {station[1]:.2f}, {math.degrees(station[2]):.0f}°)"


#: The Drive folder of the Rhino files, and the one drawn as the room of the as-built page unless another is chosen.
RHINO_FOLDER = "assembly - demo"
DEFAULT_RHINO_FILE = "261019_2ModulesDemo.3dm"


class ProcessContract(Protocol):
    """What the process plugin offers other plugins: type `ctx.require("process")` as this."""

    @property
    def selection(self) -> Selection | None:
        """Selection | None: The selected movement, or None while no process with movements is loaded."""

    @property
    def rhino_file(self) -> Path | None:
        """Path | None: The Rhino file chosen as the as-built page's room, or None for no room."""

    @property
    def scene_shows(self) -> tuple[str, str] | None:
        """(action id, movement id) whose process bodies this tick's scene snapshot holds; None for none yet.

        The plugin puts the selected movement's bodies (its built bars, held bars, allowed contacts) in the live scene;
        the snapshot planners read is taken before any plugin runs, so after a new selection this names the old
        movement, then None for a tick, then the new one. ! Plan a process movement only once this names it.
        """

    @property
    def authored(self) -> Process | None:
        """Process | None: The loaded process as authored, before its placement; the same object until another loads.

        A new placement makes a new `selection.process` but keeps this one: it tells a re-placed process from another.
        """

    @property
    def placement(self) -> Pose:
        """Pose: Where the build stands: its authored world frame in the world (identity: as authored).

        Bars, connector halves, obstacles and arm targets move by it; robot bases too, projected onto the floor
        plane; the floor ("ground/…") stays. The run keeps it (`RunSettings.placement`).
        """

    @property
    def grasp_offsets(self) -> Mapping[str, tuple[float, float]]:
        """dict: Hold action -> (slide mm, roll degrees): each support grasp moved along and about its bar.

        The served process has the hold's flange targets moved by it, from its approach to its release's retreat
        (`plugins/process/grasp_offset.py`). The run keeps them (`RunSettings.grasp_offsets`).
        """

    @property
    def obstacles_collide(self) -> bool:
        """bool: Whether the process's obstacles (Rhino's "obstacles/<name>") count in collision checks.

        False: they are drawn see-through or hidden (the panel's "Rhino obstacles" list).
        """

    @property
    def transfer_as_free(self) -> bool:
        """bool: The transfer workaround, the panel's "Transfer workaround" box: on at start, for this session only.

        On: a jointing action's transfer runs as a free move with empty tools to the insert start, where the operator
        places the bar.
        """

    def request_select(self, index: int) -> None:
        """Select a movement by index into the authored `process.movements()`, clamped; ignored with no process loaded.

        A movement the panel does not list (the workaround's travel to load) selects its action's first one listed.

        ! Main thread only.
        """

    def request_placement(self, placement: Pose) -> None:
        """Place the build at `placement`, as a run asks when it opens: the selected movement stays selected.

        Never refused for done marks (the panel's own Apply is); refused while a step runs. ! Main thread only.
        """

    def request_grasp_offsets(self, offsets: Mapping[str, tuple[float, float]]) -> None:
        """Move the holds' grasps as a run asks when it opens, replacing those before; refused while a step runs.

        ! Main thread only.
        """

    def request_marks(self, marks: Mapping[str, str]) -> None:
        """Show each action's mark in its row of the action list: action id -> MARK_PENDING, MARK_DONE or MARK_ASSUMED.

        Replaces the marks given before; a new process starts without any. ! Main thread only.
        """

    def request_carry(self, carry: Carry | None) -> None:
        """Draw an action's later movements with joints found live (`Carry`); None draws them as authored again.

        Replaces the carry given before; a new process starts without one. A carry for the selected movement turns
        the panel to its target, so the goal found shows at once. ! Main thread only.
        """

    def request_saved_carry(self, action_id: str, carries: Sequence[Carry]) -> None:
        """Draw an action's movements with its bar's saved carry: each `Carry` as `request_carry`'s, in order.

        Replaces what was given for the action before; () draws it as authored again. Drawn under the carry of
        `request_carry`, and not while the transfer workaround is on; a new process starts without any.
        ! Main thread only.
        """

    def request_show(self, at_target: bool) -> None:
        """Draw the selected movement, and every one selected later, at its target or at its start.

        The drawing only, as the panel's Show buttons do; the operator can change it again. ! Main thread only.
        """

    @property
    def base_offsets(self) -> Mapping[str, BaseOffset]:
        """dict: Action -> its base offset from Rhino's: where a drive to its start goes (`drive_target`).

        The run keeps them (`RunSettings.base_offsets`); Save base sets one, the panel's Reset base removes it.
        """

    def request_base_offsets(self, offsets: Mapping[str, BaseOffset]) -> None:
        """Use these base offsets, the run's: refused while a step runs. ! Main thread only."""

    def request_save_base(self, action_id: str, serial: str) -> tuple[str, dict]:
        """Keep a robot's live base as an action's base offset from Rhino's, replacing the one there was.

        ! Main thread only. Refused while a step runs, for an action without a base at its start, and for a robot
        not live. The process folder is not written: the run keeps the offset.

        Args:
            action_id: The action.
            serial: The robot, which must be live.

        Returns:
            tuple: What was kept, or why nothing was ("not saved: ..."; logged too), and the record for the run (the
            action, robot, offset, live base and arm joints; empty when nothing was kept).
        """

    @property
    def stations(self) -> Mapping[str, StationPick]:
        """dict: Action -> its own loading station in the lab frame, and who picked it: where its bar is loaded.

        For an action without one the guide chooses among its robot's stations from the lab file. The build's
        placement does not move a station. The run keeps them (`RunSettings.stations`); the guide's Station row and
        Save base on its drive to the loading station set one, as the guide does with its own choice once that drive
        is sent; the panel's Reset station removes it.
        """

    def request_stations(self, stations: Mapping[str, Sequence]) -> None:
        """Use these loading stations (each a `StationPick`'s fields), the run's: refused while a step runs.

        ! Main thread only.
        """

    def request_set_station(self, action_id: str, pick: StationPick) -> str:
        """Make `pick` an action's own loading station, replacing the one there was.

        ! Main thread only. Refused while a step runs and for a pose that is no station (`station_problem`).

        Returns:
            str: What was kept, or why nothing was ("not set: ...").
        """

    def request_save_station(self, action_id: str, serial: str) -> tuple[str, dict]:
        """Keep a robot's live base as an action's own loading station, replacing the one there was.

        ! Main thread only. Refused while a step runs and for a robot not live. Whether the action loads its bar at
        a station at all is the caller's to know. The process folder is not written: the run keeps the station.

        Args:
            action_id: The action.
            serial: The robot, which must be live.

        Returns:
            tuple: What was kept, or why nothing was ("not saved: ..."; logged too), and the record for the run (the
            action, robot, station, live base and arm joints; empty when nothing was kept).
        """

    @property
    def open_stations(self) -> Mapping[str, StationPick]:
        """dict: Action -> the station the guide would load its bar at now, for an action with none of its own.

        The guide's choice while it is still open (`request_open_station`): not kept by the run, it may change with
        the scene. Others read `stations` first.
        """

    def request_open_station(self, action_id: str, pick: StationPick | None) -> None:
        """Say which station the guide would choose for an action now; None: no longer. ! Main thread only."""

    def request_reset_station(self, action_id: str) -> str:
        """Drop an action's own loading station: the guide chooses among its robot's from the lab file again.

        ! Main thread only. Refused while a step runs and for an action without one.

        Returns:
            str: What was done, or why nothing was ("not reset: ...").
        """

    def drive_target(self, action_id: str, rhino: tuple[float, float, float]) -> tuple[tuple[float, float, float], str]:
        """Where a drive to an action's start goes: Rhino's base moved by the action's base offset, else Rhino's.

        Args:
            action_id: The action.
            rhino: Rhino's (x, y, yaw) for its start, placed.

        Returns:
            tuple: (x, y, yaw), and a few words saying which, e.g. "Rhino's base".
        """
