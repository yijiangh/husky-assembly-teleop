"""
Clearances: while a task drives a robot, stop it once it comes too close to anything in the scene.

Optional, like freezes. Whoever puts bodies into the scene (obstacles, process, tracked objects) need not know.

- ! A clearance is always below the margin its move was planned with (`MoveKind`): arm plans keep 1 cm (5 cm from the
  floor) and stop at 5 mm, base plans keep 10 cm and stop at 5 cm. Parts a plan keeps closer (`ClosePart`) stop at
  half of that, each pair on its own (`Clearance.pair_margins`, `MoveKind.pair_stops`); everything else keeps the
  usual stop. A warning says so (`close_note`).
- ! A pair whose ids name nothing in the scene keeps the usual stop: the clearance logs it (`unmatched_pairs`).
- ! A pair's own stop holds for those parts wherever they are during the motion: a key naming another robot covers
  its links and tools even if it moves, and no planner's stale check looks at other robots moving.

- Checked against the whole tick snapshot, other robots included; allowed contacts (`Body.touches`, what a robot
  holds) are skipped.
- ! Other robots must be measured too, except those in `Clearance.unknown_robots` (unknown when it was committed,
  checked as their stand-ins, `stand_ins.py`): any other robot not measured trips it, and refuses it at the start.
  While it runs, one that stood still when its joints fell silent may stay so for a while (`silent_standing`).
- ! What cannot be checked counts as too close: a lost base pose, or a robot the mirror cannot place. Only arms named
  in `Clearance.unknown_arms` may be unknown (manual moves): they are checked where last seen, or stowed. A robot
  that cannot be checked when a clearance starts refuses it (`ClearanceRefused`), so nothing is sent.
- A robot is also checked against itself, within SELF_DISTANCE: links, tools and what it holds; pairs that touch by
  design (joined links, the SRDF's, a tool's flange links) are left out (`BaseCollisionWorld.self_hit`). Not for a
  base driven with its arms still (`check_self` False): nothing moves against the rest of the robot then.
- One worker thread checks one snapshot at a time, a tick or two behind the robot. Not an emergency stop.
- On a trip, `PluginContext.clearance` soft stops the robot (Resume needed) and cancels the task. The monitor keeps
  the last TRIPS_KEPT trips with what came too close (`ClearanceTrip`), for the collisions plugin.
- A watch (`ClearanceWatch`, `PluginContext.watch_clearance`) is checked the same way, every WATCH_EVERY, and only
  reports: e.g. to show before a press that a drive would start too close.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass, field, replace
from typing import Any, Collection, Hashable, Iterable, Literal, Mapping, Sequence

from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.robot import RobotObject
from scaffolding_assembly_core.scene import Scene

from ..robot_interface.arm import STANDING_STATE_MAX_AGE, STILL_AFTER, ArmState
from ..robot_interface.mocap_state import pose_lost
from ..robot_interface.soft_stop import MotionRefused
from .base_collision import BaseCollisionWorld, names_part
from .collision_hit import CollisionHit
from .measured import WorldState
from .stand_ins import unknown_parts, unknown_robots, with_stand_ins

#: Distance, metres, below which a base drive's clearance trips (D-pads, planned paths): the default.
STOP_DISTANCE = 0.05
#: Distance a base plan keeps where it can (the base planner's Margin at start), metres: more than STOP_DISTANCE.
BASE_PLAN_DISTANCE = 0.1
#: Distance kept while an arm moves (jogs, planned paths), metres: tight, so it can still reach close to things.
ARM_STOP_DISTANCE = 0.005
#: Distance an arm plan keeps where it can (`plugins/arm_planner/planner.py`), metres: more than ARM_STOP_DISTANCE,
#: so the arm following its path a little off does not trip it.
PLAN_DISTANCE = 0.01
#: Distance an arm plan keeps from the lab floor where it can, metres: more than PLAN_DISTANCE, so transits stay well
#: above it. Plan only: the clearance stays ARM_STOP_DISTANCE.
FLOOR_PLAN_DISTANCE = 0.05
#: How many trips the monitor keeps.
TRIPS_KEPT = 10
#: A robot keeps this far from itself (links, tools, what it holds), metres; the SRDF's and tools' allowed pairs aside.
SELF_DISTANCE = ARM_STOP_DISTANCE
#: For `unknown_arms`: every arm of the robot.
ALL_ARMS = "all"
#: Seconds between checks of the watches (`ClearanceWatch`).
WATCH_EVERY = 0.5


@dataclass(frozen=True)
class ClosePart:
    """Parts a plan keeps closer than its usual margin, so their clearance is smaller too (`MoveKind.pair_stops`).

    Attributes:
        ids: Two ids, a pair of parts (an arm plan's); or one, that object against anything of the robot (a base
            plan's). Link, tool, body or robot ids, a robot id standing for all its links and tools.
        kept: What the plan keeps between them, metres; 0 is contact only.
        words: The parts in words, for the texts, e.g. "left_ur_arm_wrist_1_link and the left_ur_arm tool".
        contact_only: A tool and a link of its own arm: the clearance checks them for contact only, whatever is kept
            (`arm_prefix`).
    """

    ids: frozenset[str]
    kept: float
    words: str
    contact_only: bool = False


@dataclass(frozen=True)
class MoveKind:
    """What a kind of move keeps: the margin its plans keep where they can, and the clearance below it.

    Attributes:
        name: "arm" or "base", for the texts.
        plan: The margin its plans keep where they can, metres.
        stop: The clearance it keeps, metres; below `plan`, so following a path a little off does not trip it.
    """

    name: str
    plan: float
    stop: float

    def stop_for(self, plan_margin: float | None = None) -> float:
        """The clearance for a plan, or a part of it, keeping `plan_margin`: half of it below `plan`, else `stop`.

        None, a move not planned (D-pad, jog), keeps `stop`.
        """
        if plan_margin is None or plan_margin >= self.plan:
            return self.stop
        return min(self.stop, plan_margin / 2)

    def pair_stops(self, plan_margin: float | None, close: Sequence[ClosePart] = ()) -> dict[frozenset[str], float]:
        """The parts in `close` whose clearance is below the rest's (`stop_for(plan_margin)`), with their own.

        Args:
            plan_margin: What the plan keeps from everything else, metres; None: not planned.
            close: The parts it keeps closer.

        Returns:
            dict[frozenset[str], float]: `ClosePart.ids` -> its clearance, metres: for `Clearance.pair_margins`.
        """
        usual = self.stop_for(plan_margin)
        stops = {part.ids: 0.0 if part.contact_only else self.stop_for(part.kept) for part in close}
        return {ids: stop for ids, stop in stops.items() if stop < usual}

    def close_note(self, plan_margin: float | None, close: Sequence[ClosePart] = ()) -> str:
        """Why the clearance is below `stop` for a plan this close, all of it or some parts (`close`); "" if not.

        For an amber warning: names the closest part with a smaller clearance, and what everything else keeps.
        """
        notes, usual = [], self.stop_for(plan_margin)
        if plan_margin is not None and plan_margin <= 0:
            notes.append(f"the plan is only checked free of contact (usual {cm_text(self.plan)}), so its clearance "
                         f"trips on contact only, not at {cm_text(self.stop)}")
        elif plan_margin is not None and plan_margin < self.plan:
            notes.append(f"the plan comes within {cm_text(plan_margin)} of something (usual {cm_text(self.plan)}), "
                         f"so its clearance is {cm_text(usual)}, not {cm_text(self.stop)}")
        stops = self.pair_stops(plan_margin, close)
        # * A part whose clearance really is smaller first: a tool against its own arm is checked on contact anyway.
        smaller = sorted((part for part in close if part.ids in stops),
                         key=lambda part: (part.contact_only, stops[part.ids], part.kept))
        if smaller:
            first, more = smaller[0], len(smaller) - 1
            also = f" (and {more} more with {'its' if more == 1 else 'their'} own)" if more else ""
            if first.contact_only:
                keeps = (f"keeps only {cm_text(first.kept)} between {first.words}, a tool and its own arm, which the "
                         f"clearance checks for contact only")
            elif first.kept <= 0:
                keeps = (f"only keeps free of contact between {first.words}, so its clearance trips there on contact "
                         f"only")
            else:
                keeps = (f"keeps only {cm_text(first.kept)} between {first.words}, so its clearance there is "
                         f"{cm_text(stops[first.ids])}")
            notes.append(f"the plan {keeps}{also}; everything else keeps the usual {cm_text(usual)}")
        return "; ".join(notes)


def cm_text(metres: float) -> str:
    """A distance for the texts, in cm, to 0.1 mm or finer, e.g. "0.5 cm", "0.025 cm"."""
    return f"{round(metres * 100, 3):g} cm"


#: An arm move: plans keep PLAN_DISTANCE, the clearance ARM_STOP_DISTANCE.
ARM_MOVE = MoveKind("arm", PLAN_DISTANCE, ARM_STOP_DISTANCE)
#: A base drive: plans keep BASE_PLAN_DISTANCE, the clearance STOP_DISTANCE; the arms stand still.
BASE_DRIVE = MoveKind("base", BASE_PLAN_DISTANCE, STOP_DISTANCE)


@dataclass(eq=False)
class Clearance:
    """Robots a task keeps clear of everything, and why it tripped.

    Attributes:
        serials: The robots, by serial.
        margin: Distance below which it trips, metres.
        problem: Why it tripped, or None while it holds.
        hit: What came too close, once tripped; None while it holds, or when it could not be checked.
        unknown_arms: Arms whose joints may be unknown, checked where last seen or stowed, or ALL_ARMS; none by
            default.
            The base pose must always be known.
        unknown_robots: Other robots that may be unknown, by id: checked as their stand-ins, live once measured again.
        stand_ins: Other robots not measured when it started, and how they are checked (`StandIns.warnings`).
        refuse_first: Too close at the first check refuses it instead: no soft stop, `refused` set. ! Then send
            nothing until `checked`.
        check_self: Whether each robot is also checked against itself (SELF_DISTANCE); False for a base drive, whose
            arms stand still.
        pair_margins: Parts with their own, smaller margin, by `ClosePart.ids` (`MoveKind.pair_stops`); everything
            else keeps `margin`.
        checked: Whether a check found it clear yet.
        refused: Whether it ended at its first check, too close, without a soft stop (`refuse_first`).
    """

    serials: tuple[str, ...]
    margin: float
    problem: str | None = None
    hit: CollisionHit | None = None
    unknown_arms: Collection[str] | Literal["all"] = ()
    unknown_robots: frozenset[str] = frozenset()
    stand_ins: tuple[str, ...] = ()
    refuse_first: bool = False
    check_self: bool = True
    pair_margins: Mapping[frozenset[str], float] = field(default_factory=dict)
    checked: bool = False
    refused: bool = False


@dataclass(eq=False)
class ClearanceWatch:
    """Robots a plugin wants to know about without driving them: what each is too close to, as a clearance would see.

    Never trips: nothing is stopped or cancelled. The other robots not measured are checked as stand-ins, as at the
    start of a clearance.

    Attributes:
        serials: The robots, by serial.
        margin: Distance below which a robot counts as too close, metres.
        unknown_arms: Arms whose joints may be unknown, checked where last seen or stowed, or ALL_ARMS.
        check_self: Whether each robot is also checked against itself, as `Clearance.check_self`.
        pair_margins: Parts with their own, smaller margin, as `Clearance.pair_margins`.
        found: Per serial, what the last check found it too close to, e.g. "came within 5 cm of wall"; empty if clear.
        unchecked: Per serial, why the last check could not check it, e.g. "cannot be checked: base not measured".
        checked_at: ROS time of the last finished check, or None before the first.
    """

    serials: tuple[str, ...]
    margin: float
    unknown_arms: Collection[str] | Literal["all"] = ()
    check_self: bool = True
    pair_margins: Mapping[frozenset[str], float] = field(default_factory=dict)
    found: dict[str, str] = field(default_factory=dict)
    unchecked: dict[str, str] = field(default_factory=dict)
    checked_at: float | None = None


class ClearanceRefused(MotionRefused):
    """A clearance could not check its robot when it started (`clearance_problem`): nothing was sent."""

    label = "cannot check"


def clearance_problem(robot: RobotObject | None, assumable: frozenset[str] = frozenset()) -> str:
    """Why a clearance cannot check a robot, or "": absent, base not tracked, or joints not known it may not assume.

    Args:
        robot: The robot in the snapshot, or None if it is not there.
        assumable: Joints that may be unknown (`assumable_joints`).
    """
    if robot is None or not robot.enabled:
        return "it is not in the scene"
    parts = unknown_parts(replace(robot, unmeasured=robot.unmeasured - assumable))
    return f"{parts} not measured" if parts else ""


def others_problem(snapshot: Scene, own: Collection[str], allowed: Collection[str]) -> str:
    """Why a clearance cannot check its robots against the others: those not measured it may not stand in; or "".

    Args:
        snapshot: The tick's snapshot.
        own: Ids of the robots the clearance keeps clear.
        allowed: Ids of the other robots that may be unknown (`Clearance.unknown_robots`).
    """
    return "; ".join(f"{key.split('/', 1)[1]}: {unknown_parts(snapshot.robots[key])} not measured"
                     for key in sorted(unknown_robots(snapshot, own) - set(allowed)))


def silent_standing(world: WorldState, now: float) -> frozenset[str]:
    """Ids of the robots a running clearance may check where last seen: tracked, only their joints silent.

    Every arm was measured within STANDING_STATE_MAX_AGE and stood still then: not under a trajectory of ours, no
    slight motion for STILL_AFTER. One last seen moving is never among them.

    Args:
        world: The measured world.
        now: ROS time, seconds.
    """
    def stood(state: ArmState) -> bool:
        seen, moved = state.last_update_time, state.last_slight_motion_time
        return (seen is not None and now - seen <= STANDING_STATE_MAX_AGE and not state.is_executing
                and (moved is None or seen - moved > STILL_AFTER))

    return frozenset(robot_id(serial) for serial, robot in world.robots.items()
                     if robot.arms and all(stood(arm.state) for arm in robot.arms.values())
                     and not pose_lost(robot.base.mocap_id, robot.base.state, now))


def self_text(snapshot: Scene, pair: tuple[str, str]) -> str:
    """A pair of one robot's parts, short, e.g. "left_ur_arm_wrist_3_link with right_ur_arm tool"."""
    def short(object_id: str) -> str:
        if object_id in snapshot.bodies:
            return snapshot.label(object_id)
        kind, *_robot, name = object_id.split("/")
        return f"{name} tool" if kind == "tools" else name
    return f"{short(pair[0])} with {short(pair[1])}"


def unmatched_pairs(snapshot: Scene, pair_margins: Mapping[frozenset[str], float]) -> list[frozenset[str]]:
    """The keys of `pair_margins` naming a part not in `snapshot` (`names_part`): those keep the usual margin."""
    return [key for key in pair_margins if not all(names_part(snapshot, part) for part in key)]


def assumable_joints(joints: Iterable[str], unknown_arms: Collection[str] | Literal["all"]) -> frozenset[str]:
    """The joints among `joints` that a clearance may take at their stow pose: those of `unknown_arms`.

    Args:
        joints: A robot's movable joints, e.g. `RobotModel.movable_joints`.
        unknown_arms: Arm names (a joint "<arm>_<name>" belongs to arm "<arm>"), or ALL_ARMS for every joint.
    """
    if unknown_arms == ALL_ARMS:
        return frozenset(joints)
    return frozenset(joint for joint in joints if any(joint.startswith(f"{arm}_") for arm in unknown_arms))


@dataclass(frozen=True)
class ClearanceTrip:
    """One trip, as the monitor keeps it.

    Attributes:
        time: When it tripped, ROS time in seconds.
        serial: The robot stopped.
        task: The task cancelled, e.g. "base_exp: run path".
        problem: Why, as in `Clearance.problem`.
        hit: What came too close, with the scene as checked; None when the robot could not be checked.
    """

    time: float
    serial: str
    task: str
    problem: str
    hit: CollisionHit | None


class ClearanceChecker:
    """Checks robots against a scene snapshot on its own worker thread, one snapshot at a time."""

    def __init__(self):
        """Start idle; the worker's collision world loads on the first check."""
        self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="clearance")
        self._world = BaseCollisionWorld()
        self._pending: Future | None = None

    def check(self, snapshot: Scene,
              asked: list[tuple[Hashable, str, float, frozenset[str], frozenset[str], bool,
                                Mapping[frozenset[str], float]]]) -> bool:
        """Start checking each robot asked for, unless the last check still runs.

        Each entry: key, robot id, margin, joints and other robots that may be unknown, `check_self`, `pair_margins`.

        Returns:
            bool: Whether the check started; False while the last one runs (this snapshot is skipped).
        """
        if self._pending is not None:
            return False
        self._pending = self._executor.submit(self._check, snapshot, list(asked))
        return True

    def finished(self) -> list[tuple[Any, str, CollisionHit | None]] | None:
        """The (key, why, hit) of each robot the last check found too close, once; None while it runs or none started.

        Raises:
            Exception: Whatever the check raised.
        """
        if self._pending is None or not self._pending.done():
            return None
        done, self._pending = self._pending, None
        return done.result()

    def close(self) -> None:
        """Close the collision world and stop the worker, after the running check."""
        self._executor.submit(self._world.close)
        self._executor.shutdown(wait=True)

    def _check(self, snapshot: Scene, asked: list[tuple[Hashable, str, float, frozenset[str], frozenset[str], bool,
                                                        Mapping[frozenset[str], float]]]
               ) -> list[tuple[Any, str, CollisionHit | None]]:
        """Sync the world to `snapshot` and say why each robot that is too close, or cannot be checked, is. Worker."""
        found, checked = [], []
        for key, own, margin, assumable, allowed, check_self, pair_margins in asked:
            problem = clearance_problem(snapshot.robots.get(own), assumable) or others_problem(snapshot, {own}, allowed)
            if problem:
                found.append((key, f"cannot be checked: {problem}", None))
            else:
                checked.append((key, own, margin, check_self, pair_margins))
        # * The unknown joints left may be: take them as known, where the kinematics has them (last seen, or stowed).
        #   A strict clearance on the same robot failed above already.
        lenient = {own for _key, own, *_rest in checked if snapshot.robots.get(own) is not None
                   and snapshot.robots[own].unmeasured}
        if lenient:
            snapshot = replace(snapshot, robots={object_id: replace(robot, unmeasured=frozenset())
                                                 if object_id in lenient else robot
                                                 for object_id, robot in snapshot.robots.items()})
        snapshot = with_stand_ins(snapshot, {own for _key, own, *_rest in checked}).scene
        self._world.sync(snapshot)
        for key, own, margin, check_self, pair_margins in checked:
            # * Itself only within SELF_DISTANCE: links of one robot sit close by design.
            self_margin = min(margin, SELF_DISTANCE)
            try:
                hit = self._world.collision_hit(own, margin, "clearance", pair_margins=pair_margins)
                itself = (None if hit is not None or not check_self
                          else self._world.self_hit(own, self_margin, "clearance", pair_margins))
            except (ValueError, KeyError, OSError, ET.ParseError) as error:
                found.append((key, f"cannot be checked: {error}", None))
                continue
            if hit is not None:
                found.append((key, f"came within {hit.margin * 100:g} cm of {snapshot.label(hit.pairs[0][1])}", hit))
                continue
            hit = itself
            if hit is not None:
                why = f"came within {hit.margin * 100:g} cm of itself: {self_text(snapshot, hit.pairs[0])}"
                found.append((key, why, hit))
        return found
