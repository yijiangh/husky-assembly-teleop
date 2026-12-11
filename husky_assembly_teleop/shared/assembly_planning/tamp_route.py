"""
Plan one process movement on the real robots: tamp's dual-arm planners, or one arm's search or line, by its routine.

The movement is classified, its planning scene made from the snapshot with the contacts of its end allowed, the goal
solved at the live base, and every searched path checked between its waypoints. `check_goal` only solves the goal.

- ! Worker thread only, on the thread that created the mirror; the mirror plans for the movement's robot.
- ! tamp and compas_fab borrow the mirror (`lend`) and leave it anywhere: it is synced again after each borrow, after
  IK, and before every check.
- `abort` ends tamp's searches within one collision check, in the steps after a found path too (tamp's `cancel.py`);
  everything else stops before its next try. A cancelled plan fails with "cancelled", never solved.
- Any error gives a failed result with its text: a path is never accepted unchecked.
- The searches, checks and results are `route_search.RouteSearch`'s; this module picks them by routine.
"""

from __future__ import annotations

import math
import os
import threading
import time
from dataclasses import replace
from pathlib import Path
from typing import TYPE_CHECKING, Callable, Mapping, Sequence

import numpy as np
from husky_assembly_tamp.motion_planner.api import (_arm_joint_names, plan_constrained_dual_arm,
                                                    plan_constrained_dual_arm_linear, plan_dual_arm_linear_independent)
from husky_assembly_tamp.motion_planner.floor import FLOOR as TAMP_FLOOR

from scaffolding_assembly_core.geometry import Pose
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.mirrors.compas import frame_from_pose
from scaffolding_assembly_core.mirrors.compas_fab import CompasFabMirror
from scaffolding_assembly_core.process.solutions import MovementResult
from scaffolding_assembly_core.scene import Scene

from ...world.clearance import FLOOR_PLAN_DISTANCE
from ...world.kinematics import stow_joints
from ...world.lab import is_floor
from ..planner.plan_margins import ARM_PLAN_MARGINS, MarginRule, PlanMargins, mirror_parts, tool_arms
from .process_steps import LoadedProcess, Step
from .carry_plan import SavedCarry, read_carry, roadmap_folder, station_in
from .collision import collisions, world_frame_fk
from .ik import solve_ik
from .joints import arm_joint_names, turn_limits, unwrap_to_nearest
from .movement import ArmPart, GoalSource, MovementSpec, Routine, classify
from .route_result import GoalCheck, RouteResult, aims_at_line, line_goal, pose_error
from .route_search import ATTEMPTS, FreeSearch, Refused, RouteSearch, pairs_text
from .scene_for import scene_for
from .search_tree import SearchTree
from .single_arm import plan_linear

if TYPE_CHECKING:
    from ...config import RobotConfig

#: The found bar path's corners rounded in pose space, as the saved carries' are (tamp's 300 mm radius, 60 mm
#: straightness), so the arms run through them instead of stopping at each. Most paths take one re-solve (5-15 s); one
#: that needs more than `max_rounds` comes back unrounded.
ROUND_CORNERS = {"max_rounds": 6}
#: tamp's search with the bar held: the bar's step (m, rad), seconds per try, and the largest joint step, degrees,
#: between the points its finished path is checked at between its waypoints; try k is seeded SEED_STEP * k.
HELD = {"stage": 3, "position_res": 0.01, "rotation_res": 0.025, "max_time": 120.0, "derive_start": False,
        "round_corners": ROUND_CORNERS, "dense_check_step_deg": 0.1}
SEED_STEP = 9973
#: What a searched held transfer keeps from everything, as an arm plan does (ARM_PLAN_MARGINS): the floor is the
#: lab's and the slab tamp plans with under the robot.
HELD_PLAN_MARGINS = replace(ARM_PLAN_MARGINS, rules=(
    MarginRule("the floor", lambda part: is_floor(part) or part == TAMP_FLOOR, FLOOR_PLAN_DISTANCE),))
#: What a tool keeps from the links of its own arm on a searched held transfer, metres (`Route.held_margins`), and
#: how a found path's line says it.
OWN_ARM_MARGIN = 0.0005
OWN_ARM_NOTE = f"a tool keeps {OWN_ARM_MARGIN * 1e3:g} mm from its own arm"
#: The Drive's benchmark folder, whose `prm/` holds the roadmaps the "prm" planner follows (`Route.roadmap_dir`).
PRM_BENCH = Path("data_experiment/cdfm_planner_benchmark")
#: ! tamp's roadmap options that keep it from writing scenes and queries into the roadmap folder: it is on the shared
#:   Drive, where nothing may be written.
PRM_OPTIONS = {"workers": 1, "save_query": False, "verbose": False}
#: With the bar's saved carry as a seed: worker processes, and the local folder their scene files go to.
PRM_SEEDED_WORKERS = min(8, max(1, (os.cpu_count() or 2) // 2))
PRM_SCENE_CACHE = Path.home() / ".cache" / "husky_assembly_teleop" / "prm_scenes"
#: A robot loading further than this from the station its saved carry's drive in was checked from is warned about, m.
STATION_NEAR = 0.3
#: The most pairs a failed held transfer's reason names of those tamp found overlapping at the goal (`_mate_note`).
MATE_PAIRS = 3
#: How much further back along the insert's line a held transfer ends, per try tamp refused because the pending
#: mate's halves overlap at the goal, metres.
MATE_BACK_OFF = 0.001
#: Arms further than this (largest joint) from the saved carry's loading posture are warned about before the carry.
LOADING_POSTURE_NEAR = math.radians(2.0)
#: A held transfer's right flange may end this far from its target before the grasp counts as mismatched, metres.
GRASP_MISMATCH = 0.002
#: A retreat blocked at its full length is tried shorter, in steps of this, down to this, metres: the 12 mm screw-out
#: (`execution.retreat.SCREW_OUT_MM`) and 3 mm rigid after it.
RETREAT_SHORTEN_STEP = 0.005
RETREAT_MIN_DISTANCE = 0.015
#: A servo pass's goal may turn no joint further than this from the live joints, radians: a correction of a few mm
#: stays on the arms' branch; another branch is 100° or more away and can't be reached with a bar held.
SERVO_MAX_MOVE = np.radians(10.0)

#: A route's saved carry before it was looked for (`Route.saved_carry`).
_UNREAD = object()

#: Routines no arm moves in, and the linear ones, whose start may touch (warned, not refused).
_NO_ARM = (Routine.TOOL_ONLY, Routine.OPERATOR, Routine.BASE_ONLY)
_LINEAR = (Routine.INSERT, Routine.RETREAT_LINEAR, Routine.SUPPORT_LINEAR)
#: Routines whose goal is solved by IK at the live base (`check_goal`).
IK_GOALS = (Routine.TRANSFER_FREE, Routine.TRANSFER_HELD, Routine.SUPPORT_APPROACH)


def run_search(settings, drive_root: Path | None) -> FreeSearch:
    """The searches' settings for a plan from a run's Advanced planning ones (`RunSettings`).

    ! Main thread: the Drive convention for the roadmaps is resolved here, so the worker never reads the config.

    Args:
        settings: The run's settings (`plan_max_time` ... `plan_cdfm_planner`, `plan_roadmap_root`).
        drive_root: The monitor's Drive root, whose benchmark folder holds the roadmaps when the run names no root.
    """
    root = settings.plan_roadmap_root or (str(drive_root / PRM_BENCH) if drive_root else "")
    return FreeSearch(settings.plan_max_time, settings.plan_max_iterations, settings.plan_joint_resolution,
                      settings.plan_tries, settings.plan_swept_check, cdfm_planner=settings.plan_cdfm_planner,
                      roadmap_root=root, placement=settings.placement_pose,
                      held_margin=settings.plan_held_margin_mm / 1e3)


def plan_movement(mirror: CompasFabMirror, loaded: LoadedProcess, step: Step, snapshot: Scene,
                  robots: tuple[RobotConfig, ...], *, transfer_as_free: bool = False,
                  ignore_built: bool = False,
                  obstacles_collide: bool = True, goal_joints: Mapping[str, float] | None = None,
                  goal_poses: Mapping[str, Pose] | None = None, linear_step: float | None = None,
                  search: FreeSearch | None = None, abort: threading.Event | None = None,
                  log: Callable[[str], None] = print, tree: SearchTree | None = None, ik_skip: int = 0) -> RouteResult:
    """Plan one movement from where the snapshot has its robot, by its routine (`classify`).

    Args:
        mirror: The acting robot's mirror, on this thread.
        loaded: The loaded process.
        step: The movement's step.
        snapshot: The world to plan in; the acting robot's joints in it are the start.
        robots: The configured robots.
        transfer_as_free: The transfer workaround: the coupled free movement runs without the bar.
        ignore_built: Plan as if the built bars were not there (`scene_for`).
        obstacles_collide: Whether the process's obstacles from Rhino count (`scene_for`).
        goal_joints: Arm joints to plan to instead of solving the goal: a transfer, a travel to load, an approach.
        goal_poses: Process flange id -> world pose a retreat goes to instead of along its line, one per moving
            flange (`RouteResult.goals` of an earlier plan).
        linear_step: A retreat's largest step between waypoints, metres; None: tamp's default (5 mm).
        search: The free searches' settings (`MotionPlanRequest.search`); None: the defaults.
        abort: Set from another thread to stop: tamp's searches end within a collision check, the rest before the
            next try; the result is failed, "cancelled".
        log: Gets a line per try and check, and the IK and linear fallback lines.
        tree: Records the free search's trees while it runs, for drawing; None records nothing.
        ik_skip: The goal by IK passes over this many nearer collision-free solutions (`solve_ik`).

    Returns:
        RouteResult: Solved, failed with the reason, or not planned (no arm moves, no goal yet).

    Raises:
        ValueError: If the mirror plans for another robot than the movement's, or `scene_for` refuses the step.
    """
    started = time.monotonic()
    spec = classify(loaded.process, step.action, step.movement, transfer_as_free)
    if spec.routine in _NO_ARM:
        return _not_planned(spec, "no arm moves", started)
    carry = None
    if spec.routine is Routine.FREE_TO_LOAD and goal_joints is None and spec.goal_joints is None:
        # * The process leaves the loading posture open: it is the first row of the bar's saved carry.
        try:
            carry = read_carry((search or FreeSearch()).roadmap_root, loaded.process, step.action.id)
        except Refused as refused:
            return _not_planned(spec, f"no loading posture: {refused}", started)
        goal_joints = carry.start
    route = _route(mirror, loaded, step, snapshot, robots, spec, ignore_built=ignore_built,
                   obstacles_collide=obstacles_collide, goal_joints=goal_joints, goal_poses=goal_poses,
                   linear_step=linear_step, search=search, abort=abort or threading.Event(), log=log, tree=tree,
                   ik_skip=ik_skip)
    if carry is not None:
        log(f"the loading posture is the first row of {carry.file} (class: {carry.loading_class or 'not recorded'})")
        route.warnings.extend(_off_station(carry, route.robot.base, route.search.placement))
    return replace(route.planned(route.run), seconds=time.monotonic() - started)


def check_goal(mirror: CompasFabMirror, loaded: LoadedProcess, step: Step, snapshot: Scene,
               robots: tuple[RobotConfig, ...], *, transfer_as_free: bool = False,
               ignore_built: bool = False,
               obstacles_collide: bool = True, search: FreeSearch | None = None,
               log: Callable[[str], None] = print, ik_skip: int = 0) -> GoalCheck:
    """Solve a movement's goal by IK at the live base, as `plan_movement` would before searching, and plan nothing.

    Only the transfers and a support robot's approach have a goal solved by IK. Fails closed: any error gives a
    failed check with its text.

    Args:
        mirror: The acting robot's mirror, on this thread.
        loaded: The loaded process.
        step: The movement's step.
        snapshot: The world; the acting robot's base and joints in it are the base and the start.
        robots: The configured robots.
        transfer_as_free: The transfer workaround (`classify`).
        ignore_built: Solve as if the built bars were not there (`scene_for`).
        obstacles_collide: Whether the process's obstacles from Rhino count (`scene_for`).
        log: Gets the IK fallback line.
        ik_skip: Pass over this many nearer collision-free IK solutions (`solve_ik`).

    Returns:
        GoalCheck: The goal and how it was found, or why there is none.
    """
    started = time.monotonic()
    movement, route = step.movement.id, None
    try:
        spec = classify(loaded.process, step.action, step.movement, transfer_as_free)
        if spec.routine not in IK_GOALS:
            return GoalCheck(movement, spec.routine, False, "goal not solved by IK", seconds=time.monotonic() - started)
        route = _route(mirror, loaded, step, snapshot, robots, spec, ignore_built=ignore_built,
                       obstacles_collide=obstacles_collide, goal_joints=None, abort=threading.Event(), log=log,
                       search=search, ik_skip=ik_skip)
        route.prepare()
        goal, reason = route.ik_goal(unwrap=spec.routine is not Routine.SUPPORT_APPROACH), ""
    except Refused as refused:
        goal, reason = None, str(refused)
    except Exception as error:
        # ! Fail closed: whatever went wrong, there is no goal.
        goal, reason = None, f"the goal check raised {error!r}"
        problem = _sync_again(route) if route is not None else ""
        reason += f"; {problem}" if problem else ""
    if route is None:
        return GoalCheck(movement, None, False, reason, seconds=time.monotonic() - started)
    authored = route.spec.goal_joints or {}
    return GoalCheck(movement, route.spec.routine, goal is not None, reason, route.planning.acting, route.robot.base,
                     dict(route.start) or None, route.ik, goal,
                     {name: float(authored[name]) for name in route.names if name in authored} or None,
                     dict(route.planning.sources), tuple(route.warnings), time.monotonic() - started,
                     tuple(route.hits))


def _route(mirror: CompasFabMirror, loaded: LoadedProcess, step: Step, snapshot: Scene,
           robots: tuple[RobotConfig, ...], spec: MovementSpec, *, ignore_built: bool, obstacles_collide: bool,
           goal_joints: Mapping[str, float] | None, abort: threading.Event, log: Callable[[str], None],
           goal_poses: Mapping[str, Pose] | None = None, linear_step: float | None = None,
           search: FreeSearch | None = None, tree: SearchTree | None = None, ik_skip: int = 0) -> Route:
    """A movement's route: its planning scene, and the scene its searches run in (without the bar for the workaround).

    Raises:
        ValueError: If the mirror plans for another robot than the movement's, or `scene_for` refuses the step.
    """
    options = {"ignore_built": ignore_built, "obstacles_collide": obstacles_collide}
    planning = scene_for(loaded, step, snapshot, robots, **options)
    if mirror.robot_id != planning.acting:
        raise ValueError(f"{step.label}: the mirror plans for {mirror.robot_id}, the movement is {planning.acting}'s")
    # * The workaround searches without the bar, but solves its goal with the bar held there.
    search_scene = scene_for(loaded, step, snapshot, robots, hide_held=True, **options).scene \
        if spec.routine is Routine.TRANSFER_FREE else planning.scene
    config = next(config for config in robots if robot_id(config.serial) == planning.acting)
    return Route(mirror, loaded.process, step, spec, planning, search_scene, config, goal_joints, abort, log,
                 goal_poses=goal_poses, linear_step=linear_step, search=search, tree=tree, ik_skip=ik_skip)


def _off_station(carry: SavedCarry, base: Pose | None, placement: Pose = Pose()) -> list[str]:
    """A warning when the robot loads away from the station its saved carry's drive in was checked from.

    Args:
        carry: The saved carry; its station is in the process's frame as authored.
        base: The robot's base in the world, or None.
        placement: Where the build stands (`FreeSearch.placement`): it brings the station into the world.
    """
    if carry.station is None:
        return ["the saved carry's loading posture was not checked for the drive in (planned without a station)"]
    if base is None:
        return []
    station = station_in(placement, carry.station)
    off = math.hypot(float(base.position[0]) - station[0], float(base.position[1]) - station[1])
    if off <= STATION_NEAR:
        return []
    return [f"the robot stands {off:.2f} m from the station ({station[0]:.2f}, {station[1]:.2f}) the "
            f"saved carry's drive in was checked from"]


def _roadmap_note(info: Mapping) -> str:
    """What a failed roadmap plan says about its edges, for the reason's text; "" for the search."""
    prm = info.get("prm") or {}
    verdicts = prm.get("edge_verdicts")
    if not verdicts:
        return ""
    edges = ", ".join(f"{count} {verdict}" for verdict, count in sorted(verdicts.items()))
    gap = prm.get("best_gap_left_mm")
    return f"; route edges: {edges}" + (f"; the best route left breaks the holding by {gap:.0f} mm" if gap else "")


def _mate_note(info: Mapping, terms: Callable[[Sequence], list[tuple[str, str]]]) -> str:
    """Which parts tamp found overlapping at the goal (`goal_touches_pending_mate`), for the reason's text; else "".

    Args:
        info: tamp's report of the failed plan.
        terms: Puts tamp's pairs into process ids (`RouteSearch.terms`).
    """
    hits = (info.get("strict_contacts") or {}).get("goal_hits") or []
    if not hits:
        return ""
    more = f" and {len(hits) - MATE_PAIRS} more" if len(hits) > MATE_PAIRS else ""
    return f": at the goal {pairs_text(terms([tuple(hit) for hit in hits[:MATE_PAIRS]]))}{more} overlap"


def _seed_note(info: Mapping) -> str:
    """How the bar's saved carry served a found path, for its note; "" when tamp was given none."""
    report = info.get("seed_reuse")
    if not report:
        return ""
    if report.get("outcome") == "reused":
        return ", the saved carry solved again for this base"
    if report.get("outcome") == "repaired":
        first, last = report.get("cut", (0, 0))
        return f", the saved carry repaired between its rows {first} and {last} of {report.get('rows')}"
    return f", searched anew (saved carry not used: {report.get('why', 'no reason')})"


def _round_note(info: Mapping) -> str:
    """What the corner rounding did to a found path, for its note; "" when it did not run."""
    profile = info.get("round_profile")
    if not profile:
        return ""
    seconds = f"{profile.get('wall_s', 0.0):.0f} s"
    if not profile.get("rounded"):
        return f"; corners not rounded in {seconds} ({profile.get('reason')}): the arms stop at them"
    # * The roadmap's last check of the finished path falls back to the unrounded path when the rounded one collides.
    used = ((info.get("prm") or {}).get("dense_check") or {}).get("used")
    if used not in (None, "rounded"):
        return f"; the rounded corners collide, the path is the {used} one: the arms stop at its corners"
    radii = profile.get("radii", [])
    return (f"; {sum(radius > 0.0 for radius in radii)} of {len(radii)} corner(s) rounded in {profile['rounds']} "
            f"re-solve(s), {seconds}")


def _sync_again(route: Route) -> str:
    """Sync a route's mirror after an error left it anywhere; why it failed, or "" if it synced."""
    try:
        route.mirror.sync(route.scene)
    except Exception as again:
        return f"the mirror did not sync again: {again!r}"
    return ""


def _not_planned(spec: MovementSpec, reason: str, started: float) -> RouteResult:
    """A movement left unplanned, and why."""
    return RouteResult(MovementResult("not_planned", reason), spec.routine, seconds=time.monotonic() - started,
                       warnings=spec.warnings)


class Route(RouteSearch):
    """One movement planned by its routine, after its start is checked once; the servo's pass builds on it."""

    def __init__(self, *args, goal_poses: Mapping[str, Pose] | None = None, linear_step: float | None = None,
                 search: FreeSearch | None = None, tree: SearchTree | None = None, ik_skip: int = 0):
        """A route as `RouteSearch` makes it, with a retreat's own goals and step, and the free searches' settings.

        Args:
            *args: `RouteSearch`'s.
            goal_poses: Process flange id -> world pose a retreat goes to instead of along its line, or None.
            linear_step: A retreat's largest step between waypoints, metres; None: tamp's default.
            search: The free searches' settings (`MotionPlanRequest.search`); None: the defaults.
            tree: Records the free search's trees, or None.
            ik_skip: The goal by IK passes over this many nearer collision-free solutions (`solve_ik`).
        """
        super().__init__(*args, search=search or FreeSearch(), tree=tree)
        self.goal_poses, self.linear_step, self.ik_skip = goal_poses, linear_step, ik_skip
        #: What the last held search kept from each pair (`held_margins`), in tamp's ids; None before one ran.
        self.margins: PlanMargins | None = None
        self._carry: SavedCarry | None | object = _UNREAD

    def planned(self, plan: Callable[[], RouteResult]) -> RouteResult:
        """Run `plan`, failing closed: a refusal or any error gives a failed result with its text.

        Args:
            plan: Plans the route; raises `Refused` with the reason when it cannot.

        Returns:
            RouteResult: The plan's result, or the failed one; after an error the mirror is synced again.
        """
        try:
            return plan()
        except Refused as refused:
            return self.failed(str(refused))
        except Exception as error:
            # ! Fail closed: whatever went wrong, nothing is solved.
            result = self.failed(f"{self.planner or self.spec.routine.value} raised {error!r}")
            problem = _sync_again(self)
            return replace(result, warnings=(*result.warnings, problem)) if problem else result

    # --- --- --- --- --- ROUTINES --- --- --- --- ---

    def prepare(self) -> None:
        """Sync the mirror to the search scene, and take the planned joints' names and their start values."""
        self.mirror.sync(self.scene)
        dual = self.spec.routine not in (Routine.SUPPORT_APPROACH, Routine.SUPPORT_LINEAR, Routine.SUPPORT_LEAVE)
        # ? tamp's 12-joint order: left arm, then right.
        self.names = [name for arm in _arm_joint_names(self.mirror.cell) for name in arm] if dual \
            else arm_joint_names(self.spec.arms[0].arm)
        self.start = {name: float(self.robot.joints[name]) for name in self.names}

    def run(self) -> RouteResult:
        """Check the start once, then plan by the routine.

        Returns:
            RouteResult: Solved.

        Raises:
            Refused: Why it is not: a free move's start collides, or the routine's own reason.
        """
        self.prepare()
        touches = self.terms(collisions(self.mirror, full_report=True))
        if touches:
            if self.spec.routine not in _LINEAR:
                raise Refused(f"the start collides: {pairs_text(self.hit('start', None))}")
            self.warnings.append(f"the start touches: {pairs_text(touches)}")
        return getattr(self, f"_{self.spec.routine.value}")()

    def _transfer_free(self) -> RouteResult:
        """The transfer without the bar: tamp's free search to the insert start solved with the bar held.

        Returns:
            RouteResult: Solved.

        Raises:
            Refused: Why it is not, as the failed result's reason.
        """
        self.planner = "tamp.plan_free_dual_arm"
        return self.free(self.ik_goal(), {part: part.target for part in self.spec.arms})

    def _free_to_load(self) -> RouteResult:
        """The travel to load: tamp's free search to the transfer's start.

        Returns:
            RouteResult: Solved.

        Raises:
            Refused: Why it is not, as the failed result's reason.
        """
        self.planner = "tamp.plan_free_dual_arm"
        goal = self.joints_of(self.override or self.spec.goal_joints)
        self.check_limits(goal)
        return self.free(goal)

    def _free_home(self) -> RouteResult:
        """The way home: tamp's free search to the process's target joints, exactly (never turned by whole turns).

        Returns:
            RouteResult: Solved.

        Raises:
            Refused: Why it is not, as the failed result's reason.
        """
        self.planner = "tamp.plan_free_dual_arm"
        goal = self.joints_of(self.spec.goal_joints)
        self.check_limits(goal)
        return self.free(goal)

    def _transfer_held(self) -> RouteResult:
        """The transfer with the bar held: tamp's constrained search, each try seeded anew, or its roadmap, one try.

        Returns:
            RouteResult: Solved.

        Raises:
            Refused: Why it is not, as the failed result's reason; "cancelled" once `abort` is set.
        """
        prm = self.search.cdfm_planner == "prm"
        self.planner = "tamp.plan_constrained_dual_arm" + ("/prm" if prm else "")
        carry = self.saved_carry()
        goal, targets = self.ik_goal(), {part: part.target for part in self.spec.arms}
        tries, failures, back = 1 if prm else ATTEMPTS, [], 0.0
        for attempt in range(tries):
            self.next_attempt()
            seeded = f"max_time {HELD['max_time']:.0f} s, seed {SEED_STEP * attempt}"
            on_roadmap = "roadmap, no time limit" + (f", seeded by {carry.file.name}" if carry is not None else "")
            self.note(on_roadmap if prm else seeded, tries)
            started = time.monotonic()
            path, info = self.held_search(goal, SEED_STEP * attempt, targets, backend=self.search.cdfm_planner,
                                          carry=carry)
            self.stop_if_cancelled()
            if path is not None:
                kept = f"; {self.margins.note()}; {OWN_ARM_NOTE}" if self.margins is not None else ""
                if self.margins is not None and self.margins.default != HELD_PLAN_MARGINS.default:
                    kept += (f"; the run's held margin is {self.margins.default * 1e3:g} mm (usual "
                             f"{HELD_PLAN_MARGINS.default * 1e3:g})")
                self.note(f"path of {len(path)} waypoints in {time.monotonic() - started:.1f} s"
                          f"{_seed_note(info)}{_round_note(info)}{kept}", tries)
                return self.solved(path, targets)
            failures.append(f"no path in {time.monotonic() - started:.0f} s "
                            f"(tamp: {info.get('failure_reason', 'no reason')}{_mate_note(info, self.terms)}"
                            f"{_roadmap_note(info)})")
            self.note(failures[-1], tries)
            if info.get("failure_reason") == "goal_touches_pending_mate" and attempt + 1 < tries:
                # * The halves touch at the authored goal (a cradle receiver's insert starts at first contact): the
                #   next try ends a little before it on the insert's line; the servo and the insert go on from there.
                backed = self.backed_off(back + MATE_BACK_OFF)
                if backed is not None:
                    back, targets = back + MATE_BACK_OFF, backed
                    goal = self.ik_goal(targets_back={part.arm: pose for part, pose in backed.items()})
                    self.log(f"{self.step.label}: the next try ends {back * 1e3:.0f} mm before the target on the "
                             f"insert's line")
                    self.warnings.append(f"the transfer ends {back * 1e3:.0f} mm before its target on the insert's "
                                         f"line: the pending mate's halves overlap at the target")
        budget = "1 try on the roadmap" if prm else f"{tries} tries of {HELD['max_time']:.0f} s"
        raise Refused(f"{self.planner}: {'; '.join(failures)} ({budget})")

    def _insert(self) -> RouteResult:
        """The insert: tamp's straight move with the bar held, to the goal poses given, else the targets, else the line.

        A transfer's mocap-bar servo gives the goal poses (carried into this plan).

        Returns:
            RouteResult: Solved.

        Raises:
            Refused: Why it is not, as the failed result's reason.
        """
        self.planner = "tamp.plan_constrained_dual_arm_linear"
        carried = self.goal_poses or {}
        goals = {part: carried.get(part.flange, part.target) for part in self.spec.arms}
        if None in goals.values():
            goals = self.line_goals()
        frames = {part.side: frame_from_pose(goal) for part, goal in goals.items()}
        bar = self.planning.ids(self.spec.bar)
        return self.linear(lambda planner, state, report: plan_constrained_dual_arm_linear(
            planner, state, active_bar_id=bar, goal_ee_frames=frames, skip_env_collisions=False, report=report), goals)

    def _retreat_linear(self) -> RouteResult:
        """The retreat: tamp's straight move per arm, to the given goal poses, else along each line from the start.

        Steps are `linear_step` long where given.

        Returns:
            RouteResult: Solved.

        Raises:
            Refused: Why it is not, as the failed result's reason; a moving flange without a given goal pose.
        """
        self.planner = "tamp.plan_dual_arm_linear_independent"
        if self.goal_poses is None:
            goals = self.line_goals()
        else:
            missing = [part.flange for part in self.spec.arms if part.flange not in self.goal_poses]
            if missing:
                raise Refused(f"no goal pose given for {', '.join(missing)}")
            goals = {part: self.goal_poses[part.flange] for part in self.spec.arms}
        step = {} if self.linear_step is None else {"max_step_distance": self.linear_step}

        def planned(goals: dict) -> RouteResult:
            frames = {part.side: frame_from_pose(goal) for part, goal in goals.items()}
            return self.linear(lambda planner, state, report: plan_dual_arm_linear_independent(
                planner, state, goal_ee_frames=frames, skip_env_collisions=False, report=report, **step), goals)

        starts = {part: self.flange(part) for part in goals}
        full = max(float(np.linalg.norm(np.subtract(goal.position, starts[part].position)))
                   for part, goal in goals.items())
        try:
            return planned(goals)
        except Refused as blocked:
            if full <= RETREAT_MIN_DISTANCE + 1e-9:
                raise
            # * Blocked at full length: back out less, in RETREAT_SHORTEN_STEP steps, down to RETREAT_MIN_DISTANCE;
            #   the free move home then starts from there.
            distance = full - RETREAT_SHORTEN_STEP
            while distance >= RETREAT_MIN_DISTANCE - 1e-9:
                shorter = {}
                for part, goal in goals.items():
                    along = np.subtract(goal.position, starts[part].position)
                    length = float(np.linalg.norm(along))
                    unit = along / length if length > 1e-12 else np.zeros(3)
                    shorter[part] = Pose.from_arrays(np.add(starts[part].position, unit * min(distance, length)),
                                                     goal.orientation)
                self.note(f"the full {full * 1e3:.0f} mm line is blocked; trying {distance * 1e3:.0f} mm")
                try:
                    found = planned(shorter)
                except Refused:
                    distance -= RETREAT_SHORTEN_STEP
                    continue
                warning = (f"the full {full * 1e3:.0f} mm retreat has no collision-free straight line ({blocked}); "
                           f"planned a SHORTER one: {distance * 1e3:.0f} mm back; the free move home starts from "
                           f"there")
                self.log(f"{self.step.label}: {warning}")
                return replace(found, warnings=(*found.warnings, warning), goals=found.goals)
            raise Refused(f"no straight retreat of {RETREAT_MIN_DISTANCE * 1e3:.0f}-{full * 1e3:.0f} mm: {blocked}")

    def _support_approach(self) -> RouteResult:
        """A support robot's approach: its target pose solved by IK at the live base, then the one-arm search.

        Returns:
            RouteResult: Solved.

        Raises:
            Refused: Why it is not, as the failed result's reason.
        """
        self.planner = "arm.plan_arm"
        part = self.spec.arms[0]
        return self.one_arm(part, self.ik_goal(unwrap=False), {part: part.target})

    def _support_linear(self) -> RouteResult:
        """A support robot's straight move: along the line when it leaves a contact, else to its target pose.

        Returns:
            RouteResult: Solved.

        Raises:
            Refused: Why it is not, as the failed result's reason.
        """
        part = self.spec.arms[0]
        if part.line is not None and (part.target is None or aims_at_line(self.process, self.step.movement, self.spec)):
            goal = line_goal(self.flange(part), part.line)
        elif part.target is not None:
            goal = part.target
        else:
            raise Refused(f"{part.flange} has neither a line nor a target pose")
        self.next_attempt()
        path = plan_linear(self.mirror, self.robot, part.arm, goal, log=self.log)
        self.mirror.sync(self.scene)
        self.planner = f"single_arm.plan_linear/{path.backend}"
        if path.points is None:
            if path.colliding_joints is not None:
                self.hit(f"waypoint {path.waypoint}", path.colliding_joints)
            raise Refused(f"{self.planner}: {path.reason}")
        return self.solved(path.points, {part: goal})

    def _support_leave(self) -> RouteResult:
        """A support robot leaving: the one-arm search to the next start, the target joints, or its stowed arm.

        Returns:
            RouteResult: Solved.

        Raises:
            Refused: Why it is not, as the failed result's reason.
        """
        self.planner = "arm.plan_arm"
        part = self.spec.arms[0]
        given = stow_joints(self.config, self.names) if self.spec.goal is GoalSource.STOW else self.spec.goal_joints
        return self.one_arm(part, self.joints_of(given))

    # --- --- --- --- --- GOALS --- --- --- --- ---

    def backed_off(self, distance: float) -> dict[ArmPart, Pose] | None:
        """Each moving flange's target moved back by `distance` metres along the next movement's line (the insert's).

        Returns:
            dict[ArmPart, Pose] | None: The targets by arm; None when a flange has no target here or in the next
                movement, or the two are the same point.
        """
        movements = self.step.action.movements
        ids = [each.id for each in movements]
        after = next((each for each in movements[ids.index(self.step.movement.id) + 1:] if each.arms), None)
        if after is None:
            return None
        ends = {part.flange: part.target for part in classify(self.process, self.step.action, after).arms}
        backed = {}
        for part in self.spec.arms:
            end = ends.get(part.flange)
            if part.target is None or end is None:
                return None
            line = np.subtract(part.target.position, end.position)
            length = float(np.linalg.norm(line))
            if length < 1e-6:
                return None
            backed[part] = Pose.from_arrays(np.add(part.target.position, line / length * distance),
                                            part.target.orientation)
        return backed

    def ik_goal(self, unwrap: bool = True, targets: Mapping[str, Pose] | None = None,
                near: Mapping[str, float] | None = None,
                targets_back: Mapping[str, Pose] | None = None) -> dict[str, float]:
        """The arms' joints at their target poses, by IK at the live base with anything held there; or the override.

        Args:
            unwrap: Turn each goal joint by whole turns next to the start, within the URDF limits and never with a
                shoulder lift through pointing down (`unwrap_to_nearest`, `turn_limits`), and refuse a goal outside
                the limits; the dual-arm routines do, the approach does not.
            targets: Arm -> world pose of its tool0 instead of the process's targets: a servo pass's, solved near the
                live joints instead of the authored goal, and only on their branch (`SERVO_MAX_MOVE`).
            near: Joints to solve the process's targets next to, and to unwrap next to, instead of the authored goal
                and the start. A held transfer takes its saved carry's end posture by itself, the one its
                insert was checked from and on the loading posture's IK solutions, so a search can join the two.
            targets_back: Arm -> world pose of its tool0 in place of the process's target (`backed_off`), solved as
                the process's targets are, and in place of the override too.

        Returns:
            dict[str, float]: Goal values by joint name, one per name in `names`.

        Raises:
            Refused: If a flange has no target pose, IK finds no collision-free solution, or a joint is outside its
                limits.
        """
        if near is None and targets is None and (carry := self.saved_carry()) is not None:
            near = carry.end
        # ! A backed-off target is always solved: the override is the goal checked at the target itself.
        if self.override is not None and targets_back is None:
            goal = self.joints_of(self.override)
        else:
            reference, what = None, "the servo target"
            if targets is None:
                targets = targets_back or {part.arm: part.target for part in self.spec.arms}
                reference, what = near or self.spec.ik_reference, "the goal"
            if None in targets.values():
                raise Refused("a moving flange has no target pose to solve the goal for")
            # * IK in the scene with the held bar: it must be clear where the goal puts it.
            self.mirror.sync(self.planning.scene)
            servo = what == "the servo target"
            self.ik = solve_ik(self.mirror, self.robot, targets, reference=reference, log=self.log,
                               skip=0 if servo else self.ik_skip, max_move=SERVO_MAX_MOVE if servo else None)
            if self.ik.joints is None and self.ik.colliding_joints is not None:
                self.mirror.sync(self.planning.scene)  # ? IK may have lent the mirror
                self.hit("goal by IK", self.ik.colliding_joints, self.planning.scene)
            self.mirror.sync(self.scene)
            if self.ik.joints is None:
                raise Refused(f"no IK for {what} ({self.ik.backend}): {self.ik.reason}")
            goal = self.joints_of(self.ik.joints)
        if unwrap:
            beside = self.joints_of(near) if near is not None else self.start
            values = unwrap_to_nearest([goal[name] for name in self.names], [beside[name] for name in self.names],
                                       *turn_limits(self.robot.model.urdf, self.names))
            goal = dict(zip(self.names, values.tolist()))
            self.check_limits(goal)
        return goal

    # --- --- --- --- --- SEARCHES --- --- --- --- ---

    def roadmap_dir(self) -> Path:
        """The folder of the held bar's precomputed roadmap: `<roadmap root>/prm/<process folder name>__<bar>/`.

        Raises:
            Refused: Without a roadmap root (`search.roadmap_root`), or a process read from no folder.
        """
        return roadmap_folder(self.search.roadmap_root, self.process, self.spec.bar)

    def saved_carry(self) -> SavedCarry | None:
        """The held bar's saved carry: its end is the goal's posture, its path the roadmap's seed; None without one.

        Read once per route, with a line why there is none. Warns when the arms are not at its loading posture: the
        plan then starts beside the carry's start, not on it.
        """
        if self._carry is not _UNREAD:
            return self._carry
        self._carry = None
        if self.spec.routine is not Routine.TRANSFER_HELD:
            return None
        try:
            carry = read_carry(self.search.roadmap_root, self.process, self.spec.action)
        except Refused as refused:
            self.log(f"no saved carry, the goal is solved next to the authored one: {refused}")
            return None
        if tuple(self.names) != carry.joint_names:
            self.log(f"no saved carry, the goal is solved next to the authored one: {carry.file} is for other joints")
            return None
        carry = carry.near(self.start, *turn_limits(self.robot.model.urdf, carry.joint_names))
        off = max(abs(self.start[name] - value) for name, value in carry.start.items())
        if off > LOADING_POSTURE_NEAR:
            self.warnings.append(f"the arms are {math.degrees(off):.1f}° (largest joint) from the saved carry's "
                                 f"loading posture")
        self._carry = carry
        return carry

    def held_margins(self, goal: Mapping[str, float]) -> Callable[[object, list[str]], dict]:
        """The margins tamp's held search plans with: HELD_PLAN_MARGINS, clamped where the start or the goal is closer.

        The run's held margin (`FreeSearch.held_margin`) is what a pair keeps by default; tamp checks a saved carry's
        rows with the same margins before it uses them again.

        tamp asks once the world it searches in stands (its floor slab added, the pending mate's contacts no longer
        allowed), so a pair is clamped by the distance it has there; what was kept is in `margins`. A tool against
        the links of its own arm keeps OWN_ARM_MARGIN only.

        Args:
            goal: Goal values by joint name, one per name in `names`.

        Returns:
            Callable[[object, list[str]], dict]: tamp's `search_margins`: its world and joint names -> the search
                check's margins.
        """
        ends = [[float(end[name]) for name in self.names] for end in (self.start, goal)]

        def margins(world: object, names: list[str]) -> dict:
            order = [self.names.index(name) for name in names]
            usual = replace(HELD_PLAN_MARGINS, default=self.search.held_margin)
            kept = usual.clamped_at(world, names, *([end[i] for i in order] for end in ends))
            # * A tool against its own arm keeps OWN_ARM_MARGIN only (a clearance checks it for contact only): the
            #   bar's pose sets the wrists, and a wrist link sits a millimetre or two from its tool in many held
            #   postures. Less still where an end is closer.
            self.margins = replace(kept, clamps=tuple(clamp for clamp in kept.clamps if not clamp.contact_only))
            own = {frozenset((tool, part)): OWN_ARM_MARGIN for tool, arm in tool_arms(world).items()
                   for part in mirror_parts(world) if part.startswith(arm)}
            own.update({frozenset((clamp.first, clamp.second)): min(clamp.kept, OWN_ARM_MARGIN)
                        for clamp in kept.clamps if clamp.contact_only})
            return {"margin": kept.default, "pair_margins": {**self.margins.pair_margins(world), **own}}

        return margins

    def held_search(self, goal: Mapping[str, float], seed: int, targets: Mapping[ArmPart, Pose | None],
                    backend: str = "birrt", carry: SavedCarry | None = None) -> tuple[list | None, dict]:
        """One try of tamp's constrained planner with the bar held, to the goal joints; the mirror synced after.

        The servo's fallback (servo_route.py) always searches: birrt. A path whose right flange ends over
        `GRASP_MISMATCH` from its target warns: the grasp differs from the authored one.

        The search keeps HELD_PLAN_MARGINS on its way, between its waypoints too (`held_margins`); the roadmap checks
        contact only.

        ! Only the search ("birrt") ends early once `abort` is set; the roadmap runs to its end.

        Args:
            goal: Goal values by joint name, one per name in `names`.
            seed: The try's random seed (the roadmap ignores it).
            targets: Each moving flange's target pose, None where it has none.
            backend: "birrt" searches; "prm" follows the bar's roadmap (`roadmap_dir`), without a time limit.
            carry: The bar's saved carry. With "birrt" tamp uses it again, solved for this base and repaired where it
                fails, before it searches; with "prm" its path seeds the plan, which then runs on several workers.

        Returns:
            tuple[list | None, dict]: The path (None when none was found) and tamp's info.

        Raises:
            Refused: With "prm", no roadmap root or file, or a roadmap that does not fit this bar and scene.
        """
        bar, roadmap = self.planning.ids(self.spec.bar), {}
        self.margins = None
        if backend != "prm":
            roadmap = {"search_margins": self.held_margins(goal)}
        # * The search starts from the bar's saved carry: tamp solves it again for where the robot stands and repairs
        #   what fails here (`seed_reuse`), and searches from nothing only when that gives no path.
        seeded = {"seed_path": [list(row) for row in carry.rows]} if backend == "birrt" and carry is not None else {}
        if backend == "prm":
            folder = self.roadmap_dir()
            if not (folder / "roadmap.json.gz").is_file():
                name = self.spec.bar.removeprefix("bars/")
                raise Refused(f"no roadmap for {name} at {folder}: build it with husky_assembly_tamp's "
                              f"scripts/prm_runs/process_precompute.sh {self.process.folder.name} {name} "
                              f"(HUSKY_BENCH_ROOT and HUSKY_DESIGN_STUDY_DIR set)")
            roadmap = {"backend": "prm", "prm_options": {"roadmap_dir": str(folder), **PRM_OPTIONS}}
            if carry is not None:
                # ! The workers' scene files go to a local folder: nothing is written into the roadmap folder.
                PRM_SCENE_CACHE.mkdir(parents=True, exist_ok=True)
                # * The carry was planned at the design base: tamp solves it again for where the robot stands.
                base = self.robot.base
                roadmap["prm_options"].update(
                    seed_path=[list(row) for row in carry.rows], seed_base_planned=list(carry.base),
                    seed_base_live=[float(value) for value in (*base.position, *base.orientation)],
                    workers=PRM_SEEDED_WORKERS, scene_cache_dir=str(PRM_SCENE_CACHE),
                    # * Its progress lines reach the monitor's log: the plan takes a minute, and they say where.
                    verbose=True)
        try:
            with self.mirror.lend() as planner, world_frame_fk(planner):
                # ! The goal as a list in tamp's joint order: with strict contacts, tamp explains a failed goal by
                #   reading `goal_conf` as values in that order, and a dict there raises.
                path, info = plan_constrained_dual_arm(planner, self.mirror.state, active_bar_id=bar,
                                                       goal_conf=[float(goal[name]) for name in self.names],
                                                       random_seed=seed, abort=self.abort, **HELD, **roadmap,
                                                       **seeded)
        except ValueError as mismatch:
            # * The roadmap's RoadmapMismatch and "bar not attached to left tool0" are ValueErrors; the search's is a
            #   bug, reported as such by `planned`.
            if backend != "prm":
                raise
            raise Refused(f"{self.planner}: {mismatch}") from mismatch
        finally:
            problem = _sync_again(self)
            if problem:
                self.warnings.append(problem)
        right = next((part for part in self.spec.arms if part.side == "right"), None)
        if path is not None and right is not None and targets.get(right) is not None:
            missed = pose_error(self.flange(right, dict(zip(self.names, path[-1]))), targets[right])[0]
            if missed > GRASP_MISMATCH:
                self.warnings.append(f"the right flange ends {missed * 1e3:.1f} mm from its target: the grasp "
                                     f"differs from the authored one")
        return path, info
