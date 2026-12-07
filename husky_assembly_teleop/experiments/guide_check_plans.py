"""
The guide's planning calls without a monitor, for `guide_check`: a park's stow, a drive, a part's motion.

Each repeats what the assembly guide asks its planners for in God mode (`AssemblyGuidePlugin._park`, `_drive`,
`_plan_shown`, `_plan_on_arm_planner`), on the planners' own functions: no ROS node, no asyncio, nothing sent.

! One thread only: the mirrors and the base world belong to the thread that plans first.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, replace
from typing import Callable, Mapping, Sequence

import numpy as np
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.scene import Scene

from ..config import RobotConfig, short_serial
from ..plugins.arm_planner.planner import ArmPath, plan_arms
from ..plugins.arm_planner.problem import problem_of
from ..plugins.assembly_guide.parts import GuidePart, floor_pose
from ..plugins.assembly_guide.plugin import ARM_PLANNER, AUTO_PLAN_TRIES, FREE_MOVES, FREE_SEARCHES
from ..plugins.base_planner.algorithms import ALGORITHMS, Debug
from ..plugins.base_planner.search import search_base
from ..plugins.base_planner.world import PlanningWorld
from ..plugins.motion_planner.work import run_ik, run_plan
from ..shared.assembly_planning.ik import solve_ik
from ..shared.assembly_planning.joints import arm_joint_names, turn_limits, unwrap_to_nearest
from ..shared.assembly_planning.mirrors import MirrorPool
from ..shared.assembly_planning.movement import Routine, UnknownMovement, classify
from ..shared.assembly_planning.process_steps import LoadedProcess
from ..shared.assembly_planning.route_result import RouteResult, arm_path_route
from ..shared.assembly_planning.step_plan import live_goal_poses, timed_route
from ..shared.assembly_planning.tamp_route import IK_GOALS
from ..shared.motion_planner_contract import MotionPlanRequest
from ..shared.movement_exec_contract import DEFAULT_TRAJ_TIME
from ..shared.planner.planner_search import with_guesses
from ..shared.runs.runs import RunSettings
from ..world.clearance import ARM_MOVE, BASE_PLAN_DISTANCE
from ..world.stand_ins import with_stand_ins
from .guide_check_views import View

#: The planner named for a drive, before its algorithm's label.
BASE_PLANNER = "base_planner"


@dataclass(frozen=True)
class Planned:
    """What planning one part gave.

    Attributes:
        status: "solved", "failed" or "not_planned".
        planner: Which planner ran, e.g. "arm_planner.rrt_connect", a route's `planner`, "base_planner.<algorithm>".
        reason: Why it failed or was not planned.
        seconds: Wall time of the whole call.
        tries: Searches made.
        note: What was found and its warnings, e.g. "2.41 m, 12.3 s" for a drive; for a failed search, what blocked it.
        joints: The acting robot's joints the path ends at, by name: only those it moves.
        base: The floor pose (x, y, yaw) a drive was planned to: its goal, or one moved a little for room.
        problem: A failed arm search (`problem_of`), for `save_problem`.
        view: What a failed call saw, to draw from above (`draw_view`); None when solved.
    """

    status: str
    planner: str = ""
    reason: str = ""
    seconds: float = 0.0
    tries: int = 0
    note: str = ""
    joints: Mapping[str, float] | None = None
    base: tuple[float, float, float] | None = None
    problem: object | None = None
    view: View | None = None


class _Refused(Exception):
    """A part that is not planned; the message is the failed answer's reason."""


class Planners:
    """The guide's planning calls on worlds of its own, made on first use; one thread only.

    Every call plans from where the acting robot is in the scene given, and never raises for a planning failure.
    ! The scene stands in for the monitor's live snapshot: it must hold the process bodies of the part's movement
      (ids under "process/"), which a free move on the arm planner is checked against.
    """

    def __init__(self, loaded: LoadedProcess, robots: Sequence[RobotConfig], *, transfer_as_free: bool = True,
                 arm_planner: bool = True, log: Callable[[str], None] = print):
        """Nothing is loaded yet.

        Args:
            loaded: The loaded process.
            robots: The configured robots.
            transfer_as_free: The process plugin's transfer workaround.
            arm_planner: The guide's "arm planner moves": free moves are planned by the arm planner.
            log: Gets the planners' lines.
        """
        self.loaded, self.robots = loaded, tuple(robots)
        self.transfer_as_free, self.arm_planner, self.log = transfer_as_free, arm_planner, log
        # * One pool for both arm planners: each call syncs its robot's mirror before it uses it.
        self._pool: MirrorPool | None = None
        self._world: PlanningWorld | None = None
        # The base planner's default algorithm, with its default settings (`BasePlannerPlugin._algorithm`).
        self._algorithm = ALGORITHMS[0]()

    # --- --- --- --- --- THE CALLS --- --- --- --- ---

    def stow(self, scene: Scene, part: GuidePart) -> Planned:
        """Plan a PARK part's arms to their stow joints, all in one search (`_park`'s first half); one try."""
        return self._answer(lambda: self._stow(scene, part))

    def drive(self, scene: Scene, part: GuidePart, serial: str, goal: tuple[float, float, float]) -> Planned:
        """Plan a drive from the robot's floor pose in the scene to `goal`, as the base planner's default; one try.

        Args:
            scene: The world to plan in.
            part: The DRIVE or PARK part; the goal is `goal`, not its `base`.
            serial: The robot driven, by full serial.
            goal: (x, y, yaw) to end at.
        """
        return self._answer(lambda: self._drive(scene, serial, goal))

    def motion(self, scene: Scene, part: GuidePart, serial: str) -> Planned:
        """Plan a part's motion as the guide does in God mode (`_plan_shown`).

        A free move on the arm planner where it has a goal, without falling back; anything else on the motion planner.

        Args:
            scene: The world to plan in.
            part: A part with a motion plan (`MOTION_KINDS`).
            serial: The acting robot, by full serial.
        """
        return self._answer(lambda: self._motion(scene, part, serial))

    def close(self) -> None:
        """Disconnect every world made; a later call makes them again."""
        if self._pool is not None:
            self._pool.close()
            self._pool = None
        if self._world is not None:
            self._world.close()
            self._world = None

    # --- --- --- --- --- STOW AND DRIVE --- --- --- --- ---

    def _stow(self, scene: Scene, part: GuidePart) -> Planned:
        """`stow`, raising."""
        if not part.stow:
            return Planned("not_planned", ARM_PLANNER, "no arm of the robot has stow joints")
        arms = [arm for arm, _goal in part.stow]
        goal = [value for _arm, joints in part.stow for value in joints]
        return self._plan_arms(scene, part.robot, arms, goal, 1, "no stow path")[0]

    def _drive(self, scene: Scene, serial: str, goal: tuple[float, float, float]) -> Planned:
        """`drive`, raising."""
        algorithm = self._algorithm
        planner = f"{BASE_PLANNER}.{algorithm.label}"
        snapshot, guessed = self._acting(scene, serial)
        config = next(robot for robot in self.robots if robot.serial == serial)
        # * As `BasePlannerPlugin.make_search`: the panel's margin, the follower model the robot's follower assumes.
        settings = replace(algorithm.settings(), margin=BASE_PLAN_DISTANCE)
        settings = replace(settings, follower_model=settings.follower_model or config.base_model)
        if self._world is None:
            self._world = PlanningWorld()
        start = floor_pose(snapshot.robots[robot_id(serial)].base)
        found = search_base(self._world, snapshot, serial, start, tuple(float(value) for value in goal), algorithm,
                            settings, threading.Event(), Debug())
        path, reason = found.result.path, found.result.reason
        if path is None:
            way = None if found.result.closest is None else np.array(found.result.closest, dtype=float)
            return Planned("failed", planner, reason if reason.startswith("no ") else f"no path: {reason}", tries=1,
                           note=found.result.detail, base=found.goal,
                           view=View(snapshot, robot_id(serial), goal=found.goal, way=way))
        notes = [f"{path.length:.2f} m, {path.duration:.1f} s, {algorithm.label}"
                 + (" (straight)" if found.result.direct else "")]
        notes += [found.moved] if found.moved else []
        notes += [f"keeps only {kept * 100:g} cm from {label}" for _id, label, kept in path.close[:1]]
        notes += _warnings(guessed, found.stand_ins)
        return Planned("solved", planner, tries=1, note="; ".join(notes), base=found.goal)

    # --- --- --- --- --- MOTION --- --- --- --- ---

    def _motion(self, scene: Scene, part: GuidePart, serial: str) -> Planned:
        """`motion`, raising: the arm planner first where it plans the part, else the motion planner."""
        live = scene.robots.get(robot_id(serial))
        # * The guide asks for a live robot; without a clock, one with nothing left to guess.
        if live is None or live.acting_problems():
            raise _Refused(f"{serial} is not live: plans start from the live robot only")
        found = self._on_arm_planner(scene, part, serial) if self.arm_planner and part.routine in FREE_MOVES else None
        return found if found is not None else self._on_motion_planner(scene, part, serial)

    def _on_arm_planner(self, scene: Scene, part: GuidePart, serial: str) -> Planned | None:
        """Plan a free move with the arm planner (`_plan_on_arm_planner`); None leaves it to the motion planner.

        None for a movement without arms, target poses or joint goal in the process. ! A goal or path not found is a
        failed answer, not None: the guide does not try the motion planner after it.
        """
        process = self.loaded.process
        action = process.actions[part.action]
        try:
            spec = classify(process, action, action.movements[part.movement_index], self.transfer_as_free)
        except UnknownMovement:
            return None
        if not spec.arms:
            return None
        arms = [arm.arm for arm in spec.arms]
        names = tuple(name for arm in spec.arms for name in arm.joints)
        authored = spec.ik_reference or {}
        reference = {name: authored[name] for name in names if name in authored}
        if part.routine in IK_GOALS:
            if any(arm.target is None for arm in spec.arms):
                return None
            solved, line = self._solve_goals(scene, serial, {arm.arm: arm.target for arm in spec.arms},
                                             reference or None)
            if solved is None:
                return Planned("failed", ARM_PLANNER, f"no goal at the live base (arm planner): {line}",
                               view=View(scene, robot_id(serial)))
            goal = [solved[name] for name in names]
            if part.routine is not Routine.SUPPORT_APPROACH:
                # * Each joint turned by whole turns to the value nearest the arms now, as the guide does.
                robot = scene.robots[robot_id(serial)]
                goal = unwrap_to_nearest(goal, [robot.joints[name] for name in names],
                                         *turn_limits(robot.model.urdf, names)).tolist()
        elif len(reference) == len(names):
            goal = [reference[name] for name in names]
        else:
            return None
        planned, path = self._plan_arms(scene, serial, arms, goal, AUTO_PLAN_TRIES, "no path (arm planner)")
        if path is None:
            return planned
        route = arm_path_route(action.robot, part.routine, names, path.waypoints, ARM_PLANNER,
                               goal_joints=dict(zip(names, goal)), timing=path.timing)
        return _timed(planned, route, part)

    def _on_motion_planner(self, scene: Scene, part: GuidePart, serial: str) -> Planned:
        """Plan the part's step with the motion planner, its goal solved at the live base first where it has one."""
        loaded, pool = self.loaded, self._mirrors()
        step = loaded.steps[loaded.index_of(part.action, part.step.primary)]
        request = MotionPlanRequest(loaded, step, scene, self.robots, transfer_as_free=self.transfer_as_free,
                                    ignore_built=False, obstacles_collide=True, ik_skip=0)
        goal_joints = None
        if part.routine in IK_GOALS:
            check = run_ik(pool, request, threading.Event(), self.log)
            if not check.ok:
                return Planned("failed", reason=f"no goal at the live base: {check.reason}",
                               view=View(scene, robot_id(serial)))
            goal_joints = dict(check.goal_joints)
        goals = live_goal_poses(loaded, part.action, step, part.routine, scene.robots[robot_id(serial)],
                                transfer_as_free=self.transfer_as_free, carried=None,
                                retreat_live_axis=RunSettings().retreat_live_axis, log_info=self.log,
                                log_warn=self.log)
        request = replace(request, goal_joints=goal_joints, goal_poses=goals)
        # * A free search is random: the guide plans again before it gives up.
        tries = AUTO_PLAN_TRIES if part.routine in FREE_SEARCHES else 1
        for made in range(1, tries + 1):
            route = run_plan(pool, request, threading.Event(), self.log)
            if route.ok:
                break
            if made < tries:
                self.log(f"no plan for {part.label} ({route.result.reason}); planning again, try {made + 1} of {tries}")
        if not route.ok:
            status = "not_planned" if route.result.status == "not_planned" else "failed"
            return Planned(status, route.planner, route.result.reason, tries=made, note="; ".join(route.warnings),
                           view=View(scene, robot_id(serial), goal_joints=goal_joints))
        trajectory = route.result.trajectory
        planned = Planned("solved", route.planner, tries=made,
                          note="; ".join([f"{route.waypoints} waypoints", *route.warnings]),
                          joints=dict(zip(trajectory.joint_names, trajectory.positions[-1])))
        return _timed(planned, route, part)

    # --- --- --- --- --- THE ARM PLANNER'S WORK --- --- --- --- ---

    def _plan_arms(self, scene: Scene, serial: str, arms: Sequence[str], goal: Sequence[float], tries: int,
                   failure: str) -> tuple[Planned, ArmPath | None]:
        """Search the arms' way to a joint goal as the arm planner plugin does (`make_search`), up to `tries` times.

        Args:
            scene: The world to plan in.
            serial: The robot.
            arms: Its arms searched together.
            goal: Six joint values per arm, radians, the arms after each other.
            tries: Searches before giving up.
            failure: What a failed answer's reason starts with, e.g. "no stow path".

        Returns:
            tuple[Planned, ArmPath | None]: The answer, and the path found.
        """
        snapshot, guessed = self._acting(scene, serial)
        stand_ins = with_stand_ins(snapshot, {robot_id(serial)})
        goal = np.array(goal, dtype=float)
        for made in range(1, tries + 1):
            result = plan_arms(self._mirrors().sync(stand_ins.scene, serial), stand_ins.scene, arms, goal,
                               threading.Event())
            if result.path is not None:
                break
            if made < tries:
                self.log(f"no path for {serial} ({result.reason}); planning again, try {made + 1} of {tries}")
        path = result.path
        if path is None:
            problem = problem_of(stand_ins.scene, serial, arms, goal, result) if result.detail else None
            names = [name for arm in arms for name in arm_joint_names(arm)]
            view = View(stand_ins.scene, robot_id(serial), goal_joints=dict(zip(names, goal.tolist())))
            return Planned("failed", ARM_PLANNER, f"{failure}: {result.reason}", tries=made, note=result.detail,
                           problem=problem, view=view), None
        notes = [f"{len(path.waypoints)} waypoints, {'straight' if result.direct else 'RRT'}, {path.duration:.1f} s"]
        # * A path keeping less than usual warns in the plugin: its commit's clearance is smaller too.
        notes += [path.margins.note()] if path.margin < ARM_MOVE.plan else []
        notes += _warnings(guessed, stand_ins.warnings)
        joints = {name: float(value) for name, value in zip(path.joint_names, path.waypoints[-1])}
        return Planned("solved", ARM_PLANNER, tries=made, note="; ".join(notes), joints=joints), path

    def _solve_goals(self, scene: Scene, serial: str, targets: Mapping[str, object],
                     reference: Mapping[str, float] | None) -> tuple[dict[str, float] | None, str]:
        """Joints putting each arm's tool0 at its pose, by IK at the base in the scene (`ArmPlannerPlugin._start_goal`).

        Returns:
            tuple: (joint name -> value for every arm in `targets`, or None; why there is none).
        """
        snapshot, _guessed = self._acting(scene, serial)
        planning = with_stand_ins(snapshot, {robot_id(serial)}).scene
        mirror = self._mirrors().sync(planning, serial)
        result = solve_ik(mirror, planning.robots[robot_id(serial)], targets, reference, log=self.log, skip=0)
        if result.joints is None:
            return None, f"no goal at the live base: {result.reason}"
        return {name: float(value) for name, value in result.joints.items()}, ""

    # --- --- --- --- --- HELPERS --- --- --- --- ---

    def _answer(self, plan: Callable[[], Planned]) -> Planned:
        """Run one call, timed; a refusal or anything raised becomes a failed answer with its text."""
        started = time.monotonic()
        try:
            planned = plan()
        except _Refused as refused:
            planned = Planned("failed", reason=str(refused))
        except Exception as error:
            planned = Planned("failed", reason=f"planning raised {error!r}")
        return replace(planned, seconds=time.monotonic() - started)

    def _acting(self, scene: Scene, serial: str) -> tuple[Scene, list[str]]:
        """The scene with the acting robot's unknown parts guessed (`with_guesses`), and what was guessed.

        Raises:
            _Refused: If the robot is not in the scene.
        """
        own = robot_id(serial)
        if own not in scene.robots:
            raise _Refused(f"{short_serial(serial)} can't be planned for: it is not in the scene")
        snapshot, guessed = with_guesses(scene, own)
        problems = snapshot.robots[own].acting_problems()
        if problems:
            raise _Refused(f"{short_serial(serial)} can't be planned for: {'; '.join(problems)}")
        return snapshot, guessed

    def _mirrors(self) -> MirrorPool:
        """The arm mirrors, made on first use."""
        if self._pool is None:
            self._pool = MirrorPool()
            self._pool.log = self.log
        return self._pool


def _timed(planned: Planned, route: RouteResult, part: GuidePart) -> Planned:
    """`planned`, or a failed answer if its route can't be timed for the part's default motion time, as the guide."""
    timed = timed_route(route, DEFAULT_TRAJ_TIME.get(part.routine, 10.0))
    return replace(planned, status="failed", reason=timed, joints=None) if isinstance(timed, str) else planned


def _warnings(guessed: Sequence[str], stand_ins: Sequence[str]) -> list[str]:
    """What a plan warns about: the acting robot's parts guessed, the other robots planned around as stand-ins."""
    return ([f"planned from a guess: {'; '.join(guessed)}"] if guessed else []) + list(stand_ins)
