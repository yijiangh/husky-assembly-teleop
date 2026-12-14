"""
The wiggle on a robot: check its sweep, send its commands every tick, record it, estimate the turning centre.

Any plugin may run it inside one of its tasks (`run_wiggle`); the arms keep their pose throughout. A run is saved in the
wiggle's own recordings folder (`save_run`), with or without its recording.
"""

from __future__ import annotations

import asyncio
import math
from contextlib import nullcontext
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path
from typing import TYPE_CHECKING, Collection, ContextManager, Mapping, Sequence

import numpy as np

from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.process.types import GROUND_PREFIX
from ...config import short_serial
from ...drive import environment, started_at
from ...plugin_api import signals
from ...plugin_api.concurrency import WaitTimeout
from ...robot_interface.base import PLATFORM_VELOCITY_CONTROLLER, live_report
from ...robot_interface.mocap_state import pose_lost
from ...robot_interface.robot_lease import NotLeased
from ...robot_interface.soft_stop import MotionRefused
from ...ui.pose_input import yaw_from_xyzw
from ...world.base_collision import BaseCollisionWorld
from ...world.clearance import BASE_DRIVE, Clearance, ClearanceRefused, clearance_problem
from ...world.lab import is_floor
from ...world.stand_ins import with_stand_ins
from ..assembly_planning.joints import arm_joint_names
from ..planner.planner_service import PlannerService
from ..recordings.runs import run_folder, save_recording, write_description
from .wiggle import WiggleEstimate, WiggleSettings, estimate, ideal_poses

if TYPE_CHECKING:
    from scaffolding_assembly_core.scene import Scene
    from ...plugin_api.context import PluginContext
    from ...plugin_api.trace import Trace
    from ...robot_interface.base import BaseInterface
    from ...robot_interface.robot import HuskyRobotInterface

#: Seconds recorded after the last command, so the ramp-down is in the record.
RAMP_DOWN = 1.0
#: Seconds a Husky turns on after the command that stops it, measured on Cindy at 15 and 23°/s: a turn ends this long,
#: at the commanded rate, before its heading. A robot turning faster than commanded passes the heading by the rest.
COAST = 0.2
#: The sweep is checked further each way than the angle, by this share of it and this angle (radians): room for a
#: turn that coasts past its heading or loses its pose for a moment. A run that turns past it is stopped
#: (`checked_angle`).
SLACK_SHARE, SLACK = 0.2, math.radians(5.0)
#: The farthest a Husky's turning centre is taken to lie from its tracked point, metres.
MAX_CENTRE = 0.2
#: Recorded wiggles, under the Drive root, a folder per robot; ! create it in Drive, it is never created here.
RECORDING_FOLDER = Path("data_experiment/base_wiggle")


@dataclass
class WiggleRun:
    """One wiggle, filled in as it runs.

    Attributes:
        serial: The robot.
        settings: How far and fast it turns.
        outcome: "done", or why not: "not sent: ...", "not driven: ...", "aborted: ...", "stopped", "soft stopped: ...".
        estimate: What it measured; None unless done.
        arms: Each arm's joints (URDF name -> radians) at the start, None for an arm not known.
        recording: The base's mocap poses, the twists sent, wheel odometry and the arms' joints; None before the start.
        started: Local time of the start, as base_exp's runs write it.
        simulated: Whether the base was a simulation.
    """

    serial: str
    settings: WiggleSettings
    outcome: str = "not started"
    estimate: WiggleEstimate | None = None
    arms: dict[str, dict[str, float] | None] = field(default_factory=dict)
    recording: Trace | None = None
    started: str = ""
    simulated: bool = False

    def description(self) -> dict:
        """What experiment.json holds: robot, start, settings, arms, outcome and the estimate (NaN as None)."""
        found = None if self.estimate is None else {
            name: None if isinstance(value, float) and not math.isfinite(value) else value
            for name, value in asdict(self.estimate).items()}
        return {"robot": self.serial, "started": self.started, **environment(self.simulated),
                "settings": asdict(self.settings), "arm_joints": self.arms, "outcome": self.outcome,
                "estimate": found}


async def run_wiggle(ctx: PluginContext, run: WiggleRun, unknown_robots: Collection[str] = ()) -> WiggleRun:
    """Turn the robot through the wiggle where it stands, and fill in `run`; returns it.

    It holds the robot's lease (the caller's, else its own) and a strict `BASE_DRIVE` clearance: every arm must be
    measured, a start that close is refused before anything is sent. It stops with a zero twist on mocap lost, the
    e-stop, the velocity controller not running, the follower driving a path, a heading past the checked sweep, a
    soft stop or a cancel.

    - ! Only inside a task of the calling plugin; check the sweep first (`sweep_problem`).
    - ! On a cancel it raises CancelledError, `run` filled in as far as it got: keep `run` to read it then.

    Args:
        ctx: The calling plugin's context.
        run: The robot and settings; filled in here.
        unknown_robots: Other robots that may be unknown, by id (`ClearanceRefused` otherwise).
    """
    robot = ctx.world.robots[run.serial]
    base = robot.base
    run.started, run.simulated, run.arms = started_at(), base.simulation is not None, arm_joints(robot)
    pose, twist = signals.base_floor_pose(robot, every_message=True), signals.twist_sent(robot)
    clearance: Clearance | None = None
    # * Whether this run holds the robot's lease: only then may its final zero twist go out.
    held = False
    try:
        if problem := run.settings.problem or _following(ctx, base):
            run.outcome = f"not sent: {problem}"
            return run
        with _leased(ctx, robot):
            held = True
            with ctx.record(signals.base_floor_pose(robot), pose, twist, signals.wheel_odometry(robot, True),
                            *(signals.joints(arm) for arm in robot.arms.values())) as rec, \
                    ctx.clearance([run.serial], BASE_DRIVE.stop, unknown_robots=unknown_robots, refuse_first=True,
                                  check_self=False) as clearance:
                # * Arms holding still cannot come closer to the rest of the robot: no check against itself.
                run.recording = rec
                await PlannerService.first_check(ctx, clearance)
                run.outcome = "running"
                try:
                    run.outcome = await _drive(ctx, base, run.settings)
                except MotionRefused as refused:  # soft stopped or lease lost: nothing more went out
                    run.outcome = f"aborted: {refused}"
                base.send_twist(0.0, 0.0, require_controller=False)
                await ctx.sleep(RAMP_DOWN)
        if run.outcome == "done":
            run.estimate = estimate(rec.stamps(pose.key), rec.values(pose.key), rec.times(twist.key),
                                    rec.values(twist.key)[:, 1])
    except (ClearanceRefused, WaitTimeout, NotLeased) as refused:  # * nothing was sent
        run.outcome = f"not sent: {refused}"
    except asyncio.CancelledError:
        run.outcome = _stopped(clearance)
        raise
    finally:
        if held:
            base.send_twist(0.0, 0.0, require_controller=False)
        ctx.log_info(f"wiggle on {run.serial}: {run.outcome}")
    return run


def sweep_problem(snapshot: Scene, serial: str, settings: WiggleSettings) -> str:
    """Why the robot may not turn where it stands, or "": what it comes too close to turning to `checked_angle`.

    The whole robot counts, arms and what it holds included; its arms must be measured, other robots not measured
    count as their stand-ins. The margin is the clearance's stop plus how far the tracked point may wander about a
    turning centre MAX_CENTRE off it; the floor and the process's ground keep the stop alone, a turn on the spot
    changes no height.
    ! Blocking, a PyBullet mirror of its own: run it on a worker (`ctx.run_in_thread`).
    """
    return sweep_problems(snapshot, serial, settings)[0]


def sweep_problems(snapshot: Scene, serial: str, settings: WiggleSettings,
                   stands: Sequence[tuple[float, float, float]] | None = None,
                   joints: Mapping[str, float] | None = None) -> list[str]:
    """`sweep_problem` for the robot standing at each of some floor poses, one answer each; one mirror for all.

    For asking whether a wiggle has room where the robot is not yet: everything else counts where it is now.
    ! Blocking, as `sweep_problem`.

    Args:
        snapshot: The scene.
        serial: The robot.
        settings: The wiggle's.
        stands: (x, y, yaw) of the base, metres and radians; None: only where it stands.
        joints: Joint name -> radians the robot has while it turns, over its own; None: as it is.
    """
    count = 1 if stands is None else len(stands)
    if settings.problem:
        return [settings.problem] * count
    own = robot_id(serial)
    if problem := clearance_problem(snapshot.robots.get(own)):
        return [f"robot {short_serial(serial)} cannot be checked: {problem}"] * count
    scene = turning_scene(snapshot, own, joints)
    robot = scene.robots[own]
    checked = replace(settings, angle=checked_angle(settings))
    margin = sweep_margin(settings)
    if stands is None:
        stands = [(robot.base.position[0], robot.base.position[1], yaw_from_xyzw(robot.base.orientation))]
    turns = []
    for anchor in stands:
        _, poses = ideal_poses(checked, anchor)
        turns.append(poses[np.unique(poses[:, 2].round(4), return_index=True)[1]])
    problems = [""] * len(turns)
    world = BaseCollisionWorld()
    try:
        # * Everything but the floor and the process's ground at the full margin, then those too at the stop.
        standing = {body_id: body for body_id, body in scene.bodies.items()
                    if not (is_floor(body_id) or body.label.startswith(GROUND_PREFIX))}
        for checked_scene, kept in ((replace(scene, bodies=standing), margin), (scene, BASE_DRIVE.stop)):
            world.sync(checked_scene)
            for index, poses in enumerate(turns):
                hit = world.path_hit(own, poses, kept) if not problems[index] else None
                if hit is not None:
                    problems[index] = f"the turn comes within {kept * 100:.0f} cm of {hit.name(hit.pairs[0][1])}"
    finally:
        world.close()
    return problems


def turning_scene(snapshot: Scene, own: str, joints: Mapping[str, float] | None = None) -> Scene:
    """The scene robot `own`'s turn is checked in: the other robots as their stand-ins, its own joints over `joints`."""
    scene = with_stand_ins(snapshot, {own}).scene
    if not joints:
        return scene
    robot = scene.robots[own]
    return replace(scene, robots={**scene.robots, own: replace(robot, joints={**robot.joints, **joints})})


def sweep_margin(settings: WiggleSettings) -> float:
    """How far the checked turn keeps from everything standing, metres: the stop, and the tracked point's wander."""
    return BASE_DRIVE.stop + 2 * MAX_CENTRE * math.sin(checked_angle(settings) / 2)


def checked_angle(settings: WiggleSettings) -> float:
    """How far the turn may go each way from the start heading, radians: the angle, SLACK_SHARE of it, and SLACK."""
    return settings.angle * (1.0 + SLACK_SHARE) + SLACK


def save_run(recordings: Path, run: WiggleRun, file_format: str = "npz", recording: bool = True) -> Path:
    """Save a run into a new folder under `recordings`/<robot>: experiment.json, and its recording if `recording`.

    Returns the folder.

    Raises:
        OSError: If `recordings` is missing (made in Drive, never here) or a file cannot be written.
    """
    folder = run_folder(recordings, run.serial, "wiggle", "sim" if run.simulated else "real")
    write_description(folder, run.description())
    if recording and run.recording is not None:
        save_recording(folder, run.recording, run.serial, file_format=file_format)
    return folder


async def _drive(ctx: PluginContext, base: BaseInterface, settings: WiggleSettings) -> str:
    """Send the schedule's command every tick, each turn until its heading is measured: "done", or why it ended early.

    A turn ends COAST short of its heading (left by the angle, right by the angle, back at the start) or after its
    scheduled time, whichever comes first: a robot turning faster than commanded turns no further, one that stalls
    still ends. The measured heading may never leave the sweep checked (`checked_angle` each way).

    Raises:
        MotionRefused: If the robot is soft stopped or its lease lost.
    """
    limit = checked_angle(settings)
    turned, previous, goal, end = 0.0, None, 0.0, ctx.now()
    for length, w in settings.schedule:
        goal += length * w
        end += length
        while ctx.now() < end:
            if base.state.estopped:
                return "aborted: the e-stop is engaged"
            if lost := pose_lost(base.mocap_id, base.state, ctx.now()):
                # * The clearance, the turns' ends and the heading limit need the pose.
                return f"aborted: mocap lost ({lost})"
            yaw = yaw_from_xyzw(base.state.orientation)
            turned += 0.0 if previous is None else math.remainder(yaw - previous, 2 * math.pi)
            previous = yaw
            if abs(turned) > limit:
                return (f"aborted: turned {math.degrees(turned):.0f}° from the start, past the checked "
                        f"±{math.degrees(limit):.0f}°")
            if following := _following(ctx, base):
                return f"aborted: {following}"
            if w and (goal - turned) * math.copysign(1.0, w) <= COAST * settings.rate:
                end = ctx.now()  # * the stand after it starts now
                break
            if not base.send_twist(0.0, w):
                problem = base.controllers.running_problem(PLATFORM_VELOCITY_CONTROLLER)
                return f"not driven: {problem or 'the base refused the twist'}"
            await ctx.next_tick()
    return "done"


def _following(ctx: PluginContext, base: BaseInterface) -> str:
    """Say so if the follower's live report says it follows a path (another monitor may have sent one), else ""."""
    follower = live_report(base.state.follower, ctx.now())
    return "the follower is following a path" if follower is not None and follower.state == "following" else ""


def _leased(ctx: PluginContext, robot: HuskyRobotInterface) -> ContextManager:
    """The robot's lease for the run: nothing more if the running code holds it already, else its own."""
    if robot.lease_slot.problem() is None:
        return nullcontext()
    return ctx.lease_robots([robot.config.serial], "wiggle")


def arm_joints(robot: HuskyRobotInterface) -> dict[str, dict[str, float] | None]:
    """Each arm's joints now, URDF name -> radians; None for an arm whose six joints are not all known."""
    joints = {}
    for name, arm in robot.arms.items():
        vector = arm.joint_vector()
        joints[name] = None if vector is None else dict(zip(arm_joint_names(name), map(float, vector)))
    return joints


def _stopped(clearance: Clearance | None) -> str:
    """The outcome of a cancelled run: by the operator or a soft stop, or by its clearance."""
    if clearance is None or clearance.problem is None:
        return "stopped"
    if clearance.refused:
        return f"not sent: starts too close ({clearance.problem})"
    return f"soft stopped: too close ({clearance.problem})"
