"""
The wiggle on a robot: check its sweep, send its commands open loop every tick, record it, estimate the turning centre.

Any plugin may run it inside one of its tasks (`run_wiggle`); the arms keep their pose throughout. A run is saved, if
wanted, like base_exp's runs (`save_run`).
"""

from __future__ import annotations

import asyncio
import math
from contextlib import nullcontext
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Collection, ContextManager

import numpy as np

from scaffolding_assembly_core.ids import robot_id
from ...drive import environment, started_at
from ...plugin_api import signals
from ...plugin_api.concurrency import WaitTimeout
from ...robot_interface.base import PLATFORM_VELOCITY_CONTROLLER
from ...robot_interface.mocap_state import pose_lost
from ...robot_interface.robot_lease import NotLeased
from ...robot_interface.soft_stop import MotionRefused
from ...ui.pose_input import yaw_from_xyzw
from ...world.base_collision import BaseCollisionWorld
from ...world.clearance import BASE_DRIVE, Clearance, ClearanceRefused
from ...world.stand_ins import with_stand_ins
from ..assembly_planning.joints import arm_joint_names
from ..planner.planner_service import PlannerService
from ..recordings.runs import run_folder, save_recording, write_description
from .wiggle import WiggleEstimate, WiggleSettings, command_at, estimate, ideal_poses

if TYPE_CHECKING:
    from scaffolding_assembly_core.scene import Scene
    from ...plugin_api.context import PluginContext
    from ...plugin_api.trace import Trace
    from ...robot_interface.base import BaseInterface
    from ...robot_interface.robot import HuskyRobotInterface

#: Seconds recorded after the last command, so the ramp-down is in the record.
RAMP_DOWN = 1.0
#: The ideal sweep keeps this far from everything, metres: the clearance's 5 cm stop, plus about 8 cm the tracked
#: point wanders when the robot turns ±45° about a point 10 cm off it.
SWEEP_CLEARANCE = 0.15
#: Recorded wiggles go with base_exp's runs, under the Drive root, as the experiment EXPERIMENT.
RECORDING_FOLDER, EXPERIMENT = Path("data_experiment/base_exp"), "wiggle"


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
    measured, a start that close is refused before anything is sent. It stops with a zero twist on MoCap lost, the
    e-stop, the velocity controller not running, a soft stop or a cancel.

    - ! Only inside a task of the calling plugin; check the sweep first (`sweep_problem`).
    - ! On a cancel it raises CancelledError, `run` filled in as far as it got: keep `run` to read it then.

    Args:
        ctx: The calling plugin's context.
        run: The robot and settings; filled in here.
        unknown_robots: Other robots that may be unknown, by id (`ClearanceRefused` otherwise).
    """
    robot = ctx.world.robots[run.serial]
    base = robot.base
    run.started, run.simulated, run.arms = started_at(), base.simulation is not None, _arm_joints(robot)
    pose, twist = signals.base_floor_pose(robot, every_message=True), signals.twist_sent(robot)
    clearance: Clearance | None = None
    try:
        with _leased(ctx, robot), \
                ctx.record(signals.base_floor_pose(robot), pose, twist, signals.wheel_odometry(robot, True),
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
        base.send_twist(0.0, 0.0, require_controller=False)
        ctx.log_info(f"wiggle on {run.serial}: {run.outcome}")
    return run


def sweep_problem(snapshot: Scene, serial: str, settings: WiggleSettings, margin: float = SWEEP_CLEARANCE) -> str:
    """What the robot, arms and what it holds included, comes within `margin` of turning ideally where it stands; "".

    Other robots not measured count as their stand-ins. ! Blocking, a PyBullet mirror of its own: run it on a worker
    (`ctx.run_in_thread`).
    """
    own = robot_id(serial)
    scene = with_stand_ins(snapshot, {own}).scene
    robot = scene.robots.get(own)
    if robot is None:
        return f"{serial} is not in the scene"
    anchor = (robot.base.position[0], robot.base.position[1], yaw_from_xyzw(robot.base.orientation))
    _, poses = ideal_poses(settings, anchor)
    poses = poses[np.unique(poses[:, 2].round(4), return_index=True)[1]]
    world = BaseCollisionWorld()
    try:
        world.sync(scene)
        hit = world.path_hit(own, poses, margin)
    finally:
        world.close()
    return "" if hit is None else f"the turn comes within {margin * 100:.0f} cm of {hit.name(hit.pairs[0][1])}"


def save_run(recordings: Path, run: WiggleRun, file_format: str = "npz") -> Path:
    """Save a run into a new folder under `recordings`/EXPERIMENT: experiment.json and its recording; returns that.

    Raises:
        OSError: If `recordings` is missing (made in Drive, never here) or a file cannot be written.
    """
    folder = run_folder(recordings, EXPERIMENT, run.serial, "wiggle", "sim" if run.simulated else "real")
    write_description(folder, run.description())
    if run.recording is not None:
        save_recording(folder, run.recording, run.serial, file_format=file_format)
    return folder


async def _drive(ctx: PluginContext, base: BaseInterface, settings: WiggleSettings) -> str:
    """Send the schedule's command every tick until its end: "done", or why it ended early.

    Raises:
        MotionRefused: If the robot is soft stopped or its lease lost.
    """
    start = ctx.now()
    while (elapsed := ctx.now() - start) < settings.duration:
        if base.state.estopped:
            return "aborted: the e-stop is engaged"
        if lost := pose_lost(base.mocap_id, base.state, ctx.now()):
            # * Open loop, but the clearance needs the pose.
            return f"aborted: mocap lost ({lost})"
        if not base.send_twist(*command_at(settings, elapsed)):
            problem = base.controllers.running_problem(PLATFORM_VELOCITY_CONTROLLER)
            return f"not driven: {problem or 'the base refused the twist'}"
        await ctx.next_tick()
    return "done"


def _leased(ctx: PluginContext, robot: HuskyRobotInterface) -> ContextManager:
    """The robot's lease for the run: nothing more if the running code holds it already, else its own."""
    if robot.lease_slot.problem() is None:
        return nullcontext()
    return ctx.lease_robots([robot.config.serial], "wiggle")


def _arm_joints(robot: HuskyRobotInterface) -> dict[str, dict[str, float] | None]:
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
