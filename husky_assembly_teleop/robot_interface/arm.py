"""
One UR arm: its measured state, its controllers, and commanding it.

Each command checks the running controller and its inputs itself before sending.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Sequence

import numpy as np
from builtin_interfaces.msg import Duration
from crl_husky_msgs.msg import ArmStatus
from geometry_msgs.msg import PoseStamped, WrenchStamped
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Header
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from ur_msgs.msg import IOStates

from ..config import ArmConfig
from .stream_stats import StreamStats
from .connections import RosConnections
from .controller_manager import ControllerManagerInterface, ControllerManagerState
from .end_effectors import EndEffector, EndEffectorState, make_end_effector
from .event import Event
from scaffolding_assembly_core.geometry import Pose, compose, invert
from scaffolding_assembly_core.urdf import UR_JOINT_NAMES
from .simulated_parts import SimulatedPart
from .refusal import Refusal
from .robot_lease import LeaseSlot, held_leases
from .soft_stop import SoftStopLatch
from .tool_step import TOOL_JOG_LEAD, TOOL_JOG_MAX_JOINT_SPEED, tool_step_target
from .ur_frames import BASE_LINK_FROM_UR_BASE

# ? qos_profile_sensor_data but deeper, to hold one tick of samples: 100 covers 500 Hz for 200 ms.
RECORDED_QOS = QoSProfile(depth=100, reliability=qos_profile_sensor_data.reliability,
                          durability=qos_profile_sensor_data.durability,
                          history=qos_profile_sensor_data.history)

#: joint_states per second the robot's rate limiter sends (crl_husky rate_limiter DEFAULT_RATE).
JOINT_STATES_RATE = 50.0

SCALED_JOINT_TRAJECTORY_CONTROLLER = "scaled_joint_trajectory_controller"
CARTESIAN_COMPLIANCE_CONTROLLER = "cartesian_compliance_controller"
#: UR freedrive: the arm can be pushed by hand, only while it keeps hearing from us (FREE_DRIVE_HEARTBEAT).
#: ? The tool's button chord runs free drive on the robot (crl_husky onboard/free_drive_buttons.py), not here.
FREE_DRIVE_CONTROLLER = "free_drive_controller"
#: The controllers an arm switches between, only one at a time.
ARM_CONTROLLERS = (SCALED_JOINT_TRAJECTORY_CONTROLLER, CARTESIAN_COMPLIANCE_CONTROLLER, FREE_DRIVE_CONTROLLER)
#: Seconds between "keep free drive on" messages while free drive is requested. The controller ends free drive
#: after 1 s without one (inactive_timeout in crl_husky ur_controllers.yaml), so a lost link or a dead
#: monitor ends it too.
FREE_DRIVE_HEARTBEAT = 0.2
#: How long one `request_free_drive` keeps free drive on, seconds: a held button reports at 20 Hz.
FREE_DRIVE_REQUEST_TTL = 0.25
#: multi_arm_safety_sync status older than this, seconds, counts as unknown.
SYNC_STATUS_MAX_AGE = 3.0

#: Largest gap, radians per joint, between the arm and a trajectory's first waypoint: it runs at time 0, so any gap
#: is a jump. Start from `joint_vector()`, as `send_joint_move` does.
START_TOLERANCE = 0.01
#: Largest gap, metres, between the TCP and a cartesian target.
CARTESIAN_START_TOLERANCE = 0.05
#: Largest turn, radians, between the TCP and a cartesian target; more means a wrong frame.
CARTESIAN_START_ANGLE_TOLERANCE = np.radians(5.0)

# ! Our own guards: the trajectory controller does not check the start, speeds or joint limits.
#: Joint limits of the UR5e, radians, UR_JOINT_NAMES order. +-360 deg except the elbow.
UR_JOINT_LIMITS = np.radians([360.0, 360.0, 180.0, 360.0, 360.0, 360.0])
#: Fastest any joint may be asked to move, rad/s; catches a wrong duration or units.
TRAJECTORY_MAX_JOINT_SPEED = np.radians(60.0)
#: Joint state older than this, seconds, is too old to trust.
JOINT_STATE_MAX_AGE = 0.5
#: The same for a robot that only has to keep standing still while another one moves: crowded wifi is silent this long.
#: ! Only while a motion runs, never to start one: until it has passed, a push or a jog of that robot goes unseen.
STANDING_STATE_MAX_AGE = 2.0
#: Largest joint acceleration, rad/s^2.
TRAJECTORY_MAX_JOINT_ACCELERATION = np.radians(120.0)
#: Upper bounds on one trajectory.
TRAJECTORY_MAX_DURATION = 300.0
TRAJECTORY_MAX_WAYPOINTS = 10_000
#: A trajectory is refused if the arm moved within this many seconds (it would jump in velocity).
MOVING_WITHIN = 0.5
#: Largest step, metres and radians, between Cartesian targets sent within CARTESIAN_STEP_WINDOW seconds.
CARTESIAN_MAX_STEP = 0.01
CARTESIAN_MAX_STEP_ANGLE = np.radians(3.0)
CARTESIAN_STEP_WINDOW = 0.5
#: Frame of a target wrench. The controller always reads it in the tool frame (`hand_frame_control`).
TARGET_WRENCH_FRAME = "tool0"
#: Largest target force (N) and torque (N m) `send_target_wrench` sends.
MAX_TARGET_FORCE = 50.0
MAX_TARGET_TORQUE = 5.0
#: The compliance controller's translational stiffness parameters, N/m, along tool0's x, y and z.
STIFFNESS_PARAMETERS = ("stiffness.trans_x", "stiffness.trans_y", "stiffness.trans_z")
#: Stiffness `request_stiffness` sends, N/m, at least and at most.
STIFFNESS_LIMITS = (50.0, 5000.0)
#: Shortest time `hold` takes to brake to a standstill, seconds; faster joints brake longer, at
#: TRAJECTORY_MAX_JOINT_ACCELERATION.
HOLD_DURATION = 0.2
#: A joint that moved further than this, radians, since motion was last seen counts as motion.
MOTION_THRESHOLD = 1e-2
#: Seconds without motion after which the arm counts as done executing.
STILL_AFTER = 1.0
#: Finer than MOTION_THRESHOLD, for telling whether an arm moves at all: a joint further than this, radians, from
#: where slight motion was last seen, or a reported joint speed over SLIGHT_SPEED, rad/s (`last_slight_motion_time`).
SLIGHT_MOTION = 1e-3
SLIGHT_SPEED = 1e-2

#: Defaults for `joint_move`: never faster than this on any joint, rad/s ...
JOINT_MOVE_MAX_SPEED = np.radians(20.0)
#: ... and never quicker than this, seconds, however small the move.
JOINT_MOVE_MIN_DURATION = 5.0
#: Seconds between waypoints of a joint move.
JOINT_MOVE_WAYPOINT_SPACING = 0.2
#: Defaults for `joint_jog`: fastest speed, rad/s, and the time to reach it from rest, seconds.
JOG_MAX_SPEED = JOINT_MOVE_MAX_SPEED
JOG_RAMP = 0.5
#: Farthest one jog moves its joint, radians. ! Also how far it runs on if the monitor dies mid-press.
JOG_DISTANCE = np.radians(30.0)
#: A jog stops this short of its joint's limit, radians.
JOG_LIMIT_MARGIN = np.radians(2.0)
#: Default peak acceleration of `joint_path_move` on any joint, rad/s^2: half the trajectory limit, for margin.
JOINT_PATH_MAX_ACCELERATION = TRAJECTORY_MAX_JOINT_ACCELERATION / 2
#: `send_tool_step`: fastest any joint moves, rad/s, and the shortest step, seconds.
TOOL_STEP_MAX_SPEED = np.radians(5.0)
TOOL_STEP_MIN_DURATION = 0.5


#: Defaults for `cartesian_move`: TCP speed, m/s ...
CARTESIAN_MOVE_MAX_SPEED = 0.05
#: ... TCP rotation speed, rad/s ...
CARTESIAN_MOVE_MAX_ROTATION_SPEED = np.radians(15.0)
#: ... and never quicker than this, seconds.
CARTESIAN_MOVE_MIN_DURATION = 5.0


def cartesian_move(start_position: Sequence[float], start_orientation: Sequence[float],
                   target_position: Sequence[float], target_orientation: Sequence[float],
                   max_speed: float = CARTESIAN_MOVE_MAX_SPEED,
                   max_rotation_speed: float = CARTESIAN_MOVE_MAX_ROTATION_SPEED,
                   min_duration: float = CARTESIAN_MOVE_MIN_DURATION):
    """A smooth straight-line TCP move with an even turn (slerp), from rest to rest, on `joint_move`'s cosine profile.

    ! No collision checking, and joints can still move fast near a singularity. For watched moves only.

    Args:
        start_position: TCP position now, metres, in the arm's base_link frame.
        start_orientation: TCP orientation now, quaternion (x, y, z, w).
        target_position: Where the TCP should end, same frame.
        target_orientation: How it should end up turned, quaternion (x, y, z, w).
        max_speed: Peak TCP speed, m/s.
        max_rotation_speed: Peak TCP rotation speed, rad/s.
        min_duration: Shortest allowed duration, seconds.

    Returns:
        tuple[float, Callable]: The duration T in seconds, and `sample(t)`, the
            (position, quaternion) t seconds after the start (the target beyond T).
    """
    start = Pose.from_arrays(start_position, start_orientation)
    target = Pose.from_arrays(target_position, target_orientation)
    delta = np.subtract(target.position, start.position)
    angle = float((Rotation.from_quat(start.orientation).inv() * Rotation.from_quat(target.orientation)).magnitude())
    duration = max(min_duration, np.pi / 2 * float(np.linalg.norm(delta)) / max_speed,
                   np.pi / 2 * angle / max_rotation_speed)

    def sample(t: float) -> tuple[np.ndarray, np.ndarray]:
        """(position, quaternion) at t seconds after the start."""
        pose = pose_between(start, target, (1.0 - np.cos(np.pi * min(max(t / duration, 0.0), 1.0))) / 2.0)
        return np.asarray(pose.position), np.asarray(pose.orientation)

    return duration, sample


def pose_between(start: Pose, end: Pose, fraction: float) -> Pose:
    """The pose `fraction` of the way from `start` to `end`: the position on the straight line, the turn by slerp.

    Args:
        start: The pose at 0.
        end: The pose at 1.
        fraction: How far along, 0 to 1.
    """
    first = Rotation.from_quat(start.orientation)
    turn = (first.inv() * Rotation.from_quat(end.orientation)).as_rotvec()
    position = np.add(start.position, fraction * np.subtract(end.position, start.position))
    return Pose.from_arrays(position, (first * Rotation.from_rotvec(fraction * turn)).as_quat())


def joint_move(start: Sequence[float], target: Sequence[float],
               max_speed: float = JOINT_MOVE_MAX_SPEED,
               min_duration: float = JOINT_MOVE_MIN_DURATION) -> tuple[np.ndarray, np.ndarray, float]:
    """A smooth straight-line joint-space move, from rest to rest; all joints start and stop together.

    Every joint follows s(t) = (1 - cos(pi t / T)) / 2.

    ! No collision checking. For watched moves only.

    Args:
        start: Joint angles now, radians, UR_JOINT_NAMES order.
        target: Joint angles to end at, same order.
        max_speed: Peak speed allowed on any joint, rad/s.
        min_duration: Shortest allowed duration, seconds.

    Returns:
        tuple[np.ndarray, np.ndarray, float]: Evenly spaced waypoint positions (N x 6), their velocities
            (N x 6), and the duration T in seconds.
    """
    start, target = np.asarray(start, dtype=float), np.asarray(target, dtype=float)
    delta = target - start
    duration = max(min_duration, np.pi / 2 * float(np.max(np.abs(delta))) / max_speed)
    count = max(2, int(np.ceil(duration / JOINT_MOVE_WAYPOINT_SPACING)) + 1)
    phase = np.linspace(0.0, np.pi, count)[:, None]           # pi * t / T
    positions = start + (1.0 - np.cos(phase)) / 2.0 * delta
    velocities = np.pi / (2.0 * duration) * np.sin(phase) * delta
    return positions, velocities, duration


def joint_jog(start: Sequence[float], joint: int, direction: float,
              speed: float = JOG_MAX_SPEED) -> tuple[np.ndarray, np.ndarray, float]:
    """A move of one joint that speeds up to `speed` in JOG_RAMP and comes to rest JOG_DISTANCE on; `hold` ends it early.

    ! No collision checking. For held buttons only: release must hold the arm.

    Args:
        start: Joint angles now, radians, UR_JOINT_NAMES order.
        joint: Index of the joint to move.
        direction: +1 or -1.
        speed: Top speed, rad/s.

    Returns:
        tuple[np.ndarray, np.ndarray, float]: Waypoint positions (N x 6) evenly spaced in time, their velocities
            (N x 6), and the duration in seconds.

    Raises:
        ValueError: If the joint is already at its limit (less JOG_LIMIT_MARGIN) that way.
    """
    start = np.asarray(start, dtype=float)
    distance = min(JOG_DISTANCE, UR_JOINT_LIMITS[joint] - JOG_LIMIT_MARGIN - direction * start[joint])
    if distance <= 0.0:
        raise ValueError(f"{UR_JOINT_NAMES[joint]} is at its limit")
    acceleration = speed / JOG_RAMP
    # * Too short to reach `speed`: speed up and slow down straight away.
    speed = min(speed, float(np.sqrt(distance * acceleration)))
    ramp = speed / acceleration
    duration = distance / speed + ramp
    t = np.linspace(0.0, duration, max(2, int(np.ceil(duration / JOINT_MOVE_WAYPOINT_SPACING)) + 1))
    travelled = np.where(t < ramp, acceleration * t ** 2 / 2,
                         np.where(t < duration - ramp, speed * (t - ramp / 2),
                                  distance - acceleration * (duration - t) ** 2 / 2))
    positions = np.tile(start, (len(t), 1))
    positions[:, joint] += direction * travelled
    velocities = np.zeros_like(positions)
    velocities[:, joint] = direction * np.minimum.reduce([acceleration * t, np.full_like(t, speed),
                                                          acceleration * (duration - t)])
    return positions, velocities, float(duration)


def joint_path_move(points: Sequence[Sequence[float]], stops: Sequence[int] | None = None,
                    max_speed: float = JOINT_MOVE_MAX_SPEED,
                    max_acceleration: float = JOINT_PATH_MAX_ACCELERATION) -> tuple[np.ndarray, np.ndarray, float]:
    """A move along a joint-space polyline that comes to rest at `stops` and runs through every other point.

    Between two rests the arm follows the polyline on one cosine profile over its length, as `joint_move` does on a
    line. Each stretch lasts the fewest JOINT_MOVE_WAYPOINT_SPACING steps whose samples keep to both limits, so every
    rest is sampled exactly. ! Running through a sharp corner jerks the arm: round the corners, densely sampled, and
    rest at those left sharp.

    Args:
        points: Joint angles (n x 6), radians, UR_JOINT_NAMES order; the first is where the arm is now.
        stops: Indices of the points to rest at; the first and last always. None: every point, so the arm keeps to
            the straight segments and never cuts a corner.
        max_speed: Peak speed allowed on any joint, rad/s.
        max_acceleration: Peak acceleration allowed on any joint, rad/s^2.

    Returns:
        tuple[np.ndarray, np.ndarray, float]: Positions (N x 6) evenly spaced in time, their velocities (N x 6),
            and the duration in seconds.

    Raises:
        ValueError: If the points never move.
    """
    points = np.asarray(points, dtype=float)
    rests = sorted({0, len(points) - 1, *(range(len(points)) if stops is None else stops)})
    stretches = [points[a:b + 1] for a, b in zip(rests[:-1], rests[1:]) if np.any(points[a:b + 1] != points[a])]
    if not stretches:
        raise ValueError("the path does not move")
    positions, velocities = [points[:1]], [np.zeros((1, points.shape[1]))]
    for stretch in stretches:
        stretch_positions, stretch_velocities = _cosine_along(stretch, max_speed, max_acceleration)
        positions.append(stretch_positions[1:])
        velocities.append(stretch_velocities[1:])
    positions, velocities = np.concatenate(positions), np.concatenate(velocities)
    return positions, velocities, float((len(positions) - 1) * JOINT_MOVE_WAYPOINT_SPACING)


def _cosine_along(polyline: np.ndarray, max_speed: float,
                  max_acceleration: float) -> tuple[np.ndarray, np.ndarray]:
    """One rest-to-rest stretch of `joint_path_move`: samples JOINT_MOVE_WAYPOINT_SPACING apart, both ends at rest."""
    lengths = np.linalg.norm(np.diff(polyline, axis=0), axis=1)
    keep = np.concatenate([[True], lengths > 0.0])
    polyline, lengths = polyline[keep], lengths[lengths > 0.0]
    arc = np.concatenate([[0.0], np.cumsum(lengths)])
    directions = np.diff(polyline, axis=0) / lengths[:, None]
    span = arc[-1] * float(np.max(np.abs(directions)))
    # * On a line the cosine profile peaks at pi/2 span/T in speed and pi^2/2 span/T^2 in acceleration; bends need
    #   more time, found by measuring the samples as the arm's guards do.
    seconds = max(np.pi / 2 * span / max_speed, np.pi * np.sqrt(span / (2 * max_acceleration)))
    steps = max(int(np.ceil(seconds / JOINT_MOVE_WAYPOINT_SPACING - 1e-9)), 1)
    while True:
        phase = np.linspace(0.0, np.pi, steps + 1)
        travelled = arc[-1] * (1.0 - np.cos(phase)) / 2.0
        positions = np.column_stack([np.interp(travelled, arc, column) for column in polyline.T])
        segment = np.clip(np.searchsorted(arc, travelled, side="right") - 1, 0, len(directions) - 1)
        speed = arc[-1] * np.pi / (2.0 * steps * JOINT_MOVE_WAYPOINT_SPACING) * np.sin(phase)
        velocities = speed[:, None] * directions[segment]
        velocities[[0, -1]] = 0.0
        step = JOINT_MOVE_WAYPOINT_SPACING
        over_speed = max(float(np.max(np.abs(np.diff(positions, axis=0)))) / step,
                         float(np.max(np.abs(velocities)))) / max_speed
        over_acceleration = float(np.max(np.abs(np.diff(velocities, axis=0)))) / step / max_acceleration
        if steps >= 2:
            over_acceleration = max(over_acceleration, float(np.max(np.abs(np.diff(positions, n=2, axis=0))))
                                    / step ** 2 / max_acceleration)
        stretch = max(over_speed, np.sqrt(over_acceleration))
        if stretch <= 1.0 + 1e-9:
            return positions, velocities
        steps = max(steps + 1, int(np.ceil(steps * stretch)))


def flange_from_reported(position: Sequence[float], quaternion: Sequence[float],
                         pendant_tcp: Pose) -> tuple[np.ndarray, np.ndarray]:
    """Where tool0 is, in the controller's base_link, from the TCP the driver reports in UR Base.

    The report includes the pendant's TCP; the compliance controller moves tool0, so that TCP comes off.

    Args:
        position: Reported TCP position, metres, UR Base frame.
        quaternion: Its unit quaternion (x, y, z, w).
        pendant_tcp: The TCP set on the pendant, in tool0 (`ArmConfig.pendant_tcp`).

    Returns:
        tuple[np.ndarray, np.ndarray]: tool0's position and quaternion (x, y, z, w) in base_link.
    """
    reported = Pose.from_arrays(BASE_LINK_FROM_UR_BASE.apply(position),
                                (BASE_LINK_FROM_UR_BASE * Rotation.from_quat(quaternion)).as_quat())
    flange = compose(reported, invert(pendant_tcp))
    return np.array(flange.position), np.array(flange.orientation)


def cartesian_target_refusal(position: np.ndarray, orientation: np.ndarray,
                             tcp: tuple[np.ndarray, np.ndarray] | None = None,
                             previous: tuple[np.ndarray, np.ndarray] | None = None) -> str | None:
    """Why a Cartesian target must not go out, by the checks that need no clock and no arm; None if it may.

    - Always: 3 finite numbers and a finite unit quaternion.
    - With `tcp`: within CARTESIAN_START_TOLERANCE per axis and CARTESIAN_START_ANGLE_TOLERANCE of it.
    - With `previous`: within CARTESIAN_MAX_STEP and CARTESIAN_MAX_STEP_ANGLE of it.

    Args:
        position: The target, metres, in the arm's base_link.
        orientation: Its quaternion (x, y, z, w).
        tcp: The measured TCP (position, quaternion), same frame; None skips the checks against it.
        previous: The target sent just before (position, quaternion), same frame; None skips the step check.
    """
    if position.shape != (3,) or orientation.shape != (4,) or not (
            np.all(np.isfinite(position)) and np.all(np.isfinite(orientation))):
        return "position must be 3 finite numbers and orientation a finite quaternion"
    if abs(np.linalg.norm(orientation) - 1.0) > 1e-3:
        return "orientation is not a unit quaternion"
    if tcp is None:
        return None
    if not np.allclose(tcp[0], position, atol=CARTESIAN_START_TOLERANCE):
        return f"target too far from the TCP: {np.round(tcp[0], 3)} vs {np.round(position, 3)}"
    turn = (Rotation.from_quat(tcp[1]).inv() * Rotation.from_quat(orientation)).magnitude()
    if turn > CARTESIAN_START_ANGLE_TOLERANCE:
        return (f"target is turned {np.degrees(turn):.1f} deg from the TCP, over "
                f"{np.degrees(CARTESIAN_START_ANGLE_TOLERANCE):.0f} deg")
    if previous is None:
        return None
    step = float(np.linalg.norm(position - previous[0]))
    turn = float((Rotation.from_quat(previous[1]).inv() * Rotation.from_quat(orientation)).magnitude())
    if step > CARTESIAN_MAX_STEP or turn > CARTESIAN_MAX_STEP_ANGLE:
        return (f"jumps {step * 1e3:.1f} mm / {np.degrees(turn):.1f} deg from the target sent "
                f"just before; at most {CARTESIAN_MAX_STEP * 1e3:.0f} mm / "
                f"{np.degrees(CARTESIAN_MAX_STEP_ANGLE):.0f} deg per step")
    return None


def stiffness_values(answer: Any) -> list[float] | None:
    """The stiffness values of `ArmInterface.request_stiffness_values`'s answer, or None unless all are numbers."""
    values = getattr(answer, "values", None)
    if not values or len(values) != len(STIFFNESS_PARAMETERS):
        return None
    numbers = [value.double_value if value.type == ParameterType.PARAMETER_DOUBLE else
               value.integer_value if value.type == ParameterType.PARAMETER_INTEGER else None for value in values]
    return None if any(number is None for number in numbers) else [float(number) for number in numbers]


def parameters_taken(answer: Any) -> bool:
    """Whether `ArmInterface.request_stiffness`'s answer says every value was taken; False without one."""
    results = getattr(answer, "results", None)
    return bool(results) and all(result.successful for result in results)


@dataclass
class ArmState:
    """Measured state of one arm.

    Attributes:
        joint_positions: URDF joint name to position, radians. Empty until the first message.
        joint_velocities: URDF joint name to velocity, rad/s, where joint_states carry one.
        tcp_position: Position of tool0, the link the compliance controller moves, metres, in its `base_link`:
            the reported TCP with the pendant's TCP taken off (`flange_from_reported`). Commands use it.
        tcp_orientation: Its quaternion (x, y, z, w), same frame.
        tcp_raw_position: The TCP as the driver reports it, in the UR Base frame, with the pendant's TCP setting
            applied (`ArmConfig.pendant_tcp`, tool0 by default).
        tcp_raw_orientation: Its quaternion (x, y, z, w).
        tcp_update_time: ROS time of the last valid TCP pose, less how late it arrived, as `last_update_time`.
        sent_target_position: Last Cartesian target sent (commanded, not measured), same frame as `tcp_position`.
        sent_target_orientation: Its quaternion (x, y, z, w).
        sent_target_time: ROS time it was sent, seconds.
            ! In `cartesian_test_mode` these hold the target that *would* have been sent.
        wrench: Force/torque reading (fx, fy, fz, tx, ty, tz).
        wrench_update_time: ROS time it arrived, seconds.
        ft_zero_time: ROS time its sensor was last asked to zero, by anyone, seconds.
        digital_in: UR digital inputs by pin.
        is_executing: Whether the arm is moving under a trajectory we sent.
            ? Guessed from motion: True from sending until the joints have been still for STILL_AFTER.
            ! Not an arrival check: it clears during a slow move (the pendant's speed slider); compare the joints.
        controllers: The arm controller manager's state.

        * The fields below come from multi_arm_safety_sync (`on_sync_status`).
        status_update_time: ROS time of the last sync status, seconds. Older than SYNC_STATUS_MAX_AGE
            means the fields below are unknown.
        dashboard_up: Whether the arm's dashboard_client runs (False with fake hardware).
        dashboard_connected: Whether the dashboard is connected to the arm.
        safety_mode: UR SafetyMode constant, or None if unknown.
        robot_mode: UR RobotMode constant, or None if unknown. Only RUNNING means the arm can move.
        program_playing: Whether the pendant program plays; the arm follows ROS only while ros_control.urp plays.
        program_name: The loaded program's file name, or "".
        operational: The sync's verdict (connected, safety NORMAL, robot RUNNING); if any arm is not,
            the sync stops every arm.
        problem: What the sync says is wrong with this arm, or "".
        stop_reason: Why the sync last stopped every arm, or "".
        end_effector: State of the tool on its flange, or None for a bare arm.
        last_motion_time: ROS time the joints last moved or a trajectory was sent.
        last_slight_motion_time: ROS time any joint last moved by SLIGHT_MOTION, or reported a speed over
            SLIGHT_SPEED; catches the slow start and end of a move that `last_motion_time` misses.
        last_update_time: ROS time of the last joint_states, less how late it arrived (`StreamStats.lateness`).
        joint_states_stats: Rate and gaps of joint_states, to judge the wifi link.
    """

    joint_positions: dict[str, float] = field(default_factory=dict)
    joint_velocities: dict[str, float] = field(default_factory=dict)
    tcp_position: np.ndarray | None = None
    tcp_orientation: np.ndarray | None = None
    tcp_raw_position: np.ndarray | None = None
    tcp_raw_orientation: np.ndarray | None = None
    tcp_update_time: float | None = None
    sent_target_position: np.ndarray | None = None
    sent_target_orientation: np.ndarray | None = None
    sent_target_time: float | None = None
    wrench: np.ndarray | None = None
    wrench_update_time: float | None = None
    ft_zero_time: float | None = None
    digital_in: list[bool] | None = None
    is_executing: bool = False
    controllers: ControllerManagerState = field(default_factory=ControllerManagerState)
    status_update_time: float | None = None
    dashboard_up: bool = False
    dashboard_connected: bool = False
    safety_mode: int | None = None
    robot_mode: int | None = None
    program_playing: bool = False
    program_name: str = ""
    operational: bool = False
    problem: str = ""
    stop_reason: str = ""
    end_effector: EndEffectorState | None = None
    last_motion_time: float | None = None
    last_slight_motion_time: float | None = None
    last_update_time: float | None = None
    joint_states_stats: StreamStats = field(default_factory=StreamStats)


@dataclass(frozen=True)
class SentTrajectory:
    """A joint trajectory the monitor sent: the record of `ArmInterface.trajectories_sent`.

    Attributes:
        target: Joint angles it ends at, radians, UR_JOINT_NAMES order.
        duration: Seconds it takes.
        waypoints: Points in it.
        hold: 1 for the braking trajectory of `hold`, else 0.
        update_time: ROS time it was sent, seconds.
        stamp: The same; the monitor's clock.
        message: The JointTrajectory exactly as sent, or None.
    """

    target: np.ndarray
    duration: float
    waypoints: int
    hold: int
    update_time: float
    stamp: float
    message: Any = None


@dataclass(frozen=True)
class WrenchReading:
    """One force/torque reading as it arrived: the record of `ArmInterface.wrench_messages`.

    Attributes:
        wrench: (fx, fy, fz, tx, ty, tz), newtons and newton-metres.
        update_time: ROS time the monitor handled it, seconds.
        stamp: Time the driver stamped it, seconds on the robot's clock.
    """

    wrench: np.ndarray
    update_time: float
    stamp: float


@dataclass(frozen=True)
class SentZero:
    """A request to zero the force/torque sensor: the record of `ArmInterface.ft_zeros_sent`.

    Attributes:
        wrench: The reading just before, which the zero tares away, or None before any.
        update_time: ROS time it was sent, seconds.
        stamp: The same; the monitor's clock.
    """

    wrench: np.ndarray | None
    update_time: float
    stamp: float


@dataclass(frozen=True)
class SentTarget:
    """A TCP target the monitor sent the compliance controller: the record of `ArmInterface.targets_sent`.

    Attributes:
        position: In the arm's base_link, metres.
        orientation: Quaternion (x, y, z, w).
        hold: 1 for the target of `hold` (the measured TCP), else 0.
        update_time: ROS time it was sent, seconds.
        stamp: The same; the monitor's clock.
    """

    position: np.ndarray
    orientation: np.ndarray
    hold: int
    update_time: float
    stamp: float


@dataclass(frozen=True)
class SentWrench:
    """A target wrench the monitor sent, in tool0: the record of `ArmInterface.wrenches_sent`.

    Attributes:
        force: Newtons.
        torque: Newton-metres.
        update_time: ROS time it was sent, seconds.
        stamp: The same; the monitor's clock.
    """

    force: np.ndarray
    torque: np.ndarray
    update_time: float
    stamp: float


class ArmInterface:
    """ROS2 interface to one UR arm and the tool on its flange.

    Attributes:
        config: This arm's configuration.
        state: Measured state, written only by callbacks.
        controllers: Tracks and switches this arm's controllers.
        end_effector: The tool on its flange, or None for a bare arm.
        trajectories_sent: Fired with each `SentTrajectory`, holds and multi-arm messages (one per arm) included;
            not for the braking the robot's arm relay sends (`HuskyRobotInterface.holds_asked`).
        targets_sent: Fired with each `SentTarget`, holds included; none in test mode, where nothing is sent.
        wrenches_sent: Fired with each `SentWrench`, the zero wrench of a hold included.
        stiffness_unrestored: The stiffness to set back after a part changed it, until the controller confirms it.

    ! Every motion command and controller switch but `hold` needs the robot's lease, else raises NotLeased
      (`robot_lease.py`); while the robot is soft stopped, they raise RobotStopped (`soft_stop.py`), except
      `clear_target_wrench`, which needs only the lease.
    * A command refused without raising leaves its reason in `last_refusal`, for panels.
    """

    #: The last command refused without raising, or None.
    last_refusal: Refusal | None = None

    stiffness_unrestored: list[float] | None = None

    def __init__(self, node: Node, robot_namespace: str, config: ArmConfig, base_in_husky: Pose,
                 urdf_problem: str | None = None, urdf: Path | None = None,
                 simulated: Callable[[], SimulatedPart | None] = lambda: None,
                 latch: SoftStopLatch | None = None, lease_slot: LeaseSlot | None = None):
        """Create every subscription, publisher and client of one arm.

        Args:
            node: The monitor node.
            robot_namespace: The robot's namespace, e.g. "a200_0806".
            config: This arm.
            base_in_husky: This arm's base_link in the husky frame.
            urdf_problem: Why the URDF breaks the stock UR frames, or None. If set, Cartesian targets are refused.
            urdf: The robot's URDF, which tool steps are solved on; None refuses them.
            simulated: The arm's fake hardware announcement while it runs on it, else None (`SimulatedParts.get`).
            latch: The robot's soft-stop latch, shared with the tool; a new one by default.
            lease_slot: The robot's lease slot, shared with the tool; a new one by default.
        """
        self._node = node
        self.config = config
        self._simulated = simulated
        self._latch = latch or SoftStopLatch(robot_namespace)
        self._lease_slot = lease_slot or LeaseSlot(robot_namespace)
        #: This arm's base_link (the controller's target frame) in the husky frame.
        self.base_in_husky = base_in_husky
        #: The TCP set on the pendant, in tool0: what the reported TCP includes (not the tool's own `Tool.tcp`).
        self.pendant_tcp = config.pendant_tcp
        self.urdf_problem = urdf_problem
        self.urdf = urdf
        self.state = ArmState()
        #: When each test-mode banner was last logged, ROS time.
        self._test_mode_logged: dict[str, float] = {}
        #: Joint positions, by URDF name, where motion was last detected (`MOTION_THRESHOLD`).
        self._motion_reference: dict[str, float] = {}
        #: Joint positions, by URDF name, where slight motion was last detected (`SLIGHT_MOTION`).
        self._slight_reference: dict[str, float] = {}
        #: Whether free drive was being kept on at the last heartbeat, to log the change.
        self._free_drive_on = False
        #: ROS time until which free drive is requested (`request_free_drive`), and the leases its requester held.
        self._free_drive_until = float("-inf")
        self._free_drive_leases: frozenset = frozenset()
        self._namespace = f"/{robot_namespace}/{config.ros_namespace}"
        self._ros = RosConnections(node)
        self.trajectories_sent = Event(f"{config.name}_trajectory")
        self.targets_sent = Event(f"{config.name}_target")
        self.wrenches_sent = Event(f"{config.name}_wrench")
        #: Every force/torque reading while anything listens (else only the newest is decoded), and each zeroing.
        self.wrench_messages = Event(f"{config.name}_ft")
        self.ft_zeros_sent = Event(f"{config.name}_ft_zero")

        self.controllers = ControllerManagerInterface(
            node, self._namespace, ARM_CONTROLLERS, self.state.controllers, guard=self._switch_refusal)
        self._zero_force_on_controller_stop()
        self.end_effector: EndEffector | None = make_end_effector(node, robot_namespace, config, self._latch,
                                                                  self._lease_slot)
        self.state.end_effector = self.end_effector.state if self.end_effector else None
        self._connect()

    def _connect(self) -> None:
        """Create the arm's subscriptions, publishers and clients."""
        namespace = self._namespace
        # * Driver topics come through a rate limiter on the robot, to spare the wifi.
        measured = f"{namespace}/rate_limiter"
        sensor = qos_profile_sensor_data

        # --- --- measurements --- ---
        # * Newest-only: decoding is most of their cost, and the callbacks keep only the latest state.
        self._ros.subscription(JointState, f"{measured}/joint_states", self._on_joint_state, RECORDED_QOS,
                               newest_only=True, on_stamp=self._on_joint_state_stamp)
        # * The rate limiter extracts "tcp_pose" from dynamic_joint_states, which is large and slow to decode.
        self._ros.subscription(PoseStamped, f"{measured}/tcp_pose", self._on_tcp_pose, RECORDED_QOS,
                               newest_only=True)
        self._ros.subscription(IOStates, f"{measured}/io_and_status_controller/io_states",
                               self._on_io_states, sensor, newest_only=True)
        self._ros.subscription(WrenchStamped, f"{measured}/ft_sensor_wrench", self._on_wrench, RECORDED_QOS,
                               newest_only=self.wrench_messages)

        # --- --- commands --- ---
        self._trajectory = self._ros.publisher(
            JointTrajectory, f"{namespace}/{SCALED_JOINT_TRAJECTORY_CONTROLLER}/joint_trajectory")
        self._target_frame = self._ros.publisher(PoseStamped, f"{namespace}/target_frame")
        self._target_wrench = self._ros.publisher(WrenchStamped, f"{namespace}/target_wrench")
        self._zero_ft = self._ros.client(Trigger, f"{namespace}/io_and_status_controller/zero_ftsensor")
        self._get_compliance = self._ros.client(GetParameters,
                                                f"{namespace}/{CARTESIAN_COMPLIANCE_CONTROLLER}/get_parameters")
        self._set_compliance = self._ros.client(SetParameters,
                                                f"{namespace}/{CARTESIAN_COMPLIANCE_CONTROLLER}/set_parameters")
        self._free_drive = self._ros.publisher(Bool, f"{namespace}/{FREE_DRIVE_CONTROLLER}/enable_freedrive_mode")
        self._ros.timer(FREE_DRIVE_HEARTBEAT, self._keep_free_drive)
        # Safety and program state arrive via HuskyRobotInterface._on_sync_status.

    def reconnect(self) -> None:
        """Destroy this arm's and its tool's ROS entities and create them again. Keeps `state`."""
        self._ros.destroy_all()
        self._connect()
        self.controllers.reconnect()
        if self.end_effector is not None:
            self.end_effector.reconnect()

    # --- --- --- --- --- COMMANDS --- --- --- --- ---
    # ! Main thread only. Never from a viser callback.

    def build_trajectory(self, positions: Sequence[Sequence[float]], duration: float,
                         velocities: Sequence[Sequence[float]] | None = None) -> JointTrajectory | None:
        """Turn waypoints into a trajectory message, after checking it is safe.

        Args:
            positions: At least two waypoints of six joint angles each, radians,
                UR_JOINT_NAMES order. The first must match where the arm is now.
            duration: Total time, seconds. Waypoints are spread evenly across it.
            velocities: Joint velocities per waypoint, same shape, or None.

        Returns:
            JointTrajectory | None: The message, or None (reason logged) if a check fails.
        """
        refusal = self._check_trajectory(positions, duration, velocities)
        if refusal is not None:
            self._refused("move refused", f"not sending a trajectory: {refusal}")
            return None

        step = duration / (len(positions) - 1)
        trajectory = JointTrajectory()
        trajectory.joint_names = list(UR_JOINT_NAMES)
        for index, waypoint in enumerate(positions):
            point = JointTrajectoryPoint()
            point.positions = [float(value) for value in waypoint]
            if velocities is not None:
                point.velocities = [float(value) for value in velocities[index]]
            seconds = step * index
            point.time_from_start = Duration(sec=int(seconds), nanosec=int((seconds % 1.0) * 1e9))
            trajectory.points.append(point)
        return trajectory

    def _check_trajectory(self, positions: Sequence[Sequence[float]], duration: float,
                          velocities: Sequence[Sequence[float]] | None) -> str | None:
        """Run every check a trajectory must pass before it is sent.

        Args:
            positions: Waypoints, as for `build_trajectory`.
            duration: Total time, seconds.
            velocities: Waypoint velocities, or None.

        Returns:
            str | None: Why the trajectory is refused, or None if it may be sent.
        """
        refusal = self._motion_refusal(SCALED_JOINT_TRAJECTORY_CONTROLLER)
        if refusal is not None:
            return refusal

        # --- the input itself
        try:
            positions = np.asarray(positions, dtype=float)
        except (TypeError, ValueError):
            return "waypoints are not a list of equal-length lists of numbers"
        if positions.ndim != 2 or positions.shape[1] != len(UR_JOINT_NAMES) or len(positions) < 2:
            return f"need at least two waypoints of {len(UR_JOINT_NAMES)} joints, got shape {positions.shape}"
        if not (np.isfinite(duration) and 0.0 < duration <= TRAJECTORY_MAX_DURATION):
            return f"duration must be positive and at most {TRAJECTORY_MAX_DURATION:.0f} s, got {duration}"
        if len(positions) > TRAJECTORY_MAX_WAYPOINTS:
            return f"{len(positions)} waypoints, over the limit of {TRAJECTORY_MAX_WAYPOINTS}"
        if not np.all(np.isfinite(positions)):
            return "waypoints contain NaN or infinity"
        if velocities is not None:
            try:
                velocities = np.asarray(velocities, dtype=float)
            except (TypeError, ValueError):
                return "velocities are not a list of equal-length lists of numbers"
            if velocities.shape != positions.shape or not np.all(np.isfinite(velocities)):
                return f"velocities must be finite and shaped like the waypoints {positions.shape}"
        outside = np.abs(positions) > UR_JOINT_LIMITS
        if np.any(outside):
            joint = UR_JOINT_NAMES[int(np.argwhere(outside)[0][1])]
            return f"a waypoint puts {joint} past its limit"

        # --- speed: between waypoints, and in the given velocities
        step = duration / (len(positions) - 1)
        speed = float(np.max(np.abs(np.diff(positions, axis=0)))) / step
        if velocities is not None:
            speed = max(speed, float(np.max(np.abs(velocities))))
        if speed > TRAJECTORY_MAX_JOINT_SPEED:
            return (f"needs {np.degrees(speed):.0f} deg/s on some joint, over the "
                    f"{np.degrees(TRAJECTORY_MAX_JOINT_SPEED):.0f} deg/s limit; make it slower")

        # --- acceleration: from the given velocities, and from the waypoint spacing
        acceleration = 0.0
        if velocities is not None:
            acceleration = float(np.max(np.abs(np.diff(velocities, axis=0)))) / step
        if len(positions) >= 3:
            acceleration = max(acceleration, float(np.max(np.abs(np.diff(positions, n=2, axis=0)))) / step ** 2)
        if acceleration > TRAJECTORY_MAX_JOINT_ACCELERATION:
            return (f"needs {np.degrees(acceleration):.0f} deg/s^2 on some joint, over the "
                    f"{np.degrees(TRAJECTORY_MAX_JOINT_ACCELERATION):.0f} deg/s^2 limit")
        # ! Must end at rest, or the arm would coast.
        if velocities is not None and float(np.max(np.abs(velocities[-1]))) > 1e-6:
            return "the last waypoint's velocity is not zero; a trajectory must end at rest"

        # --- the start must be where the arm is now, by a recent measurement
        current = self.joint_vector()
        if current is None:
            return "no joint state yet"
        age = self._now() - self.state.last_update_time
        if age > JOINT_STATE_MAX_AGE:
            return f"joint state is {age:.1f} s old; cannot check the start against it"
        if self.state.last_motion_time is not None and self._now() - self.state.last_motion_time < MOVING_WITHIN:
            return "the arm is still moving; Hold first, then send once it has stopped"
        if not np.allclose(current, positions[0], atol=START_TOLERANCE):
            return (f"arm is not at the first waypoint: {np.round(current, 3)} "
                    f"vs {np.round(positions[0], 3)}")
        return None

    def _motion_refusal(self, controller: str) -> str | None:
        """Run the checks every motion command shares: no soft stop, its lease, `controller` runs, `safety_problem`.

        Args:
            controller: The controller the command is for.

        Returns:
            str | None: Why it is refused, or None if it may go ahead.

        Raises:
            RobotStopped: If the robot is soft stopped.
            NotLeased: If the running code does not have the robot's lease.
        """
        self._latch.check()
        self._lease_slot.check()
        return self.controllers.running_problem(controller) or self.safety_problem()

    def _switch_refusal(self, controller: str) -> str | None:
        """Why `controller` may not be started now: no lease; for free drive also the soft stop or `safety_problem`."""
        if controller != FREE_DRIVE_CONTROLLER:
            return self._lease_slot.problem()
        return self._latch.problem() or self._lease_slot.problem() or self.safety_problem()

    @property
    def soft_stopped(self) -> bool:
        """bool: Whether the robot is soft stopped: motion commands raise RobotStopped until it is resumed."""
        return self._latch.stopped

    def safety_problem(self) -> str | None:
        """Why the safety sync does not vouch for this arm moving now, or None.

        No recent sync status, no dashboard on a real arm, not operational, or its program stopped.
        """
        updated = self.state.status_update_time
        if updated is None or self._now() - updated > SYNC_STATUS_MAX_AGE:
            return "its safety is not known: no recent status from multi_arm_safety_sync; start it on the robot"
        # * Only fake hardware runs without a dashboard; the sync announces such an arm (`simulation`).
        if not self.state.dashboard_up and self.simulation is None:
            return "its safety is not known: the sync reaches no dashboard for this arm; is the driver running?"
        if not self.state.operational:
            return f"the arm is not operational: {self.state.problem}"
        # * Stopped, the driver switches the controllers off (and drops what they get); the poll may not show it yet.
        if not self.state.program_playing:
            return "its program is stopped (Stop all, or the sync stopped it); press Resume"
        return None

    @property
    def simulation(self) -> SimulatedPart | None:
        """The fake hardware's announcement (`SimulatedPart`) while this arm runs on it, else None: a real arm."""
        return self._simulated()

    def hold(self) -> bool:
        """Stop the arm where it is and keep it there, under whichever controller runs; zero the target wrench.

        - Trajectory controller: a smooth stop from the measured joint speeds, braking at
          TRAJECTORY_MAX_JOINT_ACCELERATION. Also sent while the controller state is unknown: an inactive
          controller drops it.
        - Cartesian compliance: a target at the measured TCP. The caller must stop sending new targets.
        - Free drive: switch to the trajectory controller, which holds the arm where it is.
        - ! Never refused for the safety sync, the program or the last target: stopping is always allowed. Only a
          missing or stale measurement refuses it, since the target could be far from the arm; use the pendant then.

        Returns:
            bool: True if sent. False (reason logged) if the measurement is missing or stale.
        """
        log = self._node.get_logger()
        if not self.config.cartesian_test_mode:
            self._publish_wrench(np.zeros(3), np.zeros(3))
        if self.controllers.is_active(CARTESIAN_COMPLIANCE_CONTROLLER):
            if self.state.tcp_position is None or \
                    self._now() - self.state.tcp_update_time > JOINT_STATE_MAX_AGE:
                self._refused("HOLD NOT SENT", "HOLD NOT SENT, TCP pose missing or stale; "
                                               "stop the arm from the teach pendant")
                return False
            sent = self.send_cartesian_target(self.state.tcp_position, self.state.tcp_orientation, hold=True)
        elif self.controllers.is_active(FREE_DRIVE_CONTROLLER):
            sent = self.controllers.switch(SCALED_JOINT_TRAJECTORY_CONTROLLER, unguarded=True)
        else:
            stop = self._stop_point()
            if stop is None:
                self._refused("HOLD NOT SENT", "HOLD NOT SENT, joint state missing, stale or not finite; "
                                               "stop the arm from the teach pendant")
                return False
            positions, duration = stop
            point = JointTrajectoryPoint()
            point.positions = [float(value) for value in positions]
            point.velocities = [0.0] * len(UR_JOINT_NAMES)
            point.time_from_start = Duration(sec=int(duration), nanosec=int((duration % 1.0) * 1e9))
            self._publish_trajectory(JointTrajectory(joint_names=list(UR_JOINT_NAMES), points=[point]), duration, True)
            sent = True
        if sent:
            log.info(f"arm {self.config.name}: hold sent")
        return sent

    def relay_holds(self) -> bool:
        """Do the rest of `hold` when the robot's relay brakes this arm (`HuskyRobotInterface.hold`): zero the wrench.

        Returns:
            bool: Whether the arm's own braking trajectory could go out now: its joint state is fresh and finite.
        """
        if not self.config.cartesian_test_mode:
            self._publish_wrench(np.zeros(3), np.zeros(3))
        return self._stop_point() is not None

    def send_jog_point(self, positions: Sequence[float], lead: float = TOOL_JOG_LEAD) -> bool:
        """Send one joint point to reach in `lead` seconds, replacing the controller's goal: a jog while held.

        Sent every tick while a tool0 jog button is held (`tool_jog_target`); the arm stops by itself once the points
        stop, since each goal ends at rest. Its own guards, not `_check_trajectory`'s: the arm is moving.

        Args:
            positions: The joint angles, radians, UR_JOINT_NAMES order.
            lead: Seconds the point lies ahead; at most 1.

        Returns:
            bool: True if sent. On False nothing was sent; the log and `last_refusal` say why.

        Raises:
            RobotStopped: If the robot is soft stopped.
            NotLeased: If the running code does not have the robot's lease.
        """
        problem = self._motion_refusal(SCALED_JOINT_TRAJECTORY_CONTROLLER)
        target = np.asarray(positions, dtype=float)
        here = self.joint_vector()
        if problem is None and (target.shape != (len(UR_JOINT_NAMES),) or not np.all(np.isfinite(target))):
            problem = "the jog point is not six finite joint angles"
        elif problem is None and not 0.0 < lead <= 1.0:
            problem = f"a jog point {lead:g} s ahead; it must lie within 1 s"
        elif problem is None and np.any(np.abs(target) > UR_JOINT_LIMITS):
            problem = "the jog point is past a joint limit"
        elif problem is None and (here is None or self._now() - self.state.last_update_time > JOINT_STATE_MAX_AGE):
            problem = "the joint state is missing or stale"
        elif problem is None and float(np.max(np.abs(target - here))) / lead > TOOL_JOG_MAX_JOINT_SPEED:
            problem = (f"the jog point needs {np.degrees(np.max(np.abs(target - here)) / lead):.0f} °/s, over "
                       f"{np.degrees(TOOL_JOG_MAX_JOINT_SPEED):.0f} °/s")
        if problem is not None:
            self._refused("jog refused", f"not jogging: {problem}")
            return False
        point = JointTrajectoryPoint()
        point.positions = [float(value) for value in target]
        point.time_from_start = Duration(sec=int(lead), nanosec=int((lead % 1.0) * 1e9))
        self._publish_trajectory(JointTrajectory(joint_names=list(UR_JOINT_NAMES), points=[point]), lead, False)
        self.mark_executing()
        return True

    def _stop_point(self) -> tuple[np.ndarray, float] | None:
        """Where the arm comes to rest braking evenly from its measured speed, and how long that takes, seconds.

        The controller starts the stop from where the arm is now, so from the measurement it is extrapolated by the
        measurement's age. Braking evenly from speed v over T seconds covers v T / 2. None if the joint state is
        missing, stale or not finite.
        """
        here = self.joint_vector()
        if here is None or not np.all(np.isfinite(here)):
            return None
        age = self._now() - self.state.last_update_time
        if age > JOINT_STATE_MAX_AGE:
            return None
        prefix = f"{self.config.name}_"
        speed = np.array([self.state.joint_velocities.get(prefix + name, 0.0) for name in UR_JOINT_NAMES])
        speed = np.where(np.isfinite(speed), speed, 0.0)
        duration = max(HOLD_DURATION, float(np.max(np.abs(speed))) / TRAJECTORY_MAX_JOINT_ACCELERATION)
        return np.clip(here + speed * (age + duration / 2), -UR_JOINT_LIMITS, UR_JOINT_LIMITS), duration

    def send_joint_trajectory(self, positions: Sequence[Sequence[float]], duration: float,
                              velocities: Sequence[Sequence[float]] | None = None) -> bool:
        """Send a joint trajectory. Arguments as for `build_trajectory`.

        Returns:
            bool: True if sent. On False nothing was sent; the log says why.
        """
        trajectory = self.build_trajectory(positions, duration, velocities)
        if trajectory is None:
            return False
        self._publish_trajectory(trajectory, duration, False)
        self.mark_executing()
        return True

    def _publish_trajectory(self, trajectory: JointTrajectory, duration: float, hold: bool) -> None:
        """Publish a joint trajectory, unchecked, then fire `trajectories_sent`."""
        self._trajectory.publish(trajectory)
        self.trajectory_sent(trajectory, duration, hold)

    def trajectory_sent(self, trajectory: JointTrajectory, duration: float, hold: bool = False) -> None:
        """Fire `trajectories_sent` for a trajectory this arm was sent, alone or in a multi-arm message (`robot.py`).

        Args:
            trajectory: What was sent.
            duration: Its duration, seconds.
            hold: Whether it is the braking trajectory of `hold`.
        """
        now = self._now()
        self.trajectories_sent.fire(SentTrajectory(np.array(trajectory.points[-1].positions, dtype=float),
                                                   float(duration), len(trajectory.points), int(hold), now, now,
                                                   trajectory))

    def send_joint_move(self, target: Sequence[float], max_speed: float = JOINT_MOVE_MAX_SPEED,
                        min_duration: float = JOINT_MOVE_MIN_DURATION) -> float | None:
        """Move smoothly from the current joints to `target`. See `joint_move`.

        Args:
            target: Joint angles to end at, radians, UR_JOINT_NAMES order.
            max_speed: Peak speed allowed on any joint, rad/s.
            min_duration: Shortest allowed duration, seconds.

        Returns:
            float | None: The duration in seconds, or None if nothing was sent (reason logged).
        """
        here = self.joint_vector()
        if here is None:
            self._refused("move refused", "not moving, no joint state yet")
            return None
        positions, velocities, duration = joint_move(here, target, max_speed, min_duration)
        if not self.send_joint_trajectory(positions, duration, velocities):
            return None
        return duration

    def send_tool_step(self, step: Pose, pivot: Sequence[float] = (0.0, 0.0, 0.0)) -> float | None:
        """Move tool0 by `step`, given in tool0 and turning about `pivot`, as a short joint move (`tool_step_target`).

        ! No collision checking. For small watched moves by hand, e.g. bringing a tip onto a target.

        Args:
            step: The move in tool0's frame.
            pivot: The point in tool0 the turn is about, metres.

        Returns:
            float | None: The duration in seconds, or None if nothing was sent (reason logged).
        """
        here = self.joint_vector()
        if here is None or self.urdf is None:
            self._refused("tool step refused", "not moving: " + ("no joint state yet" if here is None else
                                                                 "no URDF to solve the step on"))
            return None
        try:
            target = tool_step_target(self.urdf, self.config.name, here, step, pivot)
        except ValueError as error:
            self._refused("tool step refused", f"not moving: {error}")
            return None
        return self.send_joint_move(target, TOOL_STEP_MAX_SPEED, TOOL_STEP_MIN_DURATION)

    def send_cartesian_target(self, position: Sequence[float], orientation: Sequence[float],
                              hold: bool = False) -> bool:
        """Send a TCP target to the compliance controller.

        Args:
            position: Target position in the arm's base_link frame, metres.
            orientation: Target orientation, quaternion (x, y, z, w).
            hold: True only from `hold`; its target is the reported TCP, so neither a URDF problem, the safety sync,
                the program nor the start, reach and step checks stop it.

        ! The controller does not interpolate: send bigger moves as many close targets, one per tick
          (`cartesian_move`).

        Returns:
            bool: True if sent. False (reason logged) if a check fails.
        """
        log = self._node.get_logger()
        position = np.asarray(position, dtype=float)
        orientation = np.asarray(orientation, dtype=float)
        refusal = None if hold else self._motion_refusal(CARTESIAN_COMPLIANCE_CONTROLLER)
        if refusal is not None:
            pass
        elif self.urdf_problem is not None and not hold:
            refusal = "the URDF breaks the stock UR frames (logged at startup, doc/lab/ur_frames.md)"
        elif (refusal := cartesian_target_refusal(position, orientation)) is not None:
            pass
        elif self.state.tcp_position is None:
            refusal = "no TCP pose yet"
        elif self._now() - self.state.tcp_update_time > JOINT_STATE_MAX_AGE:
            refusal = f"TCP pose is {self._now() - self.state.tcp_update_time:.1f} s old"
        elif not hold:  # a hold's target is where the TCP is
            refusal = cartesian_target_refusal(position, orientation,
                                               (self.state.tcp_position, self.state.tcp_orientation),
                                               self._recent_target())
        if refusal is not None:
            self._refused("target refused", f"target not sent: {refusal}")
            return False
        if self.state.sent_target_time is None or self._now() - self.state.sent_target_time > CARTESIAN_STEP_WINDOW:
            # First target of a move: log how it compares with the driver's TCP.
            log.info(self.target_vs_reported(position, orientation))
        if self.config.cartesian_test_mode:
            # Recorded anyway, so the 3D view can show it.
            self.state.sent_target_position, self.state.sent_target_orientation = position, orientation
            self.state.sent_target_time = self._now()
            self._log_test_mode("target frame", f"p {np.round(position, 4)} m  q {np.round(orientation, 4)}")
            return False
        message = PoseStamped()
        message.header.frame_id = "base_link"
        message.pose.position.x, message.pose.position.y, message.pose.position.z = map(float, position)
        (message.pose.orientation.x, message.pose.orientation.y,
         message.pose.orientation.z, message.pose.orientation.w) = map(float, orientation)
        self._target_frame.publish(message)
        self.state.sent_target_position, self.state.sent_target_orientation = position, orientation
        self.state.sent_target_time = now = self._now()
        self.targets_sent.fire(SentTarget(position, orientation, int(hold), now, now))
        return True

    def to_husky(self, position: Sequence[float], orientation: Sequence[float]) -> tuple[np.ndarray, np.ndarray]:
        """Convert a pose from this arm's base_link to the husky frame.

        Args:
            position: Metres, in the arm's base_link.
            orientation: Quaternion (x, y, z, w).

        Returns:
            tuple[np.ndarray, np.ndarray]: Position and quaternion in the husky frame.
        """
        pose = compose(self.base_in_husky, Pose.from_arrays(position, orientation))
        return np.array(pose.position), np.array(pose.orientation)

    def from_husky(self, position: Sequence[float], orientation: Sequence[float]) -> tuple[np.ndarray, np.ndarray]:
        """Convert a pose from the husky frame to this arm's base_link. Inverse of `to_husky`."""
        pose = compose(invert(self.base_in_husky), Pose.from_arrays(position, orientation))
        return np.array(pose.position), np.array(pose.orientation)

    def target_vs_reported(self, position: np.ndarray, orientation: np.ndarray) -> str:
        """Compare a target with the reported TCP less the pendant's TCP, both tool0 in UR Base, as one log line.

        For a move's first target, which starts at the TCP, any difference is a frame error.

        Args:
            position: The target, metres, in the compliance controller's base_link.
            orientation: Its quaternion (x, y, z, w).
        """
        reported = compose(Pose.from_arrays(self.state.tcp_raw_position, self.state.tcp_raw_orientation),
                           invert(self.pendant_tcp))
        raw_p = np.array(reported.position)
        target_p = BASE_LINK_FROM_UR_BASE.inv().apply(position)
        target_q = BASE_LINK_FROM_UR_BASE.inv() * Rotation.from_quat(orientation)
        distance = float(np.linalg.norm(target_p - raw_p)) * 1e3
        angle = float(np.degrees((Rotation.from_quat(reported.orientation).inv() * target_q).magnitude()))
        return (f"arm {self.config.name}: first target vs reported tool0, both in UR Base: "
                f"target p {np.round(target_p * 1e3, 1)} mm, reported p {np.round(raw_p * 1e3, 1)} mm, "
                f"difference {distance:.2f} mm {angle:.3f} deg")

    def _recent_target(self) -> tuple[np.ndarray, np.ndarray] | None:
        """The target sent within CARTESIAN_STEP_WINDOW, (position, quaternion); else None: the TCP check covers it."""
        state = self.state
        if state.sent_target_time is None or self._now() - state.sent_target_time > CARTESIAN_STEP_WINDOW:
            return None
        return state.sent_target_position, state.sent_target_orientation

    def _log_test_mode(self, what: str, detail: str) -> None:
        """Log a banner, at most once a second per command, that a command passed but was not sent.

        Args:
            what: Which command, e.g. "target frame".
            detail: Its values, for the log.
        """
        # ! Throttled by hand: rclpy throttles per call site, so one banner would silence the other.
        now = self._now()
        if now - self._test_mode_logged.get(what, -np.inf) < 1.0:
            return
        self._test_mode_logged[what] = now
        rule = "#" * 78
        self._node.get_logger().warning(
            f"\n{rule}\n"
            f"##  TEST MODE -- arm {self.config.name}: {what} passed every check, NOT SENT\n"
            f"##  {detail}\n"
            f"##  Send for real (ArmConfig.cartesian_test_mode=False) only once the startup\n"
            f"##  log shows no URDF frame error for this arm (doc/lab/ur_frames.md).\n"
            f"{rule}")

    def send_target_wrench(self, force: Sequence[float],
                           torque: Sequence[float] = (0.0, 0.0, 0.0)) -> bool:
        """Send a target wrench to the compliance controller.

        ! In the tool frame (tool0), not the arm's base, so it turns with the tool.
        ! Stays applied until another wrench is sent, or `hold` or a switch away from the controller zeroes it.

        Args:
            force: Force in tool0, newtons.
            torque: Torque in tool0, newton-metres.

        Returns:
            bool: True if sent. False (reason logged) if the controller is not
                running or the wrench is not finite or over the limits.
        """
        force, torque = np.asarray(force, dtype=float), np.asarray(torque, dtype=float)
        refusal = self._motion_refusal(CARTESIAN_COMPLIANCE_CONTROLLER)
        if refusal is not None:
            pass
        elif force.shape != (3,) or torque.shape != (3,) or not (
                np.all(np.isfinite(force)) and np.all(np.isfinite(torque))):
            refusal = "force and torque must be 3 finite numbers each"
        elif np.linalg.norm(force) > MAX_TARGET_FORCE or np.linalg.norm(torque) > MAX_TARGET_TORQUE:
            refusal = f"over the limit of {MAX_TARGET_FORCE:.0f} N / {MAX_TARGET_TORQUE:.0f} N m"
        if refusal is not None:
            self._refused("force refused", f"not sending a wrench: {refusal}")
            return False
        if self.config.cartesian_test_mode:
            self._log_test_mode("target force", f"F {np.round(force, 2)} N  T {np.round(torque, 3)} N m (tool0)")
            return False
        self._publish_wrench(force, torque)
        return True

    def clear_target_wrench(self) -> bool:
        """Zero the target wrench, as `hold` does; it needs the robot's lease, but not the controller or other checks.

        - Under the compliance controller the target first moves to the measured TCP, as in `hold`: an arm a force
          pushed off its target would spring back to it once the force is gone (F/K: up to 10 cm at 50 N, 500 N/m).
          With the TCP missing or stale the wrench is zeroed all the same, and the log says the arm may move.

        Returns:
            bool: True if sent. False in test mode (logged), where nothing is sent.

        Raises:
            NotLeased: If the running code does not have the robot's lease.
        """
        self._lease_slot.check()
        if self.config.cartesian_test_mode:
            self._log_test_mode("target force", "F [0. 0. 0.] N  T [0. 0. 0.] N m (tool0)")
            return False
        if self.controllers.is_active(CARTESIAN_COMPLIANCE_CONTROLLER):
            if self.state.tcp_position is None or self._now() - self.state.tcp_update_time > JOINT_STATE_MAX_AGE:
                self._refused("target refused", "zero force: TCP pose missing or stale, so no target at the TCP; the "
                                                "arm may move back towards its last target")
            else:
                self.send_cartesian_target(self.state.tcp_position, self.state.tcp_orientation, hold=True)
        self._publish_wrench(np.zeros(3), np.zeros(3))
        return True

    def _zero_force_on_controller_stop(self) -> None:
        """Have every controller switch zero the target wrench first when it stops the compliance controller."""
        self.controllers.before_stopping = self._zero_force_before_stopping

    def _zero_force_before_stopping(self, stopping: Sequence[str]) -> None:
        """Zero the target wrench while the compliance controller, about to stop, still takes it.

        ! Stopped, it ignores wrenches but keeps the last one, and pushes the arm with it when it next starts.
        """
        if CARTESIAN_COMPLIANCE_CONTROLLER in stopping and not self.config.cartesian_test_mode:
            self._publish_wrench(np.zeros(3), np.zeros(3))

    def _publish_wrench(self, force: np.ndarray, torque: np.ndarray) -> None:
        """Publish a target wrench in tool0, unchecked, then fire `wrenches_sent`."""
        message = WrenchStamped()
        message.header.frame_id = TARGET_WRENCH_FRAME
        message.wrench.force.x, message.wrench.force.y, message.wrench.force.z = map(float, force)
        message.wrench.torque.x, message.wrench.torque.y, message.wrench.torque.z = map(float, torque)
        self._target_wrench.publish(message)
        now = self._now()
        self.wrenches_sent.fire(SentWrench(np.asarray(force, dtype=float), np.asarray(torque, dtype=float), now, now))

    def zero_ft_sensor(self) -> bool:
        """Re-zero the force/torque sensor, taring the current reading.

        ! Only when the arm holds nothing but its tool: zeroing while gripping a bar tares away its weight.

        Returns:
            bool: True if the request went out. False if the service is not up.
        """
        if not self._zero_ft.service_is_ready():
            self._node.get_logger().error(f"arm {self.config.name}: zero_ftsensor is not available")
            return False
        self._zero_ft.call_async(Trigger.Request())
        now = self.state.ft_zero_time = self._now()
        self.ft_zeros_sent.fire(SentZero(None if self.state.wrench is None else self.state.wrench.copy(), now, now))
        return True

    def request_stiffness_values(self) -> Any | None:
        """Ask the compliance controller for its translational stiffness (STIFFNESS_PARAMETERS).

        Returns:
            The call's future (its answer's `values` in that order), or None when the service is not up.
        """
        if not self._get_compliance.service_is_ready():
            return None
        return self._get_compliance.call_async(GetParameters.Request(names=list(STIFFNESS_PARAMETERS)))

    def request_stiffness(self, stiffness: Sequence[float], restore: bool = False) -> Any | None:
        """Set the compliance controller's translational stiffness along tool0's x, y and z, N/m.

        ! It needs the robot's lease. The controller reads it every cycle, also while it runs, and keeps it until set
          again: set it back after the part that needed it.

        Args:
            stiffness: The three values.
            restore: Values read from the controller before, set back: any positive ones, not only STIFFNESS_LIMITS.

        Returns:
            The call's future (its answer's `results` say which were taken), or None when not sent: the service not
                up, a value not finite or outside STIFFNESS_LIMITS (logged), or test mode.

        Raises:
            NotLeased: If the running code does not have the robot's lease.
        """
        self._lease_slot.check()
        values = [float(value) for value in stiffness]
        low, high = (0.0, math.inf) if restore else STIFFNESS_LIMITS
        if len(values) != 3 or not all((low < value if restore else low <= value) and value <= high
                                       for value in values):
            self._refused("stiffness refused", f"stiffness must be 3 values within {STIFFNESS_LIMITS} N/m, not "
                                               f"{values}")
            return None
        if self.config.cartesian_test_mode:
            self._log_test_mode("stiffness", f"{values} N/m (tool0 x, y, z)")
            return None
        if not self._set_compliance.service_is_ready():
            return None
        return self._set_compliance.call_async(SetParameters.Request(parameters=[
            Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value))
            for name, value in zip(STIFFNESS_PARAMETERS, values)]))

    def request_free_drive(self) -> None:
        """Keep free drive on for FREE_DRIVE_REQUEST_TTL more, if the free drive controller runs.

        ! Call it at every report of a held button, or every tick while free drive should stay on. Running the
          controller alone does not free the arm: without requests it stays stiff.
        ! Only requests sent under the robot's lease count: without it, free drive ends.
        """
        self._free_drive_until = self._now() + FREE_DRIVE_REQUEST_TTL
        self._free_drive_leases = held_leases()

    def _keep_free_drive(self) -> None:
        """While free drive is requested and its controller runs because we switched to it, keep it on; log on and off.

        ! Only after our own switch: a controller left active by another tool or an earlier monitor run must not
          start free drive by itself. No request, switching away, the soft stop, a requester without the lease,
          a switch from outside or a `safety_problem` ends it.
        """
        state = self.controllers.state
        on = (self.controllers.is_active(FREE_DRIVE_CONTROLLER) and state.requested == FREE_DRIVE_CONTROLLER
              and self._now() <= self._free_drive_until)
        problem = None
        if on:
            problem = (self._latch.problem() or self._lease_slot.problem(self._free_drive_leases)
                       or self.safety_problem())
        if problem is not None:
            # * Without the heartbeat the controller ends free drive within 1 s.
            if self._free_drive_on:
                self._refused("free drive ended", f"ending free drive: {problem}")
            on = False
        if on != self._free_drive_on:
            self._node.get_logger().info(f"arm {self.config.name}: free drive {'on' if on else 'off'}")
            self._free_drive_on = on
        if on:
            self._free_drive.publish(Bool(data=True))

    def mark_executing(self) -> None:
        """Record that a trajectory was just sent, so a waiter checking at once doesn't see it as finished."""
        self.state.is_executing = True
        self.state.last_motion_time = self._now()

    # --- --- --- --- --- QUERIES --- --- --- --- ---

    def joint_vector(self) -> np.ndarray | None:
        """Current joint angles in UR_JOINT_NAMES order, or None before all six are known."""
        prefix = f"{self.config.name}_"
        values = [self.state.joint_positions.get(prefix + name) for name in UR_JOINT_NAMES]
        return None if any(value is None for value in values) else np.array(values)

    # --- --- --- --- --- CALLBACKS (main thread) --- --- --- --- ---
    # ! Only write into self.state here: no planning, drawing or file IO.

    def _on_joint_state(self, message: JointState) -> None:
        """Store joint positions under URDF names and update `is_executing` and the motion times."""
        now = self._now()
        prefix = f"{self.config.name}_"
        moved = False
        slight = any(abs(speed) > SLIGHT_SPEED for speed in message.velocity)
        for name, velocity in zip(message.name, message.velocity):
            self.state.joint_velocities[prefix + name] = float(velocity)
        for name, position in zip(message.name, message.position):
            key = prefix + name
            self.state.joint_positions[key] = float(position)
            reference = self._motion_reference.setdefault(key, float(position))
            if abs(position - reference) > MOTION_THRESHOLD:
                moved = True
            if abs(position - self._slight_reference.setdefault(key, float(position))) > SLIGHT_MOTION:
                slight = True
        if slight:
            self._slight_reference = {key: self.state.joint_positions[key] for key in self._slight_reference}
            self.state.last_slight_motion_time = now
        # ? Compared with where motion was last seen, not the previous message, so slow moves count too.
        if moved:
            self._motion_reference = {key: self.state.joint_positions[key] for key in self._motion_reference}
            self.state.last_motion_time = now
        elif self.state.last_motion_time is None or now - self.state.last_motion_time > STILL_AFTER:
            self.state.is_executing = False
        self.state.last_update_time = now - self._lateness(message.header, now)

    def _on_joint_state_stamp(self, stamp: float) -> None:
        """Note one joint_states message, decoded or not, for the stream's rate, gaps and delay."""
        self.state.joint_states_stats.add(self._now(), stamp)

    def _on_tcp_pose(self, message: PoseStamped) -> None:
        """Store the driver's "tcp_pose", raw (UR Base frame) and in the controller's `base_link`."""
        p, o = message.pose.position, message.pose.orientation
        position = np.array([p.x, p.y, p.z])
        quaternion = np.array([o.x, o.y, o.z, o.w])
        # ! An all-zero quaternion means "no pose yet" (startup, fake hardware): keep the last good one.
        if not np.linalg.norm(quaternion) > 1e-6:
            return
        quaternion = quaternion / np.linalg.norm(quaternion)
        self.state.tcp_raw_position, self.state.tcp_raw_orientation = position, quaternion
        self.state.tcp_position, self.state.tcp_orientation = flange_from_reported(position, quaternion,
                                                                                   self.pendant_tcp)
        # * Same clock and link as joint_states: the stamp is the driver's (the robot's rate limiter keeps it).
        now = self._now()
        self.state.tcp_update_time = now - self._lateness(message.header, now)

    def _lateness(self, header: Header, now: float) -> float:
        """How late a message of this arm's driver arrived at `now`, seconds (`StreamStats.lateness`)."""
        return self.state.joint_states_stats.lateness(now, header.stamp.sec + 1e-9 * header.stamp.nanosec)

    def _on_io_states(self, message: IOStates) -> None:
        """Store the digital inputs by pin."""
        digital_in = [False] * len(message.digital_in_states)
        for pin in message.digital_in_states:
            if 0 <= pin.pin < len(digital_in):
                digital_in[pin.pin] = bool(pin.state)
        self.state.digital_in = digital_in

    def on_sync_status(self, status: ArmStatus, stop_reason: str) -> None:
        """Store this arm's entry of a multi_arm_safety_sync status.

        Args:
            status: This arm's entry of the status.
            stop_reason: Why the sync last stopped every arm, or "".
        """
        state = self.state
        state.dashboard_up = status.dashboard_up
        state.dashboard_connected = status.connected
        state.safety_mode = int(status.safety_mode) if status.safety_mode_known else None
        state.robot_mode = int(status.robot_mode) if status.robot_mode_known else None
        state.program_playing = status.program_playing
        state.program_name = status.program_name
        state.operational = status.operational
        state.problem = status.problem
        state.stop_reason = stop_reason
        state.status_update_time = self._now()

    def _on_wrench(self, message: WrenchStamped) -> None:
        """Store the force/torque reading."""
        f, t = message.wrench.force, message.wrench.torque
        self.state.wrench = np.array([f.x, f.y, f.z, t.x, t.y, t.z])
        self.state.wrench_update_time = self._now()
        if self.wrench_messages.listened:
            stamp = message.header.stamp.sec + 1e-9 * message.header.stamp.nanosec
            self.wrench_messages.fire(WrenchReading(self.state.wrench, self._now(), stamp))

    def _refused(self, label: str, message: str) -> None:
        """Log why a command was not sent, and keep it as `last_refusal`."""
        self._node.get_logger().error(f"arm {self.config.name}: {message}")
        self.last_refusal = Refusal(label, message, self._now())

    def _now(self) -> float:
        """ROS time in seconds (follows bag playback)."""
        return self._node.get_clock().now().nanoseconds * 1e-9
