"""
One physical robot: its base, its arms, and the state they measure together.

Only what concerns all arms at once lives here: the two-arm motion and hold through the on-board relay, and the
multi_arm_safety_sync calls.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from functools import partial
from typing import Sequence

import numpy as np
from crl_husky_msgs.action import FollowMultiArmTrajectory
from crl_husky_msgs.msg import MultiArmTrajectory, SafetySyncStatus, SimulatedPart
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from ..config import RobotConfig
from .arm import SCALED_JOINT_TRAJECTORY_CONTROLLER, ArmInterface, ArmState
from .base import PLATFORM_VELOCITY_CONTROLLER, BaseInterface, BaseState
from .frames import HUSKY_FRAME, MOCAP_FRAME, fixed_transform
from scaffolding_assembly_core.geometry import Pose, compose, invert
from .ur_frames import stock_frame_problem
from .connections import RosConnections
from .simulated_parts import TOPIC as SIMULATED_TOPIC
from .simulated_parts import SimulatedParts
from .robot_lease import LeaseSlot
from .soft_stop import SoftStopLatch

#: On-board node that runs or stops all arms together.
SAFETY_SYNC = "MultiArmSafetySync"
#: The arm relay: the on-board node that starts both arms' trajectories in one control cycle and brakes them together.
RELAY = "MultiArmRelay"
#: Seconds the relay has to answer a hold before each arm is sent its own: a round trip over wifi plus a few ticks.
HOLD_ANSWER_DEADLINE = 0.2
#: Result statuses of a goal the relay never ran.
_REFUSED = (FollowMultiArmTrajectory.Result.SPEED_SCALING_DIFFERS, FollowMultiArmTrajectory.Result.ARM_REJECTED,
            FollowMultiArmTrajectory.Result.INVALID)


@dataclass
class MultiArmGoal:
    """A two-arm motion sent to the relay as an action goal, filled in as the relay's answers arrive.

    ! The answers come a tick or more after sending: while `accepted` and `status` are None, nothing is known yet.

    Attributes:
        accepted: Whether the relay took the goal; None until it answers.
        feedback: The newest `FollowMultiArmTrajectory.Feedback`, or None before the first.
        status: The result's status (a `FollowMultiArmTrajectory.Result` constant) once the goal ended, else None.
        message: The relay's line for the operator, once the goal ended or was not taken.
        error_codes: Each arm's `FollowJointTrajectory` result code, in arm order; 0 if it never ran.
    """

    accepted: bool | None = None
    feedback: FollowMultiArmTrajectory.Feedback | None = None
    status: int | None = None
    message: str = ""
    error_codes: tuple[int, int] = (0, 0)

    @property
    def refused(self) -> bool:
        """bool: The relay did not run the motion: the goal was not taken, or ended with a refusing status."""
        return self.accepted is False or self.status in _REFUSED

    @property
    def cut_short(self) -> bool:
        """bool: The relay ended the motion before its end and held both arms (any other unsuccessful status)."""
        return self.status not in (None, FollowMultiArmTrajectory.Result.SUCCESSFUL) and not self.refused


@dataclass
class RobotState:
    """Measured state of one robot, for the scene and viewer.

    ! Plugins should read `robot.base.state` and `robot.arms[name].state` instead (the same live objects).

    Attributes:
        serial: Which robot this describes.
        base: Base pose and base controllers.
        arms: Per-arm state, keyed by ArmConfig.name.
    """

    serial: str
    base: BaseState = field(default_factory=BaseState)
    arms: dict[str, ArmState] = field(default_factory=dict)

    @property
    def joint_positions(self) -> dict[str, float]:
        """dict[str, float]: Every arm's joints, by URDF name."""
        merged: dict[str, float] = {}
        for arm in self.arms.values():
            merged.update(arm.joint_positions)
        return merged


class HuskyRobotInterface:
    """ROS2 interface to one husky: a base, its arms, and their tools.

    ! Callbacks run on the main thread at the start of each tick, never alongside plugin code;
      don't add a multi-threaded executor.
    ! Plugins read `robot.base.state` / `robot.arms[name].state` and call commands on the main thread only.

    Attributes:
        config: Identity, URDF, arms and mocap id of this robot.
        base: The mobile base.
        arms: The arms, keyed by ArmConfig.name, in configuration order.
        state: Everything measured, for the scene and viewer.
        soft_stop_latch: Set from `soft_stop` until `resume`; while set, every part refuses commands that could move.
        lease_slot: Who has the robot's lease (`robot_lease.py`); every part refuses motion and controller switches
            sent without it.
        parked: Marked parked in Health: the snapshot takes it as known where it is (`stand_ins.parked`); leasing
            it unparks it.
        multi_arm_goal: The newest two-arm motion if it went to the relay as a goal (`MultiArmGoal`); None if it
            went out on the old topic, or before the first.
    """

    #: See the class's attributes; the Parked box in Health sets it.
    parked = False
    multi_arm_goal: MultiArmGoal | None = None
    #: The relay's action client, hold client and hold deadline timer; None on a robot without two arms.
    _follow = _relay_hold = _hold_timer = None
    #: The hold request the relay has not answered yet, or None.
    _hold_asked = None
    #: Whether the log already said that two-arm motions go out on the old topic.
    _said_topic = False

    def __init__(self, node: Node, config: RobotConfig):
        """Build the base and one ArmInterface per configured arm, without waiting for the robot.

        Args:
            node: The monitor node.
            config: The robot to connect to.
        """
        self._node = node
        self.config = config
        self.soft_stop_latch = SoftStopLatch(config.serial)
        self.lease_slot = LeaseSlot(config.serial)
        #: The parts of this robot announced as simulated (`simulated_parts.py`).
        self.simulated = SimulatedParts(lambda: node.get_clock().now().nanoseconds * 1e-9)
        self.base = BaseInterface(node, config, simulated=partial(self.simulated.get, "base"),
                                  latch=self.soft_stop_latch, lease_slot=self.lease_slot,
                                  mocap_simulated=partial(self.simulated.get, "mocap"))
        # * The model already has each arm's UR calibration applied; an out-of-date URDF file is loud, not fatal.
        for check in config.ur_calibration:
            if check.out_of_date:
                node.get_logger().error(f"!!! robot {config.serial} {check.describe()}")
            elif check.file is None:
                node.get_logger().warning(f"robot {config.serial} {check.describe()}")
            else:
                node.get_logger().info(f"robot {config.serial} {check.describe()}")
        # ! A non-stock URDF frame makes the arm refuse Cartesian targets: it would look right but move wrong.
        self.arms = {}
        for arm in config.arms:
            problem = stock_frame_problem(config.model.urdf, arm.name)
            if problem is not None:
                node.get_logger().error(problem)
            self.arms[arm.name] = ArmInterface(
                node, config.ros_namespace, arm,
                fixed_transform(config.model.urdf, HUSKY_FRAME, f"{arm.name}_base_link"), urdf_problem=problem,
                urdf=config.model.urdf, simulated=partial(self.simulated.get, arm.ros_namespace),
                latch=self.soft_stop_latch, lease_slot=self.lease_slot)
        #: The husky frame in the mocap-tracked frame (fixed, from the URDF).
        self._husky_in_mocap_frame = fixed_transform(config.model.urdf, MOCAP_FRAME, HUSKY_FRAME)
        self.state = RobotState(serial=config.serial, base=self.base.state,
                                arms={name: arm.state for name, arm in self.arms.items()})
        self._ros = RosConnections(node)
        self._connect()

    def _connect(self) -> None:
        """Create the robot-level publisher, subscription and clients."""
        sync = f"/{self.config.ros_namespace}/{SAFETY_SYNC}"
        # ! Transient local, matching the sync's publisher, so the last status arrives at once.
        status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._ros.subscription(SafetySyncStatus, f"{sync}/status", self._on_sync_status, status_qos)
        self._ros.subscription(SimulatedPart, f"/{self.config.ros_namespace}/{SIMULATED_TOPIC}", self.simulated.heard)
        self._unlock = self._ros.client(Trigger, f"{sync}/unlock_protective_stop")
        self._stop_arms = self._ros.client(Trigger, f"{sync}/stop")
        self._resume_arms = self._ros.client(Trigger, f"{sync}/resume")

        # * Only a two-arm robot has the on-board relay; the topic is for a robot whose relay has no action yet.
        self._multi_arm = self._follow = self._relay_hold = self._hold_timer = None
        if len(self.arms) == 2:
            relay = f"/{self.config.ros_namespace}/{RELAY}"
            self._multi_arm = self._ros.publisher(
                MultiArmTrajectory, f"/{self.config.ros_namespace}/multi_arm_joint_trajectory")
            self._follow = self._ros.action_client(FollowMultiArmTrajectory, f"{relay}/follow_trajectory")
            self._relay_hold = self._ros.client(Trigger, f"{relay}/hold")
            # * Runs only from a hold asked of the relay until its answer or the deadline (`hold`).
            self._hold_timer = self._ros.timer(HOLD_ANSWER_DEADLINE, self._on_hold_deadline)
            self._hold_timer.cancel()

    def reconnect(self) -> None:
        """Recreate every topic, service and action of this robot, keeping objects and state.

        ! Main thread only, like every command.
        """
        self._node.get_logger().info(f"robot {self.config.serial}: reconnecting")
        # ! A hold the relay has not answered would never be answered now: each arm gets its own first.
        if self._hold_asked is not None:
            self._hold_each("reconnecting before the relay answered the hold")
        self._ros.destroy_all()
        self._connect()
        self.base.reconnect()
        for arm in self.arms.values():
            arm.reconnect()

    # --- --- --- --- --- FRAMES --- --- --- --- ---

    def husky_in_world(self) -> Pose | None:
        """The husky frame in the world from the last mocap fix, or None before one."""
        base = self.base.state
        if base.position is None:
            return None
        return compose(Pose.from_arrays(base.position, base.orientation), self._husky_in_mocap_frame)

    def to_world(self, position, orientation) -> tuple[np.ndarray, np.ndarray] | None:
        """Convert a husky-frame pose to the world; None before the first mocap fix.

        ! The mocap pose may be stale: check `pose_lost` before acting; `tracked` stays True if the relay goes silent.
        """
        husky = self.husky_in_world()
        if husky is None:
            return None
        pose = compose(husky, Pose.from_arrays(position, orientation))
        return np.array(pose.position), np.array(pose.orientation)

    def from_world(self, position, orientation) -> tuple[np.ndarray, np.ndarray] | None:
        """Convert a world pose to the husky frame; None before the first mocap fix."""
        husky = self.husky_in_world()
        if husky is None:
            return None
        pose = compose(invert(husky), Pose.from_arrays(position, orientation))
        return np.array(pose.position), np.array(pose.orientation)

    # --- --- --- --- --- COMMANDS --- --- --- --- ---
    # ! main thread only, like the commands on the parts.

    def unlock_protective_stop(self) -> bool:
        """Clear the protective stop of every arm, like "Enable robot" on the pendant.

        ! Clear the cause first. The robot refuses for 5 s after the stop and outside remote control mode;
          check the safety mode to see if it worked.

        Returns:
            bool: True if the request went out. False if the sync is not reachable.
        """
        return self._call_sync(self._unlock, "unlock protective stop")

    @property
    def soft_stopped(self) -> bool:
        """bool: Whether the robot is soft stopped: its motion commands raise RobotStopped until `resume`."""
        return self.soft_stop_latch.stopped

    def soft_stop(self, reason: str = "") -> None:
        """Stop the whole robot, and refuse every command that could move it, until an operator resumes it.

        `reason` is kept in the latch for the panels, e.g. STOP_ALL_REASON or what a clearance came too close to.

        - Arms: stay stopped until `resume`.
        - Base: see BaseInterface.stop; `resume` switches its velocity controller on again.
        - Tools: every motor stops (`EndEffector.stop`); nothing restarts them.
        - Commands that could move any part raise RobotStopped until `resume` (`soft_stop.py`).

        ! Not an emergency stop: it needs wifi and the on-board nodes. Use the pendant or platform e-stop.
        ! Each part is stopped even if another raises; the error is logged.
        """
        self.soft_stop_latch.stopped, self.soft_stop_latch.reason = True, reason
        log = self._node.get_logger()
        log.warning(f"robot {self.config.serial}: SOFT STOP" + (f": {reason}" if reason else ""))
        try:
            self.base.stop()
        except Exception as error:
            log.error(f"robot {self.config.serial}: SOFT STOP of the base failed: {error!r}")
        if self.arms:
            try:
                self._call_sync(self._stop_arms, "stop arms")
            except Exception as error:
                log.error(f"robot {self.config.serial}: SOFT STOP of the arms failed: {error!r}")
        for arm in self.arms.values():
            if arm.end_effector is not None:
                try:
                    arm.end_effector.stop()
                except Exception as error:
                    log.error(f"robot {self.config.serial}: SOFT STOP of {arm.config.name}'s tool failed: {error!r}")

    def resume(self) -> bool:
        """Undo a soft stop: accept commands again, switch the base's velocity controller on, and lift the arms' stop.

        The arms restart once all are operational; the base moves again only when sent a twist or a path.

        Returns:
            bool: True if every request went out. False if the controller manager or the sync is not reachable.
        """
        self.soft_stop_latch.stopped, self.soft_stop_latch.reason = False, ""
        # * Afresh: started as it was, the velocity controller brakes from its speed at the stop, so the base creeps.
        base = self.base.controllers.restart(PLATFORM_VELOCITY_CONTROLLER)
        arms = self._call_sync(self._resume_arms, "resume arms") if self.arms else True
        return base and arms

    def _call_sync(self, client, what: str) -> bool:
        """Call a multi_arm_safety_sync service and log its answer.

        Args:
            client: The service client.
            what: What the call does, for the log.

        Returns:
            bool: True if the request went out. False if the sync is not reachable.
        """
        log = self._node.get_logger()
        if not client.service_is_ready():
            log.error(f"robot {self.config.serial}: cannot {what}, {SAFETY_SYNC} not reachable")
            return False
        log.warning(f"robot {self.config.serial}: {what}")
        client.call_async(Trigger.Request()).add_done_callback(
            lambda future: self._on_sync_answer(what, future))
        return True

    def _on_sync_answer(self, what: str, future) -> None:
        """Log the sync's answer to a `_call_sync` request."""
        try:
            response = future.result()
        except Exception as error:
            response, message = None, str(error)
        else:
            message = response.message if response is not None else "no answer"
        # ! Keep two separate log calls: rclpy raises if one call site changes severity.
        log = self._node.get_logger()
        if response is not None and response.success:
            log.info(f"robot {self.config.serial}: {what}: {message}")
        else:
            log.error(f"robot {self.config.serial}: {what}: {message}")

    def send_multi_arm_trajectory(self, positions: dict[str, Sequence[Sequence[float]]], duration: float,
                                  velocities: dict[str, Sequence[Sequence[float]]] | None = None) -> bool:
        """Send one trajectory to each arm, started together; nothing is sent unless both pass their checks.

        It goes to the relay as an action goal, whose answers `multi_arm_goal` keeps; without the relay's action
        server it goes out on the old topic, which gives no answer (`multi_arm_goal` is None).

        ! True only says it went out: the relay may still refuse the goal, a tick or more later (`MultiArmGoal`).

        Args:
            positions: Waypoints per arm name, as for `ArmInterface.build_trajectory`.
            duration: Total time for both, seconds.
            velocities: Waypoint velocities per arm name, the same arms as `positions`, or None.

        Returns:
            bool: True if sent. False (reason logged) if the robot lacks two arms or a trajectory is refused.

        Raises:
            RobotStopped: If the robot is soft stopped.
            NotLeased: If the running code does not have the robot's lease.
        """
        self.soft_stop_latch.check()
        self.lease_slot.check()
        if self._multi_arm is None:
            self._node.get_logger().error(f"robot {self.config.serial}: multi-arm trajectory "
                                          f"needs two arms, it has {len(self.arms)}")
            return False
        for given, what in ((positions, "waypoints"), (velocities, "velocities")):
            if given is not None and set(given) != set(self.arms):
                self._node.get_logger().error(f"robot {self.config.serial}: multi-arm trajectory needs "
                                              f"{what} for {sorted(self.arms)}, got {sorted(given)}")
                return False
        # trajectory1 / trajectory2 follow the configured arm order.
        first, second = self.arms.values()
        speeds = velocities or {}
        first_trajectory = first.build_trajectory(positions[first.config.name], duration,
                                                  speeds.get(first.config.name))
        second_trajectory = second.build_trajectory(positions[second.config.name], duration,
                                                    speeds.get(second.config.name))
        if first_trajectory is None or second_trajectory is None:
            return False
        if self._follow is not None and self._follow.server_is_ready():
            self.multi_arm_goal = goal = MultiArmGoal()
            message = FollowMultiArmTrajectory.Goal(trajectory1=first_trajectory, trajectory2=second_trajectory)
            self._follow.send_goal_async(message, feedback_callback=partial(self._on_goal_feedback, goal)) \
                .add_done_callback(partial(self._on_goal_answer, goal))
        else:
            self.multi_arm_goal = None
            if not self._said_topic:
                self._said_topic = True
                self._node.get_logger().warning(
                    f"robot {self.config.serial}: no {RELAY} action server; two-arm motions go out on the old "
                    f"topic, without the relay's answer (said once)")
            self._multi_arm.publish(MultiArmTrajectory(trajectory1=first_trajectory, trajectory2=second_trajectory))
        # * Each arm's `trajectories_sent` fires as for a trajectory of its own, so recordings see two-arm motions too.
        first.trajectory_sent(first_trajectory, duration)
        second.trajectory_sent(second_trajectory, duration)
        first.mark_executing()
        second.mark_executing()
        return True

    def hold(self) -> dict[str, bool]:
        """Stop every arm where it is and keep it there; the relay brakes both arms of a two-arm robot together.

        - The relay is asked when both arms run the trajectory controller and its hold service is up. Until it
          answers nothing else is sent; each arm's own `hold` goes out as soon as it refuses, or when it has not
          answered HOLD_ANSWER_DEADLINE after the request (a motion sent in between is then held too).
        - In every other case each arm's own `ArmInterface.hold` goes out at once.
        - ! Needs no lease and never raises or waits, like `ArmInterface.hold`.

        Returns:
            dict[str, bool]: Arm name -> whether its hold went out. With the relay asked: whether the arm's own
                hold could go out now too (a fresh joint state), so a True never rests on the relay alone.
        """
        log = self._node.get_logger()
        try:
            if self._relay_can_hold():
                if self._hold_asked is None:
                    log.warning(f"robot {self.config.serial}: hold: asking {RELAY} to brake both arms together")
                    self._hold_asked = asked = self._relay_hold.call_async(Trigger.Request())
                    self._hold_timer.reset()
                    asked.add_done_callback(self._on_hold_answer)
                return {name: arm.relay_holds() for name, arm in self.arms.items()}
        except Exception as error:
            log.error(f"robot {self.config.serial}: asking {RELAY} to hold failed: {error!r}")
        return self._hold_each()

    def _relay_can_hold(self) -> bool:
        """Whether the relay's hold covers this robot now: two arms, both under the trajectory controller, it is up."""
        return self._relay_hold is not None and all(
            arm.controllers.is_active(SCALED_JOINT_TRAJECTORY_CONTROLLER) for arm in self.arms.values()) \
            and self._relay_hold.service_is_ready()

    def _hold_each(self, why: str = "") -> dict[str, bool]:
        """Send each arm its own hold, dropping a request the relay has not answered; `why` is logged as an error.

        Returns:
            dict[str, bool]: Arm name -> whether its hold was sent (False too if it raised).
        """
        log = self._node.get_logger()
        self._hold_asked = None
        if why:
            log.error(f"robot {self.config.serial}: {why}; holding each arm by itself")
        holds = {}
        for name, arm in self.arms.items():
            try:
                holds[name] = bool(arm.hold())
            except Exception as error:
                holds[name] = False
                log.error(f"robot {self.config.serial}: HOLD of {name} failed: {error!r}")
        try:
            if self._hold_timer is not None:
                self._hold_timer.cancel()
        except Exception as error:
            log.error(f"robot {self.config.serial}: the hold deadline could not be cancelled: {error!r}")
        return holds

    # --- --- --- --- --- CALLBACKS (main thread) --- --- --- --- ---

    def _on_hold_answer(self, future) -> None:
        """The relay answered a hold: done if it held, else each arm gets its own; a late answer is ignored."""
        if future is not self._hold_asked:
            return
        try:
            response = future.result()
            message = response.message if response is not None else "no answer"
        except Exception as error:
            response, message = None, str(error)
        if response is not None and response.success:
            self._hold_asked = None
            self._hold_timer.cancel()
            self._node.get_logger().info(f"robot {self.config.serial}: {RELAY} holds both arms: {message}")
        else:
            self._hold_each(f"{RELAY} did not hold ({message})")

    def _on_hold_deadline(self) -> None:
        """The relay did not answer a hold in time: each arm gets its own."""
        if self._hold_asked is None:
            self._hold_timer.cancel()
            return
        self._hold_each(f"{RELAY} did not answer the hold within {HOLD_ANSWER_DEADLINE:g} s")

    def _on_goal_answer(self, goal: MultiArmGoal, future) -> None:
        """Note whether the relay took a goal, and wait for the result of one it took."""
        # ! Guarded: a raise here would reach the monitor's spin.
        try:
            handle = future.result()
        except Exception as error:
            handle, goal.message = None, f"the goal failed: {error}"
        goal.accepted = handle is not None and bool(handle.accepted)
        if not goal.accepted:
            goal.message = goal.message or f"{RELAY} did not take the goal"
            self._node.get_logger().error(f"robot {self.config.serial}: two-arm motion refused: {goal.message}")
            return
        try:
            handle.get_result_async().add_done_callback(partial(self._on_goal_result, goal))
        except Exception as error:
            self._node.get_logger().error(f"robot {self.config.serial}: cannot wait for the two-arm motion's "
                                          f"result: {error!r}")

    def _on_goal_feedback(self, goal: MultiArmGoal, message) -> None:
        """Keep a goal's newest feedback."""
        goal.feedback = message.feedback

    def _on_goal_result(self, goal: MultiArmGoal, future) -> None:
        """Keep how a goal ended; a result that never came leaves it open, as on the old topic."""
        log = self._node.get_logger()
        try:
            result = future.result().result
        except Exception as error:
            log.error(f"robot {self.config.serial}: no result for the two-arm motion: {error!r}")
            return
        goal.message, goal.error_codes = result.message, (int(result.error_code1), int(result.error_code2))
        goal.status = int(result.status)
        # ! Keep two separate log calls: rclpy raises if one call site changes severity.
        if goal.status == FollowMultiArmTrajectory.Result.SUCCESSFUL:
            log.info(f"robot {self.config.serial}: two-arm motion done: {goal.message}")
        else:
            log.error(f"robot {self.config.serial}: two-arm motion ended (status {goal.status}): {goal.message}")

    def _on_sync_status(self, message: SafetySyncStatus) -> None:
        """Hand each arm its entry of the sync's status, matched by namespace."""
        by_namespace = {status.name: status for status in message.arms}
        for arm in self.arms.values():
            status = by_namespace.get(arm.config.ros_namespace)
            if status is not None:
                arm.on_sync_status(status, message.stop_reason)
