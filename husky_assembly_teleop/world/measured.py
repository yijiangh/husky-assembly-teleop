"""
The measured world: where things actually are, as reported by sensors.

- ! Don't cache robot poses here: they live in each robot's RobotState, and two copies drift.
- ! Only ROS callbacks write here, on the main thread, so there is no locking; viser callbacks
  must go through PluginContext.submit.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

import numpy as np

from ..robot_interface.mocap_relay import MocapRelayInterface
from ..robot_interface.mocap_state import RawMarkers
from ..robot_interface.robot import HuskyRobotInterface


@dataclass
class TrackedObject:
    """A non-robot rigid body observed by mocap (measurement only, no geometry); judged like BaseState.

    Attributes:
        name: Stable identifier, matching the CellObject it corresponds to.
        mocap_id: Rigid-body id in the mocap system it is tracked by.
        position: World-frame position of the last valid fix, metres, or None before one.
        orientation: World-frame quaternion (x, y, z, w). Set with `position`.
        tracked: Whether the latest sample was valid. Implies `position` is set.
        tracking_valid: Whether NatNet tracked the body in the latest sample.
            False usually means hidden markers.
        marker_errors: (ROS time, marker error) of the valid samples in the last MARKER_ERROR_WINDOW, oldest first.
        marker_error: Mean marker error of the latest sample, metres.
        last_update_time: ROS time of the latest observation, seconds, or None.
        last_fix_time: ROS time of the latest valid observation, seconds, or None.
        markers: Raw markers of the latest observation, valid or not, or None before one.
    """

    name: str
    mocap_id: int
    position: np.ndarray | None = None
    orientation: np.ndarray | None = None
    tracked: bool = False
    tracking_valid: bool | None = None
    marker_error: float | None = None
    marker_errors: deque[tuple[float, float]] = field(default_factory=deque)
    last_update_time: float | None = None
    last_fix_time: float | None = None
    markers: RawMarkers | None = None


@dataclass
class WorldState:
    """Source of truth for everything measured.

    Attributes:
        robots: Connected robots, keyed by serial. Each owns its own RobotState.
        tracked_objects: Mocap-observed non-robot bodies, keyed by name. Changed only through
            PluginContext.track_object / untrack_object.
        mocap_relay: The mocap relay of the monitor's domain: the base calibrations it applies; None in tests.
    """

    robots: dict[str, HuskyRobotInterface] = field(default_factory=dict)
    tracked_objects: dict[str, TrackedObject] = field(default_factory=dict)
    mocap_relay: MocapRelayInterface | None = None

    def add_robot(self, robot: HuskyRobotInterface) -> None:
        """Register a robot.

        Args:
            robot: The interface to register. Its serial must be unique.

        Raises:
            ValueError: If a robot with the same serial is already registered.
        """
        serial = robot.config.serial
        if serial in self.robots:
            raise ValueError(f"robot {serial} is already registered")
        self.robots[serial] = robot

    def simulation_problem(self) -> str:
        """Why not everything is simulated; "" when all is.

        A robot's base, arm or tool is real, or no relay runs, or it reads Motive: the first of these, by name. Each
        part counts as simulated only while its announcements keep coming (`simulated_parts`). What only a full
        simulation may do asks this: the Assembly guide's God mode, the remote panel (`ui/remote.py`).
        """
        relay = self.mocap_relay
        if relay is None:
            return "no mocap relay runs"
        if not relay.state.simulated:
            return "the mocap relay reads Motive, not a simulation"
        for serial, robot in self.robots.items():
            if robot.base.simulation is None:
                return f"{serial}'s base is real"
            for name, arm in robot.arms.items():
                if arm.simulation is None:
                    return f"{serial} {name} is real"
                tool = arm.config.end_effector_namespace
                if tool and robot.simulated.get(tool) is None:
                    return f"{serial} {name}'s tool is real"
        return ""
