"""Cindy with a real base interface whose base turns about a known point under the twists sent, seen by mocap."""

from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np
import pytest
from plugin_fakes import FakeContext, fake_arm, fake_node, fake_robot
from robot_fakes import Controllers, Publisher

from husky_assembly_teleop.robot_interface.base import PLATFORM_VELOCITY_CONTROLLER, BaseInterface, BaseState
from husky_assembly_teleop.robot_interface.event import Event
from husky_assembly_teleop.robot_interface.mocap_state import MocapSample

SERIAL = "a200-0806"
#: Cindy's arms, UR order: out of their stow pose.
LEFT = [-1.54, -0.04, -2.82, -1.9, -0.01, 1.58]
RIGHT = [1.52, -3.14, 2.78, -1.3, 0.03, -1.57]
#: Where the tracked point starts: x, y (m), yaw (rad).
START = (1.0, 2.0, 0.3)


class TurningBase:
    """Turns the base about a point `centre` metres behind its tracked point at `efficiency` of the turn rate sent.

    Each tick it moves by the twist sent `delay` seconds before (none while `deaf`), then mocap sees it (state and a
    relay message) while `live`, and the controller manager answers again.

    Attributes:
        pose: The tracked point now, x, y, yaw.
        live: Whether mocap sees it.
        deaf: Whether it ignores the twists, as a stalled base or one losing its commands.
    """

    def __init__(self, base: BaseInterface, centre: float, efficiency: float, delay: float = 0.0):
        """Start at START."""
        self.base, self.centre, self.efficiency, self.delay = base, centre, efficiency, delay
        self.pose, self.live, self.deaf, self._t = np.array(START), True, False, None
        #: The turn rate last sent at each tick, (seconds, ω).
        self._sent: list[tuple[float, float]] = []

    def tick(self, t: float) -> None:
        """Turn by the last twist over the time since the last tick, then report."""
        sent = self.base._cmd_vel.sent
        self._sent.append((t, sent[-1].angular.z if sent else 0.0))
        w = next((w for at, w in reversed(self._sent) if at <= t - self.delay + 1e-9), 0.0)
        if self._t is not None and w and not self.deaf:
            x, y, yaw = self.pose
            cx, cy = x - self.centre * math.cos(yaw), y - self.centre * math.sin(yaw)
            yaw += self.efficiency * w * (t - self._t)
            self.pose = np.array([cx + self.centre * math.cos(yaw), cy + self.centre * math.sin(yaw), yaw])
        self._t = t
        self.base.state.controllers.last_update_time = t
        if not self.live:
            return
        state = self.base.state
        position = np.array([self.pose[0], self.pose[1], 0.0])
        orientation = np.array([0.0, 0.0, math.sin(self.pose[2] / 2), math.cos(self.pose[2] / 2)])
        state.position, state.orientation, state.tracked, state.tracking_valid = position, orientation, True, True
        state.last_update_time = state.last_fix_time = t
        state.marker_errors.append((t, 0.0))
        self.base.mocap_messages.fire(MocapSample(True, position, orientation, 0.0, t, t))


def wiggle_lab(centre: float = 0.0, efficiency: float = 1.0, drive_root=None, delay: float = 0.0) -> SimpleNamespace:
    """Cindy, her arms measured, her base turning (`TurningBase`), in a FakeContext ticking it.

    Returns:
        SimpleNamespace: ctx, robot, base, driver.
    """
    ctx = FakeContext(robots=(SimpleNamespace(serial=SERIAL),), drive_root=drive_root, name="base_wiggle")
    ctx.config.recording_format = "npz"
    node = fake_node(ctx.now, ctx.logs)
    robot = fake_robot(node, SERIAL, [fake_arm(node, "left_ur_arm", LEFT), fake_arm(node, "right_ur_arm", RIGHT)])
    base = BaseInterface.__new__(BaseInterface)
    base._node, base._config, base._simulated = node, SimpleNamespace(serial=SERIAL, mocap_id=6), lambda: None
    base._latch, base._lease_slot = robot.soft_stop_latch, robot.lease_slot
    base.state = BaseState(estopped=False)
    base.state.controllers.active = PLATFORM_VELOCITY_CONTROLLER
    base.controllers = Controllers(base.state.controllers, f"/{SERIAL}", node)
    base._cmd_vel = Publisher()
    base.twists_sent, base.paths_sent = Event(f"{SERIAL}_twist"), Event(f"{SERIAL}_path")
    base.mocap_messages, base.odometry_messages = Event(f"{SERIAL}_mocap"), Event(f"{SERIAL}_odometry")
    robot.base = base
    ctx.world.robots[SERIAL] = robot
    driver = TurningBase(base, centre, efficiency, delay)
    ctx.step = driver.tick
    driver.tick(ctx.t)
    return SimpleNamespace(ctx=ctx, robot=robot, base=base, driver=driver)


@pytest.fixture(name="wiggle_lab")
def wiggle_lab_fixture():
    """`wiggle_lab`, to build one in a test."""
    return wiggle_lab
