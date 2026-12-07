"""The mirror's planner keeps a light copy of each state (core: `with_light_copy`); the verdicts stay compas_fab's.

compas_fab deep copies the state on every check, most of a check's time on a real cell. Both tests compare the
mirror's checks with the same checks under compas_fab's own copy: on Cindy holding a bar next to Belle, and on her
real cell at `B39_J_transfer` of process 261120_ (the Drive, read only; skipped without it), where the time of one
check before and after is printed (`pytest -s`).
"""

from __future__ import annotations

import time
from contextlib import contextmanager
from math import cos, sin
from statistics import median
from typing import Iterator

import numpy as np
import pytest
from compas_fab.robots import RobotCellState
from planning_fixtures import ALICE, BELLE, CINDY, DATA, design_scene, robot_config, step

from husky_assembly_teleop.drive import drive_root
from husky_assembly_teleop.plugins.process.loading import load_process
from husky_assembly_teleop.shared.assembly_planning.joints import arm_joint_names
from husky_assembly_teleop.shared.assembly_planning.process_steps import loaded_process
from husky_assembly_teleop.shared.assembly_planning.scene_for import scene_for
from husky_assembly_teleop.world.kinematics import stow_joints
from scaffolding_assembly_core.geometry import Pose, box_geometry
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.kinematics import link_pose
from scaffolding_assembly_core.mirrors.compas_fab import CompasFabMirror, with_light_copy
from scaffolding_assembly_core.robot import RobotObject
from scaffolding_assembly_core.scene import Attachment, Body, Scene, world_poses

ALICE_ID, BELLE_ID, CINDY_ID = (robot_id(f"a200-{serial}") for serial in (ALICE, BELLE, CINDY))
LEFT_TOOL, RIGHT_TOOL = "tools/a200-0806/left_ur_arm", "tools/a200-0806/right_ur_arm"
ARMS = arm_joint_names("left_ur_arm") + arm_joint_names("right_ur_arm")
#: Belle next to Cindy at the origin, her gripper's tip 2 cm inside Cindy's stowed left tool, nothing else touching.
BELLE_BASE = Pose((0.8026, 0.7413, 0.0), (0.0, 0.0, sin(-0.8251 / 2), cos(-0.8251 / 2)))
BELLE_JOINTS = (2.6562, -3.3941, 1.3807, -1.1312, 2.0589, -1.5733)
#: The real cell: Cindy carries bar B39 on both arms past Alice and Belle.
PROCESS, MOVEMENT, BAR = "data_design_study/261120_", "B39_J_transfer", "process/bars/B39"


@pytest.fixture(scope="module")
def mirror():
    """One mirror planning for Cindy, shared by the tests."""
    mirror = CompasFabMirror(CINDY_ID)
    yield mirror
    mirror.close()


@contextmanager
def compas_fabs_own_copy(mirror: CompasFabMirror) -> Iterator[None]:
    """Inside, the planner copies each state in full, as compas_fab does: the mirror's own way is taken off."""
    del mirror.planner.set_robot_cell_state
    try:
        yield
    finally:
        with_light_copy(mirror.planner)


def _checks(mirror: CompasFabMirror, postures: list[dict[str, float]], full_report: bool = False) -> tuple[list, float]:
    """The pairs `collisions` reports at each posture, and the median time of one check, ms."""
    pairs, times = [], []
    for joints in postures:
        started = time.perf_counter()
        pairs.append(mirror.collisions(joints, full_report))
        times.append(time.perf_counter() - started)
    return pairs, median(times) * 1e3


def _around(mirror: CompasFabMirror, count: int, spread: float) -> list[dict[str, float]]:
    """The synced posture, then `count - 1` postures with every arm joint up to `spread` rad from it."""
    home = np.array([mirror.state.robot_configuration[name] for name in ARMS])
    draws = np.random.default_rng(0).uniform(-spread, spread, size=(count - 1, len(ARMS)))
    return [dict(zip(ARMS, map(float, values))) for values in (home, *(home + draws))]


# ? Not `safety` yet: with it in the lab set, two servo tests of test_servo_part.py fail on another worker
#   (no ssik solver found for Alice); the cause is open.
def test_the_pairs_are_those_of_compas_fabs_own_copy(mirror, monkeypatch):
    """Free and colliding postures give the pairs of compas_fab's deep copy, and the synced state is as before.

    Cindy with both grippers and a bar on her left flange, Belle's gripper at her left tool.
    """
    cindy, belle = robot_config(CINDY), robot_config(BELLE)
    robots = {CINDY_ID: RobotObject(CINDY_ID, cindy.model, Pose(), stow_joints(cindy, cindy.model.movable_joints)),
              BELLE_ID: RobotObject(BELLE_ID, belle.model, BELLE_BASE,
                                    dict(zip(arm_joint_names("ur_arm"), BELLE_JOINTS)))}
    bar = Body("t/bar", box_geometry((0.8, 0.03, 0.03)), Attachment(CINDY_ID, "left_ur_arm_tool0", Pose((0, 0, 0.2))),
               touches=(LEFT_TOOL, f"{CINDY_ID}/left_ur_arm_wrist_3_link"))
    scene = Scene(bodies={bar.id: bar}, robots=robots)
    scene.world_poses = world_poses(scene.bodies, scene.robots,
                                    lambda robot, link: link_pose(robot.model.urdf, robot.base, robot.joints, link))
    mirror.sync(scene)
    before = mirror.state.copy()
    postures = _around(mirror, 40, 1.0)

    with monkeypatch.context() as patched:
        # * No check may copy a state in full: compas_fab's copy fails while the mirror checks its own way.
        patched.setattr(RobotCellState, "copy", lambda *args, **kwargs: pytest.fail("a state was copied in full"))
        light, _ = _checks(mirror, postures, full_report=True)
    with compas_fabs_own_copy(mirror):
        deep, _ = _checks(mirror, postures, full_report=True)

    assert light == deep
    assert [] in light and any(pairs for pairs in light), "free and colliding postures"
    hit = {name for pairs in light for pair in pairs for name in pair}
    assert {"t/bar", LEFT_TOOL, RIGHT_TOOL, BELLE_ID} <= hit, "the held bar, both grippers and Belle hit something"
    assert mirror.state == before


@pytest.mark.slow
def test_the_real_cell_of_a_carry_checks_the_same(mirror):
    """Cindy carrying B39: the pairs of compas_fab's deep copy at 60 postures, the state as before; prints the times.

    The cell holds her two grippers, the bar on her flange, Alice, Belle and the built bars.
    """
    root = drive_root()
    if root is None or not (root / PROCESS).is_dir():
        pytest.skip(f"needs HUSKY_DRIVE_ROOT with {PROCESS}")
    loaded = loaded_process(load_process(root / PROCESS, DATA))
    made = scene_for(loaded, step(loaded, MOVEMENT), design_scene(loaded, MOVEMENT),
                     tuple(robot_config(serial) for serial in (ALICE, BELLE, CINDY)))
    assert made.acting == CINDY_ID
    mirror.sync(made.scene)
    state = mirror.state
    assert state.tool_states[LEFT_TOOL].attached_to_group and state.tool_states[RIGHT_TOOL].attached_to_group
    assert state.rigid_body_states[BAR].attached_to_link, "the bar is held"
    assert not state.tool_states[ALICE_ID].is_hidden and not state.tool_states[BELLE_ID].is_hidden
    before = state.copy()
    postures = _around(mirror, 60, 0.6)

    light, light_ms = _checks(mirror, postures)
    with compas_fabs_own_copy(mirror):
        deep, deep_ms = _checks(mirror, postures)
        full, _ = _checks(mirror, postures[:10], full_report=True)

    assert light == deep
    assert light[0] == [] and any(pairs for pairs in light), "the design's posture is free, others collide"
    assert _checks(mirror, postures[:10], full_report=True)[0] == full
    assert mirror.state == before
    print(f"\n{MOVEMENT}: {len(state.rigid_body_states)} bodies, {sum(pairs == [] for pairs in light)} of "
          f"{len(postures)} postures free; one check {deep_ms:.1f} ms with compas_fab's copy, {light_ms:.1f} ms now")
