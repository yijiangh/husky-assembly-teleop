"""The guide check's planning calls on the real planners: which planner plans what, a drive, a planner that raises.

The drift test: `Planners.motion` must pick the planners the guide picks in God mode
(`test_guide_pipeline.test_god_mode_runs_b20_j_and_b20_r`).
"""

from __future__ import annotations

import math

import pytest
from planning_fixtures import ALICE, BELLE, CINDY, design_scene, purged_process, robot_config, step

from husky_assembly_teleop.experiments import guide_check_plans
from husky_assembly_teleop.experiments.assembly_plan_check import perturbed
from husky_assembly_teleop.experiments.guide_check_plans import Planners
from husky_assembly_teleop.plugins.assembly_guide.parts import GuidePart, floor_pose, schedule_parts
from husky_assembly_teleop.plugins.base_planner.search import GOAL_SHIFT, GOAL_TURN
from husky_assembly_teleop.shared.assembly_planning.steps import as_run
from husky_assembly_teleop.shared.movement_exec_contract import serial_of
from husky_assembly_teleop.shared.process_scene.scene_bodies import scene_bodies
from husky_assembly_teleop.world.kinematics import stow_joints
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.kinematics import link_pose
from scaffolding_assembly_core.scene import Scene, world_poses

#: The parts of B20_J and B20_R that plan a motion, by label, and what their planner's name starts with in the guide.
GUIDE_PLANNERS = {"B20_J_transfer: transfer, empty tools": "arm_planner.rrt_connect", "B20_J_insert: insert": "tamp.",
                  "B20_R_retreat: retreat": "tamp.", "B20_R_home: home": "arm_planner.rrt_connect"}


@pytest.fixture(scope="module")
def lab():
    """The purged process, the three robots' configs, the guide's parts by label, and the planners, closed after."""
    loaded = purged_process()
    configs = tuple(robot_config(digits) for digits in (ALICE, BELLE, CINDY))
    parts = {part.label: part for part in schedule_parts(loaded, configs, True)}
    planners = Planners(loaded, configs, log=lambda _line: None)
    yield loaded, configs, parts, planners
    planners.close()


def guide_scene(loaded, configs, part: GuidePart, offset: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> Scene:
    """The live scene as the guide plans a part in it: the robots at its movement's design start, its process bodies.

    Every robot has all its joints (stowed where the design gives none); the acting robot stands `offset` off its
    design base, and stowed where its start is only assumed from its own target, as before a transfer.
    """
    at = step(loaded, part.movement)
    scene = design_scene(loaded, part.movement)
    acting = robot_id(serial_of(loaded, part.action, configs))
    for config in configs:
        robot = scene.robots.get(robot_id(config.serial))
        if robot is None:
            continue
        stowed = stow_joints(config, config.model.movable_joints)
        assumed = robot.id == acting and at.assumed_from == "own target"
        robot.joints = stowed if assumed else {**stowed, **robot.joints}
        if robot.id == acting:
            robot.base = perturbed(robot.base, offset)
    # * The process plugin puts the movement as the panel shows it: with the workaround, the transfer with empty tools.
    shown = next(each for each in as_run(loaded.process, True).actions[part.action].movements
                 if each.id == part.movement)
    for body in scene_bodies(loaded.process, shown, configs, "process/"):
        scene.put(body)
    scene.world_poses = world_poses(scene.bodies, scene.robots, lambda robot, link: link_pose(
        robot.model.urdf, robot.base, robot.joints, link))
    for body_id in [body_id for body_id in scene.bodies if body_id not in scene.world_poses]:
        scene.remove(body_id)
    return scene


@pytest.mark.timeout(600)
def test_motion_picks_the_planners_the_guide_picks(lab):
    """B20_J's transfer and B20_R's way home on the arm planner, the insert and the retreat on tamp; all solved."""
    loaded, configs, parts, planners = lab
    for label, planner in GUIDE_PLANNERS.items():
        part = parts[label]
        planned = planners.motion(guide_scene(loaded, configs, part), part, serial_of(loaded, part.action, configs))
        assert planned.status == "solved", f"{label}: {planned.reason}"
        assert planned.planner.startswith(planner), f"{label}: planned by {planned.planner}"
        assert planned.joints and planned.tries >= 1 and planned.seconds > 0.0, label


@pytest.mark.timeout(300)
def test_drive_from_a_metre_away_ends_at_its_goal(lab):
    """Cindy, a metre behind B20_J's start base, gets a path to it; the goal planned to is the start base, or near."""
    loaded, configs, parts, planners = lab
    drive, transfer = parts["drive to B20_J's start"], parts["B20_J_transfer: transfer, empty tools"]
    serial = serial_of(loaded, drive.action, configs)
    yaw = drive.base[2]
    scene = guide_scene(loaded, configs, transfer, offset=(-math.cos(yaw), -math.sin(yaw), 0.0))
    start = floor_pose(scene.robots[robot_id(serial)].base)
    assert math.dist(start[:2], drive.base[:2]) == pytest.approx(1.0, abs=1e-6)
    planned = planners.drive(scene, drive, serial, drive.base)
    assert planned.status == "solved", planned.reason
    assert planned.planner.startswith("base_planner.") and planned.tries == 1
    # * A goal with little room may move a little for more (`roomier_goal`).
    assert math.dist(planned.base[:2], drive.base[:2]) <= GOAL_SHIFT + 1e-9
    assert abs(planned.base[2] - drive.base[2]) <= GOAL_TURN + 1e-9


def test_a_planner_that_raises_gives_a_failed_answer(lab, monkeypatch):
    """`motion` answers failed with the error's text instead of raising."""
    loaded, configs, parts, planners = lab

    def broken(*_args, **_kwargs):
        raise RuntimeError("the search broke")

    monkeypatch.setattr(guide_check_plans, "plan_arms", broken)
    part = parts["B20_R_home: home"]
    planned = planners.motion(guide_scene(loaded, configs, part), part, serial_of(loaded, part.action, configs))
    assert planned.status == "failed" and "the search broke" in planned.reason
    assert planned.joints is None
