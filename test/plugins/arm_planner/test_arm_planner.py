"""Tests for the arm planner's search (plugins/arm_planner/planner.py) in a compas_fab world."""

from __future__ import annotations

import threading
import time
from dataclasses import replace

import numpy as np
import pybullet as p
import pytest

from planning_fixtures import CINDY, design_scene, movement, purged_process, robot_config
from repo_paths import DATA
from husky_assembly_teleop.config import robot_config_from_serial
from husky_assembly_teleop.shared.execution.retime import retime
from husky_assembly_teleop.world.clearance import (ARM_MOVE, ARM_STOP_DISTANCE, FLOOR_PLAN_DISTANCE, ClearanceChecker,
                                                   unmatched_pairs)
from husky_assembly_teleop.world.lab import floor_body, is_floor, platform_links
from husky_assembly_teleop.shared.planner.rrt_connect import Corners
from husky_assembly_teleop.plugins.arm_planner import planner as planner_module
from husky_assembly_teleop.plugins.arm_planner.problem import Problem, load_problem, save_problem
from husky_assembly_teleop.shared.planner.plan_margins import (
    ARM_PLAN_MARGINS, OWN_ARM_MARGIN, RESOLUTION, on_own_arm, tool_arms)
from husky_assembly_teleop.world.base_collision import arm_prefix
from husky_assembly_teleop.plugins.arm_planner.planner import (ArmPath, _extend, joint_limits, path_hit, plan_arm,
                                                               plan_arms)
from husky_assembly_teleop.shared.assembly_planning.joints import arm_joint_names
from husky_assembly_teleop.shared.assembly_planning.movement import classify
from husky_assembly_teleop.world.stand_ins import with_stand_ins
from husky_assembly_teleop.shared.assembly_planning.mirrors import MirrorPool
from scaffolding_assembly_core.geometry import box_geometry
from scaffolding_assembly_core.robot import RobotObject
from scaffolding_assembly_core.scene import Attachment, Body, Scene
from scaffolding_assembly_core.ids import link_id, robot_id
from scaffolding_assembly_core.geometry import Pose

ALICE = "0804"
ARM = "ur_arm"
NAMES = arm_joint_names(ARM)


@pytest.fixture(scope="module")
def config():
    """Alice's config, loaded once."""
    return robot_config_from_serial(ALICE, DATA)


@pytest.fixture(scope="module")
def world():
    """One planning world shared by the tests: loading the models takes seconds."""
    world = MirrorPool()
    yield world
    world.close()


def snapshot(config, start, bodies=()) -> Scene:
    """Alice at the origin with her arm at `start`, and some bodies."""
    robot = RobotObject(robot_id(ALICE), config.model, Pose(), dict(zip(NAMES, start)))
    poses = {body.id: body.placement if isinstance(body.placement, Pose) else body.placement.offset
             for body in bodies}
    return Scene(bodies={body.id: body for body in bodies}, world_poses=poses, robots={robot.id: robot})


def synced(world, scene: Scene, serial: str = ALICE):
    """The robot's mirror synced to a scene, and the scene: the first two arguments of `plan_arm` and `path_hit`."""
    return world.sync(scene, serial), scene


def start_and_goal(config):
    """Stowed, and the same with the shoulder turned by half a turn."""
    start = np.array(config.arms[0].stow_joints)
    goal = start.copy()
    goal[0] -= np.pi
    return start, goal


def tool_at(world, config, joints) -> Pose:
    """Where tool0 is with the arm at `joints` (checked in the planning world)."""
    mirror = world.sync(snapshot(config, joints), ALICE)
    client = mirror.client
    state = p.getLinkState(client.robot_puid, client.robot_link_puids["ur_arm_tool0"],
                           physicsClientId=client.client_id)
    return Pose.from_arrays(state[4], (0.0, 0.0, 0.0, 1.0))


@pytest.mark.slow
def test_path_goes_around_a_box(world, config):
    """A box where the straight swing passes is avoided; every step of the path is clear by compas_fab's check."""
    start, goal = start_and_goal(config)
    middle = (start + goal) / 2
    box = Body("t/box", box_geometry((0.15, 0.15, 0.15)), tool_at(world, config, middle), label="the box")
    mirror, scene = synced(world, snapshot(config, start, (box,)))
    result = plan_arm(mirror, scene, ARM, goal, threading.Event())

    assert result.path is not None, result.reason
    assert not result.direct
    path = result.path
    np.testing.assert_allclose(path.start, start)
    np.testing.assert_allclose(path.goal, goal)
    steps = [q for q1, q2 in zip(path.points[:-1], path.points[1:]) for q in _extend(q1, q2)]
    for q in steps[::3]:
        assert mirror.collisions(dict(zip(NAMES, q))) == [], f"collides at {q}"


def test_target_in_collision_is_refused_with_a_reason(world, config):
    """A goal with the tool inside a box is refused, naming the box by its label."""
    start, goal = start_and_goal(config)
    box = Body("t/box", box_geometry((0.15, 0.15, 0.15)), tool_at(world, config, goal), label="the box")
    mirror, scene = synced(world, snapshot(config, start, (box,)))
    result = plan_arm(mirror, scene, ARM, goal, threading.Event())
    assert result.path is None and result.reason.startswith("target is in collision") and "the box" in result.reason


def test_held_body_counts(world, config):
    """A body held on tool0 that would hit a box at the target is refused, though the arm may touch the box."""
    start, goal = start_and_goal(config)
    held = Body("t/held", box_geometry((0.05, 0.05, 0.05)), Attachment("robots/0804", "ur_arm_tool0", Pose()),
                touches=("robots/0804",), label="the held part")
    box = Body("t/box", box_geometry((0.05, 0.05, 0.05)), tool_at(world, config, goal), touches=("robots/0804",),
               label="the box")
    mirror, scene = synced(world, snapshot(config, start, (held, box)))
    result = plan_arm(mirror, scene, ARM, goal, threading.Event())
    assert result.path is None and result.reason == "target is in collision: the held part with the box"


def test_start_in_collision_is_refused(world, config):
    """A start with the tool inside a box is refused before searching."""
    start, goal = start_and_goal(config)
    box = Body("t/box", box_geometry((0.15, 0.15, 0.15)), tool_at(world, config, start))
    mirror, scene = synced(world, snapshot(config, start, (box,)))
    result = plan_arm(mirror, scene, ARM, goal, threading.Event())
    assert result.path is None and result.reason.startswith("start is in collision")


def test_another_robot_in_a_box_does_not_block_the_plan(world, config):
    """Only what Alice and her tools touch counts: Belle standing in a box far away is not a start in collision."""
    start, goal = start_and_goal(config)
    belle = robot_config_from_serial("0805", DATA)
    other = RobotObject(robot_id("0805"), belle.model, Pose.from_arrays((4.0, 0.0, 0.0), (0, 0, 0, 1)),
                        dict(zip(NAMES, belle.arms[0].stow_joints)))
    box = Body("t/box", box_geometry((1.0, 1.0, 1.0)), Pose.from_arrays((4.0, 0.0, 0.5), (0, 0, 0, 1)))
    scene = snapshot(config, start, (box,))
    scene.robots[other.id] = other
    mirror, scene = synced(world, scene)
    assert mirror.collisions(full_report=True) == [], "Belle and the box both stand still: never checked"
    result = plan_arm(mirror, scene, ARM, goal, threading.Event())
    assert result.path is not None, result.reason


def box_near(world, config, joints, gap: float) -> Body:
    """A box `gap` from the arm at `joints`, as PyBullet measures it: one 0.3 m above the tool, moved straight at it."""
    geometry = box_geometry((0.1, 0.1, 0.1))
    above = np.add(tool_at(world, config, joints).position, (0.0, 0.0, 0.3))
    far = Body("t/near", geometry, Pose.from_arrays(above, (0, 0, 0, 1)), label="the box")
    client = world.sync(snapshot(config, joints, (far,)), ALICE).client
    box = client.rigid_bodies_puids["t/near"][0]
    points = [point for part in (client.robot_puid, *client.tools_puids.values())
              for point in p.getClosestPoints(part, box, 1.0, physicsClientId=client.client_id)]
    nearest = min(points, key=lambda point: point[8])
    toward = np.subtract(nearest[5], nearest[6]) * (1.0 - gap / nearest[8])
    return Body("t/near", geometry, Pose.from_arrays(above + toward, (0, 0, 0, 1)), label="the box")


@pytest.mark.parametrize("gap", [None, 0.005], ids=["free", "5 mm"])
def test_a_path_keeps_1_cm_or_as_much_as_a_closer_target_has(world, config, gap):
    """1 cm from everything where start and target allow it; a target closer than that sets the path's margin."""
    start, goal = start_and_goal(config)
    bodies = () if gap is None else (box_near(world, config, goal, gap),)
    mirror, scene = synced(world, snapshot(config, start, bodies))
    result = plan_arm(mirror, scene, ARM, goal, threading.Event())
    assert result.path is not None, result.reason
    margin, note = result.path.margin, result.path.margins.note()
    if gap is None:
        assert margin == ARM_PLAN_MARGINS.default and note == "keeps 1 cm", "no floor in the scene: no floor rule"
    else:
        # * PyBullet measures a gap about 2 mm smaller than it is (each convex shape is padded about 1 mm).
        assert gap - 0.003 - RESOLUTION <= margin <= gap and note.startswith("keeps only")
    assert result.path.slowed(2.0).margin == margin


@pytest.mark.slow
@pytest.mark.slow
@pytest.mark.parametrize("serial", ["0804", "0805", "0806"])
def test_each_tool_is_on_the_arm_the_self_check_puts_it_on(world, serial):
    """`tool_arms` (the planner's contact-only pairs) and `self_hit` (`arm_prefix` of each flange) agree, every robot.

    ! A tool marked on another arm than the self-check's would get a stop of 0 for a pair the self-check holds to 5 mm.
    """
    config = robot_config_from_serial(serial, DATA)
    joints = {name: value for arm in config.arms for name, value in zip(arm_joint_names(arm.name), arm.stow_joints)}
    robot = RobotObject(robot_id(serial), config.model, Pose(), joints)
    scene = Scene(bodies={}, world_poses={}, robots={robot.id: robot})
    mirror = world.sync(scene, serial)
    assert set(config.model.tools) <= set(config.model.tool_touches)
    assert tool_arms(mirror) == {tool.id: link_id(robot_id(serial), arm_prefix(flange))
                                 for flange, tool in config.model.tools.items()}


@pytest.mark.parametrize("gap", [0.002, 0.0])
def test_a_planned_clamp_names_the_pair_the_clearance_world_finds_and_lets_it_through(world, config, gap):
    """A box 2 mm from the target, or touching: the target trips the usual 5 mm, but not the plan's own pair stops.

    Every pair names parts the clearance's scene has; the planner knows which arm each tool is on.
    """
    start, goal = start_and_goal(config)
    near = box_near(world, config, goal, gap)
    mirror, scene = synced(world, snapshot(config, start, (near,)))
    assert tool_arms(mirror) == {config.model.tools[f"{ARM}_tool0"].id: f"{robot_id(ALICE)}/{ARM}_"}
    result = plan_arm(mirror, scene, ARM, goal, threading.Event())
    assert result.path is not None, result.reason
    margins = result.path.margins
    stops = ARM_MOVE.pair_stops(margins.unclamped, margins.close_parts())
    at_goal = snapshot(config, goal, (near,))
    assert stops and unmatched_pairs(at_goal, stops) == []
    checker = ClearanceChecker()
    try:
        def found(pair_margins: dict) -> list:
            assert checker.check(at_goal, [("move", robot_id(ALICE), ARM_STOP_DISTANCE, frozenset(), frozenset(), True,
                                            pair_margins)])
            while (answer := checker.finished()) is None:
                time.sleep(0.01)
            return answer

        (_key, why, hit), = found({})
        assert why == "came within 0.5 cm of the box" and frozenset(hit.contacts[0].pair) in stops
        assert found(stops) == []
    finally:
        checker.close()


def test_only_the_pair_already_close_keeps_less(world, config):
    """A box 5 mm from the target keeps that little; another, 7 mm from the arm halfway, still keeps 1 cm."""
    start, goal = start_and_goal(config)
    near = box_near(world, config, goal, 0.005)
    halfway = tuple(np.add(start, goal) / 2)
    mid = box_near(world, config, halfway, 0.007)
    mid.id, mid.label = "t/mid", "the halfway box"
    mirror, scene = synced(world, snapshot(config, start, (near, mid)))
    margins = ARM_PLAN_MARGINS.clamped_at(mirror, NAMES, start, goal)
    assert {clamp.second for clamp in margins.clamps} == {"t/near"}, "only the box at the target is closer at an end"
    hit = margins.search_check(mirror, NAMES)(halfway)
    assert hit is not None and hit[1] == "t/mid", "the halfway box keeps its 1 cm"
    result = plan_arm(mirror, scene, ARM, goal, threading.Event())
    assert result.path is not None, result.reason
    assert {clamp.second for clamp in result.path.margins.clamps} == {"t/near"}
    assert result.path.margin == margins.smallest == result.path.margins.clamps[0].kept
    note = result.path.margins.note()
    assert note.startswith("keeps only") and "t/near" in note and note.endswith("(usual 1 cm); elsewhere 1 cm")


def test_the_fine_check_finds_a_pass_between_two_of_the_search_checks():
    """Something only between 0.059 and 0.061 rad: the search's 0.05 rad steps never see it, the fine check does."""
    def check(q):
        return ("robots/a/link", "t/thin") if 0.059 < q[0] < 0.061 else None

    points = [(0.0,) * 6, (0.1,) + (0.0,) * 5]
    assert not any(check(q) for q in _extend(*points))
    assert planner_module.fine_hit(points, check) == ("robots/a/link", "t/thin")
    assert planner_module.fine_hit([(0.0,) * 6, (0.05,) + (0.0,) * 5], check) is None


def test_the_preview_follows_the_profile_sent():
    """The preview speeds up and slows down as the arm will: slow at the ends, halfway at half time; it clamps."""
    goal = np.array([1.0, 0.5, 0, 0, 0, 0])
    path = ArmPath.along(NAMES, np.array([[0.0] * 6, goal]))
    np.testing.assert_allclose(path.points, retime([[0.0] * 6, goal]).positions)
    assert path.timing is not None and path.timing.duration == path.duration and path.rests == 0
    np.testing.assert_allclose(path.sample(path.duration / 2), goal / 2, atol=1e-9)
    assert path.sample(path.duration / 4)[0] < 0.25
    np.testing.assert_allclose(path.sample(1e9), goal)


@pytest.mark.safety
def test_slowing_a_path_stretches_its_times_and_divides_its_speeds():
    """The same samples, 2.5 times as long at 1/2.5 the speed; slowing again is relative to the fastest timing."""
    corners = np.array([[0.0] * 6, [1.0, 0.5, 0, 0, 0, 0], [1.5, -0.5, 0.3, 0, 0, 0]])
    fast = ArmPath.along(NAMES, corners)
    slow = fast.slowed(2.5)
    np.testing.assert_allclose(slow.points, fast.points)
    assert slow.duration == pytest.approx(2.5 * fast.duration) and slow.fastest == pytest.approx(fast.duration)
    np.testing.assert_allclose(slow.velocities, fast.velocities / 2.5)
    np.testing.assert_allclose(slow.sample(slow.duration / 2), fast.sample(fast.duration / 2))
    assert slow.slowed(1.0).duration == pytest.approx(fast.duration)


def test_window_without_display_raises(config, monkeypatch):
    """Without an X display, asking for the window raises and leaves it closed; closing it is always fine."""
    monkeypatch.delenv("DISPLAY", raising=False)
    world = MirrorPool()
    try:
        start, _ = start_and_goal(config)
        with pytest.raises(RuntimeError, match="display"):
            world.set_gui(True, snapshot(config, start), ALICE)
        assert not world.gui
        world.set_gui(False, snapshot(config, start), ALICE)
    finally:
        world.close()


def test_a_given_path_is_checked_at_its_waypoints_and_between_them(world, config):
    """Clear without a box; a box on the swing hits the move to the goal, a box at the goal the goal itself."""
    start, goal = start_and_goal(config)
    assert path_hit(*synced(world, snapshot(config, start)), ARM, np.array([start, goal])) is None
    for joints, path, where in (((start + goal) / 2, [start, goal], "the move to waypoint 2"),
                                (goal, [goal], "waypoint 1")):
        box = Body("t/box", box_geometry((0.15, 0.15, 0.15)), tool_at(world, config, joints), label="the box")
        hit = path_hit(*synced(world, snapshot(config, start, (box,))), ARM, np.array(path))
        assert hit is not None and hit.message.startswith(where) and "the box" in hit.message, hit


def test_a_hit_lists_every_pair_that_blocks_it_with_its_contact(world, config):
    """A box at the goal: the arm side comes first and the contact overlaps; a box the arm never moves is not listed."""
    start, goal = start_and_goal(config)
    tool = tool_at(world, config, goal)
    box = Body("t/box", box_geometry((0.15, 0.15, 0.15)), tool, label="the box")
    static = Body("t/static", box_geometry((0.1, 0.1, 0.1)), Pose.from_arrays((0.0, 0.0, 0.25), (0, 0, 0, 1)))
    hit = path_hit(*synced(world, snapshot(config, start, (box, static))), ARM, np.array([goal]))

    assert hit.where == "waypoint 1" and hit.robot == robot_id(ALICE)
    assert all(b == "t/box" and a.startswith(f"{robot_id(ALICE)}/") or a.startswith("tools/") for a, b in hit.pairs)
    assert len(hit.contacts) == len(hit.pairs) and all(contact is not None for contact in hit.contacts)
    first = hit.contacts[0]
    assert first.pair == hit.pairs[0] and first.depth < 0.0
    assert np.linalg.norm(np.subtract(first.point_b, tool.position)) < 0.15
    assert hit.scene.robots[robot_id(ALICE)].joints[NAMES[0]] == pytest.approx(goal[0])


def test_a_start_in_collision_lists_every_pair(world, config):
    """The start is checked in full: a box at the chassis blocks it though the arm never moves it."""
    start, goal = start_and_goal(config)
    static = Body("t/static", box_geometry((0.1, 0.1, 0.1)), Pose.from_arrays((0.0, 0.0, 0.25), (0, 0, 0, 1)))
    result = plan_arm(*synced(world, snapshot(config, start, (static,))), ARM, goal, threading.Event())
    assert result.hit is not None and result.hit.where == "start" and result.reason == result.hit.message
    assert any("t/static" in pair for pair in result.hit.pairs)


def test_a_hit_moves_the_held_body_with_the_arm(world, config):
    """In the hit's scene, a body held on tool0 sits at the tool at the target, not where the snapshot had it."""
    start, goal = start_and_goal(config)
    held = Body("t/held", box_geometry((0.05, 0.05, 0.05)), Attachment(robot_id(ALICE), "ur_arm_tool0", Pose()),
                touches=(robot_id(ALICE),), label="the held part")
    box = Body("t/box", box_geometry((0.05, 0.05, 0.05)), tool_at(world, config, goal), touches=(robot_id(ALICE),))
    scene = snapshot(config, start, (held, box))
    result = plan_arm(*synced(world, scene), ARM, goal, threading.Event())
    assert result.hit.pairs == (("t/held", "t/box"),)
    moved = result.hit.scene.world_poses["t/held"].position
    np.testing.assert_allclose(moved, tool_at(world, config, goal).position, atol=1e-6)
    assert scene.robots[robot_id(ALICE)].joints[NAMES[0]] == pytest.approx(start[0])


def test_a_hit_on_another_robot_names_the_link_touched(world, config):
    """Another robot is one body to the check; the contact narrows it to the link the arm touched."""
    start, goal = start_and_goal(config)
    belle = robot_config_from_serial("0805", DATA)
    # * Her chassis sits about 0.26 to 0.36 m above her root: lowered so that it surrounds Alice's tool.
    root = Pose.from_arrays(np.subtract(tool_at(world, config, goal).position, (0.0, 0.0, 0.3)), (0, 0, 0, 1))
    other = RobotObject(robot_id("0805"), belle.model, root, dict(zip(NAMES, belle.arms[0].stow_joints)))
    scene = snapshot(config, start)
    scene.robots[other.id] = other
    hit = path_hit(*synced(world, scene), ARM, np.array([goal]))
    assert hit is not None and hit.pairs[0][1] == other.id
    touched = hit.contacts[0].pair[1]
    assert touched.startswith(f"{other.id}/") or touched in {tool.id for tool in belle.model.tools.values()}, touched


# --- --- --- --- --- joint limits --- --- --- --- ---

#: The dual-arm robot: its URDF limits shoulder lift to +-270 deg and the wrists to +-240 deg, inside the UR's +-360.
DUAL = "0806"
LEFT = "left_ur_arm"


def dual_mirror(world, at=None):
    """The dual-arm robot alone, both arms stowed, the left arm at `at` if given: its config, mirror and scene."""
    config = robot_config_from_serial(DUAL, DATA)
    joints = {}
    for arm in config.arms:
        joints.update(zip(arm_joint_names(arm.name), arm.stow_joints))
    if at is not None:
        joints.update(zip(arm_joint_names(LEFT), at))
    robot = RobotObject(robot_id(DUAL), config.model, Pose(), joints)
    return (config, *synced(world, Scene(robots={robot.id: robot}), DUAL))


def test_joint_limits_come_from_the_urdf_within_the_ur_limits(world):
    """The dual-arm robot's tighter URDF limits apply, a full turn keeps the UR's, the lift stops at pointing down."""
    _config, mirror, _scene = dual_mirror(world)
    lower, upper = joint_limits(mirror, arm_joint_names(LEFT))
    np.testing.assert_allclose(upper, np.radians([360.0, 90.0, 180.0, 240.0, 240.0, 240.0]), atol=1e-6)
    np.testing.assert_allclose(lower, np.radians([-360.0, -270.0, -180.0, -240.0, -240.0, -240.0]), atol=1e-6)


@pytest.mark.safety
def test_a_tool_keeps_half_a_millimetre_from_its_own_arm_and_every_other_pair_what_it_kept(world):
    """Cindy's left tool passes within a centimetre of its own wrist_1 as wrist_3 turns: no clamp, no smaller stop.

    The tool's distance to its own arm is set by that arm's joints alone, so it keeps OWN_ARM_MARGIN on the way; the
    margins of all other pairs, and so every clearance, are what they are without the rule.
    """
    config, mirror, _scene = dual_mirror(world)
    names = arm_joint_names(LEFT)
    start = tuple(next(arm for arm in config.arms if arm.name == LEFT).stow_joints)
    turned = (*start[:5], start[5] + np.radians(150.0))
    arms = tool_arms(mirror)
    tool, wrist = config.model.tools[f"{LEFT}_tool0"].id, link_id(robot_id(DUAL), f"{LEFT}_wrist_1_link")
    near = mirror.search_check(names, ARM_MOVE.plan).distances(turned)
    gap = {frozenset(pair): distance for pair, distance in near.items()}[frozenset((tool, wrist))]
    assert OWN_ARM_MARGIN < gap < ARM_MOVE.plan, "the posture this test needs: in wrist_3's band, under a millimetre"
    margins = ARM_PLAN_MARGINS.clamped_at(mirror, names, start, turned)
    assert not any(clamp.contact_only for clamp in margins.clamps)
    assert margins.search_check(mirror, names)(turned) is None
    # * Only a tool and the links of the arm it is on keep less; nothing about the clearance changes.
    with_rule, without = margins.pair_margins(mirror), replace(margins, own_arm=None).pair_margins(mirror)
    own = {pair for pair in with_rule if on_own_arm(arms, *pair)}
    assert frozenset((tool, wrist)) in own and all(with_rule[pair] == OWN_ARM_MARGIN for pair in own)
    assert {pair: margin for pair, margin in with_rule.items() if pair not in own} == without
    assert margins.unclamped == margins.smallest == ARM_MOVE.plan
    assert ARM_MOVE.pair_stops(margins.unclamped, margins.close_parts()) == {}


def test_a_target_past_a_joint_limit_is_refused(world):
    """A wrist target beyond the URDF's 240 deg is refused, naming the joint, before any search."""
    config, mirror, scene = dual_mirror(world)
    goal = np.array(config.arms[0].stow_joints if config.arms[0].name == LEFT else config.arms[1].stow_joints)
    goal[5] = np.radians(250.0)
    result = plan_arm(mirror, scene, LEFT, goal, threading.Event())
    assert result.path is None
    assert result.reason.startswith("the target is past the joint limits: left_ur_arm_wrist_3_joint")


def test_a_start_past_a_joint_limit_is_refused(world):
    """An arm already past a limit cannot be planned from; the message says to move it back."""
    config, _mirror, _scene = dual_mirror(world)
    stow = np.array(next(arm.stow_joints for arm in config.arms if arm.name == LEFT))
    start = stow.copy()
    start[3] = np.radians(-245.0)
    _config, mirror, scene = dual_mirror(world, start)
    result = plan_arm(mirror, scene, LEFT, stow, threading.Event())
    assert result.path is None and "wrist_1_joint" in result.reason and "move it back" in result.reason


def test_the_search_samples_only_within_the_joint_limits(world, monkeypatch):
    """Every sample the search draws lies within the URDF limits, however close start and goal are to them."""
    config, _mirror, _scene = dual_mirror(world)
    start = np.array(next(arm.stow_joints for arm in config.arms if arm.name == LEFT))
    start[4] = np.radians(230.0)
    _config, mirror, scene = dual_mirror(world, start)
    goal = start.copy()
    goal[0] += 0.5
    samples = []

    def fake_connect(start, goal, distance, sample, *_args, **_kwargs):
        samples.extend(sample() for _ in range(2000))
        return Corners([start, goal], direct=True)

    monkeypatch.setattr(planner_module, "connect", fake_connect)
    result = plan_arm(mirror, scene, LEFT, goal, threading.Event())
    assert result.path is not None, result.reason
    lower, upper = joint_limits(mirror, arm_joint_names(LEFT))
    assert np.all(np.array(samples) >= lower) and np.all(np.array(samples) <= upper)
    assert np.max(np.array(samples)[:, 4]) > np.radians(235.0)


def test_the_floor_lets_wheels_rest_on_it_but_not_an_arm_through_it(world, config):
    """The lab floor allows each robot's platform links, as the obstacles plugin sets it; an arm below it collides."""
    belle = robot_config_from_serial("0805", DATA)
    alice_id, belle_id = robot_id(ALICE), robot_id("0805")
    touches = tuple(link_id(robot, link) for robot, model in ((alice_id, config.model), (belle_id, belle.model))
                    for link in platform_links(model))
    floor = floor_body("obstacles", None, touches)
    start = start_and_goal(config)[0]
    robots = {**snapshot(config, start).robots,
              belle_id: RobotObject(belle_id, belle.model, Pose((2.0, 0.0, 0.0)),
                                    dict(zip(NAMES, belle.arms[0].stow_joints)))}
    scene = Scene(bodies={floor.id: floor}, world_poses={floor.id: floor.placement}, robots=robots)
    mirror = world.sync(scene, ALICE)
    assert mirror.collisions(full_report=True) == []
    check = mirror.search_check(NAMES)
    rng = np.random.default_rng(0)
    hits = [check(q) for q in rng.uniform(-np.pi, np.pi, size=(400, 6))]
    assert any(hit is not None and floor.id in hit for hit in hits), "no arm pose reached the floor"


def floor_scene(config, start):
    """Alice at `start` on the lab floor, as the obstacles plugin puts it (her platform links may touch it)."""
    touches = tuple(link_id(robot_id(ALICE), link) for link in platform_links(config.model))
    floor = floor_body("obstacles", None, touches)
    scene = snapshot(config, start)
    scene.bodies[floor.id], scene.world_poses[floor.id] = floor, floor.placement
    return scene, floor


def low_pose(world, config, low: float, high: float):
    """An arm pose its closest part is between `low` and `high` above the floor at, 1 cm clear of everything else."""
    start = start_and_goal(config)[0]
    scene, floor = floor_scene(config, start)
    mirror = world.sync(scene, ALICE)
    near, usual = mirror.search_check(NAMES, high), mirror.search_check(NAMES, ARM_PLAN_MARGINS.default)
    # * Within the joint limits the planner keeps (the shoulder lift never through pointing down).
    lower, upper = joint_limits(mirror, NAMES)
    rng = np.random.default_rng(1)
    for q in rng.uniform(np.maximum(lower, -np.pi), np.minimum(upper, np.pi), size=(4000, 6)):
        to_floor = [distance for pair, distance in near.distances(q).items() if floor.id in pair]
        if to_floor and low < min(to_floor) < high and usual(q) is None \
                and mirror.collisions(dict(zip(NAMES, q))) == []:
            return tuple(q), min(to_floor)
    raise AssertionError(f"no arm pose between {low} and {high} m above the floor")


def floor_only(mirror, margins):
    """A check of the floor's pairs only, at their margins in `margins`; every other pair for contact only."""
    return mirror.search_check(NAMES, 0.0, pair_margins={pair: margin for pair, margin in
                                                         margins.pair_margins(mirror).items()
                                                         if any(map(is_floor, pair))})


# * Under 1 s (the pose search samples 4000 poses without planning): left in the per-commit suite on purpose.
def test_the_floor_keeps_its_own_larger_margin(world, config):
    """A pose 2-4 cm above the floor clears the usual 1 cm but not the floor's 5 cm; only floor pairs get that."""
    start = start_and_goal(config)[0]
    q, _ = low_pose(world, config, 0.02, 0.04)
    scene, floor = floor_scene(config, start)
    mirror = world.sync(scene, ALICE)
    special = {pair: margin for pair, margin in ARM_PLAN_MARGINS.pair_margins(mirror).items()
               if margin != OWN_ARM_MARGIN}
    assert special and all(floor.id in pair for pair in special)
    assert set(special.values()) == {FLOOR_PLAN_DISTANCE}
    assert mirror.search_check(NAMES, ARM_PLAN_MARGINS.default)(q) is None
    hit = ARM_PLAN_MARGINS.search_check(mirror, NAMES)(q)
    assert hit is not None and floor.id in hit


@pytest.mark.slow
def test_a_path_to_a_target_well_above_the_floor_keeps_5_cm_from_it(world, config):
    """A target 6-9 cm above the floor clamps nothing: the whole path keeps the floor's 5 cm."""
    start = start_and_goal(config)[0]
    goal, _ = low_pose(world, config, 0.06, 0.09)
    scene, floor = floor_scene(config, start)
    mirror = world.sync(scene, ALICE)
    result = plan_arm(mirror, scene, ARM, goal, threading.Event())
    assert result.path is not None, result.reason
    assert result.path.margins.clamps == () and result.path.margins.note() == "keeps 1 cm, 5 cm from the floor"
    assert planner_module.fine_hit(result.path.waypoints, floor_only(mirror, ARM_PLAN_MARGINS)) is None


@pytest.mark.slow
def test_a_target_near_the_floor_keeps_what_it_has_there(world, config):
    """A target 2-4 cm above the floor clamps only the floor's margin, as for any close pair; the path holds it."""
    start = start_and_goal(config)[0]
    goal, height = low_pose(world, config, 0.02, 0.04)
    scene, floor = floor_scene(config, start)
    mirror = world.sync(scene, ALICE)
    margins = ARM_PLAN_MARGINS.clamped_at(mirror, NAMES, start, goal)
    assert margins.clamps and all(floor.id in (clamp.first, clamp.second) for clamp in margins.clamps)
    assert ARM_PLAN_MARGINS.default < margins.clamps[0].kept < height
    result = plan_arm(mirror, scene, ARM, goal, threading.Event())
    assert result.path is not None, result.reason
    assert result.path.margin == ARM_PLAN_MARGINS.default, "a floor 2-4 cm away leaves the usual 1 cm elsewhere"
    note = result.path.margins.note()
    assert note.startswith("keeps only") and "the floor" in note and "(usual 5 cm)" in note
    assert planner_module.fine_hit(result.path.waypoints, floor_only(mirror, margins)) is None, \
        "the path comes closer to the floor than the target"


@pytest.mark.slow
def test_both_of_cindys_arms_go_home_in_one_search(world):
    """B20_R's way home, both arms in one search: each ends at its goal, and every step of the path is clear."""
    purged = purged_process()
    serial = robot_config(CINDY).serial
    action, home = movement(purged, "B20_R_home")
    goal = classify(purged.process, action, home).goal_joints
    arms = ("left_ur_arm", "right_ur_arm")
    names = [name for arm in arms for name in arm_joint_names(arm)]
    scene = with_stand_ins(design_scene(purged, "B20_R_home"), {robot_id(serial)}).scene
    mirror = world.sync(scene, serial)
    result = plan_arms(mirror, scene, arms, [goal[name] for name in names], threading.Event())
    assert result.path is not None, result.reason
    path = result.path
    assert path.joint_names == tuple(names)
    np.testing.assert_allclose(path.goal, [goal[name] for name in names], atol=1e-9)
    steps = [q for q1, q2 in zip(path.points[:-1], path.points[1:]) for q in _extend(q1, q2)]
    for q in steps[::5]:
        assert mirror.collisions(dict(zip(names, q))) == [], f"collides at {q}"


def test_a_lift_past_pointing_down_is_refused_without_a_search(world, monkeypatch):
    """B169_J_transfer's goal: the left lift at +174.9 deg (the same pose as -185.1) is past the limit, said why."""
    config, _mirror, _scene = dual_mirror(world)
    stow = np.array(next(arm.stow_joints for arm in config.arms if arm.name == LEFT))
    start, goal = stow.copy(), stow.copy()
    start[1], goal[1] = np.radians(-5.0), np.radians(174.9)
    _config, mirror, scene = dual_mirror(world, start)
    monkeypatch.setattr(planner_module, "connect", lambda *args, **kwargs: pytest.fail("searched"))
    result = plan_arm(mirror, scene, LEFT, goal, threading.Event())
    assert result.path is None
    assert result.reason.startswith("the target is past the joint limits: left_ur_arm_shoulder_lift_joint at 174.9 "
                                    "deg, outside -270 to 90 deg (the upper arm would point down into the platform")


def test_a_failed_search_says_what_blocked_it(world, config):
    """No time to search around a box: the detail names the box as the blocker and the joint that turns most."""
    start, goal = start_and_goal(config)
    box = Body("t/box", box_geometry((0.15, 0.15, 0.15)), tool_at(world, config, (start + goal) / 2), label="the box")
    mirror, scene = synced(world, snapshot(config, start, (box,)))
    result = plan_arms(mirror, scene, (ARM,), goal, threading.Event(), 0.0)
    assert result.path is None and result.reason == "no path found in 0 s"
    assert " poses checked were blocked, mostly " in result.detail and "t/box 100 %" in result.detail
    assert result.detail.endswith("biggest turns: ur_arm_shoulder_pan_joint -180°, ur_arm_shoulder_lift_joint +0°, "
                                  "ur_arm_elbow_joint +0°")


@pytest.mark.safety
def test_a_cancel_after_the_search_found_a_path_ends_its_fine_check(world, config, monkeypatch):
    """The flag set once the search has its corners: the path's fine check stops at once, the plan is "cancelled"."""
    start, goal = start_and_goal(config)
    mirror, scene = synced(world, snapshot(config, start))
    abort = threading.Event()

    def connect(*_args, **_kwargs):
        abort.set()
        return Corners([tuple(start), tuple(goal)])

    monkeypatch.setattr(planner_module, "connect", connect)
    result = plan_arms(mirror, scene, (ARM,), goal, abort)
    assert result.path is None and result.reason == "cancelled"


def test_a_longer_time_limit_also_allows_more_tries(world, config, monkeypatch):
    """Twice the default time: the search may run twice as long and try twice as often (else the tries end it first)."""
    start, goal = start_and_goal(config)
    box = Body("t/box", box_geometry((0.15, 0.15, 0.15)), tool_at(world, config, (start + goal) / 2), label="the box")
    mirror, scene = synced(world, snapshot(config, start, (box,)))
    asked = []

    def connect(*_args, time_limit, max_iterations, **_kwargs):
        asked.append((time_limit, max_iterations))
        return Corners(None, "no path")

    monkeypatch.setattr(planner_module, "connect", connect)
    plan_arm(mirror, scene, ARM, goal, threading.Event())
    plan_arms(mirror, scene, (ARM,), goal, threading.Event(), 2 * planner_module.TIME_LIMIT)
    (default, default_tries), (longer, more_tries) = asked
    assert default <= planner_module.TIME_LIMIT < longer <= 2 * planner_module.TIME_LIMIT
    assert default_tries == planner_module.MAX_ITERATIONS and more_tries == 2 * default_tries


def test_a_saved_problem_loads_with_its_own_copy_of_each_urdf(world, config, tmp_path):
    """Saved and loaded, the request is the same, the robot reads its URDF copy, and the search runs on it."""
    start, goal = start_and_goal(config)
    scene = snapshot(config, start)
    folder = save_problem(Problem(scene, ALICE, (ARM,), tuple(goal), "no path found in 60 s", "detail"), tmp_path)
    loaded = load_problem(folder)
    robot = loaded.scene.robots[robot_id(ALICE)]
    assert robot.model.urdf == folder / "robots_0804.urdf" and robot.model.urdf.read_text() == \
        config.model.urdf.read_text()
    assert loaded.start == pytest.approx(tuple(start)) and loaded.goal == pytest.approx(tuple(goal))
    assert (loaded.arms, loaded.reason, loaded.detail) == ((ARM,), "no path found in 60 s", "detail")
    pool = MirrorPool()
    try:
        result = plan_arm(pool.sync(loaded.scene, ALICE), loaded.scene, ARM, loaded.goal, threading.Event())
    finally:
        pool.close()
    assert result.path is not None and result.direct, result.reason


#: Two poses 6-14 cm above the floor whose straight joint move dips under its 5 cm.
DIPPING_START = (2.365, 0.08, 0.297, 0.393, 1.045, -1.106)
DIPPING_GOAL = (2.071, 0.032, 1.345, 1.614, 0.547, -0.423)


@pytest.mark.slow
def test_a_straight_move_that_dips_towards_the_floor_is_searched_around_it(world, config):
    """The straight move comes under 5 cm of the floor, so the search goes round and keeps the floor's margin."""
    scene, _floor = floor_scene(config, np.array(DIPPING_START))
    mirror = world.sync(scene, ALICE)
    check = floor_only(mirror, ARM_PLAN_MARGINS)
    assert planner_module.fine_hit([DIPPING_START, DIPPING_GOAL], check) is not None, "the straight move must dip"
    result = plan_arm(mirror, scene, ARM, DIPPING_GOAL, threading.Event())
    assert result.path is not None, result.reason
    assert not result.direct and result.path.margins.clamps == ()
    assert planner_module.fine_hit(result.path.waypoints, check) is None
