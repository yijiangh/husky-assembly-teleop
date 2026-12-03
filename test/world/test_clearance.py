"""The clearance checker: a robot too close to a scene body is found on the worker; one in the open is not."""

from __future__ import annotations

import time
from collections import deque
from functools import cache
from types import SimpleNamespace

import numpy as np
import pytest
from repo_paths import DATA
from robot_fakes import fake_arm

from husky_assembly_teleop.config import robot_config_from_serial
from husky_assembly_teleop.robot_interface.arm import STANDING_STATE_MAX_AGE
from husky_assembly_teleop.robot_interface.base import BaseState
from husky_assembly_teleop.world.base_collision import BaseCollisionWorld, covers, pair_margin
from husky_assembly_teleop.world.clearance import (ALL_ARMS, ARM_MOVE, ARM_STOP_DISTANCE, BASE_DRIVE, SELF_DISTANCE,
                                                   STOP_DISTANCE, ClearanceChecker, ClosePart, assumable_joints,
                                                   silent_standing, unmatched_pairs)
from husky_assembly_teleop.world.measured import WorldState
from scaffolding_assembly_core.geometry import Pose, box_geometry
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.kinematics import link_pose
from scaffolding_assembly_core.robot import RobotObject
from scaffolding_assembly_core.scene import Attachment, Body, Scene, world_poses
from scaffolding_assembly_core.urdf import UR_JOINT_NAMES

pytestmark = pytest.mark.safety

#: Alice and Belle.
CONFIGS = tuple(robot_config_from_serial(serial, DATA) for serial in ("0804", "0805"))
#: A wall across the floor at x = 1 m.
WALL = Body("obstacles/wall", box_geometry((0.2, 4.0, 1.0)), Pose((1.0, 0.0, 0.5)), label="wall")


def snapshot(config, x: float, unmeasured: frozenset = frozenset()) -> Scene:
    """Alice at (x, 0) facing the wall, arm at zero (`unmeasured`: joints not known), and the wall."""
    own = robot_id(config.serial)
    robots = {own: RobotObject(own, config.model, Pose((x, 0.0, 0.0)), {}, unmeasured=unmeasured)}
    bodies = {WALL.id: WALL}
    return Scene(bodies=bodies, robots=robots, world_poses=world_poses(
        bodies, robots, lambda robot, link: link_pose(robot.model.urdf, robot.base, robot.joints, link)))


def found(checker: ClearanceChecker, scene: Scene, own: str, assumable: frozenset = frozenset(),
          allowed: frozenset = frozenset(), check_self: bool = True, margin: float = STOP_DISTANCE,
          pair_margins: dict | None = None) -> list:
    """Check `own` in `scene`, these joints and other robots allowed to be unknown, and wait for the answer."""
    assert checker.check(scene, [("drive", own, margin, assumable, allowed, check_self, pair_margins or {})])
    for _ in range(600):
        answer = checker.finished()
        if answer is not None:
            return answer
        time.sleep(0.05)
    raise TimeoutError("the clearance check did not finish")


def test_a_robot_at_the_wall_is_too_close_and_one_in_the_open_is_not():
    """At the wall the check names it; two metres back it finds nothing; a busy checker skips a snapshot."""
    config = robot_config_from_serial("0804", DATA)
    own = robot_id(config.serial)
    checker = ClearanceChecker()
    try:
        assert found(checker, snapshot(config, -2.0), own) == []
        (key, why, hit), = found(checker, snapshot(config, 0.6), own)
        assert (key, why) == ("drive", f"came within {STOP_DISTANCE * 100:g} cm of {WALL.label}")
        assert hit.robot == own and hit.margin == STOP_DISTANCE and hit.pairs[0] == (own, WALL.id)
        # * The contact names the link that came close (the top plate reaches into the wall here), on the wall's face.
        contact = hit.contacts[0]
        assert contact.pair[0].startswith(f"{own}/") and contact.pair[1] == WALL.id
        assert contact.depth < STOP_DISTANCE and contact.point_b[0] == pytest.approx(0.9, abs=1e-3)
        assert hit.concave == frozenset() and hit.message.startswith("clearance: ")
        drive = [("drive", own, STOP_DISTANCE, frozenset(), frozenset(), True, {})]
        assert checker.check(snapshot(config, -2.0), drive)
        assert not checker.check(snapshot(config, -2.0), drive)
    finally:
        checker.close()


def test_an_unknown_arm_trips_a_strict_clearance_and_counts_as_stowed_in_a_lenient_one():
    """Arm joints never measured: strict says it cannot be checked; with the arm allowed, it is checked as it stands."""
    config = robot_config_from_serial("0804", DATA)
    own = robot_id(config.serial)
    unknown = frozenset(name for name in config.model.movable_joints if name.startswith("ur_arm_"))
    checker = ClearanceChecker()
    try:
        (_key, why, hit), = found(checker, snapshot(config, -2.0, unknown), own)
        assert why == "cannot be checked: ur_arm not measured" and hit is None
        allowed = assumable_joints(config.model.movable_joints, ["ur_arm"])
        assert allowed == unknown == assumable_joints(config.model.movable_joints, ALL_ARMS) & unknown
        assert found(checker, snapshot(config, -2.0, unknown), own, allowed) == []
        (_key, why, hit), = found(checker, snapshot(config, 0.6, unknown), own, allowed)
        assert why == f"came within {STOP_DISTANCE * 100:g} cm of {WALL.label}" and hit is not None
        # * Another arm's joints do not cover this one's.
        (_key, why, _hit), = found(checker, snapshot(config, -2.0, unknown), own,
                                   assumable_joints(config.model.movable_joints, ["left_ur_arm"]))
        assert why.startswith("cannot be checked")
    finally:
        checker.close()


def test_another_robot_that_lost_mocap_trips_unless_allowed_then_stands_where_last_seen():
    """Belle's base is not tracked: not allowed, Alice cannot be checked; allowed, Belle stands where last seen."""
    alice, belle = CONFIGS
    own, other = robot_id(alice.serial), robot_id(belle.serial)

    def scene(x: float) -> Scene:
        robots = {own: RobotObject(own, alice.model, Pose((x, -3.0, 0.0)), {}),
                  other: RobotObject(other, belle.model, Pose((0.0, -3.0, 0.0)), {}, base_tracked=False,
                                     base_time=1.0)}
        return Scene(robots=robots, world_poses={})

    checker = ClearanceChecker()
    try:
        (_key, why, hit), = found(checker, scene(-3.0), own)
        assert why == f"cannot be checked: {other.split('/')[1]}: base not measured" and hit is None
        assert found(checker, scene(-3.0), own, allowed=frozenset({other})) == []
        (_key, why, hit), = found(checker, scene(-0.8), own, allowed=frozenset({other}))
        assert why == f"came within {STOP_DISTANCE * 100:g} cm of {other}" and hit is not None
    finally:
        checker.close()


def stowed(config) -> dict[str, float]:
    """Every arm of a robot at its stow pose, by joint name."""
    return {f"{arm.name}_{name}": value for arm in config.arms for name, value in zip(UR_JOINT_NAMES, arm.stow_joints)}


def alone(config, joints: dict[str, float], bodies=()) -> Scene:
    """One robot at the origin with these joints, and bodies (some held), nothing else."""
    own = robot_id(config.serial)
    robots = {own: RobotObject(own, config.model, Pose(), joints)}
    bodies = {body.id: body for body in bodies}
    return Scene(bodies=bodies, robots=robots, world_poses=world_poses(
        bodies, robots, lambda robot, link: link_pose(robot.model.urdf, robot.base, robot.joints, link)))


def standing_world(age: float, **arm_state) -> WorldState:
    """Belle (0805) with a live base, her arm's joints last measured `age` seconds before 100, still unless told."""
    arm = fake_arm(now=100.0 - age)
    for name, value in arm_state.items():
        setattr(arm.state, name, value)
    base = SimpleNamespace(mocap_id=1, state=BaseState())
    base.state.marker_errors, base.state.last_fix_time = deque([(99.95, 0.0)]), 99.95
    world = WorldState()
    world.robots["0805"] = SimpleNamespace(arms={"ur_arm": arm}, base=base)
    return world


@pytest.mark.parametrize("age, arm_state, standing", [
    (0.8, {}, True), (STANDING_STATE_MAX_AGE + 0.1, {}, False), (0.8, {"is_executing": True}, False),
    (0.8, {"last_slight_motion_time": 99.15}, False), (0.8, {"last_slight_motion_time": 90.0}, True),
    (0.8, {"last_update_time": None}, False)])
def test_only_a_robot_that_stood_when_its_joints_fell_silent_may_stay_silent(age, arm_state, standing):
    """Silent briefly after standing still: where last seen; after moving, too long, or never measured: not known."""
    assert (silent_standing(standing_world(age, **arm_state), 100.0) == {robot_id("0805")}) is standing


def test_a_silent_robot_without_a_mocap_fix_may_not_stay_silent():
    """Its base pose is lost too: it must be known."""
    world = standing_world(0.8)
    world.robots["0805"].base.state.marker_errors.clear()
    assert silent_standing(world, 100.0) == frozenset()


def test_a_standing_silent_robot_is_checked_where_last_seen_if_allowed():
    """Belle's joints silent: not allowed, Alice cannot be checked; allowed, nothing is found in the open."""
    alice, belle = CONFIGS
    own, other = robot_id(alice.serial), robot_id(belle.serial)
    scene = Scene(robots={own: RobotObject(own, alice.model, Pose((-3.0, -3.0, 0.0)), {}),
                          other: RobotObject(other, belle.model, Pose((0.0, -3.0, 0.0)), {}, base_time=99.9,
                                             unmeasured=frozenset(belle.model.movable_joints), joints_time=99.2)},
                  world_poses={})
    checker = ClearanceChecker()
    try:
        (_key, why, _hit), = found(checker, scene, own)
        assert why.startswith(f"cannot be checked: {other.split('/')[1]}")
        assert found(checker, scene, own, allowed=frozenset({other})) == []
    finally:
        checker.close()


@pytest.mark.parametrize("serial", ["0804", "0805", "0806"])
def test_every_robot_stowed_is_clear_of_itself(serial):
    """Stowed, no link, tool or arm comes within SELF_DISTANCE of the same robot: no false hit on any robot."""
    config = robot_config_from_serial(serial, DATA)
    world = BaseCollisionWorld()
    try:
        world.sync(alone(config, stowed(config)))
        assert world.self_hit(robot_id(config.serial), SELF_DISTANCE, "stowed") is None
    finally:
        world.close()


def test_a_gripper_turned_on_its_wrist_is_clear_of_its_own_arm():
    """Cindy's gripper passes within a centimetre of its own wrist_1 as wrist_3 turns: only a touch would count."""
    config = robot_config_from_serial("0806", DATA)
    joints = stowed(config)
    joints["left_ur_arm_wrist_3_joint"] += np.radians(150.0)
    world = BaseCollisionWorld()
    try:
        world.sync(alone(config, joints))
        assert world.self_hit(robot_id(config.serial), SELF_DISTANCE, "turned") is None
    finally:
        world.close()


def test_an_arm_folded_into_itself_and_a_bar_into_its_robot_are_found_and_named():
    """Elbow folded: arm links against each other; a 1 m bar held at tool0 when stowed: the bar against the rack."""
    config = robot_config_from_serial("0804", DATA)
    own = robot_id(config.serial)
    folded = {**stowed(config), "ur_arm_elbow_joint": 2.85}
    bar = Body("bars/b", box_geometry((0.03, 0.03, 1.0)), Attachment(own, "ur_arm_tool0", Pose((0.0, 0.0, 0.5))),
               label="the bar")
    checker = ClearanceChecker()
    try:
        (_key, why, hit), = found(checker, alone(config, folded), own)
        assert why == "came within 0.5 cm of itself: ur_arm_upper_arm_link with ur_arm_wrist_1_link"
        assert hit.robot == own and hit.contacts[0] is not None
        (_key, why, hit), = found(checker, alone(config, stowed(config), (bar,)), own)
        assert why.startswith("came within 0.5 cm of itself: the bar with ") and hit.pairs[0][0] == bar.id
        short = Body("bars/s", box_geometry((0.03, 0.03, 0.05)), Attachment(own, "ur_arm_tool0", Pose()),
                     label="a short bar")
        assert found(checker, alone(config, stowed(config), (short,)), own) == [], "held at the flange: allowed"
        assert found(checker, alone(config, folded), own, check_self=False) == [], "a base drive: its arms stand still"
    finally:
        checker.close()


@pytest.mark.safety
@pytest.mark.parametrize("kind, plan_margin, stop", [
    (ARM_MOVE, None, 0.005), (ARM_MOVE, 0.01, 0.005), (ARM_MOVE, 0.006, 0.003), (ARM_MOVE, 0.0, 0.0),
    (BASE_DRIVE, None, 0.05), (BASE_DRIVE, 0.3, 0.05), (BASE_DRIVE, 0.1, 0.05), (BASE_DRIVE, 0.02, 0.01),
])
def test_a_clearance_stays_below_the_margin_its_move_was_planned_with(kind, plan_margin, stop):
    """Arm 1 cm / 5 mm, base 10 cm / 5 cm; a plan keeping less stops at half of it, and says so."""
    assert kind.stop_for(plan_margin) == pytest.approx(stop)
    assert bool(kind.close_note(plan_margin)) == (plan_margin is not None and plan_margin < kind.plan)


# * Pair clearances: a plan's parts kept closer stop at their own distance, everything else at the usual one.

#: Two boxes, one in front of the robot (+x) and one behind (-x).
FRONT, BACK = "obstacles/front", "obstacles/back"
#: Cindy's left wrist_1 and her own left tool, the pair the lab's arm plan clamped to 0.5 mm.
WRIST, TOOL = "robots/a200-0806/left_ur_arm_wrist_1_link", "tools/a200-0806/left_ur_arm"


def boxed(config, front: float, back: float) -> Scene:
    """The robot stowed at the origin, a tall box `front` metres in front of it and one `back` metres behind it.

    The front box starts 30 cm up, so only the robot's top plate comes near it.
    """
    gap_front, gap_back, _part = _gaps(config.serial)
    boxes = (Body(FRONT, box_geometry((0.1, 2.0, 2.0)), Pose((1.0 - gap_front + front, 0.0, 1.3)), label="front"),
             Body(BACK, box_geometry((0.1, 2.0, 2.0)), Pose((-1.0 + gap_back - back, 0.0, 1.0)), label="back"))
    return alone(config, stowed(config), boxes)


@cache
def _gaps(serial: str) -> tuple[float, float, str]:
    """The robot stowed: its gap to a front box at x = 1 m and to a back box at x = -1 m; its link nearest the front."""
    config = robot_config_from_serial(serial, DATA)
    own = robot_id(config.serial)
    boxes = (Body(FRONT, box_geometry((0.1, 2.0, 2.0)), Pose((1.0, 0.0, 1.3))),
             Body(BACK, box_geometry((0.1, 2.0, 2.0)), Pose((-1.0, 0.0, 1.0))))
    world = BaseCollisionWorld()
    try:
        world.sync(alone(config, stowed(config), boxes))
        hit = world.collision_hit(own, 2.0, "probe")
    finally:
        world.close()
    contacts = {pair[1]: contact for pair, contact in zip(hit.pairs, hit.contacts)}
    return contacts[FRONT].depth, contacts[BACK].depth, contacts[FRONT].pair[0]


def test_a_pair_an_arm_plan_keeps_closer_stops_at_its_own_distance_and_the_rest_at_the_usual():
    """A clamp of 2 mm: its box 3 mm away keeps going; the other box at 3 mm still trips at 5 mm; 0.5 mm trips."""
    config = CONFIGS[0]
    own, part = robot_id(config.serial), _gaps(config.serial)[2]
    pairs = {frozenset((part, FRONT)): 0.001}
    checker = ClearanceChecker()
    try:
        (_key, why, _hit), = found(checker, boxed(config, 0.003, 0.02), own, margin=ARM_STOP_DISTANCE)
        assert why == "came within 0.5 cm of front", "without its own stop, the usual one"
        assert found(checker, boxed(config, 0.003, 0.02), own, margin=ARM_STOP_DISTANCE, pair_margins=pairs) == []
        (_key, why, hit), = found(checker, boxed(config, 0.003, 0.003), own, margin=ARM_STOP_DISTANCE,
                                  pair_margins=pairs)
        assert why == "came within 0.5 cm of back" and [pair[1] for pair in hit.pairs] == [BACK]
        (_key, why, hit), = found(checker, boxed(config, 0.0005, 0.02), own, margin=ARM_STOP_DISTANCE,
                                  pair_margins=pairs)
        assert why == "came within 0.1 cm of front" and hit.margin == 0.001
    finally:
        checker.close()


def test_a_body_a_base_plan_passes_closer_stops_at_its_own_distance_and_the_rest_at_5_cm():
    """A body kept at 2 cm stops at 1 cm: 3 cm from it drives on, another body at 3 cm still trips at 5 cm."""
    config = CONFIGS[0]
    own = robot_id(config.serial)
    checker = ClearanceChecker()
    try:
        for pairs in ({frozenset({FRONT}): 0.01}, {frozenset((own, FRONT)): 0.01}):
            assert found(checker, boxed(config, 0.03, 0.10), own, check_self=False, pair_margins=pairs) == []
            (_key, why, _hit), = found(checker, boxed(config, 0.03, 0.03), own, check_self=False,
                                       pair_margins=pairs)
            assert why == "came within 5 cm of back"
    finally:
        checker.close()


def test_a_pair_naming_nothing_in_the_scene_keeps_the_usual_stop():
    """A link the robot does not have, a body gone: never matched, so the usual 5 mm holds, and the start says so."""
    config = CONFIGS[0]
    own, part = robot_id(config.serial), _gaps(config.serial)[2]
    lost = {frozenset((f"{own}/no_such_link", FRONT)): 0.001, frozenset(("obstacles/gone",)): 0.001}
    scene = boxed(config, 0.003, 0.02)
    assert unmatched_pairs(scene, {**lost, frozenset((part, FRONT)): 0.001, frozenset((own, BACK)): 0.001}) == \
        list(lost)
    checker = ClearanceChecker()
    try:
        (_key, why, _hit), = found(checker, scene, own, margin=ARM_STOP_DISTANCE, pair_margins=lost)
        assert why == "came within 0.5 cm of front"
    finally:
        checker.close()


def test_a_self_pair_kept_closer_stops_at_its_own_distance():
    """Elbow folded until upper arm and wrist_1 are 2.5 mm apart: within SELF_DISTANCE, unless they keep their own."""
    config = CONFIGS[0]
    own = robot_id(config.serial)
    scene = alone(config, {**stowed(config), "ur_arm_elbow_joint": 2.82})
    checker = ClearanceChecker()
    try:
        (_key, why, _hit), = found(checker, scene, own, margin=ARM_STOP_DISTANCE)
        assert why == "came within 0.5 cm of itself: ur_arm_upper_arm_link with ur_arm_wrist_1_link"
        pairs = {frozenset((f"{own}/ur_arm_upper_arm_link", f"{own}/ur_arm_wrist_1_link")): 0.001}
        assert found(checker, scene, own, margin=ARM_STOP_DISTANCE, pair_margins=pairs) == []
    finally:
        checker.close()


def test_a_self_pair_with_its_own_stop_leaves_the_other_self_pairs_at_self_distance():
    """A key for wrist_2 and the upper arm does not cover the upper arm and wrist_1, 2.5 mm apart: those still trip."""
    config = CONFIGS[0]
    own = robot_id(config.serial)
    scene = alone(config, {**stowed(config), "ur_arm_elbow_joint": 2.82})
    pairs = {frozenset((f"{own}/ur_arm_upper_arm_link", f"{own}/ur_arm_wrist_2_link")): 0.0}
    checker = ClearanceChecker()
    try:
        (_key, why, _hit), = found(checker, scene, own, margin=ARM_STOP_DISTANCE, pair_margins=pairs)
        assert why == "came within 0.5 cm of itself: ur_arm_upper_arm_link with ur_arm_wrist_1_link"
    finally:
        checker.close()


#: A bar the robot holds, sticking out in front of it, and a small box beside the bar.
HELD, SIDE = "bars/held", "obstacles/side"


def holding(config, front: float, side: float) -> Scene:
    """The robot stowed holding a bar out in front, the front box `front` from its end, a small box `side` beside it."""
    own = robot_id(config.serial)
    gap_front, gap_side = _held_gaps(config.serial)
    bodies = (Body(HELD, box_geometry((0.6, 0.03, 0.03)), Attachment(own, "base_link", Pose((0.6, 0.0, 0.5))),
                   label="the bar"),
              Body(FRONT, box_geometry((0.1, 2.0, 2.0)), Pose((1.5 - gap_front + front, 0.0, 1.3)), label="front"),
              Body(SIDE, box_geometry((0.1, 0.1, 0.1)), Pose((0.6, 0.5 - gap_side + side, 0.632)), label="side"))
    return alone(config, stowed(config), bodies)


@cache
def _held_gaps(serial: str) -> tuple[float, float]:
    """How far the held bar is from the front box at x = 1.5 m and from the side box at y = 0.5 m."""
    config = robot_config_from_serial(serial, DATA)
    own = robot_id(config.serial)
    bodies = (Body(HELD, box_geometry((0.6, 0.03, 0.03)), Attachment(own, "base_link", Pose((0.6, 0.0, 0.5)))),
              Body(FRONT, box_geometry((0.1, 2.0, 2.0)), Pose((1.5, 0.0, 1.3))),
              Body(SIDE, box_geometry((0.1, 0.1, 0.1)), Pose((0.6, 0.5, 0.632))))
    world = BaseCollisionWorld()
    try:
        world.sync(alone(config, stowed(config), bodies))
        hit = world.collision_hit(own, 2.0, "probe")
    finally:
        world.close()
    contacts = {pair: contact for pair, contact in zip(hit.pairs, hit.contacts)}
    return contacts[(HELD, FRONT)].depth, contacts[(HELD, SIDE)].depth


def test_a_body_a_base_plan_keeps_closer_lowers_the_stop_for_the_held_bar_too_and_nothing_else():
    """The bar 3 cm from a body kept at 2 cm drives on; the bar 3 cm from another body still trips at 5 cm."""
    config = CONFIGS[0]
    own = robot_id(config.serial)
    pairs = {frozenset({FRONT}): 0.01}
    checker = ClearanceChecker()
    try:
        (_key, why, _hit), = found(checker, holding(config, 0.03, 0.10), own, check_self=False)
        assert why == "came within 5 cm of front", "without its own stop, the usual one"
        assert found(checker, holding(config, 0.03, 0.10), own, check_self=False, pair_margins=pairs) == []
        (_key, why, hit), = found(checker, holding(config, 0.03, 0.03), own, check_self=False, pair_margins=pairs)
        assert why == "came within 5 cm of side" and hit.pairs == ((HELD, SIDE),)
    finally:
        checker.close()


def test_a_robot_id_names_its_links_and_tools_and_the_largest_own_margin_wins():
    """A plan names another robot whole; two keys naming one pair keep the larger; never above the usual margin."""
    assert covers("robots/belle", "robots/belle/base_link") and covers("robots/belle", "tools/belle/ur_arm")
    assert not covers("robots/bel", "robots/belle/base_link") and not covers(WRIST, "robots/a200-0806/base_link")
    margins = {frozenset(("robots/belle", "bars/b")): 0.002, frozenset(("robots/belle/wrist", "bars/b")): 0.001,
               frozenset(("bars/c",)): 0.01}
    assert pair_margin(margins, ("bars/b", "robots/belle/wrist"), 0.005) == 0.002
    assert pair_margin(margins, ("tools/belle/ur_arm", "bars/b"), 0.005) == 0.002
    assert pair_margin(margins, ("robots/alice/wrist", "bars/b"), 0.005) == 0.005, "no key names it"
    assert pair_margin(margins, ("bars/c", "robots/alice/wrist"), 0.05) == 0.01, "one id: either side"
    assert pair_margin(margins, ("robots/alice/wrist", "bars/c"), 0.005) == 0.005, "never above the usual"


def test_the_note_names_the_part_with_its_own_stop_and_says_everything_else_keeps_the_usual():
    """A bar kept at 0.5 mm stops at 0.25 mm; a tool and its own arm on contact; a floor at 3 cm keeps the usual."""
    clamp = ClosePart(frozenset((WRIST, "bars/b")), 0.0005, "left_ur_arm_wrist_1_link and b")
    floor = ClosePart(frozenset((WRIST, "obstacles/floor")), 0.03, "left_ur_arm_wrist_1_link and the floor")
    assert ARM_MOVE.pair_stops(0.01, (clamp, floor)) == {clamp.ids: pytest.approx(0.00025)}
    assert ARM_MOVE.close_note(0.01, (clamp, floor)) == (
        "the plan keeps only 0.05 cm between left_ur_arm_wrist_1_link and b, so its clearance there is 0.025 cm; "
        "everything else keeps the usual 0.5 cm")
    assert ARM_MOVE.close_note(0.01, (floor,)) == "" and ARM_MOVE.pair_stops(0.01, (floor,)) == {}
    tool = ClosePart(frozenset((WRIST, TOOL)), 0.0005, "left_ur_arm_wrist_1_link and the left_ur_arm tool", True)
    assert ARM_MOVE.pair_stops(0.01, (tool,)) == {tool.ids: 0.0}
    assert ARM_MOVE.close_note(0.01, (tool,)) == (
        "the plan keeps only 0.05 cm between left_ur_arm_wrist_1_link and the left_ur_arm tool, a tool and its own "
        "arm, which the clearance checks for contact only; everything else keeps the usual 0.5 cm")
    bars = (ClosePart(frozenset({"bars/B25"}), 0.035, "the robot and B25"),
            ClosePart(frozenset({"bars/B26"}), 0.0, "the robot and B26"))
    assert BASE_DRIVE.pair_stops(0.1, bars) == {bars[0].ids: pytest.approx(0.0175), bars[1].ids: 0.0}
    assert BASE_DRIVE.close_note(0.1, bars) == (
        "the plan only keeps free of contact between the robot and B26, so its clearance trips there on contact "
        "only (and 1 more with its own); everything else keeps the usual 5 cm")
    # * A Margin of 8 cm: everything else stops at 4 cm, a bar kept at 6 cm keeps that too.
    assert BASE_DRIVE.close_note(0.08, bars[:1]).endswith("everything else keeps the usual 4 cm")
    assert BASE_DRIVE.pair_stops(0.08, (ClosePart(frozenset({"bars/B27"}), 0.08, "the robot and B27"),)) == {}
