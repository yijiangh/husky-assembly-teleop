"""The guide's choice of a loading station: the nearest with room to wiggle, by the wiggle's own check of its turn."""

from __future__ import annotations

import math

import pytest

from repo_paths import DATA
from husky_assembly_teleop.config import robot_config_from_serial
from husky_assembly_teleop.plugins.assembly_guide.stations import (StationChoice, by_distance, choose, provisional,
                                                                   room_problems)
from husky_assembly_teleop.shared.base_wiggle.run import sweep_problem
from husky_assembly_teleop.shared.base_wiggle.wiggle import WiggleSettings
from husky_assembly_teleop.shared.process_contract import StationPick
from husky_assembly_teleop.world.kinematics import stow_joints
from scaffolding_assembly_core.geometry import Pose, box_geometry
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.robot import RobotObject
from scaffolding_assembly_core.scene import Body, Scene

#: Three stations along x, 2, 4 and 6 m from the target at the origin.
STATIONS = {"far": (6.0, 0.0, 0.0), "near": (2.0, 0.0, 0.0), "middle": (4.0, 0.0, math.pi)}
TARGET = (0.0, 0.0, 0.0)
BLOCKED = "the turn comes within 25 cm of bars/B34"


def test_the_nearest_station_with_room_is_chosen_and_says_what_it_passed_over():
    """By the straight line to the drive with the bar's target; a nearer one without room is named with why."""
    assert by_distance(STATIONS, TARGET) == ["near", "middle", "far"]
    assert by_distance(STATIONS, (5.5, 3.0, 0.0)) == ["far", "middle", "near"]
    clear = choose(STATIONS, TARGET, {name: "" for name in STATIONS})
    assert clear == StationChoice("near", STATIONS["near"], "nearest with room", checked=True)
    assert clear.pick == StationPick(2.0, 0.0, 0.0, "near", "guide: nearest with room") and clear.pick.by_guide
    passed = choose(STATIONS, TARGET, {"near": BLOCKED, "middle": "", "far": BLOCKED})
    assert (passed.name, passed.why, passed.room) == ("middle", "nearest with room", True)
    assert passed.detail == f"near: {BLOCKED}", "only what is nearer than the one chosen"


def test_with_room_nowhere_the_nearest_is_chosen_and_says_why_not():
    """Never a refusal: the nearest station, flagged, with what is in the way there and at the others."""
    none = choose(STATIONS, TARGET, {"near": BLOCKED, "middle": "the turn comes within 25 cm of a200-0804",
                                     "far": BLOCKED})
    assert (none.name, none.room, none.checked) == ("near", False, True)
    assert none.why == f"nearest, no station has room to wiggle (near: {BLOCKED})"
    assert none.detail.startswith(f"near: {BLOCKED}; middle: the turn comes within 25 cm of a200-0804; far: ")
    unknown = "robot 0806 cannot be checked: left_ur_arm not measured"
    blind = choose(STATIONS, TARGET, {name: unknown for name in STATIONS})
    assert blind.name == "near" and blind.why == f"nearest, room not checked ({unknown})" and not blind.room


def test_until_an_actions_turn_its_station_is_the_nearest_unchecked():
    """The provisional choice says it was not checked."""
    choice = provisional(STATIONS, TARGET)
    assert (choice.name, choice.pose, choice.checked) == ("near", STATIONS["near"], False)
    assert choice.pick.by == "guide: nearest, not checked yet"


@pytest.mark.safety
def test_room_is_the_wiggles_own_check_at_each_station_with_other_robots_where_they_stand():
    """Cindy is asked about stations she is not at: a wall at one, Alice standing by another, the third clear.

    The arms count in the posture given: stowed she has room beside the wall, with her arms out she has not. The
    answer for where she stands is `sweep_problem`'s.
    """
    cindy, alice = (robot_config_from_serial(serial, DATA) for serial in ("0806", "0804"))
    stowed = stow_joints(cindy, cindy.model.movable_joints)
    out = {name: 0.0 for name in stowed}
    wall = Body("obstacles/boxes/wall", box_geometry((0.2, 4.0, 1.0)), Pose((3.2, 0.0, 0.5)), label="wall")
    robots = {robot_id(cindy.serial): RobotObject(robot_id(cindy.serial), cindy.model, Pose((-5.0, -5.0, 0.0)), stowed),
              robot_id(alice.serial): RobotObject(robot_id(alice.serial), alice.model, Pose((4.0, 5.0, 0.0)),
                                                  stow_joints(alice, alice.model.movable_joints))}
    scene = Scene(bodies={wall.id: wall}, world_poses={wall.id: wall.placement}, robots=robots)
    stations = {"wall": (2.0, 0.0, 0.0), "alice": (4.0, 4.1, 0.0), "clear": (-2.0, 3.0, 1.0)}
    assert room_problems(scene, cindy.serial, stations, None) == {
        "wall": "", "alice": "the turn comes within 25 cm of a200-0804", "clear": ""}
    arms_out = room_problems(scene, cindy.serial, stations, out)
    assert arms_out["wall"] == "the turn comes within 25 cm of wall" and arms_out["clear"] == ""
    assert choose(stations, (4.0, 3.0, 0.0), arms_out).name == "clear"
    assert sweep_problem(scene, cindy.serial, WiggleSettings()) == "", "where she stands, as before"
