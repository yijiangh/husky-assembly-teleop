"""The guide's choice of where to load: a free spot off a map of the floor, else the nearest station with room.

Room to wiggle is the wiggle's own check of its turn, for a spot as for a station.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from repo_paths import DATA
from husky_assembly_teleop.config import robot_config_from_serial
from husky_assembly_teleop.plugins.assembly_guide import stations as stations_module
from husky_assembly_teleop.plugins.assembly_guide.stations import (SPOT_APART, SPOT_MIN_DISTANCE, SPOT_TRIES,
                                                                   StationChoice, by_distance, choose, clearance_map,
                                                                   flood, free_spots, nearest_spots, provisional,
                                                                   robot_radii, room_problems)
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


def test_a_free_spot_with_room_is_chosen_before_any_station_and_the_stations_are_the_fallback():
    """The first spot the wiggle has room at, unnamed; with none, the named stations as before, and it says so."""
    spots = {"free spot 1": (0.5, 1.0, 2.0), "free spot 2": (0.5, -1.5, 1.0)}
    clear = {name: "" for name in (*STATIONS, *spots)}
    first = choose(STATIONS, TARGET, clear, spots)
    assert first == StationChoice("", (0.5, 1.0, 2.0), "nearest free spot", checked=True)
    assert first.pick == StationPick(0.5, 1.0, 2.0, "", "guide: nearest free spot") and first.pick.by_guide
    second = choose(STATIONS, TARGET, {**clear, "free spot 1": BLOCKED}, spots)
    assert (second.name, second.pose, second.room) == ("", (0.5, -1.5, 1.0), True)
    assert second.detail == f"free spot 1: {BLOCKED}", "the spot passed over"
    # * No spot has room, or the map gave none: the nearest named station with room.
    none = choose(STATIONS, TARGET, {**clear, "free spot 1": BLOCKED, "free spot 2": BLOCKED, "near": BLOCKED}, spots)
    assert (none.name, none.why) == ("middle", "nearest with room")
    assert none.detail == f"no free spot has room (free spot 1: {BLOCKED}, free spot 2: {BLOCKED}); near: {BLOCKED}"
    empty = choose(STATIONS, TARGET, clear, {})
    assert (empty.name, empty.why, empty.detail) == ("near", "nearest with room", "no free spot within 4 m")


#: The floor maps below: 5 cm cells, 8 m by 8 m, cell (0, 0) at (-4, -4): the target (0, 0) is the middle cell.
CELL, LOW = 0.05, (-4.0, -4.0)
#: A robot that needs 0.5 m to drive through and 1.2 m to turn on the spot.
PASSING, TURNING = 0.5, 1.2


def _cell(x: float, y: float) -> tuple[int, int]:
    """The floor map's cell at a point."""
    return round((x - LOW[0]) / CELL), round((y - LOW[1]) / CELL)


def _corridor(gap: bool = True, right_wall: bool = True) -> np.ndarray:
    """The target in a corridor 2 m wide along y; right of it, behind a wall, an open area 3 m wide.

    The corridor's left wall is at x = -1, the wall to the open area at x = 1. `gap`: that wall ends at y = 2.5, so
    the way into the open area is round its end, 1.5 m wide. `right_wall` False: no wall, the area lies open.
    """
    occupied = np.zeros((161, 161), dtype=bool)
    occupied[_cell(-1.0, 0.0)[0], :] = True
    if right_wall:
        occupied[_cell(1.0, 0.0)[0], :_cell(0.0, 2.5)[1] if gap else None] = True
    return occupied


def test_the_clearance_map_is_the_distance_to_the_nearest_thing_or_the_maps_edge():
    """Never more than the true distance: half a cell's diagonal is taken off, a thing may lie anywhere in its cell."""
    occupied = np.zeros((41, 41), dtype=bool)
    occupied[20, 20] = True
    clearance = clearance_map(occupied, CELL)
    give = CELL * math.sqrt(0.5)
    assert clearance[20, 20] == 0.0 and clearance[20, 30] == pytest.approx(10 * CELL - give)
    assert clearance[23, 24] == pytest.approx(5 * CELL - give), "a straight line, not cell steps"
    assert clearance[0, 5] == pytest.approx(CELL - give) and clearance[38, 3] == pytest.approx(3 * CELL - give), \
        "the map's edge counts: what lies beyond is not known"
    assert (clearance[~occupied] > 0).all()


def test_a_wall_between_the_target_and_a_near_open_area_sends_the_spot_the_long_way_round():
    """The spot is the nearest along a way the robot fits through, not in a straight line.

    Behind the wall the open area is 2.2 m away in a straight line; the way there leads round the wall's end, so the
    spot lies up there, and faces back along the way it came. Without the wall the spot is straight ahead.
    """
    walled = nearest_spots(clearance_map(_corridor(), CELL), LOW, TARGET, PASSING, TURNING, CELL)
    x, y, yaw = walled[0]
    assert 2.2 <= x <= 2.8 and y >= 2.5, "in the open area, level with the wall's end and not below it"
    assert math.pi / 2 < yaw <= math.pi, "facing back to the gap, up and to the left; not the wall"
    assert len(walled) == SPOT_TRIES and all(
        math.hypot(a[0] - b[0], a[1] - b[1]) >= SPOT_APART for a in walled for b in walled if a is not b)
    # * The wall closed: the open area cannot be reached, and the corridor is too narrow to turn in.
    assert nearest_spots(clearance_map(_corridor(gap=False), CELL), LOW, TARGET, PASSING, TURNING, CELL) == []
    # * No wall: straight to the right, the minimum distance away, facing the target.
    x, y, yaw = nearest_spots(clearance_map(_corridor(right_wall=False), CELL), LOW, TARGET, PASSING, TURNING, CELL)[0]
    assert math.hypot(x, y) == pytest.approx(SPOT_MIN_DISTANCE, abs=CELL) and x > 0 and abs(y) <= 2 * CELL
    assert abs(yaw) == pytest.approx(math.pi, abs=0.15)


def test_the_flood_leaves_a_tight_start_by_the_nearest_way_and_enters_no_other_tight_place():
    """A target in a pocket narrower than the robot is left through free cells; other pockets stay out of reach."""
    occupied = _corridor(right_wall=False)
    # * Two pockets 0.4 m wide against the left wall, their mouths to the right: the target's at y = 0, one at y = 2.
    for y in (0.0, 2.0):
        for side in (-0.2, 0.2):
            occupied[_cell(-1.0, 0.0)[0]:_cell(-0.4, 0.0)[0], _cell(0.0, y + side)[1]] = True
    clearance = clearance_map(occupied, CELL)
    start, other = _cell(-0.8, 0.0), _cell(-0.8, 2.0)
    assert 0 < clearance[start] < PASSING and 0 < clearance[other] < PASSING
    distance, before = flood(clearance, start, PASSING, CELL)
    assert distance[_cell(1.0, 0.0)] == pytest.approx(1.8), "straight out of the pocket"
    assert distance[_cell(1.0, 1.0)] == pytest.approx(0.8 + math.sqrt(2.0), abs=0.1), "a diagonal step is longer"
    assert math.isinf(distance[other]) and before[other] < 0, "no way through a tight place but out of the start's"
    assert math.isinf(distance[start]), "nor back into the start's"
    assert math.isinf(distance[_cell(-2.0, 0.0)]), "nor through the wall"
    # * A start walled in on all sides: nowhere to go.
    boxed = occupied.copy()
    boxed[_cell(-0.4, 0.0)[0], _cell(0.0, -0.2)[1]:_cell(0.0, 0.2)[1] + 1] = True
    assert not np.isfinite(flood(clearance_map(boxed, CELL), start, PASSING, CELL)[0]).any()
    # * A target in an occupied cell (the wall's, towards its right face) counts as the nearest free cell.
    in_wall = nearest_spots(clearance, LOW, (-0.98, 3.0, 0.0), PASSING, TURNING, CELL)
    assert in_wall and in_wall[0][0] > 0


def test_a_robots_radii_are_read_off_its_shape_from_above():
    """What it sweeps turning is its farthest corner, its half width its farthest side; a cell more, to be sure."""
    shape = np.zeros((21, 21), dtype=bool)
    shape[4:17, 7:16] = True  # from -6 to +6 cells along x, -3 to +5 across
    turning, half_width = robot_radii(shape, CELL)
    assert turning == pytest.approx((math.hypot(6, 5) + 1) * CELL) and half_width == pytest.approx(6 * CELL)


def test_the_spot_is_the_roomiest_place_a_little_further_along_the_way(monkeypatch):
    """The first place with room to turn is tight against the wall; the spot is the roomiest up to SPOT_FURTHER on."""
    clearance = clearance_map(_corridor(), CELL)
    monkeypatch.setattr(stations_module, "SPOT_FURTHER", 0.0)
    tight = nearest_spots(clearance, LOW, TARGET, PASSING, TURNING, CELL)[0]
    monkeypatch.setattr(stations_module, "SPOT_FURTHER", 1.0)
    roomy = nearest_spots(clearance, LOW, TARGET, PASSING, TURNING, CELL)[0]
    assert clearance[_cell(*tight[:2])] == pytest.approx(TURNING, abs=CELL), "just enough room"
    assert clearance[_cell(*roomy[:2])] > clearance[_cell(*tight[:2])] + 0.2
    assert math.hypot(roomy[0] - tight[0], roomy[1] - tight[1]) <= 1.0 + CELL


def test_free_spots_are_read_off_the_scene_for_the_robot_in_its_loading_posture(monkeypatch):
    """Cindy's spots by a wall: with her arms out she needs more room to turn, so her spots lie further from it.

    The wiggle's own check has room at her spot: the map errs on the side of more room.
    """
    # * A smaller map, for the test's speed; and spots allowed near the target, so the room to turn decides.
    monkeypatch.setattr(stations_module, "SPOT_REACH", 2.5)
    monkeypatch.setattr(stations_module, "SPOT_MIN_DISTANCE", 0.2)
    monkeypatch.setattr(stations_module, "SPOT_FURTHER", 0.0)
    cindy = robot_config_from_serial("0806", DATA)
    stowed = stow_joints(cindy, cindy.model.movable_joints)
    out = {name: 0.0 for name in stowed}
    wall = Body("obstacles/boxes/wall", box_geometry((0.2, 6.0, 1.0)), Pose((1.0, 0.0, 0.5)), label="wall")
    scene = Scene(bodies={wall.id: wall}, world_poses={wall.id: wall.placement},
                  robots={robot_id(cindy.serial): RobotObject(robot_id(cindy.serial), cindy.model,
                                                              Pose((-5.0, -5.0, 0.0)), stowed)})
    target = (0.7, 0.0, 0.0)
    near, far = (free_spots(scene, cindy.serial, target, joints) for joints in (None, out))
    assert list(near)[0] == "free spot 1" and near["free spot 1"][0] < 0.9 - 0.5, "away from the wall, at x = 0.9"
    assert far["free spot 1"][0] < near["free spot 1"][0] - 0.3, "arms out: further from the wall"
    assert room_problems(scene, cindy.serial, {"free spot 1": far["free spot 1"]}, out) == {"free spot 1": ""}
    assert room_problems(scene, cindy.serial, near, out)["free spot 1"] == "the turn comes within 25 cm of wall", \
        "the stowed robot's spot has no room for the arms out"
    assert free_spots(Scene(), cindy.serial, target, None) == {}, "a robot not in the scene has no spots"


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
