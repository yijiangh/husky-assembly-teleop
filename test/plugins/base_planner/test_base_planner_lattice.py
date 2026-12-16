"""Tests for the base planner's lattice search (algorithms.lattice): curves, detours, and narrow slanted passages."""

import math
import threading
import time
from collections import Counter

import numpy as np
import pytest
from crl_husky.base_model import load_model

from husky_assembly_teleop.plugins.base_planner import search as search_module
from husky_assembly_teleop.plugins.base_planner.algorithms import Debug, lattice
from husky_assembly_teleop.plugins.base_planner.algorithms.base import FOLLOWER_MODEL
from crl_husky.pure_pursuit import PurePursuit, PurePursuitParams
from husky_assembly_teleop.plugins.base_planner.algorithms.lattice import (MIN_DRIVE, Settings, _arc, _cost, _fragile,
                                                                           _merged, _sent, _settled, _to_base,
                                                                           _to_centre, plan)
from husky_assembly_teleop.plugins.base_planner.follow import followed, thinned, xicr_range
from husky_assembly_teleop.plugins.base_planner.path import (MAX_ANGULAR_SPEED, MAX_LINEAR_SPEED, SETTLE_DISTANCE,
                                                             timed_path)
from husky_assembly_teleop.plugins.base_planner.tasks import PASSAGE_ANGLE, WHEELS, Task, along, passage, to_lab
from husky_assembly_teleop.plugins.base_planner.planner_plugin import (GOAL_SHIFT, GOAL_TURN, BasePlannerPlugin,
                                                                       kept_margin, narrowed, roomier_goal,
                                                                       search_base)
from husky_assembly_teleop.shared.base_planner_contract import BasePlanRequest
from husky_assembly_teleop.shared.planner.plan import Plan
from husky_assembly_teleop.world.clearance import STOP_DISTANCE
from scaffolding_assembly_core.geometry import Pose, box_geometry
from scaffolding_assembly_core.scene import Body
from test_base_planner_rrt import POST, _holding_bar, _snapshot, alice, robots, world  # noqa: F401  (fixtures)

#: The passages are the tasks' (`tasks.passage`), with the task frame at ORIGIN: they run along ALONG through CENTRE,
#: slanted off the grid.
ORIGIN = (0.0, -3.0, 0.0)
ANGLE = PASSAGE_ANGLE
CENTRE = np.array(ORIGIN[:2])
ALONG = np.array([math.cos(ANGLE), math.sin(ANGLE)])
ACROSS = np.array([-ALONG[1], ALONG[0]])
#: Alice's arm and other side's reach from base_footprint, metres.
ARM, OTHER_SIDE = 0.885, 0.346
#: How far the default follower model puts the turning centre ahead of base_footprint, metres.
AHEAD = -load_model(FOLLOWER_MODEL)["xICR"]


@pytest.fixture(autouse=True)
def time_to_spare(monkeypatch):
    """Searches get 40 s instead of TIME_LIMIT: a busy machine (parallel tests) must not fail a search that succeeds."""
    monkeypatch.setattr(lattice, "TIME_LIMIT", 40.0)


def _passage(gap: float, depth: float = 1.0, height: float = 0.2, length: float = 5.0) -> list[Body]:
    """Two blocks `length` long across the way, `gap` apart: the only way past is the passage between them."""
    blocks = passage(gap, depth, height, length)
    return Task("block", "", "passages", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), blocks).bodies("test/block", ORIGIN)


def _at(along_: float, across: float, yaw: float = ANGLE) -> tuple[float, float, float]:
    """A pose in the passage's frame: metres along and across it from its centre."""
    return to_lab(along(along_, across, yaw), ORIGIN)


def _follower_pieces(path) -> list:
    """The pieces the default model's follower cuts a path into."""
    follower = PurePursuit(PurePursuitParams(x_icr=-AHEAD))
    return follower.make_path(*np.asarray(path.points).T).pieces


def _assert_no_shuffle(path) -> None:
    """The follower drives the path in long drives and turns: no short drive between turns to reposition."""
    for piece in _follower_pieces(path)[1:-1]:
        assert not hasattr(piece, "length") or piece.length >= MIN_DRIVE - 1e-6, piece.length


def _assert_followed_clear(world, alice, path, settings: Settings = Settings()) -> None:  # noqa: F811
    """The simulated follower, with the true xICR at either end of the range, finishes the path touching nothing."""
    model = load_model(settings.follower_model or FOLLOWER_MODEL)
    for icr in xicr_range(model["xICR"], settings.x_icr_spread):
        trace, why = followed(path.points, icr, model, MAX_LINEAR_SPEED, MAX_ANGULAR_SPEED)
        assert not why, (icr, why)
        for pose in thinned(trace, 0.02, 0.02):
            assert world.hit_by(alice, tuple(pose), 0.0) is None, (icr, pose)


def test_free_line_is_one_move(world, robots, alice):  # noqa: F811
    """Nothing in the way: one move onto the target, no search."""
    world.sync(_snapshot(robots))
    result = plan(world, alice, (0.0, 0.0, 0.0), (0.0, -2.0, 1.0), threading.Event())
    assert result.path is not None and result.direct


def test_target_inside_a_robot_is_refused_with_a_reason(world, robots, alice):  # noqa: F811
    """A target in collision is reported as such, without searching, with its hit: Alice at the target in its scene."""
    world.sync(_snapshot(robots))
    result = plan(world, alice, (0.0, 0.0, 0.0), (2.0, 0.2, 0.0), threading.Event())
    assert result.path is None and "target" in result.reason
    assert (result.hit.where, result.hit.robot, result.hit.pairs[0][0]) == ("target", alice, alice)
    np.testing.assert_allclose(result.hit.scene.robots[alice].base.position[:2], (2.0, 0.2))


@pytest.mark.slow
@pytest.mark.xfail(reason="the lattice gives up when its path fails the follower check (no retry); passes or fails "
                          "with the xICR spread", strict=False)
def test_plans_around_what_the_robot_holds(world, robots, alice):  # noqa: F811
    """The move west passes the post, but the bar Alice holds would hit it: the path keeps the bar clear too."""
    start, goal = (0.0, 0.0, np.pi), (-1.6, 0.0, np.pi)
    world.sync(_snapshot(robots, [POST]))
    assert plan(world, alice, start, goal, threading.Event()).direct
    world.sync(_holding_bar(robots, alice))
    result = plan(world, alice, start, goal, threading.Event())
    assert result.path is not None and not result.direct, result.reason
    _assert_followed_clear(world, alice, result.path)


def test_drives_in_one_direction_merge_and_turns_on_one_spot_merge():
    """Waypoints between straight drives the same way go; turns in a row on one spot become one."""
    poses = [(0.0, 0.0, 0.0), (0.1, 0.0, 0.0), (0.2, 0.0, 0.0), (0.2, 0.0, 0.1), (0.2, 0.0, 0.3),
             (0.1, 0.0, 0.3), (0.2, 0.0, 0.3)]
    assert _merged(poses) == [(0.0, 0.0, 0.0), (0.2, 0.0, 0.0), (0.2, 0.0, 0.3), (0.1, 0.0, 0.3), (0.2, 0.0, 0.3)]


def test_slack_grows_with_each_turn_and_fades_over_the_drive_after():
    """A quarter turn may leave the base `swing * sqrt(2)` off; the drive after counts towards settling."""
    turn = [(0.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2)]
    slack0, since = _settled(0.0, 0.0, turn, 0.2)
    assert slack0 == pytest.approx(0.2 * math.sqrt(2.0)) and since == 0.0
    drive = [turn[-1], (0.0, SETTLE_DISTANCE / 2.0, math.pi / 2)]
    assert _settled(slack0, since, drive, 0.2) == (slack0, pytest.approx(SETTLE_DISTANCE / 2.0))


def test_a_big_turn_needs_a_drive_after_it():
    """Small turns may come in a row; after a quarter turn the base drives MIN_DRIVE before it stops or turns again."""
    def path(turn: float, drive: float):
        return [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 0.0, turn),
                (1.0 + drive * math.cos(turn), drive * math.sin(turn), turn)]
    assert not _fragile(path(math.radians(20.0), 0.05))
    assert _fragile(path(math.pi / 2, 0.1))
    assert not _fragile(path(math.pi / 2, 0.5) + [(1.0, 0.5, 0.0), (2.0, 0.5, 0.0)])
    assert not _fragile(path(math.pi / 2, 0.0)[:3]), "a turn at the end needs no drive after it"


def test_turning_centre_and_base_poses_convert_both_ways():
    """The turning centre lies AHEAD along the heading; converting there and back gives the pose again."""
    pose = (1.0, 2.0, 0.7)
    centre = _to_centre(pose, AHEAD)
    assert centre[:2] == pytest.approx((1.0 + AHEAD * math.cos(0.7), 2.0 + AHEAD * math.sin(0.7)))
    assert _to_base(centre, AHEAD) == pytest.approx(pose)


def test_a_turning_centre_to_the_left_converts_both_ways_and_is_one_turn_for_its_follower():
    """A centre AHEAD and 0.1 m left converts there and back; a follower told the same yICR turns about it once."""
    pose, left = (1.0, 2.0, math.pi / 2), 0.1
    centre = _to_centre(pose, AHEAD, left)
    assert centre == pytest.approx((1.0 - left, 2.0 + AHEAD, math.pi / 2))
    assert _to_base(centre, AHEAD, left) == pytest.approx(pose)
    planned = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 0.0, math.pi / 2), (1.0, 1.0, math.pi / 2)]
    follower = PurePursuit(PurePursuitParams(x_icr=-AHEAD, y_icr=left))
    kinds = [type(piece).__name__ for piece in follower.make_path(*np.array(_sent(planned, AHEAD, left)).T).pieces]
    assert kinds[:3] == ["DrivePiece", "TurnPiece", "DrivePiece"]


def test_a_turn_about_the_centre_is_sent_as_one_turn_for_the_follower():
    """A quarter turn planned about the turning centre: base_footprint swings on a circle, the follower turns once."""
    planned = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 0.0, math.pi / 2), (1.0, 1.0, math.pi / 2)]
    sent = _sent(planned, AHEAD)
    swing = [pose for pose in sent if abs(pose[2] % (math.pi / 2)) > 1e-6]
    assert swing and all(math.dist(pose[:2], (1.0, 0.0)) == pytest.approx(AHEAD) for pose in swing)
    kinds = [type(piece).__name__ for piece in _follower_pieces(type("Path", (), {"points": np.array(sent)}))]
    assert kinds[:3] == ["DrivePiece", "TurnPiece", "DrivePiece"]


def test_followed_reaches_the_end_of_a_curve():
    """The simulated follower with Alice's model ends a curved path within a few centimetres of its end."""
    poses = [(0.0, 0.0, 0.0)] + _arc((0.0, 0.0, 0.0), 1.0, math.pi / 2, 0.05)
    poses += _arc(poses[-1], 0.0, 1.0, 0.05)
    trace, why = followed(poses, -0.15, load_model(FOLLOWER_MODEL), MAX_LINEAR_SPEED, MAX_ANGULAR_SPEED)
    assert not why
    assert math.dist(trace[-1][:2], (1.0, 2.0)) < 0.06


def test_followed_tells_when_the_follower_never_finishes():
    """! The ideal follower model on a base whose turning centre is 0.2 m ahead circles a quarter turn's end for ever.

    This is crl_husky pure pursuit as it is; if it changes, so does this test.
    """
    poses = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 0.0, math.pi / 2), (1.0, 1.0, math.pi / 2)]
    _, why = followed(poses, -0.2, load_model("ideal"), MAX_LINEAR_SPEED, MAX_ANGULAR_SPEED)
    assert why.startswith("not done")


@pytest.mark.slow
def test_goes_around_a_robot_on_curves(world, robots, alice):  # noqa: F811
    """Cindy is in the way and Alice's arm sticks out: the path goes wide around her, no shuffle, clear as followed."""
    world.sync(_snapshot(robots))
    result = plan(world, alice, (0.0, 0.0, 0.0), (4.0, 0.0, 0.0), threading.Event())
    assert result.path is not None, result.reason
    np.testing.assert_allclose(result.path.goal, (4.0, 0.0, 0.0), atol=1e-6)
    _assert_no_shuffle(result.path)
    _assert_followed_clear(world, alice, result.path)


@pytest.mark.slow
def test_lines_up_with_a_narrow_slanted_passage(world, robots, alice):  # noqa: F811
    """The path lines up before a narrow slanted passage and drives straight through, clear as followed.

    3 cm to spare each side beyond the margin, 1.5 m deep, 17 degrees off the grid; starting 1 m to its side, facing
    across it. The follower drives it without shuffling.
    """
    gap = WHEELS + 2.0 * Settings().margin + 2.0 * 0.03
    world.sync(_snapshot(robots, _passage(gap, depth=1.5)))
    start, goal = _at(-2.0, 1.0, math.pi / 2.0), _at(2.2, -0.5, ANGLE - 0.5)
    result = plan(world, alice, start, goal, threading.Event())
    assert result.path is not None, result.reason
    points = result.path.points
    inside = ((np.abs((points[:, :2] - CENTRE) @ ALONG) < 0.75 + 0.42)
              & (np.abs((points[:, :2] - CENTRE) @ ACROSS) < gap / 2.0))
    assert inside.any()
    off = np.remainder(points[inside, 2] - ANGLE + math.pi / 2, math.pi) - math.pi / 2
    assert np.max(np.abs(off)) < math.radians(2.0), "straight through, lined up"
    _assert_no_shuffle(result.path)
    _assert_followed_clear(world, alice, result.path)


@pytest.mark.slow
def test_parks_inside_a_narrow_passage_either_way(world, robots, alice):  # noqa: F811
    """A target in the middle of a narrow passage, facing in or out: the drive in starts where there is room again."""
    world.sync(_snapshot(robots, _passage(WHEELS + 2.0 * Settings().margin + 2.0 * 0.03, depth=1.5)))
    for yaw in (ANGLE, ANGLE + math.pi):
        goal = _at(0.2, 0.0, yaw)
        result = plan(world, alice, _at(-2.0, 1.0, math.pi / 2.0), goal, threading.Event())
        assert result.path is not None, result.reason
        np.testing.assert_allclose(result.path.goal[:2], goal[:2], atol=1e-6)
        _assert_no_shuffle(result.path)
        _assert_followed_clear(world, alice, result.path)


@pytest.mark.slow
def test_goes_around_a_gap_that_only_looks_wide_enough(world, robots, alice):  # noqa: F811
    """A gap 1 cm too narrow for the margin: the cost map checks with the margin, so it leads round the walls."""
    world.sync(_snapshot(robots, _passage(WHEELS + 2.0 * Settings().margin - 0.01, depth=0.6, length=2.0)))
    debug = Debug(on=True)
    result = plan(world, alice, _at(-2.0, 0.4, 0.0), _at(2.0, 0.0), threading.Event(), debug=debug)
    assert result.path is not None, result.reason
    assert not any(text.startswith("cost map relearned") for text in debug.notes)
    _assert_followed_clear(world, alice, result.path)


@pytest.mark.slow
@pytest.mark.xfail(reason="the lattice gives up when its path fails the follower check (no retry); passes or fails "
                          "with the exact model and start", strict=False)
def test_passes_between_tall_walls_with_the_arm_on_the_roomy_side(world, robots, alice):  # noqa: F811
    """Walls taller than the arm: the gap fits Alice only off-centre, her arm side towards the wider part."""
    gap = ARM + OTHER_SIDE + 2.0 * Settings().margin + 2.0 * 0.04
    world.sync(_snapshot(robots, _passage(gap, height=1.2)))
    result = plan(world, alice, _at(-2.2, -0.27, 0.0), _at(2.2, -0.27), threading.Event())
    assert result.path is not None, result.reason
    _assert_no_shuffle(result.path)
    _assert_followed_clear(world, alice, result.path)


@pytest.mark.slow
def test_debug_records_the_search(world, robots, alice):  # noqa: F811
    """With debug on, a passage leaves the cost map, portals, the moves, the path as followed per xICR, and notes."""
    world.sync(_snapshot(robots, _passage(WHEELS + 2.0 * Settings().margin + 2.0 * 0.04)))
    debug = Debug(on=True)
    result = plan(world, alice, _at(-2.0, 0.3, 0.0), _at(2.0, 0.0), threading.Event(), debug=debug)
    assert result.path is not None, result.reason
    for name in ("cost map: no heading fits", "cost map's way", "portals", "path as followed, xICR low (-)",
                 "path as followed, follower's xICR", "path as followed, xICR high (+)"):
        assert debug.layers[name].segments or debug.layers[name].points, name
    assert any(text.startswith("search:") for text in debug.notes)
    assert any(f"Room (margin {Settings().margin * 100:.0f} cm)" in text for text in debug.notes)


@pytest.mark.slow
def test_too_narrow_says_where_it_got_stuck_and_what_it_touches(world, robots, alice, monkeypatch):  # noqa: F811
    """A passage narrower than the robot: the reason names what blocks the way, the detail where it got stuck.

    The reason is one line: the blocks and how close it got. The detail gives where it got closest and the room at the
    target. The result carries the way it got closest along, ending at a spot debug draws, and the robot at a move that
    hit a block; debug also draws where the robot touches the blocks. The search runs until it gives up: 10 s lets it
    reach the blocks even on a busy machine.
    """
    monkeypatch.setattr(lattice, "TIME_LIMIT", 10.0)
    world.sync(_snapshot(robots, _passage(WHEELS - 0.1)))
    debug = Debug(on=True)
    result = plan(world, alice, _at(-2.0, 0.0), _at(2.0, 0.0), threading.Event(), debug=debug)
    assert result.path is None
    assert "block" in result.reason and "the way" in result.reason and "closest" not in result.reason
    assert "closest" in result.detail and "Target: over 30 cm" in result.detail
    assert result.hit is not None and any("block" in other for _, other in result.hit.pairs)
    way = np.array(result.closest)[:, :2]
    stuck = np.array(debug.layers["closest the search got"].points)
    assert len(way) > 1 and np.min(np.linalg.norm(stuck - way[-1], axis=1)) < 1e-6
    assert debug.layers["where the robot touches"].points


@pytest.mark.slow
def test_drives_in_from_the_side_it_can_reach(world, robots, alice):  # noqa: F811
    """A target in a dead-end corridor, facing its closed end, the start beyond that end: in forwards from the open end.

    The drive in from the closed end (backwards, on the start's side) fits, but reaching it means driving through the
    target and back; the search takes the drive in from the open end instead, and never passes the target.
    """
    gap = WHEELS + 2.0 * Settings().margin + 2.0 * 0.04
    blocks = passage(gap, depth=3.0, length=1.5) + (((0.2, gap + 3.0, 0.2), along(-1.6, 0.0)),)
    walls = Task("dead end", "", "passages", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), blocks).bodies("test/block", ORIGIN)
    world.sync(_snapshot(robots, walls))
    goal = _at(0.0, 0.0, ANGLE + math.pi)
    result = plan(world, alice, _at(-3.0, 3.0, 0.0), goal, threading.Event())
    assert result.path is not None, result.reason
    offsets = np.asarray(result.path.points)[:, :2] - np.asarray(goal[:2])
    inside = (np.abs(offsets @ ALONG) < 1.5) & (np.abs(offsets @ ACROSS) < gap / 2.0)
    assert inside.any() and np.min(offsets[inside] @ ALONG) > -0.05, "in the corridor, never past the target"
    _assert_followed_clear(world, alice, result.path)


@pytest.mark.slow
@pytest.mark.parametrize("longer_clear", [True, False])
def test_a_drive_in_refused_as_followed_is_searched_again(world, robots, alice, monkeypatch,  # noqa: F811
                                                          longer_clear):
    """A path refused as followed is searched again with a longer drive in (B25), then without that drive in (B21)."""
    calls, found = [], object()

    def one(_world, _own, _start, _goal, _abort, settings, _debug, _deadline, _backwards, stuck, skip=(),
            followed_in=None):
        calls.append((settings.lead, tuple(skip)))
        if skip or (longer_clear and settings.lead == lattice.LONG_LEAD):
            return lattice.PlanResult(found, "found", 0.1)
        if followed_in is not None:
            followed_in.append("backwards")
        stuck.append(lattice._Stuck(0.0, "the target", [], Counter(), None))
        return lattice.PlanResult(None, "the path as followed hits joints/J20-21_mocap", 0.1)

    monkeypatch.setattr(lattice, "_plan_one", one)
    world.sync(_snapshot(robots))
    result = plan(world, alice, (0.0, 0.0, 0.0), (0.0, -2.0, 1.0), threading.Event())
    again = [(lattice.LONG_LEAD, ())] + ([] if longer_clear else [(Settings().lead, ("backwards",))])
    assert result.path is found and calls == [(Settings().lead, ()), *again], "the first direction, again"
    # * The plan's line names the longer lead (`PlanResult.detail`).
    lead = f"planned with lead {lattice.LONG_LEAD:.2f} m (refused as followed at {Settings().lead:.2f} m)"
    assert result.detail == (lead if longer_clear else "")


def test_with_both_drives_in_left_out_the_search_finishes_at_the_target_itself(world, robots, alice):  # noqa: F811
    """No drive in left: the search ends on the target, as when neither drive in has room; the notes say why."""
    world.sync(_snapshot(robots))
    debug = Debug(on=True)
    result = lattice._plan_one(world, alice, (0.0, 0.0, 0.0), (0.0, -2.0, 1.0), threading.Event(), Settings(), debug,
                               time.time() + 30.0, False, [], skip=("forwards", "backwards"))
    assert result.path is not None and np.allclose(result.path.points[-1][:2], (0.0, -2.0), atol=0.05)
    assert any("forwards: left out" in note and "backwards: left out" in note for note in debug.notes)


def test_a_path_refused_as_followed_is_the_reason_and_the_drawing(world, robots, alice, monkeypatch):  # noqa: F811
    """A follower that drives straight through Cindy: the search's way round her is refused, and that is what is said.

    The reason names Cindy and the xICR, the detail has both searches, the way drawn is the follower's trace up to
    where it hits her, and Collisions gets the robot there.
    """
    def straight(poses, icr, model, linear, angular, _y_icr=None):
        return np.linspace(poses[0], poses[-1], 400), ""

    monkeypatch.setattr(lattice, "followed", straight)
    # * No search again with a longer drive in: this follower hits whatever the path, so it would only take time.
    monkeypatch.setattr(lattice, "LONG_LEAD", 0.0)
    world.sync(_snapshot(robots))
    result = plan(world, alice, (0.0, 0.0, 0.0), (4.0, 0.0, 0.0), threading.Event())
    assert result.path is None
    assert result.reason.startswith("the path as followed (xICR ") and "hits Cindy (0806)" in result.reason
    assert "back from the target: the path as followed hits" in result.detail
    assert "from the start: the path as followed hits" in result.detail
    way = np.array(result.closest)
    assert len(way) > 1 and np.allclose(way[0], (0.0, 0.0, 0.0)) and 0.5 < way[-1][0] < 2.0
    assert np.allclose(way[:, 1], 0.0)
    assert result.hit is not None and any(robots[1].serial in other for _, other in result.hit.pairs)


def _box_at_gap(world, robots, alice, label: str, pose, gap: float, toward) -> Body:  # noqa: F811
    """A 10 cm post `gap` from Alice at `pose` (as PyBullet measures it), moved in along `toward` from 1 m away."""
    toward = np.asarray(toward, dtype=float) / np.linalg.norm(toward)
    at = np.asarray(pose[:2]) - toward * 1.0
    for _ in range(12):
        # * The robot's outline is not flat: move by the gap left, measure again, until within 2 mm.
        body = Body(f"test/{label}", box_geometry((0.1, 0.1, 1.0)), Pose((*at, 0.5)), label=label)
        world.sync(_snapshot(robots, [body]))
        clear = world.close_objects(alice, [pose], 1.5).get(body.id, 1.5)
        if abs(clear - gap) < 0.002:
            return body
        at = at + toward * (clear - gap)
    raise AssertionError(f"could not place {label} {gap} m from the robot")


@pytest.mark.slow
def test_only_what_the_start_is_already_close_to_keeps_less(world, robots, alice):  # noqa: F811
    """A post 4 cm behind the start (a retreat's end) keeps that much, not refused; another one still keeps 10 cm."""
    start, goal, margin = (0.0, 0.0, 0.0), (0.0, -2.0, 1.0), 0.10
    behind = _box_at_gap(world, robots, alice, "behind", start, 0.04, (-1.0, 0.0))
    aside_pose = (-1.3, -1.0, 0.0)  # * far from the start, the goal and Cindy
    aside = _box_at_gap(world, robots, alice, "aside", aside_pose, 0.07, (0.0, 1.0))
    world.sync(_snapshot(robots, [behind, aside]))
    assert world.hit_by(alice, start, margin) == "behind", "the usual margin refuses the start"
    close = world.close_objects(alice, (start, goal), margin)
    assert set(close) == {"test/behind"} and close["test/behind"] == pytest.approx(0.04, abs=0.006)
    kept = {"test/behind": kept_margin(close["test/behind"])}
    with world.keeping(alice, margin, kept):
        assert world.hit_by(alice, start, margin) is None
        assert world.hit_by(alice, aside_pose, margin) == "aside", "what the ends are not close to keeps 10 cm"
        assert world.hit_by(alice, start, margin + 0.01) == "behind", "extra room is added to its own margin too"
        assert world.clearance(alice, [start])[0] == pytest.approx(0.04, abs=0.006), "measurements stay true"
        result = plan(world, alice, start, goal, threading.Event(), Settings(margin=margin))
    assert result.path is not None, result.reason
    with world.keeping(alice, margin, kept):
        for pose in result.path.points:
            assert world.hit_by(alice, tuple(pose), margin) is None


@pytest.mark.slow
def test_no_room_before_something_in_the_way_drives_in_short(world, robots, alice):  # noqa: F811
    """A wall 15 cm alongside the target, a post across the line behind it: the drive in keeps just the margin.

    The walk for room stops at the post (it names both) instead of going on to the far side of the target.
    """
    goal, margin = (0.0, -2.0, 0.0), 0.10
    at = np.array([-1.0, -3.0])
    for _ in range(12):
        # * Move the wall in until it is 15 cm from Alice at the target.
        wall = Body("test/wall", box_geometry((5.0, 0.1, 1.0)), Pose((*at, 0.5)), label="wall")
        world.sync(_snapshot(robots, [wall]))
        clear = world.close_objects(alice, [goal], 1.5).get(wall.id, 1.5)
        if abs(clear - 0.15) < 0.002:
            break
        at = at + np.array([0.0, 1.0]) * (clear - 0.15)
    post = Body("test/post", box_geometry((0.1, 1.0, 1.0)), Pose((-2.0, goal[1], 0.5)), label="post")
    world.sync(_snapshot(robots, [wall, post]))
    debug = Debug(on=True)
    # * No narrow margin: with one, the wall would count as room for it.
    result = plan(world, alice, (0.0, 0.0, 0.0), goal, threading.Event(), Settings(margin=margin, narrow_margin=margin),
                  debug)
    lead = next(note for note in debug.notes if note.startswith("lead:"))
    assert "straight in forwards over 0.50 m" in lead and "forwards: wall alongside, then post at" in lead, lead
    assert result.path is not None, result.reason


@pytest.mark.slow
def test_a_drive_in_without_room_at_its_start_is_shortened(world, robots, alice):  # noqa: F811
    """A post 15 cm beside where the full drive in would start, the target roomy: it starts nearer, with room."""
    goal, margin = (0.0, -2.0, 0.0), 0.10
    full = (goal[0] - lattice.LEAD, goal[1], goal[2])
    at = np.array([full[0] - 0.4, goal[1] - 1.0])
    for _ in range(12):
        # * Move the post in until it is 15 cm from Alice at the full drive in's start.
        post = Body("test/post", box_geometry((0.1, 0.1, 1.0)), Pose((*at, 0.5)), label="post")
        world.sync(_snapshot(robots, [post]))
        clear = world.close_objects(alice, [full], 1.5).get(post.id, 1.5)
        if abs(clear - 0.15) < 0.002:
            break
        at = at + np.array([0.0, 1.0]) * (clear - 0.15)
    assert world.hit_by(alice, goal, margin + lattice.PORTAL_ROOM) is None, "the target has room"
    debug = Debug(on=True)
    result = plan(world, alice, (0.0, 0.0, 0.0), goal, threading.Event(), Settings(margin=margin, narrow_margin=margin),
                  debug)
    lead = next(note for note in debug.notes if note.startswith("lead:"))
    length = float(lead.split("straight in forwards over ")[1].split(" m")[0])
    assert 0.0 < length < lattice.LEAD, lead
    assert world.hit_by(alice, (goal[0] - length, goal[1], goal[2]), margin + lattice.PORTAL_ROOM) is None
    assert result.path is not None, result.reason


@pytest.mark.slow
def test_a_short_drive_in_is_not_turned_onto_by_a_big_turn(world, robots, alice):  # noqa: F811
    """A post shortens the drive in below MIN_DRIVE: the base lines up before it, not in a quarter turn onto it.

    A big turn onto a drive that short may leave the follower circling its end for ever (B35_H's drive, 21 Nov).
    """
    goal, margin = (0.0, -2.0, 0.0), 0.10
    post = Body("test/post", box_geometry((0.1, 0.1, 1.0)), Pose((-0.75, -2.5, 0.5)), label="post")
    world.sync(_snapshot(robots, [post]))
    debug = Debug(on=True)
    result = plan(world, alice, (0.0, 0.0, 0.0), goal, threading.Event(), Settings(margin=margin, narrow_margin=margin),
                  debug)
    lead = next(note for note in debug.notes if note.startswith("lead:"))
    assert float(lead.split("straight in forwards over ")[1].split(" m")[0]) < MIN_DRIVE, lead
    assert result.path is not None, result.reason
    assert not _fragile([_to_centre(pose, AHEAD) for pose in result.path.points])
    _assert_followed_clear(world, alice, result.path, Settings(margin=margin, narrow_margin=margin))


@pytest.mark.slow
def test_parks_in_a_passage_only_the_narrow_margin_fits_and_slows_there(world, robots, alice):  # noqa: F811
    """A passage 3 cm wider each side than the narrow margin needs, too narrow for the margin, the target inside it.

    The search starts at the target (the tighter end), keeps the narrow margin all along, and the path is slowed
    where it comes closer than the margin.
    """
    margin, narrow = 0.10, 0.05
    world.sync(_snapshot(robots, _passage(WHEELS + 2.0 * narrow + 2.0 * 0.03, depth=1.5)))
    start, goal = _at(-2.0, 1.0, math.pi / 2.0), _at(0.2, 0.0, ANGLE)
    debug = Debug(on=True)
    result = plan(world, alice, start, goal, threading.Event(), Settings(margin=margin, narrow_margin=narrow), debug)
    assert result.path is not None, result.reason
    assert debug.notes[0] == "search back from the target"
    np.testing.assert_allclose(result.path.goal[:2], goal[:2], atol=1e-6)
    np.testing.assert_allclose(result.path.start[:2], start[:2], atol=1e-6)
    for pose in result.path.points:
        assert world.hit_by(alice, tuple(pose), narrow - 0.005) is None
    slow, _ = narrowed(world, alice, result.path, margin, {}, load_model(FOLLOWER_MODEL), Settings().x_icr_spread)
    assert slow.speed_scale is not None and slow.speed_scale.min() < 1.0 and slow.speed_scale[0] == 1.0
    assert slow.margin == margin and slow.close and narrow - 0.01 <= slow.close[0][2] < margin
    assert slow.duration > result.path.duration


@pytest.mark.safety
def test_a_path_between_two_posts_keeps_each_closer_and_each_gets_its_own_clearance(world, robots, alice):  # noqa: F811
    """Posts 6 and 7 cm either side of a straight drive: both are listed, not only the nearer, each with half its own.

    What a drive passes closer than its margin but leaves out would trip the usual 5 cm stop.
    """
    left = _box_at_gap(world, robots, alice, "left", (0.0, -3.0, 0.0), 0.06, (0.0, -1.0))
    right = _box_at_gap(world, robots, alice, "right", (0.0, -3.0, 0.0), 0.07, (0.0, 1.0))
    world.sync(_snapshot(robots, [left, right]))
    path = timed_path([(-1.5, -3.0, 0.0), (1.5, -3.0, 0.0)])
    slow, _ = narrowed(world, alice, path, 0.10, {}, load_model(FOLLOWER_MODEL), Settings().x_icr_spread)
    kept = {object_id: margin for object_id, _label, margin in slow.close}
    assert set(kept) == {left.id, right.id} and kept[left.id] <= 0.06 and kept[right.id] <= 0.07
    assert {label for _id, label, _margin in slow.close} == {"left", "right"}
    assert [margin for *_names, margin in slow.close] == sorted(kept.values()), "closest first"
    plan = Plan(1, BasePlanRequest("0804", (1.5, -3.0, 0.0)), "ready", path=slow)
    planner = BasePlannerPlugin()
    assert planner.stop_distance(plan) == STOP_DISTANCE
    assert planner.pair_stops(plan) == {frozenset({left.id}): kept[left.id] / 2,
                                        frozenset({right.id}): kept[right.id] / 2}
    assert "everything else keeps the usual 5 cm" in planner.close_note(plan)


@pytest.mark.slow
def test_a_tight_target_moves_a_little_to_more_room(world, robots, alice):  # noqa: F811
    """A target 3 cm from a post moves at most GOAL_SHIFT and GOAL_TURN to more room; a roomy one stays."""
    goal = (0.0, -2.0, 0.0)
    post = _box_at_gap(world, robots, alice, "post", goal, 0.03, (0.0, 1.0))
    world.sync(_snapshot(robots, [post]))
    moved, note = roomier_goal(world, alice, goal, 0.10)
    assert note.startswith("target moved") and "3 cm there" in note
    assert math.dist(moved[:2], goal[:2]) <= GOAL_SHIFT + 1e-9 and abs(moved[2] - goal[2]) <= GOAL_TURN + 1e-9
    assert world.nearest(alice, moved, 0.10)[0] > world.nearest(alice, goal, 0.10)[0] + 0.005
    assert roomier_goal(world, alice, (-1.0, 0.0, 0.0), 0.10) == ((-1.0, 0.0, 0.0), "")


@pytest.mark.slow
def test_a_target_moves_for_room_only_when_no_path_reaches_it_as_asked(world, robots, alice,  # noqa: F811
                                                                       monkeypatch):
    """The search plans to the target as asked; one with little room is tried moved only after that found no path."""
    goal, serial = (0.0, -2.0, 0.0), robots[0].serial
    post = _box_at_gap(world, robots, alice, "post", goal, 0.03, (0.0, 1.0))
    snapshot = _snapshot(robots, [post])
    asked, kept = [], []

    class Refusing:
        def plan(self, world, own, start, goal, abort, settings, debug):
            asked.append(tuple(goal))
            kept.append(dict(world._keeping[2]))
            return lattice.PlanResult(None, f"refused {len(asked)}", 0.1)

    found = search_base(world, snapshot, serial, (0.0, -3.0, 0.0), goal, Refusing(), Settings(margin=0.10),
                        threading.Event(), Debug())
    # * As asked first, then moved; both refused: the goal and the reason of the one asked for stay.
    assert asked[0] == goal and len(asked) == 2 and asked[1] != goal
    assert (found.goal, found.moved, found.result.reason) == (goal, "", "refused 1")
    # * The moved target keeps the smaller margin of what the target as asked is close to.
    assert all(0.0 < close[post.id] < 0.03 for close in kept)

    class Finding:
        def plan(self, world, own, start, goal, abort, settings, debug):
            asked.append(tuple(goal))
            return lattice.PlanResult("a path", "found", 0.1)

    # * The path is not measured here: the fake's is no path.
    monkeypatch.setattr(search_module, "planned_model", lambda settings: None)
    monkeypatch.setattr(search_module, "narrowed", lambda world, own, path, *rest: (path, ""))
    asked.clear()
    reached = search_base(world, snapshot, serial, (0.0, -3.0, 0.0), goal, Finding(), Settings(margin=0.10),
                          threading.Event(), Debug())
    assert asked == [goal]
    assert reached.result.path is not None and (reached.goal, reached.moved) == (goal, "")


def test_a_search_back_from_the_target_costs_moves_as_driven():
    """Flipped (searched from the target), a move ahead in search order is driven backwards, and costs so."""
    poses = [(0.0, 0.0, 0.0), (0.1, 0.0, 0.0)]
    ahead, ahead_back = _cost(poses, 0.6)
    flipped, flipped_back = _cost(poses, 0.6, flip=True)
    assert not ahead_back and flipped_back and flipped > ahead
    assert _cost(poses, 0.6, backwards=True, flip=True) == (pytest.approx(flipped - lattice.STOP), True)


@pytest.mark.slow
def test_a_path_that_hits_as_followed_shows_the_robot_where_it_hits(world, robots, alice, monkeypatch):  # noqa: F811
    """The follower cuts straight through Cindy: no plan, and the hit has Alice at the pose that touches her."""
    world.sync(_snapshot(robots))
    straight = np.column_stack([np.linspace(0.0, 4.0, 81), np.zeros(81), np.zeros(81)])
    monkeypatch.setattr(lattice, "followed", lambda *args, **kwargs: (straight, ""))
    # * No search again with a longer drive in: this follower hits whatever the path, so it would only take time.
    monkeypatch.setattr(lattice, "LONG_LEAD", 0.0)
    result = plan(world, alice, (0.0, 0.0, 0.0), (4.0, 0.0, 0.0), threading.Event())
    assert result.path is None and result.reason.startswith("the path as followed") and " hits " in result.reason
    hit = result.hit
    assert hit is not None and hit.where == "the path as followed" and hit.robot == alice
    at = hit.scene.robots[alice].base.position
    assert 0.0 < at[0] < 4.0 and abs(at[1]) < 1e-6 and any("0806" in other for _, other in hit.pairs)


def test_a_loaded_robots_path_turns_about_its_x_icr(world, robots, alice):  # noqa: F811
    """A wiggle's turning centre 23 cm ahead at steering efficiency 1.65: the path sent swings base_footprint about it.

    Not about the point 38 cm ahead (23 cm x 1.65), where a loaded Cindy's paths turned on 8 Dec 2026.
    """
    world.sync(_snapshot(robots))
    settings = Settings(follower_model="cindy_tiles", follower_wiggle=(-0.23, 1.65), lead=0.0)
    result = plan(world, alice, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), threading.Event(), settings)
    assert result.path is not None
    points = np.array(result.path.points)
    turning = np.abs(np.diff(points[:, 2])) > 1e-3
    assert turning.sum() >= 3
    for lever, still in ((0.23, True), (0.23 * 1.65, False)):
        centres = points[:, :2] + lever * np.column_stack([np.cos(points[:, 2]), np.sin(points[:, 2])])
        moved = np.linalg.norm(np.diff(centres, axis=0), axis=1)[turning]
        assert (moved.max() < 1e-6) == still


def test_a_path_planned_with_a_wiggles_left_offset_turns_about_that_centre(world, robots, alice):  # noqa: F811
    """A wiggle's centre 3 cm ahead and 13 cm left (Cindy, 16 Dec 2026): the path's turns keep that point still.

    Turning about the point on the middle line instead, the follower had to drive a tight arc for every turn.
    """
    world.sync(_snapshot(robots))
    settings = Settings(follower_model="cindy_tiles", follower_wiggle=(-0.03, 0.87), true_y_icr=0.13, lead=0.0)
    result = plan(world, alice, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), threading.Event(), settings)
    assert result.path is not None
    points = np.array(result.path.points)
    turning = np.abs(np.diff(points[:, 2])) > 1e-3
    assert turning.sum() >= 3
    for left, still in ((0.13, True), (0.0, False)):
        centres = np.array([_to_centre(pose, 0.03, left)[:2] for pose in points])
        assert (np.linalg.norm(np.diff(centres, axis=0), axis=1)[turning].max() < 1e-6) == still
