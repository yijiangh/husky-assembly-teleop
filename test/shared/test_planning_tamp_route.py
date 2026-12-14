"""Tests for shared.assembly_planning.tamp_route: the goal helpers, and every routine planned on the purged process."""

from __future__ import annotations

import json
import math
import random
import re
import threading
from contextlib import suppress
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from planning_fixtures import ALICE, BELLE, CINDY, design_scene, movement, purged_process, robot_config, step
from scipy.spatial.transform import Rotation

from husky_assembly_teleop.experiments.assembly_plan_check import perturbed, run_check, select_actions, write_solutions
from husky_assembly_teleop.shared.assembly_planning import route_search, search_tree, tamp_route
from husky_assembly_teleop.shared.assembly_planning.carry_plan import CARRY_FILE, CARRY_FORMAT, SavedCarry
from husky_assembly_teleop.shared.assembly_planning.ik import branches, fitting_solver, ssik_unavailable
from husky_assembly_teleop.shared.assembly_planning.joints import arm_joint_names
from husky_assembly_teleop.shared.assembly_planning.movement import Routine, classify
from husky_assembly_teleop.shared.assembly_planning.process_steps import loaded_process
from husky_assembly_teleop.shared.assembly_planning.route_result import aims_at_line, line_goal, pose_error
from husky_assembly_teleop.shared.assembly_planning.route_search import FreeSearch
from husky_assembly_teleop.shared.assembly_planning.scene_for import scene_for
from husky_assembly_teleop.shared.assembly_planning.search_tree import GOAL_TREE, START_TREE, SearchTree
from husky_assembly_teleop.shared.assembly_planning.tamp_route import check_goal, plan_movement
from husky_assembly_teleop.shared.assembly_planning.tamp_route import TAMP_FLOOR, _mate_note, _off_station
from husky_assembly_teleop.shared.planner.plan_margins import ARM_PLAN_MARGINS, OWN_ARM_MARGIN, OWN_ARM_NOTE
from husky_assembly_teleop.shared.planner.rrt_connect import MAX_ITERATIONS, RESTARTS
from husky_assembly_teleop.world.clearance import ARM_MOVE, FLOOR_PLAN_DISTANCE
from husky_assembly_teleop.world.kinematics import stow_joints
from husky_assembly_teleop.world.lab import floor_id
from scaffolding_assembly_core.geometry import Pose, box_geometry
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.kinematics import link_pose
from scaffolding_assembly_core.mirrors.compas_fab import CompasFabMirror
from scaffolding_assembly_core.process import LineSpec, read
from scaffolding_assembly_core.process.solutions import is_stale, read_solutions, solved_against
from scaffolding_assembly_core.scene import Body, Scene

POSE = Pose((0.4, -1.2, 0.9), tuple(Rotation.from_euler("xyz", (0.2, -0.4, 1.1)).as_quat()))


@pytest.fixture(scope="module")
def purged():
    """The purged process."""
    return purged_process()


def test_pose_error():
    """Identical poses and a sign-flipped quaternion are 0 apart; a quarter turn about z is π/2."""
    assert pose_error(POSE, POSE) == pytest.approx((0.0, 0.0), abs=1e-7)
    flipped = Pose(POSE.position, tuple(-value for value in POSE.orientation))
    assert pose_error(POSE, flipped) == pytest.approx((0.0, 0.0), abs=1e-7)
    quarter = Rotation.from_quat(POSE.orientation) * Rotation.from_euler("z", 90, degrees=True)
    turned = Pose((0.4, -1.2, 1.9), tuple(quarter.as_quat()))
    distance, angle = pose_error(POSE, turned)
    assert distance == pytest.approx(1.0) and angle == pytest.approx(math.pi / 2)


def test_line_goal_moves_along_the_line_and_keeps_the_turn():
    """The goal is exactly d·u from the start, turned the same."""
    goal = line_goal(POSE, LineSpec((0.6, -0.8, 0.0), 0.05))
    assert np.allclose(np.subtract(goal.position, POSE.position), (0.03, -0.04, 0.0), atol=1e-15)
    assert goal.orientation == POSE.orientation


def test_aims_at_line(purged):
    """A move into a grasp aims at its target poses; a move leaving the bar it is on aims along its line."""
    for movement_id, along in (("B21_H_to_grasp", False), ("B21_HR_retreat", True)):
        action, moving = movement(purged, movement_id)
        assert aims_at_line(purged.process, moving, classify(purged.process, action, moving)) is along


def test_check_goal_refuses_a_movement_without_an_ik_goal(purged):
    """An insert's goal is its line: refused as not solved by IK, before any mirror or scene is made."""
    check = check_goal(None, purged, step(purged, "B20_J_insert"), Scene(), ())
    assert (check.ok, check.routine, check.reason, check.ik) == (False, Routine.INSERT, "goal not solved by IK", None)


class _Captured(Exception):
    """Raised by a stand-in `scene_for` once it has kept what it was asked."""


@pytest.mark.parametrize("entry", [plan_movement, check_goal])
def test_the_rhino_obstacles_box_reaches_both_scenes(purged, monkeypatch, entry):
    """The workaround's transfer makes a planning scene and a search scene without the bar: both leave them out."""
    acting = robot_id(f"a200-{CINDY}")
    calls = []

    def scene_for(*_args, **options) -> SimpleNamespace:
        calls.append(options)
        if len(calls) == 2:
            raise _Captured()
        return SimpleNamespace(acting=acting, scene=Scene())

    monkeypatch.setattr(tamp_route, "scene_for", scene_for)
    with suppress(_Captured):
        entry(SimpleNamespace(robot_id=acting), purged, step(purged, "B20_J_transfer"), Scene(),
              (robot_config(CINDY),), transfer_as_free=True, obstacles_collide=False)
    asked = [(call["obstacles_collide"], call.get("hide_held", False)) for call in calls]
    assert asked == [(False, False), (False, True)]


# --- --- --- --- --- PLANNED ON THE PURGED PROCESS (slow) --- --- --- --- ---

#: Tolerances: a route solved by ssik reaches its pose within these (metres, radians); a joint goal within JOINT_TOL.
POSE_TOL, JOINT_TOL = (1e-4, 1e-3), 1e-9
CINDY_ID = robot_id(f"a200-{CINDY}")
#: The order tamp takes a held transfer's 12 goal joints in (`goal_conf`): the left arm's six, then the right's.
HELD_JOINTS = (*arm_joint_names("left_ur_arm"), *arm_joint_names("right_ur_arm"))


@pytest.fixture(scope="module")
def configs():
    """The three configured robots."""
    return tuple(robot_config(serial) for serial in (ALICE, BELLE, CINDY))


@pytest.fixture(scope="module")
def mirrors():
    """One mirror per robot for every slow test here; closed at the end."""
    if ssik_unavailable() is not None:
        pytest.skip(ssik_unavailable())
    made = {}
    yield made
    for mirror in made.values():
        mirror.close()


@pytest.fixture(scope="module")
def check(purged, configs, mirrors):
    """`run_check` over the 18 actions with the shared mirrors; each `only` planned once, rows by movement id."""
    done = {}

    def rows(*only: str, **options) -> dict:
        key = (only, tuple(sorted(options.items())))
        if key not in done:
            found = run_check(purged, configs, select_actions(purged, "18"), only=only, mirrors=mirrors,
                              verbose=False, log=lambda _line: None, **options)
            done[key] = {row.movement: row for row in found}
        return done[key]
    return rows


def _flanges(loaded, row) -> dict[str, tuple[Pose, Pose]]:
    """Each moving flange's world pose at the start and end of a row's path, at its robot's planned base."""
    route, robot = row.route, loaded.process.robots
    planned, = route.result.end
    config = robot_config(robot[planned].serial)
    trajectory = route.result.trajectory
    base = perturbed(movement(loaded, row.movement)[1].start.robots[planned].base, row.offset)
    arms = [part.arm for part in classify(loaded.process, *movement(loaded, row.movement)).arms]
    first, last = (dict(zip(trajectory.joint_names, trajectory.positions[index])) for index in (0, -1))
    return {f"{planned}/{arm}_tool0": tuple(link_pose(config.model.urdf, base, joints, f"{arm}_tool0")
                                            for joints in (first, last)) for arm in arms}


def _reaches(loaded, row) -> None:
    """The path ends on the movement's target link poses within POSE_TOL, each flange."""
    targets = movement(loaded, row.movement)[1].target.link_poses
    for flange, (_start, end) in _flanges(loaded, row).items():
        distance, angle = pose_error(end, targets[flange])
        assert distance <= POSE_TOL[0] and angle <= POSE_TOL[1], (row.movement, flange, distance, angle)


@pytest.mark.slow
def test_transfer_without_the_bar(purged, configs, check):
    """B20's transfer, the workaround: from the stowed arms to the insertion start, by ssik IK, swept clear."""
    row = check("B20_J_transfer", "B20_J_insert")["B20_J_transfer"]
    route = row.route
    assert route.ok and route.routine is Routine.TRANSFER_FREE and route.planner == "tamp.plan_free_dual_arm"
    assert route.ik.backend == "ssik" and route.swept.ok
    trajectory = route.result.trajectory
    assert len(trajectory.joint_names) == 12
    stowed = stow_joints(robot_config(CINDY), trajectory.joint_names)
    assert np.allclose(trajectory.positions[0], [stowed[name] for name in trajectory.joint_names], atol=JOINT_TOL)
    _reaches(purged, row)


@pytest.mark.slow
def test_insert_chained_on_the_transfer(purged, check):
    """B20's insert starts exactly where the transfer ended and ends on its target poses in a few steps."""
    rows = check("B20_J_transfer", "B20_J_insert")
    transfer, insert = rows["B20_J_transfer"].route.result, rows["B20_J_insert"].route
    assert insert.ok and insert.routine is Routine.INSERT
    start = insert.result.start["robots/cindy"]
    assert max(abs(start[name] - value) for name, value in transfer.end["robots/cindy"].items()) <= JOINT_TOL
    assert 2 <= insert.waypoints <= 10
    _reaches(purged, rows["B20_J_insert"])


@pytest.mark.slow
def test_retreat_moves_each_flange_along_its_line(purged, check):
    """B20's retreat: each flange 0.05 m along (0, -1, 0), turned the same."""
    row = check("B20_R_retreat")["B20_R_retreat"]
    assert row.route.ok and row.route.routine is Routine.RETREAT_LINEAR
    flanges = _flanges(purged, row)
    assert set(row.route.goals) == set(flanges)
    for flange, (start, end) in flanges.items():
        assert np.allclose(np.subtract(end.position, start.position), (0.0, -0.05, 0.0), atol=1e-4), flange
        assert pose_error(start, end)[1] <= 1e-3
        assert pose_error(end, row.route.goals[flange])[0] <= POSE_TOL[0]


@pytest.mark.slow
def test_home_ends_on_the_target_joints(purged, check):
    """B20's way home ends exactly on the process's target joints, within 3 tries, swept clear."""
    route = check("B20_R_home")["B20_R_home"].route
    assert route.ok and route.routine is Routine.FREE_HOME and route.attempts <= 3 and route.swept.ok
    target = movement(purged, "B20_R_home")[1].target.joints["robots/cindy"]
    end = route.result.end["robots/cindy"]
    assert max(abs(end[name] - value) for name, value in target.items()) <= JOINT_TOL
    assert route.joint_error <= JOINT_TOL and route.goals == {}


@pytest.mark.slow
def test_support_approach_and_grasp(purged, check):
    """Alice's approach solved by her own ssik solver; the line to the grasp in 21 ± 1 steps onto its targets."""
    rows = check("B21_H_approach", "B21_H_to_grasp")
    approach, grasp = rows["B21_H_approach"], rows["B21_H_to_grasp"]
    assert approach.route.ok and approach.route.ik.solvers == ("alice",)
    _reaches(purged, approach)
    assert grasp.route.ok and grasp.route.planner == "single_arm.plan_linear/ssik"
    assert abs(grasp.route.waypoints - 21) <= 1
    _reaches(purged, grasp)


@pytest.mark.slow
def test_leave_without_the_chain_stows_the_arm(purged, check):
    """B21_HR_leave alone starts at its authored joints and ends on Alice's stowed arm."""
    route = check("B21_HR_leave")["B21_HR_leave"].route
    assert route.ok and route.routine is Routine.SUPPORT_LEAVE
    authored = movement(purged, "B21_HR_leave")[1].start.robots["robots/alice"].joints
    assert route.result.start["robots/alice"] == {name: authored[name] for name in route.result.start["robots/alice"]}
    stowed = stow_joints(robot_config(ALICE), route.result.end["robots/alice"])
    assert max(abs(route.result.end["robots/alice"][name] - value) for name, value in stowed.items()) <= JOINT_TOL


@pytest.mark.slow
def test_a_box_at_home_fails_the_way_home(purged, configs, mirrors):
    """A box where home puts Cindy's left tool0: the way home fails at its first try, naming the box and Cindy.

    A 0.3 m box also covers her upper arm at the start (the retreat's end): refused before any try.
    """
    home = movement(purged, "B20_R_home")[1]
    cindy = home.start.robots["robots/cindy"]
    wrist = link_pose(robot_config(CINDY).model.urdf, cindy.base, {**cindy.joints, **home.target.joints[
        "robots/cindy"]}, "left_ur_arm_tool0")

    def way_home(size: float):
        box = Body("obstacles/box", box_geometry((size, size, size)), wrist)
        row, = run_check(purged, configs, ["B20_R"], only=["B20_R_home"], extra_bodies=(box,), mirrors=mirrors,
                         verbose=False, log=lambda _line: None)
        assert row.status == "failed" and any(
            "obstacles/box" in pair and any(side.startswith(("robots/cindy/", "tools/cindy/")) for side in pair)
            for pair in row.route.colliding)
        return row
    at_goal = way_home(0.1)
    assert at_goal.route.attempts == 1 and "the goal collides" in at_goal.reason
    at_start = way_home(0.3)
    assert at_start.route.attempts == 0 and "the start collides" in at_start.reason


@pytest.mark.slow
def test_a_colliding_goal_or_start_carries_its_hit(purged, configs):
    """The way home into a box gives one hit: at the goal, her side first; with a box over her upper arm, at the start.

    The goal's hit has her arms at home in its scene. Needs no IK, so it runs without ssik.
    """
    home = movement(purged, "B20_R_home")[1]
    cindy, target = home.start.robots["robots/cindy"], home.target.joints["robots/cindy"]
    wrist = link_pose(robot_config(CINDY).model.urdf, cindy.base, {**cindy.joints, **target}, "left_ur_arm_tool0")
    for size, where in ((0.1, "goal"), (0.3, "start")):
        box = Body("obstacles/box", box_geometry((size, size, size)), wrist)
        row, = run_check(purged, configs, ["B20_R"], only=["B20_R_home"], extra_bodies=(box,), verbose=False,
                         log=lambda _line: None)
        hit, = row.route.hits
        assert (hit.where, hit.robot) == (where, CINDY_ID) and f"the {where} collides" in row.reason
        assert len(hit.contacts) == len(hit.pairs) and any("obstacles/box" in pair for pair in hit.pairs)
        if where == "goal":
            assert all(a.startswith((f"{CINDY_ID}/", "tools/a200-0806/")) for a, _b in hit.pairs), hit.pairs
            assert all(hit.scene.robots[CINDY_ID].joints[name] == pytest.approx(value)
                       for name, value in target.items())


@pytest.mark.slow
def test_perturbed_bases(purged, check):
    """Alice 2 cm / 2° off her design base: the approach and the grasp still end on their world targets."""
    rows = check("B21_H_approach", "B21_H_to_grasp", perturb=(0.02, 2.0), seed=0)
    for row in rows.values():
        assert row.route.ok and any(row.offset)
        _reaches(purged, row)


@pytest.mark.slow
def test_write_solutions_into_a_copy(purged, check, tmp_path):
    """Solutions go into a copy of the process, which reads them back fresh; the original gets none."""
    rows = list(check("B21_H_approach", "B21_H_to_grasp").values())
    copy = write_solutions(purged, rows, tmp_path, {"seed": 0})
    assert not (purged.source / "solutions").exists()
    copied = read(copy)
    solutions = read_solutions(copied)
    assert set(solutions) == {"B21_H"} and not is_stale(copied, solutions["B21_H"])
    assert solutions["B21_H"].movements["B21_H_to_grasp"].status == "solved"
    with pytest.raises(ValueError, match="inside the process"):
        write_solutions(purged, rows, purged.source / "out", {})


def _cindys(mirrors: dict) -> CompasFabMirror:
    """Cindy's mirror of the shared set, made on first use."""
    return mirrors.setdefault(CINDY_ID, CompasFabMirror(CINDY_ID))


@pytest.mark.slow
def test_a_held_transfer_tamp_finds_nothing_for_says_why_each_try(purged, configs, mirrors, monkeypatch):
    """The real tamp, its search made to find nothing: every try runs and gives tamp's reason, nothing raises.

    tamp explains a failed goal from `goal_conf` (strict contacts); a goal handed over as a dict made that raise.
    """
    from husky_assembly_tamp.motion_planner.dual_arm_task_space_rrt import core

    def nothing(**kwargs):
        kwargs["debug_tree_out"].update(outcome="timeout")
        return None, None

    monkeypatch.setattr(core, "plan_pose_birrt", nothing)
    route = plan_movement(_cindys(mirrors), purged, step(purged, "B20_J_transfer"),
                          design_scene(purged, "B20_J_transfer"), configs, search=FreeSearch(), log=lambda _line: None)
    assert not route.ok and route.routine is Routine.TRANSFER_HELD and route.attempts == tamp_route.ATTEMPTS
    assert "raised" not in route.result.reason and route.result.reason.count("(tamp: timeout)") == tamp_route.ATTEMPTS


@pytest.mark.slow
def test_an_insert_out_of_reach_names_its_waypoint(purged, configs, mirrors):
    """B37's insert with Cindy 4.6/−4.7 mm and +1.99° off her base: the left target is out of reach, at a waypoint."""
    snapshot = design_scene(purged, "B37_J_insert")
    cindy = snapshot.robots[CINDY_ID]
    cindy.base = perturbed(cindy.base, (0.0046, -0.0047, 0.0347))
    route = plan_movement(_cindys(mirrors), purged, step(purged, "B37_J_insert"), snapshot, configs,
                          transfer_as_free=True, log=lambda _line: None)
    assert route.result.status == "failed" and route.routine is Routine.INSERT and route.attempts == 1
    assert re.search(r"left_unreachable at waypoint \d+/3$", route.result.reason), route.result.reason


@pytest.mark.slow
def test_a_retreat_into_a_box_names_the_waypoint_and_the_pair(purged, configs, mirrors):
    """A 2 cm box 8 cm behind Cindy's left tool: every line from 50 down to 15 mm reaches it; the step is named."""
    row = _retreat_past_box(purged, configs, mirrors, 0.08)
    found = re.search(r"^no straight retreat of 15-50 mm: .*no_candidate at waypoint (\d+)/11, the nearest step "
                      r"collides: (.*)$", row.reason)
    assert row.status == "failed" and found and int(found.group(1)) > 1, row.reason
    assert ("tools/cindy/AT3L", "obstacles/box") in row.route.colliding
    assert not any("touches" in warning for warning in row.route.warnings)


@pytest.mark.slow
def test_a_retreat_blocked_at_full_length_plans_a_shorter_line_and_warns(purged, configs, mirrors):
    """The box 10 cm behind: the 50 mm line reaches it, a 35 mm one does not; planned shorter, with the warning."""
    row = _retreat_past_box(purged, configs, mirrors, 0.10)
    assert row.route.ok, row.reason
    warning, = [warning for warning in row.route.warnings if warning.startswith("the full 50 mm retreat")]
    assert re.search(r"^the full 50 mm retreat has no collision-free straight line \(.*no_candidate at waypoint "
                     r"\d+/11.*\); planned a SHORTER one: (25|30|35|40|45) mm back; the free move home starts from "
                     r"there$", warning), warning
    shorter = float(warning.split("SHORTER one: ")[1].split(" mm")[0]) * 1e-3
    spec = classify(purged.process, *movement(purged, "B20_R_retreat"))
    cindy = movement(purged, "B20_R_retreat")[1].start.robots["robots/cindy"]
    for part in spec.arms:
        start = link_pose(robot_config(CINDY).model.urdf, cindy.base, cindy.joints, f"{part.arm}_tool0")
        assert pose_error(start, row.route.goals[part.flange])[0] == pytest.approx(shorter, abs=1e-6)


def _retreat_past_box(purged, configs, mirrors, behind: float):
    """B20_R_retreat planned with a 2 cm box `behind` metres behind Cindy's left tool0 (and 6 cm below)."""
    cindy = movement(purged, "B20_R_retreat")[1].start.robots["robots/cindy"]
    tool0 = link_pose(robot_config(CINDY).model.urdf, cindy.base, cindy.joints, "left_ur_arm_tool0")
    box = Body("obstacles/box", box_geometry((0.02, 0.02, 0.02)),
               Pose(tuple(np.add(tool0.position, (0.0, -behind, -0.06)))))
    row, = run_check(purged, configs, ["B20_R"], only=["B20_R_retreat"], extra_bodies=(box,), mirrors=mirrors,
                     verbose=False, log=lambda _line: None)
    return row


def _retreat_goals(purged, snapshot: Scene, distance: float) -> dict[str, Pose]:
    """B20's retreat goals `distance` along each flange's line from where the snapshot has Cindy's tools."""
    cindy = snapshot.robots[CINDY_ID]
    spec = classify(purged.process, *movement(purged, "B20_R_retreat"))
    return {part.flange: line_goal(link_pose(robot_config(CINDY).model.urdf, cindy.base, cindy.joints,
                                             f"{part.arm}_tool0"), LineSpec(part.line.direction, distance))
            for part in spec.arms}


def test_held_transfers_round_their_corners_and_say_how():
    """Every held path's corners are rounded; the note says how many, or that the arms stop at them and why."""
    assert tamp_route.HELD["round_corners"] is tamp_route.ROUND_CORNERS
    rounded = {"rounded": True, "radii": [0.3, 0.0, 0.15], "n_corners": 3, "rounds": 2, "wall_s": 9.4}
    assert tamp_route._round_note({}) == ""
    assert tamp_route._round_note({"round_profile": rounded}) == "; 2 of 3 corner(s) rounded in 2 re-solve(s), 9 s"
    assert tamp_route._round_note({"round_profile": rounded, "prm": {"dense_check": {"used": "rounded"}}}).startswith(
        "; 2 of 3")
    assert "collide, the path is the route one" in tamp_route._round_note(
        {"round_profile": rounded, "prm": {"dense_check": {"used": "route"}}})
    failed = {"rounded": False, "reason": "no valid rounding in 6 re-solves", "wall_s": 41.0}
    assert tamp_route._round_note({"round_profile": failed}) == (
        "; corners not rounded in 41 s (no valid rounding in 6 re-solves): the arms stop at them")


def test_held_transfers_are_checked_between_their_waypoints_and_keep_an_arm_plans_margins():
    """A held path is checked between its waypoints by tamp; its margins are an arm plan's, tamp's floor slab too."""
    assert tamp_route.HELD["dense_check_step_deg"] == 0.1
    held, arm = tamp_route.HELD_PLAN_MARGINS, ARM_PLAN_MARGINS
    assert held.default == arm.default == ARM_MOVE.plan and held.clamps == ()
    bar, link = "process/bars/B20", f"{CINDY_ID}/left_ur_arm_forearm_link"
    for floor in (floor_id("obstacles"), TAMP_FLOOR):
        assert held.usual(floor, bar) == held.usual(link, floor) == FLOOR_PLAN_DISTANCE
    assert held.usual(link, bar) == arm.default and held.describe() == arm.describe()
    # One definition for both: a tool keeps the same from its own arm free or holding.
    assert held.own_arm == arm.own_arm == OWN_ARM_MARGIN and not hasattr(tamp_route, "OWN_ARM_MARGIN")


def test_free_search_gives_tamp_its_three_settings():
    """The time, the iterations and the joint step go to tamp; the tries and the swept check are the route's own."""
    asked = FreeSearch(7.0, 9, 0.05, tries=2, swept_check=False).tamp()
    assert asked == {"max_time": 7.0, "max_iterations": 9, "joint_resolution": 0.05}
    assert FreeSearch().tamp() == {"max_time": 120.0, "max_iterations": 50, "joint_resolution": 0.1}


@pytest.mark.slow
def test_the_search_settings_reach_tamps_free_search(purged, configs, mirrors, monkeypatch):
    """B20's way home: tamp gets the settings' three, each of the tries; without the swept check a path is taken as is.

    The default settings reach tamp too; every try without a path says tamp's reason, and the tries.
    """
    asked, answer = [], [None, {"failure_reason": "birrt_failed"}]

    def plan(_planner, _state, goal, abort, **options):
        asked.append(options)
        return answer[0](goal) if callable(answer[0]) else answer[0], answer[1]

    monkeypatch.setattr(route_search, "plan_free_dual_arm", plan)
    snapshot = design_scene(purged, "B20_R_home")
    home = step(purged, "B20_R_home")
    search = FreeSearch(7.0, 9, 0.05, tries=2, swept_check=False)
    route = plan_movement(_cindys(mirrors), purged, home, snapshot, configs, search=search, log=lambda _line: None)
    assert not route.ok and route.attempts == 2 and "(tamp: birrt_failed)" in route.result.reason
    assert "(2 tries)" in route.result.reason and asked == [search.tamp()] * 2
    asked.clear()
    start = snapshot.robots[CINDY_ID].joints
    answer[0] = lambda goal: [[start[name] for name in goal], [goal[name] for name in goal]]
    route = plan_movement(_cindys(mirrors), purged, home, snapshot, configs, search=search, log=lambda _line: None)
    assert route.ok and route.swept is None and route.waypoints == 2 and asked == [search.tamp()]
    asked.clear()
    answer[0] = None
    plan_movement(_cindys(mirrors), purged, home, snapshot, configs, log=lambda _line: None)
    assert asked == [FreeSearch().tamp()] * 3


def _held_transfer(purged, configs, mirrors, monkeypatch, search: FreeSearch, answer=None):
    """B20's transfer with the bar held, on a fake constrained planner: the route, and the fake's keyword arguments.

    The fake answers [start, goal]; `answer` is returned instead, or raised when it is an exception.
    """
    calls = []

    def plan(_planner, state, **options):
        calls.append(options)
        if isinstance(answer, Exception):
            raise answer
        if answer is not None:
            return answer
        goal = dict(zip(HELD_JOINTS, options["goal_conf"]))
        return [[float(state.robot_configuration[name]) for name in goal], [float(goal[name]) for name in goal]], {}

    monkeypatch.setattr(tamp_route, "plan_constrained_dual_arm", plan)
    route = plan_movement(_cindys(mirrors), purged, step(purged, "B20_J_transfer"),
                          design_scene(purged, "B20_J_transfer"), configs, search=search, log=lambda _line: None)
    return route, calls


def _roadmap(purged, root) -> Path:
    """An empty roadmap file for B20 under `root`, where the prm planner looks; its folder."""
    folder = root / "prm" / f"{purged.process.folder.name}__B20"
    folder.mkdir(parents=True)
    (folder / "roadmap.json.gz").touch()
    return folder


@pytest.mark.slow
def test_the_prm_planner_follows_the_bars_roadmap_in_one_try(purged, configs, mirrors, monkeypatch, tmp_path):
    """With the roadmap there, one call with backend prm, its folder and the options that write nothing into it."""
    folder = _roadmap(purged, tmp_path)
    search = FreeSearch(cdfm_planner="prm", roadmap_root=str(tmp_path))
    route, calls = _held_transfer(purged, configs, mirrors, monkeypatch, search)
    assert route.ok and route.planner == "tamp.plan_constrained_dual_arm/prm" and route.attempts == 1
    call, = calls
    assert (call["backend"], call["active_bar_id"], call["max_time"]) == ("prm", "process/bars/B20", 120.0)
    assert call["prm_options"] == {"roadmap_dir": str(folder), "workers": 1, "save_query": False, "verbose": False}


@pytest.mark.slow
def test_the_prm_planner_refuses_without_a_roadmap_or_a_root(purged, configs, mirrors, monkeypatch, tmp_path):
    """No roadmap file: failed naming the folder and the build command, tamp never called; no root: failed too."""
    search = FreeSearch(cdfm_planner="prm", roadmap_root=str(tmp_path))
    route, calls = _held_transfer(purged, configs, mirrors, monkeypatch, search)
    folder = tmp_path / "prm" / f"{purged.process.folder.name}__B20"
    assert not route.ok and calls == []
    assert f"no roadmap for B20 at {folder}" in route.result.reason
    assert "scripts/prm_runs/process_precompute.sh 261008_2ModulesDemo_purged_process B20" in route.result.reason
    route, calls = _held_transfer(purged, configs, mirrors, monkeypatch, FreeSearch(cdfm_planner="prm"))
    assert not route.ok and calls == [] and route.result.reason.startswith("no roadmap root")


@pytest.mark.slow
def test_a_roadmap_that_does_not_fit_fails_with_tamps_reason(purged, configs, mirrors, monkeypatch, tmp_path):
    """A ValueError from tamp (a roadmap built for another bar, a mismatch): failed with its text, the planner named."""
    _roadmap(purged, tmp_path)
    search = FreeSearch(cdfm_planner="prm", roadmap_root=str(tmp_path))
    route, calls = _held_transfer(purged, configs, mirrors, monkeypatch, search,
                                  ValueError("roadmap built for bars/B21"))
    assert not route.ok and len(calls) == 1
    assert route.result.reason == "tamp.plan_constrained_dual_arm/prm: roadmap built for bars/B21"


def _saved_carry(purged, root, rows: list[dict[str, float]]) -> list[list[float]]:
    """B20's saved carry under `root` with these postures as its path, as tamp writes it; the path's rows."""
    names = [*arm_joint_names("left_ur_arm"), *arm_joint_names("right_ur_arm")]
    against = solved_against(purged.process, "B20_J")
    path = [[float(row[name]) for name in names] for row in rows]
    folder = root / "prm" / f"{purged.process.folder.name}__B20"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / CARRY_FILE).write_text(json.dumps({
        "format": CARRY_FORMAT, "action": "B20_J", "joint_names": names, "path": path, "station": [3.0, 0.5, 270.0],
        "base": [1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        "solved_against": {"process": against.process, "action": against.action}}))
    return path


@pytest.mark.slow
def test_the_travel_to_load_ends_on_the_saved_carrys_first_row(purged, configs, mirrors, monkeypatch, tmp_path):
    """The process leaves the loading posture open: it is the saved carry's first row; without a carry, not planned.

    The robot stands at the design base, not at the carry's station: the plan says how far off it is.
    """
    monkeypatch.setattr(route_search, "plan_free_dual_arm", lambda _planner, state, goal, **_options: (
        [[float(state.robot_configuration[name]) for name in goal], [goal[name] for name in goal]], {}))
    load, snapshot = step(purged, "B20_J_load"), design_scene(purged, "B20_J_load")
    search = FreeSearch(swept_check=False, roadmap_root=str(tmp_path))
    route = plan_movement(_cindys(mirrors), purged, load, snapshot, configs, search=search, log=lambda _line: None)
    assert route.result.status == "not_planned" and route.result.reason.startswith("no loading posture: no saved carry")
    action, homing = movement(purged, "B20_R_home")
    home = homing.target.robots[action.robot].joints
    row, _end = _saved_carry(purged, tmp_path, [home, home])
    said = []
    route = plan_movement(_cindys(mirrors), purged, load, snapshot, configs, search=search, log=said.append)
    assert route.ok and route.routine is Routine.FREE_TO_LOAD
    assert [route.goal_joints[name] for name in route.result.trajectory.joint_names] == pytest.approx(row)
    # * Said in the log, not a warning: the base planner checks the drive in from where the robot loads.
    assert any("m from the station (3.00, 0.50)" in line for line in said)
    assert not any("from the station" in warning for warning in route.warnings)


def test_the_saved_carrys_station_is_compared_where_the_build_stands():
    """The carry's station is in the process's frame: with the build placed, the robot is at it in the world."""
    carry = SavedCarry(Path("carry.json"), ("joint",), ((0.0,),), (0.5, -2.0, 0.0), (0.0,) * 7)
    placement = Pose((1.0, 0.0, 0.0), tuple(Rotation.from_euler("z", math.pi / 2).as_quat()))
    assert _off_station(carry, Pose((3.0, 0.5, 0.0)), placement) == []
    assert "3.54 m from the station (3.00, 0.50)" in _off_station(carry, Pose((0.5, -2.0, 0.0)), placement)[0]
    assert _off_station(carry, Pose((0.5, -2.0, 0.0))) == [], "the build as authored"


def test_a_goal_touching_the_pending_mate_names_the_parts_that_overlap():
    """The pairs tamp reports go into the reason in process ids, three at most; any other failure adds nothing."""
    terms = lambda pairs: [tuple(side.replace("a200-0806", "cindy") for side in pair) for pair in pairs]  # noqa: E731
    info = {"failure_reason": "goal_touches_pending_mate",
            "strict_contacts": {"allowances_removed": 4, "goal_hits": [["bars/B20/joint_1", "bars/B12/joint_3"]]}}
    assert _mate_note(info, terms) == ": at the goal bars/B20/joint_1 with bars/B12/joint_3 overlap"
    info["strict_contacts"]["goal_hits"] = [["robots/a200-0806/tool", f"bars/B{index}"] for index in range(5)]
    assert _mate_note(info, terms) == (": at the goal robots/cindy/tool with bars/B0; robots/cindy/tool with bars/B1; "
                                       "robots/cindy/tool with bars/B2 and 2 more overlap")
    assert _mate_note({"failure_reason": "birrt_failed", "strict_contacts": {"allowances_removed": 4}}, terms) == ""
    assert _mate_note({"failure_reason": "birrt_failed"}, terms) == ""


@pytest.mark.slow
def test_a_saved_carry_seeds_the_prm_plan(purged, configs, mirrors, monkeypatch, tmp_path):
    """The bar's saved carry is the roadmap plan's seed, on several workers with a local scene folder.

    The goal is solved next to the carry's end, and arms away from its loading posture are warned about.
    """
    folder = _roadmap(purged, tmp_path)
    monkeypatch.setattr(tamp_route, "PRM_SCENE_CACHE", tmp_path / "scenes")
    start = design_scene(purged, "B20_J_transfer").robots[CINDY_ID].joints
    action, transfer = movement(purged, "B20_J_transfer")
    end = transfer.target.robots[action.robot].joints
    path = _saved_carry(purged, tmp_path, [{name: value + 0.1 for name, value in start.items()}, end])
    search = FreeSearch(cdfm_planner="prm", roadmap_root=str(tmp_path))
    route, calls = _held_transfer(purged, configs, mirrors, monkeypatch, search)
    call, = calls
    base = design_scene(purged, "B20_J_transfer").robots[CINDY_ID].base
    assert route.ok and call["prm_options"] == {
        "roadmap_dir": str(folder), "save_query": False, "verbose": True, "seed_path": path,
        "seed_base_planned": [1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        "seed_base_live": pytest.approx([*base.position, *base.orientation]),
        "workers": tamp_route.PRM_SEEDED_WORKERS, "scene_cache_dir": str(tmp_path / "scenes")}
    assert (tmp_path / "scenes").is_dir() and not list(folder.glob("scenes"))
    assert call["goal_conf"] == pytest.approx(path[-1], abs=1e-3)
    assert any("5.7° (largest joint) from the saved carry's loading posture" in each for each in route.warnings)


@pytest.mark.slow
def test_a_saved_carry_gives_the_birrt_search_its_goal_posture(purged, configs, mirrors, monkeypatch, tmp_path):
    """With a saved carry the goal's IK is solved next to the carry's end, and tamp gets the carry to use again."""
    start = design_scene(purged, "B20_J_transfer").robots[CINDY_ID].joints
    action, transfer = movement(purged, "B20_J_transfer")
    end = {name: value + 0.01 for name, value in transfer.target.robots[action.robot].joints.items()}
    path = _saved_carry(purged, tmp_path, [start, end])
    references, solve = [], tamp_route.solve_ik

    def solve_ik(*args, reference=None, **options):
        references.append(reference)
        return solve(*args, reference=reference, **options)

    monkeypatch.setattr(tamp_route, "solve_ik", solve_ik)
    route, calls = _held_transfer(purged, configs, mirrors, monkeypatch, FreeSearch(roadmap_root=str(tmp_path)))
    assert route.ok and not any("backend" in call or "prm_options" in call for call in calls)
    assert [references[0][name] for name in HELD_JOINTS] == pytest.approx(path[-1])
    assert np.allclose(calls[0]["seed_path"], path), "the saved carry's rows, for tamp to solve again and repair"


def test_a_found_paths_note_says_how_the_saved_carry_served():
    """Used again, repaired at the rows it failed at, or not used with tamp's reason; nothing without a carry."""
    assert tamp_route._seed_note({}) == ""
    assert tamp_route._seed_note({"seed_reuse": {"outcome": "reused"}}) == (
        ", the saved carry solved again for this base")
    repaired = {"seed_reuse": {"outcome": "repaired", "cuts": [[49, 60], [498, 523]], "rows": 844}}
    assert tamp_route._seed_note(repaired) == ", the saved carry repaired at its rows 49 to 60 and 498 to 523 of 844"
    unused = {"seed_reuse": {"outcome": "none", "why": "the repair found no way across rows 49 to 60 of 844 in 30 s"}}
    assert tamp_route._seed_note(unused) == (
        ", searched anew (saved carry not used: the repair found no way across rows 49 to 60 of 844 in 30 s)")


@pytest.mark.slow
def test_the_birrt_search_gets_the_plan_margins_clamped_at_its_ends(purged, configs, mirrors, monkeypatch):
    """The search is given an arm plan's margins, clamped at its ends, for the world tamp plans in.

    A pair closer at the start or the goal keeps less, so neither end is refused; a tool keeps half a millimetre from
    its own arm; the bar against the tools that hold it is no pair at all.
    """
    mirror, kept = _cindys(mirrors), {}

    def plan(_planner, state, **options):
        goal = options["goal_conf"]
        start = [float(state.robot_configuration[name]) for name in HELD_JOINTS]
        # As tamp asks: with the world it searches in, here the monitor's own, and its twelve joint names.
        kept.update(options["search_margins"](mirror, list(HELD_JOINTS)), start=start, goal=goal,
                    dense=options["dense_check_step_deg"])
        return [start, [float(value) for value in goal]], {}

    monkeypatch.setattr(tamp_route, "plan_constrained_dual_arm", plan)
    # * A margin wide enough that B20's ends have pairs inside it (5 cm: each wrist and its tool).
    wider = 0.05
    lines = []
    route = plan_movement(mirror, purged, step(purged, "B20_J_transfer"), design_scene(purged, "B20_J_transfer"),
                          configs, search=FreeSearch(held_margin=wider), log=lines.append)
    assert route.ok and kept["dense"] == 0.1 and kept["margin"] == wider and "self_margin" not in kept
    scene = scene_for(purged, step(purged, "B20_J_transfer"), design_scene(purged, "B20_J_transfer"), configs).scene
    mirror.sync(scene)
    wide = mirror.search_check(HELD_JOINTS, wider)
    close = {frozenset(pair): distance for end in ("start", "goal")
             for pair, distance in wide.distances(kept[end]).items()}
    # Every pair closer than the margin at an end is clamped below what it has there, never refused; a tool against
    # a link of its own arm keeps half a millimetre, at an end or on the way.
    own = {pair for pair in close if any(part.startswith("tools/") for part in pair)
           and len({part.rsplit("/", 1)[-1][:len("right_ur")] for part in pair}) == 1}
    assert own and len(close) > len(own)
    assert all(kept["pair_margins"][pair] < distance or distance == 0.0 for pair, distance in close.items())
    assert all(kept["pair_margins"][pair] == OWN_ARM_MARGIN for pair in own)
    assert all(0.0 < kept["pair_margins"][pair] for pair, distance in close.items() if pair not in own and distance)
    for side in ("left", "right"):
        tool, link = f"tools/a200-{CINDY}/{side}_ur_arm", f"{CINDY_ID}/{side}_ur_arm_forearm_link"
        assert kept["pair_margins"][frozenset((tool, link))] == OWN_ARM_MARGIN
    check = mirror.search_check(HELD_JOINTS, kept["margin"], pair_margins=kept["pair_margins"])
    assert check(kept["start"]) is None and check(kept["goal"]) is None
    # The same ends are refused without the clamps.
    assert wide(kept["start"]) is not None or wide(kept["goal"]) is not None
    # The held bar and the tools that hold it are never measured against each other.
    bar = "process/bars/B20"
    pairs = {frozenset(names) for *_parts, names, _margin in check._pairs}
    assert any(bar in pair for pair in pairs)
    assert not any(bar in pair and any(part.startswith("tools/") for part in pair) for pair in pairs)
    assert any("keeps only" in line and OWN_ARM_NOTE in line for line in lines)
    mirror.sync(scene)


@pytest.mark.slow
def test_the_runs_held_margin_is_the_searchs_default_and_named_in_the_line(purged, configs, mirrors, monkeypatch):
    """A held margin off the usual 10 mm is what tamp's search and reuse check keep by default; the line says it."""
    mirror, kept, lines = _cindys(mirrors), {}, []

    def plan(_planner, state, **options):
        kept.update(options["search_margins"](mirror, list(HELD_JOINTS)))
        return [[float(state.robot_configuration[name]) for name in HELD_JOINTS], list(options["goal_conf"])], {}

    monkeypatch.setattr(tamp_route, "plan_constrained_dual_arm", plan)
    this, scene = step(purged, "B20_J_transfer"), design_scene(purged, "B20_J_transfer")
    route = plan_movement(mirror, purged, this, scene, configs, search=FreeSearch(held_margin=0.008),
                          log=lines.append)
    assert route.ok and kept["margin"] == 0.008
    assert any("the run's held margin is 8 mm (usual 10)" in line for line in lines)
    # A tool's margin from its own arm is as before.
    assert OWN_ARM_MARGIN in kept["pair_margins"].values()
    lines.clear()
    assert plan_movement(mirror, purged, this, scene, configs, search=FreeSearch(), log=lines.append).ok
    assert kept["margin"] == 0.01 and not any("held margin" in line for line in lines)


@pytest.mark.slow
def test_a_goal_refused_for_the_pending_mate_is_backed_off_along_the_insert(purged, configs, mirrors, monkeypatch):
    """After tamp refuses the goal because the mate's halves overlap there, the next try ends 1 mm before it."""
    calls = []

    def plan(_planner, state, **options):
        calls.append(options)
        if len(calls) == 1:
            return None, {"failure_reason": "goal_touches_pending_mate",
                          "strict_contacts": {"goal_hits": [["bars/B20", "bars/B12"]]}}
        return [[float(state.robot_configuration[name]) for name in HELD_JOINTS], list(options["goal_conf"])], {}

    monkeypatch.setattr(tamp_route, "plan_constrained_dual_arm", plan)
    this = step(purged, "B20_J_transfer")
    route = plan_movement(_cindys(mirrors), purged, this, design_scene(purged, "B20_J_transfer"), configs,
                          search=FreeSearch(), log=lambda _line: None)
    assert route.ok and route.attempts == 2 and calls[0]["goal_conf"] != calls[1]["goal_conf"]
    assert any("1 mm before its target on the insert's line" in warning for warning in route.warnings)
    # * As the guide plans: with the goal it checked first. The backed-off goal is solved all the same.
    checked, first = dict(zip(HELD_JOINTS, calls[0]["goal_conf"])), list(calls[1]["goal_conf"])
    calls.clear()
    given = plan_movement(_cindys(mirrors), purged, this, design_scene(purged, "B20_J_transfer"), configs,
                          search=FreeSearch(), goal_joints=checked, log=lambda _line: None)
    assert given.ok and given.attempts == 2 and list(calls[0]["goal_conf"]) == list(checked.values())
    assert calls[1]["goal_conf"] == pytest.approx(first, abs=1e-6)
    spec = classify(purged.process, this.action, this.movement)
    ids = [each.id for each in this.action.movements]
    insert = classify(purged.process, this.action, this.action.movements[ids.index(this.movement.id) + 1])
    ends = {part.flange: part.target for part in insert.arms}
    for part in spec.arms:
        # * Each flange's goal sits 1 mm from its target, on the far side from the insert's end; the path ends on it.
        back = np.subtract(route.goals[part.flange].position, part.target.position)
        line = np.subtract(part.target.position, ends[part.flange].position)
        assert np.linalg.norm(back) == pytest.approx(tamp_route.MATE_BACK_OFF, abs=1e-9)
        assert np.dot(back, line) == pytest.approx(np.linalg.norm(back) * np.linalg.norm(line), rel=1e-6)
        assert route.end_error[part.flange][0] < 2e-4


@pytest.mark.slow
def test_a_goal_backed_off_twice_warns_once_with_how_far(purged, configs, mirrors, monkeypatch):
    """Refused for the pending mate twice: the third try ends 2 mm before the target, and one warning says 2 mm."""
    calls = []

    def plan(_planner, state, **options):
        calls.append(options)
        if len(calls) < 3:
            return None, {"failure_reason": "goal_touches_pending_mate",
                          "strict_contacts": {"goal_hits": [["bars/B20", "bars/B12"]]}}
        return [[float(state.robot_configuration[name]) for name in HELD_JOINTS], list(options["goal_conf"])], {}

    monkeypatch.setattr(tamp_route, "plan_constrained_dual_arm", plan)
    route = plan_movement(_cindys(mirrors), purged, step(purged, "B20_J_transfer"),
                          design_scene(purged, "B20_J_transfer"), configs, search=FreeSearch(), log=lambda _line: None)
    backed = [warning for warning in route.warnings if "before its target on the insert's line" in warning]
    assert route.ok and route.attempts == 3 and len(backed) == 1 and backed[0].startswith("the transfer ends 2 mm")


@pytest.mark.slow
def test_the_prm_planner_gets_no_margins(purged, configs, mirrors, monkeypatch, tmp_path):
    """The roadmap checks contact only: it is not handed the search's margins."""
    _roadmap(purged, tmp_path)
    route, calls = _held_transfer(purged, configs, mirrors, monkeypatch,
                                  FreeSearch(cdfm_planner="prm", roadmap_root=str(tmp_path)))
    assert route.ok and "search_margins" not in calls[0]
    route, calls = _held_transfer(purged, configs, mirrors, monkeypatch, FreeSearch())
    assert route.ok and callable(calls[0]["search_margins"])


@pytest.mark.slow
def test_the_birrt_planner_searches_three_seeded_tries(purged, configs, mirrors, monkeypatch):
    """The default planner: three tries of tamp's search, no backend asked, seeded apart; the reason names them."""
    route, calls = _held_transfer(purged, configs, mirrors, monkeypatch, FreeSearch(),
                                  (None, {"failure_reason": "birrt_failed"}))
    assert not route.ok and route.planner == "tamp.plan_constrained_dual_arm" and route.attempts == 3
    assert [call["random_seed"] for call in calls] == [0, 9973, 2 * 9973]
    assert not any("backend" in call or "prm_options" in call or "seed_path" in call for call in calls)
    assert route.result.reason.endswith("(tamp: birrt_failed) (3 tries of 120 s)")
    hits = {"allowances_removed": 2, "goal_hits": [["bars/B20", "bars/B12"]]}
    route, _calls = _held_transfer(purged, configs, mirrors, monkeypatch, FreeSearch(),
                                   (None, {"failure_reason": "goal_touches_pending_mate", "strict_contacts": hits}))
    assert "(tamp: goal_touches_pending_mate: at the goal bars/B20 with bars/B12 overlap)" in route.result.reason


@pytest.mark.slow
def test_the_free_search_draws_each_node_at_its_tool0s_in_the_world(purged, configs, mirrors, monkeypatch):
    """B20's way home: tamp's draw_fn calls reach the tree, each node located where the core's FK puts its tool0s.

    A sample, the two roots, and a node grown from the start; the search fails, so its tree stays, ended. A check
    tamp runs meanwhile is recorded at the tool0s it checked; the planner's own check is back afterwards.
    """
    monkeypatch.setattr(search_tree, "RECORD_PERIOD", 0.0)
    drawn, mirror = {}, _cindys(mirrors)
    before = vars(mirror.planner).get("check_collision")

    def plan(planner, state, goal, draw_fn, **_options):
        names = list(goal)
        start = [float(state.robot_configuration[name]) for name in names]
        drawn.update(names=names, start=start, child=[value + 0.1 for value in start])
        planner.check_collision(state)
        drawn["checks"] = tree.probes()
        draw_fn([0.5] * len(names), [])
        draw_fn(start, [])
        draw_fn([goal[name] for name in names], [])
        draw_fn(drawn["child"], [drawn["child"], start], True, True)
        return None, {"failure_reason": "birrt_failed"}

    monkeypatch.setattr(route_search, "plan_free_dual_arm", plan)
    snapshot = design_scene(purged, "B20_R_home")
    tree = SearchTree()
    route = plan_movement(mirror, purged, step(purged, "B20_R_home"), snapshot, configs,
                          search=FreeSearch(5.0, 3, 0.1, tries=1), log=lambda _line: None, tree=tree)
    assert vars(mirror.planner).get("check_collision") is before
    view = tree.view
    assert not route.ok and view.over and not view.found and view.label == "try 1/1"
    assert list(view.trees) == [START_TREE, GOAL_TREE, START_TREE] and list(view.parents) == [-1, -1, 0]
    robot, urdf = snapshot.robots[CINDY_ID], robot_config(CINDY).model.urdf
    for index, values in ((0, drawn["start"]), (2, drawn["child"])):
        joints = {**robot.joints, **dict(zip(drawn["names"], values))}
        expected = [link_pose(urdf, robot.base, joints, f"{arm}_tool0").position for arm in ("left_ur_arm",
                                                                                             "right_ur_arm")]
        np.testing.assert_allclose(view.points[index], expected, atol=1e-5)
        if index == 0:
            points, collided = drawn["checks"]
            assert list(collided) == [False]
            np.testing.assert_allclose(points[0], expected, atol=1e-5)


@pytest.mark.slow
def test_the_one_arm_search_draws_its_trees_at_alices_tool0(purged, configs, mirrors, monkeypatch):
    """Alice's leave round a box halfway along her way: birrt's nodes reach the tree, each at her tool0 by the core's FK.

    Every iteration recorded; the path is found, so the last one stays, found. No check is kept for this search.
    """
    monkeypatch.setattr(search_tree, "RECORD_PERIOD", 0.0)
    alice = robot_id(f"a200-{ALICE}")
    mirror = mirrors.setdefault(alice, CompasFabMirror(alice))
    snapshot = design_scene(purged, "B21_HR_leave")
    robot, urdf, names = snapshot.robots[alice], robot_config(ALICE).model.urdf, arm_joint_names("ur_arm")
    stowed = stow_joints(robot_config(ALICE), names)
    halfway = {name: (robot.joints[name] + value) / 2 for name, value in stowed.items()}
    box = Body("obstacles/box", box_geometry((0.09, 0.09, 0.09)),
               link_pose(urdf, robot.base, {**robot.joints, **halfway}, "ur_arm_tool0"))
    random.seed(0)
    np.random.seed(0)
    tree = SearchTree()
    route = plan_movement(mirror, purged, step(purged, "B21_HR_leave"), replace(snapshot, bodies={
        **snapshot.bodies, box.id: box}), configs, log=lambda _line: None, tree=tree)
    view = tree.view
    assert route.ok and route.planner == "arm.plan_arm" and view.over and view.found and view.label == "try 1/3"
    assert len(view.trees) > 2 and (view.max_iterations, view.runs) == (MAX_ITERATIONS, RESTARTS + 1)
    assert len(tree.probes()[1]) == 0
    for index in (0, len(view.trees) - 1):
        joints = {**robot.joints, **dict(zip(names, view.configs[index]))}
        np.testing.assert_allclose(view.points[index], [link_pose(urdf, robot.base, joints, "ur_arm_tool0").position],
                                   atol=1e-5)


@pytest.mark.slow
def test_a_box_on_the_straight_transfer_is_its_first_hit(purged, configs, mirrors, monkeypatch):
    """A search that finds no path (tamp's reason kept) is diagnosed: a box halfway along B20's transfer is its hit.

    The transfer without the bar, from the stowed arms, whose straight path is otherwise clear: the hit names the box
    and Cindy, and where along the straight path it is.
    """
    monkeypatch.setattr(route_search, "plan_free_dual_arm", lambda *_args, **_options: (None, {
        "failure_reason": "birrt_failed"}))
    cindy = design_scene(purged, "B20_J_transfer").robots[CINDY_ID]
    target = movement(purged, "B20_J_transfer")[1].target.joints["robots/cindy"]
    stowed = stow_joints(robot_config(CINDY), list(target))
    midway = {name: (stowed[name] + value) / 2 for name, value in target.items()}
    wrist = link_pose(robot_config(CINDY).model.urdf, cindy.base, {**cindy.joints, **midway}, "left_ur_arm_tool0")
    box = Body("obstacles/box", box_geometry((0.1, 0.1, 0.1)), wrist)
    row, = run_check(purged, configs, ["B20_J"], only=["B20_J_transfer"], extra_bodies=(box,), mirrors=mirrors,
                     verbose=False, log=lambda _line: None)
    assert row.status == "failed" and "birrt_failed" in row.reason and row.route.attempts == 3
    assert "start and goal clear; the straight path first hits" in row.reason, row.reason
    hit, = [hit for hit in row.route.hits if hit.where.startswith("the straight path at")]
    share = re.fullmatch(r"the straight path at (\d+)%", hit.where)
    assert share and 0 < int(share.group(1)) < 50 and hit.robot == CINDY_ID
    assert any("obstacles/box" in pair and any(side.startswith(("robots/a200-0806/", "tools/a200-0806/"))
                                               for side in pair) for pair in hit.pairs), hit.pairs


@pytest.mark.slow
def test_a_retreat_goes_to_given_goal_poses_in_given_steps(purged, configs, mirrors, monkeypatch):
    """B20's retreat to goal poses 3 cm along its lines in 1 mm steps: tamp gets the step, the path ends there."""
    real, asked = tamp_route.plan_dual_arm_linear_independent, []

    def plan(*args, **options):
        asked.append(options)
        return real(*args, **options)

    monkeypatch.setattr(tamp_route, "plan_dual_arm_linear_independent", plan)
    snapshot = design_scene(purged, "B20_R_retreat")
    goals = _retreat_goals(purged, snapshot, 0.03)
    route = plan_movement(_cindys(mirrors), purged, step(purged, "B20_R_retreat"), snapshot, configs, goal_poses=goals,
                          linear_step=0.001, log=lambda _line: None)
    assert route.ok, route.result.reason
    assert asked[0]["max_step_distance"] == 0.001 and route.goals == goals and route.waypoints >= 31, route.waypoints
    assert all(distance <= POSE_TOL[0] and angle <= POSE_TOL[1] for distance, angle in route.end_error.values())
    asked.clear()
    route = plan_movement(_cindys(mirrors), purged, step(purged, "B20_R_retreat"), snapshot, configs,
                          log=lambda _line: None)
    assert route.ok and "max_step_distance" not in asked[0] and route.waypoints == 12


@pytest.mark.slow
def test_a_retreat_missing_a_flanges_goal_pose_is_refused(purged, configs, mirrors, monkeypatch):
    """Goal poses for the left flange only: refused naming the right one, tamp never asked."""
    monkeypatch.setattr(tamp_route, "plan_dual_arm_linear_independent", lambda *_args, **_options: pytest.fail())
    snapshot = design_scene(purged, "B20_R_retreat")
    goals = {flange: goal for flange, goal in _retreat_goals(purged, snapshot, 0.03).items() if "left" in flange}
    route = plan_movement(_cindys(mirrors), purged, step(purged, "B20_R_retreat"), snapshot, configs, goal_poses=goals,
                          log=lambda _line: None)
    assert route.result.status == "failed" and route.attempts == 0
    assert route.result.reason == "no goal pose given for robots/cindy/right_ur_arm_tool0"


@pytest.mark.slow
def test_an_error_fails_closed_and_syncs_the_mirror_again(purged, configs, mirrors, monkeypatch):
    """An error inside tamp's borrow: the way home fails with the error's repr, and the mirror is synced after it."""
    mirror, events = _cindys(mirrors), []
    real_sync = mirror.sync

    def boom(*_args, **_options):
        events.append("raised")
        raise RuntimeError("boom")

    def sync(scene):
        events.append("sync")
        real_sync(scene)

    monkeypatch.setattr(route_search, "plan_free_dual_arm", boom)
    monkeypatch.setattr(mirror, "sync", sync)
    row, = run_check(purged, configs, ["B20_R"], only=["B20_R_home"], mirrors=mirrors, verbose=False,
                     log=lambda _line: None)
    assert row.status == "failed" and "RuntimeError('boom')" in row.reason
    assert "raised" in events and events[-1] == "sync"


@pytest.mark.slow
def test_abort_cancels_before_a_try(purged, configs, mirrors):
    """With abort set, the way home stops before its first try: failed, "cancelled", no tries."""
    abort = threading.Event()
    abort.set()
    route = plan_movement(_cindys(mirrors), purged, step(purged, "B20_R_home"), design_scene(purged, "B20_R_home"),
                          configs, abort=abort, log=lambda _line: None)
    assert (route.result.status, route.result.reason, route.attempts) == ("failed", "cancelled", 0)


@pytest.mark.slow
def test_a_cancel_during_tamps_held_search_ends_the_plan_and_the_next_one_runs(purged, configs, mirrors, monkeypatch):
    """The real tamp, cancelled while its search runs: the search's next collision check ends the plan, after one try.

    The reason is "cancelled", and a plan that follows on the same mirror runs all its tries.
    """
    from husky_assembly_tamp.motion_planner.dual_arm_task_space_rrt import core

    abort, searches = threading.Event(), []

    def search(**kwargs):
        searches.append(kwargs["abort"])
        abort.set()  # the operator's Cancel, while the search runs
        kwargs["joint_collision_fn"](kwargs["start_conf"])
        kwargs["debug_tree_out"].update(outcome="timeout")
        return None, None

    monkeypatch.setattr(core, "plan_pose_birrt", search)
    transfer, snapshot, lines = step(purged, "B20_J_transfer"), design_scene(purged, "B20_J_transfer"), []
    route = plan_movement(_cindys(mirrors), purged, transfer, snapshot, configs, search=FreeSearch(), abort=abort,
                          log=lines.append)
    assert (route.result.status, route.result.reason, route.attempts) == ("failed", "cancelled", 1)
    assert searches == [abort] and not any("no path" in line for line in lines)
    route = plan_movement(_cindys(mirrors), purged, transfer, snapshot, configs, search=FreeSearch(),
                          abort=threading.Event(), log=lambda _line: None)
    assert route.attempts == tamp_route.ATTEMPTS and route.result.reason.count("(tamp: timeout)") == route.attempts


@pytest.mark.slow
@pytest.mark.parametrize("found", [True, False])
def test_a_held_transfer_cancelled_as_tamp_answers_is_never_a_plan(purged, configs, mirrors, monkeypatch, found):
    """The flag set while tamp runs: the route fails "cancelled" after that try, whatever tamp answers, a path too."""
    abort, calls = threading.Event(), []

    def plan(_planner, state, **options):
        calls.append(options["abort"])
        abort.set()
        goal = options["goal_conf"]
        start = [float(state.robot_configuration[name]) for name in HELD_JOINTS]
        return ([start, [float(value) for value in goal]], {}) if found else (None, {"failure_reason": "cancelled"})

    monkeypatch.setattr(tamp_route, "plan_constrained_dual_arm", plan)
    route = plan_movement(_cindys(mirrors), purged, step(purged, "B20_J_transfer"),
                          design_scene(purged, "B20_J_transfer"), configs, search=FreeSearch(), abort=abort,
                          log=lambda _line: None)
    assert (route.result.status, route.result.reason, route.attempts) == ("failed", "cancelled", 1)
    assert route.result.trajectory is None and calls == [abort]


@pytest.mark.slow
def test_a_cancel_during_tamps_free_search_ends_the_plan(purged, configs, mirrors, monkeypatch):
    """The way home, cancelled while tamp's free search runs: tamp gets the flag, the plan fails after that try."""
    abort, calls = threading.Event(), []

    def plan(_planner, _state, _goal, **options):
        calls.append(options["abort"])
        abort.set()
        return None, {"failure_reason": "cancelled"}

    monkeypatch.setattr(route_search, "plan_free_dual_arm", plan)
    route = plan_movement(_cindys(mirrors), purged, step(purged, "B20_R_home"), design_scene(purged, "B20_R_home"),
                          configs, abort=abort, log=lambda _line: None)
    assert (route.result.status, route.result.reason, route.attempts) == ("failed", "cancelled", 1)
    assert calls == [abort]


@pytest.mark.slow
def test_the_workaround_searches_without_the_bar(purged, configs, mirrors, monkeypatch, capsys):
    """B20's transfer: the goal is solved with the bar held, the search runs with it and its halves hidden.

    Every try prints its settings and how it ended; no path in any of them ends with the straight path's verdict.
    """
    bar = "process/bars/B20"
    held = [bar, *(f"process/{half}" for half in purged.process.halves_of("bars/B20"))]
    real_ik, seen = tamp_route.solve_ik, {}

    def solve(mirror, robot, targets, **options):
        state = mirror.state.rigid_body_states[bar]
        seen["ik"] = (state.is_hidden, state.attached_to_link)
        return real_ik(mirror, robot, targets, **options)

    def search(_planner, start_state, _goal, **_settings):
        seen["search"] = [start_state.rigid_body_states[body].is_hidden for body in held]
        return None, {"failure_reason": "birrt_failed"}

    monkeypatch.setattr(tamp_route, "solve_ik", solve)
    monkeypatch.setattr(route_search, "plan_free_dual_arm", search)
    row, = run_check(purged, configs, ["B20_J"], only=["B20_J_transfer"], mirrors=mirrors, verbose=False,
                     log=lambda _line: None)
    assert seen["ik"] == (False, "left_ur_arm_tool0")
    assert len(seen["search"]) > 1 and all(seen["search"])
    assert row.status == "failed" and row.route.attempts == 3 and row.route.ik.joints is not None
    # ? Printed (`plan_movement`'s default log), which pytest keeps at the sys level: `Row.output` has it only outside.
    lines = capsys.readouterr().out.splitlines()
    assert any(line.endswith("try 1/3: max_time 120 s, max_iterations 50, joint_resolution 0.1 rad") for line in lines)
    assert len([line for line in lines if "no path in" in line and "(tamp: birrt_failed)" in line]) == 3
    verdict = "start, goal and the straight path between them are clear: the search found no way in 3×120 s"
    assert row.reason.endswith(f"(3 tries); {verdict}"), row.reason
    assert lines[-3:] == [f"B20_J_transfer: {line}" for line in ("start clear", "goal clear", verdict)]


@pytest.mark.slow
def test_an_approach_written_on_another_branch_still_ends_next_to_its_grasp(purged, configs, mirrors):
    """Rhino may write the approach on another IK branch than the grasp: the goal is still the one next to the grasp."""
    alice = robot_id(f"a200-{ALICE}")
    mirror = mirrors.setdefault(alice, CompasFabMirror(alice))
    hold, approach = movement(purged, "B21_H_approach")
    held = movement(purged, "B21_H_close")[1].start.robots["robots/alice"].joints
    names, urdf = arm_joint_names("ur_arm"), robot_config(ALICE).model.urdf
    target, = approach.target.link_poses.values()
    base = design_scene(purged, "B21_H_approach").robots[alice].base
    # * The branch farthest from the grasp, as the approach's joints (B21_H in 261117_2ModulesDemo_order_bracing).
    far = branches(urdf, base, "ur_arm", fitting_solver(urdf, "ur_arm"), target, [held[name] for name in names])[-1]
    own = approach.target.robots["robots/alice"]
    written = replace(approach, target=replace(approach.target, robots={
        **approach.target.robots, "robots/alice": replace(own, joints=dict(zip(names, far.tolist())))}))
    changed = loaded_process(replace(purged.process, actions={
        **purged.process.actions, hold.id: replace(hold, movements=(written, *hold.movements[1:]))}))
    check = check_goal(mirror, changed, step(changed, "B21_H_approach"), design_scene(changed, "B21_H_approach"),
                       configs, log=lambda _line: None)
    assert check.ok, check.reason
    assert max(abs(check.goal_joints[name] - held[name]) for name in names) < math.radians(30)


@pytest.mark.slow
def test_check_goal_of_a_support_approach(purged, configs, mirrors):
    """Alice's approach: her goal by her own ssik solver at her base, reaching the target pose, nothing planned."""
    alice = robot_id(f"a200-{ALICE}")
    mirror = mirrors.setdefault(alice, CompasFabMirror(alice))
    check = check_goal(mirror, purged, step(purged, "B21_H_approach"), design_scene(purged, "B21_H_approach"), configs,
                       log=lambda _line: None)
    assert check.ok and check.routine is Routine.SUPPORT_APPROACH and check.acting == alice, check.reason
    assert check.ik.solvers == ("alice",) and check.ik.backend == "ssik"
    assert check.goal_joints == check.ik.joints and set(check.authored) == set(check.goal_joints)
    target, = movement(purged, "B21_H_approach")[1].target.link_poses.values()
    reached = link_pose(robot_config(ALICE).model.urdf, check.base, check.goal_joints, "ur_arm_tool0")
    assert pose_error(reached, target)[0] <= POSE_TOL[0] and pose_error(reached, target)[1] <= POSE_TOL[1]


@pytest.mark.slow
def test_check_goal_takes_the_ik_solution_asked_for(purged, configs, mirrors):
    """Alice's approach with ik_skip 1: the second nearest solution, another one than the first, reaching the target."""
    alice = robot_id(f"a200-{ALICE}")
    mirror = mirrors.setdefault(alice, CompasFabMirror(alice))
    asked = step(purged, "B21_H_approach"), design_scene(purged, "B21_H_approach")
    first, second = (check_goal(mirror, purged, *asked, configs, log=lambda _line: None, ik_skip=skip)
                     for skip in (0, 1))
    assert first.ok and second.ok and second.ik.rank > first.ik.rank, second.reason
    assert second.goal_joints != first.goal_joints
    target, = movement(purged, "B21_H_approach")[1].target.link_poses.values()
    reached = link_pose(robot_config(ALICE).model.urdf, second.base, second.goal_joints, "ur_arm_tool0")
    assert pose_error(reached, target)[0] <= POSE_TOL[0] and pose_error(reached, target)[1] <= POSE_TOL[1]


@pytest.mark.slow
def test_a_support_goal_outside_the_urdf_limits_is_refused(purged, configs):
    """Alice's approach to given joints with the pan past its limit: refused before any search, naming the joint."""
    alice = robot_id(f"a200-{ALICE}")
    mirror = CompasFabMirror(alice)
    snapshot = design_scene(purged, "B21_H_approach")
    goal = {**snapshot.robots[alice].joints, "ur_arm_shoulder_pan_joint": 7.0}
    try:
        route = plan_movement(mirror, purged, step(purged, "B21_H_approach"), snapshot, configs, goal_joints=goal,
                              log=lambda _line: None)
    finally:
        mirror.close()
    assert route.result.status == "failed" and route.attempts == 0, route.result.reason
    assert "outside the URDF limits: goal ur_arm_shoulder_pan_joint=+7.000" in route.result.reason
