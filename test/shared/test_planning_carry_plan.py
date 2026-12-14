"""Tests for shared.assembly_planning.carry_plan: a saved carry read, and planned again by a stand-in for tamp."""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

import pytest
from scipy.spatial.transform import Rotation
from planning_fixtures import purged_process

from husky_assembly_teleop.shared.assembly_planning import carry_plan
from husky_assembly_teleop.shared.assembly_planning.carry_plan import (
    ANY_CLASS, CARRY_FILE, CARRY_FORMAT, ROADMAP_FILE, STARTS_FILE, CarryReplan, SavedCarry, read_carry, station_in)
from husky_assembly_teleop.shared.assembly_planning.route_search import Refused
from scaffolding_assembly_core.geometry import Pose, invert
from scaffolding_assembly_core.process.solutions import solved_against

NAMES = [f"joint_{index}" for index in range(12)]
ROWS = [[0.1 * index] * 12 for index in range(3)]


@pytest.fixture(scope="module")
def purged():
    """The purged process."""
    return purged_process()


def write_carry(purged, root, action_id: str = "B20_J", **changes) -> None:
    """A carry file for an action's bar under `root`, as tamp writes it; `changes` replace its entries."""
    against = solved_against(purged.process, action_id)
    carry = {"format": CARRY_FORMAT, "action": action_id, "joint_names": NAMES, "path": ROWS,
             "station": [3.0, 0.5, 270.0], "base": [1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 1.0],
             "solved_against": {"process": against.process, "action": against.action}, **changes}
    folder = root / "prm" / f"{purged.process.folder.name}__{action_id.split('_')[0]}"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / CARRY_FILE).write_text(json.dumps(carry))


def test_a_saved_carry_gives_the_loading_posture_the_end_and_the_station(purged, tmp_path):
    """Read back: the first row is the loading posture, the last the end, the station in metres and radians."""
    write_carry(purged, tmp_path)
    carry = read_carry(str(tmp_path), purged.process, "B20_J")
    assert carry.start == dict(zip(NAMES, ROWS[0])) and carry.end == dict(zip(NAMES, ROWS[-1]))
    assert carry.station == pytest.approx((3.0, 0.5, math.radians(270.0))) and len(carry.rows) == 3
    assert carry.base == (1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    write_carry(purged, tmp_path, station=None)
    assert read_carry(str(tmp_path), purged.process, "B20_J").station is None


def test_a_station_moves_with_the_builds_placement_and_back_by_its_inverse():
    """The build 1 m along x, lifted and a quarter turn on: a station moves in the plane, yaw included."""
    placement = Pose((1.0, 0.0, 0.2), tuple(Rotation.from_euler("z", math.pi / 2).as_quat()))
    assert station_in(placement, (0.5, -2.0, -math.pi / 2)) == pytest.approx((3.0, 0.5, 0.0))
    assert station_in(invert(placement), (3.0, 0.5, 0.0)) == pytest.approx((0.5, -2.0, -math.pi / 2))
    assert station_in(Pose(), (3.0, 0.5, 1.0)) == pytest.approx((3.0, 0.5, 1.0))


def test_a_carry_turns_by_whole_turns_to_start_nearest_the_arms_where_its_ends_stay_within_limits():
    """A wrist 247° the long way turns a whole turn back, its whole path with it.

    One whose end would then pass its limit keeps its turn, as does every joint already nearest.
    """
    turn = 2 * math.pi
    carry = SavedCarry(Path("carry.json"), ("wrist", "other", "tight"),
                       ((-2.73, 0.1, -2.73), (-2.4, 0.2, -2.0), (-2.36, 0.3, 3.0)), None, (0.0,) * 7)
    near = carry.near({"wrist": 1.58, "other": 0.0, "tight": 1.58}, (-4.19,) * 3, (4.19,) * 3)
    assert near.start["wrist"] == pytest.approx(-2.73 + turn) and near.end["wrist"] == pytest.approx(-2.36 + turn)
    assert near.rows[1][0] == pytest.approx(-2.4 + turn), "the path between turns with them"
    assert near.start["other"] == 0.1 and near.start["tight"] == -2.73, "its end would be 9.28 rad: past 4.19"
    assert carry.near(carry.start, (-4.19,) * 3, (4.19,) * 3) == carry


def test_a_carry_planned_on_a_turn_outside_the_limits_comes_onto_one_within_them():
    """A shoulder lift planned outside the monitor's lift range turns a whole turn back into it.

    B49's carry has it at 158° to 204°: the URDF allows that, the lift range does not, and the arms stand nearer the
    planned turn. A joint no turn fits stays as planned.
    """
    turn = 2 * math.pi
    lift, far = (math.radians(158.4), math.radians(203.6)), (1.0, 7.0)
    carry = SavedCarry(Path("carry.json"), ("lift", "far"), ((lift[0], far[0]), (lift[1], far[1])), None, (0.0,) * 7)
    limits = ((math.radians(-270.0), -4.19), (math.radians(90.0), 4.19))
    near = carry.near({"lift": math.radians(-5.0), "far": 0.0}, *limits)
    assert near.start["lift"] == pytest.approx(lift[0] - turn) and near.end["lift"] == pytest.approx(lift[1] - turn)
    assert near.start["far"] == 1.0 and near.end["far"] == 7.0, "1 to 7 rad spans more than the limits: no turn fits"
    assert near.near({"lift": math.radians(-5.0), "far": 0.0}, *limits) == near, "turned once, it stays"


def test_a_carry_keeps_its_turn_when_a_row_between_would_pass_a_limit_on_the_nearer_one():
    """B56's right wrist_1 runs 0.96 to 3.92 rad between ends near 2.3: a turn down, the middle would be at -5.33.

    The arms stand nearer the lower turn, and both ends fit there; the rows between do not, so the carry stays.
    """
    turn = 2 * math.pi
    carry = SavedCarry(Path("carry.json"), ("wrist",), ((2.317,), (0.955,), (3.922,), (2.6,)), None, (0.0,) * 7)
    assert carry.near({"wrist": -3.70}, (-4.1888,), (4.1888,)) == carry
    low = SavedCarry(Path("carry.json"), ("wrist",), ((2.317,), (2.2,), (3.5,), (2.6,)), None, (0.0,) * 7)
    assert low.near({"wrist": -3.70}, (-4.1888,), (4.1888,)).start["wrist"] == pytest.approx(2.317 - turn)


def test_a_missing_carry_is_refused_with_the_command_that_plans_it(purged, tmp_path):
    """No file: the refusal names the file and the planning command for that bar; no root: says so."""
    command = "no saved carry for B20 at .*carry.json: plan it with .*--bar B20 .*--save-carry"
    with pytest.raises(Refused, match=command):
        read_carry(str(tmp_path), purged.process, "B20_J")
    with pytest.raises(Refused, match="no roadmap root"):
        read_carry("", purged.process, "B20_J")


@pytest.mark.parametrize("changes, why", [
    ({"format": "other"}, "is not the saved carry of B20_J"),
    ({"action": "B21_J"}, "is not the saved carry of B20_J"),
    ({"path": []}, "is not the saved carry of B20_J"),
    ({"base": [1.0, 2.0]}, "is not the saved carry of B20_J"),
    ({"solved_against": {"process": "older", "action": "older"}}, "another export of the process"),
])
def test_a_carry_of_another_action_or_an_older_export_is_refused(purged, tmp_path, changes, why):
    """Another format or action, an empty path, or a process changed since: refused, never half used."""
    write_carry(purged, tmp_path, **changes)
    with pytest.raises(Refused, match=why):
        read_carry(str(tmp_path), purged.process, "B20_J")


#: Stands in for tamp's script: with class "back" it keeps the roadmap's carry (copied from `CARRY_FROM`) as the new one
#: with that class; with "vertical" it finds none, as tamp says it; with "horizontal" it runs until stopped.
SCRIPT = """
import json, pathlib, sys, time
args = sys.argv[1:]
root, bar, wanted = (args[args.index(name) + 1] for name in ("--prm-root", "--bar", "--cdfm-home-anchor"))
folder = pathlib.Path(root) / "prm" / f"{pathlib.Path(args[0]).name}__{bar}"
assert (folder / "roadmap.json.gz").is_file() and not (folder / "carry.json").exists()
print("[plan] roadmap backend:", folder, flush=True)
if wanted == "horizontal":
    time.sleep(60)
if wanted == "vertical":
    print("[plan] M1 FAILED: prm_no_start_of_class (after 1.0 s)")
    sys.exit(2)
carry = json.loads(pathlib.Path("CARRY_FROM").read_text())
carry["loading_class"] = wanted
(folder / "carry.json").write_text(json.dumps(carry))
print("[save] the roadmap's carry ->", folder / "carry.json")
"""
STATION = (-1.3, -1.9, math.pi)


def replan(purged, tmp_path, loading_class: str) -> CarryReplan:
    """B20's carry planned again by the stand-in script, on a roadmap root holding its roadmap and a saved carry."""
    root = tmp_path / "root"
    write_carry(purged, root, loading_class="horizontal")
    folder = root / "prm" / f"{purged.process.folder.name}__B20"
    (folder / ROADMAP_FILE).write_bytes(b"roadmap")
    script = tmp_path / "scripts" / "plan.py"
    script.parent.mkdir(exist_ok=True)
    script.write_text(SCRIPT.replace("CARRY_FROM", str(folder / CARRY_FILE)))
    return CarryReplan(str(root), purged.process, "B20_J", STATION, loading_class, workers=2,
                       work_root=tmp_path / "work", script=script, planner="prm")


def ended(job: CarryReplan) -> int:
    """The job's exit code, waited for."""
    until = time.monotonic() + 30.0
    while job.poll() is None and time.monotonic() < until:
        time.sleep(0.02)
    return job.poll()


@pytest.mark.slow
def test_a_carry_planned_again_replaces_the_saved_one_only_once_found(purged, tmp_path):
    """The script works on a copy of the roadmap; its carry is kept beside the roadmap by `adopt`, a failure is not."""
    job = replan(purged, tmp_path, "back")
    assert "--station -1.3000 -1.9000 180.00" in " ".join(job.command) and "--save-carry" in job.command
    assert job.poll() is None and not job.running, "not started yet"
    job.start()
    assert ended(job) == 0
    assert read_carry(str(tmp_path / "root"), purged.process, "B20_J").loading_class == "horizontal", "not yet"
    assert job.adopt().loading_class == "back"
    assert read_carry(str(tmp_path / "root"), purged.process, "B20_J").loading_class == "back"
    assert "[save] the roadmap's carry" in job.log_file.read_text() and job.last.startswith("[save]")

    failed = replan(purged, tmp_path, "vertical")
    failed.start()
    assert ended(failed) == 2
    with pytest.raises(Refused, match=r"no loading pose of this class .*\(prm_no_start_of_class\); log: "):
        failed.adopt()
    assert read_carry(str(tmp_path / "root"), purged.process, "B20_J").loading_class == "horizontal"


@pytest.mark.slow
def test_a_carry_being_planned_can_be_stopped_and_keeps_nothing(purged, tmp_path):
    """Stop ends the script; nothing is adopted. A bar without a roadmap, or an unknown class, is refused at once."""
    job = replan(purged, tmp_path, "horizontal")
    job.start()
    assert job.running
    job.stop()
    assert ended(job) is not None and not job.running
    with pytest.raises(Refused, match="stopped"):
        job.adopt()
    with pytest.raises(Refused, match="no roadmap of B21 at "):
        CarryReplan(str(tmp_path / "root"), purged.process, "B21_J", STATION, ANY_CLASS, script=tmp_path,
                    planner="prm")
    with pytest.raises(Refused, match="no loading pose class 'sideways'"):
        CarryReplan(str(tmp_path / "root"), purged.process, "B20_J", STATION, "sideways", script=tmp_path)


#: Stands in for tamp's script with the BiRRT: it reads the starts file, needs no roadmap, and writes the carry found
#: (copied from `CARRY_FROM`) into --carry-dir; with "vertical" it finds none, as tamp says it.
BIRRT_SCRIPT = """
import json, pathlib, sys
args = sys.argv[1:]
starts, folder, wanted = (args[args.index(name) + 1] for name in ("--starts-file", "--carry-dir", "--cdfm-home-anchor"))
folder = pathlib.Path(folder)
assert pathlib.Path(starts).is_file() and not (folder / "roadmap.json.gz").exists()
if wanted == "vertical":
    print("[plan] M1 FAILED: carry_no_route (after 180.0 s)")
    sys.exit(2)
carry = json.loads(pathlib.Path("CARRY_FROM").read_text())
carry["loading_class"] = wanted
(folder / "carry.json").write_text(json.dumps(carry))
"""


@pytest.mark.slow
def test_the_birrt_plans_a_carry_without_a_roadmap_and_adopt_keeps_it_where_the_roadmap_would_be(purged, tmp_path):
    """No roadmap, only the starts file; the carry found goes to the bar's folder, made then; a failure is said."""
    root, work = tmp_path / "root", tmp_path / "work"
    with pytest.raises(Refused, match="no loading poses for the BiRRT at .*starts.json"):
        CarryReplan(str(root), purged.process, "B20_J", STATION, "back", script=tmp_path, planner="birrt")
    with pytest.raises(Refused, match="no carry planner 'rrt'"):
        CarryReplan(str(root), purged.process, "B20_J", STATION, "back", script=tmp_path, planner="rrt")
    (root / STARTS_FILE).parent.mkdir(parents=True)
    (root / STARTS_FILE).write_text("[]")
    write_carry(purged, tmp_path / "found")
    script = tmp_path / "scripts" / "plan.py"
    script.parent.mkdir()
    script.write_text(BIRRT_SCRIPT.replace("CARRY_FROM", str(next((tmp_path / "found").rglob(CARRY_FILE)))))
    job = CarryReplan(str(root), purged.process, "B20_J", STATION, "back", work_root=work, script=script,
                      planner="birrt")
    folder = f"{purged.process.folder.name}__B20"
    assert (f"--bar B20 --cdfm-backend birrt --starts-file {root / STARTS_FILE} --max-time 600 --seed 1 --carry-dir "
            f"{work / 'prm' / folder} --goal frames --cdfm-home-anchor back --station -1.3000 -1.9000 180.00 "
            "--save-carry") in " ".join(job.command) and "--prm-root" not in job.command
    job.start()
    assert ended(job) == 0
    assert job.adopt().loading_class == "back" and job.target == root / "prm" / folder / CARRY_FILE
    assert read_carry(str(root), purged.process, "B20_J").loading_class == "back"

    # * The base planner's settings go along; one that is None keeps tamp's default.
    with_settings = CarryReplan(str(root), purged.process, "B20_J", STATION, "back", work_root=work, script=script,
                                planner="birrt", drive={"x_icr": -0.0171, "x_icr_spread": 0.03, "lead": 0.5,
                                                        "margin": None})
    assert ("180.00 --drive-xicr -0.0171 --drive-xicr-spread 0.0300 --drive-lead 0.5000 --save-carry"
            in " ".join(with_settings.command))

    failed = CarryReplan(str(root), purged.process, "B20_J", STATION, "vertical", work_root=work, script=script,
                         planner="birrt")
    failed.start()
    assert ended(failed) == 2
    with pytest.raises(Refused, match=r"no path from a loading pose .* in the time \(carry_no_route\); log: "):
        failed.adopt()
    assert read_carry(str(root), purged.process, "B20_J").loading_class == "back"


def test_the_drive_in_goes_to_tamp_as_the_base_planner_plans_it(purged, tmp_path):
    """Every setting of `drive_settings` goes to tamp as its flag, the wiggle's too; one that is None is left out."""
    (tmp_path / STARTS_FILE).parent.mkdir(parents=True)
    (tmp_path / STARTS_FILE).write_text("[]")
    drive = {"margin": 0.1, "narrow_margin": 0.05, "lead": 0.5, "x_icr_spread": 0.05, "x_icr": -0.128, "y_icr": 0.02,
             "steering_efficiency": 1.1}

    def command(**changes) -> str:
        return " ".join(CarryReplan(str(tmp_path), purged.process, "B20_J", STATION, "back", work_root=tmp_path,
                                    script=tmp_path, planner="birrt", drive={**drive, **changes}).command)

    assert ("--drive-xicr -0.1280 --drive-xicr-spread 0.0500 --drive-lead 0.5000 --drive-margin 0.1000 "
            "--drive-narrow-margin 0.0500 --drive-yicr 0.0200 --drive-steering-efficiency 1.1000 --save-carry"
            in command())
    without = command(y_icr=None, steering_efficiency=None)
    assert "--drive-xicr -0.1280" in without and "--drive-yicr" not in without and "--drive-steering" not in without


def test_every_reason_tamps_carry_search_fails_with_has_its_words():
    """The BiRRT's reasons (`carry_search.failure`): how far the best class got, or how all found paths failed."""
    carry_search = pytest.importorskip("husky_assembly_tamp.motion_planner.carry_search")
    reasons = {*carry_search.OUTCOMES.values(), "carry_goal_unholdable", "carry_no_class", "carry_goals_refused",
               "carry_starts_refused", "carry_loading_not_reachable", "carry_post_failed"}
    assert reasons <= set(carry_plan.REPLAN_FAILURES)
    assert "cannot travel to" in carry_plan.REPLAN_FAILURES["carry_loading_not_reachable"]
