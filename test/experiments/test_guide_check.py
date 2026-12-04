"""Tests for experiments.guide_check with the planners replaced by fakes: the walk, the simulated world, the CLI."""

from __future__ import annotations

import json
from dataclasses import replace

import pytest
from planning_fixtures import ALICE, BELLE, CINDY, purged_process, robot_config

from husky_assembly_teleop.experiments import guide_check
from husky_assembly_teleop.experiments.assembly_plan_check import DATA, select_actions
from husky_assembly_teleop.experiments.guide_check import PARK_DRIVE, PARK_STOW, Walk, main, parser, run_check
from husky_assembly_teleop.experiments.guide_check_plans import Planned
from husky_assembly_teleop.plugins.assembly_guide.parts import DRIVE, PARK, base_arrived, schedule_parts
from husky_assembly_teleop.shared.assembly_planning.joints import arm_joint_names
from husky_assembly_teleop.shared.assembly_planning.steps import as_run
from husky_assembly_teleop.shared.movement_exec_contract import serial_of
from scaffolding_assembly_core.ids import robot_id

#: Parts of B20_J, as the guide labels them.
DRIVE_B20, TRANSFER, BY_HAND, INSERT = ("drive to B20_J's start", "B20_J_transfer: transfer, empty tools",
                                        "B20_J_place_bar: by hand", "B20_J_insert: insert")


class FakePlanners:
    """Planners that solve everything at once, but for the parts told to fail or to raise.

    A drive ends on its goal, a stow at the stow joints, a motion with every joint at the count of calls so far.
    """

    def __init__(self, fail=(), raises=()):
        """Fail the parts labelled in `fail`, raise for those in `raises`."""
        self.fail, self.raises = set(fail), set(raises)
        #: (what, the part's label, the scene given) per call.
        self.calls: list[tuple] = []
        self.closed = False

    def _answer(self, what: str, part, scene, **gave) -> Planned:
        """Keep the call; fail, raise or solve it."""
        self.calls.append((what, part.label, scene))
        if part.label in self.raises:
            raise RuntimeError("boom")
        if part.label in self.fail:
            return Planned("failed", planner="fake", reason="stand-in")
        return Planned("solved", planner="fake", tries=1, **gave)

    def stow(self, scene, part) -> Planned:
        """The arms at the part's stow joints."""
        return self._answer("stow", part, scene, joints={
            name: value for arm, goal in part.stow for name, value in zip(arm_joint_names(arm), goal)})

    def drive(self, scene, part, serial, goal) -> Planned:
        """The base on its goal."""
        return self._answer("drive", part, scene, base=tuple(goal))

    def motion(self, scene, part, serial) -> Planned:
        """Every joint of the robot at the count of calls."""
        count = float(len(self.calls) + 1)
        return self._answer("motion", part, scene, joints={name: count for name in scene.robots[robot_id(
            serial)].joints})

    def close(self) -> None:
        """Remember it."""
        self.closed = True


def quiet(_line: str) -> None:
    """No progress lines."""


@pytest.fixture(scope="module")
def purged():
    """The purged process."""
    return purged_process()


@pytest.fixture(scope="module")
def configs():
    """Alice, Belle and Cindy."""
    return tuple(robot_config(serial) for serial in (ALICE, BELLE, CINDY))


@pytest.mark.parametrize("park", [True, False])
def test_the_walk_is_the_guides_schedule(purged, configs, park):
    """The parts walked are `schedule_parts` of the actions, in order, each with at least one row."""
    actions = select_actions(purged, "7")
    fake = FakePlanners()
    rows = run_check(purged, configs, actions, park=park, planners=fake, log=quiet)
    parts = [part for part in schedule_parts(purged, configs, True, park) if part.action in actions]
    assert list(dict.fromkeys((row.index, row.label) for row in rows)) == [
        (index, part.label) for index, part in enumerate(parts)]
    assert not any(row.status == "failed" for row in rows)
    assert any(row.kind == PARK for row in rows) == park, "parked robots with stowed arms have nothing to do"
    assert not fake.closed, "planners given are the caller's to close"


def test_a_failed_part_does_not_stop_the_walk(purged, configs):
    """After a failed transfer the walk goes on from its authored end, saying so up to the robot's next solved move."""
    fake = FakePlanners(fail={TRANSFER})
    rows = run_check(purged, configs, ["B20_J", "B20_R", "B21_J"], park=False, planners=fake, log=quiet)
    by = {row.label: row for row in rows}
    assert by[TRANSFER].status == "failed" and by[TRANSFER].reason == "stand-in"
    assert rows[-1].label == "mark B21_J done"
    note = f"after {TRANSFER} failed (arms put on its authored end)"
    assert note not in by[DRIVE_B20].note and note not in by[TRANSFER].note
    assert note in by[BY_HAND].note and note in by[INSERT].note and by[INSERT].status == "solved"
    assert not any(note in row.note for row in rows[rows.index(by[INSERT]) + 1:])
    # * The insert starts where the export has the transfer end (as shown with the workaround).
    robot = purged.process.actions["B20_J"].robot
    shown = next(each for each in as_run(purged.process, True).actions["B20_J"].movements
                 if each.id == "B20_J_transfer")
    authored = shown.target.joints.get(robot)
    scene = next(scene for _what, label, scene in fake.calls if label == INSERT)
    joints = scene.robots[robot_id(serial_of(purged, "B20_J", configs))].joints
    assert authored and all(joints[name] == value for name, value in authored.items())


def test_a_failed_drive_leaves_the_base_on_its_goal(purged, configs):
    """After a failed drive the next part plans from the drive's goal, and says so."""
    fake = FakePlanners(fail={DRIVE_B20})
    rows = run_check(purged, configs, ["B20_J"], park=False, planners=fake, log=quiet)
    drive = next(part for part in schedule_parts(purged, configs, True) if part.label == DRIVE_B20)
    scene = next(scene for _what, label, scene in fake.calls if label == TRANSFER)
    assert base_arrived(scene.robots[robot_id(serial_of(purged, "B20_J", configs))].base, drive.base)
    by = {row.label: row for row in rows}
    assert by[DRIVE_B20].status == "failed" and f"after {DRIVE_B20} failed (base put on its goal)" in by[TRANSFER].note
    assert rows[-1].label == "mark B20_J done"


def test_a_planner_that_raises_gives_a_failed_row(purged, configs):
    """An exception inside a part is that part's failure, with its text; the walk goes on."""
    rows = run_check(purged, configs, ["B20_J"], park=False, planners=FakePlanners(raises={TRANSFER}), log=quiet)
    by = {row.label: row for row in rows}
    assert by[TRANSFER].status == "failed" and by[TRANSFER].reason == repr(RuntimeError("boom"))
    assert by[INSERT].status == "solved" and rows[-1].label == "mark B20_J done"


def test_a_drive_whose_base_stands_at_its_goal_is_skipped(purged, configs):
    """A robot parked where its action starts drives nowhere: a skipped row, no planning call."""
    drive = next(part for part in schedule_parts(purged, configs, True) if part.label == DRIVE_B20)
    serial = serial_of(purged, "B20_J", configs)
    there = tuple(replace(config, park_pose=drive.base) if config.serial == serial else config for config in configs)
    fake = FakePlanners()
    rows = run_check(purged, there, ["B20_J"], park=False, planners=fake, log=quiet)
    assert (rows[0].label, rows[0].status, rows[0].reason) == (DRIVE_B20, "skipped", "stands at its goal already")
    assert not any(what == "drive" for what, _label, _scene in fake.calls)


def test_a_park_stows_only_arms_that_are_out(purged, configs):
    """A robot parked with stowed arms has nothing to do; with its arms out it plans the stow, and no drive."""
    fake = FakePlanners()
    walk = Walk(purged, configs, fake)
    part = next(part for part in schedule_parts(purged, configs, True, True) if part.kind == PARK)
    assert part.stow, "the park's robot has stow joints"
    stowed = dict(walk.world.joints[part.robot])
    assert [(row.kind, row.status, row.reason) for row in walk.rows(0, part)] == [(PARK, "skipped", "nothing to do")]
    assert not fake.calls
    walk.world.joints[part.robot] = {name: value + 0.5 for name, value in stowed.items()}
    assert [(row.kind, row.status) for row in walk.rows(0, part)] == [(PARK_STOW, "solved")]
    assert [what for what, _label, _scene in fake.calls] == ["stow"]
    assert walk.world.joints[part.robot] == pytest.approx(stowed)


def test_offsets_are_the_same_for_any_subset_of_actions(purged, configs):
    """A drive's offset comes from the seed, the robot and the goal alone; without --perturb-base there is none."""
    def offsets(actions, perturb) -> dict:
        rows = run_check(purged, configs, actions, perturb=perturb, seed=3, planners=FakePlanners(), log=quiet)
        return {(row.label, row.kind): row.offset for row in rows if row.kind in (DRIVE, PARK_DRIVE)
                and row.status == "solved"}

    full, some = offsets(select_actions(purged, "7"), (0.02, 2.0)), offsets(["B20_J", "B21_J"], (0.02, 2.0))
    common = full.keys() & some.keys()
    assert (DRIVE_B20, DRIVE) in common
    assert all(full[key] == some[key] for key in common)
    assert all(any(offset) and abs(offset[0]) <= 0.02 and abs(offset[1]) <= 0.02 for offset in full.values())
    plain = offsets(["B20_J"], None)
    assert plain and not any(any(offset) for offset in plain.values())


def test_command_line_defaults():
    """By default: the whole schedule, parking, the workaround and the arm planner on, no offsets, seed 0, no output."""
    options = parser().parse_args(["/some/process"])
    assert (options.actions, options.park, options.workaround, options.arm_planner) == ("all", "on", "on", "on")
    assert (options.perturb_base, options.seed, options.out, options.verbose) == (None, 0, None, False)
    assert options.data == DATA


def test_bad_input_exits_2(purged, monkeypatch, capsys):
    """An unknown action, a malformed offset or an --out inside the process folder: exit code 2, nothing planned."""
    made = []
    monkeypatch.setattr(guide_check, "Planners", lambda *_args, **_options: made.append(1) or FakePlanners())
    folder = str(purged.source)
    assert main([folder, "--actions", "B99_J"]) == 2
    assert main([folder, "--actions", "B20_J", "--perturb-base", "0.02"]) == 2
    assert main([folder, "--actions", "B20_J", "--out", str(purged.source / "out")]) == 2
    assert main([folder, "--actions", "B20_J", "--out", folder]) == 2
    assert not made and "bad input" in capsys.readouterr().err


def test_main_writes_one_record_per_row_and_exits_1_on_a_failure(purged, configs, monkeypatch, tmp_path, capsys):
    """With --out: results.json, a record per row and the settings; log.txt; times.png. A failure exits 1."""
    monkeypatch.setattr(guide_check, "Planners", lambda *_args, **_options: FakePlanners(fail={TRANSFER}))
    out = tmp_path / "out"
    arguments = [str(purged.source), "--actions", "B20_J", "--park", "off", "--verbose"]
    assert main([*arguments, "--out", str(out)]) == 1
    rows = run_check(purged, configs, ["B20_J"], park=False, planners=FakePlanners(fail={TRANSFER}), log=quiet)
    results = json.loads((out / "results.json").read_text(encoding="utf-8"))
    assert [(record["label"], record["kind"], record["status"]) for record in results["rows"]] == [
        (row.label, row.kind, row.status) for row in rows]
    assert results["settings"]["seed"] == 0 and results["settings"]["actions"] == ["B20_J"]
    log = (out / "log.txt").read_text(encoding="utf-8")
    assert (out / "times.png").stat().st_size > 0
    printed = capsys.readouterr()
    assert TRANSFER in log and TRANSFER in printed.err and f"FAILED {TRANSFER}" in printed.out
    monkeypatch.setattr(guide_check, "Planners", lambda *_args, **_options: FakePlanners())
    assert main(arguments) == 0
