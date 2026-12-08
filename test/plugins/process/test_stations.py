"""An action's own loading station: kept from a live robot in the lab frame, not moved with the build, Reset station."""

from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace

import pytest
from process_fixtures import build_process
from robot_lab import RobotLab

from husky_assembly_teleop.plugins.process import plugin as process_plugin
from husky_assembly_teleop.plugins.process.loading import load_process
from husky_assembly_teleop.plugins.process.plugin import ProcessPlugin
from husky_assembly_teleop.shared.process_contract import station_problem, station_text
from scaffolding_assembly_core.geometry import Pose
from scaffolding_assembly_core.process import write

ACTION, OTHER = "B1_J_joint", "B2_J_joint"
CINDY = "a200-0806"
STATION = (2.45, -3.4, math.radians(165.0))


def _yawed(x: float, y: float, yaw: float) -> Pose:
    """A floor pose."""
    return Pose((x, y, 0.0), (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)))


@pytest.fixture
def small(tmp_path):
    """The small synthetic process, written and loaded as the monitor loads it."""
    write(build_process(tmp_path), tmp_path / "process")
    return load_process(tmp_path / "process", tmp_path)


@pytest.fixture
def lab_plugin(small):
    """The process plugin with the small process loaded, in a lab of live robots; Cindy stands at STATION."""
    lab = RobotLab()
    lab.ctx.config.process_directory = None
    lab.ctx.kinematics = SimpleNamespace(base_pose=lambda serial: lab.bases[serial])
    plugin = ProcessPlugin()
    plugin.setup(lab.ctx)
    plugin._take(small)
    lab.bases[CINDY] = _yawed(*STATION)
    lab.tick(lab.ctx.t)
    return lab, plugin


def _select(plugin, action_id: str) -> None:
    """Select an action's first movement, as the guide's shown part does."""
    plugin.request_select(next(index for index, (action, _movement) in enumerate(plugin._movements)
                               if action.id == action_id))


def test_a_station_reads_for_people_and_must_be_a_pose_in_the_lab():
    """Metres for x and y, degrees for the yaw; out of the lab, a yaw past ±π or not a number says what it must be."""
    assert station_text(STATION) == "(2.45, -3.40, 165°)" and station_problem(STATION) == ""
    for wrong in ((500.0, 0.0, 0.0), (0.0, 0.0, 7.0), (math.nan, 0.0, 0.0)):
        assert station_problem(wrong).startswith("must be within 100 m of the lab's origin")


def test_save_station_keeps_the_live_base_in_the_lab_frame_and_writes_no_file(lab_plugin, small):
    """Where the robot stands becomes that action's station only; the build moved, it stays; no base offset."""
    lab, plugin = lab_plugin
    before = sorted(Path(small.folder).rglob("*"))
    said, record = plugin.request_save_station(ACTION, CINDY)
    assert said == "0806's base kept as B1_J_joint's loading station: (2.45, -3.40, 165°); the run keeps it"
    assert record["station"] == pytest.approx(list(STATION)) and record["serial"] == CINDY
    assert record["base"][:2] == pytest.approx(STATION[:2]) and record["joints"]
    assert set(plugin.stations) == {ACTION} and plugin.stations[ACTION] == pytest.approx(STATION)
    assert plugin.base_offsets == {}
    plugin.request_placement(Pose((1.0, 2.0, 0.0)))
    assert plugin.stations[ACTION] == pytest.approx(STATION), "an absolute pose: the placement does not move it"
    assert sorted(Path(small.folder).rglob("*")) == before


def test_save_station_refuses_what_it_cannot_keep(lab_plugin, monkeypatch):
    """No such action, a robot not live or a step running: nothing is kept, and it says why."""
    lab, plugin = lab_plugin
    assert plugin.request_save_station("X", CINDY) == ("not saved: X is not in the process", {})
    lab.ctx.t += 30.0
    said, record = plugin.request_save_station(ACTION, CINDY)
    assert said.startswith("not saved: ") and record == {}, "Cindy's state is 30 s old"
    lab.tick(lab.ctx.t)
    monkeypatch.setattr(process_plugin, "step_running", lambda _robots: "0806 is leased by movement_exec")
    assert plugin.request_save_station(ACTION, CINDY)[0] == "not saved: 0806 is leased by movement_exec"
    plugin.request_stations({ACTION: STATION})
    assert plugin.stations == {} and "loading stations not applied" in lab.ctx.lines("warn")[-1]
    assert plugin.request_reset_station(ACTION) == "not reset: B1_J_joint has no loading station of its own"


def test_reset_station_takes_a_second_press_and_leaves_the_base_offset(lab_plugin):
    """Reset station asks first; then the selected action loads at the lab's again. Reset base never touches it."""
    lab, plugin = lab_plugin
    plugin.request_stations({ACTION: STATION, OTHER: (1.0, 0.0, 0.0)})
    plugin.request_base_offsets({ACTION: (69.0, -6.0, -0.4)})
    _select(plugin, ACTION)
    plugin._draw_base(lab.ctx, plugin.selected)
    assert "station (2.45, -3.40, 165°)" in plugin._base_status.content
    assert "1 other station" in plugin._base_status.content
    plugin.reset_base(lab.ctx)
    lab.ctx.t += 1.0
    plugin.reset_base(lab.ctx)
    assert plugin.base_offsets == {} and set(plugin.stations) == {ACTION, OTHER}, "Reset base: the offset only"
    plugin.request_base_offsets({ACTION: (69.0, -6.0, -0.4)})
    lab.ctx.t += 10.0
    plugin.reset_station(lab.ctx)
    plugin._draw_base(lab.ctx, plugin.selected)
    assert ACTION in plugin.stations and plugin._reset_station.label == "Reset station?"
    lab.ctx.t += 1.0
    plugin.reset_station(lab.ctx)
    assert plugin.stations == {OTHER: (1.0, 0.0, 0.0)} and plugin.base_offsets == {ACTION: (69.0, -6.0, -0.4)}
    assert plugin._base_said == "B1_J_joint: the lab file's loading station again"
    # * Nothing to reset: said at once, no second press asked.
    lab.ctx.t += 10.0
    plugin.reset_station(lab.ctx)
    assert plugin._base_said == "not reset: B1_J_joint has no loading station of its own"


def test_another_process_starts_without_stations(lab_plugin, small):
    """A station belongs to the loaded process's action: loading a process drops them all."""
    _lab, plugin = lab_plugin
    plugin.request_stations({ACTION: STATION})
    plugin._take(small)
    assert plugin.stations == {}
