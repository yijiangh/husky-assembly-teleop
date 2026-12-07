"""The wiggle's panel: Start asks first and runs on its second press, the result shows below, Record saves the run."""

from __future__ import annotations

import asyncio
import json
import math

from repo_paths import DATA
from husky_assembly_teleop.colors import WARN, rgb
from husky_assembly_teleop.config import robot_config_from_serial
from husky_assembly_teleop.plugins import base_wiggle as panel_module
from husky_assembly_teleop.plugins.base_wiggle import BaseWigglePlugin
from husky_assembly_teleop.shared.base_wiggle.run import EXPERIMENT, RECORDING_FOLDER, WiggleRun, sweep_problem
from husky_assembly_teleop.shared.base_wiggle.wiggle import WiggleSettings, estimate
from husky_assembly_teleop.shared.recordings.runs import load_recording
from scaffolding_assembly_core.geometry import Pose, box_geometry
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.robot import RobotObject
from scaffolding_assembly_core.scene import Body, Scene

SERIAL = "a200-0806"


def open_panel(lab, tmp_path, monkeypatch, sweep: str = ""):
    """The plugin set up on a Drive in `tmp_path` with base_exp's recordings folder; the sweep check answers `sweep`."""
    (tmp_path / RECORDING_FOLDER).mkdir(parents=True)
    lab.ctx.config.drive_root = tmp_path
    monkeypatch.setattr(panel_module, "sweep_problem", lambda *_args: sweep)
    plugin = BaseWigglePlugin()
    plugin.setup(lab.ctx)
    start = next(widget for widget in lab.ctx.gui.of_kind("button") if widget.label == "Start")
    return plugin, start


def press_twice(lab, plugin, start, during=None) -> None:
    """Press Start, check it only asked, press it again and wait for the run; `during()` runs once it drives."""
    async def scenario():
        begun = lab.ctx.t
        start.callback()
        assert plugin._task is None and plugin._note.startswith("Press Start again")
        plugin.draw(lab.ctx)
        assert start.label == "Start?" and start.color == rgb(WARN)
        await lab.ctx.sleep(0.5)
        start.callback()
        waiting = during
        while not plugin._task.done():
            if waiting is not None and lab.ctx.t > begun + 3.0:
                waiting()
                waiting = None
            await asyncio.sleep(0)

    asyncio.run(scenario())


def saved(tmp_path) -> list:
    """The run folders saved."""
    folder = tmp_path / RECORDING_FOLDER / EXPERIMENT
    return sorted(folder.iterdir()) if folder.is_dir() else []


def test_second_press_runs_shows_the_result_below_and_saves_it(wiggle_lab, tmp_path, monkeypatch):
    """Done: the outcome and turning centre below the button; experiment.json and the recording on the Drive."""
    lab = wiggle_lab(centre=-0.05)
    plugin, start = open_panel(lab, tmp_path, monkeypatch)
    press_twice(lab, plugin, start)
    plugin.draw(lab.ctx)
    widgets = lab.ctx.gui.widgets
    assert widgets.index(plugin._details) > widgets.index(start), "the result goes below the button"
    assert "done →" in plugin._details.content and "turning centre -5.0 cm" in plugin._details.content
    assert start.label == "Start" and plugin._note == ""
    [folder] = saved(tmp_path)
    description = json.loads((folder / "experiment.json").read_text())
    assert description["robot"] == SERIAL and description["started"] and description["environment"] == "real"
    assert description["settings"]["angle"] == math.radians(45.0) and description["outcome"] == "done"
    assert description["arm_joints"]["right_ur_arm"]["right_ur_arm_shoulder_pan_joint"] == 1.52
    assert abs(description["estimate"]["turning_centre"] + 0.05) < 0.005
    recording = load_recording(folder)
    assert len(recording["mocap.floor_pose"]) > 100 and recording["twist.command"][-1].tolist() == [0.0, 0.0]


def test_record_off_saves_nothing(wiggle_lab, tmp_path, monkeypatch):
    """With Record unticked a run is shown but not saved."""
    lab = wiggle_lab()
    plugin, start = open_panel(lab, tmp_path, monkeypatch)
    plugin._record.value = False
    press_twice(lab, plugin, start)
    assert plugin._run.outcome == "done" and saved(tmp_path) == []


def test_stop_while_running_stops_and_keeps_the_record(wiggle_lab, tmp_path, monkeypatch):
    """The button reads Stop while it runs; pressing it stops the robot with a zero twist, and the run is saved."""
    lab = wiggle_lab()
    plugin, start = open_panel(lab, tmp_path, monkeypatch)

    def stop():
        plugin.draw(lab.ctx)
        assert start.label == "Stop"
        start.callback()

    press_twice(lab, plugin, start, during=stop)
    assert plugin._run.outcome.startswith("stopped →") and len(saved(tmp_path)) == 1
    assert lab.base._cmd_vel.sent[-1].angular.z == 0.0


def test_a_turn_that_comes_too_close_sends_nothing(wiggle_lab, tmp_path, monkeypatch):
    """The sweep check's problem: "not sent", no twist, nothing saved."""
    lab = wiggle_lab()
    plugin, start = open_panel(lab, tmp_path, monkeypatch, sweep="the turn comes within 15 cm of wall")
    press_twice(lab, plugin, start)
    assert plugin._run.outcome == "not sent: the turn comes within 15 cm of wall"
    assert lab.base._cmd_vel.sent == [] and saved(tmp_path) == []


def test_without_the_recordings_folder_record_is_off(wiggle_lab, tmp_path):
    """No data_experiment/base_exp on the Drive: Record off and disabled, saying why; no folder made."""
    lab = wiggle_lab(drive_root=tmp_path)
    plugin = BaseWigglePlugin()
    plugin.setup(lab.ctx)
    assert not plugin._record.value and plugin._record.disabled and "missing" in plugin._record.options["hint"]
    assert list(tmp_path.iterdir()) == []


def test_an_estimate_without_turning_saves_as_null(tmp_path):
    """An estimate's NaN values are written as null, so the file is plain JSON."""
    run = WiggleRun(SERIAL, WiggleSettings(), outcome="done", estimate=estimate([], [], [], []))
    text = json.dumps(run.description(), allow_nan=False)
    assert json.loads(text)["estimate"]["turning_centre"] is None


def test_the_sweep_sees_what_the_turn_comes_near():
    """A wall clear of Cindy standing is not clear of her turning; open space is; a robot not in the scene is not."""
    cindy = robot_config_from_serial("0806", DATA)
    robot = RobotObject(robot_id(cindy.serial), cindy.model, Pose(), {})
    wall = Body("obstacles/boxes/wall", box_geometry((0.2, 4.0, 1.0)), Pose((1.0, 0.0, 0.5)), label="wall")
    near = Scene(bodies={wall.id: wall}, world_poses={wall.id: wall.placement}, robots={robot.id: robot})
    assert sweep_problem(near, cindy.serial, WiggleSettings(angle=1e-3)) == ""
    assert sweep_problem(near, cindy.serial, WiggleSettings()) == "the turn comes within 15 cm of wall"
    assert sweep_problem(Scene(robots={robot.id: robot}), cindy.serial, WiggleSettings()) == ""
    assert sweep_problem(Scene(), cindy.serial, WiggleSettings()) == f"{cindy.serial} is not in the scene"
