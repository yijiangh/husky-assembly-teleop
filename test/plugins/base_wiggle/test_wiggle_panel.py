"""The wiggle's panel: Start checks the turn and asks, runs on its second press, Record saves the run; the sweep."""

from __future__ import annotations

import asyncio
import json
import math
import threading
from dataclasses import replace
from types import SimpleNamespace

import pytest

from repo_paths import DATA
from husky_assembly_teleop.colors import WARN, rgb
from husky_assembly_teleop.config import robot_config_from_serial
from husky_assembly_teleop.plugins import base_wiggle as panel_module
from husky_assembly_teleop.plugins.base_wiggle import BaseWigglePlugin
from husky_assembly_teleop.shared.assembly_planning.joints import arm_joint_names
from husky_assembly_teleop.shared.base_wiggle.run import RECORDING_FOLDER, WiggleRun, arm_joints, sweep_problem
from husky_assembly_teleop.shared.base_wiggle_contract import BaseWiggleContract
from husky_assembly_teleop.shared.base_wiggle.wiggle import WiggleSettings, estimate
from husky_assembly_teleop.shared.recordings.runs import load_recording
from husky_assembly_teleop.world.kinematics import stow_joints
from scaffolding_assembly_core.geometry import Pose, box_geometry
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.robot import RobotObject
from scaffolding_assembly_core.scene import Attachment, Body, Scene

SERIAL = "a200-0806"
TOO_CLOSE = "the turn comes within 25 cm of wall"


def open_panel(lab, tmp_path, monkeypatch, *answers):
    """The plugin on a Drive in `tmp_path` with the wiggle's recordings folder; the sweep checks answer `answers`.

    Each answer is a sweep check's problem in turn ("" for clear), or a callable giving it; the last one repeats.
    """
    (tmp_path / RECORDING_FOLDER).mkdir(parents=True)
    lab.ctx.config.drive_root = tmp_path
    answers = list(answers or ("",))

    def sweep(*_args):
        answer = answers.pop(0) if len(answers) > 1 else answers[0]
        return answer() if callable(answer) else answer

    monkeypatch.setattr(panel_module, "sweep_problem", sweep)
    plugin = BaseWigglePlugin()
    plugin.setup(lab.ctx)
    start = next(widget for widget in lab.ctx.gui.of_kind("button") if widget.label == "Start")
    return plugin, start


def press_twice(lab, plugin, start, during=None) -> None:
    """Press Start, see it check and ask, press it again and wait for the run; `during()` runs each tick until True."""
    async def scenario():
        start.callback()
        assert plugin._task is None and plugin._note == "checking the turn"
        await plugin._asking
        assert plugin._note.startswith("Press Start again")
        plugin.draw(lab.ctx)
        assert start.label == "Start?" and start.color == rgb(WARN)
        await lab.ctx.sleep(0.5)
        start.callback()
        waiting = during
        while not plugin._task.done():
            if waiting is not None and waiting():
                waiting = None
            await asyncio.sleep(0)

    asyncio.run(scenario())


def saved(tmp_path) -> list:
    """The run folders saved."""
    folder = tmp_path / RECORDING_FOLDER / SERIAL
    return sorted(folder.iterdir()) if folder.is_dir() else []


def twists(lab) -> list:
    """Every twist published to the base."""
    return lab.base._cmd_vel.sent


def test_second_press_runs_shows_the_result_below_and_saves_it(wiggle_lab, tmp_path, monkeypatch):
    """Done: the outcome and turning centre below the button; experiment.json and the recording on the Drive."""
    lab = wiggle_lab(centre=-0.05)
    plugin, start = open_panel(lab, tmp_path, monkeypatch)
    press_twice(lab, plugin, start)
    plugin.draw(lab.ctx)
    widgets = lab.ctx.gui.widgets
    assert widgets.index(plugin._details) > widgets.index(start), "the result goes below the button"
    assert "done →" in plugin._details.content and "turning centre -5.0 cm" in plugin._details.content
    assert start.label == "Start" and plugin._note == "" and lab.robot.lease_slot.lease is None
    [folder] = saved(tmp_path)
    description = json.loads((folder / "experiment.json").read_text())
    assert description["robot"] == SERIAL and description["started"] and description["environment"] == "real"
    assert description["settings"]["angle"] == math.radians(45.0) and description["outcome"] == "done"
    assert description["arm_joints"]["right_ur_arm"]["right_ur_arm_shoulder_pan_joint"] == 1.52
    assert abs(description["estimate"]["turning_centre"] + 0.05) < 0.005
    recording = load_recording(folder)
    assert len(recording["mocap.floor_pose"]) > 100 and recording["twist.command"][-1].tolist() == [0.0, 0.0]


def test_record_off_stores_a_done_wiggle_without_its_recording(wiggle_lab, tmp_path, monkeypatch):
    """Record unticked, a done run is stored: its experiment.json on the Drive, no recording; the panel counts it."""
    lab = wiggle_lab(centre=-0.05)
    plugin, start = open_panel(lab, tmp_path, monkeypatch)
    plugin._record.value = False
    press_twice(lab, plugin, start)
    [folder] = saved(tmp_path)
    assert plugin._run.outcome == f"done → {folder.name}" and [path.name for path in folder.iterdir()] == \
        ["experiment.json"]
    stored = plugin._store.latest(SERIAL)
    assert stored.folder == folder and stored.outcome == "done" and stored.estimate == plugin._run.estimate
    plugin.draw(lab.ctx)
    assert "stored    1, newest 0.0 h ago: turning centre -5.0 cm" in plugin._details.content


def test_record_off_saves_nothing_of_a_run_not_done(wiggle_lab, tmp_path, monkeypatch):
    """Stopped with Record unticked: neither saved nor stored."""
    lab = wiggle_lab()
    plugin, start = open_panel(lab, tmp_path, monkeypatch)
    plugin._record.value = False
    press_twice(lab, plugin, start, during=lambda: any(twist.angular.z for twist in twists(lab)) and
                start.callback() is None)
    assert plugin._run.outcome == "stopped" and saved(tmp_path) == [] and plugin._store.latest(SERIAL) is None


def test_the_store_starts_with_the_wiggles_on_the_drive(wiggle_lab, tmp_path, monkeypatch):
    """Wiggles saved earlier are read at start; the newest counts for the contract."""
    lab = wiggle_lab(centre=-0.05)
    plugin, start = open_panel(lab, tmp_path, monkeypatch)
    press_twice(lab, plugin, start)
    again = BaseWigglePlugin()
    again.setup(lab.ctx)
    assert [wiggle.folder for wiggle in again._store.of(SERIAL)] == saved(tmp_path)
    assert ("info", "wiggle: 1 wiggles stored on the Drive") in lab.ctx.logs


@pytest.mark.safety
def test_the_contract_says_whether_the_wiggle_holds_for_the_arms_now(wiggle_lab, tmp_path, monkeypatch):
    """After a done wiggle: it holds for the arms as they were; the right elbow 12° off, it does not, and says so."""
    lab = wiggle_lab(centre=-0.05)
    plugin, start = open_panel(lab, tmp_path, monkeypatch)
    contract: BaseWiggleContract = plugin
    joints = {name: value for arm in arm_joints(lab.robot).values() for name, value in arm.items()}
    lab.ctx.scene.snapshot = SimpleNamespace(robots={robot_id(SERIAL): SimpleNamespace(joints=joints,
                                                                                       unmeasured=frozenset())})
    assert contract.holding(lab.ctx, SERIAL).problem == "no wiggle stored"
    press_twice(lab, plugin, start)
    held = contract.holding(lab.ctx, SERIAL)
    assert held.holds and held.wiggle.estimate.turning_centre == pytest.approx(-0.05, abs=0.005)
    joints["right_ur_arm_elbow_joint"] += math.radians(12.0)
    assert contract.holding(lab.ctx, SERIAL).problem == "the arms moved since the last wiggle (right elbow 12° off)"
    lab.ctx.scene.snapshot = Scene()
    assert contract.holding(lab.ctx, SERIAL).problem == "left_ur_arm not measured now"


def test_another_plugin_wiggles_through_the_contract_and_the_run_is_stored(wiggle_lab, tmp_path, monkeypatch):
    """`wiggle` checks the turn first: not clear, nothing is sent; clear, it runs and is stored and saved as Start's."""
    lab = wiggle_lab(centre=-0.05)
    plugin, _start = open_panel(lab, tmp_path, monkeypatch, TOO_CLOSE, "")
    contract: BaseWiggleContract = plugin

    async def scenario():
        refused = await contract.wiggle(lab.ctx, SERIAL)
        sent = len(twists(lab))
        return refused, sent, await contract.wiggle(lab.ctx, SERIAL)

    refused, sent_after_refusal, done = asyncio.run(scenario())
    assert refused.outcome == f"not sent: {TOO_CLOSE}" and sent_after_refusal == 0
    assert done.outcome.startswith("done →") and done.estimate.turning_centre == pytest.approx(-0.05, abs=0.005)
    assert [record.outcome for record in plugin._store.of(SERIAL)] == ["done"] and len(saved(tmp_path)) == 1
    assert lab.robot.lease_slot.lease is None


@pytest.mark.safety
def test_a_newer_wiggle_of_a_simulated_base_leaves_the_real_ones_holding(wiggle_lab, tmp_path, monkeypatch):
    """Sim and real wiggles share the Drive: the real base's newest real wiggle still holds; a sim base gets its own."""
    lab = wiggle_lab(centre=-0.05)
    plugin, start = open_panel(lab, tmp_path, monkeypatch)
    joints = {name: value for arm in arm_joints(lab.robot).values() for name, value in arm.items()}
    lab.ctx.scene.snapshot = SimpleNamespace(robots={robot_id(SERIAL): SimpleNamespace(joints=joints,
                                                                                       unmeasured=frozenset())})
    press_twice(lab, plugin, start)
    real = plugin._store.latest(SERIAL)
    plugin._store.add(replace(real, simulated=True, time=real.time + 60.0))
    assert plugin.holding(lab.ctx, SERIAL).wiggle is real and plugin.holding(lab.ctx, SERIAL).holds
    lab.base._simulated = lambda: object()
    assert plugin.holding(lab.ctx, SERIAL).wiggle.simulated


@pytest.mark.safety
def test_stop_while_running_stops_and_keeps_the_record(wiggle_lab, tmp_path, monkeypatch):
    """The button reads Stop while it runs; pressing it stops the robot with a zero twist, and the run is saved."""
    lab = wiggle_lab()
    plugin, start = open_panel(lab, tmp_path, monkeypatch)

    def stop() -> bool:
        if not any(twist.angular.z for twist in twists(lab)):
            return False
        plugin.draw(lab.ctx)
        assert start.label == "Stop"
        start.callback()
        return True

    press_twice(lab, plugin, start, during=stop)
    assert plugin._run.outcome.startswith("stopped →") and len(saved(tmp_path)) == 1
    assert twists(lab)[-1].angular.z == 0.0 and lab.robot.lease_slot.lease is None


@pytest.mark.safety
def test_a_turn_that_comes_too_close_is_refused_at_the_first_press(wiggle_lab, tmp_path, monkeypatch):
    """The first press checks before it asks: refused below the button, no second press asked for, nothing sent."""
    lab = wiggle_lab()
    plugin, start = open_panel(lab, tmp_path, monkeypatch, TOO_CLOSE)

    async def scenario():
        start.callback()
        await plugin._asking

    asyncio.run(scenario())
    plugin.draw(lab.ctx)
    assert plugin._note == f"not started: {TOO_CLOSE}" and not plugin._press.waiting(lab.ctx.now())
    assert start.label == "Start" and plugin._task is None and twists(lab) == []


@pytest.mark.safety
def test_a_turn_that_became_too_close_by_the_second_press_sends_nothing(wiggle_lab, tmp_path, monkeypatch):
    """Clear at the first press, not at the second (something moved in): "not sent", nothing published or saved."""
    lab = wiggle_lab()
    plugin, start = open_panel(lab, tmp_path, monkeypatch, "", TOO_CLOSE)
    press_twice(lab, plugin, start)
    assert plugin._run.outcome == f"not sent: {TOO_CLOSE}" and twists(lab) == [] and saved(tmp_path) == []
    assert lab.robot.lease_slot.lease is None


@pytest.mark.safety
def test_stop_while_checking_the_turn_sends_nothing(wiggle_lab, tmp_path, monkeypatch):
    """Stop pressed while the second press's check runs under the lease: "stopped", nothing sent, lease given back."""
    lab = wiggle_lab()
    release = threading.Event()
    plugin, start = open_panel(lab, tmp_path, monkeypatch, "", lambda: release.wait(10.0) and "")
    leased = []

    def stop() -> bool:
        if plugin._run.outcome != "checking the turn":
            return False
        leased.append(lab.robot.lease_slot.lease is not None)
        start.callback()
        release.set()
        return True

    press_twice(lab, plugin, start, during=stop)
    assert leased == [True] and plugin._run.outcome == "stopped" and twists(lab) == [] and saved(tmp_path) == []
    assert lab.robot.lease_slot.lease is None


def test_without_the_recordings_folder_record_is_off_and_wiggles_kept_in_memory(wiggle_lab, tmp_path, monkeypatch):
    """No data_experiment/base_wiggle on the Drive: Record off and disabled, saying why; a done wiggle in memory only.

    No folder is made.
    """
    lab = wiggle_lab(drive_root=tmp_path)
    monkeypatch.setattr(panel_module, "sweep_problem", lambda *_args: "")
    plugin = BaseWigglePlugin()
    plugin.setup(lab.ctx)
    hint = plugin._record.options["hint"]
    assert not plugin._record.value and plugin._record.disabled and "missing" in hint and "until restart" in hint
    start = next(widget for widget in lab.ctx.gui.of_kind("button") if widget.label == "Start")
    press_twice(lab, plugin, start)
    assert plugin._run.outcome == "done" and plugin._store.latest(SERIAL).folder is None
    assert list(tmp_path.iterdir()) == []
    plugin.draw(lab.ctx)
    assert "stored    1 (until restart), newest" in plugin._details.content


def test_an_estimate_without_turning_saves_as_null():
    """An estimate's NaN values are written as null, so the file is plain JSON."""
    run = WiggleRun(SERIAL, WiggleSettings(), outcome="done", estimate=estimate([], [], [], []))
    text = json.dumps(run.description(), allow_nan=False)
    assert json.loads(text)["estimate"]["turning_centre"] is None


@pytest.mark.safety
def test_the_sweep_sees_the_arms_and_what_the_robot_holds():
    """A wall 1.1 m ahead: clear of Cindy stowed, turning or not; not of her turning with her arms out or a long bar.

    Standing still it is clear either way; arms not measured are refused, as is a robot not in the scene.
    """
    cindy = robot_config_from_serial("0806", DATA)
    stowed = stow_joints(cindy, cindy.model.movable_joints)
    out = {name: 0.0 for name in stowed}
    wall = Body("obstacles/boxes/wall", box_geometry((0.2, 4.0, 1.0)), Pose((1.2, 0.0, 0.5)), label="wall")

    def scene(joints: dict, bar_length: float = 0.0, unmeasured=frozenset()) -> Scene:
        robot = RobotObject(robot_id(cindy.serial), cindy.model, Pose(), joints, unmeasured=unmeasured)
        bodies, poses = {wall.id: wall}, {wall.id: wall.placement}
        if bar_length:
            bar = Body("bars/B1", box_geometry((0.05, bar_length, 0.05)), Attachment(robot.id, None, Pose((0, 0, 1))))
            bodies[bar.id], poses[bar.id] = bar, Pose((0.0, 0.0, 1.0))
        return Scene(bodies=bodies, world_poses=poses, robots={robot.id: robot})

    turn, still = WiggleSettings(), WiggleSettings(angle=1e-3)
    assert sweep_problem(scene(stowed), cindy.serial, turn) == ""
    assert sweep_problem(scene(out), cindy.serial, turn) == TOO_CLOSE
    assert sweep_problem(scene(out), cindy.serial, still) == ""
    assert sweep_problem(scene(stowed, 2.4), cindy.serial, turn) == TOO_CLOSE
    assert sweep_problem(scene(stowed, 2.4), cindy.serial, still) == ""
    unknown = frozenset(arm_joint_names("left_ur_arm"))
    assert sweep_problem(scene(stowed, unmeasured=unknown), cindy.serial, turn) == \
        "robot 0806 cannot be checked: left_ur_arm not measured"
    assert sweep_problem(Scene(), cindy.serial, turn) == "robot 0806 cannot be checked: it is not in the scene"
    assert sweep_problem(scene(stowed), cindy.serial, WiggleSettings(rate=0.0)).startswith("the angle and turn rate")
