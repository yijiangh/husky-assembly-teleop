"""Base offsets: kept from a live robot against Rhino's base, moved with the build, the drive's rule, Reset base."""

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
from husky_assembly_teleop.shared.process_contract import offset_drive, offset_of, offset_target, offset_text
from scaffolding_assembly_core.geometry import Pose
from scaffolding_assembly_core.process import write

ACTION = "B1_J_joint"
CINDY = "a200-0806"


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
    """The process plugin with the small process loaded, in a lab of live robots whose bases a test sets."""
    lab = RobotLab()
    lab.ctx.config.process_directory = None
    lab.ctx.kinematics = SimpleNamespace(base_pose=lambda serial: lab.bases[serial])
    plugin = ProcessPlugin()
    plugin.setup(lab.ctx)
    plugin._take(small)
    return lab, plugin


def _rhino(plugin) -> tuple[float, float, float]:
    """Rhino's base for ACTION's start, placed, as the guide's drive part has it."""
    return process_plugin._rhino_floor(plugin.process, ACTION)


def test_an_offset_is_taken_in_rhinos_frame_and_reads_for_people():
    """`offset_target` undoes `offset_of`, in a turned Rhino frame too; B40_J's offset of 23 Nov reads as it did."""
    rhino, base = (0.5, -1.0, math.radians(40.0)), (0.56, -0.93, math.radians(37.0))
    assert offset_target(rhino, offset_of(rhino, base)) == pytest.approx(base)
    b40 = offset_of((0.215, -1.322, 0.0), (0.284, -1.328, -0.007))
    assert offset_text(b40) == "69 mm forward, 6 mm right, -0.4° from Rhino's"


def test_the_drive_goes_to_the_offset_where_an_action_has_one():
    """The rule every drive follows: Rhino's base moved by the action's offset, else Rhino's."""
    rhino = (0.215, -1.322, 0.0)
    goal, which = offset_drive({"B40_J": (69.0, -6.0, 0.0)}, "B40_J", rhino)
    assert goal == pytest.approx((0.284, -1.328, 0.0)) and which.startswith("base offset (69 mm forward")
    assert offset_drive({}, "B40_J", rhino) == (rhino, "Rhino's base")


def test_save_base_keeps_the_live_base_and_writes_no_file(lab_plugin, small):
    """The live base becomes the offset; the drive goes there, and with the build moved it moves along."""
    lab, plugin = lab_plugin
    before = sorted(Path(small.folder).rglob("*"))
    x, y, yaw = _rhino(plugin)
    live = offset_target((x, y, yaw), (69.0, -6.0, -0.4))
    lab.bases[CINDY] = _yawed(*live)
    lab.tick(lab.ctx.t)
    said, record = plugin.request_save_base(ACTION, CINDY)
    assert said == "0806's base kept for B1_J_joint: 69 mm forward, 6 mm right, -0.4° from Rhino's; the run keeps it"
    assert record["offset"] == pytest.approx([69.0, -6.0, -0.4]) and record["serial"] == CINDY
    assert record["joints"] and all("ur_arm" in name for name in record["joints"])
    assert plugin.drive_target(ACTION, (x, y, yaw))[0] == pytest.approx(live)
    moved = (x + 1.0, y + 2.0, yaw + math.pi / 2)
    assert plugin.drive_target(ACTION, moved)[0] == pytest.approx(offset_target(moved, (69.0, -6.0, -0.4)))
    assert sorted(Path(small.folder).rglob("*")) == before


def test_save_base_refuses_what_it_cannot_keep(lab_plugin, monkeypatch):
    """No such action, a base too far from Rhino's, or a step running: nothing is kept, and it says why."""
    lab, plugin = lab_plugin
    assert plugin.request_save_base("X", CINDY) == ("not saved: X is not in the process", {})
    x, y, yaw = _rhino(plugin)
    lab.bases[CINDY] = _yawed(x + 0.9, y, yaw)
    lab.tick(lab.ctx.t)
    said, _record = plugin.request_save_base(ACTION, CINDY)
    assert "further than 500 mm from Rhino's" in said
    monkeypatch.setattr(process_plugin, "step_running", lambda _robots: "0806 is leased by movement_exec")
    lab.bases[CINDY] = _yawed(x, y, yaw)
    assert plugin.request_save_base(ACTION, CINDY)[0] == "not saved: 0806 is leased by movement_exec"
    plugin.request_base_offsets({ACTION: (1.0, 2.0, 3.0)})
    assert plugin.base_offsets == {} and "base offsets not applied" in lab.ctx.lines("warn")[-1]


def test_reset_base_takes_a_second_press(lab_plugin):
    """Reset base asks first; the second press, the selected action drives to Rhino's base again."""
    lab, plugin = lab_plugin
    plugin.request_base_offsets({ACTION: (69.0, -6.0, -0.4), "B2_J_joint": (1.0, 0.0, 0.0)})
    plugin.request_select(next(index for index, (action, _movement) in enumerate(plugin._movements)
                               if action.id == ACTION))
    plugin.reset_base(lab.ctx)
    assert ACTION in plugin.base_offsets
    lab.ctx.t += 1.0
    plugin.reset_base(lab.ctx)
    assert plugin.base_offsets == {"B2_J_joint": (1.0, 0.0, 0.0)}
