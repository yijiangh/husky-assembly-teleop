"""The timing report: rests, what limits the motion, the grasp of two arms, the drawing, and its script."""

from __future__ import annotations

import importlib.util
import json

import numpy as np
import pytest
from planning_fixtures import robot_config
from repo_paths import REPO
from scipy.interpolate import CubicHermiteSpline

from husky_assembly_teleop.robot_interface.arm import JOINT_PATH_MAX_ACCELERATION
from husky_assembly_teleop.shared.assembly_planning.joints import arm_joint_names
from husky_assembly_teleop.shared.execution.retime import constant_speed, cubic_accelerations, retime
from husky_assembly_teleop.shared.execution.send import motion_command
from husky_assembly_teleop.shared.execution.timing_report import (GRASP_POINTS, draw, grasp_error, profile, summary,
                                                                  with_cubic)

#: A real held transfer: 184 rows of Cindy's 12 joints (see test_execution_retime.py).
B35_J_TRANSFER = REPO / "test" / "b35_j_transfer_plan.json"
#: One arm's six joints, for paths of one arm.
ONE_ARM = arm_joint_names("left_ur_arm")
#: Cindy's two arms, as her commands list them.
CINDY_ARMS = ["left_ur_arm", "right_ur_arm"]


def script():
    """scripts/timing_report.py as a module."""
    spec = importlib.util.spec_from_file_location("timing_report_script", REPO / "scripts" / "timing_report.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def b35_record(tmp_path, routine: str = "transfer_held"):
    """A movement record of B35_J_transfer as Exec writes it: the plan, and its command timed now."""
    plan = json.loads(B35_J_TRANSFER.read_text())
    command = motion_command("a200-0806", CINDY_ARMS, plan["joint_names"], plan["rows"], 10.0)
    record = {"movement": "B35_J_transfer", "robot": "cindy", "serial": "a200-0806", "routine": routine,
              "plan": {"joint_names": plan["joint_names"], "rows": plan["rows"]}, "command": command.as_record()}
    path = tmp_path / "B35_J_transfer.1.json"
    path.write_text(json.dumps(record))
    return path


def test_the_cubic_between_samples_is_the_controllers():
    """The points between samples and their accelerations are those of a cubic Hermite spline through the samples."""
    rng = np.random.default_rng(3)
    positions, velocities, step = rng.normal(size=(7, 6)), rng.normal(size=(7, 6)), 0.05
    times = np.arange(7) * step
    spline = CubicHermiteSpline(times, positions, velocities)
    dense = np.concatenate([times[k] + step * np.linspace(0.0, 1.0, GRASP_POINTS + 2)[:-1] for k in range(6)]
                           + [times[-1:]])
    np.testing.assert_allclose(with_cubic(positions, velocities, step), spline(dense), atol=1e-12)
    ends = np.maximum(np.abs(spline(times[:-1], 2)), np.abs(spline(times[1:] - 1e-12, 2)))
    np.testing.assert_allclose(cubic_accelerations(positions, velocities, step), ends, rtol=1e-6, atol=1e-6)


def test_turning_the_right_wrist_turns_the_grasp_by_as_much():
    """Only the right wrist_3 turns, by 0.3 rad: the grasp turns 0.3 rad and tool0 stays on its axis."""
    plan = json.loads(B35_J_TRANSFER.read_text())
    rows = np.repeat(np.array(plan["rows"][:1]), 2, axis=0)
    rows[1, plan["joint_names"].index("right_ur_arm_wrist_3_joint")] += 0.3
    distance, turn = grasp_error(robot_config("0806").model.urdf, plan["joint_names"], rows)
    assert distance[1] < 1e-6 and turn[1] == pytest.approx(np.degrees(0.3), abs=1e-6)


def test_a_held_transfer_timed_now_has_no_rest_and_keeps_its_grasp_within_half_a_millimetre():
    """B35: no rest inside, mostly held back by the speed limit, the two tool0 frames within 0.5 mm of their grasp."""
    plan = json.loads(B35_J_TRANSFER.read_text())
    timed = retime(plan["rows"])
    timing = profile(timed.positions, timed.velocities, timed.duration, plan["joint_names"],
                     robot_config("0806").model.urdf, max_acceleration=timed.acceleration)
    assert timing.rests == () and timing.limit.count("speed") > len(timing.limit) / 2 and "" not in timing.limit
    assert timing.grasp_mm is not None and 0.0 < timing.grasp_mm.max() < 0.5 and timing.grasp_deg.max() < 0.05
    assert len(timing.grasp_mm) == len(timed.positions) + (len(timed.positions) - 1) * GRASP_POINTS
    lines = summary(timing)
    assert "rests inside the path: 0" in lines and lines[-1].startswith("grasp off its start by up to")


def test_a_timing_at_a_lower_acceleration_is_held_back_by_it_when_told_so():
    """Timed at half the acceleration limit: against that it is acceleration-bound, against the full one neither."""
    path = np.zeros((2, 6))
    path[1, 0] = 0.3
    timed = retime(path, max_acceleration=JOINT_PATH_MAX_ACCELERATION / 2)
    told = profile(timed.positions, timed.velocities, timed.duration, ONE_ARM, max_acceleration=timed.acceleration)
    untold = profile(timed.positions, timed.velocities, timed.duration, ONE_ARM)
    assert told.limit.count("acceleration") > len(told.limit) / 2
    assert untold.limit.count("") > len(untold.limit) / 2


def test_a_command_with_stops_shows_each_rest_once():
    """Two straight runs joined by a dwell of three samples at rest: one rest."""
    out = np.zeros((3, 6))
    out[1, 0], out[2, :2] = 0.5, (0.5, 0.5)
    first, second = constant_speed(out[:2], 2.0), constant_speed(out[1:], 2.0)
    positions = np.vstack([first.positions, np.repeat(out[1:2], 2, axis=0), second.positions[1:]])
    velocities = np.vstack([first.velocities[:-1], np.zeros((3, 6)), second.velocities[1:]])
    duration = (len(positions) - 1) * 0.2
    timing = profile(positions, velocities, duration, ONE_ARM)
    assert timing.rests == (len(first.positions) - 1,) and timing.grasp_mm is None
    assert "rests inside the path: 1 (at 2.0 s)" in summary(timing)


def test_a_slower_time_asked_is_held_back_by_neither_limit():
    """A move asked to take four times its minimum is held back by no limit anywhere."""
    path = np.zeros((2, 6))
    path[1, 0] = 1.0
    fastest = retime(path)
    timed = retime(path, 4 * fastest.minimum)
    assert set(profile(timed.positions, timed.velocities, timed.duration, ONE_ARM).limit) == {""}
    assert "speed" in profile(fastest.positions, fastest.velocities, fastest.duration, ONE_ARM).limit


def test_drawing_two_timings_writes_a_png(tmp_path):
    """The recorded and the new timing side by side: a PNG file."""
    plan = json.loads(B35_J_TRANSFER.read_text())
    timed = retime(plan["rows"])
    timing = profile(timed.positions, timed.velocities, timed.duration, plan["joint_names"],
                     robot_config("0806").model.urdf)
    out = tmp_path / "timing.png"
    draw([("a", timing), ("b", timing)], "B35_J_transfer", out)
    assert out.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"


def test_the_script_reports_a_held_transfer_with_its_grasp(tmp_path, capsys):
    """A held transfer's record: the plan's own grasp, both timings with theirs."""
    script().main([str(b35_record(tmp_path))])
    text = capsys.readouterr().out
    assert "the plan's own rows keep the grasp within" in text and "timed now:" in text
    assert text.count("grasp off its start") == 2


def test_the_script_says_when_a_record_predates_its_acceleration_limit(tmp_path, capsys):
    """A record written before commands kept their acceleration limit: judged against the default, and says so."""
    path = b35_record(tmp_path, "free_home")
    record = json.loads(path.read_text())
    del record["command"]["acceleration"]
    path.write_text(json.dumps(record))
    script().main([str(path)])
    assert "as sent, limit assumed:" in capsys.readouterr().out


def test_the_script_reports_no_grasp_for_two_arms_moving_freely_and_draws_into_a_folder(tmp_path, capsys):
    """The same rows recorded as a free move: no grasp, the two arms hold no bar together; a PNG in the folder."""
    script().main([str(b35_record(tmp_path, "free_home")), "--out", str(tmp_path)])
    text = capsys.readouterr().out
    assert "grasp" not in text and "rests inside the path: 0" in text
    assert (tmp_path / "B35_J_transfer.1.timing.png").is_file()
    with pytest.raises(SystemExit, match="no such folder"):
        script().main([str(b35_record(tmp_path, "free_home")), "--out", str(tmp_path / "missing")])


@pytest.mark.parametrize("routine", ["retreat_linear", "insert"])
def test_the_script_says_why_a_compliant_part_has_no_timing(tmp_path, routine):
    """A retreat's or an insert's record holds its settings, no arm samples: one line naming it, no traceback."""
    record = tmp_path / "B34.json"
    record.write_text(json.dumps({"movement": "B34", "robot": "cindy", "serial": "a200-0806", "routine": routine,
                                  "plan": {"rows": [[0.0] * 12]}, "command": {"settings": {}, "plan": {}}}))
    with pytest.raises(SystemExit, match=rf"\({routine}\): a compliant part, its arms follow forces; no timing"):
        script().main([str(record)])
