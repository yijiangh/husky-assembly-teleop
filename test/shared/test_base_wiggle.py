"""The calibration wiggle: its schedule, the ideal poses, and the estimate from poses simulated with the base model."""

import json
import math

import numpy as np
import pytest
from crl_husky.base_model import A200_LIMITS, BaseModel

from husky_assembly_teleop.drive import drive_root
from husky_assembly_teleop.shared.base_wiggle.run import RECORDING_FOLDER, checked_angle
from husky_assembly_teleop.shared.base_wiggle.wiggle import (COMMAND_TIMEOUT, WiggleSettings, command_at, estimate,
                                                             ideal_poses)
from husky_assembly_teleop.shared.recordings.runs import load_recording

SETTINGS = WiggleSettings()
#: Simulation and MoCap rate, Hz.
RATE = 100
#: Cindy's real wiggles of 7 Dec 2026 on the Drive, under RECORDING_FOLDER/a200-0806: arms stowed, then in a carry pose.
STOWED = ("20261207_152151", "20261207_152434", "20261207_152453", "20261207_152511", "20261207_153206",
          "20261207_153218", "20261207_153230")
CARRY = ("20261207_153949", "20261207_154003", "20261207_154015", "20261207_154540")


def _simulate(model: BaseModel, settings: WiggleSettings = SETTINGS, delay: float = 0.0, stall: tuple = (),
              left_model: BaseModel | None = None):
    """A recorded wiggle: commands sent at RATE, each acting `delay` seconds late on a robot stepped with `model`.

    Args:
        stall: (start, end) seconds in which zero is sent instead of the schedule's command.
        left_model: Stepped instead of `model` while the robot turns left.

    Returns:
        tuple: Pose times, poses, command times, commanded ω.
    """
    times = np.arange(0.0, settings.duration + 1.5, 1.0 / RATE)
    sent = np.array([0.0 if stall and stall[0] <= t < stall[1] else command_at(settings, t)[1] for t in times])
    acting = np.interp(times - delay, times, sent, left=0.0)
    poses, previous = np.zeros((len(times), 3)), (0.0, 0.0)
    poses[0] = (1.0, 2.0, 3.0)
    for k in range(len(times) - 1):
        previous, (v, w) = model.limit(previous, 0.0, acting[k], 1.0 / RATE)
        step = left_model if left_model is not None and w > 0 else model
        poses[k + 1] = step.step(poses[k], v, w, 1.0 / RATE)
    return times, poses, times, sent


def test_the_schedule_stands_turns_left_right_twice_as_long_and_left_back():
    """Each phase's command, the boundaries belong to the next phase, and nothing outside the run."""
    rate, turn = SETTINGS.rate, SETTINGS.angle / SETTINGS.rate
    assert SETTINGS.duration == pytest.approx(0.5 + turn + 0.5 + 2 * turn + 0.5 + turn)
    assert SETTINGS.duration == pytest.approx(13.5)
    expected = [(-0.1, 0.0), (0.0, 0.0), (0.49, 0.0), (0.5, rate), (3.49, rate), (3.5, 0.0), (3.99, 0.0),
                (4.0, -rate), (9.99, -rate), (10.0, 0.0), (10.49, 0.0), (10.5, rate), (13.49, rate), (13.5, 0.0),
                (20.0, 0.0)]
    for seconds, w in expected:
        assert command_at(SETTINGS, seconds) == (0.0, pytest.approx(w)), seconds
    assert sum(length * w for length, w in SETTINGS.schedule) == pytest.approx(0.0, abs=1e-12)


def test_the_ideal_poses_turn_on_the_spot_out_to_the_angle_and_back_to_the_anchor_heading():
    """Position fixed; yaw reaches ±angle and ends where it started; steps small enough for a sweep check."""
    times, poses = ideal_poses(SETTINGS, (1.0, -2.0, 0.3))
    assert times[0] == 0.0 and times[-1] == pytest.approx(SETTINGS.duration)
    np.testing.assert_allclose(poses[:, :2], [[1.0, -2.0]] * len(poses))
    assert poses[-1, 2] == pytest.approx(0.3)
    assert poses[:, 2].max() == pytest.approx(0.3 + SETTINGS.angle)
    assert poses[:, 2].min() == pytest.approx(0.3 - SETTINGS.angle)
    assert np.abs(np.diff(poses[:, 2])).max() < math.radians(1.0)


@pytest.mark.parametrize("x_icr, efficiency", [(-0.10, 1.0), (-0.10, 0.95), (0.05, 0.9), (0.0, 1.0)])
def test_the_estimate_recovers_the_model(x_icr, efficiency):
    """The base model's xICR is the turning centre, whatever the steering efficiency; no left offset."""
    result = estimate(*_simulate(BaseModel(x_icr=x_icr, steering_efficiency=efficiency)))
    assert result.turning_centre == pytest.approx(x_icr, abs=1e-4)
    assert result.left == pytest.approx(x_icr, abs=1e-4)
    assert result.right == pytest.approx(x_icr, abs=1e-4)
    assert result.steering_efficiency == pytest.approx(efficiency, abs=1e-3)
    assert result.left_offset == pytest.approx(0.0, abs=1e-6)
    assert result.turned_left == pytest.approx(2 * SETTINGS.angle * efficiency, rel=1e-2)
    assert result.problem == ""


@pytest.mark.safety
@pytest.mark.parametrize("y_icr", [0.03, -0.03])
def test_the_left_offset_is_the_base_models_yicr_sign_and_all(y_icr):
    """A base turning about a point 3 cm to the left of its tracked point (crl_husky's yICR +0.03) reads +3 cm.

    The planner passes the left offset to the follower simulation as the base's yICR, as it is.
    """
    result = estimate(*_simulate(BaseModel(x_icr=-0.10, y_icr=y_icr, steering_efficiency=1.1)))
    assert result.left_offset == pytest.approx(y_icr, abs=1e-4)
    assert result.turning_centre == pytest.approx(-0.10, abs=1e-4) and result.problem == ""


def test_the_estimate_ignores_the_command_delay_and_the_platforms_ramps():
    """Commands acting 0.2 s late through the A200's acceleration limits: the turning centre within 2 mm."""
    model = BaseModel(x_icr=-0.10, steering_efficiency=0.95, **A200_LIMITS)
    result = estimate(*_simulate(model, delay=0.2))
    assert result.turning_centre == pytest.approx(-0.10, abs=0.002)
    assert result.steering_efficiency == pytest.approx(0.95, abs=0.01)
    assert result.problem == ""


def test_the_steering_efficiency_is_the_steady_turn_not_the_start_up():
    """Through the A200's ramps and Cindy's 0.08 s delay at 30°/s, legs of 1.5 s: the efficiency within 0.5 %."""
    model = BaseModel(x_icr=-0.10, steering_efficiency=1.1, **A200_LIMITS)
    result = estimate(*_simulate(model, WiggleSettings(rate=math.radians(30.0)), delay=0.08))
    assert result.steering_efficiency == pytest.approx(1.1, abs=0.005)
    assert result.turning_centre == pytest.approx(-0.10, abs=0.002)


def test_legs_too_short_for_a_steady_turn_give_no_steering_efficiency_and_say_so():
    """5° at 30°/s: each leg ends before a command has held long enough."""
    result = estimate(*_simulate(BaseModel(x_icr=-0.10), WiggleSettings(angle=math.radians(5.0),
                                                                        rate=math.radians(30.0))))
    assert math.isnan(result.steering_efficiency) and result.turning_centre == pytest.approx(-0.10, abs=0.005)
    assert result.problem == "no steady turn (legs too short): no steering efficiency"


def test_mocap_noise_leaves_the_turning_centre_within_5_mm():
    """0.3 mm position and 0.05° yaw noise at 100 Hz, with the platform's ramps."""
    times, poses, sent_at, sent = _simulate(BaseModel(x_icr=-0.10, steering_efficiency=0.95, **A200_LIMITS))
    rng = np.random.default_rng(7)
    noisy = poses + rng.normal(0.0, 1.0, poses.shape) * (0.0003, 0.0003, math.radians(0.05))
    result = estimate(times, noisy, sent_at, sent)
    assert result.turning_centre == pytest.approx(-0.10, abs=0.005)
    assert result.left == pytest.approx(-0.10, abs=0.005)
    assert result.right == pytest.approx(-0.10, abs=0.005)
    assert result.left_offset == pytest.approx(0.0, abs=0.005)
    assert result.r2 > 0.9
    assert result.problem == ""


def test_yaw_noise_of_half_a_degree_leaves_the_turning_centre_within_5_mm():
    """0.5° yaw noise at 100 Hz (seeded): long steps keep the fit from reading the centre short."""
    times, poses, sent_at, sent = _simulate(BaseModel(x_icr=-0.10))
    noisy = poses + np.random.default_rng(3).normal(0.0, 1.0, poses.shape) * (0.0, 0.0, math.radians(0.5))
    assert estimate(times, noisy, sent_at, sent).turning_centre == pytest.approx(-0.10, abs=0.005)


def test_a_gap_in_the_commands_neither_counts_as_turning_nor_goes_unnoticed():
    """No command for 2 s mid-leg; the platform stops 0.5 s after the last: efficiency still 1, and a problem."""
    times = np.arange(0.0, SETTINGS.duration + 1.5, 1.0 / RATE)
    gap = (6.0 <= times) & (times < 8.0)
    sent = np.array([command_at(SETTINGS, t)[1] for t in times])
    last = np.maximum.accumulate(np.where(gap, -1, np.arange(len(times))))
    acting = np.where(times - times[last] <= COMMAND_TIMEOUT, sent[last], 0.0)
    poses = np.zeros((len(times), 3))
    model = BaseModel(x_icr=-0.10)
    for k in range(len(times) - 1):
        poses[k + 1] = model.step(poses[k], 0.0, acting[k], 1.0 / RATE)
    result = estimate(times, poses, times[~gap], sent[~gap])
    assert result.steering_efficiency == pytest.approx(1.0, abs=0.01)
    assert "commands 2.0 s apart: the steering efficiency is not reliable" in result.problem


def test_pose_times_and_poses_of_different_lengths_are_a_problem_not_an_exception():
    """As many times as poses, or nothing is estimated."""
    times, poses, sent_at, sent = _simulate(BaseModel())
    result = estimate(times[:-1], poses, sent_at, sent)
    assert math.isnan(result.turning_centre) and result.problem.startswith(f"{len(times) - 1} pose times for")


@pytest.mark.parametrize("settings", [WiggleSettings(angle=0.0), WiggleSettings(rate=-0.1), WiggleSettings(rate=0.0),
                                      WiggleSettings(angle=math.nan), WiggleSettings(pause=-1.0)])
def test_settings_that_cannot_run_say_so(settings):
    """A zero or negative angle or rate, or a negative pause: a problem, and no schedule asked for."""
    assert settings.problem and not WiggleSettings().problem


def test_a_stall_in_the_middle_of_a_leg_does_not_bias_the_turning_centre():
    """Zero sent for 1 s halfway through the right turn: the standing steps are left out."""
    model = BaseModel(x_icr=-0.10, **A200_LIMITS)
    result = estimate(*_simulate(model, delay=0.2, stall=(6.0, 7.0)))
    assert result.turning_centre == pytest.approx(-0.10, abs=0.002)
    assert result.steering_efficiency == pytest.approx(1.0, abs=0.01)


def test_turning_centres_that_differ_by_direction_more_than_3_cm_raise_a_doubt():
    """4 cm apart left and right: each found, and the problem says by how much; 2 cm apart, as a real robot: none."""
    result = estimate(*_simulate(BaseModel(x_icr=-0.09), left_model=BaseModel(x_icr=-0.05)))
    assert result.left == pytest.approx(-0.05, abs=1e-3)
    assert result.right == pytest.approx(-0.09, abs=1e-3)
    assert result.problem == "left and right differ by 4.0 cm" and result.problem in result.text
    assert estimate(*_simulate(BaseModel(x_icr=-0.07), left_model=BaseModel(x_icr=-0.05))).problem == ""


def test_a_robot_that_hardly_turns_one_way_is_a_problem():
    """Right turns at a third of the command: too little turning right."""
    result = estimate(*_simulate(BaseModel(steering_efficiency=0.3), left_model=BaseModel()))
    assert "too little turning right" in result.problem
    assert "too little turning left" not in result.problem


@pytest.mark.parametrize("data", [([], [], [], []), ([0.0], [[0.0, 0.0, 0.0]], [0.0], [0.1]),
                                  (np.arange(0, 2, 0.01), np.zeros((200, 3)), [0.0], [0.0])])
def test_no_turning_gives_nan_and_a_problem_never_an_exception(data):
    """Empty, a single pose, or a robot standing still."""
    result = estimate(*data)
    for value in (result.turning_centre, result.left, result.right, result.left_offset, result.r2,
                  result.steering_efficiency):
        assert math.isnan(value)
    assert result.steps == 0
    assert result.problem == "no turning recorded"
    assert "nan" in result.text


def test_the_panel_line_names_the_values_in_cm():
    """As the panel shows it."""
    result = estimate(*_simulate(BaseModel(x_icr=-0.019, steering_efficiency=0.95)))
    assert result.text == ("turning centre -1.9 cm (left -1.9, right -1.9), steering efficiency 0.95, "
                           "left offset 0.0 cm")


def _real_runs(names) -> list:
    """(description, estimate from its recording) of Cindy's real wiggles named; skips without them on the Drive."""
    root = drive_root()
    folder = None if root is None else root / RECORDING_FOLDER / "a200-0806"
    if folder is None or not folder.is_dir():
        pytest.skip(f"needs HUSKY_DRIVE_ROOT with {RECORDING_FOLDER}/a200-0806")
    out = []
    for name in names:
        run = folder / f"{name}_wiggle_real"
        recording = load_recording(run)
        out.append((json.loads((run / "experiment.json").read_text()),
                    estimate(recording["mocap.stamp"], recording["mocap.floor_pose"], recording["twist.t"],
                             recording["twist.command"][:, 1])))
    return out


@pytest.mark.parametrize("names, centre, efficiency", [(STOWED, (0.003, 0.014), (0.965, 0.985)),
                                                       (CARRY, (-0.132, -0.124), (1.09, 1.12))])
def test_cindys_real_wiggles_turn_steadily_and_raise_no_doubt(names, centre, efficiency):
    """Arms stowed and in a carry pose: turning centre, steady efficiency, no doubt, heading within the checked angle.

    In the carry pose Cindy turns ~10 % faster than commanded.
    """
    for description, found in _real_runs(names):
        assert centre[0] < found.turning_centre < centre[1]
        assert efficiency[0] < found.steering_efficiency < efficiency[1]
        assert found.problem == ""
        assert max(found.turned_left, found.turned_right) / 2 < checked_angle(WiggleSettings(
            **description["settings"]))
