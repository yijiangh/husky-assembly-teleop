"""Timing planned paths: within the arm's checks and CORNER_CUT of the path, exact ends, stops where it turns back."""

from __future__ import annotations

import json
import threading
import tracemalloc
from functools import lru_cache

import numpy as np
import pytest
from plugin_fakes import FakeContext, fake_arm, fake_node, lease_to_test
from repo_paths import REPO

from husky_assembly_teleop.robot_interface.arm import (JOINT_MOVE_MAX_SPEED, TRAJECTORY_MAX_JOINT_ACCELERATION,
                                                       TRAJECTORY_MAX_JOINT_SPEED)
from husky_assembly_teleop.shared.execution.retime import (CORNER_CUT, SPACING, SPLIT_ACCELERATION, Retimed,
                                                           RetimeError, _check, _Curve, _distinct, _stops, retime,
                                                           sampled_limits)
from husky_assembly_teleop.shared.planner.rrt_connect import connect

#: Paths per (dimensions, densified) case: 4 cases, 100 paths.
SEEDS = range(25)
#: The paths `searched_path` found, kept since each search takes up to a second. To search them again:
#: `cd test && PYTHONPATH=.:$PYTHONPATH python3 shared/test_execution_retime.py`.
RANDOM_PATHS = REPO / "test" / "retime_random_paths.json"


@lru_cache(maxsize=None)
def random_path(seed: int, dimensions: int) -> np.ndarray:
    """The kept RRT-Connect path of this seed and number of joints (`searched_path`)."""
    return np.array(json.loads(RANDOM_PATHS.read_text())[str(dimensions)][seed])


def searched_path(seed: int, dimensions: int) -> np.ndarray:
    """An RRT-Connect path between random joint values around a few random balls, one across the straight line."""
    rng = np.random.default_rng(seed)
    start, goal = rng.uniform(-2.5, 2.5, (2, dimensions))
    centres = np.vstack([(start + goal) / 2, rng.uniform(-2.5, 2.5, (3, dimensions))])
    radii = np.concatenate([[0.4 * np.linalg.norm(goal - start)], rng.uniform(0.3, 0.8, 3)])
    clear = [np.linalg.norm(centres - end, axis=1) > radii + 0.1 for end in (start, goal)]
    keep = clear[0] & clear[1]
    centres, radii = centres[keep], radii[keep]

    def collides(q) -> bool:
        return bool(np.any(np.linalg.norm(centres - np.asarray(q), axis=1) < radii))

    def extend(a, b):
        a, b = np.asarray(a), np.asarray(b)
        count = max(1, int(np.ceil(np.max(np.abs(b - a)) / 0.1)))
        return [tuple(a + (b - a) * k / count) for k in range(1, count + 1)]

    corners = connect(tuple(start), tuple(goal), lambda a, b: float(np.linalg.norm(np.subtract(a, b))),
                      lambda: tuple(rng.uniform(-np.pi, np.pi, dimensions)), extend, collides, threading.Event(),
                      time_limit=5.0)
    assert corners.states is not None, corners.reason
    return np.array(corners.states)


def densified(path: np.ndarray, step: float = 0.1) -> np.ndarray:
    """The path with points added so no joint moves more than `step` between two rows."""
    rows = [path[0]]
    for a, b in zip(path[:-1], path[1:]):
        count = max(1, int(np.ceil(np.max(np.abs(b - a)) / step)))
        rows += [a + (b - a) * k / count for k in range(1, count + 1)]
    return np.array(rows)


@pytest.mark.parametrize("dimensions", [6, 12])
@pytest.mark.parametrize("dense", [False, True])
@pytest.mark.safety
def test_random_paths_pass_the_arms_own_checks(dimensions, dense):
    """Every arm accepts its columns; samples near the polyline, exact ends, rest at the end, the time asked or more."""
    ctx = FakeContext()
    node = fake_node(ctx.now, ctx.logs)
    for seed in SEEDS:
        path = random_path(seed, dimensions)
        if dense:
            path = densified(path)
        asked = float(np.random.default_rng(seed + 1000).uniform(1.0, 30.0))
        timed = retime(path, asked)
        assert timed.duration >= asked - 1e-9 and timed.duration >= timed.minimum
        assert np.array_equal(timed.positions[0], path[0]) and np.array_equal(timed.positions[-1], path[-1])
        assert not np.any(timed.velocities[-1])
        assert max_norm_off(timed.positions, path) <= CORNER_CUT
        for first in range(0, dimensions, 6):
            arm = lease_to_test(fake_arm(node, f"arm{first}", path[0, first:first + 6]))
            columns = slice(first, first + 6)
            assert arm._check_trajectory(timed.positions[:, columns], timed.duration,
                                         timed.velocities[:, columns]) is None, (seed, ctx.lines("error"))


@pytest.mark.parametrize("dimensions", [6, 12])
def test_the_curve_is_smooth_where_its_pieces_meet(dimensions):
    """Where a line meets an arc, position and direction carry on (TOPP-RA reads both there); B35 and random paths."""
    paths = [densified(random_path(seed, dimensions)) for seed in SEEDS]
    if dimensions == 12:
        paths.append(np.array(json.loads(B35_J_TRANSFER.read_text())["rows"]))
    for path in paths:
        rows = _distinct(path)
        stops = _stops(rows)
        for a, b in zip(stops[:-1], stops[1:]):
            curve = _Curve(rows[a:b + 1], a)
            joins = curve.starts[1:]
            for order in (0, 1):
                assert np.max(np.abs(curve(joins - 1e-12, order) - curve(joins + 1e-12, order))) < 1e-9
            assert np.allclose(np.linalg.norm(curve(curve.grid(), 1), axis=1), 1.0)


def test_a_gentle_curve_has_no_stop_inside():
    """A quarter circle in 50 waypoints is one run, at full speed, from rest to rest."""
    angles = np.linspace(0.0, np.pi / 2, 50)
    path = np.zeros((50, 6))
    path[:, 0], path[:, 1] = np.cos(angles), np.sin(angles)
    timed = retime(path)
    assert timed.stops == (0, 49) and timed.duration == timed.minimum
    speed, _ = sampled_limits(timed.positions, timed.duration, timed.velocities)
    assert JOINT_MOVE_MAX_SPEED * 0.9 < speed <= JOINT_MOVE_MAX_SPEED * 1.01


def test_a_sharp_corner_is_rounded_slowly_not_stopped_at():
    """An L in joint space goes round its corner without stopping, slowly, within CORNER_CUT of it."""
    path = np.zeros((3, 6))
    path[1, 0] = path[2, 0] = path[2, 1] = 1.0
    timed = retime(path)
    assert timed.stops == (0, 2)
    near = np.flatnonzero(np.max(np.abs(timed.positions - path[1]), axis=1) < np.radians(0.5))
    speeds = np.max(np.abs(timed.velocities[near]), axis=1)
    assert len(near) and np.all(speeds > 0.0) and np.min(speeds) < np.radians(5.0)
    assert_runs_within_limits(path, timed)


@pytest.mark.parametrize("degrees, stops", [(177.0, (0, 2)), (178.0, (0, 1, 2))])
def test_a_corner_stops_only_when_it_turns_almost_back(degrees, stops):
    """A turn of 177° on two 1 rad legs is rounded (slowly); 178° would need an arc under MIN_RADIUS: a stop."""
    path = np.zeros((3, 6))
    path[1, 0] = 1.0
    path[2, :2] = 1.0 + np.cos(np.radians(degrees)), np.sin(np.radians(degrees))
    timed = retime(path)
    assert timed.stops == stops
    assert_runs_within_limits(path, timed)


def test_a_path_turning_back_stops_where_it_turns():
    """Out and back along one line: the only way through is to stop at the turn, exactly there."""
    path = np.zeros((3, 6))
    path[1, 0] = 1.0
    timed = retime(path)
    assert timed.stops == (0, 1, 2)
    turn = np.flatnonzero(np.all(timed.positions == path[1], axis=1))
    assert len(turn) == 1 and not np.any(timed.velocities[turn])
    assert_runs_within_limits(path, timed)


def test_ik_noise_between_rows_makes_no_stop():
    """Rows a few millionths of a radian apart, as IK noise leaves them: one row, no stop, still exact ends."""
    path = np.zeros((5, 6))
    path[:, 0] = [0.0, 0.5, 0.5, 0.5, 1.0]
    path[2, 1], path[3, 2] = 4e-6, -6e-6
    timed = retime(path)
    assert timed.stops == (0, 2) and np.array_equal(timed.positions[-1], path[-1])
    assert_runs_within_limits(path, timed)


def test_a_move_of_a_few_micro_radians_is_still_sent():
    """A servo's last correction, 3e-6 rad on one joint: timed as a move, not refused as standing still."""
    path = np.zeros((2, 6))
    path[1, 3] = 3e-6
    timed = retime(path)
    assert np.array_equal(timed.positions[-1], path[-1]) and timed.stops == (0, 1)


def test_repeated_rows_are_dropped():
    """A path with repeated rows times exactly as the path without them."""
    path = np.array([[0.0] * 6, [0.5] + [0.0] * 5, [0.5, 0.5] + [0.0] * 4])
    repeated = path[[0, 0, 1, 1, 1, 2, 2]]
    plain, timed = retime(path, 12.0), retime(repeated, 12.0)
    assert np.array_equal(plain.positions, timed.positions) and plain.stops == timed.stops


def test_the_minimum_does_not_depend_on_the_time_asked():
    """B35 asked for nothing, 10 s or 40 s: the same minimum, so a time typed from it gets that time."""
    rows = np.array(json.loads(B35_J_TRANSFER.read_text())["rows"])
    minimums = {retime(rows, asked).minimum for asked in (0.0, 10.0, 40.0)}
    assert len(minimums) == 1
    assert retime(rows, minimums.pop() + 1.0).duration == pytest.approx(retime(rows).minimum + 1.0, abs=SPACING)


def test_a_slower_time_only_slows():
    """Asking for less than the minimum gives the minimum; asking for more stretches every run."""
    path = np.array([[0.0] * 6, [1.0] + [0.0] * 5])
    fastest = retime(path)
    assert retime(path, fastest.minimum / 2).duration == fastest.minimum
    slow = retime(path, 3 * fastest.minimum)
    assert slow.duration >= 3 * fastest.minimum - 1e-9 and slow.minimum == fastest.minimum


@pytest.mark.parametrize("path, duration, why", [
    ([[0.1] * 6, [0.1] * 6], 0.0, "does not move"),
    ([[0.1] * 6], 0.0, "does not move"),
    ([[0.0] * 6, [np.nan] * 6], 0.0, "NaN"),
    ([[0.0] * 6, [0.0, 0.0, 3.5, 0.0, 0.0, 0.0]], 0.0, "past the UR limits"),
    ([[0.0] * 6, [1.0] + [0.0] * 5], 400.0, "over the 300 s"),
])
def test_paths_that_cannot_be_timed_raise(path, duration, why):
    """A path that does not move, is not finite, leaves the limits, or would last over 300 s is refused."""
    with pytest.raises(RetimeError, match=why):
        retime(path, duration)


# --- --- --- --- --- what the controller runs: the cubic between samples (review M4) --- --- --- --- ---

#: The real B20_R_home plan of the headless chain (tamp, purged process): 76 rows of Cindy's 12 joints.
B20_R_HOME = REPO / "test" / "b20_r_home_plan.json"


def executed(timed, points: int = 21) -> tuple[float, float, np.ndarray]:
    """What the controller runs between samples: the cubic Hermite through each sample's position and velocity.

    Returns its largest acceleration (exact: linear in a segment), its largest speed, and dense points on it.
    """
    p, v = timed.positions, timed.velocities
    h = timed.duration / (len(p) - 1)
    dp = p[1:] - p[:-1]
    a0 = (6 * dp - h * (4 * v[:-1] + 2 * v[1:])) / h ** 2
    a1 = (-6 * dp + h * (2 * v[:-1] + 4 * v[1:])) / h ** 2
    t = np.linspace(0.0, 1.0, points)[:, None, None]
    speed = (v[:-1] * (1 - 4 * t + 3 * t ** 2) + v[1:] * (3 * t ** 2 - 2 * t) + dp / h * (6 * t - 6 * t ** 2))
    position = (p[:-1] * (2 * t ** 3 - 3 * t ** 2 + 1) + h * v[:-1] * (t ** 3 - 2 * t ** 2 + t)
                + p[1:] * (3 * t ** 2 - 2 * t ** 3) + h * v[1:] * (t ** 3 - t ** 2))
    return (float(max(np.max(np.abs(a0)), np.max(np.abs(a1)))), float(np.max(np.abs(speed))),
            position.reshape(-1, p.shape[1]))


def max_norm_off(points: np.ndarray, path: np.ndarray) -> float:
    """The largest max-norm distance of the points from the path's polyline (each projected on a nearest segment)."""
    a, b = path[:-1][None], path[1:][None]
    q = points[:, None]
    t = np.clip(np.sum((q - a) * (b - a), axis=2) / np.sum((b - a) ** 2, axis=2), 0.0, 1.0)
    return float(np.max(np.min(np.max(np.abs(q - (a + t[..., None] * (b - a))), axis=2), axis=1)))


def assert_runs_within_limits(path: np.ndarray, timed) -> None:
    """The cubic the controller runs keeps the split acceleration, the speed limit, and CORNER_CUT off the path."""
    acceleration, speed, points = executed(timed)
    assert acceleration <= SPLIT_ACCELERATION + 1e-9 and acceleration <= TRAJECTORY_MAX_JOINT_ACCELERATION
    assert speed <= TRAJECTORY_MAX_JOINT_SPEED
    assert max_norm_off(points, path) <= CORNER_CUT


@pytest.mark.parametrize("dimensions", [6, 12])
@pytest.mark.parametrize("dense", [False, pytest.param(True, marks=pytest.mark.slow)])
def test_the_executed_cubic_of_random_paths_keeps_the_limits(dimensions, dense):
    """At full speed and slower, the cubic between samples of 25 seeded paths keeps the limits and the path."""
    for seed in SEEDS:
        path = random_path(seed, dimensions)
        if dense:
            path = densified(path)
        for asked in (0.0, float(np.random.default_rng(seed + 2000).uniform(1.0, 60.0))):
            assert_runs_within_limits(path, retime(path, asked))


def test_the_executed_cubic_of_the_real_way_home_keeps_the_limits():
    """The real B20_R_home plan, at full speed and at 10 s asked: the cubic keeps the limits and the planned path."""
    rows = np.array(json.loads(B20_R_HOME.read_text())["rows"])
    for asked in (0.0, 10.0, 40.0):
        timed = retime(rows, asked)
        assert_runs_within_limits(rows, timed)
        assert np.array_equal(timed.positions[0], rows[0]) and np.array_equal(timed.positions[-1], rows[-1])


@pytest.mark.parametrize("spacing", [0.02, SPACING])
def test_a_gentle_bend_is_no_stop_at_a_fine_spacing(spacing):
    """A 5.7° bend is taken without stopping, every 0.02 s as at the default spacing; the cubic keeps the limits."""
    path = np.zeros((3, 6))
    path[1, 0], path[2, 0], path[2, 1] = 1.0, 2.0, 0.1
    timed = retime(path, spacing=spacing)
    assert timed.stops == (0, 2)
    acceleration, _speed, points = executed(timed)
    assert acceleration <= SPLIT_ACCELERATION + 1e-9 and max_norm_off(points, path) <= CORNER_CUT


#: A real held transfer: B35_J_transfer as tamp's roadmap planned it on the fake lab, 184 rows of Cindy's 12 joints.
B35_J_TRANSFER = REPO / "test" / "b35_j_transfer_plan.json"


@pytest.mark.safety
def test_a_dense_held_transfer_runs_without_stopping():
    """B35_J_transfer (24 stops in 28.2 s with rest-to-rest runs) runs through: no stop, faster, within the limits."""
    rows = np.array(json.loads(B35_J_TRANSFER.read_text())["rows"])
    for asked in (0.0, 10.0, 40.0):
        timed = retime(rows, asked)
        assert timed.stops == (0, len(rows) - 1) and timed.minimum < 21.0
        assert np.all(np.max(np.abs(timed.velocities[1:-1]), axis=1) > 0.0)
        assert_runs_within_limits(rows, timed)


@pytest.mark.parametrize("spacing", [0.1, 0.2])
def test_coarser_samples_keep_the_cubic_on_the_path_or_are_refused(spacing):
    """Sampled every 0.1 or 0.2 s, the cubic of 25 corner paths, measured densely, stays within CORNER_CUT."""
    for seed in SEEDS:
        path = random_path(seed, 6)
        try:
            timed = retime(path, spacing=spacing)
        except RetimeError:
            continue
        _acceleration, _speed, points = executed(timed, points=101)
        assert max_norm_off(points, path) <= CORNER_CUT, seed


def test_a_long_dense_run_after_a_slow_zigzag_keeps_the_checks_memory_small():
    """A slow tight zigzag, then 5,000 rows 0.2 mrad apart: the corner check stays under 100 MB (bounded batches)."""
    path = np.zeros((400, 12))
    path[:, 0] = np.arange(400) * 1e-3
    path[1::2, 1] = 1e-3
    path = np.vstack([path, path[-1] + np.outer(np.arange(1, 5001) * 2e-4, np.r_[1.0, np.zeros(11)])])
    tracemalloc.start()
    try:
        timed = retime(path)
        peak = tracemalloc.get_traced_memory()[1]
    finally:
        tracemalloc.stop()
    assert peak < 100e6 and np.array_equal(timed.positions[-1], path[-1])


def test_the_hard_check_measures_the_cubic_not_only_the_samples():
    """Samples standing still with a velocity: every sampled limit holds, yet the cubic swings: refused."""
    rows = np.zeros((2, 6))
    rows[1, 0] = 0.01
    count, spacing = 11, 0.2
    positions = np.linspace(rows[0], rows[1], count)
    velocities = np.zeros_like(positions)
    velocities[1:-1, 0] = 0.4
    timed = Retimed(positions, velocities, (count - 1) * spacing, (count - 1) * spacing, (0, 1))
    speed, acceleration = sampled_limits(positions, timed.duration, velocities)
    assert speed <= TRAJECTORY_MAX_JOINT_SPEED and acceleration <= TRAJECTORY_MAX_JOINT_ACCELERATION
    with pytest.raises(RetimeError, match="over the arm's limits"):
        _check(timed, rows, 0.0, spacing)


@pytest.mark.slow
def test_short_straight_moves_keep_the_limits():
    """Straight moves of 0.05-40° on one and two joints, at full speed and over 1 s: the cubic keeps the limits."""
    path = np.zeros((2, 6))
    for degrees in np.arange(0.05, 40.0, 0.05):
        for shape in ([1, 0, 0, 0, 0, 0], [1, 0.5, 0, 0, 0, 0]):
            path[1] = np.radians(degrees) * np.array(shape)
            for asked in (0.0, 1.0):
                assert_runs_within_limits(path, retime(path, asked))


if __name__ == "__main__":
    RANDOM_PATHS.write_text(json.dumps({str(dimensions): [searched_path(seed, dimensions).tolist() for seed in SEEDS]
                                        for dimensions in (6, 12)}) + "\n")


def test_a_stretched_timing_runs_the_same_curve_slower():
    """`lasting` keeps the samples: the cubic passes the same points, its acceleration over the stretch squared."""
    rows = np.array(json.loads(B35_J_TRANSFER.read_text())["rows"])
    fastest = retime(rows)
    slow = fastest.lasting(3.0 * fastest.duration)
    assert np.array_equal(slow.positions, fastest.positions) and slow.duration == 3.0 * fastest.duration
    fast_acceleration, _speed, fast_points = executed(fastest)
    slow_acceleration, _speed, slow_points = executed(slow)
    assert np.allclose(slow_points, fast_points, atol=1e-12)
    assert np.isclose(slow_acceleration, fast_acceleration / 9.0)
    # * Never faster than the fastest timing, from any stretch; never over 300 s.
    assert fastest.lasting(0.5 * fastest.duration).duration == slow.lasting(0.0).duration == fastest.minimum
    with pytest.raises(RetimeError, match="300 s"):
        fastest.lasting(301.0)
    asked = retime(rows, 40.0)
    assert asked.duration == 40.0 and np.allclose(asked.velocities, fastest.lasting(40.0).velocities)
