"""The wiggle store: its records read from run folders, the newest per robot, and whether it holds for the arms now."""

from __future__ import annotations

import json
import math
from dataclasses import replace

import pytest

from husky_assembly_teleop.shared.assembly_planning.joints import arm_joint_names
from husky_assembly_teleop.shared.base_wiggle.run import WiggleRun, save_run
from husky_assembly_teleop.shared.base_wiggle.store import (JOINT_TOLERANCE, MAX_AGE, WiggleRecord, WiggleStore,
                                                            arms_moved, holding, measured_arms)
from husky_assembly_teleop.shared.base_wiggle.wiggle import WiggleEstimate, WiggleSettings

SERIAL = "a200-0806"
#: Cindy's arms in a carry pose, UR order.
LEFT = [-1.53, -0.03, -2.77, -1.92, -0.02, 1.58]
RIGHT = [1.53, -3.15, 2.78, -1.30, 0.03, -1.58]
ARMS = {"left_ur_arm": dict(zip(arm_joint_names("left_ur_arm"), LEFT)),
        "right_ur_arm": dict(zip(arm_joint_names("right_ur_arm"), RIGHT))}
#: 7 Dec 2026, 15:39:49 local (UTC+1), in seconds since the epoch.
STARTED, AT = "2026-12-07T15:39:49+0100", 1796654389.0


def found(centre: float = -0.128, efficiency: float = 1.1) -> WiggleEstimate:
    """An estimate with this turning centre and steering efficiency, no doubt."""
    return WiggleEstimate(turning_centre=centre, left=centre, right=centre, r2=0.9, left_offset=0.0,
                          steering_efficiency=efficiency, x_icr=centre * efficiency, turned_left=1.7, turned_right=1.7,
                          steps=20, problem="")


def run(outcome: str = "done", started: str = STARTED, estimate: WiggleEstimate | None = None,
        serial: str = SERIAL) -> WiggleRun:
    """A finished run of Cindy in the carry pose."""
    estimate = estimate if estimate is not None else found() if outcome == "done" else None
    return WiggleRun(serial, WiggleSettings(), outcome=outcome, estimate=estimate, arms=ARMS, started=started)


def record(**changes) -> WiggleRecord:
    """The record of `run(**changes)`."""
    return WiggleRecord.from_description(run(**changes).description())


def test_a_record_reads_back_what_a_run_saved(tmp_path):
    """experiment.json holds the record: robot, time (with its offset), settings, arms, outcome and estimate."""
    folder = save_run(tmp_path, run(), recording=False)
    read = WiggleRecord.from_description(json.loads((folder / "experiment.json").read_text()), folder)
    assert read.serial == SERIAL and read.time == AT and read.folder == folder and not read.simulated
    assert read.settings == WiggleSettings() and read.arms == ARMS and read.outcome == "done"
    assert read.estimate == found() and read.measured
    assert not list(folder.glob("recording.*"))


def test_a_record_without_turning_reads_nan_and_is_not_measured():
    """Null values in the file read as NaN."""
    nothing = replace(found(), turning_centre=math.nan, x_icr=math.nan, problem="no turning recorded")
    read = record(estimate=nothing)
    assert math.isnan(read.estimate.turning_centre) and not read.measured


def test_the_store_loads_the_done_wiggles_skips_the_rest_and_says_which_it_could_not_read(tmp_path):
    """Done runs kept, newest last per robot; an aborted one not; broken json skipped with a log line."""
    older = save_run(tmp_path, run(started="2026-12-07T15:21:36+0100", estimate=found(0.007, 0.975)))
    newer = save_run(tmp_path, run())
    save_run(tmp_path, run(outcome="aborted: turned -60° from the start"))
    save_run(tmp_path, run(serial="a200-0804", started="2026-12-07T10:00:00+0100"))
    broken = tmp_path / SERIAL / "20261207_160000_wiggle_real"
    broken.mkdir()
    (broken / "experiment.json").write_text("{not json")
    logs = []
    store = WiggleStore()
    assert store.load(tmp_path, logs.append) == 3
    assert [wiggle.folder for wiggle in store.of(SERIAL)] == [older, newer]
    assert store.latest(SERIAL).folder == newer and store.latest("a200-0804").serial == "a200-0804"
    assert store.latest("a200-0805") is None and store.of("a200-0805") == []
    assert len(logs) == 1 and str(broken) in logs[0]


def test_add_keeps_done_wiggles_in_time_order():
    """A wiggle added keeps its place by time; one not done is not kept."""
    store = WiggleStore()
    store.add(record())
    store.add(record(started="2026-12-07T15:00:00+0100"))
    store.add(record(outcome="stopped"))
    assert [wiggle.started for wiggle in store.of(SERIAL)] == ["2026-12-07T15:00:00+0100", STARTED]


@pytest.mark.safety
def test_a_wiggle_holds_for_the_same_arms_within_the_age():
    """Arms as then, an hour later: it holds, nothing moved."""
    held = holding(record(), AT + 3600.0, ARMS, simulated=False)
    assert held.holds and held.problem == "" and held.moved == 0.0


@pytest.mark.safety
def test_a_wiggle_holds_for_joints_within_the_tolerance_and_not_beyond():
    """The right elbow 2.9° off still holds; 3.1° off does not, and says which joint."""
    moved = {arm: dict(joints) for arm, joints in ARMS.items()}
    moved["right_ur_arm"]["right_ur_arm_elbow_joint"] += math.radians(2.9)
    assert holding(record(), AT, moved, False).holds
    moved["right_ur_arm"]["right_ur_arm_elbow_joint"] += math.radians(0.2)
    held = holding(record(), AT, moved, False)
    assert not held.holds and held.problem == "the arms moved since the last wiggle (right elbow 3° off)"
    assert held.moved == pytest.approx(math.radians(3.1)) and held.moved > JOINT_TOLERANCE


@pytest.mark.safety
@pytest.mark.parametrize("wiggle, now, arms, simulated, problem", [
    (None, AT, ARMS, False, "no wiggle stored"),
    ("no centre", AT, ARMS, False, "the last wiggle measured no turning centre"),
    ("doubt", AT, ARMS, False, "the last wiggle is in doubt: left and right differ by 4.0 cm"),
    ("ok", AT + MAX_AGE + 60.0, ARMS, False, "the last wiggle is 12.0 h old (at most 12 h)"),
    ("ok", AT - 60.0, ARMS, False, "the last wiggle's time is later than this computer's clock"),
    ("ok", AT, {**ARMS, "left_ur_arm": None}, False, "left_ur_arm not measured now"),
    ("ok", AT, {"right_ur_arm": ARMS["right_ur_arm"]}, False, "left_ur_arm not measured now"),
    ("ok", AT, ARMS, True, "the last wiggle was on a real base"),
])
def test_a_wiggle_does_not_hold(wiggle, now, arms, simulated, problem):
    """None stored, no turning centre, in doubt, too old (or from the future), an arm not measured now, a sim base."""
    if wiggle == "no centre":
        wiggle = record(estimate=replace(found(), turning_centre=math.nan))
    elif wiggle == "doubt":
        wiggle = record(estimate=replace(found(), problem="left and right differ by 4.0 cm"))
    elif wiggle == "ok":
        wiggle = record()
    held = holding(wiggle, now, arms, simulated)
    assert not held.holds and held.problem == problem


@pytest.mark.safety
def test_an_arm_not_measured_at_the_wiggle_never_holds():
    """Its joints then unknown: whatever they are now, the wiggle does not hold."""
    then = replace(record(), arms={**ARMS, "right_ur_arm": None})
    assert holding(then, AT, ARMS, False).problem == "right_ur_arm not measured at the last wiggle"
    changed = {**ARMS, "right_ur_arm": {"x": 0.0}}
    assert arms_moved(ARMS, changed)[2] == "right_ur_arm's joints differ from the last wiggle's"


@pytest.mark.safety
def test_only_the_newest_wiggle_counts():
    """An older wiggle that would hold does not, once a newer one without a turning centre is stored."""
    store = WiggleStore()
    store.add(record(started="2026-12-07T15:00:00+0100"))
    assert holding(store.latest(SERIAL), AT, ARMS, False).holds
    store.add(record(estimate=replace(found(), x_icr=math.nan)))
    assert holding(store.latest(SERIAL), AT, ARMS, False).problem == "the last wiggle measured no turning centre"


@pytest.mark.safety
def test_the_newest_wiggle_of_a_simulated_or_a_real_base():
    """A newer sim wiggle does not hide the real base's: each kind has its own newest."""
    store = WiggleStore()
    store.add(record(started="2026-12-07T15:00:00+0100"))
    store.add(replace(record(), simulated=True))
    assert store.latest(SERIAL).simulated and store.latest(SERIAL, True).simulated
    real = store.latest(SERIAL, False)
    assert not real.simulated and real.started == "2026-12-07T15:00:00+0100"
    assert holding(real, AT, ARMS, False).holds


@pytest.mark.parametrize("arms", [None, [1.0], {"left_ur_arm": 1.0}])
def test_a_damaged_arm_joints_entry_is_skipped_on_load(arms, tmp_path):
    """An experiment.json edited by hand so its arm joints are not each arm's joints: skipped, with a log line."""
    folder = save_run(tmp_path, run(), recording=False)
    path = folder / "experiment.json"
    path.write_text(json.dumps({**json.loads(path.read_text()), "arm_joints": arms}))
    logs = []
    assert WiggleStore().load(tmp_path, logs.append) == 0
    assert len(logs) == 1 and "TypeError" in logs[0] and "arm_joints" in logs[0]


def test_measured_arms_from_a_robots_joints():
    """An arm with a joint not measured, or missing, is None."""
    joints = {**ARMS["left_ur_arm"], **ARMS["right_ur_arm"]}
    assert measured_arms(joints, frozenset(), ARMS) == ARMS
    assert measured_arms(joints, {"left_ur_arm_wrist_3_joint"}, ARMS)["left_ur_arm"] is None
    assert measured_arms(ARMS["left_ur_arm"], frozenset(), ARMS)["right_ur_arm"] is None
