"""The wiggle on a robot: its commands, its stops with a zero twist, and its estimate from what it recorded."""

from __future__ import annotations

import asyncio
import math
from contextlib import contextmanager
from types import SimpleNamespace

import numpy as np
import pytest

from husky_assembly_teleop.robot_interface.base import FollowerState
from husky_assembly_teleop.robot_interface.mocap_state import POSE_TIMEOUT
from husky_assembly_teleop.shared.base_wiggle import run as run_module
from husky_assembly_teleop.shared.base_wiggle.run import COAST, RAMP_DOWN, WiggleRun, checked_angle, run_wiggle
from husky_assembly_teleop.shared.base_wiggle.wiggle import WiggleSettings, command_at
from husky_assembly_teleop.world.clearance import BASE_DRIVE, Clearance, ClearanceRefused
from husky_assembly_teleop.world.lab import floor_id
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.scene import Scene

pytestmark = pytest.mark.safety

SERIAL = "a200-0806"
#: Seconds into the run a test's cause comes.
CAUSE_AT = 3.0


def run_with(lab, at=None, cancel_at: float | None = None,
             settings: WiggleSettings = WiggleSettings()) -> tuple[WiggleRun, asyncio.Task]:
    """Run a wiggle in the lab's context as a task of its plugin.

    Args:
        lab: From `wiggle_lab`.
        at: Called every tick with the seconds since the task started, to change the world.
        cancel_at: Cancel the task this many seconds after it started, as Stop or a soft stop would.
        settings: The wiggle's.
    """
    ctx, run = lab.ctx, WiggleRun(SERIAL, settings)
    start, step = ctx.t, ctx.step

    def tick(t: float) -> None:
        step(t)
        if at is not None:
            at(t - start)

    ctx.step = tick

    async def scenario() -> asyncio.Task:
        task = ctx.spawn("wiggle", run_wiggle(ctx, run))
        while not task.done():
            if cancel_at is not None and ctx.t - start >= cancel_at:
                task.cancel()
            await asyncio.sleep(0)
        return task

    return run, asyncio.run(scenario())


def twists(lab) -> list[tuple[float, float]]:
    """Every twist published to the base, (v, ω)."""
    return [(message.linear.x, message.angular.z) for message in lab.base._cmd_vel.sent]


def turning_sent(lab) -> bool:
    """Whether any twist that turns went out."""
    return any(twist != (0.0, 0.0) for twist in twists(lab))


def test_a_wiggle_follows_its_schedule_and_measures_the_turning_centre(wiggle_lab):
    """Done: every command the schedule's or a turn ended early, a zero twist last, and the centre measured.

    The recording runs 1 s past the zero twist.
    """
    lab = wiggle_lab(centre=-0.1, efficiency=0.9)
    run, _ = run_with(lab)
    assert run.outcome == "done"
    rec, settings = run.recording, run.settings
    times, sent = rec.times(f"{SERIAL}_twist.command"), rec.values(f"{SERIAL}_twist.command")
    # * Within a microsecond: the times are rounded to nanoseconds, the phases end on ticks.
    assert all(v == 0.0 and w in {0.0, *(command_at(settings, t - times[0] + d)[1] for d in (-1e-6, 1e-6))}
               for t, (v, w) in zip(times[:-1], sent[:-1]))
    assert twists(lab)[-1] == (0.0, 0.0) and max(w for _, w in twists(lab)) == pytest.approx(settings.rate)
    assert rec.times(f"{SERIAL}_mocap.floor_pose")[-1] - times[-1] >= RAMP_DOWN - 0.15
    found = run.estimate
    assert found.turning_centre == pytest.approx(-0.1, abs=0.005) and not found.problem
    assert found.steering_efficiency == pytest.approx(0.9, abs=0.05)
    assert found.x_icr == pytest.approx(-0.09, abs=0.01)
    assert run.arms["left_ur_arm"]["left_ur_arm_shoulder_pan_joint"] == -1.54
    assert lab.robot.lease_slot.lease is None, "its own lease given back"


def test_a_robot_turning_about_its_tracked_point_measures_zero(wiggle_lab):
    """No offset: a turning centre of about 0, the robot back at its start heading."""
    lab = wiggle_lab()
    run, _ = run_with(lab)
    assert run.outcome == "done" and run.estimate.turning_centre == pytest.approx(0.0, abs=0.002)
    assert math.remainder(lab.driver.pose[2] - 0.3, 2 * math.pi) == pytest.approx(0.0, abs=math.radians(2.0))


def test_a_robot_turning_15_percent_fast_is_not_aborted(wiggle_lab):
    """Turning 15 % faster than commanded, as Cindy does ~10 % in a carry pose: the wiggle ends done."""
    lab = wiggle_lab(centre=-0.13, efficiency=1.15)
    run, _ = run_with(lab)
    assert run.outcome == "done" and run.estimate.steering_efficiency == pytest.approx(1.15, abs=0.02)


@pytest.mark.parametrize("efficiency", [1.0, 1.55, 2.0])
def test_a_robot_turning_faster_than_commanded_turns_no_further(wiggle_lab, efficiency):
    """At up to twice the turn rate commanded, each turn still ends at its measured heading.

    As Cindy's 1.53 with her arms out in front: a few degrees past it at most, the robot ends at its start heading and
    the estimate is right.
    """
    lab = wiggle_lab(centre=-0.2, efficiency=efficiency, delay=COAST)
    settings, headings = WiggleSettings(), []
    run, _ = run_with(lab, lambda _seconds: headings.append(lab.driver.pose[2] - 0.3))
    assert run.outcome == "done" and not run.estimate.problem
    assert run.estimate.turning_centre == pytest.approx(-0.2, abs=0.005)
    assert run.estimate.steering_efficiency == pytest.approx(efficiency, abs=0.03)
    # * Past the heading by what it coasts over the commanded rate, and a tick's turn (the tick is 0.1 s here).
    past = (efficiency - 1.0) * settings.rate * COAST + efficiency * settings.rate * 0.1 + 1e-9
    assert max(headings) <= settings.angle + past and min(headings) >= -settings.angle - past
    assert max(headings) > settings.angle - math.radians(4.0) and min(headings) < -settings.angle + math.radians(4.0)
    assert abs(headings[-1]) <= past


def test_the_sweep_checks_exactly_the_headings_the_run_may_reach(monkeypatch):
    """The poses the sweep checks reach `checked_angle` each way from the start heading, the abort's limit."""
    checked, synced = [], []

    class World:
        def sync(self, scene):
            self.scene = scene

        def path_hit(self, own, poses, margin):
            checked.append(poses)
            synced.append((self.scene, margin))

        def close(self):
            pass

    monkeypatch.setattr(run_module, "BaseCollisionWorld", World)
    monkeypatch.setattr(run_module, "clearance_problem", lambda robot: "")
    monkeypatch.setattr(run_module, "with_stand_ins", lambda scene, own: SimpleNamespace(scene=scene))
    robot = SimpleNamespace(base=SimpleNamespace(position=(0.0, 0.0, 0.0), orientation=(0.0, 0.0, 0.0, 1.0)))
    floor = SimpleNamespace(id=floor_id("obstacles"), label="floor")
    # * A process body's scene id has the process plugin's prefix; its label is its id in the process.
    ground = SimpleNamespace(id="process/ground/WG0", label="ground/WG0")
    snapshot = Scene(tick=0, time=0.0, bodies={floor.id: floor, ground.id: ground}, world_poses={},
                     robots={robot_id(SERIAL): robot})
    settings = WiggleSettings(angle=math.radians(60.0))
    assert run_module.sweep_problem(snapshot, SERIAL, settings) == ""
    # * Twice: without the floor and the process's ground at the full margin, then with them at the stop.
    assert [(list(scene.bodies), round(margin, 3)) for scene, margin in synced] == [
        ([], round(BASE_DRIVE.stop + 2 * run_module.MAX_CENTRE * math.sin(checked_angle(settings) / 2), 3)),
        ([floor.id, ground.id], BASE_DRIVE.stop)]
    yaw = checked[0][:, 2]
    assert yaw.max() == pytest.approx(checked_angle(settings)) and yaw.min() == pytest.approx(-checked_angle(settings))


@pytest.mark.parametrize("cause, outcome", [("estop", "aborted: the e-stop is engaged"),
                                            ("mocap", "aborted: mocap lost"),
                                            ("controller", "not driven: platform_velocity_controller is not active")])
def test_a_wiggle_stops_with_a_zero_twist(wiggle_lab, cause, outcome):
    """The e-stop, mocap lost or the velocity controller stopping ends it at once: a zero twist last, no estimate."""
    lab = wiggle_lab()

    def at(seconds: float) -> None:
        if seconds >= CAUSE_AT:
            if cause == "estop":
                lab.base.state.estopped = True
            elif cause == "mocap":
                lab.driver.live = False
            else:
                lab.base.state.controllers.active = None

    run, _ = run_with(lab, at)
    assert run.outcome.startswith(outcome) and run.estimate is None
    assert twists(lab)[-1] == (0.0, 0.0) and turning_sent(lab)
    # * One twist a tick, none after the cause but for the ticks mocap takes to count as lost; two zeros at the end.
    assert len(twists(lab)) <= (CAUSE_AT + POSE_TIMEOUT) / 0.1 + 6


@pytest.mark.parametrize("when", [0.5, 5.0])
def test_a_cancel_sends_a_zero_twist(wiggle_lab, when):
    """Stop or a soft stop cancels the task: a zero twist goes out, the outcome is "stopped", no estimate."""
    lab = wiggle_lab()
    run, task = run_with(lab, cancel_at=when)
    assert task.cancelled() and run.outcome == "stopped" and run.estimate is None
    assert twists(lab)[-1] == (0.0, 0.0) and lab.robot.lease_slot.lease is None


def test_a_soft_stop_mid_run_refuses_the_next_twist(wiggle_lab):
    """Soft stopped before its task is cancelled: the next twist is refused, a zero one goes out."""
    lab = wiggle_lab()

    def at(seconds: float) -> None:
        if seconds >= CAUSE_AT:
            lab.robot.soft_stop_latch.stopped = True

    run, _ = run_with(lab, at)
    assert run.outcome.startswith("aborted: robot 0806 is soft stopped") and run.estimate is None
    assert twists(lab)[-1] == (0.0, 0.0)


def test_a_start_the_clearance_cannot_check_sends_nothing(wiggle_lab):
    """A clearance that cannot check the robot (an arm not measured): "not sent", no turning twist ever."""
    lab = wiggle_lab()

    @contextmanager
    def cannot_check(*_args, **_options):
        raise ClearanceRefused("robot 0806 cannot be checked for clearance: left_ur_arm not measured")
        yield

    lab.ctx.clearance = cannot_check
    run, _ = run_with(lab)
    assert run.outcome.startswith("not sent: robot 0806 cannot be checked") and run.estimate is None
    assert not turning_sent(lab)


def test_a_start_too_close_is_refused_before_anything_is_sent(wiggle_lab):
    """Nothing, not even a zero twist, goes out before the first check, which finds it too close (`refuse_first`)."""
    lab = wiggle_lab()
    asked, before = [], []

    @contextmanager
    def first_check_fails(serials, margin, **options):
        asked.append(Clearance(tuple(serials), margin, refuse_first=options["refuse_first"], checked=False))
        yield asked[-1]

    def refuse(seconds: float) -> None:
        if seconds >= 0.5 and asked and not asked[-1].refused:
            before.append(len(twists(lab)))
            asked[-1].problem, asked[-1].refused = "0806 is 3 cm from wall", True
            next(iter(lab.ctx._tasks)).cancel()

    lab.ctx.clearance = first_check_fails
    run, task = run_with(lab, refuse)
    assert task.cancelled() and run.outcome == "not sent: starts too close (0806 is 3 cm from wall)"
    assert before == [0] and not turning_sent(lab) and run.estimate is None


def test_the_clearance_is_strict_about_the_arms_and_not_against_itself(wiggle_lab):
    """Every arm must be measured (no unknown arms); arms holding still are not checked against the robot."""
    lab = wiggle_lab()
    run, _ = run_with(lab)
    clearance = lab.ctx.clearances[0]
    assert run.outcome == "done" and clearance.unknown_arms == () and not clearance.check_self
    assert clearance.refuse_first and clearance.margin == BASE_DRIVE.stop


def test_a_robot_leased_elsewhere_is_not_driven(wiggle_lab):
    """Another holder's lease: "not sent", and nothing at all published to its robot."""
    lab = wiggle_lab()
    lease = lab.ctx.take_lease([SERIAL], "something else")
    run, _ = run_with(lab)
    lease.release()
    assert run.outcome.startswith("not sent: robot 0806 is leased by") and twists(lab) == []


def test_a_caller_holding_the_lease_keeps_it(wiggle_lab):
    """The caller's lease is used, not given back."""
    lab = wiggle_lab()
    lease = lab.ctx.take_lease([SERIAL], "assembly guide")
    with lease.use():
        run, _ = run_with(lab)
    assert run.outcome == "done" and lab.robot.lease_slot.lease is lease


def test_turning_lost_early_is_not_made_up_past_the_angle(wiggle_lab):
    """The base ignores the first left turn: the right turn ends at its measured heading, not at -90°."""
    lab = wiggle_lab()
    settings, headings = WiggleSettings(), []

    def at(seconds: float) -> None:
        lab.driver.deaf = seconds < 4.0
        headings.append(lab.driver.pose[2] - 0.3)

    run, _ = run_with(lab, at)
    assert run.outcome == "done" and max(headings) == 0.0
    assert -settings.angle <= min(headings) < -settings.angle + settings.rate * (COAST + 0.1)


def test_a_turn_past_the_checked_sweep_is_stopped(wiggle_lab):
    """A base turning twice as fast and on for 0.7 s after its commands passes the checked angle: stopped there."""
    lab = wiggle_lab(efficiency=2.0, delay=0.7)
    settings = WiggleSettings()
    limit = checked_angle(settings)
    stopped = []

    def at(_seconds: float) -> None:
        if twists(lab)[-1:] == [(0.0, 0.0)] and len(twists(lab)) > 20 and abs(lab.driver.pose[2] - 0.3) > limit:
            stopped.append(lab.driver.pose[2] - 0.3)

    run, _ = run_with(lab, at)
    assert run.outcome.startswith("aborted: turned ")
    assert run.outcome.endswith(f"from the start, past the checked ±{math.degrees(limit):.0f}°")
    assert twists(lab)[-1] == (0.0, 0.0) and run.estimate is None and stopped


def test_a_follower_driving_a_path_is_not_fought(wiggle_lab):
    """The follower reports following (another monitor's path): nothing sent, nothing published."""
    lab = wiggle_lab()
    lab.base.state.follower = FollowerState(
        controller="pure_pursuit", state="following", reason="", path_id=3, timed=False, piece=0, piece_count=1,
        turning=False, progress=0.1, reference=np.zeros(3), lookahead=np.zeros(2), cross_track_error=0.0,
        along_track_error=math.nan, yaw_error=0.0, command=np.zeros(2), update_time=lab.ctx.t, stamp=lab.ctx.t)
    run, _ = run_with(lab)
    assert run.outcome == "not sent: the follower is following a path" and twists(lab) == []


@pytest.mark.parametrize("settings", [WiggleSettings(angle=0.0), WiggleSettings(rate=-0.2)])
def test_settings_that_cannot_run_send_nothing(wiggle_lab, settings):
    """A zero angle or a negative turn rate: "not sent", no exception, nothing published."""
    lab = wiggle_lab()
    run, _ = run_with(lab, settings=settings)
    assert run.outcome.startswith("not sent: the angle and turn rate must be above 0") and twists(lab) == []


def test_the_lease_is_held_through_the_ramp_down(wiggle_lab):
    """After the last command, while it records the robot slowing down, nothing else may command it."""
    lab = wiggle_lab()
    held = []

    def at(_seconds: float) -> None:
        held.append(lab.robot.lease_slot.lease is not None and twists(lab)[-1:] == [(0.0, 0.0)])

    run, _ = run_with(lab, at)
    # * The run's last ticks are the ramp-down's.
    assert run.outcome == "done" and all(held[-round(RAMP_DOWN / 0.1 - 2):])


def test_an_unexpected_error_while_driving_still_stops_the_base(wiggle_lab, monkeypatch):
    """Whatever raises inside the drive, a zero twist goes out last."""
    lab = wiggle_lab()

    def failing(_orientation):
        if turning_sent(lab):
            raise RuntimeError("a bug")
        return 0.0

    monkeypatch.setattr(run_module, "yaw_from_xyzw", failing)
    _, task = run_with(lab)
    assert isinstance(task.exception(), RuntimeError) and turning_sent(lab) and twists(lab)[-1] == (0.0, 0.0)
