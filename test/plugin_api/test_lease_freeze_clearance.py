"""Leases, freezes and clearances in a plugin's context: leases carry its name, freezes and clearances cancel tasks."""

from __future__ import annotations

import asyncio
from types import SimpleNamespace

import numpy as np
import pytest
from robot_fakes import Log, fake_arm

from husky_assembly_teleop.plugin_api.context import PluginContext
from husky_assembly_teleop.robot_interface.robot_lease import LeaseSlot, NotLeased
from husky_assembly_teleop.world.clearance import ALL_ARMS, Clearance, ClearanceRefused
from husky_assembly_teleop.world.freeze import WorldMoved, take_basis
from scaffolding_assembly_core.geometry import Pose
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.robot import RobotObject
from scaffolding_assembly_core.scene import Scene
from husky_assembly_teleop.world.measured import WorldState

pytestmark = pytest.mark.safety

NOW = 100.0


#: Robot 0805's arm joints, for its model in the snapshot.
ARM_JOINTS = ("ur_arm_shoulder_pan_joint", "ur_arm_elbow_joint")


def _context(unmeasured: frozenset = frozenset()) -> tuple[PluginContext, WorldState, Log]:
    """A context for plugin "executor" over robot 0805 with one arm, at ROS time NOW, logging into the Log.

    The snapshot has 0805 tracked, with `unmeasured` joints not known.
    """
    world, log = WorldState(), Log()
    world.robots["0805"] = SimpleNamespace(arms={"ur_arm": fake_arm(now=NOW)}, lease_slot=LeaseSlot("0805"), lease=None,
                                           parked=False)
    # * The monitor's log functions also take the source, here the plugin's name.
    monitor = SimpleNamespace(world=world, now=lambda: NOW, log_warn=lambda text, _source: log.warning(text),
                              log_info=lambda text, _source: log.info(text),
                              log_error=lambda text, _source: log.error(text),
                              timer=SimpleNamespace(timed_task=lambda _name, work: work), clearance_trips=(),
                              config=SimpleNamespace(robots=()))
    monitor.clearance_tripped = lambda trip: setattr(monitor, "clearance_trips", (*monitor.clearance_trips, trip))
    robot = RobotObject(robot_id("0805"), SimpleNamespace(movable_joints=ARM_JOINTS), Pose(), {},
                        unmeasured=unmeasured)
    scene = SimpleNamespace(snapshot=Scene(robots={robot.id: robot}))
    return PluginContext("executor", monitor, view=None, scene=scene, kinematics=None), world, log


def _turn(world: WorldState, degrees: float) -> None:
    """Turn the arm's first joint by `degrees`."""
    world.robots["0805"].arms["ur_arm"].state.joint_positions["ur_arm_shoulder_pan_joint"] += np.radians(degrees)


def test_leasing_a_parked_robot_unparks_it_with_a_warning():
    """A robot leased to move is no longer out of the way: the lease unparks it and says so."""
    ctx, world, log = _context()
    world.robots["0805"].parked = True
    with ctx.lease_robots(["0805"], "B20 home"):
        assert not world.robots["0805"].parked
    assert ("warning", "0805 no longer parked: executor leases it to move it") in log.lines


def test_a_plugins_lease_names_the_plugin():
    """The holder is "<plugin>: <label>", the plugin holds it inside the block, and a second lease is refused."""
    ctx, world, _log = _context()
    guard = world.robots["0805"].lease_slot
    with ctx.lease_robots(["0805"], "B20 home") as lease:
        assert lease.holder == "executor: B20 home" and guard.problem() is None
        with pytest.raises(NotLeased, match="robot 0805 is leased by executor: B20 home"):
            with ctx.lease_robots(["0805"], "again"):
                pass
    assert guard.lease is None


def test_a_lease_taken_across_ticks_is_given_back_when_the_plugin_stops():
    """`take_lease` keeps the robot until release; closing the plugin gives it back."""
    ctx, world, _log = _context()
    lease = ctx.take_lease(["0805"], "teleop")
    assert lease.holder == "executor: teleop" and world.robots["0805"].lease_slot.lease is lease
    ctx._close()
    assert world.robots["0805"].lease_slot.lease is None


def test_a_broken_freeze_cancels_its_task_and_says_why():
    """Within the tolerance the task runs on; past it, the next check cancels the task and logs the reason."""
    ctx, world, log = _context()
    seen = {}

    async def motion() -> None:
        with ctx.freeze(take_basis(world, NOW, arms=[("0805", "ur_arm")])) as freeze:
            seen["freeze"] = freeze
            while True:
                await ctx.next_tick()

    async def scenario() -> asyncio.Task:
        task = ctx.spawn("motion", motion())
        await asyncio.sleep(0)
        _turn(world, 0.5)
        ctx._check_freezes()
        ctx._wake_tick_waiters()
        await asyncio.sleep(0)
        assert not task.done()
        _turn(world, 1.0)
        ctx._check_freezes()
        await asyncio.gather(task, return_exceptions=True)
        return task

    task = asyncio.run(scenario())
    assert task.cancelled() and seen["freeze"].problem == "robot 0805 arm ur_arm moved 1.5 deg"
    assert "'executor: motion': robot 0805 arm ur_arm moved 1.5 deg; cancelling it" in log.text("warning")
    assert not ctx._freezes


def test_a_freeze_already_broken_refuses_at_once():
    """Moved between measuring and watching: WorldMoved before the block runs."""
    ctx, world, _log = _context()

    async def motion() -> None:
        basis = take_basis(world, NOW, arms=[("0805", "ur_arm")])
        _turn(world, 5.0)
        with ctx.freeze(basis):
            raise AssertionError("must not run")

    async def scenario() -> None:
        with pytest.raises(WorldMoved, match="moved 5.0 deg"):
            await ctx.spawn("motion", motion())

    asyncio.run(scenario())


def test_a_freeze_needs_a_task_of_its_plugin():
    """Outside a task there is nothing to cancel."""
    ctx, world, _log = _context()
    with pytest.raises(RuntimeError, match="only inside a task"):
        with ctx.freeze(take_basis(world, NOW, arms=[("0805", "ur_arm")])):
            pass


def test_a_tripped_clearance_soft_stops_the_robot_and_cancels_its_task():
    """The robot is soft stopped, the task cancelled with the reason kept and logged; a late trip changes nothing."""
    ctx, world, log = _context()
    stops = []
    world.robots["0805"].soft_stop = lambda reason="": stops.append(("0805", reason))
    seen = {}

    async def drive() -> None:
        with ctx.clearance(["0805"]) as clearance:
            seen["clearance"] = clearance
            while True:
                await ctx.next_tick()

    async def scenario() -> asyncio.Task:
        task = ctx.spawn("drive", drive())
        await asyncio.sleep(0)
        clearance, = ctx._clearances
        ctx._trip_clearance(clearance, "0805", "came within 10 cm of wall")
        await asyncio.gather(task, return_exceptions=True)
        ctx._trip_clearance(clearance, "0805", "came within 10 cm of the rack")
        return task

    task = asyncio.run(scenario())
    assert task.cancelled() and stops == [("0805", "robot 0805 came within 10 cm of wall")] and not ctx._clearances
    assert seen["clearance"].problem == "robot 0805 came within 10 cm of wall"
    assert "'executor: drive': robot 0805 came within 10 cm of wall; soft stopped it" in log.text("error")
    trip, = ctx.clearance_trips
    assert (trip.serial, trip.task, trip.problem, trip.hit) == (
        "0805", "executor: drive", "robot 0805 came within 10 cm of wall", None)


@pytest.mark.safety
def test_a_clearance_keeps_its_pair_margins_and_logs_a_pair_naming_nothing_in_the_scene():
    """A pair the scene has keeps its own margin silently; one naming a body gone is logged: it keeps the usual."""
    ctx, _world, log = _context()
    own = robot_id("0805")
    model = SimpleNamespace(movable_joints=ARM_JOINTS, links=frozenset({"ur_arm_wrist_1_link"}), tools={})
    ctx.scene.snapshot = Scene(robots={own: RobotObject(own, model, Pose(), {})})
    pairs = {frozenset((f"{own}/ur_arm_wrist_1_link", own)): 0.001, frozenset(("bars/gone",)): 0.002}
    seen = {}

    async def drive() -> None:
        with ctx.clearance(["0805"], 0.005, pair_margins=pairs) as clearance:
            seen["clearance"] = clearance

    async def scenario() -> None:
        await asyncio.gather(ctx.spawn("drive", drive()))

    asyncio.run(scenario())
    assert seen["clearance"].pair_margins == pairs
    assert log.text("warning") == ("clearance on 0805: bars/gone not in the scene, so it keeps the usual 0.5 cm, not "
                                   "its own 0.2 cm")


def test_a_refuse_first_clearance_too_close_at_its_start_is_refused_without_a_soft_stop():
    """Before its first clear check it only ends, refused; once checked, a trip soft stops as any other."""
    ctx, world, log = _context()
    stops = []
    world.robots["0805"].soft_stop = lambda reason="": stops.append(reason)

    async def drive() -> None:
        with ctx.clearance(["0805"], refuse_first=True):
            while True:
                await ctx.next_tick()

    async def scenario() -> tuple[Clearance, Clearance]:
        task = ctx.spawn("drive", drive())
        await asyncio.sleep(0)
        first, = ctx._clearances
        ctx._trip_clearance(first, "0805", "came within 10 cm of wall")
        await asyncio.gather(task, return_exceptions=True)
        task = ctx.spawn("drive", drive())
        await asyncio.sleep(0)
        second, = ctx._clearances
        second.checked = True
        ctx._trip_clearance(second, "0805", "came within 10 cm of wall")
        await asyncio.gather(task, return_exceptions=True)
        return first, second

    first, second = asyncio.run(scenario())
    assert first.refused and not second.refused and len(stops) == 1
    assert "at its start; refused, nothing sent" in log.text("warning")


def test_a_refusal_repeated_while_a_button_is_held_is_kept_and_logged_once():
    """The same refusal again (a held D-pad asking every second) adds no trip and no log line; a new reason does."""
    ctx, _world, log = _context()

    async def drive() -> None:
        with ctx.clearance(["0805"], refuse_first=True):
            while True:
                await ctx.next_tick()

    async def refuse(why: str) -> None:
        task = ctx.spawn("drive", drive())
        await asyncio.sleep(0)
        clearance, = ctx._clearances
        ctx._trip_clearance(clearance, "0805", why)
        await asyncio.gather(task, return_exceptions=True)

    async def scenario() -> None:
        for why in ("came within 10 cm of wall", "came within 10 cm of wall", "came within 10 cm of the rack"):
            await refuse(why)

    asyncio.run(scenario())
    assert [trip.problem for trip in ctx.clearance_trips] == ["robot 0805 came within 10 cm of wall",
                                                              "robot 0805 came within 10 cm of the rack"]
    assert log.text("warning").count("refused, nothing sent") == 2


def test_a_watch_is_kept_until_unwatched_and_needs_no_task():
    """`watch_clearance` keeps the watch for the monitor to check; `unwatch_clearance` drops it."""
    ctx, _world, _log = _context()
    watch = ctx.watch_clearance(["0805"], 0.01, ALL_ARMS)
    assert ctx._watches == [watch] and watch.found == {} and watch.unknown_arms == ALL_ARMS
    ctx.unwatch_clearance(watch)
    assert ctx._watches == []


def test_a_clearance_needs_a_task_of_its_plugin():
    """Outside a task there is nothing to cancel."""
    ctx, _world, _log = _context()
    with pytest.raises(RuntimeError, match="clearance\\(\\) runs only inside a task"):
        with ctx.clearance(["0805"]):
            pass


def test_a_clearance_refuses_to_start_on_a_robot_it_cannot_check():
    """Arm joints not known: a strict clearance raises before its block runs; one allowing the arm starts."""
    ctx, _world, _log = _context(unmeasured=frozenset({"ur_arm_elbow_joint"}))
    ran = []

    async def drive(**allowed) -> None:
        with ctx.clearance(["0805"], **allowed):
            ran.append(allowed)

    async def scenario():
        strict = ctx.spawn("strict", drive())
        lenient = ctx.spawn("lenient", drive(unknown_arms=ALL_ARMS))
        return await asyncio.gather(strict, lenient, return_exceptions=True)

    strict, lenient = asyncio.run(scenario())
    assert isinstance(strict, ClearanceRefused) and "ur_arm not measured" in str(strict)
    assert lenient is None and ran == [{"unknown_arms": ALL_ARMS}]


def test_another_robot_not_measured_refuses_a_clearance_unless_allowed():
    """Robot 0804 was never seen: refused; allowed, the clearance starts, logs that it stands at its default pose."""
    ctx, _world, log = _context()
    other = RobotObject(robot_id("0804"), SimpleNamespace(movable_joints=ARM_JOINTS), Pose(), {}, base_tracked=False)
    ctx.scene.snapshot.robots[other.id] = other
    kept = []

    async def drive(**allowed) -> None:
        with ctx.clearance(["0805"], **allowed) as clearance:
            kept.extend(clearance.stand_ins)

    async def scenario():
        refused = await asyncio.gather(ctx.spawn("strict", drive()), return_exceptions=True)
        await ctx.spawn("allowed", drive(unknown_robots={other.id}))
        return refused

    (refused,) = asyncio.run(scenario())
    assert isinstance(refused, ClearanceRefused)
    assert str(refused) == "robot 0805 cannot be checked against the others: 0804: base not measured"
    line, = kept
    assert line == "0804: base not measured, checked at its default pose or stowed"
    assert f"clearance on 0805: {line}" in log.text("warning")


def test_a_trip_logs_what_came_too_close_with_its_contact():
    """The error line names the closest pair and how close, readable; every pair stays in the trip's hit."""
    from husky_assembly_teleop.world.collision_hit import CollisionHit, Contact
    from scaffolding_assembly_core.scene import Scene

    ctx, world, log = _context()
    world.robots["0805"].soft_stop = lambda reason="": None
    pair = ("tools/a200-0805/ur_arm", "obstacles/rack")
    near = ("tools/a200-0805/ur_arm", "obstacles/wall")
    hit = CollisionHit(Scene(), "robots/a200-0805", "", (near, pair), (
        Contact(near, (1.0, 0.5, 0.8), (1.0, 0.5, 0.81), 0.004),
        Contact(pair, (1.0, 0.5, 0.8), (1.0, 0.5, 0.81), -0.002)), margin=0.05)

    async def drive() -> None:
        with ctx.clearance(["0805"]):
            while True:
                await ctx.next_tick()

    async def scenario() -> None:
        task = ctx.spawn("drive", drive())
        await asyncio.sleep(0)
        clearance, = ctx._clearances
        ctx._trip_clearance(clearance, "0805", "came within 5 cm of rack", hit)
        await asyncio.gather(task, return_exceptions=True)

    asyncio.run(scenario())
    assert ("came within 5 cm of rack (closest: ur_arm tool with rack, 2.0 mm overlap; 1 more pair)"
            in log.text("error"))
