"""The base planner's paths as the onboard follower cuts them into pieces, Commit sending them to it, and runs."""

import asyncio
import json
import math
import threading
from collections import deque
from contextlib import contextmanager
from dataclasses import replace
from functools import partial
from types import SimpleNamespace

import numpy as np
import pytest
from crl_husky.follower_path import FollowerPath
from robot_fakes import Node, lease_test_robots, wait_ticks_until
from robot_lab import RobotLab

from husky_assembly_teleop.config import short_serial
from husky_assembly_teleop.plugin_api.concurrency import WaitTimeout
from husky_assembly_teleop.plugin_api.trace import Signal, Trace
from husky_assembly_teleop.robot_interface.base import BaseInterface, FollowerState
from husky_assembly_teleop.robot_interface.event import Event
from husky_assembly_teleop.robot_interface.robot_lease import Lease, LeaseSlot, leased
from husky_assembly_teleop.robot_interface.soft_stop import STOP_ALL_REASON, SoftStopLatch
from husky_assembly_teleop.plugins.base_planner.path import MAX_ANGULAR_SPEED, MAX_LINEAR_SPEED, steer, timed_path
from husky_assembly_teleop.plugins.base_planner.planner_plugin import BasePlannerPlugin, Run
from husky_assembly_teleop.plugins.base_planner.tasks import BY_NAME
from husky_assembly_teleop.plugins.base_planner.world import COLLISION_MARGIN
from husky_assembly_teleop.shared.base_planner_contract import BasePlanRequest
from husky_assembly_teleop.shared.planner.plan import Plan, PlannerContract
from husky_assembly_teleop.shared.planner.planner_search import PlanResult
from husky_assembly_teleop.world.checks import BAD, GOOD, PENDING, WARN, Check
from husky_assembly_teleop.world.clearance import ALL_ARMS, BASE_PLAN_DISTANCE, STOP_DISTANCE, Clearance

SERIAL = "alice"


def planned(*corners):
    """The path the RRT makes of these corners: steer between each pair, timed."""
    poses = [corners[0]]
    for q1, q2 in zip(corners[:-1], corners[1:]):
        poses += steer(q1, q2)
    return timed_path(poses)


@pytest.mark.safety
@pytest.mark.parametrize("corners", [
    [(0.0, 0.0, 0.0), (2.0, 1.0, math.pi / 2)],
    [(0.0, 0.0, 0.0), (-1.5, 0.2, 0.1)],
    [(0.0, 0.0, 0.3), (1.0, 1.0, 2.0), (2.0, 0.5, -2.8), (3.0, 3.0, 1.0)],
    [(0.0, 0.0, 0.0), (0.0, 0.0, 2.5)],
])
def test_follower_drives_what_the_preview_shows(corners):
    """Turns on the spot and straight drives (backwards too), the same length, ending at the goal."""
    path = planned(*corners)
    follower = FollowerPath.from_poses(*path.points.T)
    drives = [piece for piece in follower.pieces if not piece.turning]
    assert sum(piece.length for piece in drives) == pytest.approx(path.length)
    for piece in drives:
        straight = piece.points[-1] - piece.points[0]
        assert piece.length == pytest.approx(np.linalg.norm(straight))
    np.testing.assert_allclose(follower.polyline()[-1], path.goal, atol=1e-9)


class FakeBase:
    """A base that keeps the paths sent to it."""

    def __init__(self, pose_age=0.02, estopped=False, follower_age=0.1, refuses=False, takes_model=True):
        """A base at ROS time 10 s.

        Its last valid mocap sample arrived `pose_age` seconds ago (None: never), its follower report is
        `follower_age` seconds old (None: no follower), `refuses` makes `send_path` reject the path, and
        `takes_model` is whether its follower takes a robot model with a path.
        """
        follower = None if follower_age is None else SimpleNamespace(update_time=10.0 - follower_age)
        errors = deque() if pose_age is None else deque([(10.0 - pose_age, 0.0)])
        self.mocap_id = 1
        seen = pose_age is not None
        self.state = SimpleNamespace(tracked=seen, tracking_valid=seen, marker_errors=errors,
                                     last_update_time=10.0 - pose_age if seen else None,
                                     last_fix_time=10.0 - pose_age if seen else None,
                                     estopped=estopped, follower=follower)
        self._node = Node(10.0)
        self.refuses = refuses
        self.sent, self.models, self.stops, self.takes_model = [], [], 0, takes_model
        self.follower_reports, self.odometry_messages = Event(f"{SERIAL}_follower"), Event(f"{SERIAL}_odometry")
        self.mocap_messages = Event(f"{SERIAL}_mocap")

    #: The base's own gate, as the real base has it.
    follow_problem = BaseInterface.follow_problem

    def send_path(self, *args, model=None):
        """Keep the path and its model; its id is always 7."""
        if self.refuses:
            raise ValueError("the path holds a value that is not finite")
        self.sent.append(args)
        self.models.append(model)
        return 7

    def stop_path(self):
        """Count the stop."""
        self.stops += 1


class CommitCtx:
    """A plugin context for a commit: real tasks, the test lease, a recording that keeps nothing, a run never done."""

    def __init__(self, base: FakeBase):
        """SERIAL is `base`, at ROS time 10 s."""
        robot = SimpleNamespace(base=base, config=SimpleNamespace(serial=SERIAL), lease=None,
                                soft_stop_latch=SoftStopLatch(SERIAL))
        self.world = SimpleNamespace(robots={SERIAL: robot})
        self.config = SimpleNamespace(drive_root=None)
        #: The clearances the commits asked for.
        self.clearances: list[Clearance] = []

    lease_robots = staticmethod(lease_test_robots)
    wait_until = staticmethod(wait_ticks_until)

    def now(self) -> float:
        """ROS time, seconds."""
        return 10.0

    def log_info(self, _message):
        """Drop it."""

    log_warn = log_info

    def submit(self, _label, run):
        """Run the intent now."""
        run()

    def spawn(self, _label, work):
        """Start the task."""
        return asyncio.get_running_loop().create_task(work)

    @contextmanager
    def record(self, *_signals):
        """Keep nothing."""
        yield []

    @contextmanager
    def clearance(self, serials, margin=STOP_DISTANCE, unknown_arms=(), unknown_robots=(), refuse_first=False,
                  check_self=True, pair_margins=None):
        """Never trip, checked clear at once; keep it, and the arms it lets be unknown."""
        self.unknown_arms = unknown_arms
        self.clearances.append(Clearance(tuple(serials), margin, refuse_first=refuse_first, check_self=check_self,
                                         pair_margins=dict(pair_margins or {}), checked=True))
        yield self.clearances[-1]


def test_the_planner_offers_the_planner_api():
    """Other plugins can drive the base planner as a PlannerContract."""
    assert isinstance(BasePlannerPlugin(), PlannerContract)


def commit(base: FakeBase, unknown_robots=(), ctx: CommitCtx | None = None, clearance: bool = True,
           model: dict | None = None):
    """Commit a ready plan for SERIAL on `base` through the planner's API; returns (sent, message) and the planner.

    With `model`, the plan was made for the follower to drive with it (a wiggle's).

    The run follows the path until the test ends, which cancels it.
    """
    planner = BasePlannerPlugin()
    ctx = ctx or CommitCtx(base)
    planner._path_check = lambda *_args: SimpleNamespace(level=WARN, label="following", detail="")
    planner.setup(ctx)
    path = replace(planned((0.0, 0.0, 0.0), (1.0, 1.0, 0.0)), follower_model=model)
    planner._plan = Plan(1, BasePlanRequest(SERIAL, tuple(path.goal)), "ready", path)

    async def main():
        return await planner.commit(1, unknown_robots, clearance)

    return asyncio.run(main()), planner


@pytest.mark.safety
@pytest.mark.parametrize("allowed, arms", [((), ()), ((f"robots/{SERIAL}",), ALL_ARMS)])
def test_only_commits_second_press_lets_the_robots_own_arms_be_unknown(allowed, arms):
    """The robot itself among the robots let be unknown (Commit's second press): its clearance takes any arm unknown."""
    ctx = CommitCtx(FakeBase())
    (sent, _message), _planner = commit(ctx.world.robots[SERIAL].base, allowed, ctx)
    assert sent and ctx.unknown_arms == arms


@pytest.mark.safety
@pytest.mark.parametrize("ticked", [True, False])
def test_commit_keeps_a_clearance_only_while_clearance_is_ticked(ticked):
    """Ticked, the drive keeps a clearance, refusing a start that close; unticked, nothing soft stops it."""
    ctx = CommitCtx(FakeBase())
    (sent, _message), _planner = commit(ctx.world.robots[SERIAL].base, ctx=ctx, clearance=ticked)
    assert sent and [(c.serials, c.refuse_first) for c in ctx.clearances] == ([((SERIAL,), True)] if ticked else [])


@pytest.mark.safety
def test_commit_sends_a_geometric_path_capped_at_the_planning_speeds():
    """The waypoints go out untimed, with the planning speeds as caps and no slowing; the planner keeps the path id."""
    base = FakeBase()
    (sent, message), planner = commit(base)
    assert sent and "path 7" in message and planner.plan.state == "sent"
    (x, y, yaw, t, linear, angular, scale), = base.sent
    np.testing.assert_array_equal(np.column_stack([x, y, yaw]), planner.plan.path.points)
    assert t is None and (linear, angular) == (MAX_LINEAR_SPEED, MAX_ANGULAR_SPEED) and scale is None
    assert planner._runs[SERIAL].path_id == 7 and base.models == [None]


@pytest.mark.safety
def test_commit_sends_a_path_planned_with_a_slower_turn_rate_capped_at_it():
    """A path timed for a slow wiggle's turn rate goes out with that rate as its angular cap."""
    base, planner = FakeBase(), BasePlannerPlugin()
    ctx = CommitCtx(base)
    planner._path_check = lambda *_args: SimpleNamespace(level=WARN, label="following", detail="")
    planner.setup(ctx)
    path = timed_path([(0.0, 0.0, 0.0)] + steer((0.0, 0.0, 0.0), (1.0, 1.0, 0.0)), angular_speed=0.1)
    planner._plan = Plan(1, BasePlanRequest(SERIAL, tuple(path.goal)), "ready", path)

    async def main():
        return await planner.commit(1, (), True)

    sent, _message = asyncio.run(main())
    assert sent and base.sent[0][4:6] == (MAX_LINEAR_SPEED, 0.1)


#: A wiggle's model for Cindy, as the planner sends it.
MODEL = {"name": "cindy, wiggle 2026-12-07 15:39", "x_icr": -0.141, "y_icr": 0.07, "speed_efficiency": 0.97,
         "steering_efficiency": 1.1, "cmd_delay_sec": 0.1}


@pytest.mark.safety
def test_commit_sends_a_plan_made_for_the_wiggles_model_with_it():
    """The path goes out with the model it was planned with."""
    base = FakeBase()
    (sent, _message), _planner = commit(base, model=MODEL)
    assert sent and len(base.sent) == 1 and base.models == [MODEL]


@pytest.mark.safety
def test_a_plan_made_for_the_wiggles_model_is_refused_once_the_follower_takes_none():
    """Never sent as a plain path: refused, plan again; a plan made without a model still goes."""
    base = FakeBase(takes_model=False)
    (sent, message), planner = commit(base, model=MODEL)
    assert not sent and "plan again" in message and not base.sent and planner.plan.state == "ready"
    assert planner.run_check(None, SERIAL).label == "refused"
    (sent, _message), _planner = commit(base)
    assert sent and base.models == [None]


@pytest.mark.safety
@pytest.mark.parametrize("base, why", [
    (FakeBase(pose_age=None), "no mocap pose"),
    (FakeBase(pose_age=0.5), "no mocap pose"),
    (FakeBase(refuses=True), "not finite"),
    (FakeBase(estopped=True), "e-stopped"),
    (FakeBase(follower_age=None), "no follower"),
    (FakeBase(follower_age=5.0), "no follower"),
])
def test_commit_refused(base, why):
    """Nothing goes out without a live mocap pose, while e-stopped, with no follower, or when the base refuses it.

    A relay silent for 0.5 s counts as no pose, though the last sample was valid.
    """
    (sent, message), planner = commit(base)
    assert not sent and why in message and not base.sent and planner.plan.state == "ready"
    chip = planner.run_check(None, SERIAL)
    assert (chip.label, chip.level) == ("refused", BAD) and why in chip.detail


@pytest.mark.safety
def test_a_commit_whose_lease_is_refused_shows_refused():
    """Another plugin holds the robot: `execute` never runs, and the last run's chip gives way to a red "refused"."""
    base, guard = FakeBase(), LeaseSlot(SERIAL)
    Lease("robot_control: teleop", (guard,))
    ctx = CommitCtx(base)
    ctx.lease_robots = lambda _serials, label: leased([guard], label)
    planner = BasePlannerPlugin()
    planner.setup(ctx)
    planner._runs[SERIAL] = Run(path_id=6, ended=Check("done", GOOD))
    path = planned((0.0, 0.0, 0.0), (1.0, 1.0, 0.0))
    planner._plan = Plan(1, BasePlanRequest(SERIAL, tuple(path.goal)), "ready", path)

    async def main():
        return await planner.commit(1)

    sent, message = asyncio.run(main())
    chip = planner.run_check(ctx, SERIAL)
    assert not sent and not base.sent and "leased by robot_control: teleop" in message
    assert (chip.label, chip.level) == ("refused", BAD) and "leased by robot_control: teleop" in chip.detail


@pytest.mark.safety
@pytest.mark.parametrize("x, stale", [(0.02, False), (0.1, True)])
def test_plan_goes_stale_once_the_robot_moves_from_its_start(x, stale):
    """A ready plan stays ready while the base is near the plan's start, and goes stale beyond STALE_POSITION."""
    _, planner = commit(FakeBase(follower_age=None))
    pose = SimpleNamespace(position=np.array([x, 0.0, 0.0]), orientation=np.array([0.0, 0.0, 0.0, 1.0]))
    planner.update(SimpleNamespace(kinematics=SimpleNamespace(base_pose=lambda _serial: pose)))
    assert planner.plan.state == ("stale" if stale else "ready")
    assert ("moved" in planner.plan.message) == stale


@pytest.mark.parametrize("elbow, stale", [(0.01, False), (0.1, True)])
def test_plan_goes_stale_once_an_arm_moves(elbow, stale):
    """The plan is for the arm as it was: it goes stale once a joint moves beyond STALE_JOINT."""
    _, planner = commit(FakeBase(follower_age=None))
    planner._start_joints = (planner.plan.path, {"ur_arm_elbow_joint": 0.0, "ur_arm_wrist_1_joint": 1.0})
    pose = SimpleNamespace(position=np.zeros(3), orientation=np.array([0.0, 0.0, 0.0, 1.0]))
    planner.update(SimpleNamespace(kinematics=SimpleNamespace(base_pose=lambda _serial: pose, joints=lambda _serial: {
        "ur_arm_elbow_joint": elbow, "ur_arm_wrist_1_joint": 1.0})))
    assert planner.plan.state == ("stale" if stale else "ready")
    assert ("arm moved" in planner.plan.message) == stale


def test_request_settings_become_the_algorithms_settings():
    """The request's (name, value) pairs replace the defaults; an unknown algorithm or setting is refused."""
    planner = BasePlannerPlugin()
    algorithm, settings = planner._algorithm(BasePlanRequest(SERIAL, (0.0, 0.0, 0.0), "RRT + arcs",
                                                             (("lead", 0.3), ("arcs", False))))
    assert algorithm.label == "RRT + arcs" and settings.lead == 0.3 and not settings.arcs
    assert planner._algorithm(BasePlanRequest(SERIAL, (0.0, 0.0, 0.0)))[0] is planner._algorithms[0]
    for request in (BasePlanRequest(SERIAL, (0.0, 0.0, 0.0), "nope"),
                    BasePlanRequest(SERIAL, (0.0, 0.0, 0.0), "RRT + arcs", (("speed", 1.0),))):
        with pytest.raises(ValueError):
            planner._algorithm(request)


@pytest.mark.parametrize("chosen", ["", "ideal"])
def test_the_search_plans_with_the_chosen_follower_model_else_the_robots(chosen):
    """A follower model chosen in the request is planned with; none ("") is the robot's (base_model, model.yaml)."""
    lab, planner, seen = RobotLab(), BasePlannerPlugin(), []
    rrt = planner._algorithms[1]
    rrt.plan = lambda *args: seen.append(args[5]) or PlanResult(None, "not planned", 0.0)
    # What the search reads besides the robots: Cindy's base pose, whether it is simulated, the process step.
    lab.ctx.kinematics = SimpleNamespace(base_pose=lambda _serial: SimpleNamespace(
        position=np.array([3.0, 1.0, 0.0]), orientation=np.array([0.0, 0.0, 0.0, 1.0])))
    lab.cindy.base.simulation, lab.ctx.plugins["process"] = None, SimpleNamespace(selection=None)
    config = lab.configs[2]
    request = BasePlanRequest(config.serial, (4.0, 1.0, 0.0), rrt.label, (("follower_model", chosen),))
    planner.make_search(lab.ctx, request, threading.Event()).work()
    assert config.base_model != "ideal" and seen[0].follower_model == (chosen or config.base_model)


@pytest.mark.parametrize("asked, box, on", [(False, False, False), (True, False, True), (False, True, True)])
def test_the_search_records_debug_if_asked_or_the_debug_view_is_on(asked, box, on):
    """A request without debug (e.g. the guide's) still records while the panel's Debug view box is ticked."""
    lab, planner, seen = RobotLab(), BasePlannerPlugin(), []
    planner.debug_view = box
    default = planner._algorithms[0]
    default.plan = lambda *args: seen.append(args[6]) or PlanResult(None, "not planned", 0.0)
    lab.ctx.kinematics = SimpleNamespace(base_pose=lambda _serial: SimpleNamespace(
        position=np.array([3.0, 1.0, 0.0]), orientation=np.array([0.0, 0.0, 0.0, 1.0])))
    lab.cindy.base.simulation, lab.ctx.plugins["process"] = None, SimpleNamespace(selection=None)
    request = BasePlanRequest(lab.configs[2].serial, (4.0, 1.0, 0.0), debug=asked)
    planner.make_search(lab.ctx, request, threading.Event()).work()
    assert seen[0].on is on


def test_a_failed_search_logs_its_detail_and_keeps_its_reason_short():
    """The plan's reason stays the one line; the search's whole story goes to the log as a warning of its own."""
    lab, planner, warnings = RobotLab(), BasePlannerPlugin(), []
    default = planner._algorithms[0]
    default.plan = lambda *args: PlanResult(None, "a post blocks the way", 0.0, detail="the whole story")
    lab.ctx.kinematics = SimpleNamespace(base_pose=lambda _serial: SimpleNamespace(
        position=np.array([3.0, 1.0, 0.0]), orientation=np.array([0.0, 0.0, 0.0, 1.0])))
    lab.cindy.base.simulation, lab.ctx.plugins["process"] = None, SimpleNamespace(selection=None)
    lab.ctx.log_warn = warnings.append
    search = planner.make_search(lab.ctx, BasePlanRequest(lab.configs[2].serial, (4.0, 1.0, 0.0)), threading.Event())
    result = search.work()
    search.finished()
    assert result.reason == "a post blocks the way"
    assert f"no path for {short_serial(lab.configs[2].serial)}: the whole story" in warnings


def test_the_searchs_notes_are_its_progress_line():
    """Each direction the lattice searches is a step with the search's time limit; a search again is its note."""
    lab, planner, seen = RobotLab(), BasePlannerPlugin(), []
    default = planner._algorithms[0]

    def plan(*args):
        for note in ("search back from the target", "cost map: 120 x 80 cells, 3 portals (0.31 s)",
                     "search back from the target again, with a drive in of 0.3 m: refused as followed",
                     "search from the start"):
            args[6].note(note)
            seen.append(planner.progress.text)
        return PlanResult(None, "not planned", 0.0)

    default.plan = plan
    lab.ctx.kinematics = SimpleNamespace(base_pose=lambda _serial: SimpleNamespace(
        position=np.array([3.0, 1.0, 0.0]), orientation=np.array([0.0, 0.0, 0.0, 1.0])))
    lab.cindy.base.simulation, lab.ctx.plugins["process"] = None, SimpleNamespace(selection=None)
    abort = threading.Event()
    search = planner.make_search(lab.ctx, BasePlanRequest(lab.configs[2].serial, (4.0, 1.0, 0.0)), abort)
    search.work()
    assert [text.split(" · ", 1)[1] for text in seen] == [
        "search back from the target · base planner", "search back from the target · base planner",
        "search back from the target · again, with a drive in of 0.3 m · base planner",
        "search from the start · base planner"]
    assert all(text.split(" · ")[0].endswith(" of 20 s") for text in seen)
    # * A search told to stop says nothing more: the line is the next search's by then.
    abort.set()
    search.work()
    assert planner.progress.text == seen[-1]


#: A recorded request of experiment "trial".
REQUEST = BasePlanRequest(SERIAL, (1.0, 1.0, 0.0), record=True, experiment="trial")


def _saving(tmp_path):
    """A plugin recording to `tmp_path`, a trace of two poses and three follower reports, and a simulated base."""
    plugin = BasePlannerPlugin()
    plugin._recordings = tmp_path
    reports = Event(f"{SERIAL}_follower")
    rec = Trace([Signal(f"{SERIAL}_floor_pose", lambda: None, ("x", "y", "yaw"), ("m", "m", "rad")),
                 Signal("command", lambda report: report.command, ("v", "w"), on=reports)])
    rec.add(1.0, (0.0, 0.0, 0.0))
    rec.add(2.0, (0.5, 0.4, 0.7))
    for t in (1.0, 1.5, 2.0):
        rec.take(reports, SimpleNamespace(update_time=t, stamp=t - 0.1, command=(0.2, 0.0)))
    base = SimpleNamespace(state=SimpleNamespace(follower=None), simulation=SimpleNamespace(node="husky_sim"))
    ctx = SimpleNamespace(world=SimpleNamespace(robots={SERIAL: SimpleNamespace(base=base)}),
                          config=SimpleNamespace(recording_format="npz"), log_info=lambda _message: None,
                          log_error=pytest.fail)
    return plugin, rec, ctx


def test_unrecorded_plans_run_gets_an_attempt_of_its_own(tmp_path):
    """Planned with Record off: the run gets a folder of its own, with what is known of the plan.

    It holds recording.npz (samples, every follower report, path) and experiment.json.
    """
    plugin, rec, ctx = _saving(tmp_path)
    path = planned((0.0, 0.0, 0.0), (1.0, 1.0, 0.0))
    plugin._save(ctx, REQUEST, path, rec, "done", "2026-10-14T19:00:00+0200", 0.0, {})

    folder, = (tmp_path / "trial").iterdir()
    assert folder.name.endswith(f"_{SERIAL}_free_sim")
    data = np.load(folder / "recording.npz")
    np.testing.assert_array_equal(data["path_poses"], path.points)
    assert data[f"{SERIAL}_floor_pose"].shape == (2, 3) and data[f"{SERIAL}_follower.command"].shape == (3, 2)
    description = json.loads((folder / "experiment.json").read_text())
    assert description["run"]["outcome"] == "done" and description["plan"]["length"] == pytest.approx(path.length)


def test_run_joins_its_recorded_attempt_and_a_second_run_gets_its_own(tmp_path):
    """A recorded plan's run lands in its attempt; committing it again saves apart, naming the first attempt."""
    plugin, rec, ctx = _saving(tmp_path)
    folder = tmp_path / "trial" / "20261015_150000_alice_passage_sim"
    folder.mkdir(parents=True)
    setup = {"experiment": "trial", "task": "passage", "robot": SERIAL, "environment": "sim",
             "algorithm": "Lattice (hybrid A*)", "settings": {"margin": 0.05}}
    (folder / "experiment.json").write_text(json.dumps({**setup, "plan": {"found": True, "seconds": 1.5},
                                                        "run": None}))
    for _ in range(2):
        plugin._save(ctx, REQUEST, planned((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)), rec, "done", "", 0.0,
                     {"folder": folder, "setup": setup, "seconds": 1.5})

    descriptions = {path.parent.name: json.loads(path.read_text()) for path in (tmp_path / "trial").glob("*/*.json")}
    assert len(descriptions) == 2 and descriptions[folder.name]["run"]["outcome"] == "done"
    second, = (description for name, description in descriptions.items() if name != folder.name)
    assert second["plan_folder"] == folder.name and second["task"] == "passage" and second["plan"]["seconds"] == 1.5


class FakeClock:
    """The part of a plugin context a run uses, ticking 10 Hz ROS time; `step` changes the world every tick."""

    def __init__(self, robot, step):
        """Start at ROS time 10 s, with SERIAL being `robot`."""
        self.t, self.robot, self.step, self.traces, self.logs, self.clearances = 10.0, robot, step, [], [], []
        self.world = SimpleNamespace(robots={SERIAL: robot})
        self.config = SimpleNamespace(recording_format="npz")

    def now(self) -> float:
        """ROS time, seconds."""
        return self.t

    @contextmanager
    def record(self, *signals):
        """Sample `signals` every tick, or on every message of their event, while the block runs."""
        trace = Trace(signals)
        listeners = [(event, partial(trace.take, event)) for event in trace.events]
        for event, listener in listeners:
            event.attach(listener)
        self.traces.append(trace)
        try:
            yield trace
        finally:
            self.traces.remove(trace)
            for event, listener in listeners:
                event.detach(listener)

    @contextmanager
    def clearance(self, serials, margin=STOP_DISTANCE, unknown_arms=(), unknown_robots=(), refuse_first=False,
                  check_self=True, pair_margins=None):
        """Keep the clearance asked for, checked clear at once; a test trips it: its problem set, the run cancelled."""
        self.clearances.append(Clearance(tuple(serials), margin, refuse_first=refuse_first, check_self=check_self,
                                         pair_margins=dict(pair_margins or {}), checked=True))
        yield self.clearances[-1]

    async def wait_until(self, predicate, timeout_s=None, description=""):
        """Tick until `predicate` holds."""
        deadline = None if timeout_s is None else self.t + timeout_s
        while not predicate():
            if deadline is not None and self.t >= deadline:
                raise WaitTimeout(description)
            self.t += 0.1
            self.step(self.t)
            for trace in self.traces:
                trace.sample(self.t)
            await asyncio.sleep(0)

    async def sleep(self, seconds):
        """Tick for `seconds`."""
        until = self.t + seconds
        await self.wait_until(lambda: self.t >= until)

    def log_info(self, message):
        """Keep the message."""
        self.logs.append(message)

    log_error = log_info


@pytest.mark.parametrize("stopped_while_settling", [False, True])
def test_run_is_recorded_until_the_follower_is_done(tmp_path, stopped_while_settling):
    """The robot's poses from Commit until done (plus settling) are saved, with the outcome.

    Stopped (Stop all) while settling after done, the run stays "done": the analysis counts runs by that word.
    """
    path = planned((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
    follower = FollowerState(controller="pure_pursuit", state="following", reason="", path_id=7, timed=False,
                             piece=0, piece_count=1, turning=False, progress=0.0, reference=np.zeros(3),
                             lookahead=np.full(2, np.nan), cross_track_error=0.0, along_track_error=np.nan,
                             yaw_error=0.0, command=np.zeros(2), update_time=10.0, stamp=10.0)
    base = SimpleNamespace(state=SimpleNamespace(position=np.zeros(3), orientation=np.array([0.0, 0.0, 0.0, 1.0]),
                                                 follower=follower),
                           simulation=SimpleNamespace(node="husky_sim"),
                           follower_reports=Event(f"{SERIAL}_follower"), odometry_messages=Event(f"{SERIAL}_odometry"),
                           mocap_messages=Event(f"{SERIAL}_mocap"))
    robot = SimpleNamespace(base=base, config=SimpleNamespace(serial=SERIAL), soft_stop_latch=SoftStopLatch(SERIAL))

    def step(t):
        """Drive along x at 0.2 m/s, reporting twice per tick; the follower reports done at the end."""
        x = min(0.2 * (t - 10.0), 1.0)
        base.state.position = np.array([x, 0.0, 0.0])
        follower.progress, follower.update_time = x, t
        follower.state = "done" if x >= 1.0 else "following"
        for late in (0.05, 0.0):
            base.follower_reports.fire(replace(follower, update_time=t - late, stamp=t - late - 0.01,
                                               command=np.array([0.2, 0.0])))

    base.follow_problem, base.send_path, base.stop_path = (lambda: ""), (lambda *_args, **_model: 7), (lambda: None)
    ctx = FakeClock(robot, step)
    plugin = BasePlannerPlugin()
    plugin._recordings = tmp_path
    answers = []

    async def scenario():
        task = asyncio.create_task(plugin.execute(ctx, Plan(1, REQUEST, "ready", path),
                                                  lambda *answer: answers.append(answer)))
        if stopped_while_settling:
            while SERIAL not in plugin._runs or plugin._runs[SERIAL].ended is None:
                await asyncio.sleep(0)
            robot.soft_stop_latch.stopped, robot.soft_stop_latch.reason = True, STOP_ALL_REASON
            task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass

    asyncio.run(scenario())
    assert answers == [(True, f"sent to {SERIAL}'s follower (path 7)")] and plugin._runs[SERIAL].path_id == 7
    assert (plugin._runs[SERIAL].ended.label, plugin._runs[SERIAL].ended.level) == ("done", GOOD)

    folder, = (tmp_path / "trial").iterdir()
    data = np.load(folder / "recording.npz")
    poses = data[f"{SERIAL}_floor_pose"]
    assert poses[-1, 0] == pytest.approx(1.0) and data["t"][-1] - data["t"][0] >= 5.0
    assert json.loads((folder / "experiment.json").read_text())["run"]["outcome"] == "done"
    assert str(data["robot"]) == SERIAL and "outcome" not in data
    # * Every report, not one per tick, with its own times; no odometry in the simulator.
    reports = data[f"{SERIAL}_follower.t"]
    assert len(reports) == 2 * len(data["t"]) and np.all(np.diff(reports) > 0)
    assert data[f"{SERIAL}_follower.command"][:, 0] == pytest.approx(0.2)
    assert data[f"{SERIAL}_follower.stamp"] == pytest.approx(reports - 0.01)
    assert data[f"{SERIAL}_odometry.velocity"].shape == (0, 2)
    assert json.loads((folder / "experiment.json").read_text())["environment"] == "sim"


@pytest.mark.safety
@pytest.mark.parametrize("how, chip", [
    ("timeout", ("timed out", BAD)),
    ("cancel", ("cancelled", PENDING)),
    ("stop all", ("soft stopped", PENDING)),
    ("latched", ("soft stopped", BAD)),
    ("clearance", ("clearance stop", BAD)),
    ("replaced", None),
])
def test_a_run_that_ends_before_the_follower_stops_the_path(how, chip):
    """Timed out, cancelled (Cancel, Stop all, shutdown) or too close to something (clearance): the follower stops.

    A new commit to this robot only ends the old run: its own path replaces the old one on the follower. The run
    chip is red for a trip (its own clearance, or a soft stop for another reason), grey for Cancel and Stop all.
    """
    # * Planned keeping only 2 cm from a bar (its start or target that close): its clearance is half of that.
    path = replace(planned((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)), margin=BASE_PLAN_DISTANCE,
                   close=(("bars/B25", "B25", COLLISION_MARGIN),))
    follower = FollowerState(controller="pure_pursuit", state="following", reason="", path_id=7, timed=False,
                             piece=0, piece_count=1, turning=False, progress=0.0, reference=np.zeros(3),
                             lookahead=np.full(2, np.nan), cross_track_error=0.0, along_track_error=np.nan,
                             yaw_error=0.0, command=np.zeros(2), update_time=10.0, stamp=10.0)
    stops = []
    base = SimpleNamespace(state=SimpleNamespace(position=np.zeros(3), orientation=np.array([0.0, 0.0, 0.0, 1.0]),
                                                 follower=follower),
                           stop_path=lambda: stops.append(how), follow_problem=lambda: "",
                           send_path=lambda *_args, **_model: 7,
                           follower_reports=Event(f"{SERIAL}_follower"), odometry_messages=Event(f"{SERIAL}_odometry"),
                           mocap_messages=Event(f"{SERIAL}_mocap"))
    latch = SoftStopLatch(SERIAL)
    robot = SimpleNamespace(base=base, config=SimpleNamespace(serial=SERIAL), soft_stop_latch=latch)

    def step(t):
        follower.update_time = t  # still following, for ever

    ctx = FakeClock(robot, step)
    plugin = BasePlannerPlugin()
    plugin._recordings = None
    plugin._path_check = lambda *_args: SimpleNamespace(level=WARN, label="following", detail="")

    async def scenario():
        task = asyncio.create_task(plugin.execute(ctx, Plan(1, REQUEST, "ready", path), lambda *_answer: None))
        if how == "timeout":
            await task
            return
        await asyncio.sleep(0)
        if how == "clearance":
            ctx.clearances[0].problem = f"robot {SERIAL} came within 10 cm of wall"
        elif how in ("stop all", "latched"):
            latch.stopped = True
            latch.reason = STOP_ALL_REASON if how == "stop all" else f"robot {SERIAL} came within 1 cm of belle"
        elif how == "replaced":
            plugin._replaced.add(task)
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(scenario())
    assert stops == ([] if how == "replaced" else [how])
    # * Planned closer than BASE_PLAN_DISTANCE to the bar, its clearance is half of that, so following the path a
    #   little off does not trip it; everything else keeps STOP_DISTANCE. Not against itself: the arms stand still.
    assert [(clearance.serials, clearance.margin, clearance.check_self, clearance.pair_margins)
            for clearance in ctx.clearances] == \
        [((SERIAL,), STOP_DISTANCE, False, {frozenset({"bars/B25"}): COLLISION_MARGIN / 2})]
    if how == "clearance":
        assert ctx.logs[-1].endswith(f"soft stopped: robot {SERIAL} came within 10 cm of wall")
    if chip is None:  # * replaced: the newer commit's run takes the chip's place
        assert plugin._runs[SERIAL].ended is None
    else:
        assert (plugin._runs[SERIAL].ended.label, plugin._runs[SERIAL].ended.level) == chip


def test_attempt_counts_for_its_task_only_from_its_start_to_its_target():
    """From the task's start to its target counts; from 20 cm off, or to elsewhere, it is a free attempt."""
    plugin = BasePlannerPlugin()
    ctx = SimpleNamespace(require=lambda _name: SimpleNamespace(loaded=None, index=0))
    start, target = BY_NAME["passage"].start_in_lab(), BY_NAME["passage"].target_in_lab()
    assert plugin._task_of(ctx, "passage", start, target) == "passage"
    assert plugin._task_of(ctx, "passage", (start[0] + 0.2, start[1], start[2]), target) is None
    assert plugin._task_of(ctx, "passage", start, start) is None
    assert plugin._task_of(ctx, None, start, target) is None


def test_process_task_counts_only_at_its_step():
    """step_110 counts only with step 110 selected in the process plugin."""
    plugin = BasePlannerPlugin()
    task = BY_NAME["step_110"]
    for index, counts in ((110, True), (109, False)):
        selection = SimpleNamespace(index=index)
        ctx = SimpleNamespace(require=lambda _name, selection=selection: SimpleNamespace(selection=selection))
        assert (plugin._task_of(ctx, "step_110", task.start, task.target) == "step_110") == counts
