"""The motion_planner plugin: requests run in order on one worker, answer as futures, stop when cancelled or timed out.

The slow test asks the real service about B20's transfer on the purged process.
"""

from __future__ import annotations

import asyncio
import os
import threading
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import viser
from async_timeout import timeout
from planning_fixtures import ALICE, BELLE, CINDY, DATA, design_scene, purged_process, robot_config, step
from plugin_fakes import FakeContext, FakeScene
from process_fixtures import build_process

from husky_assembly_teleop.plugins.motion_planner import plugin as motion
from husky_assembly_teleop.plugins.motion_planner.plugin import MotionPlannerPlugin, describe, hits_of
from husky_assembly_teleop.shared.assembly_planning.ik import ssik_unavailable
from husky_assembly_teleop.shared.assembly_planning.movement import Routine
from husky_assembly_teleop.shared.assembly_planning.route_result import RouteResult
from husky_assembly_teleop.shared.assembly_planning.search_tree import TreeView
from husky_assembly_teleop.shared.assembly_planning.servo_route import ServoStep
from husky_assembly_teleop.plugins.process.loading import load_process
from husky_assembly_teleop.shared.assembly_planning.process_steps import loaded_process
from husky_assembly_teleop.shared.motion_planner_contract import MotionPlanRequest
from husky_assembly_teleop.shared.planner.plan_progress import Pulse
from husky_assembly_teleop.ui.style import FAIL, hover
from scaffolding_assembly_core.geometry import Pose
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.process import write
from scaffolding_assembly_core.process.solutions import MovementResult
from scaffolding_assembly_core.robot import RobotObject
from scaffolding_assembly_core.scene import Scene

SOLVED = RouteResult(MovementResult("solved"), Routine.FREE_HOME, planner="fake")


class Pool:
    """A mirror pool that fails to make a mirror, counting what it is asked."""

    serials = ()
    tree = None

    def __init__(self):
        """Nothing asked yet."""
        self.asked, self.closed = [], 0

    def mirror(self, serial):
        """Count the request, then fail."""
        self.asked.append(serial)
        raise RuntimeError("no mirror here")

    def close(self):
        """Count the close."""
        self.closed += 1


def planner(pool: Pool | None = None) -> MotionPlannerPlugin:
    """A plugin not set up, quiet, with a fake pool."""
    plugin = MotionPlannerPlugin()
    plugin._log, plugin._pool = (lambda _line: None), pool or Pool()
    return plugin


def request(label: str) -> MotionPlanRequest:
    """A request that only names its movement; the real work refuses it before reading more."""
    return MotionPlanRequest(None, SimpleNamespace(label=label, movement=SimpleNamespace(id=label)), Scene(), (),
                             label=label)


async def idle(plugin: MotionPlannerPlugin) -> None:
    """Wait until the worker has finished everything queued so far."""
    await asyncio.wrap_future(plugin._executor.submit(lambda: None))


def test_requests_run_in_order_one_at_a_time(monkeypatch):
    """Requests run in the order sent; the planner is busy until the last answer."""
    order = []

    def work(_pool, request, _abort, _log):
        order.append(request.label)
        return SOLVED

    monkeypatch.setattr(motion, "run_plan", work)

    async def scenario():
        plugin = planner()
        answers = [plugin.request_plan(request(f"plan {index}")) for index in range(3)]
        assert plugin.busy
        results = await asyncio.gather(*answers)
        await asyncio.sleep(0)
        assert not plugin.busy and plugin.running == ""
        assert plugin._last == "plan 2: free_home solved by fake: 0 waypoints, 0 tries, 0.0 s"
        plugin.teardown(None)
        return results

    assert asyncio.run(scenario()) == [SOLVED] * 3 and order == ["plan 0", "plan 1", "plan 2"]


def test_a_requests_lines_and_looks_at_its_stop_flag_feed_its_progress_line(monkeypatch):
    """What the work logs is the line's try and step; the line is there from the request's start to its end."""
    started, go, seen = threading.Event(), threading.Event(), []

    def work(_pool, _request, abort, log):
        log("B43_J_transfer: tamp.plan_constrained_dual_arm try 2/3: max_time 120 s, seed 9973")
        log("held plan: smoothing 423 rows")
        seen.append(isinstance(abort, Pulse))
        started.set()
        go.wait(5.0)
        return SOLVED

    monkeypatch.setattr(motion, "run_plan", work)

    async def scenario():
        plugin = planner()
        progress = plugin.plan_progress
        assert not progress.running
        answer = plugin.request_plan(request("plan B43_J_transfer"))
        await asyncio.get_running_loop().run_in_executor(None, started.wait, 5.0)
        text = progress.text
        plugin._status, plugin._details = SimpleNamespace(content=""), SimpleNamespace(content="")
        plugin._plan_line = SimpleNamespace(content="")
        plugin._search, plugin._show_tree = SimpleNamespace(content=""), SimpleNamespace(value=True)
        plugin.draw(None)
        shown = plugin._plan_line.content
        go.set()
        await answer
        await idle(plugin)
        plugin.teardown(None)
        return text, shown, progress.running

    text, shown, running = asyncio.run(scenario())
    time, rest = text.split(" · ", 1)
    assert time.endswith(" of 120 s")
    assert rest == "try 2 of 3 · smoothing 423 rows · motion planner: plan B43_J_transfer"
    # * The panel shows it on two lines: the progress, then what the plan last reported.
    assert "try 2 of 3 · motion planner: plan B43_J_transfer" in shown and ">smoothing 423 rows<" in shown
    assert seen == [True] and not running


class Collisions:
    """The collisions panel, keeping what it is given."""

    def __init__(self):
        """Nothing shown."""
        self.hits, self.shown = {}, []

    def replace(self, source, hits, shown=()):
        """Keep a source's hits and the ticked labels."""
        self.hits[source], self.shown = dict(hits), list(shown)

    def clear(self, source):
        """Drop a source."""
        self.hits.pop(source, None)


def test_the_last_answers_hits_show_in_the_collisions_panel(monkeypatch):
    """A failed plan's hits show by request and place, the first ticked; a solved one shows none, not even its own.

    A solved plan's hits come from tries it gave up on (a shortened retreat).
    """
    goal, swept = SimpleNamespace(where="goal"), SimpleNamespace(where="segment 3 of 9, try 1")
    blocked = SimpleNamespace(where="the nearest step at waypoint 10/10")
    answers = iter([RouteResult(MovementResult("failed", "the goal collides"), Routine.FREE_HOME, hits=(goal, swept)),
                    RouteResult(MovementResult("solved"), Routine.RETREAT_LINEAR, hits=(blocked,))])
    monkeypatch.setattr(motion, "run_plan", lambda *_args: next(answers))
    panel = Collisions()
    ctx = SimpleNamespace(require=lambda name: panel if name == "collisions" else None)

    async def scenario():
        plugin = planner()
        shown = []
        for label in ("plan home", "plan home again"):
            await plugin.request_plan(request(label))
            await asyncio.sleep(0)
            plugin.update(ctx)
            shown.append((dict(panel.hits), list(panel.shown)))
        plugin.teardown(None)
        return shown

    failed, solved = asyncio.run(scenario())
    assert failed == ({"motion_planner": {"plan home: goal": goal, "plan home: segment 3 of 9, try 1": swept}},
                      ["plan home: goal"])
    assert solved[0] == {}


def test_cancel_answers_queued_requests_unrun(monkeypatch):
    """Cancel stops the running request; the queued ones answer "cancelled" without touching a mirror.

    The log says the running one was cancelled after its time of planning, the queued ones before they started.
    """
    started, lines = threading.Event(), []

    def blocking(_pool, _request, abort, _log):
        started.set()
        stopped = abort.wait(5.0)
        return RouteResult(MovementResult("failed", "stopped by its abort" if stopped else "ran out its time"), None)

    monkeypatch.setattr(motion, "run_plan", blocking)

    async def scenario():
        pool = Pool()
        plugin = planner(pool)
        plugin._log = lines.append
        first = plugin.request_plan(request("first"))
        queued = [plugin.request_ik(request("ik")), plugin.request_collisions(request("collisions"))]
        await asyncio.get_running_loop().run_in_executor(None, started.wait, 5.0)
        assert plugin.running == "first"
        plugin._status, plugin._details = SimpleNamespace(content=""), SimpleNamespace(content="")
        plugin._plan_line = SimpleNamespace(content="")
        plugin._search, plugin._show_tree = SimpleNamespace(content=""), SimpleNamespace(value=True)
        plugin.draw(None)
        assert plugin._status.content.count('class="chip-line"') == 1 and "2 queued" in plugin._status.content
        plugin.request_cancel()
        answers = await asyncio.gather(first, *queued)
        plugin.teardown(None)
        return pool, answers

    pool, (first, ik, collisions) = asyncio.run(scenario())
    assert first.result.reason == "stopped by its abort" and ik.reason == collisions.reason == "cancelled"
    assert pool.asked == []
    assert any(line.startswith("first: cancelled after ") for line in lines)
    assert {"ik: cancelled before it started", "collisions: cancelled before it started"} <= set(lines)
    assert not any(line.startswith(("ik: cancelled after", "collisions: cancelled after")) for line in lines)


def test_the_last_answer_is_one_line_with_a_short_hover():
    """An answer listing many collision pairs stays one line, red only if it failed, its hover cut (`hover`)."""
    plugin = planner()
    plugin._status, plugin._details = SimpleNamespace(content=""), SimpleNamespace(content="")
    plugin._plan_line = SimpleNamespace(content="")
    plugin._search, plugin._show_tree = SimpleNamespace(content=""), SimpleNamespace(value=True)
    plugin._last = "B20_J_transfer: collides: " + ", ".join(f"link_{k} vs bar_{k}" for k in range(40))
    for failed in (True, False):
        plugin._last_failed = failed
        plugin.draw(None)
        title = plugin._details.content.split('title="')[1].split('"')[0]
        assert title == hover(plugin._last) != plugin._last and "white-space:nowrap" in plugin._details.content
        assert (f"color:{FAIL}" in plugin._details.content) == failed
    assert 'title=""' not in plugin._status.content


def test_a_callers_timeout_stops_the_search(monkeypatch):
    """A caller giving up (its timeout cancels the future) sets the request's abort, so the worker stops."""
    stopped = []

    def slow(_pool, _request, abort, _log):
        stopped.append(abort.wait(5.0))
        return SOLVED

    monkeypatch.setattr(motion, "run_plan", slow)

    async def scenario():
        plugin = planner()
        answer = plugin.request_plan(request("slow"))
        with pytest.raises(asyncio.TimeoutError):
            async with timeout(0.05):
                await answer
        await idle(plugin)
        plugin.teardown(None)

    asyncio.run(scenario())
    assert stopped == [True]


@pytest.mark.safety
def test_a_caller_cancelling_its_plan_frees_the_worker_for_the_next_request(monkeypatch):
    """A caller cancelling the future it waits on (the guide's Cancel) ends the running search, and the next one runs.

    The search sees its abort flag, and the log says that the planner is free.
    """
    started, lines = threading.Event(), []

    def search(_pool, request, abort, _log):
        if request.label == "next":
            return SOLVED
        started.set()
        return RouteResult(MovementResult("failed", "cancelled" if abort.wait(5.0) else "ran out its time"), None)

    monkeypatch.setattr(motion, "run_plan", search)

    async def scenario():
        plugin = planner()
        plugin._log = lines.append
        held = plugin.request_plan(request("held"))
        await asyncio.get_running_loop().run_in_executor(None, started.wait, 5.0)
        held.cancel()
        answer = await plugin.request_plan(request("next"))
        plugin.teardown(None)
        return answer

    assert asyncio.run(scenario()) is SOLVED
    assert len(lines) == 2 and lines[0].startswith("held: cancelled after ")
    assert lines[0].endswith("the planner is free")
    assert lines[1].startswith("next: free_home solved")


def test_what_the_worker_prints_goes_to_the_tamp_log(monkeypatch, capfd):
    """Python's and C's stdout on the worker reach `_log_tamp` line by line; fd 1 is as before once the work is done.

    Outside pytest's capture, as in the monitor: `print` goes through fd 1 there.
    """
    def work(_pool, _request, _abort, _log):
        print("[ssik] hello")
        os.write(1, b"b3Printf\n")
        return SOLVED

    monkeypatch.setattr(motion, "run_plan", work)
    lines = []

    async def scenario():
        plugin = planner()
        plugin._log_tamp = lines.append
        answer = await plugin.request_plan(request("plan"))
        await idle(plugin)
        plugin.teardown(None)
        return answer

    with capfd.disabled():
        before = os.fstat(1)
        answer = asyncio.run(scenario())
        after = os.fstat(1)
    assert answer is SOLVED and sorted(lines) == ["[ssik] hello", "b3Printf"]
    assert (after.st_dev, after.st_ino) == (before.st_dev, before.st_ino)


def test_errors_come_back_as_failed_answers(tmp_path):
    """The real work, failing inside: every kind of request answers with the error, none raises."""
    process = write(build_process(tmp_path), tmp_path / "p")
    loaded = loaded_process(load_process(Path(process.folder), DATA))
    cindy = robot_config(CINDY)
    live = robot_id(cindy.serial)
    snapshot = Scene(robots={live: RobotObject(live, cindy.model, Pose(), {})})
    asked = MotionPlanRequest(loaded, loaded.steps[2], snapshot, (cindy,))

    async def scenario():
        plugin = planner()
        answers = await asyncio.gather(plugin.request_plan(asked), plugin.request_ik(asked),
                                       plugin.request_collisions(asked))
        plugin.teardown(None)
        return answers

    plan, ik, collisions = asyncio.run(scenario())
    reason = "the planner raised RuntimeError('no mirror here')"
    assert plan.result.status == "failed" and (plan.result.reason, ik.reason, collisions.reason) == (reason,) * 3


def test_describe_a_servo_step():
    """A servo step's line: the route's line with each flange's correction in mm; nothing left; a failure fails."""
    left, right = "robots/cindy/left_ur_arm_tool0", "robots/cindy/right_ur_arm_tool0"
    moved = RouteResult(MovementResult("solved"), Routine.INSERT, planner="tamp.plan_constrained_dual_arm_linear",
                        attempts=1, seconds=1.25, waypoints=4, hits=(SimpleNamespace(where="goal by IK"),))
    step = ServoStep(moved, {left: 0.0103, right: 0.00981}, False)
    assert describe(step) == ("servo insert solved by tamp.plan_constrained_dual_arm_linear: 4 waypoints, 1 tries, "
                              "1.2 s; correction left_ur_arm_tool0 10.30 mm, right_ur_arm_tool0 9.81 mm", False)
    nothing = ServoStep(RouteResult(MovementResult("not_planned", "nothing left to plan"), Routine.INSERT),
                        {left: 0.0001, right: 0.00015}, True)
    assert nothing.ok and describe(nothing) == ("servo: nothing left to plan (left_ur_arm_tool0 0.10 mm, "
                                                "right_ur_arm_tool0 0.15 mm)", False)
    failed = ServoStep(RouteResult(MovementResult("failed", "no IK for the servo target (ssik): out of reach"),
                                   Routine.INSERT), {}, False)
    assert not failed.ok and describe(failed) == ("servo insert failed: no IK for the servo target (ssik): out of "
                                                  "reach", True)
    assert list(hits_of("servo 1/8 B20_J_insert", step)) == ["servo 1/8 B20_J_insert: goal by IK"]


def test_teardown_closes_the_pool_once():
    """Teardown closes the mirrors on the worker, once, and waits for it."""
    pool = Pool()
    planner(pool).teardown(None)
    assert pool.closed == 1


@pytest.mark.slow
def test_the_service_on_the_purged_process():
    """B20's transfer at its design base: the authored goal by ssik, the free transfer planned, the start checked.

    Teardown closes the mirror.
    """
    if ssik_unavailable() is not None:
        pytest.skip(ssik_unavailable())
    purged = purged_process()
    configs = tuple(robot_config(serial) for serial in (ALICE, BELLE, CINDY))
    asked = MotionPlanRequest(purged, step(purged, "B20_J_transfer"), design_scene(purged, "B20_J_transfer"), configs,
                              transfer_as_free=True)

    async def scenario():
        plugin = MotionPlannerPlugin()
        plugin._log = lambda _line: None
        answers = (await plugin.request_ik(asked), await plugin.request_plan(asked),
                   await plugin.request_collisions(asked))
        worlds = plugin._worlds
        plugin.teardown(None)
        return plugin, worlds, answers

    plugin, worlds, (check, plan, report) = asyncio.run(scenario())
    assert check.ok and check.ik.backend == "ssik" and check.max_from_authored <= 1e-6, check.reason
    assert plan.ok and plan.routine is Routine.TRANSFER_FREE and plan.planner == "tamp.plan_free_dual_arm"
    assert report.reason == "" and report.pairs == ()
    assert worlds == ("a200-0806",) and plugin._pool.serials == ()


def test_a_free_searchs_trees_are_drawn_every_two_seconds_and_go_when_a_path_is_found(monkeypatch):
    """Each tree's edges at both tool0s, the gap and its label; a newer iteration waits TREE_PERIOD; a path clears."""
    plugin, scene, now = planner(), FakeScene(), [100.0]
    monkeypatch.setattr(motion.time, "monotonic", lambda: now[0])
    plugin._status, plugin._details = SimpleNamespace(content=""), SimpleNamespace(content="")
    plugin._plan_line = SimpleNamespace(content="")
    plugin._search, plugin._show_tree = SimpleNamespace(content=""), SimpleNamespace(value=True)
    ctx = SimpleNamespace(view=SimpleNamespace(scene=scene, scene_root="/plugin"))

    def view(nodes: int, found: bool = False) -> TreeView:
        """The start, the goal, and `nodes` - 2 nodes grown from the start in a line; two arms, 0.5 m apart."""
        configs = np.array([[0.1 * k, 0.0] for k in range(nodes - 1)] + [[2.0, 0.0]])[[0, -1, *range(1, nodes - 1)]]
        points = np.stack([np.column_stack([configs[:, 0], np.full(nodes, side), np.zeros(nodes)])
                           for side in (0.0, 0.5)], axis=1)
        parents, trees = np.array([-1, -1, 0, *range(2, nodes - 1)]), np.array([0, 1] + [0] * (nodes - 2))
        return TreeView("try 1/3", 1, 3, nodes, 50, configs, points, parents, trees, over=found, found=found)

    plugin._running, plugin._tree.view = "plan B20_J_transfer", view(3)
    plugin._tree._probes = [(np.zeros((2, 3)), False), (np.ones((2, 3)), True)]
    plugin.draw(ctx)
    checks, = scene.of_kind("point_cloud")
    assert checks.args[0].shape == (4, 3) and checks.args[1].tolist() == [[*motion.CHECK_COLOR]] * 2 + [
        [*motion.HIT_COLOR]] * 2, "each check at both tool0s, red where it collided"
    edges, gap = scene.of_kind("line_segments")
    assert edges.name == "/plugin/tree/0" and edges.args[0].shape == (2, 2, 3), "one edge, at each arm's tool0"
    assert gap.name == "/plugin/tree/gap" and np.allclose(gap.args[0][:, 0, 0], 0.1)
    assert scene.of_kind("label")[0].args == ("trees 1.90 rad apart",)
    assert plugin.progress == "try 1/3 · run 1/3 · it 3/50 · gap 1.90 rad · 2+1 nodes · 2 checks"
    assert "gap 1.90 rad" in plugin._search.content
    plugin._tree.view, plugin._tree._probes = view(4), []
    plugin.draw(ctx)
    assert len(scene.nodes) == 4 and "it 3/50" in plugin.progress, "a newer iteration waits for TREE_PERIOD"
    now[0] += motion.TREE_PERIOD
    plugin.draw(ctx)
    assert len(scene.nodes) == 7 and plugin.progress.endswith("it 4/50 · gap 1.80 rad · 3+1 nodes")
    plugin._tree.view = view(4, found=True)
    plugin.draw(ctx)
    assert plugin._tree_nodes == plugin._check_nodes == [] and len(scene.nodes) == 7, "a found path clears at once"
    plugin._running = ""
    assert plugin.progress == ""


def test_each_robot_has_a_tab_with_its_window_and_ticking_one_moves_the_window(monkeypatch):
    """Tabs as in Control, one per robot with arms; ticking a second robot unticks the first and opens on the second."""
    calls = []
    monkeypatch.setattr(motion, "with_guesses", lambda snapshot, _robot: (snapshot, ()))
    plugin = planner(SimpleNamespace(serials=(), tree=None, log=None, close=lambda: None,
                                     set_gui=lambda gui, _scene, serial: calls.append((gui, serial))))
    ctx = FakeContext(robots=(SimpleNamespace(serial=ALICE, arms=("arm",)), SimpleNamespace(serial=BELLE, arms=()),
                              SimpleNamespace(serial=CINDY, arms=("left", "right"))))
    tabs = []
    add_tab_group = ctx.gui.add_tab_group

    def tab_group(*args, **options):
        group = add_tab_group(*args, **options)
        add_tab = group.add_tab
        group.add_tab = lambda label, icon=None: tabs.append((label, icon)) or add_tab(label, icon)
        return group

    ctx.gui.add_tab_group = tab_group

    async def scenario():
        plugin.setup(ctx)
        boxes = plugin._window_boxes
        assert list(boxes) == [ALICE, CINDY]
        boxes[ALICE].value = True
        boxes[ALICE].callback(True)
        await asyncio.gather(*ctx._tasks)
        boxes[CINDY].value = True
        boxes[CINDY].callback(True)
        await asyncio.gather(*ctx._tasks)
        return boxes[ALICE].value

    alice_ticked = asyncio.run(scenario())
    plugin.teardown(None)
    assert tabs == [(ALICE.split("-")[-1], viser.Icon.ROBOT), (CINDY.split("-")[-1], viser.Icon.ROBOT)]
    assert calls == [(True, ALICE), (True, CINDY)] and not alice_ticked
