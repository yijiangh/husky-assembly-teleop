"""The assembly_run plugin on a small written process: opening its run, selecting, marking, reopening, new runs."""

from __future__ import annotations

import asyncio
from dataclasses import replace
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from planning_fixtures import DATA
from plugin_fakes import FakeContext
from process_fixtures import JOINTS, build_process, with_action, write_robot_files

from husky_assembly_teleop.plugins.assembly_run.panel import RunPanel
from husky_assembly_teleop.plugins.assembly_run.plugin import AssemblyRunPlugin
from husky_assembly_teleop.plugins.process.loading import load_process
from husky_assembly_teleop.plugins.process.placement import placed
from husky_assembly_teleop.robot_interface.base import BaseState
from husky_assembly_teleop.robot_interface.robot_lease import Lease, LeaseSlot, take_lease
from husky_assembly_teleop.shared.assembly_planning.process_steps import loaded_process
from husky_assembly_teleop.shared.assembly_planning.steps import first_step
from husky_assembly_teleop.shared.execution.basis import basis_of, stale_reason
from husky_assembly_teleop.shared.process_contract import Selection
from husky_assembly_teleop.shared.runs.runs import (ASSUMED, DONE, LIVE, PENDING, RunSettings, find_runs, read_events,
                                                    read_run)
from scaffolding_assembly_core.geometry import Pose
from scaffolding_assembly_core.process import write
from scaffolding_assembly_core.robot import RobotObject
from scaffolding_assembly_core.scene import Scene
from ur_dashboard_msgs.msg import SafetyMode

CINDY, ALICE = "robots/a200-0806", "robots/a200-0804"


@pytest.fixture(autouse=True)
def _no_git(monkeypatch):
    """A run records the commits by running git: left out, to keep the tests quick."""
    monkeypatch.setattr("husky_assembly_teleop.shared.runs.runs.commits",
                        lambda: {"monitor": "", "core": "", "tamp": ""})


class FakeProcess:
    """The process plugin as assembly_run sees it: a selection, the transfer workaround, the steps others selected.

    `loaded` is the process with its steps, for the tests' step indices; the selection serves its `Process`. `index` is
    the operator's pick in the panel; `marks` the actions' marks last given.
    """

    def __init__(self, process):
        """Select the first movement of `process`; the workaround on, as at start."""
        self.loaded, self.index, self.selected = loaded_process(process), 0, []
        self.transfer_as_free = True
        self.marks: dict[str, str] = {}
        self.authored, self.placement, self.placements = self.loaded.process, Pose(), []
        self.grasp_offsets, self.grasp_requests = {}, []
        self.base_offsets, self.base_requests = {}, []
        self.stations, self.station_requests = {}, []

    def request_placement(self, placement) -> None:
        """Place the build: a new placed process, the same authored one."""
        self.placements.append(placement)
        self.placement = placement
        self.loaded = loaded_process(placed(self.authored, placement))

    def request_base_offsets(self, offsets) -> None:
        """Note the base offsets."""
        self.base_requests.append(dict(offsets))
        self.base_offsets = dict(offsets)

    def request_stations(self, stations) -> None:
        """Note the loading stations."""
        self.station_requests.append(dict(stations))
        self.stations = dict(stations)

    def request_grasp_offsets(self, offsets) -> None:
        """Note the grasp offsets: a new process, the same authored one."""
        self.grasp_requests.append(dict(offsets))
        self.grasp_offsets = dict(offsets)
        self.loaded = loaded_process(replace(placed(self.authored, self.placement)))

    @property
    def selection(self) -> Selection:
        """The selected movement."""
        step = self.loaded.steps[self.index]
        return Selection(self.loaded.process, self.index, step.action, step.movement)

    def request_select(self, index: int) -> None:
        """Note the selection."""
        self.selected.append(index)
        self.index = index

    def request_marks(self, marks) -> None:
        """Keep the marks."""
        self.marks = dict(marks)

    def request_carry(self, carry) -> None:
        """Nothing to draw."""


class Lab:
    """A process written to a scratch folder, Cindy configured, live from `live_from` (ROS time) on, never if None."""

    def __init__(self, folder: Path, live_from: float | None = 0.0, alice: bool = False):
        """Write the process and make the context; with `alice`, Alice is in the scene too, always live."""
        self.folder = folder
        urdf, _ = write_robot_files(folder / "robot")
        self.model = SimpleNamespace(urdf=urdf, tools={}, movable_joints=JOINTS)
        config = SimpleNamespace(serial="a200-0806", model=self.model, arms=(), source_urdf=urdf)
        self.live_from, self.alice = live_from, alice
        write(build_process(folder), folder / "p")
        self.ctx = FakeContext(robots=(config,), step=self.tick)
        self.tick(self.ctx.t)

    def tick(self, t: float) -> None:
        """Cindy measured now while live; otherwise her last measurements grow old."""
        live = self.live_from is not None and t >= self.live_from
        stamp = t if live else None
        robots = {CINDY: RobotObject(CINDY, self.model, Pose((1.0, 2.0, 0.0)), {name: 0.1 for name in JOINTS},
                                     base_time=stamp, joints_time=stamp)}
        if self.alice:
            robots[ALICE] = RobotObject(ALICE, self.model, Pose((-1.0, 0.0, 0.0)), {name: 1.0 for name in JOINTS},
                                        base_time=t, joints_time=t)
        self.ctx.scene.snapshot = Scene(robots=robots)

    def moving(self, live: str, executing: bool) -> None:
        """Say whether a robot's arm runs a trajectory, as `world.robots[serial].arms[...].state.is_executing`."""
        state = SimpleNamespace(is_executing=executing, safety_mode=None)
        serial = live.split("/", 1)[1]
        self.ctx.world.robots[serial] = SimpleNamespace(
            arms={"arm": SimpleNamespace(state=state, end_effector=None, simulation=None)},
            base=SimpleNamespace(state=BaseState(), simulation=None), lease_slot=LeaseSlot(serial))

    def lease_to_exec(self, serial: str) -> Lease:
        """Lease a robot as movement_exec does while a step runs."""
        return take_lease([self.ctx.world.robots[serial].lease_slot], "movement_exec: exec B21_H_approach",
                          owner="movement_exec")

    def plugin(self) -> tuple[AssemblyRunPlugin, FakeProcess]:
        """A new plugin, as after a restart, on the process loaded again."""
        process = FakeProcess(load_process(self.folder / "p", DATA))
        self.ctx.plugins["process"] = process
        plugin = AssemblyRunPlugin()
        plugin._ctx = self.ctx
        return plugin, process


async def settle(plugin: AssemblyRunPlugin) -> None:
    """Wait for the plugin's tasks, then for its queued writes."""
    while plugin._tasks:
        await asyncio.gather(*list(plugin._tasks), return_exceptions=True)
    await asyncio.wrap_future(plugin._writer.submit(lambda: None))
    await asyncio.sleep(0)


async def opened(lab: Lab) -> tuple[AssemblyRunPlugin, FakeProcess]:
    """A new plugin that has opened the process's run and selected its current step."""
    plugin, process = lab.plugin()
    plugin.update(lab.ctx)
    await settle(plugin)
    return plugin, process


def first_index(process: FakeProcess, action_id: str) -> int:
    """The step index of an action's first step, the transfer workaround on."""
    process_ = process.loaded.process
    return process.loaded.index_of(action_id, first_step(process_, process_.actions[action_id], True))


def runs(lab: Lab) -> list[Path]:
    """The run folders written so far."""
    folder = lab.folder / "p" / "runs"
    return sorted(folder.iterdir()) if folder.is_dir() else []


def test_selects_the_first_pending_action_once_its_robot_is_live(tmp_path):
    """No run yet: the first action becomes current once Cindy is live, a second later; nothing is written."""
    lab = Lab(tmp_path, live_from=11.0)

    async def scenario():
        plugin, process = await opened(lab)
        assert process.selected == [first_index(process, "B1_J_joint")]
        assert 11.0 <= lab.ctx.t < 11.2 and not lab.ctx.lines("warn")
        assert plugin.view.current[0] == "B1_J_joint" and plugin.view.folder is None and runs(lab) == []
        assert set(plugin.view.statuses.values()) == {PENDING}

    asyncio.run(scenario())


def test_selects_anyway_after_15_s_with_a_warning(tmp_path):
    """Cindy never live: after 15 s the first action is selected anyway, with a warning."""
    lab = Lab(tmp_path, live_from=None)

    async def scenario():
        _plugin, process = await opened(lab)
        assert process.selected == [first_index(process, "B1_J_joint")] and lab.ctx.t >= 25.0
        assert any("not live after 15 s" in line for line in lab.ctx.lines("warn"))

    asyncio.run(scenario())


@pytest.mark.safety
def test_the_process_is_wrapped_once_so_a_plan_stays_ready_until_a_reload(tmp_path):
    """The run's process is one object while the process plugin serves the same `Process`; a reload makes a new one.

    Plans compare it by identity: one made on it stays ready over ticks, and goes stale once the process loads again.
    """
    lab = Lab(tmp_path)

    async def scenario():
        plugin, process = await opened(lab)
        view = plugin.view
        loaded, run = view.process, plugin._run
        step = loaded.steps[loaded.index_of(*view.current)]
        basis = basis_of(lab.ctx.scene.snapshot, loaded, step, "a200-0806", (), {}, True, view.statuses, False,
                         lab.ctx.t)

        def reason() -> str:
            now = plugin.view
            return stale_reason(basis, lab.ctx.scene.snapshot, loaded=now.process, current=now.current,
                                transfer_as_free=True, ignore_built=False,
                                statuses=now.statuses)

        reasons = []
        for _ in range(10):
            plugin.update(lab.ctx)
            await lab.ctx.next_tick()
            reasons.append(reason())
        assert plugin.view.process is loaded and plugin._run is run and reasons == [""] * 10
        process.loaded = loaded_process(load_process(lab.folder / "p", DATA))
        plugin.update(lab.ctx)
        assert plugin.view.process is not loaded and reason() == "the process was loaded again since planning"

    asyncio.run(scenario())


def test_mark_done_live_starts_the_run_and_moves_on(tmp_path):
    """Marking with Cindy live: the run starts, Cindy's end is recorded live, the next action is selected."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, process = await opened(lab)
        plugin.request_mark_done()
        await settle(plugin)
        return plugin, process

    plugin, process = asyncio.run(scenario())
    folder, = runs(lab)
    run = read_run(folder)
    record = run.progress.actions["B1_J_joint"]
    assert (record.status, record.assumed, record.ends[CINDY].source) == (DONE, False, LIVE)
    assert run.progress.robots[CINDY].after_action == "B1_J_joint"
    assert run.progress.current == plugin.view.current and plugin.view.current[0] == "B1_H_hold"
    assert process.selected[-1] == first_index(process, "B1_H_hold")
    assert [event["event"] for event in read_events(folder)] == ["new_run", "mark_done"]


def test_mark_done_not_live_needs_a_second_click(tmp_path):
    """Cindy not live: one click only says so and waits, a minute too; another request forgets it; a second marks it.

    Marked with the export's end, assumed.
    """
    lab = Lab(tmp_path, live_from=None)

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_mark_done()
        await settle(plugin)
        assert runs(lab) == [] and plugin.view.statuses["B1_J_joint"] == PENDING
        assert "press Mark done again to record" in plugin._message and plugin.again == "mark B1_J_joint"
        lab.ctx.t += 60.0
        plugin.update(lab.ctx)
        assert plugin.again == "mark B1_J_joint", "the second press waits with no time limit"
        plugin.request_set_current("B1_J_joint")
        assert plugin.again == "", "another request forgets it"
        plugin.request_mark_done()
        await settle(plugin)
        assert runs(lab) == [] and plugin.again == "mark B1_J_joint"
        lab.ctx.t += 9.0
        plugin.request_mark_done()
        await settle(plugin)
        return plugin

    plugin = asyncio.run(scenario())
    run = read_run(runs(lab)[0])
    record = run.progress.actions["B1_J_joint"]
    assert record.status == DONE and record.assumed and record.ends[CINDY].source == ASSUMED
    assert record.ends[CINDY].joints["left_joint1"] == 0.5  # the insert's target
    assert plugin.view.assumed == frozenset({"B1_J_joint"})


def test_reopen_puts_the_action_back(tmp_path):
    """Reopening the marked action: pending again, current again, Cindy's record from it dropped."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, process = await opened(lab)
        plugin.request_mark_done()
        await settle(plugin)
        plugin.request_reopen("B1_J_joint")
        await settle(plugin)
        return plugin, process

    plugin, process = asyncio.run(scenario())
    run = read_run(runs(lab)[0])
    assert run.progress.actions["B1_J_joint"].status == PENDING and CINDY not in run.progress.robots
    assert plugin.view.current[0] == "B1_J_joint" and process.selected[-1] == first_index(process, "B1_J_joint")
    assert read_events(run.folder)[-1]["event"] == "reopen"


def test_new_run_on_a_second_click_keeps_the_old_one(tmp_path):
    """New run: one click waits, a minute too; a double click doesn't count; a later one starts a new folder.

    Every action pending in it; the first run's files unchanged.
    """
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_mark_done()
        await settle(plugin)
        first, = runs(lab)
        before = (first / "progress.json").read_bytes()
        plugin.request_new_run()
        lab.ctx.t += 60.0
        plugin.update(lab.ctx)
        await settle(plugin)
        assert len(runs(lab)) == 1 and "press New run again to confirm" in plugin._message
        assert plugin.again == "new run", "the second press waits with no time limit"
        plugin.request_continue()  # * another request forgets it
        await settle(plugin)
        assert plugin.again == ""
        plugin.request_new_run()
        plugin.request_new_run()  # * a double click: too soon to count
        await settle(plugin)
        assert len(runs(lab)) == 1 and plugin.again == "new run"
        lab.ctx.t += 1.0
        plugin.request_new_run()
        await settle(plugin)
        assert (first / "progress.json").read_bytes() == before
        return plugin

    plugin = asyncio.run(scenario())
    first, second = runs(lab)
    assert plugin.view.folder == second and set(plugin.view.statuses.values()) == {PENDING}
    assert {record.status for record in read_run(second).progress.actions.values()} == {PENDING}
    assert plugin.view.current[0] == "B1_J_joint"


def test_a_restart_continues_the_run(tmp_path):
    """A new plugin on the same process continues its run: statuses, robot records and the current action kept."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_mark_done()
        await settle(plugin)
        plugin.teardown(lab.ctx)
        again, process = await opened(lab)
        return plugin, again, process

    plugin, again, process = asyncio.run(scenario())
    assert again.view.folder == plugin.view.folder and again.view.statuses["B1_J_joint"] == DONE
    assert again.view.current == plugin.view.current and process.selected == [first_index(process, "B1_H_hold")]
    assert set(again._progress().robots) == {CINDY}
    assert [event["event"] for event in read_events(again.view.folder)][-1] == "session"


def test_another_export_is_offered_and_continued(tmp_path):
    """After a re-export the old run is only offered; marking is refused until Continue carries it into a new run."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_mark_done()
        await settle(plugin)
        changed = with_action(build_process(tmp_path), "B1_H_hold", label="hold B1 tight")
        write(changed, lab.folder / "p", overwrite=True)
        again, _process = await opened(lab)
        assert again.view.offer == plugin.view.folder.name and again.view.folder is None
        again.request_mark_done("B1_H_hold")
        assert "another export" in again._message and len(runs(lab)) == 1
        again.request_continue()
        await settle(again)
        return again

    again = asyncio.run(scenario())
    assert len(runs(lab)) == 2 and again.view.offer == "" and again.view.statuses["B1_J_joint"] == DONE
    info = json.loads((again.view.folder / "run.json").read_text())
    assert info["continued_from"] == runs(lab)[0].name and info["changed_since"] == ["B1_H_hold"]


def test_settings_are_saved_with_the_run(tmp_path):
    """A setting change starts the run and is saved; a restart reads it back; a split out of range is refused."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_settings(spiral=True, insert_split_mm=12)
        await settle(plugin)
        plugin.request_settings(insert_split_mm=40.0)
        assert "must be 0 to 30 mm" in plugin._message
        again, _process = await opened(lab)
        return again

    again = asyncio.run(scenario())
    settings = again.view.settings
    assert (settings.spiral, settings.insert_split_mm) == (True, 12.0)
    assert read_events(again.view.folder)[1]["event"] == "settings"


def test_view_is_the_same_object_until_something_changes(tmp_path):
    """Two reads without a change give one view; a change gives a new one, the old one unchanged."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        first = plugin.view
        assert plugin.view is first
        plugin.request_set_current("B1_R_release")
        second = plugin.view
        assert second is not first and second.current[0] == "B1_R_release" and first.current[0] == "B1_J_joint"

    asyncio.run(scenario())


def test_record_writes_an_event_and_a_movement_file(tmp_path):
    """Records go into the run: an event with its data, or a movement file the event names."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_record("check_goal", action="B1_J_joint", movement="B1_M2_insert", data={"ok": True})
        await settle(plugin)
        plugin.request_record("planned", action="B1_J_joint", movement="B1_M2_insert", file={"waypoints": 3})
        await settle(plugin)
        return plugin

    plugin = asyncio.run(scenario())
    events = read_events(plugin.view.folder)
    assert events[1]["event"] == "check_goal" and events[1]["data"] == {"ok": True}
    assert events[2]["file"] == "movements/B1_J_joint/B1_M2_insert.1.json"
    assert json.loads((plugin.view.folder / events[2]["file"]).read_text())["waypoints"] == 3


def test_an_estop_goes_into_a_begun_run_at_the_current_step_and_begins_none(tmp_path):
    """Before the first write a stop makes no run folder; the run says the stop it began with, then each change."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        lab.moving(CINDY, False)
        robot = lab.ctx.world.robots["a200-0806"]
        robot.arms["arm"].state.safety_mode = SafetyMode.ROBOT_EMERGENCY_STOP
        plugin.update(lab.ctx)
        await settle(plugin)
        assert plugin.view.folder is None and runs(lab) == []
        plugin.request_record("check_goal", data={"ok": True})
        await settle(plugin)
        plugin.update(lab.ctx)
        robot.arms["arm"].state.safety_mode = SafetyMode.NORMAL
        plugin.update(lab.ctx)
        robot.base.state.estopped = True
        plugin.update(lab.ctx)
        await settle(plugin)
        return plugin

    plugin = asyncio.run(scenario())
    events = read_events(plugin.view.folder)
    assert [event["event"] for event in events[-3:]] == ["safety_mode", "safety_mode", "base_estop"]
    assert events[-3]["data"]["mode"] == "robot emergency stop" and events[-3]["data"]["was"] is None
    assert events[-2]["data"] == {"serial": "a200-0806", "arm": "arm", "mode": "normal", "was": "robot emergency stop"}
    action, _index = plugin.view.current
    assert events[-2]["action"] == action and events[-2]["movement"]


def test_record_writes_a_servo_file_and_draws_its_figure_beside_it(tmp_path):
    """A servo record goes under servo/ with its figure as .png; a figure that fails leaves the JSON and the event."""
    lab = Lab(tmp_path)
    drawn = []

    def draw(payload, path):
        drawn.append((payload, path))
        path.write_text("png")

    def fail(payload, path):
        raise ValueError("no axes")

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_record("servo", action="B1_J_joint", movement="B1_M2_insert", file={"passes": 2}, kind="servo",
                              figure=draw)
        await settle(plugin)
        plugin.request_record("servo", action="B1_J_joint", movement="B1_M2_insert", file={"passes": 1},
                              data={"status": "failed"}, kind="servo", figure=fail)
        await settle(plugin)
        return plugin

    plugin = asyncio.run(scenario())
    folder = plugin.view.folder
    events = read_events(folder)
    assert events[1]["file"] == "servo/B1_J_joint/B1_M2_insert.1.json" and "data" not in events[1]
    first = json.loads((folder / events[1]["file"]).read_text())
    assert (first["kind"], first["passes"]) == ("servo", 2)
    assert drawn == [({"passes": 2}, folder / "servo" / "B1_J_joint" / "B1_M2_insert.1.png")]
    assert drawn[0][1].read_text() == "png"
    # * The failed figure: the record and its event are still written, the event's data saying why there is no plot.
    assert events[2]["file"] == "servo/B1_J_joint/B1_M2_insert.2.json"
    assert json.loads((folder / events[2]["file"]).read_text())["passes"] == 1
    assert events[2]["data"] == {"status": "failed", "figure_error": "ValueError('no axes')"}
    assert not (folder / "servo" / "B1_J_joint" / "B1_M2_insert.2.png").exists()
    assert not lab.ctx.lines("error") and not plugin._save_error


def test_the_panel_and_the_process_rows_show_the_run_and_its_buttons_ask_the_plugin(tmp_path):
    """Mark done, Reopen, New run and a setting reach the plugin; each action's mark goes to the process panel's rows.

    Mark done and New run say on their button when they wait for a second press; New run turns amber too.
    """
    lab = Lab(tmp_path)

    async def scenario():
        plugin, process = await opened(lab)
        plugin._panel = RunPanel(lab.ctx, plugin)
        gui = lab.ctx.gui
        mark, reopen, _take = gui.of_kind("button")
        run, = gui.of_kind("button_group")
        mark.callback()
        await settle(plugin)
        plugin.update(lab.ctx)
        assert set(process.marks) == set(process.loaded.process.schedule)
        assert [process.marks[action] for action in ("B1_J_joint", "B1_H_hold")] == ["done", "pending"]
        assert plugin.view.current[0] == "B1_H_hold"
        run.callback("New run")
        plugin.draw(lab.ctx)
        assert run.options[2] == "New run?" and mark.label == "B1_H_hold done"
        assert "cindy     live now" in plugin._panel._robots.content and "<style>" in gui.widgets[-1].content
        assert plugin._panel._status.content.count('class="chip-line"') == 1
        reopen.callback()
        plugin.draw(lab.ctx)
        assert run.options[2] == "New run" and "B1_H_hold" in plugin._message
        gui.of_kind("checkbox")[0].callback(True)
        await settle(plugin)
        assert plugin.view.settings.spiral

    asyncio.run(scenario())


def test_an_assumed_mark_shows_in_the_process_rows(tmp_path):
    """Marked with Cindy not live: the action's mark is "assumed"; the button asked for its second press before."""
    lab = Lab(tmp_path, live_from=None)

    async def scenario():
        plugin, process = await opened(lab)
        plugin._panel = RunPanel(lab.ctx, plugin)
        mark, _reopen, _take = lab.ctx.gui.of_kind("button")
        mark.callback()
        plugin.draw(lab.ctx)
        assert mark.label == "B1_J_joint done?"
        lab.ctx.t += 1.0
        mark.callback()
        await settle(plugin)
        plugin.update(lab.ctx)
        plugin.draw(lab.ctx)
        assert mark.label == f"{plugin.view.current[0]} done" and process.marks["B1_J_joint"] == "assumed"

    asyncio.run(scenario())


def test_the_run_follows_a_movement_picked_in_the_process_panel(tmp_path):
    """A pick in the process panel becomes the run's current movement, saved; the run selects nothing itself."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, process = await opened(lab)
        plugin.request_settings(spiral=True)
        await settle(plugin)
        selected = list(process.selected)
        process.index = 4
        plugin.update(lab.ctx)
        await settle(plugin)
        # * Written once the picking stops, not at every pick.
        assert read_run(plugin.view.folder).progress.current != plugin.view.current
        lab.ctx.t += 2.0
        plugin.update(lab.ctx)
        await settle(plugin)
        return plugin, process, selected

    plugin, process, selected = asyncio.run(scenario())
    step = process.loaded.steps[4]
    assert plugin.view.current == (step.action.id, step.movement_index) and process.selected == selected
    assert read_run(plugin.view.folder).progress.current == plugin.view.current


def test_a_pick_in_the_process_panel_drops_a_waiting_mark(tmp_path):
    """Mark done waits for its second click; another action picked: it waits no more, so the next click only asks."""
    lab = Lab(tmp_path, live_from=None)

    async def scenario():
        plugin, process = await opened(lab)
        plugin.request_mark_done()
        assert plugin.again == "mark B1_J_joint"
        process.index = first_index(process, "B1_R_release")
        plugin.update(lab.ctx)
        assert plugin.again == "" and plugin.view.current[0] == "B1_R_release"
        lab.ctx.t += 1.0
        plugin.request_mark_done()
        await settle(plugin)
        return plugin

    plugin = asyncio.run(scenario())
    assert runs(lab) == [] and plugin.again == "mark B1_R_release"
    assert set(plugin.view.statuses.values()) == {PENDING}


def test_the_runs_own_selection_is_not_taken_for_a_pick(tmp_path):
    """A movement the panel doesn't list selects another there: the run keeps the movement it made current."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, process = await opened(lab)
        listed = first_index(process, "B1_H_hold")
        process.request_select = lambda _index: setattr(process, "index", listed)
        plugin.request_set_current("B1_H_hold", 1)
        plugin.update(lab.ctx)
        await settle(plugin)
        return plugin

    assert asyncio.run(scenario()).view.current == ("B1_H_hold", 1)


def test_a_pick_made_while_a_step_has_a_robots_lease_is_never_followed(tmp_path):
    """A pick while movement_exec has a robot's lease only shows that movement: the run stays on its step, then too.

    When the step ends without moving on (failed, cancelled, a dry run), the panel goes back to the run's movement, and
    that is not taken for a pick. Once the lease is given back, the next pick is followed again.
    """
    lab = Lab(tmp_path, alice=True)

    async def scenario():
        plugin, process = await opened(lab)
        lab.moving(ALICE, False)
        current = plugin.view.current
        lease = lab.lease_to_exec("a200-0804")
        process.index = 4
        plugin.update(lab.ctx)
        assert plugin.view.current == current
        lease.release()
        plugin.update(lab.ctx)
        await settle(plugin)
        plugin.update(lab.ctx)
        assert plugin.view.current == current and process.index == process.loaded.index_of(*current)
        process.index = 5
        plugin.update(lab.ctx)
        await settle(plugin)
        return plugin, process

    plugin, process = asyncio.run(scenario())
    step = process.loaded.steps[5]
    assert plugin.view.current == (step.action.id, step.movement_index)


@pytest.mark.parametrize("run_first", [True, False])
def test_after_a_step_that_moves_on_the_panel_shows_the_runs_next_step(tmp_path, run_first):
    """A pick during a step, then the step done: the run moves to its next step and the panel shows it.

    Either order: the run sees the lease given back before or after the step panel moves it on (`_executed`).
    """
    lab = Lab(tmp_path, alice=True)

    async def scenario():
        plugin, process = await opened(lab)
        lab.moving(ALICE, False)
        action, movement = plugin.view.current
        following = (action, 2 if movement != 2 else 1)
        lease = lab.lease_to_exec("a200-0804")
        plugin.update(lab.ctx)
        process.index = first_index(process, "B1_R_release")
        plugin.update(lab.ctx)
        lease.release()
        if run_first:
            plugin.update(lab.ctx)
        plugin.request_set_current(*following)
        plugin.update(lab.ctx)
        await settle(plugin)
        plugin.update(lab.ctx)
        return plugin, process, following

    plugin, process, following = asyncio.run(scenario())
    assert plugin.view.current == following and process.index == process.loaded.index_of(*following)


# --- --- --- --- --- REVIEW CASES --- --- --- --- ---

def test_a_movement_the_action_does_not_have_becomes_its_first_step(tmp_path):
    """A movement index the action lacks becomes its first step, with a warning; the panel still draws.

    Both asked for, and carried from another export.
    """
    lab = Lab(tmp_path)

    async def scenario():
        plugin, process = await opened(lab)
        plugin.request_set_current("B1_H_hold", 7)
        assert plugin.view.current == ("B1_H_hold", 0) and process.selected[-1] == first_index(process, "B1_H_hold")
        assert any("no movement 7" in line for line in lab.ctx.lines("warn"))
        plugin.request_mark_done("B1_J_joint")
        await settle(plugin)
        plugin.request_set_current("B1_H_hold", 1)
        await settle(plugin)
        plugin.teardown(lab.ctx)
        base = build_process(tmp_path)
        shorter = with_action(base, "B1_H_hold", movements=base.actions["B1_H_hold"].movements[:1])
        write(shorter, lab.folder / "p", overwrite=True)
        again, process = await opened(lab)
        again._panel = RunPanel(lab.ctx, again)
        again.request_continue()
        await settle(again)
        assert again.view.current == ("B1_H_hold", 0) and process.selected[-1] == first_index(process, "B1_H_hold")
        assert read_run(again.view.folder).progress.current == ("B1_H_hold", 0)
        again.draw(lab.ctx)

    asyncio.run(scenario())


def test_a_saved_movement_out_of_range_is_fixed_on_open(tmp_path):
    """A run saved with a movement its action does not have opens on the action's first step, and saves that."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_mark_done()
        await settle(plugin)
        plugin.teardown(lab.ctx)
        path = runs(lab)[0] / "progress.json"
        progress = json.loads(path.read_text())
        progress["current"] = {"action": "B1_H_hold", "movement": 9}
        path.write_text(json.dumps(progress))
        again, process = await opened(lab)
        again._panel = RunPanel(lab.ctx, again)
        again.draw(lab.ctx)
        return again, process

    again, process = asyncio.run(scenario())
    assert again.view.current == ("B1_H_hold", 0) and process.selected == [first_index(process, "B1_H_hold")]
    assert read_run(runs(lab)[0]).progress.current == ("B1_H_hold", 0)


@pytest.mark.parametrize("started", [False, True])
def test_an_interrupted_open_writes_nothing_until_it_opens(tmp_path, started):
    """A soft stop during the open (before or after its first step): nothing is written, then the open is retried."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_mark_done()
        await settle(plugin)
        plugin.teardown(lab.ctx)
        again, _process = lab.plugin()
        again.update(lab.ctx)
        if started:
            await asyncio.sleep(0)
        for task in list(again._tasks):  # what a soft stop does
            task.cancel()
        await settle(again)
        again.request_mark_done("B1_H_hold")
        assert "not open" in again._message and len(runs(lab)) == 1
        again.request_record("check_goal", data={"ok": True})
        again.update(lab.ctx)  # the next tick opens again
        await settle(again)
        return again

    again = asyncio.run(scenario())
    folder, = runs(lab)
    assert again.view.folder == folder and again.view.statuses["B1_J_joint"] == DONE
    assert "check_goal" not in [event["event"] for event in read_events(folder)]


def test_a_failed_open_is_retried_after_a_while(tmp_path, monkeypatch):
    """The runs can't be read: the error is shown, nothing written, and the open is tried again 5 s later."""
    lab = Lab(tmp_path)
    failures = [OSError("Drive not mounted")]

    def scan(folder):
        if failures:
            raise failures.pop()
        return find_runs(folder)

    monkeypatch.setattr("husky_assembly_teleop.plugins.assembly_run.plugin.find_runs", scan)

    async def scenario():
        plugin, _process = await opened(lab)
        assert "Drive not mounted" in plugin._message and plugin.view.folder is None
        plugin.request_settings(spiral=True)
        assert not plugin.view.settings.spiral and "not open" in plugin._message
        plugin.update(lab.ctx)
        await settle(plugin)
        assert not plugin._tasks and plugin._state == "not opened"
        lab.ctx.t += 5.0
        plugin.update(lab.ctx)
        await settle(plugin)
        return plugin

    plugin = asyncio.run(scenario())
    assert plugin._state == "open" and plugin._message.startswith("no run yet")


def test_a_reverted_export_offers_the_older_matching_run(tmp_path):
    """Back on an earlier export, its older run is not continued silently: both runs are offered, the operator picks."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_mark_done()
        await settle(plugin)
        plugin.teardown(lab.ctx)
        first, = runs(lab)
        write(with_action(build_process(tmp_path), "B1_H_hold", label="tweak"), lab.folder / "p", overwrite=True)
        newer, _process = await opened(lab)
        newer.request_continue()
        await settle(newer)
        newer.request_mark_done("B1_H_hold")
        await settle(newer)
        newer.teardown(lab.ctx)
        write(build_process(tmp_path), lab.folder / "p", overwrite=True)
        back, _process = await opened(lab)
        assert back.view.folder is None and back.view.offer == runs(lab)[1].name and back.view.match == first.name
        back.request_continue(first.name)
        await settle(back)
        return back, first

    back, first = asyncio.run(scenario())
    assert back.view.folder == first and len(runs(lab)) == 2 and back.view.statuses["B1_H_hold"] == PENDING
    assert read_events(first)[-1]["event"] == "session"


def test_a_moving_arm_is_never_recorded(tmp_path):
    """The acting robot moving refuses the mark; another robot moving is left out of the ends."""
    lab = Lab(tmp_path, alice=True)

    async def scenario():
        plugin, _process = await opened(lab)
        lab.moving(CINDY, True)
        plugin.request_mark_done()
        assert "still moving" in plugin._message and runs(lab) == []
        lab.moving(CINDY, False)
        lab.moving(ALICE, True)
        plugin.request_mark_done()
        await settle(plugin)
        assert "not recorded while moving: robots/a200-0804" in plugin._message
        return plugin

    plugin = asyncio.run(scenario())
    assert set(read_run(plugin.view.folder).progress.actions["B1_J_joint"].ends) == {CINDY}


def test_a_robot_leased_for_a_step_refuses_the_mark(tmp_path):
    """While the executor leases any robot, Mark done is refused, naming the lease."""
    lab = Lab(tmp_path, alice=True)

    async def scenario():
        plugin, _process = await opened(lab)
        lab.moving(ALICE, False)
        lease = lab.lease_to_exec("a200-0804")
        plugin.request_mark_done()
        assert "0804 is leased by movement_exec: exec B21_H_approach" in plugin._message and runs(lab) == []
        lease.release()
        plugin.request_mark_done()
        await settle(plugin)
        return plugin

    plugin = asyncio.run(scenario())
    assert plugin.view.statuses["B1_J_joint"] == DONE


def test_a_robot_leased_for_a_step_refuses_selecting_reopening_and_settings(tmp_path):
    """While the executor leases a robot (an Exec runs), a row click, Reopen and a settings change are refused."""
    lab = Lab(tmp_path, alice=True)

    async def scenario():
        plugin, process = await opened(lab)
        lab.moving(ALICE, False)
        plugin.request_mark_done()
        await settle(plugin)
        lab.lease_to_exec("a200-0804")
        current, selected = plugin.view.current, list(process.selected)
        plugin.request_set_current("B1_J_joint")
        assert "Select refused: 0804 is leased by movement_exec" in plugin._message
        plugin.request_reopen("B1_J_joint")
        assert "Reopen refused: 0804 is leased" in plugin._message
        refused = plugin._settings_refused
        plugin.request_settings(spiral=True)
        assert "Settings refused: 0804 is leased" in plugin._message and plugin._settings_refused == refused + 1
        # * The grasp settings are taken: a close waiting for Confirm asks again under them.
        plugin.request_settings(grasp_stiffness=2000.0)
        plugin.request_settings(grasp_stiffness=2000.0, spiral=True)
        assert plugin._settings_refused == refused + 2 and plugin.view.settings == RunSettings(grasp_stiffness=2000.0)
        await settle(plugin)
        return plugin, process, current, selected

    plugin, process, current, selected = asyncio.run(scenario())
    assert plugin.view.current == current and process.selected == selected
    assert plugin.view.statuses["B1_J_joint"] == DONE and not plugin.view.settings.spiral


def test_a_step_started_between_the_new_run_clicks_refuses_it(tmp_path):
    """New run clicked once, then the executor leases a robot: the second click starts no run, the step is kept."""
    lab = Lab(tmp_path, alice=True)

    async def scenario():
        plugin, process = await opened(lab)
        lab.moving(ALICE, False)
        plugin.request_mark_done()
        await settle(plugin)
        current, selected = plugin.view.current, list(process.selected)
        plugin.request_new_run()
        lab.lease_to_exec("a200-0804")
        lab.ctx.t += 1.0
        plugin.request_new_run()
        await settle(plugin)
        assert "New run refused: 0804 is leased by movement_exec" in plugin._message
        return plugin, process, current, selected

    plugin, process, current, selected = asyncio.run(scenario())
    assert len(runs(lab)) == 1 and plugin.view.current == current and process.selected == selected


def test_a_step_started_while_waiting_for_a_live_robot_stops_the_automatic_selection(tmp_path):
    """The run waits for Cindy to select her action; the executor leases a robot meanwhile: nothing is selected."""
    lab = Lab(tmp_path, live_from=None, alice=True)

    async def scenario():
        plugin, process = lab.plugin()
        lab.moving(ALICE, False)
        plugin.update(lab.ctx)
        while plugin._go_task is None:
            await asyncio.sleep(0)
        lab.lease_to_exec("a200-0804")
        await settle(plugin)
        return plugin, process

    plugin, process = asyncio.run(scenario())
    assert process.selected == [] and plugin.view.current is None
    assert "Select refused: 0804 is leased by movement_exec" in plugin._message


def test_a_refusal_goes_once_the_current_step_changes(tmp_path):
    """Select refused while the executor leases a robot; given back, the selection that works takes the refusal away."""
    lab = Lab(tmp_path, alice=True)

    async def scenario():
        plugin, _process = await opened(lab)
        lab.moving(ALICE, False)
        plugin.request_mark_done()
        await settle(plugin)
        lease = lab.lease_to_exec("a200-0804")
        plugin.request_set_current("B1_J_joint")
        assert "Select refused" in plugin._message and plugin._failed
        lease.release()
        plugin.request_set_current("B1_J_joint")
        assert plugin._message == "" and not plugin._failed
        await settle(plugin)

    asyncio.run(scenario())


def test_an_arm_moving_before_the_second_click_refuses_the_mark(tmp_path):
    """Cindy not live: the first click asks for a second; her arm starts moving meanwhile, so the second is refused."""
    lab = Lab(tmp_path, live_from=None)

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_mark_done()
        lab.moving(CINDY, True)
        plugin.request_mark_done()
        await settle(plugin)
        return plugin

    plugin = asyncio.run(scenario())
    assert "still moving" in plugin._message and runs(lab) == [] and plugin.view.statuses["B1_J_joint"] == PENDING


def test_another_request_cancels_a_waiting_click(tmp_path):
    """Mark done waits for its second click: New run, Select or Reopen in between cancels it, so nothing is marked.

    A refused click never waits for a second one.
    """
    lab = Lab(tmp_path, live_from=None)

    async def scenario():
        plugin, _process = await opened(lab)
        for other in (plugin.request_new_run, lambda: plugin.request_set_current("B1_J_joint"),
                      lambda: plugin.request_reopen("B1_J_joint")):
            plugin.request_mark_done()
            other()
            assert not plugin.again.startswith("mark")
            plugin.request_mark_done()
            assert plugin.again == "mark B1_J_joint"
            plugin.request_set_current("B1_J_joint")
        await settle(plugin)
        lab.moving(CINDY, True)
        plugin.request_mark_done()
        assert "still moving" in plugin._message and plugin.again == ""
        return plugin

    plugin = asyncio.run(scenario())
    assert runs(lab) == [] and plugin.view.statuses["B1_J_joint"] == PENDING


def test_a_refused_second_click_ends_the_wait(tmp_path):
    """New run, then Mark done with Cindy not live: a step starts after the first click, so the second is refused.

    A refused click never waits for a second one: after the step, the third click only asks again.
    """
    lab = Lab(tmp_path, live_from=None)

    async def scenario():
        plugin, _process = await opened(lab)
        lab.moving(CINDY, False)
        for request, key in ((plugin.request_new_run, "new run"), (plugin.request_mark_done, "mark B1_J_joint")):
            request()
            assert plugin.again == key
            lease = lab.lease_to_exec("a200-0806")
            lab.ctx.t += 1.0
            request()
            assert "refused: 0806 is leased by movement_exec" in plugin._message and plugin.again == ""
            lease.release()
            lab.ctx.t += 1.0
            request()
            await settle(plugin)
            assert plugin.again == key
            plugin.request_set_current("B1_J_joint")
        return plugin

    plugin = asyncio.run(scenario())
    assert runs(lab) == [] and plugin.view.statuses["B1_J_joint"] == PENDING


def test_while_runs_are_offered_settings_and_reopen_say_so(tmp_path):
    """Another export's run offered: a setting is refused and put back, Reopen names the offer; nothing is written."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_mark_done()
        await settle(plugin)
        plugin.teardown(lab.ctx)
        write(with_action(build_process(tmp_path), "B1_H_hold", label="tweak"), lab.folder / "p", overwrite=True)
        again, _process = await opened(lab)
        refused = again._settings_refused
        again.request_settings(spiral=True)
        assert "Continue or New run first" in again._message and not again.view.settings.spiral
        assert again._settings_refused == refused + 1
        again.request_reopen("B1_J_joint")
        assert "made on another export" in again._message
        await settle(again)

    asyncio.run(scenario())
    assert len(runs(lab)) == 1


def test_settings_that_make_no_sense_are_refused_not_raised(tmp_path):
    """Unknown names, words for numbers, numbers for switches: refused with a reason."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        for changes in ({"bogus": 1}, {"insert_split_mm": "x"}, {"insert_split_mm": float("nan")}, {"spiral": "yes"},
                        {"insert_split_mm": True}):
            plugin.request_settings(**changes)
            assert plugin._message.startswith("Settings refused") and plugin.view.settings == RunSettings()
        await settle(plugin)

    asyncio.run(scenario())
    assert runs(lab) == []


def test_the_insert_settings_are_checked_saved_and_shown_back_by_the_panel(tmp_path):
    """Servo by bar and the spiral's seconds and turns: refused naming the range, else saved and shown back.

    Out of range, turns not whole, or a bool for a number: refused. Set from their widgets under Spiral: saved, read
    back after a restart and shown by a new panel.
    """
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        for changes, words in (({"spiral_seconds": 0.5}, "the spiral's duration must be 1 to 60 s, not 0.5"),
                               ({"spiral_seconds": 61}, "the spiral's duration must be 1 to 60 s, not 61"),
                               ({"spiral_seconds": True}, "the spiral's duration must be 1 to 60 s, not True"),
                               ({"spiral_turns": 0}, "the spiral's turns must be 1 to 10 whole turns, not 0"),
                               ({"spiral_turns": 11}, "the spiral's turns must be 1 to 10 whole turns, not 11"),
                               ({"spiral_turns": 4.5}, "the spiral's turns must be 1 to 10 whole turns, not 4.5"),
                               ({"spiral_turns": True}, "the spiral's turns must be 1 to 10 whole turns, not True"),
                               ({"plan_tries": 0}, "the search's tries must be 1 to 10 whole tries, not 0"),
                               ({"plan_max_time": 1000}, "the search's time per try must be 5 to 600 s, not 1000"),
                               ({"plan_held_margin_mm": 4},
                                "the held transfer's margin must be 5 to 10 mm, not 4"),
                               ({"servo_by_bar": 1}, "servo_by_bar must be True or False, not 1"),
                               ({"plan_cdfm_planner": "astar"},
                                "the CDFM planner must be one of birrt, prm, not 'astar'"),
                               ({"plan_roadmap_root": 3}, "plan_roadmap_root must be text, not 3"),
                               ({"rigid_only": True}, "rigid_only")):
            plugin.request_settings(**changes)
            assert plugin._message.startswith("Settings refused") and words in plugin._message
            assert plugin.view.settings == RunSettings()
        panel = plugin._panel = RunPanel(lab.ctx, plugin)
        labels = [widget.label for widget in lab.ctx.gui.widgets if widget.kind in ("slider", "checkbox")]
        # * No Rigid insert: a ground bar always inserts rigid, every other bar rigid then compliant.
        assert labels == ["Insert split mm", "Spiral", "Spiral s", "Spiral turns", "Cancel bar weight", "Insert push N",
                          "Stiffness across", "Stiffness along", "Grasp stiffness", "Servo by bar",
                          "Retreat live axis", "Retreat compliant"]
        panel._servo.callback(False)
        panel._spiral_seconds.callback(30.0)
        panel._spiral_turns.callback(6.0)
        await settle(plugin)
        again, _process = await opened(lab)
        shown = again._panel = RunPanel(lab.ctx, again)
        again.draw(lab.ctx)
        return again.view.settings, shown

    settings, shown = asyncio.run(scenario())
    assert (settings.servo_by_bar, settings.spiral_seconds, settings.spiral_turns) == (False, 30.0, 6)
    assert type(settings.spiral_turns) is int and type(settings.spiral_seconds) is float
    assert (shown._servo.value, shown._spiral_seconds.value, shown._spiral_turns.value) == (False, 30.0, 6)


def test_the_grasp_settings_are_checked_saved_and_shown_back_by_the_panel(tmp_path):
    """Grasp controller and stiffness: a controller not offered or a stiffness out of range is refused.

    Joint and 2000 N/m set from the panel: saved, read back after a restart, shown by a new panel, the stiffness greyed.
    """
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        for changes, words in (({"grasp_controller": "stiff"}, "the grasp's controller must be compliance or joint, "
                                                               "not 'stiff'"),
                               ({"grasp_stiffness": 100.0}, "the grasp's stiffness must be 200 to 5000 N/m, not 100")):
            plugin.request_settings(**changes)
            assert plugin._message.startswith("Settings refused") and words in plugin._message
            assert plugin.view.settings == RunSettings()
        panel = plugin._panel = RunPanel(lab.ctx, plugin)
        assert (panel._grasp.value, panel._grasp_stiffness.value) == ("compliance", 1500.0)
        panel._grasp_stiffness.callback(2000.0)
        panel._grasp.callback("joint")
        await settle(plugin)
        again, _process = await opened(lab)
        shown = again._panel = RunPanel(lab.ctx, again)
        again.draw(lab.ctx)
        return again.view.settings, shown

    settings, shown = asyncio.run(scenario())
    assert (settings.grasp_controller, settings.grasp_stiffness) == ("joint", 2000.0)
    assert (shown._grasp.value, shown._grasp_stiffness.value) == ("joint", 2000.0) and shown._grasp_stiffness.disabled


@pytest.mark.safety
def test_the_spiral_box_is_greyed_on_a_ground_bars_action_and_live_on_any_other(tmp_path):
    """The Spiral box is greyed at start and on a ground bar's action, shown unticked, the setting kept.

    On an action that tightens a joint screw it is live from its first step, shows the setting, and a click on it
    reaches the plugin.
    """
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        panel = plugin._panel = RunPanel(lab.ctx, plugin)
        assert panel._spiral.disabled
        plugin.request_settings(spiral=True)
        await settle(plugin)
        plugin.draw(lab.ctx)
        assert plugin.view.current == ("B1_J_joint", 0)  # B1 stands on its ground half
        assert (panel._spiral.disabled, panel._spiral.value, plugin.view.settings.spiral) == (True, False, True)
        plugin.request_set_current("B2_J_joint", 0)  # B2 mates with B1's joint
        plugin.draw(lab.ctx)
        assert (panel._spiral.disabled, panel._spiral.value) == (False, True)
        panel._spiral.callback(False)
        await settle(plugin)
        plugin.draw(lab.ctx)
        assert (panel._spiral.disabled, panel._spiral.value, plugin.view.settings.spiral) == (False, False, False)

    asyncio.run(scenario())


@pytest.mark.safety
def test_the_servo_box_is_live_only_on_a_ground_bars_action(tmp_path):
    """Servo by bar is greyed at start and on a bar that mates with its joints, shown unticked, the setting kept.

    On the ground bar's action it is live and ticked (its default), and a click on it reaches the plugin.
    """
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        panel = plugin._panel = RunPanel(lab.ctx, plugin)
        assert panel._servo.disabled
        plugin.request_set_current("B2_J_joint", 0)  # B2 mates with B1's joint
        plugin.draw(lab.ctx)
        assert (panel._servo.disabled, panel._servo.value, plugin.view.settings.servo_by_bar) == (True, False, True)
        plugin.request_set_current("B1_J_joint", 0)  # B1 stands on its ground half
        plugin.draw(lab.ctx)
        assert (panel._servo.disabled, panel._servo.value) == (False, True)
        panel._servo.callback(False)
        await settle(plugin)
        plugin.draw(lab.ctx)
        assert (panel._servo.disabled, panel._servo.value, plugin.view.settings.servo_by_bar) == (False, False, False)

    asyncio.run(scenario())


def test_a_step_picked_while_waiting_stops_the_automatic_selection(tmp_path):
    """A step picked in the process panel while the run waits for Cindy is not overridden: it becomes current."""
    lab = Lab(tmp_path, live_from=None)

    async def scenario():
        plugin, process = lab.plugin()
        plugin.update(lab.ctx)
        while plugin._go_task is None:
            await asyncio.sleep(0)
        process.index = 4
        plugin.update(lab.ctx)
        await settle(plugin)
        return plugin, process

    plugin, process = asyncio.run(scenario())
    assert process.selected == [] and process.index == 4 and lab.ctx.t < 25.0
    step = process.loaded.steps[4]
    assert plugin.view.current == (step.action.id, step.movement_index)


# --- --- --- --- --- RE-REVIEW CASES --- --- --- --- ---

async def reverted(lab: Lab, tmp_path: Path) -> tuple[Path, Path]:
    """Run A on the first export (B1_J done), run B on a second export continuing it (B1_H done), back to the first."""
    plugin, _process = await opened(lab)
    plugin.request_mark_done()
    await settle(plugin)
    plugin.teardown(lab.ctx)
    write(with_action(build_process(tmp_path), "B1_H_hold", label="tweak"), lab.folder / "p", overwrite=True)
    newer, _process = await opened(lab)
    newer.request_continue()
    await settle(newer)
    newer.request_mark_done("B1_H_hold")
    await settle(newer)
    newer.teardown(lab.ctx)
    write(build_process(tmp_path), lab.folder / "p", overwrite=True)
    first, second = runs(lab)
    return first, second


def test_after_continue_match_a_restart_continues_it_and_nothing_is_selected_while_offered(tmp_path):
    """Continue match makes that run the one used last: the next restart continues it without asking.

    While the runs are offered, no action is made current or selected.
    """
    lab = Lab(tmp_path)

    async def scenario():
        first, second = await reverted(lab, tmp_path)
        back, process = await opened(lab)
        assert (back.view.offer, back.view.match) == (second.name, first.name)
        assert back.view.current is None and process.selected == []
        back.request_continue(first.name)
        await settle(back)
        back.request_mark_done("B1_H_hold")
        await settle(back)
        back.teardown(lab.ctx)
        again, _process = await opened(lab)
        return first, again

    first, again = asyncio.run(scenario())
    assert again.view.folder == first and again.view.offer == "" and len(runs(lab)) == 2
    assert again.view.statuses["B1_H_hold"] == DONE


def test_a_second_continue_while_the_first_runs_is_refused(tmp_path):
    """Continue, then at once Continue match: the second is refused; one new run, the matching run untouched."""
    lab = Lab(tmp_path)

    async def scenario():
        first, second = await reverted(lab, tmp_path)
        before = (first / "events.jsonl").read_bytes()
        back, _process = await opened(lab)
        back.request_continue()
        back.request_continue(back.view.match)
        refused = back._message
        await settle(back)
        return first, second, before, back, refused

    first, second, before, back, refused = asyncio.run(scenario())
    assert refused == "Continue refused: a run is being started: wait a moment"
    assert len(runs(lab)) == 3 and read_run(back.view.folder).info.continued_from == second.name
    assert (first / "events.jsonl").read_bytes() == before


def test_a_soft_stop_while_waiting_for_the_robot_still_makes_the_action_current(tmp_path):
    """Stop all while the run waits for Cindy to be live: the first pending action is made current at once."""
    lab = Lab(tmp_path, live_from=None)

    async def scenario():
        plugin, process = lab.plugin()
        plugin.update(lab.ctx)
        while plugin._go_task is None:
            await asyncio.sleep(0)
        for task in list(plugin._tasks):  # what a soft stop does
            task.cancel()
        await settle(plugin)
        return plugin, process

    plugin, process = asyncio.run(scenario())
    assert plugin.view.current[0] == "B1_J_joint" and process.selected == [first_index(process, "B1_J_joint")]
    assert lab.ctx.t < 25.0


def test_a_newer_run_that_cant_be_read_is_not_written_past(tmp_path):
    """A newer run folder can't be read (half synced): the run made on these files is offered, not continued unasked."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_mark_done()
        await settle(plugin)
        plugin.teardown(lab.ctx)
        first, = runs(lab)
        broken = first.parent / f"{first.name}_2"
        broken.mkdir()
        (broken / "run.json").write_text('{"schema": "husky_run/1", "kind": "run", "na')
        again, _process = await opened(lab)
        offered = again.view.folder, again.view.offer, again.view.match
        again._panel = RunPanel(lab.ctx, again)
        again.draw(lab.ctx)
        again.request_mark_done("B1_H_hold")
        refused = again._message
        again.request_continue()
        await settle(again)
        return first, again, offered, refused

    first, again, offered, refused = asyncio.run(scenario())
    assert offered == (None, first.name, first.name)
    assert "a newer run folder can't be read" in refused and "Continue or New run first" in refused
    assert again.view.folder == first and len([path for path in runs(lab) if (path / "run.json").is_file()]) == 2


def test_the_re_review_messages(tmp_path, monkeypatch):
    """Continue match without a match, an open raising after the read, true as a movement, a run a setting started."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_mark_done()
        await settle(plugin)
        plugin.teardown(lab.ctx)
        write(with_action(build_process(tmp_path), "B1_H_hold", label="tweak"), lab.folder / "p", overwrite=True)
        again, _process = await opened(lab)
        again.request_continue(again.view.match)
        assert again._message == "Continue refused: no run made on these files is offered"
        again.request_continue()
        await settle(again)
        again.request_set_current("B1_H_hold", True)
        assert again.view.current == ("B1_H_hold", 0)
        assert any("no movement True" in line for line in lab.ctx.lines("warn"))

        fresh = Lab(tmp_path / "fresh")
        plugin, _process = await opened(fresh)
        plugin.request_settings(spiral=True)
        await settle(plugin)
        assert plugin._message == f"run {plugin.view.folder.name} started"

        def broken(*_args):
            raise RuntimeError("bad hashes")

        monkeypatch.setattr("husky_assembly_teleop.plugins.assembly_run.plugin.continue_run", broken)
        failing, _process = await opened(fresh)
        assert failing._message == "could not open the run (bad hashes): trying again in 5 s" and failing._failed

    asyncio.run(scenario())


def test_an_as_built_record_goes_to_the_days_file_on_the_drive(tmp_path):
    """Kind "as_built" goes to <drive>/.../<day>-asbuilt/as_built_<problem>.jsonl, an event naming the path.

    The saved robots are filled in; without the Drive's runs folder the record is said lost and the run goes on.
    """
    lab = Lab(tmp_path)
    root = tmp_path / "drive"
    (root / "data_experiment" / "bar_action_live_replan_exe").mkdir(parents=True)
    lab.ctx.config.drive_root = root
    record = {"stamp": "2026-10-30T14:15:01", "problem": "p", "bars": {"B1": {"milestone": "before_insert"}},
              "robots": {}}

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_record("as_built", action="B1_J_joint", movement="B1_M2_insert",
                              data={"phase": "end", "outcome": "ok", "bars": 1}, file=record, kind="as_built")
        await settle(plugin)
        lab.ctx.config.drive_root = tmp_path / "nowhere"
        plugin.request_record("as_built", action="B1_J_joint", movement="B1_M2_insert", data={"phase": "start"},
                              file=record, kind="as_built")
        await settle(plugin)
        return plugin

    plugin = asyncio.run(scenario())
    path = root / "data_experiment/bar_action_live_replan_exe/20261030-asbuilt/as_built_p.jsonl"
    lines = path.read_text().splitlines()
    assert len(lines) == 1
    written = json.loads(lines[0])
    assert written["bars"] == record["bars"] and written["robots"] == {}, "no saved robots yet in this run"
    events = read_events(plugin.view.folder)
    assert events[1]["event"] == "as_built" and events[1]["file"] == str(path)
    assert events[1]["data"] == {"phase": "end", "outcome": "ok", "bars": 1}
    assert any(line == f"[as-built] B1_M2_insert end: recorded -> {path}" for line in lab.ctx.lines("info"))
    assert any(line.startswith("[as-built] B1_M2_insert start NOT recorded: FileNotFoundError(")
               for line in lab.ctx.lines("error"))
    assert len(path.read_text().splitlines()) == 1 and not plugin._save_error


def test_the_build_placement_is_kept_by_the_run_and_put_back_when_it_opens(tmp_path):
    """Placed in the process panel: saved in run.json (starting the run); after a restart the run places the build.

    A re-placed process is the same run going on, not another process: the run is not reset.
    """
    lab = Lab(tmp_path)
    placement = Pose((1.0, -0.5, 0.0), (0.0, 0.0, 0.3826834323650898, 0.9238795325112867))

    async def scenario():
        plugin, process = await opened(lab)
        process.request_placement(placement)
        plugin.update(lab.ctx)
        await settle(plugin)
        run = plugin._run
        plugin.update(lab.ctx)
        assert plugin._run is run and plugin._loaded.process is process.loaded.process
        again, fresh = await opened(lab)
        again.update(lab.ctx)
        return run, again, fresh

    run, again, fresh = asyncio.run(scenario())
    assert run is not None
    saved = json.loads((run.folder / "run.json").read_text())["settings"]["placement"]
    np.testing.assert_allclose(saved, [*placement.position, *placement.orientation])
    assert again.view.settings.placement_pose == placement
    assert fresh.placements == [placement] and fresh.placement == placement


def test_the_grasp_offsets_are_kept_by_the_run_and_put_back_when_it_opens(tmp_path):
    """Moved in the process panel: saved in run.json, moved back after a restart; out of range: refused."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, process = await opened(lab)
        process.grasp_offsets = {"B1_H": (20.0, -30.0)}
        plugin.update(lab.ctx)
        await settle(plugin)
        run = plugin._run
        plugin.request_settings(grasp_offsets=[["B1_H", 200.0, 0.0]])
        refused = plugin._message
        again, fresh = await opened(lab)
        again.update(lab.ctx)
        return run, again, fresh, refused

    run, again, fresh, refused = asyncio.run(scenario())
    assert run is not None and refused.startswith("Settings refused") and "slide -150 to 150 mm" in refused
    assert json.loads((run.folder / "run.json").read_text())["settings"]["grasp_offsets"] == [["B1_H", 20.0, -30.0]]
    assert again.view.settings.grasp_offset_map == {"B1_H": (20.0, -30.0)}
    assert fresh.grasp_requests == [{"B1_H": (20.0, -30.0)}]


def test_the_loading_stations_are_kept_by_the_run_and_put_back_when_it_opens(tmp_path):
    """Saved in the process plugin: in run.json and an event, put back after a restart; no pose in the lab: refused."""
    lab = Lab(tmp_path)
    station = (2.45, -3.4, math.radians(165.0), "S8", "guide: nearest with room")

    async def scenario():
        plugin, process = await opened(lab)
        process.stations = {"B1_J_joint": station}
        plugin.update(lab.ctx)
        await settle(plugin)
        run = plugin._run
        refused = []
        for value in ([["B1_J_joint", 0.0, 0.0, 7.0]], [["B1_J_joint", 500.0, 0.0, 0.0, "S8", "operator"]],
                      [["B1_J_joint", 0.0, 0.0]]):
            plugin.request_settings(stations=value)
            refused.append(plugin._message)
        # * Reset in the panel: the run drops it too.
        process.stations = {}
        plugin.update(lab.ctx)
        await settle(plugin)
        dropped = plugin.view.settings.stations
        process.stations = {"B1_J_joint": station}
        plugin.update(lab.ctx)
        await settle(plugin)
        again, fresh = await opened(lab)
        again.update(lab.ctx)
        return run, again, fresh, refused, dropped

    run, again, fresh, refused, dropped = asyncio.run(scenario())
    assert run is not None and all(message.startswith("Settings refused") for message in refused)
    assert "B1_J_joint's loading station must be within 100 m" in refused[0] and "yaw 7 rad" in refused[0]
    assert "x 500 m" in refused[1] and "[action, x m, y m, yaw radians, name, by] each" in refused[2]
    assert dropped == ()
    assert json.loads((run.folder / "run.json").read_text())["settings"]["stations"] == [["B1_J_joint", *station]]
    changes = [event["changes"] for event in read_events(run.folder) if event["event"] == "settings"]
    assert [change["stations"] for change in changes] == [[["B1_J_joint", *station]], [], [["B1_J_joint", *station]]]
    assert again.view.settings.station_map == {"B1_J_joint": station}
    assert fresh.station_requests == [{"B1_J_joint": station}] and fresh.stations == {"B1_J_joint": station}


def test_a_new_run_takes_no_loading_station_over(tmp_path):
    """A station was picked for one run's bar: the new run loads every bar at the lab file's station again."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, process = await opened(lab)
        process.stations = {"B1_J_joint": (2.45, -3.4, 0.5, "", "operator, saved here")}
        plugin.update(lab.ctx)
        await settle(plugin)
        plugin.request_new_run()
        lab.ctx.t += 1.0
        plugin.request_new_run()
        await settle(plugin)
        plugin.update(lab.ctx)
        return plugin, process

    plugin, process = asyncio.run(scenario())
    assert plugin.view.settings.stations == () and process.stations == {} and process.station_requests[-1] == {}
    assert any("loading stations not taken over" in line for line in lab.ctx.lines("info"))


def test_a_placement_that_is_no_pose_is_refused(tmp_path):
    """Not 7 numbers, or not a unit quaternion: refused, nothing saved."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, _process = await opened(lab)
        for value, words in (([0.0] * 6, "7 finite numbers"), ([0.0] * 7, "not a unit one"),
                             ("north", "7 numbers")):
            plugin.request_settings(placement=value)
            assert plugin._message.startswith("Settings refused") and words in plugin._message
        return plugin

    plugin = asyncio.run(scenario())
    assert plugin.view.settings == RunSettings() and not runs(lab)


def test_a_new_run_takes_neither_the_grasp_offsets_nor_retreat_compliant_over(tmp_path):
    """Both were for one run's bars: the new run's grasps are as authored, its retreat stiff; the rest goes over."""
    lab = Lab(tmp_path)

    async def scenario():
        plugin, process = await opened(lab)
        process.grasp_offsets = {"B1_H": (20.0, -30.0)}
        plugin.update(lab.ctx)
        await settle(plugin)
        plugin.request_settings(retreat_compliant=True, insert_push_n=7.0)
        await settle(plugin)
        assert plugin.view.settings.retreat_compliant
        plugin.request_new_run()
        lab.ctx.t += 1.0
        plugin.request_new_run()
        await settle(plugin)
        plugin.update(lab.ctx)
        return plugin, process

    plugin, process = asyncio.run(scenario())
    settings = plugin.view.settings
    assert not settings.grasp_offsets and not settings.retreat_compliant and settings.insert_push_n == 7.0
    assert process.grasp_offsets == {} and process.grasp_requests[-1] == {}


SOURCE = RunSettings(spiral=True, insert_push_n=6.0, base_offsets=(("B1_J_joint", 69.0, -6.0, -0.4),
                                                                   ("B2_J_joint", 10.0, 0.0, 0.0)),
                     placement=(0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0))


def _sim_run(lab: Lab, settings: RunSettings = SOURCE, changed: str = "", drop: tuple[str, ...] = ()) -> str:
    """A simulation's run of the process, written before the monitor starts.

    `changed`: an action exported anew since; `drop`: settings its run.json lacks (an older run).
    """
    from husky_assembly_teleop.shared.runs.runs import new_run
    from datetime import datetime
    process = load_process(lab.folder / "p", DATA)
    run = new_run(process, lab.ctx.config.robots, settings, now=datetime(2026, 11, 23, 11, 41, 37),
                  transfer_as_free=True, simulated=True)
    path = run.folder / "run.json"
    data = json.loads(path.read_text())
    if changed:
        data["action_hashes"][changed] = "older"
    data["settings"] = {key: value for key, value in data["settings"].items() if key not in drop}
    path.write_text(json.dumps(data))
    return run.info.name


def test_take_settings_copies_a_simulations_settings_on_a_second_press(tmp_path):
    """Every setting the sim run holds comes over, but no offset of an action changed since; each skip is named."""
    lab = Lab(tmp_path)
    source = _sim_run(lab, changed="B2_J_joint", drop=("plan_tries",))

    async def scenario():
        plugin, process = await opened(lab)
        assert plugin.view.offer == source, "a simulated run is only offered to a monitor that does not simulate"
        plugin.request_new_run()
        lab.ctx.t += 1.0
        plugin.request_new_run()
        await settle(plugin)
        # * New run already carried the offered run's settings but its offsets: start from others.
        plugin.request_settings(plan_tries=5, spiral=False, insert_push_n=4.0)
        assert plugin.source_labels() == (f"{source} · sim · 1 changed",)
        plugin.request_take_settings(source)
        assert plugin.again == f"take {source}" and plugin.view.settings.spiral is False
        lab.ctx.t += 1.0
        plugin.request_take_settings(source)
        await settle(plugin)
        plugin.update(lab.ctx)
        await settle(plugin)
        return plugin, process

    plugin, process = asyncio.run(scenario())
    settings = plugin.view.settings
    assert (settings.spiral, settings.insert_push_n, settings.plan_tries) == (True, 6.0, 5)
    assert settings.base_offsets == (("B1_J_joint", 69.0, -6.0, -0.4),) and settings.placement == SOURCE.placement
    assert process.base_requests[-1] == {"B1_J_joint": (69.0, -6.0, -0.4)}
    assert "not taken: B2_J_joint's base offset (its action changed since that run)" in plugin._message
    taken = next(event for event in read_events(plugin.view.folder) if event["event"] == "take_settings")
    assert taken["data"]["from"] == source and taken["data"]["environment"] == "sim"
    assert json.loads((plugin.view.folder / "run.json").read_text())["environment"] == "real"


def test_take_settings_keeps_the_placement_once_an_action_is_done(tmp_path):
    """The build stands where its done actions were built: the placement is named as not taken."""
    lab = Lab(tmp_path)
    source = _sim_run(lab)

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_new_run()
        lab.ctx.t += 1.0
        plugin.request_new_run()
        await settle(plugin)
        plugin.request_settings(placement=list(RunSettings().placement), spiral=False)
        plugin.request_mark_done()
        lab.ctx.t += 1.0
        plugin.request_mark_done()  # * Cindy's last reading is a second old: marked with the export's end
        await settle(plugin)
        assert plugin.view.statuses["B1_J_joint"] == DONE
        plugin.request_take_settings(source)
        lab.ctx.t += 1.0
        plugin.request_take_settings(source)
        await settle(plugin)
        return plugin

    plugin = asyncio.run(scenario())
    assert plugin.view.settings.placement == RunSettings().placement and plugin.view.settings.spiral
    assert "placement (actions are marked done at this placement)" in plugin._message


def test_a_simulated_run_is_never_continued_without_a_simulation(tmp_path):
    """Continue refuses it and says to take its settings instead; nothing is written into it."""
    lab = Lab(tmp_path)
    source = _sim_run(lab)

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_continue()
        await settle(plugin)
        return plugin

    plugin = asyncio.run(scenario())
    assert plugin.view.folder is None and f"run {source} was simulated" in plugin._message
    assert "Take settings" in plugin._message


def test_continuing_a_run_of_another_export_drops_the_offsets_of_changed_actions(tmp_path, monkeypatch):
    """The carried run keeps every other setting; the changed action's base offset goes, said in the log."""
    from husky_assembly_teleop.plugins.assembly_run import writes
    monkeypatch.setattr(writes, "simulating", lambda *_args: True)
    monkeypatch.setattr("husky_assembly_teleop.plugins.assembly_run.plugin.simulating", lambda *_args: True)
    lab = Lab(tmp_path)
    _sim_run(lab, changed="B2_J_joint")

    async def scenario():
        plugin, _process = await opened(lab)
        plugin.request_continue()
        await settle(plugin)
        return plugin

    plugin = asyncio.run(scenario())
    assert plugin.view.settings.base_offsets == (("B1_J_joint", 69.0, -6.0, -0.4),) and plugin.view.settings.spiral
    assert any("B2_J_joint's base offset dropped" in line for line in lab.ctx.lines("warn"))
