"""Arms out of stow, a wiggle that holds: the path is checked with it, or the follower drives with its model."""

import math
import threading
import time
from dataclasses import asdict, replace
from html import unescape
from types import SimpleNamespace

import numpy as np
import pytest
from crl_husky.base_model import load_model
from robot_lab import RobotLab

from husky_assembly_teleop.plugins.base_planner import search as search_module
from husky_assembly_teleop.plugins.base_planner.algorithms import Debug
from husky_assembly_teleop.plugins.base_planner.algorithms import lattice as lattice_module
from husky_assembly_teleop.plugins.base_planner.algorithms.base import planned_model
from husky_assembly_teleop.plugins.base_planner.algorithms.lattice import Lattice, Settings
from husky_assembly_teleop.plugins.base_planner.algorithms.rrt_arcs import RrtArcs
from husky_assembly_teleop.plugins.base_planner.panel_plugin import BasePlannerPanel
from husky_assembly_teleop.plugins.base_planner.path import MAX_ANGULAR_SPEED, steer, timed_path, turn_cap
from husky_assembly_teleop.plugins.base_planner.planner_plugin import OWN_MODEL, WIGGLE_MODEL, BasePlannerPlugin
from husky_assembly_teleop.plugins.base_planner.search import narrowed, search_base
from husky_assembly_teleop.shared.base_planner_contract import BasePlanRequest
from husky_assembly_teleop.shared.base_wiggle.store import Holding, WiggleRecord
from husky_assembly_teleop.shared.base_wiggle.wiggle import WiggleEstimate, WiggleSettings
from husky_assembly_teleop.shared.planner.plan import Plan
from husky_assembly_teleop.shared.planner.planner_search import PlanResult
from husky_assembly_teleop.ui.style import BUSY, OK
from husky_assembly_teleop.world.clearance import STOP_DISTANCE
from scaffolding_assembly_core.geometry import Pose, box_geometry
from scaffolding_assembly_core.ids import robot_id
from scaffolding_assembly_core.scene import Body
from test_base_planner_panel import panel_for
from test_base_planner_rrt import _snapshot, alice, robots, world  # noqa: F401  (fixtures)

#: Cindy in a carry pose, as her real wiggles of 7 Dec 2026 read: the turning centre and the steering efficiency.
CENTRE, EFFICIENCY = -0.128, 1.1
#: The base model's xICR is the turning centre.
X_ICR = CENTRE
#: A path: a quarter turn on the spot, then 1.5 m straight on.
TURN = timed_path([(0.0, -3.0, 0.0)] + steer((0.0, -3.0, 0.0), (0.0, -3.0, math.pi / 2))
                  + steer((0.0, -3.0, math.pi / 2), (0.0, -1.5, math.pi / 2)))
#: A path the follower on Cindy's own model finishes with her carry pose's turning centre: 20° on the spot.
SMALL_TURN = timed_path([(0.0, -3.0, 0.0)] + steer((0.0, -3.0, 0.0), (0.0, -3.0, math.radians(20.0))))
#: Cindy's own follower model, and her carry pose's true xICR at its steering efficiency (the follower on its model).
OWN = load_model("cindy_tiles")
TRUE_X_ICR = CENTRE


#: The wiggle's left offset: forward travel per radian turned, metres.
LEFT = 0.02


def wiggle(serial: str = "a200-0806") -> WiggleRecord:
    """A done wiggle of Cindy in the carry pose."""
    found = WiggleEstimate(turning_centre=CENTRE, left=CENTRE, right=CENTRE, r2=0.9, left_offset=LEFT,
                           steering_efficiency=EFFICIENCY, turned_left=1.7, turned_right=1.7, steps=20,
                           problem="")
    return WiggleRecord(serial, "2026-12-07T15:39:49+0100", 1796654389.0, False, WiggleSettings(), {}, "done", found)


HOLDS = Holding(wiggle(), "", math.radians(0.4))
MOVED = Holding(wiggle(), "the arms moved since the last wiggle (right elbow 12° off)", math.radians(12.0))


def search_for_cindy(lab: RobotLab, holding: Holding | None, monkeypatch, settings=(), panel=None,
                     detail: str = "") -> SimpleNamespace:
    """Plan a short drive for Cindy with the lattice stubbed to find TURN; `holding` from a fake base_wiggle plugin.

    `settings` go with the request; `panel` are the settings the panel shows (None: no panel); `detail` comes with the
    lattice's path.

    Returns:
        SimpleNamespace: planner, the settings the lattice got, what `narrowed` got (model xICR, true_x_icr; the
            model; true_y_icr), and the search.
    """
    planner, seen, measured, models, asked, y_icrs = BasePlannerPlugin(), [], [], [], [], []
    planner.panel_settings = None if panel is None else lambda label: dict(panel)
    if holding is not None:
        lab.ctx.plugins["base_wiggle"] = SimpleNamespace(
            holding=lambda ctx, serial: asked.append(serial) or holding)
    lattice = planner._algorithms[0]
    lattice.plan = lambda *args: seen.append(args[5]) or PlanResult(TURN, detail=detail)

    def narrowed_recorder(_world, own, path, margin, kept, model, spread, abort=None, true_x_icr=None,
                          true_y_icr=None):
        measured.append((model["xICR"], true_x_icr))
        models.append(model)
        y_icrs.append(true_y_icr)
        return replace(path, margin=margin), ""

    monkeypatch.setattr(search_module, "narrowed", narrowed_recorder)
    lab.ctx.kinematics = SimpleNamespace(base_pose=lambda _serial: SimpleNamespace(
        position=np.array([3.0, 1.0, 0.0]), orientation=np.array([0.0, 0.0, 0.0, 1.0])))
    lab.cindy.base.simulation, lab.ctx.plugins["process"] = None, SimpleNamespace(selection=None)
    search = planner.make_search(lab.ctx, BasePlanRequest(lab.configs[2].serial, (4.0, 1.0, 0.0), settings=settings),
                                 threading.Event())
    result = search.work()
    message, _warn = search.accepted(result)
    plan = Plan(1, BasePlanRequest(lab.configs[2].serial, (4.0, 1.0, 0.0)), "ready", result.path)
    return SimpleNamespace(planner=planner, settings=seen[0], measured=measured, models=models, y_icrs=y_icrs,
                           asked=asked, message=message, plan=plan, config=lab.configs[2])


def stowed_lab() -> RobotLab:
    """The lab with Cindy's arms in their stow pose."""
    config = RobotLab().configs[2]
    return RobotLab(joints={config.serial: {arm.name: list(arm.stow_joints) for arm in config.arms}})


@pytest.mark.safety
def test_arms_out_and_a_wiggle_that_holds_check_around_its_xicr_with_the_followers_own_model(monkeypatch):
    """The search and the narrow-passage check take the wiggle's xICR as the truth; the follower stays on her model."""
    found = search_for_cindy(RobotLab(), HOLDS, monkeypatch)
    assert found.asked == [found.config.serial]
    own = load_model(found.config.base_model)
    # * The follower keeps its model's steering efficiency; the wiggle's turning centre is the true xICR at any.
    true_x_icr = CENTRE
    assert found.settings.true_x_icr == pytest.approx(true_x_icr)
    assert found.settings.true_y_icr == found.y_icrs[0] == LEFT
    assert found.settings.follower_model == found.config.base_model
    assert found.measured == [(own["xICR"], pytest.approx(true_x_icr))]
    assert found.planner.wiggle_used(found.plan) is HOLDS and found.plan.path.follower_model is None
    assert f"xICR {true_x_icr * 100:+.1f} cm from the wiggle, {OWN_MODEL}" in found.message
    recorded = found.planner._plan_record["setup"]
    assert recorded["settings"]["true_x_icr"] == pytest.approx(true_x_icr)
    assert recorded["settings"]["follower_wiggle"] is None
    assert recorded["conditions"]["wiggle"] == {
        "started": "2026-12-07T15:39:49+0100", "folder": None, "turning_centre": CENTRE,
        "steering_efficiency": EFFICIENCY, "arms_moved_deg": pytest.approx(0.4),
        "mode": OWN_MODEL, "model_sent": None, "x_icr_used": pytest.approx(true_x_icr), "left_offset": LEFT,
        "y_icr_used": pytest.approx(LEFT), "turn_speed": None}


@pytest.mark.safety
@pytest.mark.parametrize("takes_model", [False, True])
def test_a_wiggles_values_never_come_with_the_request(takes_model, monkeypatch):
    """Replayed settings carrying a true xICR or a follower's wiggle are dropped: only the planner's decision counts."""
    lab = RobotLab()
    lab.cindy.base.takes_model = takes_model
    found = search_for_cindy(lab, None, monkeypatch, (("true_x_icr", -0.3), ("follower_wiggle", (-0.3, 1.5))))
    assert found.settings.true_x_icr is None and found.settings.follower_wiggle is None
    assert found.plan.path.follower_model is None and found.measured[0][1] is None


@pytest.mark.safety
@pytest.mark.parametrize("takes_model", [False, True])
def test_a_wiggle_turned_slower_than_usual_caps_the_paths_turn_rate_at_its_own(takes_model, monkeypatch):
    """Wiggled at 5°/s: the search plans, and the plan's line and record say, turns of at most 5°/s."""
    lab, rate = RobotLab(), math.radians(5.0)
    lab.cindy.base.takes_model = takes_model
    slow = Holding(replace(wiggle(), settings=WiggleSettings(rate=rate)), "", math.radians(0.4))
    found = search_for_cindy(lab, slow, monkeypatch)
    assert found.settings.turn_speed == rate and turn_cap(found.settings) == rate
    assert "turns at most 5°/s as the wiggle did" in found.message
    recorded = found.planner._plan_record["setup"]["conditions"]
    assert recorded["wiggle"]["turn_speed"] == rate and recorded["speed_caps"]["angular"] == rate


@pytest.mark.safety
def test_a_wiggle_at_the_usual_rate_or_none_leaves_the_usual_turn_rate(monkeypatch):
    """The default wiggle keeps the planning cap, and a turn rate never comes with the request."""
    for holding, settings in ((HOLDS, ()), (None, (("turn_speed", 0.05),))):
        found = search_for_cindy(RobotLab(), holding, monkeypatch, settings)
        assert found.settings.turn_speed is None and turn_cap(found.settings) == MAX_ANGULAR_SPEED
        assert "turns at most" not in found.message


@pytest.mark.safety
def test_a_follower_that_takes_a_model_is_planned_and_sent_with_the_wiggles(monkeypatch):
    """Cindy's own model with the wiggle's xICR, yICR and steering efficiency: planned, simulated so, and sent."""
    lab = RobotLab()
    lab.cindy.base.takes_model = True
    found = search_for_cindy(lab, HOLDS, monkeypatch)
    own = load_model(found.config.base_model)
    assert found.settings.follower_wiggle == (pytest.approx(X_ICR), EFFICIENCY) and found.settings.true_x_icr is None
    # * The left offset is the base's yICR in the path as followed, and the follower's too: it goes out in the model.
    assert found.settings.true_y_icr == found.y_icrs[0] == LEFT
    assert found.measured == [(pytest.approx(X_ICR), None)]
    planned = found.models[0]
    assert (planned["steering_efficiency"], planned["yICR"]) == (EFFICIENCY, LEFT)
    assert (planned["speed_efficiency"], planned["cmd_delay_sec"]) == (own["speed_efficiency"], own["cmd_delay_sec"])
    when = time.strftime("%Y-%m-%d %H:%M", time.localtime(HOLDS.wiggle.time))
    sent = {"name": f"{found.config.base_model}, wiggle {when}", "x_icr": pytest.approx(X_ICR), "y_icr": LEFT,
            "speed_efficiency": own["speed_efficiency"], "steering_efficiency": EFFICIENCY,
            "cmd_delay_sec": own["cmd_delay_sec"]}
    assert found.plan.path.follower_model == sent
    assert f"xICR -12.8 cm from the wiggle, {WIGGLE_MODEL}" in found.message
    recorded = found.planner._plan_record["setup"]["conditions"]["wiggle"]
    assert recorded["mode"] == WIGGLE_MODEL and recorded["model_sent"] == sent
    assert recorded["x_icr_used"] == pytest.approx(X_ICR)


@pytest.mark.parametrize("case, wiggled", [
    ("base_wiggle not loaded", (None, None, None)),
    ("the follower keeps its own model", (CENTRE, LEFT, None)),
    ("the follower takes the wiggle's model", (CENTRE, LEFT, EFFICIENCY)),
    ("the arms moved since the wiggle", (None, None, None)),
    ("the arms stowed", (None, None, None)),
])
def test_drive_settings_are_what_a_search_plans_with_now(case, wiggled, monkeypatch):
    """The lattice's defaults at the panel's margin; the wiggle's values only where the search takes them too.

    Its turning centre and left offset whenever it holds with the arms out of stow, its steering efficiency only while
    the follower drives with its model.
    """
    lab = stowed_lab() if case == "the arms stowed" else RobotLab()
    lab.cindy.base.takes_model = case == "the follower takes the wiggle's model"
    holding = {"base_wiggle not loaded": None, "the arms moved since the wiggle": MOVED}.get(case, HOLDS)
    found = search_for_cindy(lab, holding, monkeypatch)
    defaults = {"margin": 0.1, "narrow_margin": 0.05, "lead": 0.5, "x_icr_spread": 0.05}
    expected = {**defaults, **dict(zip(("x_icr", "y_icr", "steering_efficiency"), wiggled))}
    assert found.planner.drive_settings(lab.ctx, found.config.serial) == expected
    searched, driven = found.settings, found.settings.follower_wiggle
    x_icr, efficiency = driven if driven is not None else (searched.true_x_icr, None)
    assert (x_icr, searched.true_y_icr, efficiency) == wiggled, "as the search planned"


@pytest.mark.safety
def test_a_drive_asked_without_settings_is_planned_with_the_panels_and_its_line_says_which(monkeypatch):
    """The guide's drives follow the panel's settings, and so do `drive_settings` (Plan carry again)."""
    lab, panel = RobotLab(), {**asdict(Settings()), "margin": 0.1, "lead": 1.0, "x_icr_spread": 0.03}
    found = search_for_cindy(lab, None, monkeypatch, panel=panel)
    assert (found.settings.lead, found.settings.x_icr_spread, found.settings.margin) == (1.0, 0.03, 0.1)
    assert "; planned with xICR ± 0.03 m, lead 1.00 m" in found.message
    driven = found.planner.drive_settings(lab.ctx, found.config.serial)
    assert (driven["lead"], driven["x_icr_spread"], driven["narrow_margin"]) == (1.0, 0.03, 0.05)


@pytest.mark.safety
def test_a_requests_own_settings_win_over_the_panels(monkeypatch):
    """A value the request brings is kept, whatever the panel shows."""
    panel = {**asdict(Settings()), "margin": 0.1, "lead": 1.0, "x_icr_spread": 0.03}
    found = search_for_cindy(RobotLab(), None, monkeypatch, settings=(("lead", 0.2), ("x_icr_spread", 0.05)),
                             panel=panel)
    assert (found.settings.lead, found.settings.x_icr_spread) == (0.2, 0.05)
    assert "; planned with lead 0.20 m" in found.message and "xICR ±" not in found.message


def test_a_path_found_with_a_longer_lead_says_so_in_its_line(monkeypatch):
    """The lattice's note on a path found with a setting it changed (its 1 m drive in) goes into the plan's line."""
    note = "planned with lead 1.00 m (refused as followed at 0.50 m)"
    assert f"; {note}" in search_for_cindy(RobotLab(), None, monkeypatch, detail=note).message
    assert "planned with" not in search_for_cindy(RobotLab(), None, monkeypatch).message


@pytest.mark.safety
@pytest.mark.parametrize("planned, moved, stop", [(0.10, 0.02, STOP_DISTANCE), (0.04, 0.10, 0.02)])
def test_a_plan_waiting_for_go_keeps_the_clearance_of_its_own_margin(planned, moved, stop, monkeypatch):
    """The Margin slider moved while the plan waits for Go: its margin and its commit's clearance stay as planned."""
    panel = {**asdict(Settings()), "margin": planned}
    found = search_for_cindy(RobotLab(), None, monkeypatch, panel=panel)
    panel["margin"] = moved
    assert found.planner.plan_margin(found.plan) == planned
    assert found.planner.stop_distance(found.plan) == pytest.approx(stop)


@pytest.mark.safety
@pytest.mark.parametrize("panel", [None, {**asdict(Settings()), "margin": 0.1}])
def test_a_panel_at_its_defaults_changes_nothing(panel, monkeypatch):
    """With the panel untouched, or no panel, a drive is planned with the defaults and its line names no setting."""
    found = search_for_cindy(RobotLab(), None, monkeypatch, panel=panel)
    assert replace(found.settings, follower_model="") == replace(Settings(), margin=0.1)
    assert "planned with" not in found.message


@pytest.mark.safety
@pytest.mark.parametrize("case", ["no wiggle holds", "stowed with a wiggle", "base_wiggle not loaded"])
def test_otherwise_the_path_is_checked_around_the_models_xicr_as_before(case, monkeypatch):
    """Arms out without a wiggle that holds, arms stowed (never asked), or no base_wiggle plugin: the model's."""
    lab = stowed_lab() if case == "stowed with a wiggle" else RobotLab()
    holding = {"no wiggle holds": MOVED, "stowed with a wiggle": HOLDS, "base_wiggle not loaded": None}[case]
    found = search_for_cindy(lab, holding, monkeypatch)
    assert found.settings.true_x_icr is None and found.measured[0][1] is None
    assert found.settings.follower_wiggle is None and found.plan.path.follower_model is None
    assert "from the wiggle" not in found.message
    assert found.planner._plan_record["setup"]["conditions"]["wiggle"] is None
    assert found.asked == ([] if case != "no wiggle holds" else [found.config.serial])
    assert found.planner.wiggle_used(found.plan) is (MOVED if case == "no wiggle holds" else None)


@pytest.mark.safety
def test_narrowed_simulates_the_follower_on_its_model_around_the_wiggles_xicr(world, robots, alice,  # noqa: F811
                                                                              monkeypatch):
    """The follower simulation gets the follower's model, the true xICR at the wiggle's and 5 cm either side."""
    world.sync(_snapshot(robots))
    model, driven = OWN, []
    real = search_module.followed

    def followed(poses, x_icr, follower, *speeds):
        driven.append((round(x_icr, 4), follower["xICR"]))
        return real(poses, x_icr, follower, *speeds)

    monkeypatch.setattr(search_module, "followed", followed)
    _path, unfinished = narrowed(world, alice, SMALL_TURN, 0.10, {}, model, 0.05, None, TRUE_X_ICR)
    assert unfinished == ""
    assert driven == [(round(TRUE_X_ICR - 0.05, 4), model["xICR"]), (round(TRUE_X_ICR, 4), model["xICR"]),
                      (round(TRUE_X_ICR + 0.05, 4), model["xICR"])]


@pytest.mark.safety
def test_a_path_the_follower_does_not_finish_is_refused_by_narrowed(world, robots, alice):  # noqa: F811
    """The quarter turn: the follower on Cindy's own model circles with her carry pose's turning centre."""
    world.sync(_snapshot(robots))
    path, unfinished = narrowed(world, alice, TURN, 0.10, {}, OWN, 0.05, None, TRUE_X_ICR)
    assert path is None and unfinished.startswith("the path as followed (xICR -0.178 m) does not finish (not done")


@pytest.mark.safety
def test_the_wiggles_left_offset_drives_every_simulated_follower_as_the_bases_yicr(world, robots, alice,  # noqa: F811
                                                                                   monkeypatch):
    """The lattice's check as followed and `narrowed` both simulate the base with yICR = the left offset, sign kept."""
    world.sync(_snapshot(robots))
    seen = {}

    def recorder(module):
        real = module.followed

        def followed(poses, x_icr, model, linear, angular, y_icr=None):
            seen.setdefault(module.__name__.rsplit(".", 1)[-1], set()).add(y_icr)
            return real(poses, x_icr, model, linear, angular, y_icr)

        monkeypatch.setattr(module, "followed", followed)

    recorder(lattice_module)
    recorder(search_module)
    settings = Settings(true_x_icr=TRUE_X_ICR, true_y_icr=LEFT)
    result = lattice_module.plan(world, alice, (0.0, -3.0, 0.0), (1.0, -3.0, 0.3), threading.Event(), settings)
    assert result.path is not None, result.reason
    _path, unfinished = narrowed(world, alice, result.path, 0.10, {}, planned_model(settings), 0.05, None, TRUE_X_ICR,
                                 LEFT)
    assert unfinished == "" and LEFT > 0.0 and seen == {"lattice": {LEFT}, "search": {LEFT}}


@pytest.mark.safety
def test_a_post_clear_at_the_models_xicr_is_reached_at_the_wiggles(world, robots, alice):  # noqa: F811
    """A post beside a 20° turn, which the follower finishes: 10 cm kept at the model's xICR, less at the wiggle's."""
    post = Body("test/post", box_geometry((0.4, 0.05, 1.0)), Pose((0.0, -3.6, 0.5)), label="post")
    world.sync(_snapshot(robots, [post]))
    as_modelled, _ = narrowed(world, alice, SMALL_TURN, 0.10, {}, OWN, 0.05)
    as_wiggled, unfinished = narrowed(world, alice, SMALL_TURN, 0.10, {}, OWN, 0.05, None, TRUE_X_ICR)
    assert unfinished == ""
    assert as_modelled.margin == 0.10 and as_modelled.speed_scale is None and not as_modelled.close
    assert as_wiggled.margin == 0.10 and as_wiggled.close[0][2] < 0.09 and as_wiggled.speed_scale.min() < 1.0
    assert [label for _id, label, _kept in as_wiggled.close] == ["post"]


#: Goals from (0, -3, 0) in the open: straight on plans; a quarter turn on the spot is not finished, so refused.
STRAIGHT, QUARTER = (1.5, -3.0, 0.0), (0.0, -3.0, math.pi / 2)


@pytest.mark.safety
@pytest.mark.parametrize("algorithm, goal", [
    ("lattice", STRAIGHT), pytest.param("lattice", QUARTER, marks=pytest.mark.slow), ("rrt", STRAIGHT),
    ("rrt", QUARTER)])
def test_a_path_the_follower_on_its_model_would_not_finish_is_refused(algorithm, goal, world, robots,  # noqa: F811
                                                                      alice, monkeypatch):  # noqa: F811
    """Real searches, Cindy's carry-pose numbers, the follower on her own model: a path it would circle is refused.

    Whatever the algorithm found: the lattice checks it itself, the RRT does not.
    """
    monkeypatch.setattr(lattice_module, "TIME_LIMIT", 40.0)  # * a busy machine must not fail a search that succeeds
    world.sync(_snapshot(robots))
    search = {"lattice": Lattice(), "rrt": RrtArcs()}[algorithm]
    settings = replace(search.settings(), follower_model="cindy_tiles", true_x_icr=TRUE_X_ICR)
    found = search_base(world, _snapshot(robots), robots[0].serial, (0.0, -3.0, 0.0), goal, search, settings,
                        threading.Event(), Debug())
    if goal == STRAIGHT:
        assert found.result.path is not None, found.result.reason
    else:
        assert found.result.path is None and "does not finish" in found.result.reason


def panel_with(found: Holding | None, holding_now: Holding | None = None) -> tuple:
    """The panel for Cindy, her arms measured; the ready plan checked with `found`, `holding_now` holding now."""
    config = RobotLab().configs[2]
    robot = SimpleNamespace(unmeasured=frozenset(), base_tracked=True)
    ctx = SimpleNamespace(config=SimpleNamespace(robots=[config]),
                          scene=SimpleNamespace(snapshot=SimpleNamespace(robots={robot_id(config.serial): robot})),
                          world=SimpleNamespace(robots={config.serial: SimpleNamespace(base=SimpleNamespace())}))
    panel = panel_for(None)
    panel.serial = config.serial
    plan = Plan(1, BasePlanRequest(config.serial, (4.0, 1.0, 0.0)), "ready", TURN)
    panel._planner = SimpleNamespace(wiggle_used=lambda asked: found if asked is plan else None,
                                     wiggle_holding=lambda _ctx, _serial: holding_now)
    panel._api = SimpleNamespace(plan=plan)
    return panel, ctx, plan


@pytest.mark.safety
def test_a_plan_checked_with_a_wiggle_that_holds_commits_at_once_under_a_calm_chip(monkeypatch):
    """No second press for the arms; the chip names the wiggle, its hover how the follower drives."""
    monkeypatch.setattr("husky_assembly_teleop.plugins.base_planner.panel_plugin.from_stow", lambda *_args: 0.7)
    panel, ctx, plan = panel_with(HOLDS)
    assert panel.commit_warnings(ctx, plan) == []
    shown = unescape(panel._stow_chip(ctx, "the arm 40° from stow"))
    assert "wiggled -12.8 cm" in shown and OK in shown
    assert "keeps its own model: a path that turns much may be refused as not finished" in shown
    panel._api = SimpleNamespace(plan=replace(plan, path=replace(TURN, follower_model={"name": "cindy"})))
    panel._planner.wiggle_used = lambda _plan: HOLDS
    shown = unescape(panel._stow_chip(ctx, "the arm 40° from stow"))
    assert "the follower drives with the wiggle" in shown and "refused" not in shown


@pytest.mark.safety
@pytest.mark.parametrize("state", ["sent", "stale"])
def test_once_the_plan_is_sent_or_stale_the_chip_tells_whether_a_wiggle_holds_now(state):
    """The arms moved after the plan: the plan's wiggle no longer counts, the one that holds now does."""
    panel, ctx, plan = panel_with(HOLDS, holding_now=MOVED)
    panel._api = SimpleNamespace(plan=replace(plan, state=state))
    panel._planner.wiggle_used = lambda _plan: HOLDS
    shown = panel._stow_chip(ctx, "the arm 40° from stow")
    assert "arm not stowed" in shown and BUSY in shown


@pytest.mark.safety
@pytest.mark.parametrize("found, hover", [
    (MOVED, "so Commit asks twice: the arms moved since the last wiggle (right elbow 12° off). Run Base wiggle"),
    (None, "the base would drive with it out, so Commit asks twice."),
])
def test_without_a_wiggle_that_holds_commit_asks_twice_under_an_amber_chip(found, hover, monkeypatch):
    """A wiggle that does not hold says why and what to do; none asked about (no plugin) says what it always did."""
    monkeypatch.setattr("husky_assembly_teleop.plugins.base_planner.panel_plugin.from_stow", lambda *_args: 0.7)
    panel, ctx, plan = panel_with(found)
    assert panel.commit_warnings(ctx, plan) == ["the arm 40° from stow"]
    shown = panel._stow_chip(ctx, "the arm 40° from stow")
    assert "arm not stowed" in shown and BUSY in shown and hover in shown


@pytest.mark.safety
def test_before_a_plan_the_chip_tells_whether_a_wiggle_holds_now(monkeypatch):
    """No plan for the robot: the chip asks the planner whether a wiggle holds now."""
    panel, ctx, _plan = panel_with(None, holding_now=HOLDS)
    panel._api = SimpleNamespace(plan=None)
    shown = panel._stow_chip(ctx, "the arm 40° from stow")
    assert "wiggled -12.8 cm" in shown and "keeps its own model" in shown
    ctx.world.robots[panel.serial].base.takes_model = True
    assert "the follower drives with the wiggle" in unescape(panel._stow_chip(ctx, "the arm 40° from stow"))


def test_the_panel_plugin_and_the_planner_name_base_wiggle_in_uses():
    """Optional: without it loaded both work as before."""
    assert "base_wiggle" in BasePlannerPlugin.uses and "base_wiggle" in BasePlannerPanel.uses
    assert "base_wiggle" not in BasePlannerPlugin.requires + BasePlannerPanel.requires
