"""The base's own guards: no command that is not finite, no path it may not follow, no twist on a stale controller."""

import itertools
import re
import math
from collections import deque
from types import SimpleNamespace

import numpy as np
import pytest
from robot_fakes import Controllers, Node, Publisher, leased_slot

from husky_assembly_teleop.robot_interface.base import (FOLLOWER_SILENT_AFTER, PLATFORM_VELOCITY_CONTROLLER,
                                                        BaseInterface, BaseState, FollowerState)
from husky_assembly_teleop.robot_interface.controller_manager import CONTROLLER_STATE_MAX_AGE
from husky_assembly_teleop.robot_interface.event import Event
from husky_assembly_teleop.robot_interface.mocap_state import POSE_TIMEOUT
from husky_assembly_teleop.robot_interface.robot_lease import Lease, NotLeased
from husky_assembly_teleop.robot_interface.soft_stop import RobotStopped, SoftStopLatch

pytestmark = pytest.mark.safety

NOW = 100.0
#: A path every guard lets through.
PATH = ([0.0, 1.0], [0.0, 0.0], [0.0, 0.0], [0.0, 2.0], 0.3, 0.5)


def _base() -> BaseInterface:
    """A base ready to follow at ROS time NOW: a live mocap pose, a live follower, the velocity controller running."""
    base = BaseInterface.__new__(BaseInterface)
    base._node, base._config, base._latch = Node(NOW), SimpleNamespace(serial="0804", mocap_id=1), \
        SoftStopLatch("0804")
    base._lease_slot = leased_slot("0804")
    base.state = BaseState(tracked=True, tracking_valid=True, marker_errors=deque([(NOW, 0.0)]),
                           last_update_time=NOW, last_fix_time=NOW, estopped=False)
    base.state.follower = FollowerState(
        controller="pure_pursuit", state="idle", reason="", path_id=0, timed=False, piece=0, piece_count=0,
        turning=False, progress=0.0, reference=np.zeros(3), lookahead=np.zeros(2), cross_track_error=0.0,
        along_track_error=math.nan, yaw_error=0.0, command=np.zeros(2), update_time=NOW, stamp=NOW)
    base.state.controllers.active, base.state.controllers.last_update_time = PLATFORM_VELOCITY_CONTROLLER, NOW
    base.controllers = Controllers(base.state.controllers, "/a200_0804", base._node)
    base._cmd_vel, base._base_path, base._path_ids = Publisher(), Publisher(), itertools.count(1)
    base._scaled_path, base._model_path, base.scaled_as = Publisher(), Publisher(), ""
    base.twists_sent, base.paths_sent = Event("x_twist"), Event("x_path")
    return base


@pytest.mark.parametrize("twist", [(math.nan, 0.0), (0.0, math.inf), (-math.inf, math.nan)])
def test_twist_not_finite_is_refused(twist):
    """send_twist returns False, publishes nothing and fires no `twists_sent`."""
    base = _base()
    heard = []
    base.twists_sent.attach(heard.append)
    assert not base.send_twist(*twist)
    assert not base._cmd_vel.sent and not heard


def test_twist_refused_while_the_controller_state_is_stale():
    """A controller manager silent for over CONTROLLER_STATE_MAX_AGE keeps its last answer: no twist goes out."""
    base = _base()
    base._node.now += CONTROLLER_STATE_MAX_AGE + 0.1
    assert not base.send_twist(0.2, 0.0)
    assert base.send_twist(0.0, 0.0, require_controller=False), "a stop always goes out"
    assert len(base._cmd_vel.sent) == 1


@pytest.mark.parametrize("path, why", [
    (([0.0, math.nan], [0.0, 0.0], [0.0, 0.0], None, 0.3, 0.5), "not finite"),
    (([0.0, 1.0], [0.0, 0.0], [0.0, 0.0], [0.0, math.inf], 0.3, 0.5), "not finite"),
    (([0.0, 1.0], [0.0, 0.0], [0.0, 0.0], None, math.nan, 0.5), "not finite"),
    (([0.0, 1.0], [0.0], [0.0, 0.0], None, 0.3, 0.5), "differ in length"),
    (([0.0, 1.0], [0.0, 0.0], [0.0, 0.0], [0.0], 0.3, 0.5), "differ in length"),
    (([0.0, 1.0], [0.0, 0.0], [0.0, 0.0], None, 0.3, 0.5, [1.0]), "differ in length"),
    (([0.0, 1.0], [0.0, 0.0], [0.0, 0.0], None, 0.3, 0.5, [1.0, math.nan]), "not finite"),
    (([0.0, 1.0], [0.0, 0.0], [0.0, 0.0], None, 0.3, 0.5, [1.0, 0.0]), "speed scales"),
    (([0.0, 1.0], [0.0, 0.0], [0.0, 0.0], None, 0.3, 0.5, [1.0, 1.2]), "speed scales"),
    (([0.0, 1.0], [0.0, 0.0], [0.0, 0.0], None, 0.0, 0.5, [1.0, 0.5]), "needs both speed caps"),
])
def test_path_not_finite_or_ragged_is_refused(path, why):
    """send_path raises before it takes a path id or publishes."""
    base = _base()
    with pytest.raises(ValueError, match=why):
        base.send_path(*path)
    assert not base._base_path.sent and next(base._path_ids) == 1


@pytest.mark.parametrize("change, why", [
    (lambda base: setattr(base.state, "estopped", True), "e-stopped"),
    (lambda base: setattr(base._node, "now", NOW + POSE_TIMEOUT + 0.01), "no mocap pose"),
    (lambda base: setattr(base.state, "follower", None), "no follower"),
])
def test_path_refused_while_the_base_may_not_follow(change, why):
    """An e-stopped base, a lost pose or no follower: `follow_problem` says why and send_path sends nothing.

    * An e-stopped base matters most: a path taken now would drive as soon as the e-stop is released.
    """
    base = _base()
    change(base)
    assert why in base.follow_problem()
    with pytest.raises(ValueError, match=why):
        base.send_path(*PATH)
    assert not base._base_path.sent


def test_a_silent_follower_counts_as_none():
    """A follower report older than FOLLOWER_SILENT_AFTER means no follower runs."""
    base = _base()
    base.state.follower.update_time -= FOLLOWER_SILENT_AFTER
    base.state.marker_errors.append((NOW, 0.0))
    assert "no follower" in base.follow_problem()


def test_finite_commands_go_out():
    """A finite twist and a finite path are published while the base may drive, and fired as sent; so is a stop."""
    base = _base()
    twists, paths = [], []
    base.twists_sent.attach(twists.append)
    base.paths_sent.attach(paths.append)
    assert base.follow_problem() == ""
    assert base.send_twist(0.2, -0.1)
    assert base.send_path(*PATH) == 1
    assert len(base._cmd_vel.sent) == 1 and list(base._base_path.sent[0].t) == [0.0, 2.0]
    base.stop_path()
    twist, = twists
    assert twist.command.tolist() == [0.2, -0.1] and twist.update_time == twist.stamp == NOW
    sent, stopped = paths
    assert (sent.path_id, sent.waypoints, sent.timed, sent.speed_caps.tolist()) == (1, 2, 1, [0.3, 0.5])
    assert (stopped.path_id, stopped.waypoints) == (1, 0)


def test_a_soft_stopped_base_refuses_to_drive_but_still_stops():
    """Twist and path raise RobotStopped and send nothing, the velocity controller may not start; stops still go out."""
    base = _base()
    base._latch.stopped, base._path_id = True, 0
    with pytest.raises(RobotStopped, match="robot 0804 is soft stopped; press Resume first"):
        base.send_twist(0.2, 0.0)
    with pytest.raises(RobotStopped, match="soft stopped"):
        base.send_path(*PATH)
    assert not base._cmd_vel.sent and not base._base_path.sent
    assert "soft stopped" in base._switch_refusal(PLATFORM_VELOCITY_CONTROLLER)
    assert base.send_twist(0.0, 0.0)
    base.stop_path()
    assert len(base._cmd_vel.sent) == 1 and len(base._base_path.sent) == 1
    base._latch.stopped = False
    assert base._switch_refusal(PLATFORM_VELOCITY_CONTROLLER) is None and base.send_twist(0.2, 0.0)


@pytest.mark.parametrize("holder", [None, "base_planner: commit"])
def test_without_its_lease_a_base_refuses_to_drive_or_switch_but_always_stops(holder):
    """Free or leased to another: twist, path and controller start refused, nothing sent; stops go out."""
    base = _base()
    base._path_id, base._lease_slot.lease = 0, None
    lease = None if holder is None else Lease(holder, (base._lease_slot,))
    why = "is not leased" if holder is None else "is leased by base_planner: commit"
    with pytest.raises(NotLeased, match=why):
        base.send_twist(0.2, 0.0)
    with pytest.raises(NotLeased, match=why):
        base.send_path(*PATH)
    assert why in base._switch_refusal(PLATFORM_VELOCITY_CONTROLLER)
    assert not base._cmd_vel.sent and not base._base_path.sent
    assert base.send_twist(0.0, 0.0)
    base.stop_path()
    if lease is not None:
        with lease.use():
            assert base.send_twist(0.2, 0.0)
            base.send_path(*PATH)
        assert len(base._cmd_vel.sent) == 2 and len(base._base_path.sent) == 2


def test_speed_scales_go_out_to_a_follower_that_takes_them():
    """With a subscriber on base_path_scaled, a slowed path goes there with its scales and the caps as given."""
    import husky_assembly_teleop.robot_interface.base as module
    if module.BasePathScaled is None:
        pytest.skip("this build's crl_husky_msgs has no BasePathScaled")
    base = _base()
    base._scaled_path.subscribers = 1
    paths = []
    base.paths_sent.attach(paths.append)
    base.send_path([0.0, 1.0], [0.0, 0.0], [0.0, 0.0], None, 0.2, 0.3, [1.0, 0.25])
    scaled, = base._scaled_path.sent
    assert paths[0].message is scaled  # * the observer's command file keeps the scales
    assert not base._base_path.sent and list(scaled.speed_scale) == [1.0, 0.25]
    assert (scaled.path.max_linear_speed, scaled.path.max_angular_speed) == (0.2, 0.3) and base.scaled_as == "per pose"


def test_without_such_a_follower_the_whole_path_goes_slow():
    """No subscriber on base_path_scaled (an old follower): the plain path, both caps times the slowest scale."""
    base = _base()
    base.send_path([0.0, 1.0], [0.0, 0.0], [0.0, 0.0], None, 0.2, 0.3, [1.0, 0.25])
    plain, = base._base_path.sent
    assert not base._scaled_path.sent and base.scaled_as.startswith("whole path at 25 %")
    assert (plain.max_linear_speed, plain.max_angular_speed) == pytest.approx((0.05, 0.075))


def test_a_path_without_scales_goes_out_plain_with_its_caps():
    """No speed scales: the plain path with the caps as given, even when the follower takes scales."""
    base = _base()
    base._scaled_path.subscribers = 1
    base.send_path([0.0, 1.0], [0.0, 0.0], [0.0, 0.0], None, 0.2, 0.3)
    plain, = base._base_path.sent
    assert not base._scaled_path.sent and (plain.max_linear_speed, plain.max_angular_speed) == (0.2, 0.3)


def test_a_stop_also_goes_after_scaled_paths():
    """With a follower on base_path_scaled, a stop goes out on both topics, so it never overtakes a slowed path."""
    import husky_assembly_teleop.robot_interface.base as module
    if module.BasePathScaled is None:
        pytest.skip("this build's crl_husky_msgs has no BasePathScaled")
    base = _base()
    base._scaled_path.subscribers, base._path_id = 1, 5
    base.stop_path()
    (plain,), (scaled,) = base._base_path.sent, base._scaled_path.sent
    assert len(plain.x) == 0 and len(scaled.path.x) == 0 and list(scaled.speed_scale) == []


#: A robot model every check lets through: Cindy's with a wiggle's xICR, yICR and steering efficiency.
MODEL = {"name": "cindy, wiggle 2026-12-07 15:39", "x_icr": -0.141, "y_icr": 0.07, "speed_efficiency": 0.97,
         "steering_efficiency": 1.1, "cmd_delay_sec": 0.1}


class StandInModel:
    """BasePathModel's fields, for a build of crl_husky_msgs without it."""

    def __init__(self):
        """Empty, as a new message is."""
        self.path, self.speed_scale, self.model = None, [], ""
        self.x_icr = self.y_icr = self.speed_efficiency = self.steering_efficiency = self.cmd_delay_sec = 0.0


@pytest.fixture(name="modelled")
def modelled_fixture(monkeypatch):
    """The base module's BasePathModel: the real one if this build has it, else the stand-in."""
    import husky_assembly_teleop.robot_interface.base as module
    if module.BasePathModel is None:
        monkeypatch.setattr(module, "BasePathModel", StandInModel)
    return module.BasePathModel


def test_a_model_goes_out_with_its_path_and_scales_to_a_follower_that_takes_one(modelled):
    """Only on base_path_model, the model's values as given; the observer's command file keeps the model."""
    base = _base()
    base._model_path.subscribers = base._scaled_path.subscribers = 1
    paths = []
    base.paths_sent.attach(paths.append)
    assert base.takes_model
    base.send_path([0.0, 1.0], [0.0, 0.0], [0.0, 0.0], None, 0.2, 0.3, [1.0, 0.25], model=MODEL)
    sent, = base._model_path.sent
    assert isinstance(sent, modelled) and paths[0].message is sent
    assert not base._base_path.sent and not base._scaled_path.sent and base.scaled_as == "per pose"
    assert list(sent.path.x) == [0.0, 1.0] and list(sent.speed_scale) == [1.0, 0.25] and sent.model == MODEL["name"]
    assert {name: getattr(sent, name) for name in MODEL if name != "name"} == {
        name: value for name, value in MODEL.items() if name != "name"}
    base.send_path(*PATH)
    assert len(base._base_path.sent) == 1 and len(base._model_path.sent) == 1, "a path without a model goes plain"


@pytest.mark.parametrize("follower", ["takes none", "message type not built"])
def test_a_model_never_goes_out_as_a_plain_path(follower):
    """No subscriber on base_path_model, or no such message: refused, nothing sent on any topic."""
    base = _base()
    if follower == "message type not built":
        base._model_path = None
    heard = []
    base.paths_sent.attach(heard.append)
    assert not base.takes_model
    with pytest.raises(ValueError, match="takes no robot model"):
        base.send_path(*PATH, model=MODEL)
    assert not base._base_path.sent and not base._scaled_path.sent and not heard
    assert base._model_path is None or not base._model_path.sent


@pytest.mark.parametrize("change, why", [
    ({"x_icr": 0.6}, "x_icr 0.6 is outside -0.5 to 0.5"),
    ({"y_icr": -0.6}, "y_icr -0.6 is outside -0.5 to 0.5"),
    ({"steering_efficiency": 2.5}, "steering_efficiency 2.5 is outside"),
    ({"speed_efficiency": 0.1}, "speed_efficiency 0.1 is outside"),
    ({"cmd_delay_sec": -0.1}, "cmd_delay_sec -0.1 is outside"),
    ({"x_icr": math.nan}, "x_icr nan is outside"),
    ({"name": None, "x_icr": None}, "holds a name and"),
    ({"wheel_base": 0.5}, "holds a name and"),
])
def test_a_model_the_follower_would_refuse_is_refused_before_sending(change, why, modelled):
    """Values outside the follower's MODEL_RANGES, or not exactly its four: refused here, nothing sent."""
    base = _base()
    base._model_path.subscribers = 1
    model = {name: value for name, value in {**MODEL, **change}.items() if value is not None}
    with pytest.raises(ValueError, match=re.escape(why)):
        base.send_path(*PATH, model=model)
    assert not base._model_path.sent and not base._base_path.sent


def test_a_stop_also_goes_after_model_paths(modelled):
    """With a follower on base_path_model, a stop goes out there too, so it never overtakes a path with a model."""
    base = _base()
    base._model_path.subscribers, base._path_id = 1, 5
    base.stop_path()
    (plain,), (modelled_stop,) = base._base_path.sent, base._model_path.sent
    assert len(plain.x) == 0 and len(modelled_stop.path.x) == 0 and modelled_stop.path.id == 5


def test_the_real_message_carries_the_model():
    """With crl_husky_msgs' BasePathModel built: the message the follower gets, and the follower's own ranges."""
    import husky_assembly_teleop.robot_interface.base as module
    if module.BasePathModel is None:
        pytest.skip("this build's crl_husky_msgs has no BasePathModel")
    from crl_husky.pure_pursuit import MODEL_RANGES
    assert module.MODEL_RANGES is MODEL_RANGES
    base = _base()
    base._model_path.subscribers = 1
    base.send_path(*PATH, [1.0, 0.5], model=MODEL)
    sent, = base._model_path.sent
    assert type(sent) is module.BasePathModel and list(sent.speed_scale) == [1.0, 0.5]
    assert (sent.model, sent.x_icr, sent.y_icr, sent.steering_efficiency) == (MODEL["name"], -0.141, 0.07, 1.1)
    assert list(sent.path.t) == [0.0, 2.0] and sent.path.header.frame_id == "mocap_world"
