"""The full-simulation gate: every base, arm and tool and the mocap relay simulated, or what is real, by name."""

from __future__ import annotations

from types import SimpleNamespace

from husky_assembly_teleop.world.measured import WorldState

SIMULATED = SimpleNamespace(kind="sim")


def _robot(base=SIMULATED, arm=SIMULATED, tool=SIMULATED, tool_namespace="/a/gripper") -> SimpleNamespace:
    """A robot with one arm, as far as the gate looks; None for a part that is real."""
    arm = SimpleNamespace(simulation=arm, config=SimpleNamespace(end_effector_namespace=tool_namespace))
    return SimpleNamespace(base=SimpleNamespace(simulation=base), arms={"ur_arm": arm},
                           simulated={tool_namespace: tool} if tool else {})


def _relay(simulated: bool = True) -> SimpleNamespace:
    return SimpleNamespace(state=SimpleNamespace(simulated=simulated))


def test_everything_simulated_is_no_problem_also_with_a_bare_arm():
    """A simulated relay, bases, arms and tools; an arm without a tool has no tool to be real."""
    world = WorldState(mocap_relay=_relay(), robots={"a200-0804": _robot(),
                                                     "a200-0805": _robot(tool=None, tool_namespace="")})
    assert world.simulation_problem() == ""


def test_the_first_real_part_is_named():
    """No relay, a relay on Motive, a real base, arm or tool: each closes the gate, with which."""
    assert WorldState().simulation_problem() == "no mocap relay runs"
    assert WorldState(mocap_relay=_relay(False)).simulation_problem() == \
        "the mocap relay reads Motive, not a simulation"
    for robot, problem in ((_robot(base=None), "a200-0804's base is real"),
                           (_robot(arm=None), "a200-0804 ur_arm is real"),
                           (_robot(tool=None), "a200-0804 ur_arm's tool is real")):
        world = WorldState(mocap_relay=_relay(), robots={"a200-0806": _robot(), "a200-0804": robot})
        assert world.simulation_problem() == problem
