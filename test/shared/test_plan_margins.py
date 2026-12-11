"""PlanMargins: which margin a pair keeps, the smallest, and the texts, without a planning world."""

from __future__ import annotations

import pytest

from husky_assembly_teleop.shared.planner.plan_margins import (
    ARM_PLAN_MARGINS, OWN_ARM_MARGIN, RESOLUTION, Clamp, MarginRule, PlanMargins, on_own_arm)
from husky_assembly_teleop.world.clearance import FLOOR_PLAN_DISTANCE, PLAN_DISTANCE

FLOOR, BOX, LINK = "obstacles/floor", "t/box", "robots/0804/ur_arm_wrist_1_link"
WALL = "obstacles/boxes/border_x_min"


def test_a_pair_keeps_its_rule_else_the_default():
    """The floor rule gives any pair with the floor 5 cm, whichever side it is on; other pairs keep 1 cm."""
    assert ARM_PLAN_MARGINS.usual(LINK, FLOOR) == ARM_PLAN_MARGINS.usual(FLOOR, LINK) == 0.05
    assert ARM_PLAN_MARGINS.usual(LINK, BOX) == 0.01


@pytest.mark.safety
def test_a_tool_keeps_its_own_margin_from_the_links_of_its_arm_and_no_clearance_follows_it():
    """Told by the scene's tools (`tool_arms`): the tool against its arm's links only; the smallest stays 1 cm."""
    arms = {"tools/a200-0804/ur_arm": "robots/0804/ur_arm_"}
    tool, other = "tools/a200-0804/ur_arm", "robots/0804/base_link"
    assert ARM_PLAN_MARGINS.own_arm == OWN_ARM_MARGIN == 0.0005
    assert ARM_PLAN_MARGINS.usual(tool, LINK, arms) == ARM_PLAN_MARGINS.usual(LINK, tool, arms) == OWN_ARM_MARGIN
    assert ARM_PLAN_MARGINS.usual(tool, other, arms) == ARM_PLAN_MARGINS.usual(tool, BOX, arms) == 0.01
    assert ARM_PLAN_MARGINS.usual(tool, FLOOR, arms) == 0.05 and ARM_PLAN_MARGINS.usual(tool, LINK) == 0.01
    assert on_own_arm(arms, LINK, tool) and not on_own_arm(arms, LINK, other) and not on_own_arm({}, tool, LINK)
    assert ARM_PLAN_MARGINS.unclamped == ARM_PLAN_MARGINS.smallest == 0.01
    assert ARM_PLAN_MARGINS.describe() == "1 cm, 5 cm from the floor"


@pytest.mark.safety
def test_tamps_copies_of_the_numbers_are_these():
    """The margins and the clamp's rounding tamp plans carries ahead with are its own copy: they must be the same."""
    tamp = pytest.importorskip("husky_assembly_tamp.motion_planner.plan_margins")
    assert (tamp.PLAN_MARGIN, tamp.FLOOR_MARGIN) == (PLAN_DISTANCE, FLOOR_PLAN_DISTANCE)
    assert (tamp.OWN_ARM_MARGIN, tamp.RESOLUTION) == (OWN_ARM_MARGIN, RESOLUTION)
    assert (ARM_PLAN_MARGINS.default, ARM_PLAN_MARGINS.rules[0].margin) == (PLAN_DISTANCE, FLOOR_PLAN_DISTANCE)
    # One rule for a tool and its own arm there too: no link of it keeps another margin.
    assert not hasattr(tamp, "WRIST_1_MARGIN")


def test_a_third_margin_is_one_more_rule_and_the_first_matching_wins():
    """Another rule needs nothing else: its pairs, the smallest and the texts follow; the first matching rule wins."""
    walls = MarginRule("the walls", lambda part: "/border_" in part, 0.03)
    margins = PlanMargins(0.01, (*ARM_PLAN_MARGINS.rules, walls))
    assert margins.usual(LINK, WALL) == 0.03 and margins.usual(WALL, FLOOR) == 0.05
    assert margins.describe() == "1 cm, 5 cm from the floor, 3 cm from the walls"
    tight = PlanMargins(0.01, (MarginRule("the walls", lambda part: "/border_" in part, 0.004),))
    assert tight.smallest == tight.unclamped == 0.004, "a rule below the default sets every pair's clearance too"


def test_the_smallest_margin_is_the_least_clamp_or_the_default():
    """A floor clamped to 3 cm leaves the smallest at 1 cm; a box clamped to 3 mm takes it below."""
    floor = Clamp(LINK, FLOOR, 0.03, 0.05)
    assert PlanMargins(0.01, ARM_PLAN_MARGINS.rules, (floor,)).smallest == 0.01
    box = Clamp(LINK, BOX, 0.003, 0.01)
    assert PlanMargins(0.01, ARM_PLAN_MARGINS.rules, (box, floor)).smallest == 0.003


def test_the_note_names_the_closest_clamp_against_its_own_usual_margin():
    """Floor at 3 cm and a box at 3 mm: the box first, against its 1 cm; the rest as usual, the floor counted."""
    clamps = (Clamp(LINK, BOX, 0.003, 0.01), Clamp(LINK, FLOOR, 0.03, 0.05))
    margins = PlanMargins(0.01, ARM_PLAN_MARGINS.rules, clamps)
    assert margins.note() == ("keeps only 0.3 cm between ur_arm_wrist_1_link and t/box (and 1 more pair): the start "
                              "or target is that close (usual 1 cm); elsewhere 1 cm, 5 cm from the floor")
    floor_only = PlanMargins(0.01, ARM_PLAN_MARGINS.rules, (Clamp(LINK, FLOOR, 0.03, 0.05),))
    assert floor_only.note().startswith("keeps only 3 cm between ur_arm_wrist_1_link and the floor")
    touching = PlanMargins(0.01, (), (Clamp(LINK, BOX, 0.0, 0.01),))
    assert touching.note() == ("only free of contact between ur_arm_wrist_1_link and t/box: the start or target "
                               "touches (usual 1 cm); elsewhere 1 cm")
    assert PlanMargins(0.01).note() == "keeps 1 cm"


def test_only_clamps_are_parts_kept_closer_and_the_rest_keeps_the_unclamped_margin():
    """A box clamped to 3 mm and the floor to 3 cm are the close parts, in words; everything else keeps 1 cm."""
    clamps = (Clamp(LINK, BOX, 0.003, 0.01), Clamp(LINK, FLOOR, 0.03, 0.05))
    margins = PlanMargins(0.01, ARM_PLAN_MARGINS.rules, clamps)
    assert margins.unclamped == 0.01 and margins.smallest == 0.003
    assert [(part.ids, part.kept, part.words) for part in margins.close_parts()] == [
        (frozenset((LINK, BOX)), 0.003, "ur_arm_wrist_1_link and t/box"),
        (frozenset((LINK, FLOOR)), 0.03, "ur_arm_wrist_1_link and the floor")]
