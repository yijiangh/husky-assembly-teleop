"""The progress line of a running plan: its steps from the planners' real log lines, its time, and when it is stuck."""

from __future__ import annotations

import math
import threading

import pytest

from husky_assembly_teleop.shared.planner.plan_progress import PlanProgress, Pulse, hear_planner_line, running_html
from husky_assembly_teleop.ui.style import BUSY

#: tamp's lines as the monitor's log has them (monitor_20261214_145049.log): colour codes, time and level first.
TAMP = "\x1b[2m[14:54:38.550]\x1b[0m \x1b[32mINFO    \x1b[0m "


class Clock:
    """A clock the test sets, seconds."""

    def __init__(self):
        """At zero."""
        self.now = 0.0

    def __call__(self) -> float:
        """The time."""
        return self.now


def running(quiet: float = 40.0) -> tuple[PlanProgress, Clock]:
    """The motion planner's progress with B43's transfer begun at 0 s, and its clock."""
    clock = Clock()
    progress = PlanProgress("motion planner", quiet, clock)
    progress.begin("plan B43_J_transfer")
    return progress, clock


def test_a_held_transfers_log_lines_become_its_try_and_steps():
    """A try's first line starts the try's clock with its time limit; tamp's stage lines are the step's notes."""
    progress, clock = running()
    assert progress.text == "0 s · motion planner: plan B43_J_transfer" and progress.fraction is None
    clock.now = 6.0
    hear_planner_line(progress, "B43_J_transfer: tamp.plan_constrained_dual_arm try 2/3: max_time 120 s, seed 9973")
    assert progress.text == "0 of 120 s · try 2 of 3 · motion planner: plan B43_J_transfer"
    notes = {
        "held plan: path of 423 rows found (seed_repaired); final check of its rows": "final check of 423 rows",
        "held plan: smoothing 423 rows": "smoothing 423 rows",
        "held plan: rounding the corners of 226 rows": "rounding the corners of 226 rows",
        "held plan: splitting the large joint steps of 226 rows": "splitting the large joint steps of 226 rows",
        "held plan: dense check between 384 rows, every 0.1 deg": "dense check between 384 rows, every 0.1 deg",
        "held plan: post check of 384 rows": "post check of 384 rows",
        "birrt attempt 3/5: no path found (tree_a=372, tree_b=407).": "search 3 of 5 found no path",
    }
    for seconds, (line, note) in enumerate(notes.items(), start=1):
        clock.now = 6.0 + 12.0 * seconds
        hear_planner_line(progress, TAMP + line)
        assert progress.text == (f"{12 * seconds} of 120 s · try 2 of 3 · {note} · "
                                 "motion planner: plan B43_J_transfer")
        assert progress.fraction == pytest.approx(seconds / 10.0)
    # * The try's own last line is a note, cut before its details; the next try starts the clock again.
    hear_planner_line(progress, "B43_J_transfer: tamp.plan_constrained_dual_arm try 2/3: no path in 142 s (tamp: "
                                "dense_check_failed, searched anew (saved carry not used: the repair found no way))")
    assert " · try 2 of 3 · no path in 142 s · " in progress.text
    hear_planner_line(progress, "B43_J_transfer: tamp.plan_constrained_dual_arm try 3/3: max_time 120 s, seed 19946")
    assert progress.text == "0 of 120 s · try 3 of 3 · motion planner: plan B43_J_transfer"
    hear_planner_line(progress, "B43_J_transfer: tamp.plan_constrained_dual_arm try 3/3: path of 384 waypoints in "
                                "67.4 s, the saved carry repaired at its rows 177 to 189 of 453; keeps 1 cm")
    assert " · try 3 of 3 · path of 384 waypoints in 67.4 s · " in progress.text


def test_lines_that_say_no_step_change_nothing_but_count_as_a_sign_of_life():
    """The lines of ssik, tamp's log file line and a stuck tree's numbers leave the step as it is."""
    progress, clock = running()
    hear_planner_line(progress, "B43_J_transfer: tamp.plan_constrained_dual_arm try 1/3: max_time 120 s, seed 0")
    for line in ("[ssik-inprocess] loaded right_ur_arm_ik from /x/ssik",
                 TAMP + "Log file: /x/husky_assembly_tamp/logs/dual_arm_task_space_rrt_core.log",
                 TAMP + "birrt: goal tree stuck at step 91, grown locally: {'walks': 81, 'nodes': 375}",
                 "argv[0]=", ""):
        clock.now += 30.0
        hear_planner_line(progress, line)
        assert progress.text == f"{clock.now:.0f} of 120 s · try 1 of 3 · motion planner: plan B43_J_transfer"
        assert not progress.stuck
    # * Over its time the bar is full and the line says by how much.
    assert progress.fraction == 1.0 and progress.text.startswith("150 of 120 s")


def test_the_carry_scripts_tagged_lines_are_its_steps():
    """Lines of m3cm_900s.log: the tag goes, a drive in is named; the roadmap's try has no time limit and no cue."""
    clock = Clock()
    progress = PlanProgress("carry planner", 120.0, clock)
    progress.begin("B56's carry", budget=600.0)
    lines = {
        "[carry] vertical: the drive in takes 2 of 4 loading pose(s) asked":
            "vertical: the drive in takes 2 of 4 loading pose(s) asked",
        "  [drive-in] a drive path exists": "drive in: a drive path exists",
        "[carry] back, listed: 0 of 104 loading posture(s) keep the margins; closer for: 104x joints/J21":
            "back, listed: 0 of 104 loading posture(s) keep the margins",
        "[plan] B21_J (cindy joints B21) <- /home/user/drive/process": "B21_J (cindy joints B21)",
        "[carry] back: no search connected: 6 search(es) in 50 s": "back: no search connected: 6 search(es) in 50 s",
        TAMP + "birrt attempt 1/1: no path found (tree_a=67, tree_b=425).": "search 1 of 1 found no path",
        "[plan] M1 OK: 674 waypoint(s) in 322.9 s": "M1 OK: 674 waypoint(s) in 322.9 s",
        "[save] the roadmap's carry -> /x/prm/carry.json": "the roadmap's carry -> /x/prm/carry.json",
    }
    for line, note in lines.items():
        clock.now += 50.0
        hear_planner_line(progress, line.strip())
        assert progress.text == f"{clock.now:.0f} of 600 s · {note} · carry planner: B56's carry"
    hear_planner_line(progress, "B20_J_transfer: tamp.plan_constrained_dual_arm/prm try 1/1: roadmap, no time limit")
    clock.now += 1000.0
    assert progress.text == "1000 s · try 1 of 1 · carry planner: B56's carry" and not progress.stuck


def test_a_plan_without_a_sign_of_life_is_stuck_and_says_for_how_long():
    """Past its quiet time the line says so in amber, as high as before; any sign of life takes the cue away."""
    progress, clock = running(quiet=40.0)
    progress.step("try 1 of 3", 120.0)
    clock.now = 40.0
    assert not progress.stuck and progress.silent_for == 40.0
    calm = progress.html()
    clock.now = 41.0
    assert progress.stuck
    assert progress.text == ("41 of 120 s · no sign of life for 41 s · try 1 of 3 · motion planner: "
                             "plan B43_J_transfer")
    assert BUSY in progress.html() and "⚠" in progress.html() and BUSY not in calm
    assert progress.html().count("<div") == calm.count("<div") and "height:17px" in calm
    progress.alive()
    assert not progress.stuck
    # * A step may bring its own quiet time; none at all for one that cannot report.
    progress.step("loading the robot's models", 60.0, quiet=math.inf)
    clock.now += 500.0
    assert not progress.stuck
    progress.end()
    assert not progress.running and not progress.stuck and progress.text == "" and progress.silent_for == 0.0


def test_every_look_at_the_stop_flag_is_a_sign_of_life():
    """A `Pulse` is a stop flag as any other, and tells the progress each time the planner asks it."""
    progress, clock = running(quiet=40.0)
    abort = Pulse(progress.alive)
    assert isinstance(abort, threading.Event)
    clock.now = 100.0
    assert progress.stuck
    assert not abort.is_set() and not progress.stuck
    abort.set()
    assert abort.is_set() and abort.wait(0.0)


def test_the_line_of_the_plan_that_runs_or_an_empty_one_as_high():
    """Of several planners the running one shows; none running leaves the line there, grey."""
    idle, busy = PlanProgress("arm planner", 15.0), running()[0]
    empty = running_html([idle])
    assert "no plan running" in empty and "width:0%" in empty
    assert running_html([idle, busy]) == busy.html(two_lines=True) != empty
    assert busy.html(two_lines=True).count("<div") == empty.count("<div") == busy.html().count("<div") + 1
    assert busy.html(indent=False) in busy.html() and "title=" not in busy.html()


def test_two_lines_keep_the_progress_apart_from_what_the_plan_last_reported():
    """First line: time, step and what is planned. Second: the last report, after the stuck notice."""
    progress, clock = running()
    hear_planner_line(progress, "B43_J_transfer: tamp.plan_constrained_dual_arm try 2/3: max_time 120 s, seed 9973")
    hear_planner_line(progress, TAMP + "held plan: smoothing 423 rows")
    clock.now += 48.0
    progress.alive()
    assert progress.progress_text == "48 of 120 s · try 2 of 3 · motion planner: plan B43_J_transfer"
    assert progress.status_text == "smoothing 423 rows"
    clock.now += 41.0
    assert progress.status_text == "no sign of life for 41 s · smoothing 423 rows"
    assert "smoothing 423 rows" not in progress.html(two_lines=True).split("progress-status")[0]
    progress.end()
    assert progress.progress_text == progress.status_text == ""
