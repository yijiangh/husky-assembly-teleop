"""
The progress of a running plan, for one line on the page: its step, the time of its limit, and whether it is alive.

Every planner keeps a `PlanProgress` and the panels show its `html`, always one line high.
- A planner says where it is with `step` (restarts the clock, e.g. a new try) and `note` (a detail of the step).
- A sign of life is any such report, any line the planner prints (`hear_planner_line`), and every look at its stop
  flag when that flag is a `Pulse`: the planners look at it before each collision check.
- Without a sign of life for longer than `quiet` seconds the line turns amber and says for how long.

! The planner's worker thread writes and the main thread reads, without a lock: every write is one assignment.
"""

from __future__ import annotations

import math
import re
import threading
import time
from dataclasses import dataclass
from typing import Callable, Iterable

from ...ui.style import block, progress_line

#: The colour codes and the time and level tamp's logger puts before its lines.
_ANSI = re.compile(r"\x1b\[[0-9;]*m")
_LOG_HEAD = re.compile(r"^\[\d\d:\d\d:\d\d\.\d+\]\s+[A-Z]+\s+")
#: A try's line (`RouteSearch.note`), e.g. "B43_J_transfer: tamp.plan_constrained_dual_arm try 2/3: max_time 120 s".
_TRY = re.compile(r"\btry (\d+)/(\d+): (.*)")
_MAX_TIME = re.compile(r"^max_time (\d+(?:\.\d+)?) s")
#: tamp's lines after a held search found a path, and at the end of each of its search's runs.
_HELD = re.compile(r"\bheld plan: (.*)")
_FOUND = re.compile(r"^path of (\d+) rows found.*; final check of its rows")
_BIRRT = re.compile(r"\bbirrt attempt (\d+)/(\d+): no path found")
#: A line tamp's carry script tags, e.g. "[carry] vertical: the drive in takes 2 of 4 loading pose(s) asked".
_TAGGED = re.compile(r"^\[([a-z-]+)\]\s+(.*)")


class Pulse(threading.Event):
    """A stop flag that calls `alive` each time the planner looks at it: its sign of life."""

    def __init__(self, alive: Callable[[], None]):
        """A flag not set.

        Args:
            alive: Called on every `is_set`, on the thread that asks. Keep it cheap.
        """
        super().__init__()
        self._alive = alive

    def is_set(self) -> bool:
        """Whether the plan must stop; counts as a sign of life."""
        self._alive()
        return super().is_set()


@dataclass(frozen=True)
class _Step:
    """The step under way: its text, when it began, its time limit (seconds, None: none) and its quiet time."""

    text: str
    started: float
    budget: float | None
    quiet: float


class PlanProgress:
    """What one planner's running plan last reported, and when it last showed a sign of life.

    Attributes:
        planner: The planner's name for the operator, e.g. "base planner".
        quiet: Seconds without a sign of life after which the plan counts as stuck; `math.inf`: never.
    """

    def __init__(self, planner: str, quiet: float, clock: Callable[[], float] = time.monotonic):
        """Nothing runs yet.

        Args:
            planner: The planner's name for the operator.
            quiet: Seconds without a sign of life after which the plan counts as stuck; `math.inf`: never.
            clock: The time in seconds; a test passes its own.
        """
        self.planner, self.quiet, self._clock = planner, quiet, clock
        self._what = ""
        self._step: _Step | None = None
        self._note = ""
        self._alive_at = 0.0

    def begin(self, what: str, step: str = "", budget: float | None = None) -> None:
        """A plan starts.

        Args:
            what: What is planned, e.g. "plan B56_J_transfer".
            step: Its first step; "" until the planner says.
            budget: Seconds the plan may take; None: no limit known.
        """
        self._what = what
        self.step(step, budget)

    def step(self, text: str, budget: float | None = None, quiet: float | None = None) -> None:
        """A new step begins: the clock starts again and the step's note goes.

        Args:
            text: The step in the operator's words, e.g. "try 2 of 3".
            budget: Seconds the step may take; None: no limit known.
            quiet: The step's own quiet time, e.g. longer while models load; None: `self.quiet`.
        """
        now = self._clock()
        self._note, self._alive_at = "", now
        self._step = _Step(text, now, budget, self.quiet if quiet is None else quiet)

    def note(self, text: str) -> None:
        """A detail of the step under way, e.g. "final check of 387 rows"; replaces the one before."""
        self._note = text
        self.alive()

    def alive(self) -> None:
        """A sign of life."""
        self._alive_at = self._clock()

    def end(self) -> None:
        """The plan is over: nothing runs."""
        self._step = None

    @property
    def running(self) -> bool:
        """bool: Whether a plan runs."""
        return self._step is not None

    @property
    def step_text(self) -> str:
        """str: The step under way, or ""."""
        step = self._step
        return step.text if step is not None else ""

    @property
    def silent_for(self) -> float:
        """float: Seconds since the last sign of life; 0 when nothing runs."""
        return max(0.0, self._clock() - self._alive_at) if self.running else 0.0

    @property
    def stuck(self) -> bool:
        """bool: Whether the running plan gave no sign of life for longer than its step's quiet time."""
        step = self._step
        return step is not None and self.silent_for > step.quiet

    @property
    def fraction(self) -> float | None:
        """How much of the step's time limit is used, 0 to 1; None with no limit or nothing running."""
        step = self._step
        if step is None or not step.budget:
            return None
        return min(1.0, max(0.0, (self._clock() - step.started) / step.budget))

    @property
    def text(self) -> str:
        """str: The line, the time first so a narrow panel never cuts it; "" when nothing runs.

        E.g. "48 of 120 s · try 2 of 3 · final check of 387 rows · motion planner: plan B56_J_transfer", and after
        the time "no sign of life for 40 s" once stuck.
        """
        step, note = self._step, self._note
        if step is None:
            return ""
        seconds = f"{self._clock() - step.started:.0f}"
        took = f"{seconds} of {step.budget:.0f} s" if step.budget else f"{seconds} s"
        silent = f"no sign of life for {self.silent_for:.0f} s" if self.stuck else ""
        name = f"{self.planner}: {self._what}" if self._what else self.planner
        return " · ".join(part for part in (took, silent, step.text, note, name) if part)

    @property
    def progress_text(self) -> str:
        """str: The first of two lines, the time, the step and what is planned; "" when nothing runs.

        Example: "48 of 120 s · try 2 of 3 · motion planner: plan B56_J_transfer".
        """
        step = self._step
        if step is None:
            return ""
        seconds = f"{self._clock() - step.started:.0f}"
        took = f"{seconds} of {step.budget:.0f} s" if step.budget else f"{seconds} s"
        name = f"{self.planner}: {self._what}" if self._what else self.planner
        return " · ".join(part for part in (took, step.text, name) if part)

    @property
    def status_text(self) -> str:
        """str: The second of two lines, what the plan last reported; "" when nothing runs or nothing was reported.

        Example: "final check of 387 rows", after "no sign of life for 40 s" once stuck.
        """
        if self._step is None:
            return ""
        silent = f"no sign of life for {self.silent_for:.0f} s" if self.stuck else ""
        return " · ".join(part for part in (silent, self._note) if part)

    def html(self, indent: bool = True, two_lines: bool = False) -> str:
        """The line for a panel, as high whether a plan runs or not (`ui.style.progress_line`).

        Args:
            indent: Line it up with the panel's rows; False inside a `block`.
            two_lines: Progress on the first line and the last report on a second (`progress_text`, `status_text`);
                False: all in one (`text`), where only one line's room is reserved.
        """
        line = (progress_line(self.progress_text, self.fraction, self.stuck, self.status_text) if two_lines
                else progress_line(self.text, self.fraction, self.stuck))
        return block(line) if indent else line


def running_html(progresses: Iterable[PlanProgress]) -> str:
    """The two lines of the first of `progresses` whose plan runs; empty ones, as high, when none does."""
    running = next((progress for progress in progresses if progress.running), None)
    return running.html(two_lines=True) if running is not None else block(progress_line("", status=""))


def hear_planner_line(progress: PlanProgress, line: str) -> None:
    """Take one line a planner logged or printed into `progress`; every line is a sign of life.

    - A try's first line ("try 2/3: max_time 120 s, seed 9973") begins the step "try 2 of 3" with that time limit; its
      later lines are notes, cut at the first bracket or comma.
    - tamp's "held plan: ..." and "birrt attempt 3/5: no path found" lines, and the lines its carry script tags
      ("[carry] ...", "[drive-in] ..."), are notes.

    Args:
        progress: The running plan's progress.
        line: The line, with or without tamp's colour codes, time and level.
    """
    progress.alive()
    line = _LOG_HEAD.sub("", _ANSI.sub("", line).strip())
    if found := _TRY.search(line):
        step, rest = f"try {found[1]} of {found[2]}", found[3]
        limit = _MAX_TIME.match(rest)
        if limit or rest.startswith("roadmap") or progress.step_text != step:
            # * The roadmap has no time limit and prints rarely: it is never called stuck.
            progress.step(step, float(limit[1]) if limit else None, math.inf if rest.startswith("roadmap") else None)
        if not limit and not rest.startswith("roadmap"):
            progress.note(re.split(r" \(|[,;]", rest, maxsplit=1)[0])
    elif found := _HELD.search(line):
        rows = _FOUND.match(found[1])
        progress.note(f"final check of {rows[1]} rows" if rows else found[1])
    elif found := _BIRRT.search(line):
        progress.note(f"search {found[1]} of {found[2]} found no path")
    elif (found := _TAGGED.match(line)) and not found[1].startswith("ssik"):
        # * Cut at the first ";" or " <- ": what follows lists pairs or a folder, too long for one line.
        text = re.split(r"; | <- ", found[2], maxsplit=1)[0]
        progress.note(f"drive in: {text}" if found[1] == "drive-in" else text)
