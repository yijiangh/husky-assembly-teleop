"""
A plan, and the generic contract every planner plugin offers: request a plan, cancel, clear, commit, read the latest.

A plan goes planning -> ready -> stale or sent, or planning -> failed or cancelled; every change replaces it.
Each planner's own contract file in `shared/` fixes the request type, e.g. `arm_planner_contract.ArmPlannerContract`.
"""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, Collection, Generic, Protocol, TypeVar, runtime_checkable

from .timed_path import TimedPath

if TYPE_CHECKING:
    from .plan_progress import PlanProgress
    from ...world.collision_hit import CollisionHit

#: Every plan state.
STATES = ("planning", "ready", "stale", "sent", "failed", "cancelled")


class PlanRequest(Protocol):
    """What every planner's request has; each planner defines its own frozen request type in its contract file."""

    @property
    def serial(self) -> str:
        """str: The robot to plan for."""


R = TypeVar("R", bound=PlanRequest)


@dataclass(frozen=True)
class Plan(Generic[R]):
    """One plan as it stands; replaced, never edited, on every change.

    Attributes:
        id: Unique per planner, counting from 1; `commit` takes it.
        request: What was asked.
        state: One of STATES.
        path: The path once found, else None.
        message: What happens or happened: progress, what was found, why it failed or went stale.
        warning: Whether `message` is a warning, e.g. planned from a guessed robot pose.
        hit: What collides, when it failed because the start or goal does, or what blocked the way.
        closest: A failed plan's way to where its search got closest (`PlanResult.closest`), to draw; else None.
    """

    id: int
    request: R
    state: str
    path: TimedPath | None = None
    message: str = ""
    warning: bool = False
    hit: CollisionHit | None = None
    closest: Any = None


@runtime_checkable
class PlannerContract(Protocol[R]):
    """What a planner plugin offers others: request, cancel, clear and commit plans, and read the latest one."""

    @property
    def plan(self) -> Plan[R] | None:
        """Plan | None: The latest plan, replaced on every change; None before the first request or after `clear`."""

    @property
    def progress(self) -> PlanProgress:
        """PlanProgress: The running search's step, time of its limit and sign of life; show its `html`."""

    def request_plan(self, request: R) -> asyncio.Future[Plan[R]]:
        """Plan for `request`, ending a search in progress; resolves once the plan is ready, failed or cancelled."""

    def cancel(self) -> None:
        """End a search in progress; its plan becomes "cancelled". Nothing else changes."""

    def clear(self) -> None:
        """End a search in progress and forget the plan. ! A sent plan's motion goes on: `cancel_commit` stops it."""

    def commit(self, plan_id: int, unknown_robots: Collection[str] = (),
               clearance: bool = True) -> asyncio.Future[tuple[bool, str]]:
        """Send plan `plan_id` to the robot if it is still the latest and ready; resolves with (sent, message).

        Not sent, the message says only why (e.g. "the plan was sent already"); the caller says it was not sent.

        `unknown_robots`: ids of robots the operator lets be unknown during the motion; any other robot not measured
        soft stops it. The plan's own robot among them: the base planner checks its unknown arms where last seen.
        `clearance`: the motion runs under the planner's clearance, refused if the robot starts too close; False
        (Clearance unticked): nothing soft stops it.
        """

    def stop_distance(self, plan: Plan[R] | None) -> float:
        """The clearance a commit of `plan` keeps from everything but `pair_stops`, metres (`MoveKind.stop_for`).

        Its kind's, or half what the plan keeps when that is less than usual; the usual one for None.
        """

    def pair_stops(self, plan: Plan[R] | None) -> dict[frozenset[str], float]:
        """The parts `plan` keeps closer than the rest, with their own smaller clearance, metres; for `ctx.clearance`.

        By `ClosePart.ids`: two ids for a pair, one for that object against anything of the robot. Empty for None.
        """

    def close_note(self, plan: Plan[R] | None) -> str:
        """Why the clearance of `plan`, or of some parts, is below the usual one (`MoveKind.close_note`), or ""."""

    def cancel_commit(self, serial: str | None = None) -> bool:
        """Stop every motion a commit started that still runs (the planner's `execute` stops the robot); main thread.

        `serial`: only that robot's motion; None for every robot's.

        Returns:
            bool: Whether one was running.
        """
