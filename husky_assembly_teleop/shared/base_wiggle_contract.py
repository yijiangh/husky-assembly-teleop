"""
What the base wiggle plugin offers others: whether a robot's newest wiggle holds, and a wiggle run for them.

`holding` says whether the newest wiggle holds for the arms now (`Holding`); `wiggle` runs one, stored as the panel's.

Users name it in `uses` (or `requires`) and type it: `wiggles: BaseWiggleContract = ctx.require("base_wiggle")`.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Collection, Protocol

from .base_wiggle.store import Holding

if TYPE_CHECKING:
    from ..plugin_api.context import PluginContext
    from .base_wiggle.run import WiggleRun


class BaseWiggleContract(Protocol):
    """What `ctx.require("base_wiggle")` offers."""

    def holding(self, ctx: PluginContext, serial: str) -> Holding:
        """Whether robot `serial`'s newest wiggle holds now, for its arms as they are (`store.holding`)."""

    async def wiggle(self, ctx: PluginContext, serial: str, unknown_robots: Collection[str] = ()) -> WiggleRun:
        """Check the turn where the robot stands, run the default wiggle and store it, as the panel's Start does.

        ! Only inside a task of the caller, with its `ctx` (`run_wiggle`); nothing else may lease the robot.

        Args:
            ctx: The calling plugin's context.
            serial: The robot.
            unknown_robots: Other robots that may be unknown, by id.

        Returns:
            WiggleRun: How it went: `outcome` starts with "done" when it measured, "not sent: ..." when the turn was
                not clear.
        """
