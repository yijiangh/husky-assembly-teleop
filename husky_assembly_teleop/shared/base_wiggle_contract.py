"""
What the base wiggle plugin offers others: whether a robot's newest wiggle holds for its arms now (`Holding`).

Users name it in `uses` (or `requires`) and type it: `wiggles: BaseWiggleContract = ctx.require("base_wiggle")`.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Protocol

from .base_wiggle.store import Holding

if TYPE_CHECKING:
    from ..plugin_api.context import PluginContext


class BaseWiggleContract(Protocol):
    """What `ctx.require("base_wiggle")` offers."""

    def holding(self, ctx: PluginContext, serial: str) -> Holding:
        """Whether robot `serial`'s newest wiggle holds now, for its arms as they are (`store.holding`)."""
