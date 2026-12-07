"""Which plugin's ghosts show (`RecentUse`): the one used last, within its timeout; a playing preview keeps it."""

from __future__ import annotations

from husky_assembly_teleop.ui import ghost
from husky_assembly_teleop.ui.ghost import RecentUse


class Clock:
    """A settable `time.monotonic`."""

    def __init__(self):
        """Start at 100 s."""
        self.now = 100.0

    def __call__(self) -> float:
        """The time now."""
        return self.now


def test_playing_keeps_the_ghosts_past_the_timeout_but_never_takes_them_from_another(monkeypatch):
    """Kept while playing, a panel stays in use past its 20 s; once another is used, keeping changes nothing."""
    clock = Clock()
    monkeypatch.setattr(ghost.time, "monotonic", clock)
    panel, guide = RecentUse(20.0), RecentUse(20.0)
    panel.touch()
    for _ in range(30):
        clock.now += 1.0
        panel.keep()
    assert panel.active, "30 s of playing, still shown"
    clock.now += 21.0
    assert not panel.active, "stopped playing: the timeout counts from the last frame"
    panel.touch()
    guide.touch()
    panel.keep()
    assert guide.active and not panel.active
