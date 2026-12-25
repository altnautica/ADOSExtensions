"""Height above ground, as the agent's pilot measures it.

The pilot flies the follow's goals against its own height above ground: the
downward rangefinder while it reads, the ground level the last reading gave
through a dropout, and the EKF height above the take-off point only when no
reading was ever valid this flight. It publishes that height with every state
frame (``flight.height``), and the follow builds its goals and its range on
the same number: a second estimate of its own would put a goal metres off
wherever the ground is not level with the take-off point.
"""

from __future__ import annotations

import math
from typing import Any

from follow_me.freshness import FreshnessGate

# Bus topic carrying the pilot's height above ground, lease or not.
HEIGHT_TOPIC = "flight.height"

# ``agl_source``: read by the rangefinder now, held through a dropout, or
# the EKF height above the take-off point.
AGL_RANGEFINDER = "rangefinder"
AGL_HELD = "held"
AGL_EKF = "ekf"
_AGL_SOURCES = frozenset({AGL_RANGEFINDER, AGL_HELD, AGL_EKF})

# The pilot publishes at 10 Hz; five missed frames make the height unknown.
_HEIGHT_MAX_AGE_S = 0.5


class PilotHeight:
    """The pilot's latest height above ground."""

    __slots__ = ("_agl", "report")

    def __init__(self, max_age_s: float = _HEIGHT_MAX_AGE_S) -> None:
        self._agl: tuple[float, str] | None = None
        self.report = FreshnessGate(max_age_s)

    def on_height(self, payload: dict[str, Any], now: float) -> None:
        """One ``flight.height`` report. A null or unreadable height, or one
        from a source this plugin does not know, is an unknown height."""
        self.report.mark(now)
        self._agl = None
        value, source = payload.get("agl_m"), payload.get("agl_source")
        if source not in _AGL_SOURCES:
            return
        try:
            agl = float(value)  # type: ignore[arg-type]
        except (TypeError, ValueError):
            return
        if math.isfinite(agl):
            self._agl = (agl, source)

    def at(self, now: float) -> tuple[float, str] | None:
        """The height and its source, or ``None`` while it is unknown."""
        return self._agl if self.report.is_fresh(now) else None


__all__ = [
    "AGL_EKF",
    "AGL_HELD",
    "AGL_RANGEFINDER",
    "HEIGHT_TOPIC",
    "PilotHeight",
]
