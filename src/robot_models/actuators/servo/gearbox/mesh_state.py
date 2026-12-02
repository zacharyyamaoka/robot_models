"""MeshState: one joint's gear mesh as the backlash model believes it is, carried from one tick to the next."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class MeshState:
    """What the backlash model remembers about one joint between ticks.

    ``commanded_twist_rad``: motor minus link that the compensator commands right now (ramped toward its target, so it
    never jumps by a whole gap in one tick). ``estimated_link_rad``: the link angle the estimator reported last, or
    None before the first read (then a link inside the gap is taken to sit at the gap's centre).
    """

    commanded_twist_rad: float = 0.0
    estimated_link_rad: float | None = None
