"""One module per part type, named by the type id, each holding `DEFAULTS = {parameter: Default(...)}` (PEP 0006).

Every value here is generic: chosen as a reasonable middle for a prototype, a bound physics sets, or a typical value a
cited work reports. None is a maker's number or a value measured on one unit; a part like that is a catalogue part.
"""

from __future__ import annotations

from robot_models.generic.default import Default
from robot_models.ladder import Reference


def chosen(value: object, why: str, low: float | None = None, high: float | None = None, *,
           range_basis: str = "chosen", range_why: str = "", reference: Reference | None = None) -> Default:
    """A value chosen as a reasonable middle; its range (when given) is chosen too unless `range_basis` says not."""
    has_range = low is not None or high is not None
    return Default(value, "chosen", why, low, high, range_basis if has_range else "", range_why, reference)


def zero_wear(unit_word: str) -> Default:
    """A wear rate of 0: the generic part does not wear unless you say it does."""
    return chosen(0.0, f"no wear unless you set it ({unit_word})", 0.0, None, range_basis="physical",
                  range_why="a wear rate here only grows the parameter")


IDENTITY_POSE = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))  # ((x, y, z) m, (roll, pitch, yaw) rad)
