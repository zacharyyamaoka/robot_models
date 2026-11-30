"""One parameter's generic default: its value, an optional reasonable range, and the basis of each (PEP 0006)."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass

from robot_models.ladder import Reference

# WHY three bases and no "datasheet" or "measured" (Zach, 2026-11-30: generic parts are "paramteric robot parts, where
# you can set the values often your self"): a generic value is a bound physics sets, a typical value a cited work
# reports, or a value chosen to be reasonable. A maker's or a measured value belongs to a catalogue part, never here.
BASES = {
    "physical": "a bound physics sets (an efficiency is at most 1, a ratio is positive)",
    "typical": "a typical value or range a cited work reports",
    "chosen": "chosen as a reasonable middle for a prototype; set it to what you want",
}


def numbers_in(value: object) -> tuple[float, ...]:
    """Every number inside a value: itself, or the leaves of a tuple, list or mapping (a pose, a per-joint table)."""
    if isinstance(value, bool):
        return ()
    if isinstance(value, (int, float)):
        return (float(value),)
    if isinstance(value, Mapping):
        return tuple(number for item in value.values() for number in numbers_in(item))
    if isinstance(value, (tuple, list)):
        return tuple(number for item in value for number in numbers_in(item))
    return ()


@dataclass(frozen=True)
class Default:
    """A generic part's value for one parameter, in the parameter's SI unit.

    `low` / `high` bound what a caller may set it to (each number inside a per-joint value, too); None on a side
    means unbounded there. The range has its own basis: an efficiency's 0.9 is chosen, its [0, 1] is physical.
    """

    value: object
    basis: str               # a BASES key: why this value
    why: str                 # one line
    low: float | None = None
    high: float | None = None
    range_basis: str = ""    # a BASES key: why this range ("" when there is no range)
    range_why: str = ""      # one line; "" reads as `why`
    reference: Reference | None = None

    def __post_init__(self) -> None:
        if self.basis not in BASES:
            raise ValueError(f"a generic default's basis is one of {', '.join(BASES)}, not {self.basis!r}: a maker's "
                             f"or a measured value is a catalogue part's, never a generic one")
        if not self.why.strip():
            raise ValueError("a generic default says why this value (why=...)")
        if self.has_range:
            if not self.range_basis:
                object.__setattr__(self, "range_basis", "chosen")
            if self.range_basis not in BASES:
                raise ValueError(f"a range's basis is one of {', '.join(BASES)}, not {self.range_basis!r}")
            if self.low is not None and self.high is not None and self.low > self.high:
                raise ValueError(f"range [{self.low}, {self.high}] is empty")
            if not self.contains(self.value):
                raise ValueError(f"the default {self.value!r} is outside its own range [{self.low}, {self.high}]")
        elif self.range_basis:
            raise ValueError("range_basis without low or high")
        if "typical" in (self.basis, self.range_basis) and self.reference is None:
            raise ValueError("a typical value or range cites the work it is typical by (reference=...)")
        if self.reference is not None and not isinstance(self.reference, Reference):
            raise TypeError(f"reference is a robot_models Reference, not {self.reference!r}")

    @property
    def has_range(self) -> bool:
        return self.low is not None or self.high is not None

    def contains(self, value: object) -> bool:
        """True when every number in `value` lies in [low, high] (always True without a range)."""
        return all((self.low is None or number >= self.low) and (self.high is None or number <= self.high)
                   for number in numbers_in(value))


__all__ = ["BASES", "Default", "numbers_in"]
