"""A rung's values for one part, topped up from its type's generic part where the part states none (PEP 0006)."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType


@dataclass(frozen=True)
class Filled:
    """What `fill()` returns: every value the rung reads, and which of them are the part's and which are generic.

    - `stated`: the names the part itself gave; `generic`: the names its type's generic part filled.
    - `reached`: the highest rung on `rung`'s fallback chain the stated values alone run (the ladder's own fallback);
      "" when they do not even reach the root.
    - `realness`: "generic" (nothing stated), "catalogue" / "calibrated" (nothing generic), or the two joined.
    """

    type: str
    rung: str
    values: Mapping[str, object]
    stated: tuple[str, ...]
    generic: tuple[str, ...]
    reached: str
    part: str                # the part's id; generic/<type> when there is none
    part_realness: str = "catalogue"  # what the stated values are: "catalogue" or "calibrated"

    def __post_init__(self) -> None:
        object.__setattr__(self, "values", MappingProxyType(dict(self.values)))

    @property
    def realness(self) -> str:
        if not self.stated:
            return "generic"
        if not self.generic:
            return self.part_realness
        return f"{self.part_realness} + generic"

    def __repr__(self) -> str:
        return (f"Filled({self.type} {self.rung} for {self.part}: {len(self.stated)} stated, "
                f"{len(self.generic)} generic, stated alone reach {self.reached or 'no rung'})")


__all__ = ["Filled"]
