"""A generic part: one value per parameter of its type, each a default or set by the caller (PEP 0006)."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType

from robot_models.generic.default import Default

GENERIC_PREFIX = "generic/"


@dataclass(frozen=True, repr=False)
class GenericPart:
    """The ideal machine's part of one type: every value of its vocabulary, read by name.

        servo.peak_torque, servo["peak_torque"]     # the value, SI
        servo.with_values(peak_torque=50.0)          # a new part; this one is unchanged
        servo.as_values()                            # {name: robot_msgs Value}, each labelled generic
    """

    type: str
    values: Mapping[str, object]
    defaults: Mapping[str, Default]
    overridden: tuple[str, ...] = ()     # the names the caller set, in the order set
    outside_range: tuple[str, ...] = ()  # the overridden names the caller allowed outside their range
    units: Mapping[str, str] = field(default_factory=dict)

    def __post_init__(self) -> None:
        object.__setattr__(self, "values", MappingProxyType(dict(self.values)))
        object.__setattr__(self, "defaults", MappingProxyType(dict(self.defaults)))
        object.__setattr__(self, "units", MappingProxyType(dict(self.units)))
        object.__setattr__(self, "overridden", tuple(self.overridden))
        object.__setattr__(self, "outside_range", tuple(self.outside_range))

    # WHY "generic" on every part and in its id (PEP 0006, the label travels): a description, a twin or a datasheet
    # view built on it can always be told apart from one built on a catalogue part.
    @property
    def realness(self) -> str:
        return "generic"

    @property
    def part_id(self) -> str:
        return GENERIC_PREFIX + self.type

    def __getitem__(self, name: str) -> object:
        try:
            return self.values[name]
        except KeyError:
            raise KeyError(f"generic {self.type} has no parameter {name!r}") from None

    def __getattr__(self, name: str) -> object:
        values = self.__dict__.get("values")
        if values is not None and name in values:
            return values[name]
        raise AttributeError(f"GenericPart {self.__dict__.get('type', '?')!r} has no attribute {name!r}")

    def with_values(self, *, allow_outside: bool = False, **overrides: object) -> GenericPart:
        """A new generic part with these values set too (the same checks as `generic()`)."""
        from robot_models.generic import generic  # noqa: PLC0415  WHY: the one place the checks live

        merged = {name: self.values[name] for name in self.overridden}
        merged.update(overrides)
        allowed = allow_outside or bool(self.outside_range)
        return generic(self.type, allow_outside=allowed, **merged)

    def source(self, name: str) -> str:
        """Where a value comes from, in words: the label every Value built from this part carries."""
        default = self.defaults[name]
        if name in self.overridden:
            return f"generic {self.type}: set by the caller"
        return f"generic {self.type}: default ({default.basis}: {default.why})"

    def as_values(self) -> dict:
        """{name: robot_msgs Value} for every number and tuple value, each with basis CHOSEN, its range and its source.

        WHY CHOSEN and never DATASHEET (Zach, 2026-11-30: "paramteric robot parts, where you can set the values often
        your self"): a generic value is chosen by whoever builds the part, never a maker's number.
        """
        from robot_msgs.space import Basis, Value  # noqa: PLC0415  WHY lazy: the generic core is stdlib only

        found = {}
        for name, value in self.values.items():
            if isinstance(value, bool) or not isinstance(value, (int, float, tuple)):
                continue
            default = self.defaults[name]
            bounds = {}
            if isinstance(value, (int, float)) and name not in self.outside_range:
                bounds = {"low": default.low, "high": default.high}
            found[name] = Value(value, self.units.get(name, ""), basis=Basis.CHOSEN, source=self.source(name), **bounds)
        return found

    def __repr__(self) -> str:
        set_by_you = ", ".join(f"{name}={self.values[name]!r}" for name in self.overridden)
        tail = f", set by you: {set_by_you}" if set_by_you else ", all defaults"
        return f"GenericPart({self.type}: {len(self.values)} values{tail})"


__all__ = ["GENERIC_PREFIX", "GenericPart"]
