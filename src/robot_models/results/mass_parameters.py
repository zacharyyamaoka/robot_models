from collections.abc import Mapping
from dataclasses import dataclass, field

from robot_msgs import Msg
from robot_msgs._core import FrozenDict, set_field

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class MassParameters(_Result, Msg):
    """Fitted link masses in kilograms and the links still awaiting an estimate."""

    masses_kg: Mapping[str, float] = field(default_factory=FrozenDict)
    missing: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        super().__post_init__()
        set_field(self, "masses_kg", FrozenDict(self.masses_kg))
        set_field(self, "missing", tuple(self.missing))
