from collections.abc import Mapping
from dataclasses import dataclass, field

from robot_msgs import Msg
from robot_msgs._core import FrozenDict, set_field

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class TurnResolution(_Result, Msg):
    """Signed whole rotor turns by joint, with unresolved joints named separately."""

    turns: Mapping[str, int] = field(default_factory=FrozenDict)
    ambiguous: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        super().__post_init__()
        set_field(self, "turns", FrozenDict(self.turns))
        set_field(self, "ambiguous", tuple(self.ambiguous))
