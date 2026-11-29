from collections.abc import Mapping
from dataclasses import dataclass, field

from robot_msgs import Msg
from robot_msgs._core import FrozenDict, set_field

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class HoverResult(_Result, Msg):
    """Named hover gate verdicts and measured lateral and vertical errors in metres."""

    gates: Mapping[str, bool] = field(default_factory=FrozenDict)
    lateral_error_m: float | None = None
    vertical_error_m: float | None = None

    def __post_init__(self) -> None:
        super().__post_init__()
        set_field(self, "gates", FrozenDict(self.gates))
