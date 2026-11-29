from collections.abc import Mapping
from dataclasses import dataclass, field

from robot_msgs import Msg
from robot_msgs._core import FrozenDict, set_field

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class ReadyResult(_Result, Msg):
    """Signed final angle errors and minimum stop clearance, by joint in radians."""

    joint_error_rad: Mapping[str, float] = field(default_factory=FrozenDict)
    min_stop_clearance_rad: Mapping[str, float] = field(default_factory=FrozenDict)

    def __post_init__(self) -> None:
        super().__post_init__()
        set_field(self, "joint_error_rad", FrozenDict(self.joint_error_rad))
        set_field(self, "min_stop_clearance_rad", FrozenDict(self.min_stop_clearance_rad))
