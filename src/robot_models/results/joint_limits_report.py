from collections.abc import Mapping
from dataclasses import dataclass, field

from robot_msgs import Msg
from robot_msgs._core import FrozenDict, set_field
from robot_msgs.trajectory import JointLimits

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class JointLimitsReport(_Result, Msg):
    """Measured joint bounds and any fitted effort-rate limits by joint."""

    limits: JointLimits | None = None
    max_effort_rate: Mapping[str, float] = field(default_factory=FrozenDict)

    def __post_init__(self) -> None:
        super().__post_init__()
        set_field(self, "max_effort_rate", FrozenDict(self.max_effort_rate))
