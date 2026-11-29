from collections.abc import Mapping
from dataclasses import dataclass, field

from robot_msgs import Msg
from robot_msgs._core import FrozenDict, set_field

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class TrackingReport(_Result, Msg):
    """Trajectory tracking errors in radians, optionally for a speed-ladder rung."""

    rms_error_rad: float | None = None
    peak_error_rad: float | None = None
    joint_rms_error_rad: Mapping[str, float] = field(default_factory=FrozenDict)
    speed_scale: float | None = None

    def __post_init__(self) -> None:
        super().__post_init__()
        set_field(self, "joint_rms_error_rad", FrozenDict(self.joint_rms_error_rad))
