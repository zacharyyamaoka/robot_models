from collections.abc import Mapping
from dataclasses import dataclass, field

from robot_msgs import Msg
from robot_msgs._core import FrozenDict, set_field
from robot_msgs.geometry import PoseStamped

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class AsBuilt(_Result, Msg):
    """Fitted sticker poses by marker key and signed encoder offsets by joint."""

    sticker_poses: Mapping[str, PoseStamped] = field(default_factory=FrozenDict)
    joint_offsets_rad: Mapping[str, float] = field(default_factory=FrozenDict)

    def __post_init__(self) -> None:
        super().__post_init__()
        set_field(self, "sticker_poses", FrozenDict(self.sticker_poses))
        set_field(self, "joint_offsets_rad", FrozenDict(self.joint_offsets_rad))
