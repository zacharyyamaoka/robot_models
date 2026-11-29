from collections.abc import Mapping
from dataclasses import dataclass, field

from robot_msgs import Msg
from robot_msgs._core import FrozenDict, set_field

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class KinematicCalibration(_Result, Msg):
    """Named fitted parameters in SI and held-out tool-position RMS error in metres."""

    routine: str = ""
    parameters: Mapping[str, float] = field(default_factory=FrozenDict)
    held_out_rms_m: float | None = None

    def __post_init__(self) -> None:
        super().__post_init__()
        set_field(self, "parameters", FrozenDict(self.parameters))
