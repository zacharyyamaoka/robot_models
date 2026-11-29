from dataclasses import dataclass

from robot_msgs import Msg

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class Breakaway(_Result, Msg):
    """Breakaway effort magnitudes in both directions and the signed gravity offset."""

    positive_nm: float | None = None
    negative_nm: float | None = None
    gravity_offset_nm: float | None = None
