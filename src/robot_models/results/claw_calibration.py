from dataclasses import dataclass

from robot_msgs import Msg

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class ClawCalibration(_Result, Msg):
    """Measured claw pad offset in millimetres, with stop positions and range in radians."""

    pad_mm: float | None = None
    range: float | None = None
    closed_stop_rad: float | None = None
    open_stop_rad: float | None = None
