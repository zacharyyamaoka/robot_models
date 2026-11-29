from dataclasses import dataclass

from robot_msgs import Msg

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class LatencyModel(_Result, Msg):
    """Identified delay from the host command to actuation, in seconds."""

    delay_s: float | None = None
