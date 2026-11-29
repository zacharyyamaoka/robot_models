from dataclasses import dataclass

from robot_msgs import Msg

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class SleepResult(_Result, Msg):
    """Whether the arm reached sleep and braked, with observed release drift in radians."""

    asleep: bool = False
    braked: bool = False
    max_drift_rad: float | None = None
