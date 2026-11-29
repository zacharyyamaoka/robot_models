from dataclasses import dataclass

from robot_msgs import Msg

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class GraspResult(_Result, Msg):
    """The jaw's held-item verdict, measured gap in millimetres and slip verdict."""

    held: bool = False
    gap_mm: float | None = None
    slip: bool = False
