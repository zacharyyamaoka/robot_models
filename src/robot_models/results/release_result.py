from dataclasses import dataclass

from robot_msgs import Msg

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class ReleaseResult(_Result, Msg):
    """Whether the claw was empty after release."""

    claw_empty: bool = False
