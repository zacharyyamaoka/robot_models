from dataclasses import dataclass
from typing import Literal

from robot_msgs import Msg

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class SignVerdict(_Result, Msg):
    """The joint frame sign and whether the camera and torque checks agreed."""

    joint: str = ""
    sign: Literal[-1, 1] | None = None
    verdict: Literal["agree", "disagree", "unobserved"] = "unobserved"
