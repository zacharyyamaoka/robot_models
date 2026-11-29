from dataclasses import dataclass

from robot_msgs import Msg
from robot_msgs.geometry import PoseStamped

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class CameraPose(_Result, Msg):
    """Camera pose in its reference frame, capture time, and held-out pixel RMS error."""

    pose: PoseStamped | None = None
    held_out_rms_px: float | None = None
