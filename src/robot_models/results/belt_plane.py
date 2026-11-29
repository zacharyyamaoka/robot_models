from dataclasses import dataclass

from robot_msgs import Msg
from robot_msgs.shape import Plane

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class BeltPlane(_Result, Msg):
    """The fitted plane in the named frame and the RMS probe residual in metres."""

    plane: Plane | None = None
    frame_id: str = ""
    residual_rms_m: float | None = None
