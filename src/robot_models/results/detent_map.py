from dataclasses import dataclass

from robot_msgs import Msg

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class DetentMap(_Result, Msg):
    """A periodic detent torque fit on one joint.

    At `phase_rad` in the joint frame the model reaches its positive peak.
    The `cycles_per_rev` refer to a revolution in that same frame."""

    joint: str = ""
    cycles_per_rev: int | None = None
    phase_rad: float | None = None
    amplitude_nm: float | None = None
