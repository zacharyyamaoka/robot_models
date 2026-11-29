from dataclasses import dataclass

from robot_msgs import Msg

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class ServoModel(_Result, Msg):
    """Output-referred rotary servo dynamics, friction, and gravity parameters."""

    armature_kg_m2: float | None = None
    damping_nm_s_per_rad: float | None = None
    frictionloss_nm: float | None = None
    gravity_nm: float | None = None
