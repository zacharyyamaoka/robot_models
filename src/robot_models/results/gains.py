from dataclasses import dataclass

from robot_msgs import Msg

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class Gains(_Result, Msg):
    """Output-referred rotary PID gains and the relay experiment's ultimate gain and period.

    Proportional and ultimate gains are in N·m/rad, derivative gain in
    N·m·s/rad, and integral gain in N·m/(rad·s)."""

    kp: float | None = None
    kd: float | None = None
    ki: float | None = None
    ultimate_gain: float | None = None
    ultimate_period_s: float | None = None
