from dataclasses import dataclass

from robot_msgs import Msg

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class PayloadMass(_Result, Msg):
    """The mass of the held payload in kilograms."""

    mass_kg: float | None = None
