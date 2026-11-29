from dataclasses import dataclass

from robot_msgs import Msg

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class ThermalModel(_Result, Msg):
    """Thermal resistance, time constant, and fitted current-squared burst budget."""

    thermal_resistance_k_per_w: float | None = None
    thermal_time_constant_s: float | None = None
    burst_budget_a2s: float | None = None
