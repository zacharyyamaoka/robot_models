"""IntegratedServo: the parameters of a motor, a reducer and a driver sold as one SKU, in SI.

Every BldcMotor field, plus the reducer's. Torques and speeds are at the OUTPUT, after the reducer; Kv, Kt and rotor
inertia stay on the rotor (registry definitions). A source that states them after the reducer (`at="output"`) is
carried back through gear_ratio when robotparts assembles the part's free-form datasheet (robotparts PEP 0012, revised
2026-12-10: by the quantity's unit, no model type); `IntegratedServo.from_part(datasheet)` binds that datasheet into
these fields.

The servo's models are the ModelFamily `robot_models.IntegratedServo` (PEP 0004 amendment 2); its M1 rung reads this
class's fields.
"""

from __future__ import annotations

from dataclasses import dataclass

from ...part_parameters import Field
from ...units import FORCE, FRACTION, INERTIA, RATIO, SMALL_ANGLE
from .bldc.bldc_motor import BldcMotor


@dataclass(frozen=True)
class IntegratedServo(BldcMotor):
    """An integrated servo's parameters: the motor's fields and the reducer's."""

    gear_ratio: float | None = Field(RATIO, "Rotor turns per output turn, > 0: 10 for a 10:1 reducer.", positive=True)
    backlash: float | None = Field(SMALL_ANGLE, "Backlash at the output.")
    efficiency: float | None = Field(FRACTION, "Reducer efficiency, power out over power in, at the source's "
                                     "operating point.", positive=True)
    gearbox_input_inertia: float | None = Field(INERTIA, "The reducer's inertia referred to its input shaft.",
                                                positive=True)
    output_inertia: float | None = Field(INERTIA, "The part's own inertia about its axis, referred to the output "
                                         "(MuJoCo's armature).", positive=True)
    max_axial_load: float | None = Field(FORCE, "Largest axial load on the output (catalogue name).", positive=True)
    max_radial_load: float | None = Field(FORCE, "Largest radial load on the output (catalogue name).", positive=True)
