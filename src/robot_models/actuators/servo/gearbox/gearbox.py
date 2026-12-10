"""Gearbox: the parameters of a reducer sold on its own, in SI; `Gearbox.from_part(datasheet)` binds a part's
datasheet, assembled in robotparts (`robotparts.datasheet.Gearbox`, robotparts PEP 0012), into them.

Names are robotparts registry keys (key_specs["gearbox"] first); `max_axial_load` / `max_radial_load` are the
catalogue's names.
"""

from __future__ import annotations

from dataclasses import dataclass

from ....part_parameters import Field, PartParameters
from ....units import FORCE, FRACTION, INERTIA, LENGTH, MASS, RATIO, SMALL_ANGLE, TORQUE


@dataclass(frozen=True)
class Gearbox(PartParameters):
    """A reducer's parameters. Torques at its output."""

    gear_ratio: float | None = Field(RATIO, "Input turns per output turn, > 0.")
    rated_torque: float | None = Field(TORQUE, "Continuous torque at the output.")
    peak_torque: float | None = Field(TORQUE, "Peak torque at the output.")
    backlash: float | None = Field(SMALL_ANGLE, "Backlash at the output.")
    efficiency: float | None = Field(FRACTION, "Power out over power in, at the source's operating point.")
    gearbox_input_inertia: float | None = Field(INERTIA, "Inertia referred to the input shaft.")
    mass: float | None = Field(MASS, "Mass as sold.")
    outer_diameter: float | None = Field(LENGTH, "Largest diameter of a round housing.")
    axial_length: float | None = Field(LENGTH, "Overall length along the axis.")
    max_axial_load: float | None = Field(FORCE, "Largest axial load on the output (catalogue name).")
    max_radial_load: float | None = Field(FORCE, "Largest radial load on the output (catalogue name).")
