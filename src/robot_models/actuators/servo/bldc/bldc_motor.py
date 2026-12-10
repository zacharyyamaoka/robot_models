"""BldcMotor: the parameters of a bare brushless motor (a PMSM / BLDC with its own encoder, no reducer), in SI.

The fields are rung 1 of the type's model ladder, "the datasheet: the stated values, nothing fitted" (robotparts
registry `model_rungs.actuator`); the fitted rungs above it move here from sim2real's type cards (the layering
decision's step 7), not in this file. `BldcMotor.from_part(datasheet)` binds a part's datasheet, assembled in
robotparts (`robotparts.datasheet.BldcMotor`, robotparts PEP 0012), into them.

Names are robotparts registry keys; the ones marked `catalogue name` are not registry keys yet but are the names the
catalogue already uses (PEP 0003 §3). Torques and speeds are at the part's output, which on a bare motor is its shaft.
"""

from __future__ import annotations

from dataclasses import dataclass

from ....part_parameters import Field, PartParameters
from ....units import (
    BACK_EMF_CONSTANT,
    COUNT,
    CURRENT,
    DAMPING,
    INDUCTANCE,
    INERTIA,
    LENGTH,
    MASS,
    POWER,
    RESISTANCE,
    SPEED,
    TORQUE,
    TORQUE_CONSTANT,
    VELOCITY_CONSTANT,
    VOLTAGE,
)


@dataclass(frozen=True)
class BldcMotor(PartParameters):
    """A bare brushless motor's parameters. One SI number per field, or None when the part's datasheet states none."""

    # --- performance ---
    peak_torque: float | None = Field(TORQUE, "Peak (stall, max) torque at the output.")
    rated_torque: float | None = Field(TORQUE, "Continuous (rated) torque at the output.")
    max_output_speed: float | None = Field(SPEED, "No-load (maximum) speed at the output.")
    rated_speed: float | None = Field(SPEED, "Speed at rated torque, at the output.")
    rated_power: float | None = Field(POWER, "Continuous MECHANICAL output power, rated torque × rated speed; an "
                                      "electrical input power is not this.")

    # --- electrical ---
    nominal_voltage: float | None = Field(VOLTAGE, "Nominal supply voltage.")
    voltage_min: float | None = Field(VOLTAGE, "Lowest supply voltage the part is rated for.")
    voltage_max: float | None = Field(VOLTAGE, "Highest supply voltage the part is rated for.")
    rated_phase_current: float | None = Field(CURRENT, "Continuous phase current at rated torque (catalogue name).")
    max_phase_current: float | None = Field(CURRENT, "Peak phase current, at peak torque (catalogue name).")
    kv: float | None = Field(VELOCITY_CONSTANT, "Velocity constant: no-load ROTOR speed per volt (line-to-line peak "
                             "back-EMF). A geared part's source may state it at the output: say at='output'.")
    kt: float | None = Field(TORQUE_CONSTANT, "Torque constant: ROTOR torque per ampere of phase-current amplitude. "
                             "A geared part's source may state it at the output: say at='output'.")
    back_emf_constant: float | None = Field(BACK_EMF_CONSTANT, "Line-to-line back-EMF per speed (catalogue name).")
    resistance_line_to_line: float | None = Field(RESISTANCE, "Winding resistance between two leads (line to line); "
                                                  "a page's 'phase to phase' is this.")
    inductance_line_to_line: float | None = Field(INDUCTANCE, "Winding inductance between two leads (line to line).")
    pole_pairs: int | None = Field(COUNT, "Magnetic pole pairs.", kind="integer")
    encoder_lines: int | None = Field(COUNT, "Encoder lines (pulses) per rotor turn (catalogue name).", kind="integer")
    encoder_bits: int | None = Field(COUNT, "Encoder resolution in bits per rotor turn (catalogue name).", kind="integer")

    # --- mechanical ---
    mass: float | None = Field(MASS, "Mass as sold, without optional accessories.")
    rotor_inertia: float | None = Field(INERTIA, "The rotor's moment of inertia on the INPUT (rotor) side. Read as "
                                        "output-side it is off by gear_ratio²; a source stating the reflected value "
                                        "says at='output'.")
    coulomb_friction: float | None = Field(TORQUE, "Coulomb friction torque at the output.")
    viscous_friction: float | None = Field(DAMPING, "Viscous friction coefficient at the output.")
    torque_ripple: float | None = Field(TORQUE, "Amplitude of a rotor-periodic torque harmonic at the output (cogging); "
                                        "the note says which harmonic.")
    outer_diameter: float | None = Field(LENGTH, "Largest diameter of a round housing.")
    axial_length: float | None = Field(LENGTH, "Overall length of a round housing along its axis.")
    flange_size: float | None = Field(LENGTH, "Square flange edge (catalogue name).")
    body_length: float | None = Field(LENGTH, "Body length behind the flange, without the shaft (catalogue name).")
    shaft_diameter: float | None = Field(LENGTH, "Output shaft diameter (catalogue name).")
