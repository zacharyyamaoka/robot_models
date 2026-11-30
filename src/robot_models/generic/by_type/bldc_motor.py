"""The generic BLDC motor: the integrated servo's motor alone, at its own shaft (24 V, 2.2 N·m peak, 200 rad/s).

The same sizing as the generic integrated servo, read on the rotor side of its 10:1 reducer.
"""

from __future__ import annotations

from robot_models import references as refs
from robot_models.generic.default import Default
from robot_models.generic.by_type import chosen, zero_wear

SIZE = "an 80 mm low-kv outrunner"

DEFAULTS = {
    "kt": chosen(0.1, SIZE, 0.001, 10.0),
    "rotor_inertia": chosen(6e-5, SIZE, 1e-8, 1.0),
    "peak_torque": chosen(2.2, "kt × max_phase_current", 0.001, 500.0),
    "rated_torque": chosen(0.78, "kt × rated_phase_current", 0.0005, 300.0),
    "max_output_speed": chosen(200.0, "kv × nominal_voltage", 1.0, 10000.0),
    "rated_speed": chosen(150.0, "three quarters of no-load speed", 0.5, 10000.0),
    "rated_power": chosen(117.0, "rated_torque × rated_speed", 0.1, 50000.0),
    "nominal_voltage": chosen(24.0, "a common low-voltage bus", 3.0, 600.0),
    "voltage_min": chosen(12.0, "half the nominal bus", 1.0, 600.0),
    "voltage_max": chosen(48.0, "twice the nominal bus", 3.0, 1000.0),
    "rated_phase_current": chosen(7.8, "a continuous current for this size", 0.01, 500.0),
    "max_phase_current": chosen(22.0, "a peak current for this size", 0.01, 1000.0),
    "kv": chosen(8.3, "200 rad/s over 24 V", 0.1, 1000.0),
    "back_emf_constant": chosen(0.12, "1 / kv", 0.001, 10.0),
    "pole_pairs": chosen(14, "a common outrunner pole count", 1, 50),
    "encoder_lines": chosen(4096, "a common resolution", 1, 2**24),
    "encoder_bits": chosen(14, "a common magnetic encoder resolution", 1, 32),
    "mass": chosen(0.35, SIZE, 0.005, 50.0),
    "torque_ripple": chosen(0.002, "0.1 % of peak torque", 0.0, 50.0, range_basis="physical",
                            range_why="an amplitude is never negative"),
    "outer_diameter": chosen(0.08, SIZE, 0.005, 1.0),
    "axial_length": chosen(0.03, SIZE, 0.005, 1.0),
    "flange_size": chosen(0.08, SIZE, 0.005, 1.0),
    "body_length": chosen(0.03, SIZE, 0.005, 1.0),
    "shaft_diameter": chosen(0.008, SIZE, 0.001, 0.1),
    "coulomb_friction": chosen(0.01, "bearing drag, under 1 % of peak", 0.0, 10.0, range_basis="physical",
                               range_why="friction is never negative"),
    "viscous_friction": chosen(2e-5, "bearing and eddy drag", 0.0, 1.0, range_basis="physical",
                               range_why="viscous friction is never negative"),
    "breakaway_torque": chosen(0.013, "a third above coulomb_friction", 0.0, 10.0, range_basis="physical",
                               range_why="friction is never negative"),
    "stribeck_velocity": chosen(0.5, "the rotor-side speed of the servo's 0.05 rad/s", 1e-4, 100.0,
                                reference=refs.ARMSTRONG_1994),
    "stribeck_exponent": Default(2.0, "chosen", "the Gaussian Stribeck shape", 0.5, 3.0, "typical",
                                 "the shapes friction surveys fit", reference=refs.ARMSTRONG_1994),
    "harmonics": chosen((), "no cogging harmonics: a smooth ideal motor; add (rotor_harmonic, amplitude, phase)"),
    "resistance_line_to_line": chosen(0.3, SIZE, 0.001, 100.0),
    "inductance_line_to_line": chosen(1e-4, SIZE, 1e-7, 1.0),
    "thermal_resistance": chosen(2.0, "winding to ambient", 0.01, 100.0),
    "thermal_time_constant": chosen(600.0, "ten minutes to settle", 1.0, 1e5),
    "friction_growth": zero_wear("N·m per hour"),
}
