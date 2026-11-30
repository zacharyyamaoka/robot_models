"""The generic integrated servo: a mid-size joint in one housing, 24 V, a 10:1 reducer, 20 N·m peak at the output.

The values hang together as one sizing: rotor torque = output torque / (gear_ratio · efficiency); phase current =
rotor torque / kt; rotor speed = output speed · gear_ratio; kv = rotor no-load speed / nominal_voltage; output_inertia
= (rotor_inertia + gearbox_input_inertia) · gear_ratio². Set the few you care about; the rest stay reasonable.
"""

from __future__ import annotations

from robot_models import references as refs
from robot_models.generic.default import Default
from robot_models.generic.by_type import chosen, zero_wear

MIDDLE = "a mid-size prototype joint (24 V, 10:1, 20 N·m peak)"

DEFAULTS = {
    # sizing: what you set first
    "peak_torque": chosen(20.0, MIDDLE, 0.01, 2000.0, range_why="hobby servo to large cobot joint"),
    "rated_torque": chosen(7.0, "about a third of peak, a common continuous-to-peak ratio", 0.005, 1000.0),
    "max_output_speed": chosen(20.0, "rotor at 200 rad/s through 10:1", 0.1, 500.0),
    "rated_speed": chosen(15.0, "three quarters of no-load speed", 0.05, 500.0),
    "rated_power": chosen(105.0, "rated_torque × rated_speed", 0.1, 20000.0),
    "nominal_voltage": chosen(24.0, "a common low-voltage bus", 3.0, 600.0),
    "voltage_min": chosen(12.0, "half the nominal bus", 1.0, 600.0),
    "voltage_max": chosen(48.0, "twice the nominal bus", 3.0, 1000.0),
    "rated_phase_current": chosen(7.8, "rated rotor torque 0.78 N·m over kt 0.1 N·m/A", 0.01, 500.0),
    "max_phase_current": chosen(22.0, "peak rotor torque 2.2 N·m over kt 0.1 N·m/A", 0.01, 1000.0),
    "kv": chosen(8.3, "200 rad/s rotor no-load over 24 V", 0.1, 1000.0),
    "kt": chosen(0.1, "a low-kv outrunner of this size", 0.001, 10.0),
    "back_emf_constant": chosen(0.12, "1 / kv", 0.001, 10.0),
    "resistance_line_to_line": chosen(0.3, "a low-kv winding of this size", 0.001, 100.0),
    "inductance_line_to_line": chosen(1e-4, "a low-kv winding of this size", 1e-7, 1.0),
    "pole_pairs": chosen(14, "a common outrunner pole count", 1, 50),
    "encoder_lines": chosen(4096, "a common optical or magnetic resolution", 1, 2**24),
    "encoder_bits": chosen(14, "a common magnetic encoder resolution", 1, 32),
    "mass": chosen(0.6, "a housing of this size", 0.005, 100.0),
    "rotor_inertia": chosen(6e-5, "an 80 mm outrunner rotor", 1e-8, 1.0),
    # friction and drivetrain
    "coulomb_friction": chosen(0.15, "under 1 % of peak torque at the output", 0.0, 100.0, range_basis="physical",
                               range_why="friction is never negative"),
    "viscous_friction": chosen(0.02, "a light-geared joint", 0.0, 100.0, range_basis="physical",
                               range_why="viscous friction is never negative"),
    "torque_ripple": chosen(0.02, "0.1 % of peak torque", 0.0, 100.0, range_basis="physical",
                            range_why="an amplitude is never negative"),
    "outer_diameter": chosen(0.09, "a housing of this size", 0.005, 1.0),
    "axial_length": chosen(0.05, "a housing of this size", 0.005, 1.0),
    "flange_size": chosen(0.08, "a housing of this size", 0.005, 1.0),
    "body_length": chosen(0.05, "a housing of this size", 0.005, 1.0),
    "shaft_diameter": chosen(0.012, "a housing of this size", 0.001, 0.2),
    "gear_ratio": chosen(10.0, "a quasi-direct-drive reducer", 1.0, 500.0, range_basis="physical",
                         range_why="1 is direct drive; above a few hundred no joint reducer is built"),
    "backlash": chosen(0.002, "about 0.1 degree, a planetary stage", 0.0, 0.1, range_basis="physical",
                       range_why="backlash is never negative"),
    "efficiency": Default(0.9, "chosen", "a single planetary stage", 0.05, 1.0, "physical",
                          "power out never exceeds power in"),
    "gearbox_input_inertia": chosen(5e-6, "a small planetary stage at its input", 0.0, 0.1),
    "output_inertia": chosen(6.5e-3, "(rotor_inertia + gearbox_input_inertia) × 10²", 1e-7, 100.0),
    "max_axial_load": chosen(500.0, "a housing of this size", 1.0, 1e5),
    "max_radial_load": chosen(1000.0, "a housing of this size", 1.0, 1e5),
    "breakaway_torque": chosen(0.2, "a third above coulomb_friction", 0.0, 100.0, range_basis="physical",
                               range_why="friction is never negative"),
    "stribeck_velocity": chosen(0.05, "a few degrees per second", 1e-5, 10.0, reference=refs.ARMSTRONG_1994),
    "stribeck_exponent": Default(2.0, "chosen", "the Gaussian Stribeck shape", 0.5, 3.0, "typical",
                                 "the shapes friction surveys fit", reference=refs.ARMSTRONG_1994),
    "friction_load_coefficient": chosen(0.02, "2 % more friction per N·m carried", 0.0, 1.0),
    "sigma0": chosen(1000.0, "a stiff bristle: 0.2 mrad of presliding at breakaway", 1.0, 1e7,
                     reference=refs.CANUDAS_1995),
    "sigma1": chosen(5.0, "about critical damping, 2·√(sigma0 · output_inertia)", 0.0, 1e4,
                     reference=refs.CANUDAS_1995),
    "friction_weakening": chosen(0.05, "a gentle fall of the static level with speed", 0.0, 10.0),
    "friction_weakening_limit": chosen(0.5, "the fall stops by half a radian per second", 0.0, 50.0),
    "friction_capture": chosen(0.2, "the breakaway level", 0.0, 100.0),
    "friction_capture_speed": chosen(0.01, "slower than half a degree per second counts as stopped", 0.0, 1.0),
    "friction_capture_dwell": chosen(0.1, "a tenth of a second at rest", 0.0, 10.0),
    "harmonics": chosen((), "no cogging harmonics: a smooth ideal motor; add (rotor_harmonic, amplitude, phase)"),
    "torsional_stiffness": chosen(3000.0, "a planetary joint of this size", 1.0, 1e7),
    "thermal_resistance": chosen(2.0, "winding to ambient, a housing of this size", 0.01, 100.0),
    "thermal_time_constant": chosen(600.0, "ten minutes to settle", 1.0, 1e5),
    "friction_growth": zero_wear("N·m per hour"),
    "backlash_wear": zero_wear("rad per N·m·rev"),
}
