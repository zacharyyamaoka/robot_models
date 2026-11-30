"""The generic gearbox: one planetary stage, 10:1, 20 N·m peak at the output (the generic servo's reducer)."""

from __future__ import annotations

from robot_models.generic.default import Default
from robot_models.generic.by_type import chosen, zero_wear

STAGE = "a single planetary stage of this size"

DEFAULTS = {
    "gear_ratio": chosen(10.0, "a quasi-direct-drive ratio", 1.0, 500.0, range_basis="physical",
                         range_why="1 is no reduction; above a few hundred no joint reducer is built"),
    "rated_torque": chosen(7.0, STAGE, 0.005, 1000.0),
    "peak_torque": chosen(20.0, STAGE, 0.01, 2000.0),
    "backlash": chosen(0.002, "about 0.1 degree", 0.0, 0.1, range_basis="physical",
                       range_why="backlash is never negative"),
    "efficiency": Default(0.9, "chosen", STAGE, 0.05, 1.0, "physical", "power out never exceeds power in"),
    "gearbox_input_inertia": chosen(5e-6, STAGE, 0.0, 0.1),
    "mass": chosen(0.25, STAGE, 0.005, 100.0),
    "outer_diameter": chosen(0.08, STAGE, 0.005, 1.0),
    "axial_length": chosen(0.03, STAGE, 0.005, 1.0),
    "max_axial_load": chosen(500.0, STAGE, 1.0, 1e5),
    "max_radial_load": chosen(1000.0, STAGE, 1.0, 1e5),
    "coulomb_friction": chosen(0.1, "under 1 % of peak at the output", 0.0, 100.0, range_basis="physical",
                               range_why="friction is never negative"),
    "viscous_friction": chosen(0.01, STAGE, 0.0, 100.0, range_basis="physical",
                               range_why="viscous friction is never negative"),
    "friction_load_coefficient": chosen(0.02, "2 % more friction per N·m carried", 0.0, 1.0),
    "output_friction_fraction": Default(0.5, "chosen", "half on each side, for want of a reason to split it",
                                        0.0, 1.0, "physical", "a share of the whole"),
    "torsional_stiffness": chosen(3000.0, STAGE, 1.0, 1e7),
    "backlash_wear": zero_wear("rad per N·m·rev"),
}
