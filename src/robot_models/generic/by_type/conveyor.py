"""The generic conveyor: a 2 m by 0.5 m flat belt at up to 0.5 m/s, driven through a 50 mm drum at 20:1."""

from __future__ import annotations

from robot_models import references as refs
from robot_models.generic.by_type import chosen, zero_wear

DEFAULTS = {
    "drum_radius": chosen(0.05, "a 100 mm drive drum", 0.005, 0.5),
    "gear_ratio": chosen(20.0, "a gearmotor drive", 1.0, 500.0, range_basis="physical",
                         range_why="1 is direct drive; above a few hundred no belt drive is built"),
    "belt_length": chosen(2.0, "a short sorting-cell belt", 0.2, 100.0),
    "belt_width": chosen(0.5, "a sorting-cell belt", 0.05, 3.0),
    "max_belt_speed": chosen(0.5, "a sorting-cell speed", 0.01, 5.0),
    "moving_mass": chosen(10.0, "belt, drum and reflected rotor of a 2 m belt", 0.1, 5000.0),
    "coulomb_friction": chosen(20.0, "slider-bed drag of a light belt", 0.0, 1e5, range_basis="physical",
                               range_why="friction is never negative", reference=refs.ZHANG_XIA_2011),
    "viscous_friction": chosen(10.0, "idler drag", 0.0, 1e5, range_basis="physical",
                               range_why="viscous friction is never negative"),
    "breakaway_force": chosen(30.0, "half again the Coulomb level", 0.0, 1e5, range_basis="physical",
                              range_why="friction is never negative"),
    "stribeck_velocity": chosen(0.01, "a centimetre per second", 1e-5, 1.0, reference=refs.ARMSTRONG_1994),
    "stretch_stiffness": chosen(5e4, "a fabric belt of this length", 10.0, 1e8),
    "stretch_damping": chosen(500.0, "a fabric belt", 0.0, 1e6),
    "drum_mass": chosen(2.0, "the drive side of moving_mass", 0.01, 1000.0),
    "friction_growth": zero_wear("N per km"),
}
