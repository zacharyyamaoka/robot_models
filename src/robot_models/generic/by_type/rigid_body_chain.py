"""The generic rigid-body chain: a six-joint collaborative-arm shape of about 0.85 m reach.

`link_geometry` is a standard DH table, one row per joint: (a, d, alpha, theta_offset) in m and rad. The layout is the
common one of six-revolute collaborative arms (a shoulder offset, two parallel arm links, a three-axis wrist); its
lengths are rounded to a 0.85 m reach class and belong to no maker's arm. `link_inertials` holds one row per link:
(mass kg, centre of mass (x, y, z) m, inertia diagonal (Ixx, Iyy, Izz) kg·m²).
"""

from __future__ import annotations

import math

from robot_models import references as refs
from robot_models.generic.by_type import chosen, zero_wear

HALF_PI = math.pi / 2
JOINTS = 6

LINK_GEOMETRY = (
    (0.0, 0.16, HALF_PI, 0.0),
    (-0.425, 0.0, 0.0, 0.0),
    (-0.39, 0.0, 0.0, 0.0),
    (0.0, 0.13, HALF_PI, 0.0),
    (0.0, 0.10, -HALF_PI, 0.0),
    (0.0, 0.10, 0.0, 0.0),
)

LINK_INERTIALS = (
    (4.0, (0.0, -0.02, 0.0), (0.010, 0.010, 0.007)),
    (8.0, (0.21, 0.0, 0.11), (0.130, 0.130, 0.015)),
    (2.5, (0.19, 0.0, 0.03), (0.035, 0.035, 0.004)),
    (1.2, (0.0, -0.01, 0.0), (0.002, 0.002, 0.002)),
    (1.2, (0.0, 0.01, 0.0), (0.002, 0.002, 0.002)),
    (0.3, (0.0, 0.0, -0.02), (0.0002, 0.0002, 0.0002)),
)

DEFAULTS = {
    "link_geometry": chosen(LINK_GEOMETRY, "a six-joint collaborative-arm shape, 0.85 m reach (DH rows a, d, "
                                           "alpha, theta_offset)", reference=refs.SICILIANO_2009),
    "joint_position_limits": chosen(((-2 * math.pi, 2 * math.pi),) * JOINTS,
                                    "a full turn either way on every joint", -4 * math.pi, 4 * math.pi,
                                    range_why="two turns either way: past that, set allow_outside"),
    "joint_zero_offsets": chosen((0.0,) * JOINTS, "encoder zero is kinematic zero", -math.pi, math.pi,
                                 range_basis="physical", range_why="an offset is an angle within one turn"),
    "dh_errors": chosen(((0.0, 0.0, 0.0, 0.0),) * JOINTS, "the nominal geometry exactly"),
    "link_inertials": chosen(LINK_INERTIALS, "masses of a 5 kg payload class arm, simple centres and inertias"),
    "closure_tolerance": chosen(1e-4, "a tenth of a millimetre", 0.0, 0.01),
    "joint_zero_drift": zero_wear("rad per √h"),
    "joint_compliance": chosen((1e-4,) * JOINTS, "stiff joints: 0.1 mrad per N·m carried", 0.0, 0.1),
    "compliance_wear": zero_wear("per N·m·rev"),
}
