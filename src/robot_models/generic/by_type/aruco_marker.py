"""The generic ArUco marker: one 50 mm marker, id 0, of the 4 × 4 dictionary, flat and printed to scale."""

from __future__ import annotations

from robot_models import references as refs
from robot_models.generic.by_type import IDENTITY_POSE, chosen

HALF = 0.025

DEFAULTS = {
    "dictionary": chosen("DICT_4X4_50", "the smallest common ArUco dictionary", reference=refs.GARRIDO_2014),
    "marker_ids": chosen((0,), "one marker, id 0"),
    "marker_length": chosen(2 * HALF, "a 50 mm marker", 0.002, 2.0),
    "layout": chosen({0: ((-HALF, HALF, 0.0), (HALF, HALF, 0.0), (HALF, -HALF, 0.0), (-HALF, -HALF, 0.0))},
                     "marker 0 centred on the sheet's origin, corners clockwise from top left"),
    "pose_on_link": chosen(IDENTITY_POSE, "at the link's frame; place it in the description"),
    "as_built_offset": chosen(IDENTITY_POSE, "stuck down exactly where designed"),
    "print_scale": chosen(1.0, "printed to scale", 0.8, 1.2),
    "flatness": chosen(0.0, "perfectly flat", 0.0, 0.05, range_basis="physical", range_why="a bow is never negative"),
}
