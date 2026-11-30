"""The generic camera: a 640 × 480 global-shutter colour camera with a 56-degree horizontal field of view."""

from __future__ import annotations

from robot_models import references as refs
from robot_models.generic.by_type import IDENTITY_POSE, chosen, zero_wear

DEFAULTS = {
    "fx_fy": chosen((600.0, 600.0), "a 56-degree horizontal view on 640 px, square pixels", 10.0, 1e5,
                    reference=refs.ZHANG_2000),
    "cx_cy": chosen((320.0, 240.0), "the centre of a 640 × 480 image", 0.0, 1e5),
    "extrinsics": chosen(IDENTITY_POSE, "at the frame it is calibrated against; place it in the description"),
    "distortion": chosen((0.0, 0.0, 0.0, 0.0, 0.0), "an undistorted pinhole (k1, k2, p1, p2, k3)", -2.0, 2.0,
                         reference=refs.BROWN_1966),
    "exposure_response": chosen(50.0, "mid-grey from a few lux-seconds", 0.0, 1e6),
    "latency": chosen(0.05, "a USB camera's frame delay", 0.0, 1.0, range_basis="physical",
                      range_why="a delay is never negative"),
    "line_delay": chosen(0.0, "a global shutter: every row at once", 0.0, 1e-3),
    "extrinsic_drift": zero_wear("m per √h"),
}
