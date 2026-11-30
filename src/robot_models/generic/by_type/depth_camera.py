"""The generic depth camera: an active stereo pair with a 50 mm baseline and millimetre depth units."""

from __future__ import annotations

from robot_models import references as refs
from robot_models.generic.by_type import IDENTITY_POSE, chosen, zero_wear

DEFAULTS = {
    "stereo_focal_length": chosen(400.0, "a wide stereo pair at 640 px", 10.0, 1e5),
    "baseline": chosen(0.05, "a compact stereo pair", 0.005, 1.0),
    "depth_scale": chosen(0.001, "one depth unit is a millimetre", 1e-6, 1.0),
    "depth_to_color": chosen(IDENTITY_POSE, "depth and colour share one frame"),
    "subpixel_sigma": chosen(0.08, "a good stereo matcher's disparity noise", 0.0, 2.0, range_basis="physical",
                             range_why="a standard deviation is never negative", reference=refs.KHOSHELHAM_2012),
    "depth_bias_coeffs": chosen((0.0,), "no depth bias"),
    "depth_to_color_drift": zero_wear("m per √h"),
}
