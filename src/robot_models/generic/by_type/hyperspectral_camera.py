"""The generic hyperspectral camera: a visible to near-infrared line scanner, 7 bands 400 to 1000 nm, 1 mm per line."""

from __future__ import annotations

from robot_models.generic.by_type import IDENTITY_POSE, chosen, zero_wear

BANDS = (400e-9, 500e-9, 600e-9, 700e-9, 800e-9, 900e-9, 1000e-9)

DEFAULTS = {
    "band_centres": chosen(BANDS, "seven bands across the visible and near infrared", 200e-9, 3000e-9),
    "dark_reference": chosen({"every pixel and band": 0.0}, "no dark counts", 0.0, None, range_basis="physical",
                             range_why="counts are never negative"),
    "white_reference": chosen({"every pixel and band": 4000.0}, "a 12-bit sensor near full scale", 0.0, None,
                              range_basis="physical", range_why="counts are never negative"),
    "band_fwhm": chosen((10e-9,) * len(BANDS), "10 nm wide bands", 1e-10, 500e-9),
    "smile_keystone_map": chosen({"every pixel and band": 0.0}, "no smile, no keystone"),
    "line_geometry": chosen((IDENTITY_POSE, 0.001), "the scan line at its frame; 1 mm of belt per line"),
    "reference_drift": zero_wear("DN per hour"),
}
