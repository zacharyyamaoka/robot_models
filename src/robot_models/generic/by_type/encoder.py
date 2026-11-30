"""The generic encoder: a 14-bit absolute magnetic encoder on a joint shaft."""

from __future__ import annotations

from robot_models.generic.by_type import chosen, zero_wear

DEFAULTS = {
    "counts_per_rev": chosen(16384, "14 bits, a common magnetic encoder", 2, 2**32),
    "noise_sigma": chosen(2e-4, "about one count of 14 bits", 0.0, 0.1, range_basis="physical",
                          range_why="a standard deviation is never negative"),
    "latency": chosen(1e-4, "a tenth of a millisecond", 0.0, 0.1, range_basis="physical",
                      range_why="a delay is never negative"),
    "eccentricity_harmonics": chosen((), "a perfectly centred magnet; add (harmonic, amplitude, phase)"),
    "eccentricity_growth": zero_wear("rad per √h"),
}
