"""Guards for the hyperspectral camera's band width (FWHM) and its module docstring.

FROZEN ACCEPTANCE RULER: written before the implementation; the implementer may not edit it.

WHY this file: before it, only one closed-form test caught a wrong FWHM-to-sigma constant (2 sqrt(2 ln 2)); the fit
round-trips through the module's own constant, so a wrong constant there passes every recovery test. These guards
compute the constant by hand, here, and never read the module's.

The contract it pins, beyond tests/test_models_hyperspectral_camera.py:

* ``band_response(parameters: BandWidths, wavelengths_m) -> np.ndarray`` (B, W), exported from
  ``robot_models.sensors.hyperspectral_camera.models``: each band's spectral response on the grid, peak-normalised,
  exp(-(l - c)^2 / (2 s^2)) with s = band_fwhm / (2 sqrt(2 ln 2)); so it reads exactly 0.5 at c +- band_fwhm / 2.
* ``fit_band_widths`` recovers band widths that are true full widths at half maximum: frames simulated through a
  Gaussian written by hand in this file give back that Gaussian's FWHM.
* The module docstring's code block runs verbatim in a fresh ``python -I`` (every name imported or defined).
"""

from __future__ import annotations

import inspect
import math
import subprocess
import sys
import textwrap

import numpy as np
import pytest

from robot_models.sensors.hyperspectral_camera import models

NM = 1e-9
# WHY by hand, not models.FWHM_TO_SIGMA: a guard that imports the constant it guards can never catch it being wrong.
FWHM_PER_SIGMA = 2.0 * math.sqrt(2.0 * math.log(2.0))
SEEDS = (11, 23, 47)
# WHY 0.5 nm from 200 to 2900 nm: bands sit at 400-2600 nm with FWHM <= 60 nm, > 8 sigma from either grid end.
GRID_M = np.arange(200.0, 2900.0 + 0.25, 0.5) * NM
PIXEL_COUNT = 4


def test_fwhm_per_sigma_is_the_textbook_value():
    """The hand constant itself, against its decimal value (2.354820045...), so this file's oracle is not a typo."""
    assert FWHM_PER_SIGMA == pytest.approx(2.3548200450309493, rel=0, abs=1e-15)


def test_band_response_is_exactly_half_at_half_the_fwhm_from_the_centre():
    """FWHM recovered from the band response: half maximum sits at c +- band_fwhm / 2, and the sigma read back from
    the response's log equals band_fwhm / (2 sqrt(2 ln 2)), to 1e-9 relative, whatever the module's constant."""
    centres_m = (600.0 * NM, 1500.0 * NM, 2300.0 * NM)
    fwhm_m = (5.0 * NM, 22.5 * NM, 60.0 * NM)
    parameters = models.BandWidths(band_centres=centres_m, dark_reference=0.0, white_reference=1.0, band_fwhm=fwhm_m)
    for centre, fwhm in zip(centres_m, fwhm_m):
        half_width = fwhm / 2.0
        probe_m = np.array([centre - half_width, centre, centre + half_width, centre + fwhm])
        response = np.asarray(models.band_response(parameters, probe_m), dtype=float)
        assert response.shape == (len(centres_m), probe_m.size)
        band = centres_m.index(centre)
        np.testing.assert_allclose(response[band, :3], [0.5, 1.0, 0.5], rtol=1e-9, atol=0)
        # sigma by hand from r = exp(-d^2 / (2 s^2)) at d = fwhm: s = d / sqrt(-2 ln r)
        sigma_read_back = fwhm / math.sqrt(-2.0 * math.log(response[band, 3]))
        assert FWHM_PER_SIGMA * sigma_read_back == pytest.approx(fwhm, rel=1e-9, abs=0)


def test_observed_line_spectrum_traces_the_hand_gaussian():
    """The forward model agrees: a one-sample line at offset d from a band's centre reads exp(-d^2 / (2 s^2)) of what
    the line reads at the centre, with s from the hand constant, to 1e-9 relative."""
    centre_index = int(np.argmin(np.abs(GRID_M - 1200.0 * NM)))
    centre = float(GRID_M[centre_index])
    fwhm = 20.0 * NM
    sigma = fwhm / FWHM_PER_SIGMA
    parameters = models.BandWidths(band_centres=(centre,), dark_reference=0.0, white_reference=1.0, band_fwhm=(fwhm,))
    offsets_in_steps = np.arange(-40, 41)
    readings = []
    for offset in offsets_in_steps:
        line = np.zeros((1, GRID_M.size))
        line[0, centre_index + offset] = 1.0
        readings.append(models.observe_band_widths(parameters, models.SpectralScene(GRID_M, line))[0, 0])
    readings = np.asarray(readings)
    distance = GRID_M[centre_index + offsets_in_steps] - centre
    expected = np.exp(-distance ** 2 / (2.0 * sigma ** 2))
    np.testing.assert_allclose(readings / readings[40], expected, rtol=1e-9, atol=1e-15)
    # and the API that names the response agrees with what the forward model reads
    response = np.asarray(models.band_response(parameters, GRID_M[centre_index + offsets_in_steps]), dtype=float)[0]
    np.testing.assert_allclose(response, expected, rtol=1e-9, atol=1e-15)


# --- recovery: frames from a hand-written Gaussian, never the module's forward model -------------------------------

def hand_band_widths_frame(centres_m, fwhm_m, dark, white, spectrum) -> np.ndarray:
    """M1.band_widths written out here with the hand constant: Gaussian-weighted mean of the spectrum per band."""
    seen = []
    for centre, fwhm in zip(centres_m, fwhm_m):
        sigma = fwhm / FWHM_PER_SIGMA
        weights = np.exp(-(GRID_M - centre) ** 2 / (2.0 * sigma ** 2))
        seen.append(float(np.sum(weights * spectrum) / np.sum(weights)))
    return np.tile(dark + (white - dark) * np.asarray(seen), (PIXEL_COUNT, 1))


def calibration_spectra() -> list[np.ndarray]:
    ramp = (GRID_M - GRID_M[0]) / (GRID_M[-1] - GRID_M[0])
    spectra = [np.zeros_like(GRID_M), np.ones_like(GRID_M), ramp, 1.0 - ramp]
    for period_nm in (40.0, 80.0, 160.0, 320.0):
        for phase in (0.0, math.pi / 2.0):
            spectra.append(0.5 + 0.4 * np.cos(2.0 * math.pi * GRID_M / (period_nm * NM) + phase))
    return spectra


@pytest.mark.parametrize("seed", SEEDS)
def test_fit_band_widths_recovers_the_hand_gaussians_fwhm(seed):
    """Noise-free frames through a hand-written Gaussian: the fitted band_fwhm is that Gaussian's FWHM, and the
    fitted band's response is half its peak at half that width. A wrong module constant (even 2.35 for 2.3548)
    shifts every recovered width by its ratio, ~0.2 %, far outside 1e-4."""
    rng = np.random.default_rng(seed)
    while True:
        centres_m = np.sort(rng.uniform(400.0, 2600.0, 3)) * NM
        if np.min(np.diff(centres_m)) >= 150.0 * NM:
            break
    fwhm_m = rng.uniform(5.0, 60.0, 3) * NM
    dark, white = 100.0, 3000.0
    scenes, frames = [], []
    for spectrum in calibration_spectra():
        scenes.append(models.SpectralScene(GRID_M, np.tile(spectrum, (PIXEL_COUNT, 1))))
        frames.append(hand_band_widths_frame(centres_m, fwhm_m, dark, white, spectrum))
    fitted = models.fit_band_widths(scenes, frames)
    # WHY 1e-4 relative: noise-free, so only the solver's tolerance is left; the constant's smallest plausible typo
    # (2.35 vs 2.3548) is 2e-3, twenty times wider.
    np.testing.assert_allclose(fitted.band_fwhm, fwhm_m, rtol=1e-4, atol=0)
    np.testing.assert_allclose(fitted.band_centres, centres_m, rtol=0, atol=0.01 * NM)
    for band, (centre, fwhm) in enumerate(zip(fitted.band_centres, fitted.band_fwhm)):
        probe_m = np.array([centre - fwhm / 2.0, centre, centre + fwhm / 2.0])
        response = np.asarray(models.band_response(fitted, probe_m), dtype=float)[band]
        np.testing.assert_allclose(response, [0.5, 1.0, 0.5], rtol=1e-9, atol=0)


# --- the module docstring's example runs as shown --------------------------------------------------------------------

def docstring_code_block() -> str:
    """The indented code block of the module docstring, exactly as displayed."""
    lines = inspect.getdoc(models).splitlines()
    block, started = [], False
    for line in lines:
        if line.startswith("    "):
            block.append(line)
            started = True
        elif started and line.strip() == "":
            block.append(line)
        elif started:
            break
    assert block, "the module docstring shows no code block"
    return textwrap.dedent("\n".join(block))


def test_module_docstring_example_runs_in_a_fresh_isolated_python():
    code = docstring_code_block()
    result = subprocess.run([sys.executable, "-I", "-c", code], capture_output=True, text=True, timeout=120)
    assert result.returncode == 0, f"docstring example failed in python -I:\n{code}\n--- stderr ---\n{result.stderr}"
