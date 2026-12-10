"""robot_models.sensors.hyperspectral_camera.models: the hyperspectral camera's rungs M0.bands, M1.band_widths and
M2.smile_keystone as runnable reference code (ladder: sensors/hyperspectral_camera/ladder.py, PEP 0004 §5.9).

FROZEN ACCEPTANCE RULER: written before the implementation; the implementer may not edit it.

The contract it pins (all arrays numpy float, SI units: wavelengths in m, counts in DN, distortions in px):

* ``SpectralScene(wavelengths_m, reflectance)``: what one scan line looks at. ``wavelengths_m`` is a 1-D, increasing,
  evenly spaced grid (W,); ``reflectance`` is (pixels, W): pixel p's reflectance spectrum sampled on that grid.
* Parameter dataclasses, frozen, fields named exactly as the ladder's canonical names, base rung's fields first:
    - ``Bands(band_centres, dark_reference, white_reference)``                                      M0.bands
    - ``BandWidths(band_centres, dark_reference, white_reference, band_fwhm)``                      M1.band_widths
    - ``SmileKeystone(band_centres, dark_reference, white_reference, band_fwhm, smile_keystone_map)`` M2.smile_keystone
  ``band_centres`` and ``band_fwhm``: sequences of B floats [m]. ``dark_reference`` / ``white_reference``: a float or an
  array broadcastable to (pixels, B) [DN]. ``smile_keystone_map``: (pixels, B, 2) [px]; ``[..., 0]`` is smile, the shift
  of pixel p's band b along the band axis in band-index pixels; ``[..., 1]`` is keystone, the shift of where pixel p's
  band b looks along the line, in scene pixels.
* Forward models (the rung applied: true reflectance -> reported counts), each ``(parameters, scene) -> frame``, the
  frame (pixels, B) in DN:
    - ``observe_bands``: DN = dark + (white - dark) * R_p(band_centres[b]), R_p linearly interpolated on the grid.
    - ``observe_band_widths``: R_p replaced by its Gaussian-weighted mean over the grid samples,
      sum(w_i R_p(l_i)) / sum(w_i), w_i = exp(-(l_i - c)^2 / (2 s^2)), s = band_fwhm / (2 sqrt(2 ln 2));
      a band_fwhm of 0 samples the band at its centre exactly as ``observe_bands`` (the M0 fallback).
    - ``observe_smile_keystone``: pixel p's band b sees the scene at line position p + keystone[p, b] (reflectance
      linearly interpolated between neighbouring scene pixels, extended linearly past the first and last pixel), through
      a Gaussian of band_fwhm[b] about the centre at band index b + smile[p, b] (band_centres linearly interpolated over
      band index, extended linearly past the first and last band).
* ``reflectance(parameters, frame)``: the ladder's equation R = (DN - dark_reference) / (white_reference -
  dark_reference), for any of the three parameter types.
* Fits, each recovering a rung's parameters from scenes and the frames observed of them (``Sequence[SpectralScene]``,
  ``Sequence[frame]``, same length, same order):
    - ``fit_bands(scenes, frames) -> Bands``
    - ``fit_band_widths(scenes, frames) -> BandWidths``
    - ``fit_smile_keystone(scenes, frames, base: BandWidths) -> SmileKeystone``: fits the map the rung adds, given its
      base rung. WHY given: a smile common to every pixel is the same as moved band_centres, so the pair is only
      identifiable with the base held (the ladder's fit order, M1 before M2).

Oracles: hand-derived closed forms (the ladder's reflectance equation on numbers, a cosine spectrum through a Gaussian
band keeps its phase and loses exp(-k^2 s^2 / 2) of its amplitude, a linear ramp seen through smile/keystone reads the
shifted position), hidden-truth recovery with parameters sealed inside ``generic("hyperspectral_camera")``'s ranges, and
the fallback chain (extra parameters at neutral equal the base rung).
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from robot_models.generic import generic
from robot_models.sensors.hyperspectral_camera.ladder import LADDER
from robot_models.sensors.hyperspectral_camera.models import (
    BandWidths,
    Bands,
    SmileKeystone,
    SpectralScene,
    fit_band_widths,
    fit_bands,
    fit_smile_keystone,
    observe_band_widths,
    observe_bands,
    observe_smile_keystone,
    reflectance,
)

NM = 1e-9
FWHM_TO_SIGMA = 1.0 / (2.0 * math.sqrt(2.0 * math.log(2.0)))
# WHY a 0.5 nm grid from 200 to 2900 nm: every sealed band (centres 400-2600 nm, fwhm <= 60 nm) sits > 8 sigma inside it,
# and sigma >= 2 nm is >= 4 grid steps, so the discrete Gaussian mean of a line equals its value at the centre to 1e-12.
GRID_M = np.arange(200.0, 2900.0 + 0.25, 0.5) * NM
PIXEL_COUNT = 8
SEEDS = (11, 23, 47)
REPEATS = 8          # frames per calibration scene
NOISE_DN = 0.5       # read noise added to every simulated frame


# --- scenes ----------------------------------------------------------------------------------------------------------

def uniform_scene(spectrum: np.ndarray, pixel_count: int = PIXEL_COUNT) -> SpectralScene:
    """Every pixel of the line sees the same spectrum."""
    return SpectralScene(wavelengths_m=GRID_M, reflectance=np.tile(spectrum, (pixel_count, 1)))


def spectral_ramp(rising: bool = True) -> np.ndarray:
    ramp = (GRID_M - GRID_M[0]) / (GRID_M[-1] - GRID_M[0])
    return ramp if rising else 1.0 - ramp


def spectral_cosine(period_m: float, phase_rad: float) -> np.ndarray:
    return 0.5 + 0.4 * np.cos(2.0 * math.pi * GRID_M / period_m + phase_rad)


def spatial_ramp(rising: bool = True, pixel_count: int = PIXEL_COUNT) -> SpectralScene:
    """Spectrally flat; reflectance linear in pixel position, 0.1 at one end to 0.9 at the other."""
    along_line = 0.1 + 0.8 * np.arange(pixel_count) / (pixel_count - 1)
    if not rising:
        along_line = along_line[::-1]
    return SpectralScene(wavelengths_m=GRID_M, reflectance=np.repeat(along_line[:, None], GRID_M.size, axis=1))


def calibration_scenes() -> list[SpectralScene]:
    """A dark tile, a white tile, spectral ramps, spectral cosines (two phases each), spatial ramps: what a lab
    calibration of a line scanner shows it (Burger 2011; Mouroulis 2000)."""
    scenes = [uniform_scene(np.zeros_like(GRID_M)), uniform_scene(np.ones_like(GRID_M)),
              uniform_scene(spectral_ramp(True)), uniform_scene(spectral_ramp(False))]
    for period_nm in (40.0, 80.0, 160.0, 320.0):
        for phase in (0.0, math.pi / 2.0):
            scenes.append(uniform_scene(spectral_cosine(period_nm * NM, phase)))
    scenes += [spatial_ramp(True), spatial_ramp(False)]
    return scenes


def simulate(observe, parameters, seed: int) -> tuple[list[SpectralScene], list[np.ndarray]]:
    """REPEATS noisy frames of every calibration scene, observed through the rung under test."""
    noise = np.random.default_rng(seed + 1000)
    scenes, frames = [], []
    for scene in calibration_scenes():
        clean = np.asarray(observe(parameters, scene), dtype=float)
        assert clean.shape == (PIXEL_COUNT, len(parameters.band_centres))
        for _ in range(REPEATS):
            scenes.append(scene)
            frames.append(clean + noise.normal(0.0, NOISE_DN, clean.shape))
    return scenes, frames


# --- sealed hidden truths, inside the generic oracle's ranges --------------------------------------------------------

def sealed_truth(seed: int) -> dict[str, np.ndarray]:
    oracle = generic("hyperspectral_camera")
    band_count = len(oracle["band_centres"])
    rng = np.random.default_rng(seed)
    # WHY 400-2600 nm and >= 150 nm apart: inside generic's [200, 3000] nm, far enough from the grid ends for the widest
    # band, and far enough apart that neighbouring bands never swap order under a smile.
    while True:
        centres = np.sort(rng.uniform(400.0, 2600.0, band_count)) * NM
        if np.min(np.diff(centres)) >= 150.0 * NM:
            break
    truth = {
        "band_centres": centres,
        # WHY dark 0-200 DN and white 2000-4000 DN per pixel and band: generic's ranges are physical (>= 0, no top);
        # this is a 12-bit sensor's realistic span, with a gain of >= 1800 DN between them.
        "dark_reference": rng.uniform(0.0, 200.0, (PIXEL_COUNT, band_count)),
        "white_reference": rng.uniform(2000.0, 4000.0, (PIXEL_COUNT, band_count)),
        # WHY 5-60 nm: inside generic's [0.1, 500] nm, the span of real line scanners' bands.
        "band_fwhm": rng.uniform(5.0, 60.0, band_count) * NM,
        # WHY |smile| <= 0.3 band px and |keystone| <= 0.5 scene px: generic gives this map no range (default 0);
        # sub-pixel distortion is what a working spectrograph has (Mouroulis 2000).
        "smile_keystone_map": np.stack([rng.uniform(-0.3, 0.3, (PIXEL_COUNT, band_count)),
                                        rng.uniform(-0.5, 0.5, (PIXEL_COUNT, band_count))], axis=-1),
    }
    for name in ("band_centres", "dark_reference", "white_reference", "band_fwhm"):
        default = oracle.defaults[name]
        assert default.low is None or np.all(truth[name] >= default.low), name
        assert default.high is None or np.all(truth[name] <= default.high), name
    return truth


def bands_of(truth) -> Bands:
    return Bands(band_centres=tuple(truth["band_centres"]), dark_reference=truth["dark_reference"],
                 white_reference=truth["white_reference"])


def band_widths_of(truth) -> BandWidths:
    return BandWidths(band_centres=tuple(truth["band_centres"]), dark_reference=truth["dark_reference"],
                      white_reference=truth["white_reference"], band_fwhm=tuple(truth["band_fwhm"]))


def smile_keystone_of(truth, distortion=None) -> SmileKeystone:
    return SmileKeystone(band_centres=tuple(truth["band_centres"]), dark_reference=truth["dark_reference"],
                         white_reference=truth["white_reference"], band_fwhm=tuple(truth["band_fwhm"]),
                         smile_keystone_map=truth["smile_keystone_map"] if distortion is None else distortion)


# --- the parameter types are the ladder's ----------------------------------------------------------------------------

def test_each_parameters_dataclass_carries_its_rungs_canonical_names_in_ladder_order():
    adds = {f"M{rung.level}.{rung.name}": rung.adds for rung in LADDER.rungs}
    expected = {
        Bands: adds["M0.bands"],
        BandWidths: adds["M0.bands"] + adds["M1.band_widths"],
        SmileKeystone: adds["M0.bands"] + adds["M1.band_widths"] + adds["M2.smile_keystone"],
    }
    for parameters_type, names in expected.items():
        assert tuple(field.name for field in dataclasses.fields(parameters_type)) == names


def test_parameters_are_frozen():
    truth = sealed_truth(SEEDS[0])
    for parameters in (bands_of(truth), band_widths_of(truth), smile_keystone_of(truth)):
        with pytest.raises(dataclasses.FrozenInstanceError):
            parameters.band_centres = (500e-9,)


# --- M0.bands: closed forms ------------------------------------------------------------------------------------------

def test_reflectance_is_the_ladders_equation_on_hand_numbers():
    """M0.bands: R = (DN - dark) / (white - dark)."""
    parameters = Bands(band_centres=(500e-9, 700e-9), dark_reference=np.array([[100.0, 50.0]]),
                       white_reference=np.array([[4100.0, 2050.0]]))
    np.testing.assert_allclose(reflectance(parameters, np.array([[2100.0, 50.0]])), [[0.5, 0.0]], rtol=0, atol=1e-12)
    np.testing.assert_allclose(reflectance(parameters, np.array([[4100.0, 1550.0]])), [[1.0, 0.75]], rtol=0, atol=1e-12)


def test_bands_report_the_dark_frame_at_zero_light_and_the_white_frame_on_the_white_tile():
    """M0.bands: R = 0 reads dark_reference, R = 1 reads white_reference, pixel by pixel and band by band."""
    parameters = bands_of(sealed_truth(SEEDS[0]))
    np.testing.assert_allclose(observe_bands(parameters, uniform_scene(np.zeros_like(GRID_M))),
                               parameters.dark_reference, rtol=0, atol=1e-9)
    np.testing.assert_allclose(observe_bands(parameters, uniform_scene(np.ones_like(GRID_M))),
                               parameters.white_reference, rtol=0, atol=1e-9)


def test_bands_sample_a_ramp_at_each_band_centre_and_reflectance_inverts_them():
    """M0.bands: a spectrum linear in wavelength reads its value at band_centres (off-grid centres interpolate)."""
    parameters = Bands(band_centres=(433.3e-9, 1000.0e-9, 2499.9e-9), dark_reference=np.full((PIXEL_COUNT, 3), 64.0),
                       white_reference=np.full((PIXEL_COUNT, 3), 3064.0))
    ramp = spectral_ramp(True)
    frame = observe_bands(parameters, uniform_scene(ramp))
    expected_reflectance = (np.array(parameters.band_centres) - GRID_M[0]) / (GRID_M[-1] - GRID_M[0])
    np.testing.assert_allclose(frame, 64.0 + 3000.0 * np.tile(expected_reflectance, (PIXEL_COUNT, 1)), rtol=0,
                               atol=1e-6)
    np.testing.assert_allclose(reflectance(parameters, frame), np.tile(expected_reflectance, (PIXEL_COUNT, 1)),
                               rtol=0, atol=1e-9)


def test_a_scalar_reference_means_every_pixel_and_band():
    """M0.bands: generic's 'every pixel and band' value is one number broadcast over the frame."""
    scalar = Bands(band_centres=(500e-9, 900e-9), dark_reference=10.0, white_reference=4010.0)
    full = Bands(band_centres=(500e-9, 900e-9), dark_reference=np.full((PIXEL_COUNT, 2), 10.0),
                 white_reference=np.full((PIXEL_COUNT, 2), 4010.0))
    scene = uniform_scene(spectral_cosine(300e-9, 0.3))
    np.testing.assert_allclose(observe_bands(scalar, scene), observe_bands(full, scene), rtol=0, atol=1e-9)


# --- M1.band_widths: closed forms ------------------------------------------------------------------------------------

def test_a_gaussian_band_keeps_a_cosines_phase_and_scales_its_amplitude():
    """M1.band_widths: a Gaussian of std s on cos(k l + phi) gives exp(-k^2 s^2 / 2) cos(k c + phi) (its Fourier
    transform), so the band reads 0.5 + 0.4 exp(-k^2 s^2 / 2) cos(k c + phi)."""
    centres = np.array([600.0, 1100.0, 1700.0]) * NM
    fwhm = np.array([20.0, 40.0, 60.0]) * NM
    parameters = BandWidths(band_centres=tuple(centres), dark_reference=0.0, white_reference=1.0,
                            band_fwhm=tuple(fwhm))
    period, phase = 150e-9, 0.7
    wavenumber = 2.0 * math.pi / period
    expected = 0.5 + 0.4 * np.exp(-0.5 * (wavenumber * fwhm * FWHM_TO_SIGMA) ** 2) * np.cos(wavenumber * centres + phase)
    frame = observe_band_widths(parameters, uniform_scene(spectral_cosine(period, phase)))
    # WHY 1e-6: the discrete 0.5 nm sum matches the continuous transform to ~1e-12; 1e-6 is far below any width error.
    np.testing.assert_allclose(frame, np.tile(expected, (PIXEL_COUNT, 1)), rtol=0, atol=1e-6)
    # and the width shows: the same bands at M0 read the full amplitude, which differs by > 0.05
    narrow = observe_bands(Bands(tuple(centres), 0.0, 1.0), uniform_scene(spectral_cosine(period, phase)))
    assert np.max(np.abs(narrow - frame)) > 0.05


def test_a_spectrally_flat_or_linear_scene_reads_the_same_through_any_band_width():
    """M1.band_widths: the Gaussian is normalised and symmetric, so it passes a constant and a line unchanged."""
    truth = sealed_truth(SEEDS[1])
    for spectrum in (np.full_like(GRID_M, 0.37), spectral_ramp(False)):
        scene = uniform_scene(spectrum)
        np.testing.assert_allclose(observe_band_widths(band_widths_of(truth), scene),
                                   observe_bands(bands_of(truth), scene), rtol=0, atol=1e-6)


# --- M2.smile_keystone: closed forms ---------------------------------------------------------------------------------

def test_smile_moves_a_bands_centre_by_its_band_index_shift():
    """M2.smile_keystone: with evenly spaced bands (spacing D), smile s moves band b's centre to c_b + s D, edge bands
    included (linear extension), so a spectral ramp reads ramp(c_b + s D)."""
    band_count, spacing = 5, 300e-9
    centres = 800e-9 + spacing * np.arange(band_count)
    smile = np.linspace(-0.4, 0.4, PIXEL_COUNT * band_count).reshape(PIXEL_COUNT, band_count)
    distortion = np.stack([smile, np.zeros_like(smile)], axis=-1)
    parameters = SmileKeystone(band_centres=tuple(centres), dark_reference=0.0, white_reference=1.0,
                               band_fwhm=(20e-9,) * band_count, smile_keystone_map=distortion)
    frame = observe_smile_keystone(parameters, uniform_scene(spectral_ramp(True)))
    shifted = centres[None, :] + smile * spacing
    np.testing.assert_allclose(frame, (shifted - GRID_M[0]) / (GRID_M[-1] - GRID_M[0]), rtol=0, atol=1e-9)


def test_keystone_moves_where_a_band_looks_along_the_line():
    """M2.smile_keystone: on a spectrally flat scene linear along the line, pixel p's band b reads the ramp at
    p + keystone[p, b], edge pixels included (linear extension)."""
    band_count = 4
    keystone = np.linspace(-0.5, 0.5, PIXEL_COUNT * band_count).reshape(PIXEL_COUNT, band_count)
    distortion = np.stack([np.zeros_like(keystone), keystone], axis=-1)
    parameters = SmileKeystone(band_centres=(600e-9, 900e-9, 1200e-9, 1500e-9), dark_reference=0.0,
                               white_reference=1.0, band_fwhm=(30e-9,) * band_count, smile_keystone_map=distortion)
    frame = observe_smile_keystone(parameters, spatial_ramp(True))
    position = np.arange(PIXEL_COUNT)[:, None] + keystone
    np.testing.assert_allclose(frame, 0.1 + 0.8 * position / (PIXEL_COUNT - 1), rtol=0, atol=1e-9)


# --- fallback chain: extra parameters at neutral equal the base rung --------------------------------------------------

@pytest.mark.parametrize("seed", SEEDS)
def test_zero_band_width_is_m0_bands(seed):
    """M1.band_widths -> M0.bands: band_fwhm = 0 is a band sampling the scene at its centre."""
    truth = sealed_truth(seed)
    zero_width = dataclasses.replace(band_widths_of(truth), band_fwhm=(0.0,) * len(truth["band_centres"]))
    for scene in calibration_scenes():
        np.testing.assert_allclose(observe_band_widths(zero_width, scene), observe_bands(bands_of(truth), scene),
                                   rtol=0, atol=1e-9)


@pytest.mark.parametrize("seed", SEEDS)
def test_a_zero_distortion_map_is_m1_band_widths(seed):
    """M2.smile_keystone -> M1.band_widths: no smile, no keystone is the base rung exactly; and at zero width too,
    all the way down to M0.bands."""
    truth = sealed_truth(seed)
    undistorted = smile_keystone_of(truth, distortion=np.zeros_like(truth["smile_keystone_map"]))
    for scene in calibration_scenes():
        np.testing.assert_allclose(observe_smile_keystone(undistorted, scene),
                                   observe_band_widths(band_widths_of(truth), scene), rtol=0, atol=1e-9)
    bottom = dataclasses.replace(undistorted, band_fwhm=(0.0,) * len(truth["band_centres"]))
    scene = uniform_scene(spectral_cosine(80e-9, 1.1))
    np.testing.assert_allclose(observe_smile_keystone(bottom, scene), observe_bands(bands_of(truth), scene),
                               rtol=0, atol=1e-9)


def test_a_real_distortion_changes_the_frame():
    """M2.smile_keystone: guards the fallback test above against a rung that ignores its map."""
    truth = sealed_truth(SEEDS[0])
    for scene in (uniform_scene(spectral_ramp(True)), spatial_ramp(True)):
        moved = observe_smile_keystone(smile_keystone_of(truth), scene)
        still = observe_band_widths(band_widths_of(truth), scene)
        assert np.max(np.abs(moved - still)) > 10.0  # DN


# --- hidden-truth recovery -------------------------------------------------------------------------------------------

@pytest.mark.parametrize("seed", SEEDS)
def test_fit_bands_recovers_sealed_m0_parameters(seed):
    """M0.bands: sealed centres, dark and white frames come back from noisy frames of the calibration scenes."""
    truth = sealed_truth(seed)
    scenes, frames = simulate(observe_bands, bands_of(truth), seed)
    fitted = fit_bands(scenes, frames)
    assert isinstance(fitted, Bands)
    # WHY 0.5 nm: a 0.5 DN read noise over >= 1800 DN of gain, averaged over 8 pixels x 8 repeats x 2 ramps, puts a
    # centre within ~0.02 nm of truth on a 2700 nm ramp; 0.5 nm is 25x that and still 1/300 of the narrowest spacing.
    np.testing.assert_allclose(fitted.band_centres, truth["band_centres"], rtol=0, atol=0.5 * NM)
    # WHY 1 DN: each reference is pinned by 8 repeats of its own tile at 0.5 DN noise (std ~0.18 DN); 1 DN is > 5 sigma.
    np.testing.assert_allclose(np.broadcast_to(fitted.dark_reference, truth["dark_reference"].shape),
                               truth["dark_reference"], rtol=0, atol=1.0)
    np.testing.assert_allclose(np.broadcast_to(fitted.white_reference, truth["white_reference"].shape),
                               truth["white_reference"], rtol=0, atol=1.0)


@pytest.mark.parametrize("seed", SEEDS)
def test_fit_band_widths_recovers_sealed_m1_parameters(seed):
    """M1.band_widths: the cosines' lost amplitude carries each band's width; centres and references as at M0."""
    truth = sealed_truth(seed)
    scenes, frames = simulate(observe_band_widths, band_widths_of(truth), seed)
    fitted = fit_band_widths(scenes, frames)
    assert isinstance(fitted, BandWidths)
    np.testing.assert_allclose(fitted.band_centres, truth["band_centres"], rtol=0, atol=0.5 * NM)
    # WHY 3 % or 0.5 nm: the 160 and 320 nm cosines keep >= 60 % of their amplitude for every sealed width, so
    # 0.5 DN noise pooled over 64 frames moves a width by well under 1 %; 3 % still tells 10 nm from 10.5 nm.
    np.testing.assert_allclose(fitted.band_fwhm, truth["band_fwhm"], rtol=0.03, atol=0.5 * NM)
    np.testing.assert_allclose(np.broadcast_to(fitted.dark_reference, truth["dark_reference"].shape),
                               truth["dark_reference"], rtol=0, atol=1.0)
    np.testing.assert_allclose(np.broadcast_to(fitted.white_reference, truth["white_reference"].shape),
                               truth["white_reference"], rtol=0, atol=1.0)


@pytest.mark.parametrize("seed", SEEDS)
def test_fit_smile_keystone_recovers_a_sealed_m2_map_given_its_base(seed):
    """M2.smile_keystone: the spectral ramps carry each pixel-band's smile, the spatial ramps its keystone."""
    truth = sealed_truth(seed)
    scenes, frames = simulate(observe_smile_keystone, smile_keystone_of(truth), seed)
    fitted = fit_smile_keystone(scenes, frames, band_widths_of(truth))
    assert isinstance(fitted, SmileKeystone)
    distortion = np.asarray(fitted.smile_keystone_map, dtype=float)
    assert distortion.shape == truth["smile_keystone_map"].shape
    # WHY 0.01 band px: a smile is read per pixel-band from 8 repeats x 2 ramps; 0.5 DN on >= 1800 DN of gain is
    # ~0.2 nm of centre on a 2700 nm ramp, <= 0.002 band px at >= 150 nm spacing; 0.01 is 5x that, 1/30 of the range.
    np.testing.assert_allclose(distortion[..., 0], truth["smile_keystone_map"][..., 0], rtol=0, atol=0.01)
    # WHY 0.01 scene px: the 0.8-over-7-pixels spatial ramp turns 0.5 DN on >= 1800 DN into ~0.002 px per repeat set;
    # 0.01 px is 5x that, 1/50 of the sealed range.
    np.testing.assert_allclose(distortion[..., 1], truth["smile_keystone_map"][..., 1], rtol=0, atol=0.01)
    # the base rung's parameters ride through unchanged
    np.testing.assert_allclose(fitted.band_centres, truth["band_centres"], rtol=0, atol=1e-15)
    np.testing.assert_allclose(fitted.band_fwhm, truth["band_fwhm"], rtol=0, atol=1e-15)


def test_a_fit_reads_the_frames_not_a_default():
    """Guards the recovery tests: a different sealed truth fits to different parameters."""
    first, second = sealed_truth(SEEDS[0]), sealed_truth(SEEDS[1])
    fitted_first = fit_bands(*simulate(observe_bands, bands_of(first), SEEDS[0]))
    fitted_second = fit_bands(*simulate(observe_bands, bands_of(second), SEEDS[1]))
    assert np.max(np.abs(np.asarray(fitted_first.band_centres) - np.asarray(fitted_second.band_centres))) > 10 * NM
