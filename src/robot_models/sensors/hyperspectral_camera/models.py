"""The hyperspectral camera's rungs M0.bands, M1.band_widths and M2.smile_keystone as runnable reference code.

The ladder (``sensors/hyperspectral_camera/ladder.py``, PEP 0004 §5.9) declares each rung's parameters and equation;
this module runs them. One frame is one scan line: ``pixels`` along the line by ``B`` spectral bands, in DN.

    import numpy as np
    from robot_models.sensors.hyperspectral_camera.models import Bands, SpectralScene, observe_bands, reflectance

    wavelengths_m = np.linspace(400e-9, 1000e-9, 601)                   # 1 nm grid
    scene = SpectralScene(wavelengths_m=wavelengths_m,                  # 2 pixels: a grey tile and a red-edge leaf
                          reflectance=np.stack([np.full(601, 0.5), np.where(wavelengths_m < 700e-9, 0.05, 0.6)]))
    camera = Bands(band_centres=(500e-9, 900e-9), dark_reference=10.0, white_reference=4010.0)
    frame = observe_bands(camera, scene)          # true reflectance -> counts [DN], shape (pixels, B)
    print(reflectance(camera, frame))             # counts -> reflectance, the ladder's equation: [[0.5 0.5] [0.05 0.6]]

Each rung is a frozen parameters dataclass (fields = the rung's cumulative ``adds``, base rung first, SI units), a pure
forward model ``observe_<rung>(parameters, scene) -> frame``, and a fit ``fit_<rung>(scenes, frames, ...)`` that
recovers the parameters from frames of known scenes (a lab calibration: dark and white tiles, spectral ramps and
cosines, spatial ramps; Burger 2011, Mouroulis 2000).

Runtime dependencies: numpy and the standard library only.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import Union

import numpy as np

__all__ = [
    "BandWidths",
    "Bands",
    "SmileKeystone",
    "SpectralScene",
    "band_response",
    "fit_band_widths",
    "fit_bands",
    "fit_smile_keystone",
    "observe_band_widths",
    "observe_bands",
    "observe_smile_keystone",
    "reflectance",
]

FWHM_TO_SIGMA = 1.0 / (2.0 * math.sqrt(2.0 * math.log(2.0)))
"""A Gaussian's standard deviation per unit of its full width at half maximum."""

NM = 1e-9


# --- data types ------------------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class SpectralScene:
    """What one scan line looks at: ``reflectance[p]`` is pixel p's reflectance spectrum sampled on ``wavelengths_m``.

    ``wavelengths_m``: 1-D, increasing, evenly spaced grid (W,) [m]. ``reflectance``: (pixels, W) [unitless].
    """

    wavelengths_m: np.ndarray
    reflectance: np.ndarray


@dataclass(frozen=True)
class Bands:
    """M0.bands: ideal bands, each sampling the spectrum at its centre, and the references that turn counts into
    reflectance. ``band_centres`` (B,) [m]; ``dark_reference``/``white_reference`` a float or broadcastable to
    (pixels, B) [DN]."""

    band_centres: Sequence[float]
    dark_reference: float | np.ndarray
    white_reference: float | np.ndarray


@dataclass(frozen=True)
class BandWidths:
    """M1.band_widths: M0.bands plus each band's Gaussian response, ``band_fwhm`` (B,) [m]."""

    band_centres: Sequence[float]
    dark_reference: float | np.ndarray
    white_reference: float | np.ndarray
    band_fwhm: Sequence[float]


@dataclass(frozen=True)
class SmileKeystone:
    """M2.smile_keystone: M1.band_widths plus the distortion map (pixels, B, 2) [px]: ``[..., 0]`` smile (shift along
    the band axis, band-index px), ``[..., 1]`` keystone (shift of where the band looks along the line, scene px)."""

    band_centres: Sequence[float]
    dark_reference: float | np.ndarray
    white_reference: float | np.ndarray
    band_fwhm: Sequence[float]
    smile_keystone_map: np.ndarray


Parameters = Union[Bands, BandWidths, SmileKeystone]


# --- shared numerics -------------------------------------------------------------------------------------------------

def _bracket(grid_m: np.ndarray, centres_m: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """M0.bands: for each centre (N,), the grid samples either side of it (``lower``, ``upper``, indices) and how far
    along it sits (``fraction``, 0 at lower, 1 at upper); clamped at the grid ends like ``np.interp``."""
    centres = np.clip(np.asarray(centres_m, dtype=float), grid_m[0], grid_m[-1])
    upper = np.clip(np.searchsorted(grid_m, centres, side="right"), 1, grid_m.size - 1)
    lower = upper - 1
    fraction = (centres - grid_m[lower]) / (grid_m[upper] - grid_m[lower])
    return lower, upper, fraction


def _sample_at(spectra: np.ndarray, grid_m: np.ndarray, centres_m: np.ndarray) -> np.ndarray:
    """Linear interpolation of each row of ``spectra`` (N, W) at its own wavelength ``centres_m`` (N,), clamped at
    the grid ends like ``np.interp``."""
    lower, upper, fraction = _bracket(grid_m, centres_m)
    rows = np.arange(spectra.shape[0])
    return (1.0 - fraction) * spectra[rows, lower] + fraction * spectra[rows, upper]


def _interpolation_weights(grid_m: np.ndarray, centres_m: np.ndarray) -> np.ndarray:
    """M0.bands as a response (N, W): the weights that read a spectrum on ``grid_m`` by linear interpolation at each
    centre, (1 - fraction) on the sample below and fraction on the one above; exactly 1 on a sample when the centre
    is one. ``weights @ spectrum`` is ``_sample_at``'s reading."""
    lower, upper, fraction = _bracket(grid_m, centres_m)
    weights = np.zeros((lower.size, grid_m.size))
    rows = np.arange(lower.size)
    weights[rows, lower] += 1.0 - fraction
    weights[rows, upper] += fraction
    return weights


def _gaussian(squared_distance_m2: np.ndarray, fwhm_m: np.ndarray | float) -> np.ndarray:
    """M1.band_widths' one Gaussian, peak 1: exp(-d^2 / (2 s^2)), s = band_fwhm / (2 sqrt(2 ln 2)), so it is
    exactly 0.5 at d = band_fwhm / 2. ``fwhm_m`` broadcasts against ``squared_distance_m2``; it must be > 0.

    WHY one helper: the response, the forward model's weights and the fit's FFT kernel all used to spell this out;
    one formula means they cannot drift apart."""
    sigma = np.asarray(fwhm_m, dtype=float) * FWHM_TO_SIGMA
    return np.exp(-np.asarray(squared_distance_m2, dtype=float) / (2.0 * sigma * sigma))


def _gaussian_weights(grid_m: np.ndarray, centres_m: np.ndarray, fwhm_m: np.ndarray) -> np.ndarray:
    """M1.band_widths: unnormalised Gaussian weights (N, W) of each band about its centre.

    WHY shift the exponent by its smallest value: a band narrower than the grid step would otherwise underflow to all
    zeros; the shift cancels in the normalised mean, so the result is unchanged where it was representable.
    """
    squared_distance = (grid_m[None, :] - np.asarray(centres_m, dtype=float)[:, None]) ** 2
    shifted = squared_distance - squared_distance.min(axis=1, keepdims=True)
    return _gaussian(shifted, np.asarray(fwhm_m, dtype=float)[:, None])


def _band_mean(spectra: np.ndarray, grid_m: np.ndarray, centres_m: np.ndarray, fwhm_m: np.ndarray) -> np.ndarray:
    """What each band reads of its own row of ``spectra`` (N, W): the Gaussian-weighted mean over the grid samples
    (M1.band_widths), or the spectrum at the centre where the width is 0 (the M0.bands fallback)."""
    centres = np.asarray(centres_m, dtype=float)
    fwhm = np.asarray(fwhm_m, dtype=float)
    result = _sample_at(spectra, grid_m, centres)
    wide = fwhm > 0.0
    if np.any(wide):
        weights = _gaussian_weights(grid_m, centres[wide], fwhm[wide])
        result[wide] = np.sum(weights * spectra[wide], axis=1) / np.sum(weights, axis=1)
    return result


def _one_band_mean(spectra: np.ndarray, grid_m: np.ndarray, centre_m: float, fwhm_m: float) -> np.ndarray:
    """``_band_mean`` for one band read over many rows (N, W): one weight vector shared by every row."""
    if fwhm_m <= 0.0:
        return _sample_at(spectra, grid_m, np.full(spectra.shape[0], centre_m))
    weights = _gaussian_weights(grid_m, np.array([centre_m]), np.array([fwhm_m]))[0]
    return spectra @ (weights / weights.sum())


def _references(parameters: Parameters, shape: tuple[int, int]) -> tuple[np.ndarray, np.ndarray]:
    dark = np.broadcast_to(np.asarray(parameters.dark_reference, dtype=float), shape)
    white = np.broadcast_to(np.asarray(parameters.white_reference, dtype=float), shape)
    return dark, white


def _counts(parameters: Parameters, scene_reflectance: np.ndarray) -> np.ndarray:
    """M0.bands, read backwards: DN = dark + (white - dark) R."""
    dark, white = _references(parameters, scene_reflectance.shape)
    return dark + (white - dark) * scene_reflectance


def reflectance(parameters: Parameters, frame: np.ndarray) -> np.ndarray:
    """M0.bands: R = (DN - dark_reference) / (white_reference - dark_reference), per pixel and band. Any rung's
    parameters work: they all carry M0's references."""
    counts = np.asarray(frame, dtype=float)
    dark, white = _references(parameters, counts.shape)
    return (counts - dark) / (white - dark)


# --- forward models --------------------------------------------------------------------------------------------------

def observe_bands(parameters: Bands, scene: SpectralScene) -> np.ndarray:
    """M0.bands: band b of pixel p reads the scene's reflectance at ``band_centres[b]`` (linear between grid samples).
    Returns the frame (pixels, B) [DN]."""
    centres = np.asarray(parameters.band_centres, dtype=float)
    return observe_band_widths(BandWidths(tuple(centres), parameters.dark_reference, parameters.white_reference,
                                          (0.0,) * centres.size), scene)


def band_response(parameters: BandWidths, wavelengths_m: Sequence[float] | np.ndarray) -> np.ndarray:
    """M1.band_widths: each band's spectral response on ``wavelengths_m`` (W,) [m], peak-normalised to 1 at its centre:
    exp(-(l - c)^2 / (2 s^2)), s = band_fwhm / (2 sqrt(2 ln 2)), so it is exactly 0.5 at c +- band_fwhm/2.
    A band_fwhm of 0 is M0.bands: the linear-interpolation weights of the centre on ``wavelengths_m`` (then
    increasing), 1 on a sample when the centre is one, split between the two neighbours when it falls between
    (clamped to the end sample past either end, like ``np.interp``). Returns (B, W) [unitless].

    WHY peak- not area-normalised: ``observe_band_widths`` divides by the summed weights itself, so the shape is what
    the ladder declares; a peak of 1 makes the half-maximum check read directly off the curve.
    WHY interpolation weights at width 0, not an exact-equality delta: the M0.bands forward model reads between grid
    samples linearly, and a delta would be all zeros for an off-grid centre (nan once normalised), so the response
    would disagree with the model it names.
    """
    wavelengths = np.atleast_1d(np.asarray(wavelengths_m, dtype=float))
    centres = np.asarray(parameters.band_centres, dtype=float)
    fwhm = np.asarray(parameters.band_fwhm, dtype=float)
    response = np.empty((centres.size, wavelengths.size))
    wide = fwhm > 0.0
    response[wide] = _gaussian((wavelengths[None, :] - centres[wide, None]) ** 2, fwhm[wide, None])
    if not np.all(wide):
        response[~wide] = _interpolation_weights(wavelengths, centres[~wide])
    return response


def observe_band_widths(parameters: BandWidths, scene: SpectralScene) -> np.ndarray:
    """M1.band_widths: each band reads the Gaussian-weighted mean of the spectrum about its centre,
    sum(w_i R(l_i)) / sum(w_i), w_i = exp(-(l_i - c)^2 / (2 s^2)), s = band_fwhm / (2 sqrt(2 ln 2)).
    A band_fwhm of 0 is M0.bands. Returns the frame (pixels, B) [DN]."""
    grid = np.asarray(scene.wavelengths_m, dtype=float)
    spectra = np.asarray(scene.reflectance, dtype=float)
    centres = np.asarray(parameters.band_centres, dtype=float)
    fwhm = np.asarray(parameters.band_fwhm, dtype=float)
    pixel_count, band_count = spectra.shape[0], centres.size
    # one row per (pixel, band), so every band reads every pixel through its own response
    rows = np.repeat(spectra, band_count, axis=0)
    seen = _band_mean(rows, grid, np.tile(centres, pixel_count), np.tile(fwhm, pixel_count))
    return _counts(parameters, seen.reshape(pixel_count, band_count))


def _along_line(values: np.ndarray, position: np.ndarray) -> np.ndarray:
    """M2.smile_keystone: ``values`` (pixels, ...) read at fractional pixel ``position`` (N,), linear between
    neighbouring pixels and extended linearly past the first and last pixel. Returns (N, ...)."""
    pixel_count = values.shape[0]
    if pixel_count == 1:
        return np.repeat(values, position.size, axis=0)
    lower = np.clip(np.floor(position).astype(int), 0, pixel_count - 2)
    fraction = (position - lower).reshape((-1,) + (1,) * (values.ndim - 1))
    return (1.0 - fraction) * values[lower] + fraction * values[lower + 1]


def _centre_at_band_index(centres_m: np.ndarray, band_index: np.ndarray) -> np.ndarray:
    """M2.smile_keystone: band_centres at fractional band index, linear between bands and extended linearly past the
    end bands. WHY linear extension: a smile at an edge band moves its centre by the neighbouring spacing, not to a
    clamp, so edge bands distort like inner ones."""
    if centres_m.size == 1:
        return np.full(np.shape(band_index), centres_m[0])
    lower = np.clip(np.floor(band_index).astype(int), 0, centres_m.size - 2)
    return centres_m[lower] + (band_index - lower) * (centres_m[lower + 1] - centres_m[lower])


def observe_smile_keystone(parameters: SmileKeystone, scene: SpectralScene) -> np.ndarray:
    """M2.smile_keystone: pixel p's band b looks at line position p + keystone[p, b], through a Gaussian of
    band_fwhm[b] about the centre at band index b + smile[p, b]. A zero map is M1.band_widths.
    Returns the frame (pixels, B) [DN]."""
    grid = np.asarray(scene.wavelengths_m, dtype=float)
    spectra = np.asarray(scene.reflectance, dtype=float)
    centres = np.asarray(parameters.band_centres, dtype=float)
    fwhm = np.asarray(parameters.band_fwhm, dtype=float)
    pixel_count, band_count = spectra.shape[0], centres.size
    distortion = np.broadcast_to(np.asarray(parameters.smile_keystone_map, dtype=float),
                                 (pixel_count, band_count, 2))
    seen = np.empty((pixel_count, band_count))
    pixels = np.arange(pixel_count, dtype=float)
    # WHY one band at a time: a (pixels, B, W) cube of resampled spectra is large for a real sensor; per band it is
    # (pixels, W).
    for band in range(band_count):
        looked_at = _along_line(spectra, pixels + distortion[:, band, 1])
        band_centre = _centre_at_band_index(centres, band + distortion[:, band, 0])
        seen[:, band] = _band_mean(looked_at, grid, band_centre, np.full(pixel_count, fwhm[band]))
    return _counts(parameters, seen)


# --- fits ------------------------------------------------------------------------------------------------------------

def _grouped(scenes: Sequence[SpectralScene], frames: Sequence[np.ndarray]) -> tuple[list[SpectralScene], np.ndarray]:
    """The distinct scenes (by identity, in first-seen order) and the mean frame of each (S, pixels, B).
    WHY by identity: a calibration repeats the same scene object once per repeat frame; averaging the repeats
    first keeps every fit's cost the same while cutting its work by the repeat count."""
    if len(scenes) != len(frames):
        raise ValueError(f"{len(scenes)} scenes but {len(frames)} frames")
    order: dict[int, int] = {}
    distinct: list[SpectralScene] = []
    sums: list[np.ndarray] = []
    counts: list[int] = []
    for scene, frame in zip(scenes, frames):
        key = id(scene)
        if key not in order:
            order[key] = len(distinct)
            distinct.append(scene)
            sums.append(np.zeros_like(np.asarray(frame, dtype=float)))
            counts.append(0)
        sums[order[key]] = sums[order[key]] + np.asarray(frame, dtype=float)
        counts[order[key]] += 1
    return distinct, np.stack([total / count for total, count in zip(sums, counts)])


def _fit_references(scenes: Sequence[SpectralScene], frames: Sequence[np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
    """M0.bands' references, per pixel and band, by least squares of DN = dark + (white - dark) R over every frame
    whose pixel sees a spectrally flat spectrum. WHY flat only: there R does not depend on a band's centre or width,
    so the references fit before (and independently of) the bands; dark and white tiles and spatial ramps qualify."""
    frame_shape = np.asarray(frames[0]).shape
    flat_value = np.full((len(scenes), frame_shape[0]), np.nan)
    for index, scene in enumerate(scenes):
        spectra = np.asarray(scene.reflectance, dtype=float)
        flat = np.ptp(spectra, axis=1) <= 1e-12
        flat_value[index, flat] = spectra[flat, 0]
    counts = np.asarray(frames, dtype=float)                       # (N, pixels, B)
    dark = np.empty(frame_shape)
    white = np.empty(frame_shape)
    for pixel in range(frame_shape[0]):
        usable = ~np.isnan(flat_value[:, pixel])
        light = flat_value[usable, pixel]
        if usable.sum() < 2 or np.ptp(light) <= 0.0:
            raise ValueError(f"pixel {pixel}: references need frames of at least two spectrally flat reflectances")
        design = np.stack([1.0 - light, light], axis=1)            # DN = dark (1 - R) + white R
        solution, *_ = np.linalg.lstsq(design, counts[usable, pixel, :], rcond=None)
        dark[pixel], white[pixel] = solution[0], solution[1]
    return dark, white


def _measured_rows(scenes: Sequence[SpectralScene], mean_frames: np.ndarray, dark: np.ndarray,
                   white: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Every (scene, pixel) as one row: its spectrum (rows, W), its measured reflectance per band (rows, B), and the
    shared wavelength grid."""
    grid = np.asarray(scenes[0].wavelengths_m, dtype=float)
    for scene in scenes:
        if not np.array_equal(np.asarray(scene.wavelengths_m, dtype=float), grid):
            raise ValueError("every calibration scene must share one wavelength grid")
    spectra = np.concatenate([np.asarray(scene.reflectance, dtype=float) for scene in scenes])
    measured = ((mean_frames - dark) / (white - dark)).reshape(-1, dark.shape[1])
    return spectra, measured, grid


def _levenberg_marquardt(residuals: Callable[[np.ndarray], np.ndarray], start: np.ndarray, steps: np.ndarray,
                         iterations: int = 50) -> np.ndarray:
    """Least squares by Levenberg-Marquardt with a forward-difference Jacobian (``steps`` per parameter). A few
    parameters at a time, so this stays a small numpy loop instead of a solver dependency."""
    current = np.asarray(start, dtype=float)
    current_residuals = residuals(current)
    cost = float(current_residuals @ current_residuals)
    damping = 1e-3
    for _ in range(iterations):
        jacobian = np.stack([(residuals(current + step * unit) - current_residuals) / step
                             for step, unit in zip(steps, np.eye(current.size))], axis=1)
        normal = jacobian.T @ jacobian
        gradient = jacobian.T @ current_residuals
        improved = False
        for _ in range(20):
            try:
                update = -np.linalg.solve(normal + damping * np.diag(np.diag(normal) + 1e-30), gradient)
            except np.linalg.LinAlgError:
                damping *= 10.0
                continue
            candidate = current + update
            candidate_residuals = residuals(candidate)
            candidate_cost = float(candidate_residuals @ candidate_residuals)
            if candidate_cost < cost:
                converged = cost - candidate_cost <= 1e-14 * max(cost, 1e-300)
                current, current_residuals, cost = candidate, candidate_residuals, candidate_cost
                damping = max(damping / 10.0, 1e-12)
                improved = True
                break
            damping *= 10.0
        if not improved or converged or np.all(np.abs(update) < 1e-3 * steps):
            break
    return current


def _best_centre_at_zero_width(spectra: np.ndarray, measured: np.ndarray, grid: np.ndarray) -> np.ndarray:
    """M0.bands: each band's centre by exact least squares over the piecewise-linear spectra. Between two grid
    samples the prediction is linear in the centre, so the cost is a parabola there; its clipped minimum in every
    interval, and the least of those, is the global minimum. Returns (B,) [m]."""
    start = spectra[:, :-1]                                         # (rows, W-1)
    rise = spectra[:, 1:] - start
    centres = np.empty(measured.shape[1])
    for band in range(measured.shape[1]):
        offset = measured[:, band, None] - start
        curvature = np.sum(rise * rise, axis=0)
        fraction = np.where(curvature > 0.0, np.sum(offset * rise, axis=0) / np.where(curvature > 0, curvature, 1.0),
                            0.0)
        fraction = np.clip(fraction, 0.0, 1.0)
        cost = np.sum((offset - fraction * rise) ** 2, axis=0)
        best = int(np.argmin(cost))
        centres[band] = grid[best] + fraction[best] * (grid[best + 1] - grid[best])
    return centres


def fit_bands(scenes: Sequence[SpectralScene], frames: Sequence[np.ndarray]) -> Bands:
    """M0.bands: recover band_centres, dark_reference and white_reference from frames of known scenes.

    The references come from the spectrally flat scenes (where R does not depend on a centre); each band's centre is
    then the exact least-squares centre of the measured reflectances over every scene and pixel.
    """
    dark, white = _fit_references(scenes, frames)
    distinct, mean_frames = _grouped(scenes, frames)
    spectra, measured, grid = _measured_rows(distinct, mean_frames, dark, white)
    centres = _best_centre_at_zero_width(spectra, measured, grid)
    return Bands(band_centres=tuple(float(centre) for centre in centres), dark_reference=dark, white_reference=white)


def _smoothed_on_grid(spectra: np.ndarray, grid_step_m: float, fwhm_m: float) -> np.ndarray:
    """M1.band_widths at every grid node at once: the normalised Gaussian mean of each row with the centre on a grid
    sample, by FFT convolution (the edge-truncated weights normalised by the same convolution of ones)."""
    if fwhm_m <= 0.0:
        return spectra
    width = spectra.shape[1]
    offsets = np.arange(-(width - 1), width) * grid_step_m
    kernel = _gaussian(offsets ** 2, fwhm_m)
    size = 1 << int(math.ceil(math.log2(3 * width)))
    kernel_spectrum = np.fft.rfft(kernel, size)
    padded = np.concatenate([spectra, np.ones((1, width))])
    convolved = np.fft.irfft(np.fft.rfft(padded, size, axis=1) * kernel_spectrum, size, axis=1)
    convolved = convolved[:, width - 1:2 * width - 1]
    return convolved[:-1] / convolved[-1]


# WHY these candidate widths: generic's band_fwhm range is 0.1-500 nm; a log spacing of ~10 % keeps every true width
# within the basin the Levenberg-Marquardt refinement converges from, and 0 keeps M0.bands in reach.
_CANDIDATE_FWHM_M = np.concatenate([[0.0], np.geomspace(0.1, 500.0, 90)]) * NM


def fit_band_widths(scenes: Sequence[SpectralScene], frames: Sequence[np.ndarray]) -> BandWidths:
    """M1.band_widths: recover band_centres, band_fwhm and the references from frames of known scenes.

    The references are fit as at M0 (a band's width passes a flat spectrum unchanged). Each band's (centre, width)
    then minimises the squared reflectance error over every scene and pixel: first a search over every grid sample
    and a log ladder of widths, then Levenberg-Marquardt on the exact M1 equation. WHY search first: the cosine
    calibration spectra make the cost ripple with the centre, so a local refinement from a guess can stall.
    """
    dark, white = _fit_references(scenes, frames)
    distinct, mean_frames = _grouped(scenes, frames)
    spectra, measured, grid = _measured_rows(distinct, mean_frames, dark, white)
    grid_step = float(grid[1] - grid[0])
    band_count = measured.shape[1]
    best_cost = np.full(band_count, np.inf)
    best_start = np.zeros((band_count, 2))
    for fwhm in _CANDIDATE_FWHM_M:
        smoothed = _smoothed_on_grid(spectra, grid_step, float(fwhm))          # (rows, W)
        for band in range(band_count):
            cost = np.sum((measured[:, band, None] - smoothed) ** 2, axis=0)
            node = int(np.argmin(cost))
            if cost[node] < best_cost[band]:
                best_cost[band] = cost[node]
                best_start[band] = (grid[node], fwhm)
    centres = np.empty(band_count)
    widths = np.empty(band_count)
    for band in range(band_count):
        def residuals(parameters_nm: np.ndarray, band: int = band) -> np.ndarray:
            centre_m, fwhm_m = parameters_nm[0] * NM, abs(parameters_nm[1]) * NM
            predicted = _one_band_mean(spectra, grid, centre_m, fwhm_m)
            return predicted - measured[:, band]

        # WHY nanometres inside the solver: centre and width are both ~1e-7 m, and a Jacobian in metres would be
        # ~1e7 per unit, badly scaled against the damping.
        solution = _levenberg_marquardt(residuals, best_start[band] / NM, steps=np.array([1e-3, 1e-3]))
        centres[band], widths[band] = solution[0] * NM, abs(solution[1]) * NM
    return BandWidths(band_centres=tuple(float(centre) for centre in centres), dark_reference=dark,
                      white_reference=white, band_fwhm=tuple(float(width) for width in widths))


# WHY these search brackets: a working spectrograph's smile and keystone are sub-pixel (Mouroulis 2000); +-1 band px
# and +-2 scene px hold that with margin, and the smile step (1/500 band px) stays well inside one ripple of the
# narrowest calibration cosine for any band spacing the bands could have.
_SMILE_SEARCH_PX = np.linspace(-1.0, 1.0, 1001)
_KEYSTONE_SEARCH_PX = np.linspace(-2.0, 2.0, 401)


def fit_smile_keystone(scenes: Sequence[SpectralScene], frames: Sequence[np.ndarray],
                       base: BandWidths) -> SmileKeystone:
    """M2.smile_keystone: recover the distortion map (pixels, B, 2) given the base rung M1.band_widths.

    The base's centres, widths and references pass through unchanged. WHY: a smile common to every pixel cannot be
    told apart from moved band_centres, so the map is only identifiable with the base held (the ladder's fit order).
    Each pixel-band's (smile, keystone) minimises the squared reflectance error over every scene: a search over smile,
    then over keystone, then Levenberg-Marquardt on the exact M2 equation.
    """
    distinct, mean_frames = _grouped(scenes, frames)
    grid = np.asarray(distinct[0].wavelengths_m, dtype=float)
    pixel_count, band_count = mean_frames.shape[1], mean_frames.shape[2]
    dark, white = _references(base, (pixel_count, band_count))
    measured = (mean_frames - dark) / (white - dark)                            # (S, pixels, B)
    spectra = np.stack([np.asarray(scene.reflectance, dtype=float) for scene in distinct])  # (S, pixels, W)
    scene_count = spectra.shape[0]
    centres = np.asarray(base.band_centres, dtype=float)
    fwhm = np.asarray(base.band_fwhm, dtype=float)
    distortion = np.zeros((pixel_count, band_count, 2))

    for band in range(band_count):
        # every pixel-band of this band shares the candidate centres, so their responses are computed once
        smile_centres = _centre_at_band_index(centres, band + _SMILE_SEARCH_PX)
        if fwhm[band] > 0.0:
            weights = _gaussian_weights(grid, smile_centres, np.full(smile_centres.size, fwhm[band]))
            weights /= weights.sum(axis=1, keepdims=True)
        for pixel in range(pixel_count):
            own = spectra[:, pixel, :]                                          # keystone 0: the pixel itself
            if fwhm[band] > 0.0:
                predicted = weights @ own.T                                     # (candidates, S)
            else:
                predicted = np.stack([np.interp(smile_centres, grid, row) for row in own], axis=1)
            smile = _SMILE_SEARCH_PX[int(np.argmin(np.sum((predicted - measured[None, :, pixel, band]) ** 2,
                                                          axis=1)))] if band_count > 1 else 0.0
            centre = _centre_at_band_index(centres, np.array([band + smile]))[0]
            # the band reads every scene pixel at this centre; keystone then moves along the line linearly
            per_pixel = _one_band_mean(spectra.reshape(-1, grid.size), grid, centre,
                                       fwhm[band]).reshape(scene_count, pixel_count)
            along = _along_line(per_pixel.T, pixel + _KEYSTONE_SEARCH_PX)        # (candidates, S)
            keystone = _KEYSTONE_SEARCH_PX[int(np.argmin(np.sum((along - measured[None, :, pixel, band]) ** 2,
                                                                axis=1)))]

            def residuals(shift_px: np.ndarray, band: int = band, pixel: int = pixel) -> np.ndarray:
                band_centre = _centre_at_band_index(centres, np.array([band + shift_px[0]]))[0]
                looked_at = _along_line(np.moveaxis(spectra, 1, 0), np.array([pixel + shift_px[1]]))[0]  # (S, W)
                predicted = _one_band_mean(looked_at, grid, band_centre, fwhm[band])
                return predicted - measured[:, pixel, band]

            solution = _levenberg_marquardt(residuals, np.array([smile, keystone]), steps=np.array([1e-5, 1e-5]))
            if band_count == 1:
                solution[0] = 0.0
            distortion[pixel, band] = solution
    return SmileKeystone(band_centres=base.band_centres, dark_reference=base.dark_reference,
                         white_reference=base.white_reference, band_fwhm=base.band_fwhm,
                         smile_keystone_map=distortion)
