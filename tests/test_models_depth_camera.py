"""Frozen acceptance ruler for robot_models.sensors.rgbd.models: the depth_camera ladder's runnable rungs.

Spec: src/robot_models/sensors/rgbd/ladder.py (PEP 0004 §5.8). Rungs covered: M0.stereo, M1.disparity_noise,
M2.depth_bias. Every rung maps a TRUE depth (metres, along the optical axis) to what the camera REPORTS: the depth
image, in integer depth units (metres = units · depth_scale).

    M0.stereo           d = stereo_focal_length·baseline/z_true;  z = stereo_focal_length·baseline/d;
                        reported units = round(z/depth_scale)
    M1.disparity_noise  the same, with d + N(0, subpixel_sigma²) in place of d
                        (first order: σ_z = z²·subpixel_sigma/(stereo_focal_length·baseline))
    M2.depth_bias       the camera's (noise-free) depth z satisfies z_true = z + b(u, v, z); M1's noise is then
                        applied to the disparity of z

The bias shape this API pins (the ladder leaves b's form open; this is the contract), with u_px, v_px the pixel's
offset from the principal point and depth_bias_coeffs = (c0, c1, c2, c3, c4), missing trailing coefficients = 0:

    b(u, v, z) = c0 + c1·z + c2·z² + (c3·u + c4·v)·z

WHY this shape: an offset plus a depth polynomial is the "grows with depth" part (Herrera 2012's bias rises with z),
and the (u, v)·z tilt is the smallest term that "varies over the image" without knowing the image size.

The implementer may not edit this file. A rung that cannot meet it is reported FAIL, never loosened here.
"""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest

from robot_models.generic import generic
from robot_models.sensors.rgbd.ladder import LADDER
from robot_models.sensors.rgbd.models import (
    DepthBias,
    DisparityNoise,
    StereoDepth,
    biased_depth,
    depth_bias_m,
    depth_from_disparity,
    depth_sigma_m,
    disparity_from_depth,
    fit_depth_bias,
    fit_disparity_noise,
    fit_stereo,
    noisy_depth,
    stereo_depth,
)

SEEDS = (0, 1, 2)
GENERIC = generic("depth_camera")
NEUTRAL_POSE = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))


# --- helpers -----------------------------------------------------------------------------------------------------------

def _rung_names(key: str) -> set[str]:
    """Every canonical parameter a rung reads: its own `adds` plus its base chain's (the ladder fallback chain)."""
    rungs = {rung.key: rung for rung in LADDER.rungs}
    names: set[str] = set()
    while key is not None:
        names |= set(rungs[key].adds)
        key = rungs[key].base
    return names


def _within_generic_range(name: str, value: float) -> bool:
    default = GENERIC.defaults[name]
    low = -np.inf if default.low is None else default.low
    high = np.inf if default.high is None else default.high
    return low <= value <= high


def _log_uniform(rng: np.random.Generator, low: float, high: float) -> float:
    return float(np.exp(rng.uniform(np.log(low), np.log(high))))


def _sealed_stereo(seed: int) -> StereoDepth:
    """M0 truth over the generic ranges of focal length and baseline (log-uniform: they span four decades)."""
    rng = np.random.default_rng(1000 + seed)
    focal = GENERIC.defaults["stereo_focal_length"]
    baseline = GENERIC.defaults["baseline"]
    truth = StereoDepth(
        stereo_focal_length=_log_uniform(rng, focal.low, focal.high),
        baseline=_log_uniform(rng, baseline.low, baseline.high),
        # WHY not the full generic range (up to 1 m per unit): a 1 m depth unit cannot resolve a 0.3-3 m scene, so
        # depth_scale would be unidentifiable; 1 µm .. 1 mm per unit covers every real depth image format.
        depth_scale=_log_uniform(rng, 1e-6, 1e-3),
        depth_to_color=NEUTRAL_POSE,
    )
    for name in ("stereo_focal_length", "baseline", "depth_scale"):
        assert _within_generic_range(name, getattr(truth, name))
    return truth


def _sealed_noise(seed: int) -> DisparityNoise:
    """M1 truth. WHY the sub-ranges: the disparity must stay >= ~9 subpixel_sigma at the farthest depth (2 m) or the
    matcher returns negative disparities and the rung is not a disparity-noise model any more."""
    rng = np.random.default_rng(2000 + seed)
    truth = DisparityNoise(
        stereo_focal_length=_log_uniform(rng, 300.0, 1500.0),
        baseline=_log_uniform(rng, 0.03, 0.15),
        # WHY µm units: quantisation (scale/√12) must stay negligible next to the noise being fitted.
        depth_scale=_log_uniform(rng, 1e-6, 1e-5),
        subpixel_sigma=float(rng.uniform(0.05, 0.5)),
        depth_to_color=NEUTRAL_POSE,
    )
    for name in ("stereo_focal_length", "baseline", "depth_scale", "subpixel_sigma"):
        assert _within_generic_range(name, getattr(truth, name))
    return truth


def _sealed_bias(seed: int) -> DepthBias:
    """M2 truth: a low-noise camera (σ_z <= 13 mm at 2 m) carrying a bias of up to a few centimetres."""
    rng = np.random.default_rng(3000 + seed)
    coeffs = (
        float(rng.uniform(-0.01, 0.01)),      # c0, m
        float(rng.uniform(-0.02, 0.02)),      # c1, m/m
        float(rng.uniform(-0.01, 0.01)),      # c2, 1/m
        float(rng.uniform(-2e-5, 2e-5)),      # c3, per px
        float(rng.uniform(-2e-5, 2e-5)),      # c4, per px
    )
    truth = DepthBias(
        stereo_focal_length=_log_uniform(rng, 600.0, 1500.0),
        baseline=_log_uniform(rng, 0.05, 0.15),
        depth_scale=_log_uniform(rng, 1e-6, 1e-5),
        subpixel_sigma=float(rng.uniform(0.02, 0.1)),
        depth_bias_coeffs=coeffs,
        depth_to_color=NEUTRAL_POSE,
    )
    for name in ("stereo_focal_length", "baseline", "depth_scale", "subpixel_sigma"):
        assert _within_generic_range(name, getattr(truth, name))
    return truth


def _scene(rng: np.random.Generator, count: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """True depths 0.3-2 m at pixels spread over a 640 x 480 image (offsets from the principal point)."""
    return (rng.uniform(0.3, 2.0, count), rng.uniform(-320.0, 320.0, count), rng.uniform(-240.0, 240.0, count))


def _m1_of(params: DepthBias) -> DisparityNoise:
    return DisparityNoise(stereo_focal_length=params.stereo_focal_length, baseline=params.baseline,
                          depth_scale=params.depth_scale, subpixel_sigma=params.subpixel_sigma,
                          depth_to_color=params.depth_to_color)


# --- the parameter dataclasses ---------------------------------------------------------------------------------------

@pytest.mark.parametrize(("parameters_class", "rung_key"), [
    (StereoDepth, "M0.stereo"), (DisparityNoise, "M1.disparity_noise"), (DepthBias, "M2.depth_bias"),
])
def test_each_rung_has_a_frozen_dataclass_named_with_the_ladders_canonical_parameters(parameters_class, rung_key):
    assert dataclasses.is_dataclass(parameters_class)
    assert {field.name for field in dataclasses.fields(parameters_class)} == _rung_names(rung_key)
    instance = parameters_class(**{name: GENERIC.values[name] for name in _rung_names(rung_key)})
    with pytest.raises(dataclasses.FrozenInstanceError):
        instance.baseline = 1.0


# --- M0.stereo -------------------------------------------------------------------------------------------------------

M0_HAND = StereoDepth(stereo_focal_length=400.0, baseline=0.05, depth_scale=0.001, depth_to_color=NEUTRAL_POSE)


def test_m0_disparity_and_depth_are_the_triangulation_equation_by_hand():
    # f·b = 20 px·m: 2 m -> 10 px, 0.5 m -> 40 px, and back
    assert np.allclose(disparity_from_depth(M0_HAND, np.array([2.0, 0.5])), [10.0, 40.0], rtol=1e-12)
    assert np.allclose(depth_from_disparity(M0_HAND, np.array([10.0, 40.0])), [2.0, 0.5], rtol=1e-12)
    depths = np.linspace(0.2, 5.0, 50)
    assert np.allclose(disparity_from_depth(M0_HAND, depths) * depths, 20.0, rtol=1e-12)


def test_m0_reports_true_depth_quantised_to_whole_depth_units():
    depths = np.array([0.3004, 1.0, 1.2346, 2.9996])
    units = np.asarray(stereo_depth(M0_HAND, depths))
    assert units.shape == depths.shape
    assert np.array_equal(units, [300.0, 1000.0, 1235.0, 3000.0])  # round(z / 1 mm)
    assert np.array_equal(units, np.round(units))  # whole units: depth in metres is a multiple of depth_scale
    exact = np.arange(300, 3000, 7) * 0.001
    assert np.array_equal(np.asarray(stereo_depth(M0_HAND, exact)), np.arange(300, 3000, 7))


@pytest.mark.parametrize("seed", SEEDS)
def test_m0_fit_recovers_sealed_focal_length_and_depth_scale(seed):
    truth = _sealed_stereo(seed)
    depths, _, _ = _scene(np.random.default_rng(seed), 2000)
    fitted = fit_stereo(depths, disparity_from_depth(truth, depths), stereo_depth(truth, depths),
                        baseline=truth.baseline)
    assert isinstance(fitted, StereoDepth)
    # WHY 1e-9: the disparity is noise-free, so focal length is exact up to float rounding.
    assert fitted.stereo_focal_length == pytest.approx(truth.stereo_focal_length, rel=1e-9)
    assert fitted.baseline == pytest.approx(truth.baseline, rel=1e-12)
    # WHY 1e-3: each sample is rounded to whole units (>= 300 of them), a slope over 2000 samples beats 0.5/300 by far.
    assert fitted.depth_scale == pytest.approx(truth.depth_scale, rel=1e-3)


# --- M1.disparity_noise ----------------------------------------------------------------------------------------------

M1_HAND = DisparityNoise(stereo_focal_length=500.0, baseline=0.1, depth_scale=1e-6, subpixel_sigma=0.2,
                         depth_to_color=NEUTRAL_POSE)


def test_m1_depth_sigma_is_the_z_squared_law_by_hand():
    # z²·σ/(f·b) = 4 · 0.2 / 50 = 16 mm at 2 m; 1 mm at 0.5 m
    assert np.allclose(depth_sigma_m(M1_HAND, np.array([2.0, 0.5])), [0.016, 0.001], rtol=1e-12)


def test_m1_noise_is_gaussian_in_disparity_and_matches_the_z_squared_law_empirically():
    rng = np.random.default_rng(7)
    depth = 1.0  # d = 50 px, σ/d = 0.4 %: first order holds to well under 1 %
    reported_m = np.asarray(noisy_depth(M1_HAND, np.full(200_000, depth), rng)) * M1_HAND.depth_scale
    disparity_error = depth_from_disparity(M1_HAND, reported_m) - 50.0  # z <-> d is the same map both ways
    # WHY 2 %: the std of 200k gaussian samples is known to 0.16 %; quantisation (1 µm) adds < 0.1 %.
    assert np.std(disparity_error) == pytest.approx(0.2, rel=0.02)
    assert abs(np.mean(disparity_error)) < 0.005  # zero-mean disparity noise (5 standard errors)
    assert np.std(reported_m) == pytest.approx(float(depth_sigma_m(M1_HAND, np.array(depth))), rel=0.02)


@pytest.mark.parametrize("seed", SEEDS)
def test_m1_with_zero_subpixel_sigma_is_m0(seed):
    truth = _sealed_noise(seed)
    silent = dataclasses.replace(truth, subpixel_sigma=0.0)
    stereo = StereoDepth(stereo_focal_length=truth.stereo_focal_length, baseline=truth.baseline,
                         depth_scale=truth.depth_scale, depth_to_color=truth.depth_to_color)
    depths, _, _ = _scene(np.random.default_rng(seed), 500)
    assert np.array_equal(np.asarray(noisy_depth(silent, depths, np.random.default_rng(seed))),
                          np.asarray(stereo_depth(stereo, depths)))


@pytest.mark.parametrize("seed", SEEDS)
def test_m1_fit_recovers_sealed_subpixel_sigma(seed):
    truth = _sealed_noise(seed)
    stereo = StereoDepth(stereo_focal_length=truth.stereo_focal_length, baseline=truth.baseline,
                         depth_scale=truth.depth_scale, depth_to_color=truth.depth_to_color)
    depths, _, _ = _scene(np.random.default_rng(seed), 20_000)
    reported = noisy_depth(truth, depths, np.random.default_rng(100 + seed))
    fitted = fit_disparity_noise(stereo, depths, reported)
    assert isinstance(fitted, DisparityNoise)
    assert fitted.stereo_focal_length == truth.stereo_focal_length and fitted.baseline == truth.baseline
    # WHY 3 %: σ from 20k samples is known to ~0.5 %; the rest covers quantisation and an honest fit's slack.
    # A fit that applies the first-order σ_z law where σ/d reaches ~10 % will miss it: fit in disparity.
    assert fitted.subpixel_sigma == pytest.approx(truth.subpixel_sigma, rel=0.03)


# --- M2.depth_bias ---------------------------------------------------------------------------------------------------

def test_m2_bias_shape_by_hand():
    coeffs = (0.01, 0.02, 0.003, 1e-5, -2e-5)
    # 0.01 + 0.02·2 + 0.003·4 + (1e-5·100 + (-2e-5)·(-50))·2 = 0.01 + 0.04 + 0.012 + 0.004 = 0.066 m
    assert float(depth_bias_m(coeffs, np.array(100.0), np.array(-50.0), np.array(2.0))) == pytest.approx(0.066,
                                                                                                         rel=1e-12)
    # missing trailing coefficients are zero: a one-term list is a constant offset everywhere
    grid_u, grid_v, grid_z = np.meshgrid([-300.0, 0.0, 300.0], [-200.0, 0.0, 200.0], [0.3, 1.0, 2.0])
    assert np.allclose(depth_bias_m((0.005,), grid_u, grid_v, grid_z), 0.005, rtol=0, atol=1e-15)
    assert np.allclose(depth_bias_m((0.0, 0.0, 0.0, 0.0, 0.0), grid_u, grid_v, grid_z), 0.0, rtol=0, atol=0)


@pytest.mark.parametrize("seed", SEEDS)
def test_m2_noise_free_report_satisfies_z_true_equals_z_plus_bias(seed):
    truth = dataclasses.replace(_sealed_bias(seed), subpixel_sigma=0.0)
    depths, u_px, v_px = _scene(np.random.default_rng(seed), 1000)
    reported_m = np.asarray(biased_depth(truth, depths, u_px, v_px, np.random.default_rng(seed))) * truth.depth_scale
    # the bias is real (millimetres to centimetres) ...
    assert np.max(np.abs(reported_m - depths)) > 1e-3
    # ... and the report is the ladder equation solved for z. WHY 0.66 units: rounding moves z by <= 0.5 unit, and
    # z + b(z) stretches that by (1 + db/dz) <= 1.08 for the sealed coefficients; the solve itself must be ~exact.
    reconstructed = reported_m + depth_bias_m(truth.depth_bias_coeffs, u_px, v_px, reported_m)
    assert np.max(np.abs(reconstructed - depths)) <= 0.6 * truth.depth_scale * 1.1 + 1e-9


@pytest.mark.parametrize("seed", SEEDS)
@pytest.mark.parametrize("neutral", [(0.0,), (0.0, 0.0, 0.0, 0.0, 0.0)], ids=["default", "all-zero"])
def test_m2_with_zero_bias_is_m1_draw_for_draw(seed, neutral):
    truth = dataclasses.replace(_sealed_bias(seed), depth_bias_coeffs=neutral)
    depths, u_px, v_px = _scene(np.random.default_rng(seed), 500)
    assert np.array_equal(np.asarray(biased_depth(truth, depths, u_px, v_px, np.random.default_rng(seed))),
                          np.asarray(noisy_depth(_m1_of(truth), depths, np.random.default_rng(seed))))


@pytest.mark.parametrize("seed", SEEDS)
def test_m2_fit_recovers_the_sealed_bias_field(seed):
    truth = _sealed_bias(seed)
    depths, u_px, v_px = _scene(np.random.default_rng(seed), 50_000)
    reported = biased_depth(truth, depths, u_px, v_px, np.random.default_rng(200 + seed))
    fitted = fit_depth_bias(_m1_of(truth), depths, u_px, v_px, reported)
    assert isinstance(fitted, DepthBias)
    assert fitted.subpixel_sigma == truth.subpixel_sigma and fitted.depth_scale == truth.depth_scale
    grid_u, grid_v, grid_z = (axis.ravel() for axis in np.meshgrid(np.linspace(-320, 320, 9),
                                                                   np.linspace(-240, 240, 7),
                                                                   np.linspace(0.3, 2.0, 8)))
    true_bias = depth_bias_m(truth.depth_bias_coeffs, grid_u, grid_v, grid_z)
    fitted_bias = depth_bias_m(fitted.depth_bias_coeffs, grid_u, grid_v, grid_z)
    assert np.max(np.abs(true_bias)) > 2e-3  # the sealed field is worth recovering
    # WHY 1 mm over the whole field: σ_z <= 13 mm per sample, 50k samples and 5 coefficients put the standard error near
    # 0.1 mm; the hardware tool gate is 1 mm (sim2real TOOL_GATE_MM), so a bias fit looser than that is useless.
    assert np.max(np.abs(fitted_bias - true_bias)) < 1e-3


# --- purity ----------------------------------------------------------------------------------------------------------

def test_rung_functions_are_pure_and_seeded():
    truth = _sealed_bias(0)
    depths, u_px, v_px = _scene(np.random.default_rng(0), 100)
    before = depths.copy()
    first = np.asarray(biased_depth(truth, depths, u_px, v_px, np.random.default_rng(5)))
    again = np.asarray(biased_depth(truth, depths, u_px, v_px, np.random.default_rng(5)))
    other = np.asarray(biased_depth(truth, depths, u_px, v_px, np.random.default_rng(6)))
    assert np.array_equal(depths, before)
    assert np.array_equal(first, again)
    assert not np.array_equal(first, other)
