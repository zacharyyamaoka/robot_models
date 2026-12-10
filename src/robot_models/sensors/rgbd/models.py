"""The depth camera's runnable rungs: TRUE depth in, the REPORTED depth image out (spec: ``ladder.py``, PEP 0004 §5.8).

Every rung maps the true depth of a scene point along the optical axis (metres) to what the camera reports: the depth
image in whole depth units (``round(z/depth_scale)``; metres = units · depth_scale). Arrays in, arrays out, shape
preserved, inputs never mutated. Each rung has a frozen parameters dataclass named with the ladder's canonical
parameters (SI, ``depth_to_color`` a pose ``((x, y, z), (rx, ry, rz))``) and a fit that recovers them from
observations.

    M0.stereo           d = stereo_focal_length·baseline/z_true;  z = stereo_focal_length·baseline/d
    M1.disparity_noise  d + N(0, subpixel_sigma²) in place of d;  first order σ_z = z²·subpixel_sigma/(f·b)
    M2.depth_bias       z_true = z + b(u, v, z), b = c0 + c1·z + c2·z² + (c3·u + c4·v)·z, then M1's noise on z

    from robot_models.sensors.rgbd.models import DisparityNoise, noisy_depth
    import numpy as np
    camera = DisparityNoise(stereo_focal_length=640.0, baseline=0.05, depth_scale=1e-3, subpixel_sigma=0.1,
                            depth_to_color=((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)))
    units = noisy_depth(camera, np.array([0.5, 1.0, 2.0]), np.random.default_rng(0))

Runtime: this module imports numpy and the standard library only; the package it ships in (robot-models-lib) also
depends on robot_msgs, where the RGBD frame message (``robot_msgs.sensor.RgbdFrame``) lives. ``depth_to_color`` is
carried for the colour stream (``sensors/camera``) and is not read by these rungs: they model the depth image in the
depth frame.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

Pose = tuple[tuple[float, float, float], tuple[float, float, float]]

IDENTITY_POSE: Pose = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
"""The depth frame coincident with the colour frame: the default ``depth_to_color`` when a fit is not told one."""

BIAS_TERMS = 5
"""``depth_bias_coeffs`` = (c0, c1, c2, c3, c4); a shorter tuple means the missing trailing coefficients are zero."""

STEP_ABS_TOL_PX = 1e-9
"""Gauss-Newton stops once no coefficient's step moves the predicted disparity by more than this (px, rms over the
points) — the absolute half of the stopping rule. WHY in pixels: the five coefficients carry different units (m, 1, 1/m,
1/px, 1/px), so one absolute tolerance in coefficient units would be meaningless; a disparity effect is comparable
across all five and sits far below any real matcher's noise (~0.05 px) while staying well above float round-off."""

STEP_REL_TOL = 1e-10
"""The relative half of the stopping rule: a step below this fraction of the coefficient's own size also counts."""


# --- parameters, one frozen dataclass per rung ------------------------------------------------------------------------

@dataclass(frozen=True)
class StereoDepth:
    """M0.stereo: ideal triangulation, quantised to whole depth units."""

    stereo_focal_length: float  # px, the stereo imagers' rectified focal length (the f of triangulation)
    baseline: float  # m, between the stereo pair's optical centres
    depth_scale: float  # m per depth-image unit
    depth_to_color: Pose  # the depth frame's pose in the colour camera's frame


@dataclass(frozen=True)
class DisparityNoise:
    """M1.disparity_noise: M0 with gaussian subpixel noise on the disparity."""

    stereo_focal_length: float
    baseline: float
    depth_scale: float
    subpixel_sigma: float  # px, std of the matcher's disparity
    depth_to_color: Pose


@dataclass(frozen=True)
class DepthBias:
    """M2.depth_bias: M1 on a camera depth z that is off the true depth by b(u, v, z)."""

    stereo_focal_length: float
    baseline: float
    depth_scale: float
    subpixel_sigma: float
    depth_bias_coeffs: tuple[float, ...]  # (c0 m, c1, c2 1/m, c3 1/px, c4 1/px), missing trailing terms = 0
    depth_to_color: Pose


@dataclass(frozen=True)
class DepthBiasFit:
    """What ``fit_depth_bias_report`` returns: the fitted M2.depth_bias and how the Gauss-Newton solve ended."""

    params: DepthBias
    iterations: int  # Gauss-Newton steps taken, >= 1
    converged: bool  # True when the step fell under the tolerance, False when the iteration cap stopped it


# --- M0.stereo --------------------------------------------------------------------------------------------------------

def _focal_baseline(params: StereoDepth | DisparityNoise | DepthBias) -> float:
    return float(params.stereo_focal_length) * float(params.baseline)


def disparity_from_depth(params: StereoDepth | DisparityNoise | DepthBias, depth_m) -> np.ndarray:
    """M0.stereo: the disparity (px) of a point at ``depth_m``: stereo_focal_length·baseline/z."""
    return _focal_baseline(params) / np.asarray(depth_m, dtype=float)


def depth_from_disparity(params: StereoDepth | DisparityNoise | DepthBias, disparity_px) -> np.ndarray:
    """M0.stereo: the depth (m) triangulated from ``disparity_px``: stereo_focal_length·baseline/d."""
    return _focal_baseline(params) / np.asarray(disparity_px, dtype=float)


def _report_through_disparity(params: StereoDepth | DisparityNoise | DepthBias, camera_depth_m: np.ndarray,
                              subpixel_sigma: float, rng: np.random.Generator | None) -> np.ndarray:
    """The shared matcher: camera depth -> disparity (+ noise) -> triangulated depth -> whole depth units.

    WHY one path for every rung: M0, M1 at sigma 0 and M2 at zero bias must agree bit for bit, and must consume the
    generator identically (one normal draw per pixel), so all three run this exact sequence of float operations.
    """
    disparity_px = disparity_from_depth(params, camera_depth_m)
    if rng is not None:
        disparity_px = disparity_px + rng.normal(0.0, subpixel_sigma, size=disparity_px.shape)
    depth_m = depth_from_disparity(params, disparity_px)
    return np.round(depth_m / float(params.depth_scale))


def stereo_depth(params: StereoDepth, true_depth_m) -> np.ndarray:
    """M0.stereo: the reported depth image (whole depth units) of points at ``true_depth_m``."""
    return _report_through_disparity(params, np.asarray(true_depth_m, dtype=float), 0.0, None)


def fit_stereo(true_depth_m, disparity_px, depth_units, *, baseline: float,
               depth_to_color: Pose = IDENTITY_POSE) -> StereoDepth:
    """Fit M0.stereo from known depths, their disparities and the reported image; ``baseline`` is given.

    WHY the baseline is an input: triangulation only constrains the product f·b, so one of the two must come from
    elsewhere (the datasheet or a calibration target of known size).
    """
    depth_m = np.asarray(true_depth_m, dtype=float).ravel()
    disparity = np.asarray(disparity_px, dtype=float).ravel()
    units = np.asarray(depth_units, dtype=float).ravel()
    focal_baseline = float(np.mean(disparity * depth_m))
    # units ≈ z/depth_scale: a least-squares slope through the origin, its reciprocal the scale.
    units_per_metre = float(np.dot(depth_m, units) / np.dot(depth_m, depth_m))
    return StereoDepth(stereo_focal_length=focal_baseline / float(baseline), baseline=float(baseline),
                       depth_scale=1.0 / units_per_metre, depth_to_color=depth_to_color)


# --- M1.disparity_noise -----------------------------------------------------------------------------------------------

def depth_sigma_m(params: DisparityNoise, depth_m) -> np.ndarray:
    """M1.disparity_noise, first order: σ_z = z²·subpixel_sigma/(stereo_focal_length·baseline)."""
    depth = np.asarray(depth_m, dtype=float)
    return depth**2 * float(params.subpixel_sigma) / _focal_baseline(params)


def noisy_depth(params: DisparityNoise, true_depth_m, rng: np.random.Generator) -> np.ndarray:
    """M1.disparity_noise: the reported image when the disparity carries N(0, subpixel_sigma²) noise.

    One normal draw per pixel from ``rng``; ``subpixel_sigma = 0`` reproduces M0.stereo exactly.
    """
    return _report_through_disparity(params, np.asarray(true_depth_m, dtype=float), float(params.subpixel_sigma), rng)


def fit_disparity_noise(stereo: StereoDepth, true_depth_m, depth_units) -> DisparityNoise:
    """Fit M1.disparity_noise's subpixel_sigma on top of a fitted M0.stereo (f, b, scale, pose passed through).

    WHY in disparity and not with the σ_z law: the noise is gaussian in d, so d_reported - d_true is exactly the
    matcher noise; the z² law is first order and is several percent off once σ/d nears 10 %.
    """
    depth_m = np.asarray(true_depth_m, dtype=float).ravel()
    reported_m = np.asarray(depth_units, dtype=float).ravel() * float(stereo.depth_scale)
    disparity_error = disparity_from_depth(stereo, reported_m) - disparity_from_depth(stereo, depth_m)
    # WHY RMS about zero, not np.std: the model's noise is zero-mean, so the mean is known and not a free parameter.
    subpixel_sigma = float(np.sqrt(np.mean(disparity_error**2)))
    return DisparityNoise(stereo_focal_length=stereo.stereo_focal_length, baseline=stereo.baseline,
                          depth_scale=stereo.depth_scale, subpixel_sigma=subpixel_sigma,
                          depth_to_color=stereo.depth_to_color)


# --- M2.depth_bias ----------------------------------------------------------------------------------------------------

def _five_coeffs(depth_bias_coeffs) -> np.ndarray:
    coeffs = np.zeros(BIAS_TERMS)
    given = np.asarray(depth_bias_coeffs, dtype=float).ravel()
    if given.size > BIAS_TERMS:
        raise ValueError(f"depth_bias_coeffs holds at most {BIAS_TERMS} terms (c0..c4), got {given.size}")
    coeffs[:given.size] = given
    return coeffs


def depth_bias_m(depth_bias_coeffs, u_px, v_px, depth_m) -> np.ndarray:
    """M2.depth_bias: b(u, v, z) = c0 + c1·z + c2·z² + (c3·u + c4·v)·z, in metres.

    ``u_px``, ``v_px`` are the pixel's offset from the principal point; missing trailing coefficients are zero.
    """
    offset, linear, quadratic, tilt_u, tilt_v = _five_coeffs(depth_bias_coeffs)
    u = np.asarray(u_px, dtype=float)
    v = np.asarray(v_px, dtype=float)
    depth = np.asarray(depth_m, dtype=float)
    return offset + linear * depth + quadratic * depth**2 + (tilt_u * u + tilt_v * v) * depth


def _camera_depth(depth_bias_coeffs, true_depth_m, u_px, v_px) -> np.ndarray:
    """Solve z_true = z + b(u, v, z) for the camera's noise-free depth z (M2.depth_bias).

    It is the quadratic c2·z² + slope·z - (z_true - c0) = 0 with slope = 1 + c1 + c3·u + c4·v. WHY the
    2c/(-b + sqrt(...)) form of the root: it is the root near z_true, stays exact as c2 -> 0 (no 0/0), and with every
    coefficient zero returns z_true bit for bit (2·z/(1 + 1)), which M2-at-zero-bias == M1 draw for draw relies on.
    """
    offset, linear, quadratic, tilt_u, tilt_v = _five_coeffs(depth_bias_coeffs)
    shifted = np.asarray(true_depth_m, dtype=float) - offset
    slope = 1.0 + linear + tilt_u * np.asarray(u_px, dtype=float) + tilt_v * np.asarray(v_px, dtype=float)
    return 2.0 * shifted / (slope + np.sqrt(slope**2 + 4.0 * quadratic * shifted))


def biased_depth(params: DepthBias, true_depth_m, u_px, v_px, rng: np.random.Generator) -> np.ndarray:
    """M2.depth_bias: the reported image of points at ``true_depth_m`` seen at pixel offsets (``u_px``, ``v_px``).

    The noise-free camera depth z solves z_true = z + b(u, v, z); M1.disparity_noise is then applied to z, drawing
    from ``rng`` exactly as ``noisy_depth`` does.
    """
    camera_depth_m = _camera_depth(params.depth_bias_coeffs, true_depth_m, u_px, v_px)
    return _report_through_disparity(params, camera_depth_m, float(params.subpixel_sigma), rng)


def fit_depth_bias_report(noise: DisparityNoise, true_depth_m, u_px, v_px, depth_units, *,
                          iterations: int = 50) -> DepthBiasFit:
    """Fit M2.depth_bias's five coefficients on top of a fitted M1.disparity_noise (everything else passed through).

    Gauss-Newton on the disparity residual d_reported - f·b/z(c), z(c) the camera depth that solves the ladder
    equation for the true depth. WHY regress on the true depth and in disparity: the true depth and pixel are exact,
    so all the noise sits in the residual (regressing z_true - z_reported on z_reported puts the same noise on both
    sides and biases every slope toward zero), and in disparity that noise is gaussian with one sigma everywhere, where
    in depth it grows with z² and its mean drifts with (σ/d)².

    Stops when every coefficient's step is within ``STEP_ABS_TOL_PX`` (as a disparity effect) + ``STEP_REL_TOL``·|c|,
    or after ``iterations`` steps; the report says which.
    """
    if iterations < 1:
        raise ValueError(f"iterations must be >= 1, got {iterations}")
    depth_true = np.asarray(true_depth_m, dtype=float).ravel()
    u = np.asarray(u_px, dtype=float).ravel()
    v = np.asarray(v_px, dtype=float).ravel()
    reported_m = np.asarray(depth_units, dtype=float).ravel() * float(noise.depth_scale)
    reported_disparity = disparity_from_depth(noise, reported_m)
    focal_baseline = _focal_baseline(noise)

    coeffs = np.zeros(BIAS_TERMS)
    converged = False
    steps_taken = 0
    for steps_taken in range(1, iterations + 1):
        camera_depth = _camera_depth(coeffs, depth_true, u, v)
        residual = reported_disparity - focal_baseline / camera_depth
        # dz/dc_k = -(∂b/∂c_k)/(1 + ∂b/∂z) by the implicit function theorem on z + b(c, z) - z_true = 0.
        db_dc = np.stack([np.ones_like(camera_depth), camera_depth, camera_depth**2, u * camera_depth,
                          v * camera_depth], axis=1)
        db_dz = coeffs[1] + 2.0 * coeffs[2] * camera_depth + coeffs[3] * u + coeffs[4] * v
        dz_dc = -db_dc / (1.0 + db_dz)[:, None]
        jacobian = (-focal_baseline / camera_depth**2)[:, None] * dz_dc  # ∂(f·b/z)/∂c
        step, *_ = np.linalg.lstsq(jacobian, residual, rcond=None)
        coeffs = coeffs + step
        # WHY absolute + relative: a relative-only test divides by |c|, which never passes when a true coefficient is
        # ~0. The absolute part is per coefficient: the step that moves the disparity by STEP_ABS_TOL_PX (rms).
        disparity_per_unit_coeff = np.sqrt(np.mean(jacobian**2, axis=0))
        absolute_tolerance = STEP_ABS_TOL_PX / np.maximum(disparity_per_unit_coeff, np.finfo(float).tiny)
        if np.all(np.abs(step) <= absolute_tolerance + STEP_REL_TOL * np.abs(coeffs)):
            converged = True
            break
    params = DepthBias(stereo_focal_length=noise.stereo_focal_length, baseline=noise.baseline,
                       depth_scale=noise.depth_scale, subpixel_sigma=noise.subpixel_sigma,
                       depth_bias_coeffs=tuple(float(value) for value in coeffs),
                       depth_to_color=noise.depth_to_color)
    return DepthBiasFit(params=params, iterations=steps_taken, converged=converged)


def fit_depth_bias(noise: DisparityNoise, true_depth_m, u_px, v_px, depth_units, *,
                   iterations: int = 50) -> DepthBias:
    """Fit M2.depth_bias's five coefficients; ``fit_depth_bias_report(...).params`` without the convergence report."""
    return fit_depth_bias_report(noise, true_depth_m, u_px, v_px, depth_units, iterations=iterations).params
