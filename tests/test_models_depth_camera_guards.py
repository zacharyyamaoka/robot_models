"""Guard tests for robot_models.sensors.rgbd.models (depth_camera lane hardening). The implementer may not edit this file.

Three weaknesses this pins shut:

1. The σ_z ∝ z² law (M1.disparity_noise) was pinned by one hand-computed value. Here it is measured: the empirical std
   of many noisy reports at z and at 2·z must differ by 4×, computed from samples only, never from ``depth_sigma_m``.
2. ``fit_depth_bias`` stopped on a purely relative step, |step|/(|coeffs| + 1e-12); a true coefficient of ~0 leaves the
   denominator ~1e-12, so the test never passes and the fit spends every iteration. The fit must stop on an
   absolute + relative tolerance. Contract (new API):

       DepthBiasFit                 frozen dataclass: params: DepthBias, iterations: int (Gauss-Newton steps taken,
                                    >= 1), converged: bool (stopped on the tolerance, not on the iteration cap)
       fit_depth_bias_report(noise, true_depth_m, u_px, v_px, depth_units, *, iterations=50) -> DepthBiasFit
       fit_depth_bias(...)          unchanged signature; returns fit_depth_bias_report(...).params

3. The module docstring's example used ``np`` without importing it; it must run verbatim in a fresh ``python -I``.
"""

from __future__ import annotations

import dataclasses
import subprocess
import sys
import textwrap

import numpy as np

import robot_models.sensors.rgbd.models as depth_models
from robot_models.sensors.rgbd.models import DepthBias, DisparityNoise, biased_depth, fit_depth_bias, noisy_depth

NEUTRAL_POSE = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))

# WHY a 1e-9 m depth unit in the fit guards: rounding to whole units is then far below the fit's resolution, so the
# Gauss-Newton problem is (numerically) noise-free and a correct stopping rule must fire within a few steps.
FINE_DEPTH_SCALE = 1e-9
MAX_CONVERGED_STEPS = 10  # a nonzero-coefficient fit of the same data stops in 5 today; 50 means the cap was hit


def _sample_scene(seed: int, count: int = 400):
    rng = np.random.default_rng(seed)
    true_depth_m = rng.uniform(0.3, 2.0, count)
    u_px = rng.uniform(-300.0, 300.0, count)
    v_px = rng.uniform(-200.0, 200.0, count)
    return rng, true_depth_m, u_px, v_px


# --- 1. σ_z ∝ z², measured ---------------------------------------------------------------------------------------------

def test_empirical_depth_noise_quadruples_when_depth_doubles():
    """Std of reported depth at 2·z over std at z is 4 within 2 %, from samples alone.

    WHY these numbers: f·b = 32 px·m and σ = 0.1 px keep σ/d ≤ 0.3 %, so the second-order terms of 1/(d + ε) are
    < 0.1 % and the first-order ratio (2)² = 4 is the truth; 200 000 samples put each std within ~0.2 % (1/sqrt(2N));
    a 1 µm depth unit makes quantisation (~0.3 µm rms) negligible against σ_z ≥ 0.8 mm.
    """
    camera = DisparityNoise(stereo_focal_length=640.0, baseline=0.05, depth_scale=1e-6, subpixel_sigma=0.1,
                            depth_to_color=NEUTRAL_POSE)
    samples = 200_000
    near_depth_m = 0.5
    rng = np.random.default_rng(7)
    near_reports_m = noisy_depth(camera, np.full(samples, near_depth_m), rng) * camera.depth_scale
    far_reports_m = noisy_depth(camera, np.full(samples, 2.0 * near_depth_m), rng) * camera.depth_scale

    near_std_m = float(np.std(near_reports_m))
    far_std_m = float(np.std(far_reports_m))
    assert near_std_m > 0.0
    assert abs(far_std_m / near_std_m - 4.0) < 0.02 * 4.0, (near_std_m, far_std_m, far_std_m / near_std_m)
    # And the absolute scale, from the parameters by hand (z²·σ/(f·b)), not through depth_sigma_m:
    expected_near_std_m = near_depth_m**2 * 0.1 / (640.0 * 0.05)
    assert abs(near_std_m / expected_near_std_m - 1.0) < 0.02, (near_std_m, expected_near_std_m)


# --- 2. fit_depth_bias stops when a true coefficient is zero ----------------------------------------------------------

def _fit_report(true_coeffs, seed: int):
    rng, true_depth_m, u_px, v_px = _sample_scene(seed)
    truth = DepthBias(stereo_focal_length=640.0, baseline=0.05, depth_scale=FINE_DEPTH_SCALE, subpixel_sigma=0.0,
                      depth_bias_coeffs=true_coeffs, depth_to_color=NEUTRAL_POSE)
    units = biased_depth(truth, true_depth_m, u_px, v_px, rng)
    noise = DisparityNoise(stereo_focal_length=640.0, baseline=0.05, depth_scale=FINE_DEPTH_SCALE, subpixel_sigma=0.0,
                           depth_to_color=NEUTRAL_POSE)
    report = depth_models.fit_depth_bias_report(noise, true_depth_m, u_px, v_px, units)
    return noise, (true_depth_m, u_px, v_px, units), report


def test_fit_depth_bias_report_is_a_frozen_dataclass_and_fit_depth_bias_is_its_params():
    noise, data, report = _fit_report((0.01, 0.02, 0.005, 1e-5, -2e-5), seed=0)
    assert dataclasses.is_dataclass(report) and type(report).__dataclass_params__.frozen
    assert isinstance(report.params, DepthBias)
    assert isinstance(report.iterations, int) and report.iterations >= 1
    assert isinstance(report.converged, bool)
    assert fit_depth_bias(noise, *data) == report.params


def test_fit_depth_bias_converges_fast_with_one_zero_true_coefficient():
    true_coeffs = (0.01, 0.0, 0.005, 1e-5, -2e-5)  # c1 = 0: the relative-only stop never fires on it
    _, _, report = _fit_report(true_coeffs, seed=0)
    assert report.converged, report
    assert report.iterations < MAX_CONVERGED_STEPS, report.iterations
    np.testing.assert_allclose(report.params.depth_bias_coeffs, true_coeffs, rtol=1e-5, atol=1e-8)


def test_fit_depth_bias_converges_fast_with_all_true_coefficients_zero():
    _, _, report = _fit_report((0.0, 0.0, 0.0, 0.0, 0.0), seed=1)
    assert report.converged, report
    assert report.iterations < MAX_CONVERGED_STEPS, report.iterations
    np.testing.assert_allclose(report.params.depth_bias_coeffs, 0.0, atol=1e-8)


# --- 3. the module docstring example runs verbatim ---------------------------------------------------------------------

def _docstring_example() -> str:
    """The indented code block of the module docstring that starts at its first ``from robot_models`` line."""
    lines = depth_models.__doc__.splitlines()
    start = next(index for index, line in enumerate(lines) if line.strip().startswith("from robot_models"))
    block = []
    for line in lines[start:]:
        if line.strip() and not line.startswith("    "):
            break
        if not line.strip() and block and not block[-1].strip():
            break
        block.append(line)
    return textwrap.dedent("\n".join(block)).strip() + "\n"


def test_module_docstring_example_runs_in_isolated_python():
    example = _docstring_example()
    assert "noisy_depth" in example, example
    script = example + "assert units.shape == (3,)\nprint('example ok')\n"
    completed = subprocess.run([sys.executable, "-I", "-c", script], capture_output=True, text=True, timeout=60)
    assert completed.returncode == 0, completed.stderr
    assert "example ok" in completed.stdout
