"""Edge cases of the camera and hyperspectral rungs that the main suites do not reach.

* camera: a one-view fit of a camera pitched a hair off 90 deg drives the DLT's rotation into the gimbal-lock band
  (|R[2, 0]| > 1 - 1e-9), so the fit's lock-tolerant seed (``_rpy_seed``) takes its lock branch, and the fit still
  recovers the pose (compared as rotation matrices: at the lock roll and yaw are one family, not two numbers).
* camera: a Levenberg-Marquardt Jacobian probed at fx just above 0 steps past fx = 0, where the residual is +inf;
  the Jacobian must stay finite (a one-sided difference), never inf - inf = nan, and the fit still makes progress.
* hyperspectral: ``band_response`` with band_fwhm = 0 is M0.bands' response: weighted and normalised like
  ``observe_band_widths`` does, it reads the spectrum by linear interpolation at the centre, also between samples.
"""

import math

import numpy as np
import pytest

from robot_models.sensors.camera import models as camera_models
from robot_models.sensors.camera.models import (
    PinholeParameters,
    fit_pinhole,
    pinhole_pixels,
    rotation_from_rpy,
)
from robot_models.sensors.hyperspectral_camera.models import (
    Bands,
    BandWidths,
    SpectralScene,
    band_response,
    observe_bands,
)

LOCK_BAND = 1.0 - 1e-9


def _points_in_front_of(camera: PinholeParameters, count: int = 60) -> np.ndarray:
    """Non-coplanar world points 0.5-3 m in front of ``camera`` (built in its optical frame, moved to the world)."""
    random = np.random.default_rng(7)
    depth = random.uniform(0.5, 3.0, (count, 1))
    in_camera = np.hstack([random.uniform(-0.4, 0.4, (count, 2)) * depth, depth])
    translation, angles = camera.extrinsics
    return in_camera @ rotation_from_rpy(*angles).T + np.asarray(translation)


@pytest.mark.parametrize("pitch_sign", [1.0, -1.0])
def test_a_near_gimbal_lock_fit_takes_the_lock_branch_and_recovers_the_pose(monkeypatch, pitch_sign):
    # 1e-6 rad off 90 deg: |R[2, 0]| = cos(1e-6) = 1 - 5e-13, deep inside the 1e-9 lock band.
    camera = PinholeParameters(fx_fy=(600.0, 610.0), cx_cy=(320.0, 240.0),
                               extrinsics=((0.2, -0.1, 1.5), (0.3, pitch_sign * (math.pi / 2 - 1e-6), -0.4)))
    points_world = _points_in_front_of(camera)
    seen_r20 = []
    original_seed = camera_models._rpy_seed

    def spying_seed(rotation):
        seen_r20.append(float(rotation[2, 0]))
        return original_seed(rotation)

    monkeypatch.setattr(camera_models, "_rpy_seed", spying_seed)
    fitted = fit_pinhole(points_world, pinhole_pixels(camera, points_world))

    assert seen_r20 and abs(seen_r20[0]) > LOCK_BAND, f"the DLT seed never reached the lock band: {seen_r20}"
    np.testing.assert_allclose(fitted.fx_fy, camera.fx_fy, atol=1e-6)
    np.testing.assert_allclose(fitted.cx_cy, camera.cx_cy, atol=1e-6)
    np.testing.assert_allclose(fitted.extrinsics[0], camera.extrinsics[0], atol=1e-9)
    np.testing.assert_allclose(rotation_from_rpy(*fitted.extrinsics[1]), rotation_from_rpy(*camera.extrinsics[1]),
                               atol=1e-9)
    np.testing.assert_allclose(pinhole_pixels(fitted, points_world), pinhole_pixels(camera, points_world), atol=1e-6)


def _true_camera_and_observations():
    camera = PinholeParameters(fx_fy=(600.0, 610.0), cx_cy=(320.0, 240.0),
                               extrinsics=((0.0, 0.0, 0.0), (0.05, -0.02, 0.1)))
    points_world = _points_in_front_of(camera)
    return camera, points_world, pinhole_pixels(camera, points_world)


def test_a_jacobian_probed_across_fx_zero_is_finite():
    _, points_world, pixels = _true_camera_and_observations()
    # fx = 5e-9 px: its central-difference step (1e-8) reaches fx < 0, where the residual is +inf.
    vector = np.array([5e-9, 610.0, 320.0, 240.0, 0.0, 0.0, 0.0, 0.05, -0.02, 0.1])
    assert np.all(np.isinf(camera_models._residual(vector - np.eye(10)[0] * 1e-8, points_world, pixels)))
    jacobian = camera_models._jacobian(vector, points_world, pixels)
    assert jacobian.shape == (2 * len(pixels), 10)
    assert np.all(np.isfinite(jacobian)), "an fx <= 0 probe leaked inf/nan into the Jacobian"


def test_a_fit_started_at_fx_just_above_zero_never_returns_nan_and_makes_progress():
    _, points_world, pixels = _true_camera_and_observations()
    start = np.array([5e-9, 610.0, 320.0, 240.0, 0.0, 0.0, 0.0, 0.05, -0.02, 0.1])
    start_error = camera_models._residual(start, points_world, pixels)
    result = camera_models._levenberg_marquardt(start, points_world, pixels)
    result_error = camera_models._residual(result, points_world, pixels)
    assert np.all(np.isfinite(result)) and result[0] > 0.0
    assert float(result_error @ result_error) < 1e-3 * float(start_error @ start_error)


def test_zero_width_band_response_reads_like_m0_interpolation_between_samples():
    grid_m = np.linspace(400e-9, 1000e-9, 61)                       # 10 nm grid
    centres_m = (403.7e-9, 555.5e-9, 700e-9, 912.25e-9)              # three off-grid, one on a sample
    parameters = BandWidths(band_centres=centres_m, dark_reference=0.0, white_reference=1.0,
                            band_fwhm=(0.0,) * len(centres_m))
    response = band_response(parameters, grid_m)
    spectrum = 0.3 + 0.2 * np.sin(grid_m / 37e-9) + 0.1 * np.cos(grid_m / 11e-9)

    read_through_response = (response @ spectrum) / response.sum(axis=1)
    np.testing.assert_allclose(read_through_response, np.interp(centres_m, grid_m, spectrum), rtol=0, atol=1e-12)
    # and it is what the M0.bands forward model reports for the same scene
    frame = observe_bands(Bands(centres_m, 0.0, 1.0), SpectralScene(grid_m, spectrum[None, :]))
    np.testing.assert_allclose(read_through_response, frame[0], rtol=0, atol=1e-12)
    # on a sample it is still the delta: 1 there, 0 elsewhere
    on_sample = response[2]
    assert on_sample[30] == 1.0 and np.count_nonzero(on_sample) == 1
