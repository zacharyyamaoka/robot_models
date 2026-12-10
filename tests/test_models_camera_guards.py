"""Frozen hardening guards for the camera lane (lane camera, stage RULER); the implementer may not edit this file.

What these guards pin (``robot_models.sensors.camera.models``):

    _residual(vector, points_world, pixels) -> (2N,)   the fit's reprojection error, [u errors..., v errors...],
        vector = [fx, fy, cx, cy, t(3), rpy(3), (k1, k2, p1, p2, k3)]. It must go THROUGH the renderer's projection
        (``PinholeCameraModel.project`` / ``.distort``, as ``distortion_pixels`` does), never a private copy of
        Brown-Conrady: patch the renderer's lens and the residual must follow it.
    rotation_from_rpy(roll, pitch, yaw)      locals use domain names (cos_roll, sin_yaw, ...): ``cy`` is the principal
        point everywhere in this module, never cos(yaw).
    rpy_from_rotation(rotation)              raises ValueError at gimbal lock (|pitch| = 90 deg, where roll and yaw
        are not separable); away from it, the exact inverse of rotation_from_rpy.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from robot_models.sensors.camera import models
from robot_models.sensors.camera.models import (
    DistortionParameters,
    distortion_pixels,
    rotation_from_rpy,
    rpy_from_rotation,
)
from robot_models.sensors.camera_model import PinholeCameraModel

STRONG_LENS = (-0.31, 0.12, 0.0021, -0.0017, -0.024)  # every coefficient nonzero: radial and tangential both exercised


def _camera() -> DistortionParameters:
    return DistortionParameters(fx_fy=(612.5, 608.25), cx_cy=(318.75, 243.5),
                                extrinsics=((0.05, -0.02, 0.1), (0.03, -0.04, 0.02)), distortion=STRONG_LENS)


def _vector(camera: DistortionParameters) -> np.ndarray:
    (fx, fy), (cx, cy) = camera.fx_fy, camera.cx_cy
    translation, angles = camera.extrinsics
    return np.array([fx, fy, cx, cy, *translation, *angles, *camera.distortion], dtype=float)


def _points_world(count: int = 200, seed: int = 7) -> np.ndarray:
    random = np.random.default_rng(seed)
    depth = random.uniform(0.6, 3.0, (count, 1))
    # WHY up to 0.5 of the depth off-axis: r2 up to ~0.5 makes k2/k3 terms matter, so a dropped term shows.
    return np.hstack([random.uniform(-0.5, 0.5, (count, 2)) * depth, depth])


def _residual_as_pixels(vector: np.ndarray, points_world: np.ndarray) -> np.ndarray:
    """The residual against zero pixels is the predicted pixels, laid out [u..., v...] -> (N, 2)."""
    residual = models._residual(vector, points_world, np.zeros((len(points_world), 2)))
    return residual.reshape(2, -1).T


def test_fit_residual_agrees_with_the_renderer_on_a_distorted_lens():
    camera, points = _camera(), _points_world()
    rendered = distortion_pixels(camera, points)
    predicted = _residual_as_pixels(_vector(camera), points)
    assert np.max(np.abs(predicted - rendered)) <= 1e-12 * np.max(np.abs(rendered))


def test_fit_residual_goes_through_the_renderers_lens(monkeypatch):
    """A drifted copy: change the renderer's lens; a residual that shares its code moves with it, a copy does not."""
    original_distort = PinholeCameraModel.distort

    def drifted_distort(self, normalized):
        # WHY an extra r^8 term: a lens model the private Brown-Conrady copy cannot know about.
        distorted = original_distort(self, normalized)
        points = np.asarray(normalized, dtype=float)
        radius_squared = (points ** 2).sum(axis=-1, keepdims=True)
        return distorted + 0.05 * radius_squared ** 4 * points

    monkeypatch.setattr(PinholeCameraModel, "distort", drifted_distort)
    camera, points = _camera(), _points_world()
    rendered = distortion_pixels(camera, points)
    predicted = _residual_as_pixels(_vector(camera), points)
    worst = float(np.max(np.abs(predicted - rendered)))
    assert worst <= 1e-12 * float(np.max(np.abs(rendered))), (
        f"fit residual ignored the renderer's lens (worst {worst:.3g} px): _residual re-implements the projection")


def test_rotation_from_rpy_locals_use_domain_names():
    ambiguous = {"cr", "sr", "cp", "sp", "cy", "sy"} & set(rotation_from_rpy.__code__.co_varnames)
    assert not ambiguous, f"rotation_from_rpy reuses short names {sorted(ambiguous)} (cy is the principal point)"


@pytest.mark.parametrize("pitch", [math.pi / 2, -math.pi / 2])
def test_rpy_from_rotation_refuses_gimbal_lock(pitch):
    with pytest.raises(ValueError):
        rpy_from_rotation(rotation_from_rpy(0.3, pitch, -0.7))


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_rpy_from_rotation_refuses_an_exact_lock_matrix(sign):
    # Optical z along world -x or +x: R[2, 0] = -sin(pitch) = -+1 exactly.
    rotation = rotation_from_rpy(0.0, sign * math.pi / 2, 0.0)
    rotation[2, 0] = -sign
    with pytest.raises(ValueError):
        rpy_from_rotation(rotation)


def test_rpy_round_trip_away_from_the_lock():
    random = np.random.default_rng(3)
    for _ in range(500):
        roll, yaw = random.uniform(-math.pi + 1e-3, math.pi - 1e-3, 2)
        pitch = random.uniform(-math.radians(80.0), math.radians(80.0))
        recovered = rpy_from_rotation(rotation_from_rpy(roll, pitch, yaw))
        assert np.allclose(recovered, (roll, pitch, yaw), atol=1e-9), (roll, pitch, yaw, recovered)
