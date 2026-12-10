"""Frozen acceptance ruler for the camera type's runnable rungs: M0.pinhole, M1.distortion, M2.exposure_latency.

Written BEFORE the code (lane camera, stage RULER); the implementer may not edit this file. The spec is the ladder,
``robot_models.sensors.camera.ladder``:

    M0.pinhole            p = K [R | t] X, K from fx_fy and cx_cy, [R | t] the extrinsics
    M1.distortion         Brown-Conrady radial (k1, k2, k3) + tangential (p1, p2) distortion of the projected point
    M2.exposure_latency   DN = exposure_response · illuminance · exposure time; the frame arrives latency after exposure

The API this ruler pins (``robot_models.sensors.camera.models``):

    PinholeParameters(fx_fy, cx_cy, extrinsics)                                  # M0.pinhole
    DistortionParameters(fx_fy, cx_cy, extrinsics, distortion)                   # M1.distortion
    ExposureLatencyParameters(fx_fy, cx_cy, extrinsics, distortion, exposure_response, latency)  # M2
        each frozen, field names = the ladder's canonical names, SI; each has .from_generic(generic("camera"))
    Exposure(illuminance_lx, exposure_time_s, exposed_at_s)                      # one frame's conditions
    Frame(pixels, digital_number, arrival_time_s)                                # what M2 reports for it

    pinhole_pixels(parameters, points_world) -> (N, 2)
    distortion_pixels(parameters, points_world) -> (N, 2)
    exposure_latency_frame(parameters, points_world, exposure) -> Frame
    fit_pinhole(points_world, pixels) -> PinholeParameters
    fit_distortion(points_world, pixels) -> DistortionParameters
    fit_exposure_latency(points_world, exposures, frames) -> ExposureLatencyParameters
    IMPLEMENTED_RUNGS = ("M0.pinhole", "M1.distortion", "M2.exposure_latency")

Conventions pinned here:
- ``extrinsics`` = ((x, y, z) m, (roll, pitch, yaw) rad): the camera's optical frame (x right, y down, z forward) in the
  world it is calibrated against, R = Rz(yaw) · Ry(pitch) · Rx(roll), so a world point is X_cam = Rᵀ (X_world − t).
  (The generic camera's IDENTITY_POSE layout.)
- ``distortion`` = (k1, k2, p1, p2, k3): OpenCV's plumb_bob order, the generic camera's and PinholeCameraModel's.
- M2's ``digital_number`` is the uniformly lit grey card's value in that frame; it is not clipped (the ladder's
  equation has no saturation). ``arrival_time_s = exposed_at_s + latency``.
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from robot_models.generic import generic
from robot_models.sensors.camera.ladder import LADDER
from robot_models.sensors.camera.models import (
    IMPLEMENTED_RUNGS,
    DistortionParameters,
    Exposure,
    ExposureLatencyParameters,
    Frame,
    PinholeParameters,
    distortion_pixels,
    exposure_latency_frame,
    fit_distortion,
    fit_exposure_latency,
    fit_pinhole,
    pinhole_pixels,
)
from robot_models.sensors.camera_model import PinholeCameraModel

SEEDS = (11, 23, 47)
IDENTITY_POSE = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
GENERIC = generic("camera")

# WHY noise-free tolerances well above float64 eps: the observations are exact, so only an iterative solver's stopping
# point is left; these are loose enough for any converged least-squares fit and tight enough that a wrong model fails.
EXACT_PIXEL_TOL = 1e-6
EXACT_INTRINSIC_TOL_PX = 1e-4
EXACT_TRANSLATION_TOL_M = 1e-6
EXACT_ANGLE_TOL_RAD = 1e-6
EXACT_DISTORTION_TOL = 1e-5


# --- helpers ---------------------------------------------------------------------------------------------------------


def rotation_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """R = Rz(yaw) · Ry(pitch) · Rx(roll), written out by hand (the convention this ruler pins)."""
    about_x = np.array([[1, 0, 0], [0, math.cos(roll), -math.sin(roll)], [0, math.sin(roll), math.cos(roll)]])
    about_y = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
    about_z = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    return about_z @ about_y @ about_x


def world_from_camera(points_camera: np.ndarray, extrinsics) -> np.ndarray:
    translation, (roll, pitch, yaw) = extrinsics
    return points_camera @ rotation_from_rpy(roll, pitch, yaw).T + np.asarray(translation, dtype=float)


def points_in_view(random: np.random.Generator, extrinsics, count: int) -> np.ndarray:
    """World points in front of the camera, spread in depth (non-coplanar, so one view calibrates everything).

    WHY |x/z|, |y/z| <= 0.45: inside the drawn distortion box the radial map stays monotonic there (no fold)."""
    normalized = random.uniform(-0.45, 0.45, size=(count, 2))
    depth = random.uniform(0.5, 3.0, size=(count, 1))
    points_camera = np.hstack([normalized * depth, depth])
    return world_from_camera(points_camera, extrinsics)


def drawn(name: str, value):
    """A sealed value, checked to lie inside the generic camera's range for that name (the hidden-truth oracle)."""
    assert GENERIC.defaults[name].contains(value), f"drawn {name}={value!r} is outside generic('camera')'s range"
    return value


def draw_camera(random: np.random.Generator) -> dict:
    """Sealed hidden truth for every M2 parameter.

    WHY a realistic sub-box of the generic ranges (fx 10..1e5 px, distortion ±2): the full ranges include lenses no
    single-view calibration can resolve (a principal point 1e5 px off-image, a folding lens); every draw is still
    checked to lie inside generic('camera')'s range."""
    focal = random.uniform(400.0, 900.0)
    translation = tuple(float(v) for v in random.uniform(-0.5, 0.5, size=3))
    angles = tuple(float(v) for v in random.uniform(-0.3, 0.3, size=3))
    distortion = (random.uniform(-0.3, 0.3), random.uniform(-0.1, 0.1), random.uniform(-0.005, 0.005),
                  random.uniform(-0.005, 0.005), random.uniform(-0.02, 0.02))
    return {
        "fx_fy": drawn("fx_fy", (float(focal), float(focal * random.uniform(0.97, 1.03)))),
        "cx_cy": drawn("cx_cy", (float(random.uniform(300.0, 340.0)), float(random.uniform(220.0, 260.0)))),
        "extrinsics": drawn("extrinsics", (translation, angles)),
        "distortion": drawn("distortion", tuple(float(v) for v in distortion)),
        "exposure_response": drawn("exposure_response", float(random.uniform(10.0, 500.0))),
        "latency": drawn("latency", float(random.uniform(0.01, 0.2))),
    }


def pinhole_of(truth: dict) -> PinholeParameters:
    return PinholeParameters(fx_fy=truth["fx_fy"], cx_cy=truth["cx_cy"], extrinsics=truth["extrinsics"])


def distortion_of(truth: dict) -> DistortionParameters:
    return DistortionParameters(fx_fy=truth["fx_fy"], cx_cy=truth["cx_cy"], extrinsics=truth["extrinsics"],
                                distortion=truth["distortion"])


def exposure_latency_of(truth: dict) -> ExposureLatencyParameters:
    return ExposureLatencyParameters(**truth)


def assert_geometry_recovered(fitted, truth: dict, *, check_distortion: bool) -> None:
    np.testing.assert_allclose(fitted.fx_fy, truth["fx_fy"], atol=EXACT_INTRINSIC_TOL_PX, rtol=0)
    np.testing.assert_allclose(fitted.cx_cy, truth["cx_cy"], atol=EXACT_INTRINSIC_TOL_PX, rtol=0)
    np.testing.assert_allclose(fitted.extrinsics[0], truth["extrinsics"][0], atol=EXACT_TRANSLATION_TOL_M, rtol=0)
    np.testing.assert_allclose(fitted.extrinsics[1], truth["extrinsics"][1], atol=EXACT_ANGLE_TOL_RAD, rtol=0)
    if check_distortion:
        np.testing.assert_allclose(fitted.distortion, truth["distortion"], atol=EXACT_DISTORTION_TOL, rtol=0)


# --- the API's shape: rungs, names, generic defaults -----------------------------------------------------------------


def test_implemented_rungs_are_the_ladders_and_chain_down_to_the_pinhole() -> None:
    assert IMPLEMENTED_RUNGS == ("M0.pinhole", "M1.distortion", "M2.exposure_latency")
    assert LADDER.fallback("M2.exposure_latency") == ("M2.exposure_latency", "M1.distortion", "M0.pinhole")


@pytest.mark.parametrize(("parameters_type", "rung_key"), [
    (PinholeParameters, "M0.pinhole"),
    (DistortionParameters, "M1.distortion"),
    (ExposureLatencyParameters, "M2.exposure_latency"),
])
def test_parameter_fields_are_the_ladders_canonical_names(parameters_type, rung_key) -> None:
    assert dataclasses.is_dataclass(parameters_type)
    assert parameters_type.__dataclass_params__.frozen
    assert {field.name for field in dataclasses.fields(parameters_type)} == set(LADDER.parameters(rung_key))


@pytest.mark.parametrize("parameters_type", [PinholeParameters, DistortionParameters, ExposureLatencyParameters])
def test_from_generic_reads_every_value_of_the_generic_camera(parameters_type) -> None:
    parameters = parameters_type.from_generic(GENERIC)
    for field in dataclasses.fields(parameters_type):
        np.testing.assert_allclose(np.asarray(getattr(parameters, field.name), dtype=float),
                                   np.asarray(GENERIC[field.name], dtype=float), rtol=0, atol=0)
    with pytest.raises(dataclasses.FrozenInstanceError):
        parameters.fx_fy = (1.0, 1.0)


# --- M0.pinhole ------------------------------------------------------------------------------------------------------


def test_m0_closed_form_identity_extrinsics() -> None:
    """M0.pinhole by hand: u = fx·x/z + cx, v = fy·y/z + cy; the optical axis lands on the principal point."""
    camera = PinholeParameters(fx_fy=(500.0, 520.0), cx_cy=(320.0, 240.0), extrinsics=IDENTITY_POSE)
    points = np.array([[0.0, 0.0, 2.0], [0.2, -0.1, 1.0], [0.5, 0.25, 2.5]])
    expected = np.array([[320.0, 240.0], [420.0, 188.0], [420.0, 292.0]])
    np.testing.assert_allclose(pinhole_pixels(camera, points), expected, rtol=0, atol=1e-9)
    # scale invariance along a ray: the projection forgets depth
    np.testing.assert_allclose(pinhole_pixels(camera, 3.7 * points[1:]), expected[1:], rtol=0, atol=1e-9)


def test_m0_closed_form_extrinsics_yaw_and_translation() -> None:
    """Camera at (1, 0, 0) turned +90 deg in yaw: its x axis is the world's +y (R = Rz(90))."""
    camera = PinholeParameters(fx_fy=(500.0, 500.0), cx_cy=(320.0, 240.0),
                               extrinsics=((1.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2)))
    points = np.array([[1.0, 0.0, 2.0], [1.0, 0.5, 2.0]])
    # (1, 0.5, 2) - t = (0, 0.5, 2); Rz(-90)·(0, 0.5, 2) = (0.5, 0, 2) -> u = 320 + 500·0.25
    expected = np.array([[320.0, 240.0], [445.0, 240.0]])
    np.testing.assert_allclose(pinhole_pixels(camera, points), expected, rtol=0, atol=1e-9)


@pytest.mark.parametrize("seed", SEEDS)
def test_m0_agrees_with_camera_model_and_the_rpy_convention(seed: int) -> None:
    """M0 reuses sensors/camera_model.py's projection: through general extrinsics it equals PinholeCameraModel."""
    random = np.random.default_rng(seed)
    truth = draw_camera(random)
    points_world = points_in_view(random, truth["extrinsics"], 40)
    translation, (roll, pitch, yaw) = truth["extrinsics"]
    points_camera = (points_world - np.asarray(translation)) @ rotation_from_rpy(roll, pitch, yaw)
    (fx, fy), (cx, cy) = truth["fx_fy"], truth["cx_cy"]
    reference = PinholeCameraModel(width=640, height=480, fx=fx, fy=fy, cx=cx, cy=cy)
    np.testing.assert_allclose(pinhole_pixels(pinhole_of(truth), points_world), reference.project(points_camera),
                               rtol=0, atol=1e-9)


@pytest.mark.parametrize("seed", SEEDS)
def test_m0_fit_recovers_hidden_truth(seed: int) -> None:
    random = np.random.default_rng(seed)
    truth = draw_camera(random)
    camera = pinhole_of(truth)
    points_world = points_in_view(random, truth["extrinsics"], 60)
    fitted = fit_pinhole(points_world, pinhole_pixels(camera, points_world))
    assert isinstance(fitted, PinholeParameters)
    assert_geometry_recovered(fitted, truth, check_distortion=False)
    held_out = points_in_view(random, truth["extrinsics"], 30)
    np.testing.assert_allclose(pinhole_pixels(fitted, held_out), pinhole_pixels(camera, held_out),
                               rtol=0, atol=EXACT_PIXEL_TOL)


@pytest.mark.parametrize("seed", SEEDS)
def test_m0_fit_with_pixel_noise_predicts_held_out_points(seed: int) -> None:
    """WHY 0.3 px: 0.2 px noise over 200 points leaves ~0.05 px prediction error for 10 parameters; 0.3 px is ~6σ."""
    random = np.random.default_rng(seed)
    truth = draw_camera(random)
    camera = pinhole_of(truth)
    points_world = points_in_view(random, truth["extrinsics"], 200)
    noisy = pinhole_pixels(camera, points_world) + random.normal(0.0, 0.2, size=(200, 2))
    fitted = fit_pinhole(points_world, noisy)
    held_out = points_in_view(random, truth["extrinsics"], 100)
    error = np.linalg.norm(pinhole_pixels(fitted, held_out) - pinhole_pixels(camera, held_out), axis=1)
    assert error.max() < 0.3


# --- M1.distortion ---------------------------------------------------------------------------------------------------


def test_m1_closed_form_radial_and_tangential() -> None:
    """Brown-Conrady by hand, at normalized points, with identity extrinsics and fx = fy = 100, c = (0, 0)."""
    def camera(distortion):
        return DistortionParameters(fx_fy=(100.0, 100.0), cx_cy=(0.0, 0.0), extrinsics=IDENTITY_POSE,
                                    distortion=distortion)

    # k1 only, at (0.4, 0): x_d = 0.4·(1 + 0.2·0.16) = 0.4128
    np.testing.assert_allclose(distortion_pixels(camera((0.2, 0.0, 0.0, 0.0, 0.0)), np.array([[0.4, 0.0, 1.0]])),
                               [[41.28, 0.0]], rtol=0, atol=1e-9)
    # k2 and k3, at (0, 0.5): r² = 0.25, radial = 1 + 0.1·0.0625 + 0.05·0.015625 = 1.00703125
    np.testing.assert_allclose(distortion_pixels(camera((0.0, 0.1, 0.0, 0.0, 0.05)), np.array([[0.0, 0.5, 1.0]])),
                               [[0.0, 50.3515625]], rtol=0, atol=1e-9)
    # p1 only, at (0.3, 0.2): x_d = 0.3 + 2·0.01·0.06 = 0.3012, y_d = 0.2 + 0.01·(0.13 + 0.08) = 0.2021
    np.testing.assert_allclose(distortion_pixels(camera((0.0, 0.0, 0.01, 0.0, 0.0)), np.array([[0.3, 0.2, 1.0]])),
                               [[30.12, 20.21]], rtol=0, atol=1e-9)
    # p2 only, at (0.3, 0.2): x_d = 0.3 + 0.01·(0.13 + 0.18) = 0.3031, y_d = 0.2 + 2·0.01·0.06 = 0.2012
    np.testing.assert_allclose(distortion_pixels(camera((0.0, 0.0, 0.0, 0.01, 0.0)), np.array([[0.3, 0.2, 1.0]])),
                               [[30.31, 20.12]], rtol=0, atol=1e-9)
    # the optical axis is never distorted
    np.testing.assert_allclose(distortion_pixels(camera((0.3, -0.1, 0.004, -0.003, 0.02)),
                                                 np.array([[0.0, 0.0, 2.0]])), [[0.0, 0.0]], rtol=0, atol=1e-12)


@pytest.mark.parametrize("seed", SEEDS)
def test_m1_agrees_with_camera_model_plumb_bob(seed: int) -> None:
    random = np.random.default_rng(seed)
    truth = draw_camera(random)
    points_world = points_in_view(random, truth["extrinsics"], 40)
    translation, (roll, pitch, yaw) = truth["extrinsics"]
    points_camera = (points_world - np.asarray(translation)) @ rotation_from_rpy(roll, pitch, yaw)
    (fx, fy), (cx, cy) = truth["fx_fy"], truth["cx_cy"]
    reference = PinholeCameraModel(width=640, height=480, fx=fx, fy=fy, cx=cx, cy=cy, distortion=truth["distortion"])
    np.testing.assert_allclose(distortion_pixels(distortion_of(truth), points_world),
                               reference.project(points_camera), rtol=0, atol=1e-9)


@pytest.mark.parametrize("seed", SEEDS)
def test_m1_with_zero_distortion_is_m0(seed: int) -> None:
    """Fallback M1.distortion -> M0.pinhole: zero coefficients reproduce the pinhole exactly."""
    random = np.random.default_rng(seed)
    truth = {**draw_camera(random), "distortion": (0.0, 0.0, 0.0, 0.0, 0.0)}
    points_world = points_in_view(random, truth["extrinsics"], 50)
    np.testing.assert_array_equal(distortion_pixels(distortion_of(truth), points_world),
                                  pinhole_pixels(pinhole_of(truth), points_world))


@pytest.mark.parametrize("seed", SEEDS)
def test_m1_distortion_moves_pixels(seed: int) -> None:
    """Guards against an M1 that ignores its coefficients: a drawn lens moves off-axis points by > 0.01 px."""
    random = np.random.default_rng(seed)
    truth = draw_camera(random)
    points_world = points_in_view(random, truth["extrinsics"], 50)
    shift = np.linalg.norm(distortion_pixels(distortion_of(truth), points_world)
                           - pinhole_pixels(pinhole_of(truth), points_world), axis=1)
    assert shift.max() > 0.01


@pytest.mark.parametrize("seed", SEEDS)
def test_m1_fit_recovers_hidden_truth(seed: int) -> None:
    random = np.random.default_rng(seed)
    truth = draw_camera(random)
    camera = distortion_of(truth)
    points_world = points_in_view(random, truth["extrinsics"], 150)
    fitted = fit_distortion(points_world, distortion_pixels(camera, points_world))
    assert isinstance(fitted, DistortionParameters)
    assert_geometry_recovered(fitted, truth, check_distortion=True)
    held_out = points_in_view(random, truth["extrinsics"], 30)
    np.testing.assert_allclose(distortion_pixels(fitted, held_out), distortion_pixels(camera, held_out),
                               rtol=0, atol=EXACT_PIXEL_TOL)


@pytest.mark.parametrize("seed", SEEDS)
def test_m1_fit_with_pixel_noise_predicts_held_out_points(seed: int) -> None:
    """WHY 0.3 px: 0.2 px noise over 300 points leaves ~0.05 px prediction error for 15 parameters; 0.3 px is ~6σ."""
    random = np.random.default_rng(seed)
    truth = draw_camera(random)
    camera = distortion_of(truth)
    points_world = points_in_view(random, truth["extrinsics"], 300)
    noisy = distortion_pixels(camera, points_world) + random.normal(0.0, 0.2, size=(300, 2))
    fitted = fit_distortion(points_world, noisy)
    held_out = points_in_view(random, truth["extrinsics"], 100)
    error = np.linalg.norm(distortion_pixels(fitted, held_out) - distortion_pixels(camera, held_out), axis=1)
    assert error.max() < 0.3


# --- M2.exposure_latency ---------------------------------------------------------------------------------------------


def test_m2_closed_form_digital_number_and_arrival() -> None:
    """DN = exposure_response · illuminance · exposure time; arrival = exposed_at + latency. By hand: 40·200·0.01."""
    camera = ExposureLatencyParameters(fx_fy=(500.0, 500.0), cx_cy=(320.0, 240.0), extrinsics=IDENTITY_POSE,
                                       distortion=(0.0, 0.0, 0.0, 0.0, 0.0), exposure_response=40.0, latency=0.05)
    points = np.array([[0.1, 0.2, 1.0]])
    frame = exposure_latency_frame(camera, points, Exposure(illuminance_lx=200.0, exposure_time_s=0.01,
                                                            exposed_at_s=3.0))
    assert isinstance(frame, Frame)
    assert frame.digital_number == pytest.approx(80.0, rel=1e-12)
    assert frame.arrival_time_s == pytest.approx(3.05, rel=1e-12)
    np.testing.assert_allclose(frame.pixels, [[370.0, 340.0]], rtol=0, atol=1e-9)
    # linear in illuminance and in exposure time; no clipping (the ladder's equation has no saturation)
    brighter = exposure_latency_frame(camera, points, Exposure(illuminance_lx=2000.0, exposure_time_s=0.03,
                                                               exposed_at_s=3.0))
    assert brighter.digital_number == pytest.approx(2400.0, rel=1e-12)


@pytest.mark.parametrize("seed", SEEDS)
def test_m2_geometry_is_m1_and_zero_latency_arrives_at_exposure(seed: int) -> None:
    """Fallback M2.exposure_latency -> M1.distortion: M2 never moves a pixel, and latency 0 arrives at exposure."""
    random = np.random.default_rng(seed)
    truth = {**draw_camera(random), "latency": 0.0}
    camera = exposure_latency_of(truth)
    points_world = points_in_view(random, truth["extrinsics"], 50)
    for illuminance_lx, exposure_time_s, exposed_at_s in ((10.0, 0.001, 0.0), (1000.0, 0.02, 12.5)):
        frame = exposure_latency_frame(camera, points_world, Exposure(illuminance_lx, exposure_time_s, exposed_at_s))
        np.testing.assert_array_equal(frame.pixels, distortion_pixels(distortion_of(truth), points_world))
        assert frame.arrival_time_s == exposed_at_s


def draw_exposures(random: np.random.Generator, count: int) -> list[Exposure]:
    return [Exposure(illuminance_lx=float(random.uniform(50.0, 1000.0)),
                     exposure_time_s=float(random.uniform(0.001, 0.02)),
                     exposed_at_s=float(index / 30.0 + random.uniform(0.0, 0.005))) for index in range(count)]


@pytest.mark.parametrize("seed", SEEDS)
def test_m2_fit_recovers_hidden_truth(seed: int) -> None:
    random = np.random.default_rng(seed)
    truth = draw_camera(random)
    camera = exposure_latency_of(truth)
    points_world = points_in_view(random, truth["extrinsics"], 150)
    exposures = draw_exposures(random, 10)
    frames = [exposure_latency_frame(camera, points_world, exposure) for exposure in exposures]
    fitted = fit_exposure_latency(points_world, exposures, frames)
    assert isinstance(fitted, ExposureLatencyParameters)
    assert_geometry_recovered(fitted, truth, check_distortion=True)
    # WHY 1e-9 relative / 1e-12 s: both are closed-form linear fits of exact data
    assert fitted.exposure_response == pytest.approx(truth["exposure_response"], rel=1e-9)
    assert fitted.latency == pytest.approx(truth["latency"], abs=1e-12)


@pytest.mark.parametrize("seed", SEEDS)
def test_m2_fit_with_noisy_light_and_timing(seed: int) -> None:
    """WHY 1 % and 1 ms: 1 % DN noise and 1 ms arrival jitter over 40 frames average to ~0.2 % and ~0.16 ms (1σ)."""
    random = np.random.default_rng(seed)
    truth = draw_camera(random)
    camera = exposure_latency_of(truth)
    points_world = points_in_view(random, truth["extrinsics"], 150)
    exposures = draw_exposures(random, 40)
    frames = []
    for exposure in exposures:
        exact = exposure_latency_frame(camera, points_world, exposure)
        frames.append(Frame(pixels=exact.pixels,
                            digital_number=exact.digital_number * (1.0 + random.normal(0.0, 0.01)),
                            arrival_time_s=exact.arrival_time_s + random.normal(0.0, 0.001)))
    fitted = fit_exposure_latency(points_world, exposures, frames)
    assert fitted.exposure_response == pytest.approx(truth["exposure_response"], rel=0.01)
    assert fitted.latency == pytest.approx(truth["latency"], abs=0.001)
