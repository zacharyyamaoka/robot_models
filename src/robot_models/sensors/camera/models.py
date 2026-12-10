"""The camera's runnable rungs: a scene point in, a pixel (and a frame's grey level and arrival time) out, and fits that
recover each rung's parameters from observations.

Each rung is a frozen parameters dataclass (field names = the ladder's canonical names, SI units) and a pure function
that applies the equation written in ``ladder.py``:

    M0.pinhole            p = K [R | t] X, K from fx_fy and cx_cy, [R | t] the extrinsics
    M1.distortion         Brown-Conrady radial (k1, k2, k3) + tangential (p1, p2) distortion of the projected point
    M2.exposure_latency   DN = exposure_response·illuminance·exposure time; the frame arrives latency after exposure

    import numpy as np
    from robot_models.sensors.camera.models import DistortionParameters, distortion_pixels, fit_distortion

    camera = DistortionParameters(fx_fy=(600.0, 610.0), cx_cy=(320.0, 240.0),
                                  extrinsics=((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)), distortion=(-0.2, 0.05, 0, 0, 0))
    random = np.random.default_rng(0)
    depth = random.uniform(0.5, 3.0, (100, 1))
    points_world = np.hstack([random.uniform(-0.4, 0.4, (100, 2)) * depth, depth])   # camera at the world origin
    fitted = fit_distortion(points_world, distortion_pixels(camera, points_world))
    print(fitted.fx_fy, fitted.distortion)        # ~ (600.0, 610.0) (-0.2, 0.05, 0.0, 0.0, 0.0)

Conventions: ``extrinsics`` = ((x, y, z) m, (roll, pitch, yaw) rad), the camera's optical frame (x right, y down,
z forward) in the world it is calibrated against; R = Rz(yaw)·Ry(pitch)·Rx(roll) and X_cam = Rᵀ (X_world − t).
``distortion`` = (k1, k2, p1, p2, k3), OpenCV's plumb_bob order. The projection itself is
``robot_models.sensors.camera_model.PinholeCameraModel.project`` (reused, so M0/M1 and the renderer never disagree).

Fits: a direct linear transform (DLT, Hartley-normalised) gives K, R and t in closed form from one view of
non-coplanar points; Levenberg-Marquardt then refines every parameter of the rung on the reprojection error.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np

from robot_models.sensors.camera_model import PinholeCameraModel

IMPLEMENTED_RUNGS = ("M0.pinhole", "M1.distortion", "M2.exposure_latency")
"""The camera rungs with runnable reference code here; M3.rolling_shutter and above only declare their equations."""

Pair = tuple[float, float]
Pose = tuple[tuple[float, float, float], tuple[float, float, float]]
Distortion = tuple[float, float, float, float, float]

NO_DISTORTION: Distortion = (0.0, 0.0, 0.0, 0.0, 0.0)

# --- parameters, one dataclass per rung --------------------------------------------------------------------------------


def _pair(name: str, value: Any) -> Pair:
    first, second = value
    pair = (float(first), float(second))
    if not all(math.isfinite(v) for v in pair):
        raise ValueError(f"{name} must be two finite numbers, got {value!r}")
    return pair


def _pose(value: Any) -> Pose:
    translation, angles = value
    x, y, z = (float(v) for v in translation)
    roll, pitch, yaw = (float(v) for v in angles)
    return ((x, y, z), (roll, pitch, yaw))


def _distortion(value: Any) -> Distortion:
    coefficients = tuple(float(v) for v in value)
    if len(coefficients) != 5:
        raise ValueError(f"distortion is (k1, k2, p1, p2, k3), got {value!r}")
    return coefficients  # type: ignore[return-value]


def _check_focal(fx_fy: Pair) -> None:
    if fx_fy[0] <= 0.0 or fx_fy[1] <= 0.0:
        raise ValueError(f"focal lengths must be > 0 px, got {fx_fy!r}")


@dataclass(frozen=True)
class PinholeParameters:
    """M0.pinhole: focal lengths ``fx_fy`` [px], principal point ``cx_cy`` [px], ``extrinsics`` ((m), (rad))."""

    fx_fy: Pair
    cx_cy: Pair
    extrinsics: Pose

    def __post_init__(self) -> None:
        object.__setattr__(self, "fx_fy", _pair("fx_fy", self.fx_fy))
        object.__setattr__(self, "cx_cy", _pair("cx_cy", self.cx_cy))
        object.__setattr__(self, "extrinsics", _pose(self.extrinsics))
        _check_focal(self.fx_fy)

    @classmethod
    def from_generic(cls, part: Any) -> PinholeParameters:
        """Every field read by name from a generic part (``robot_models.generic.generic("camera")``)."""
        return cls(fx_fy=part["fx_fy"], cx_cy=part["cx_cy"], extrinsics=part["extrinsics"])


@dataclass(frozen=True)
class DistortionParameters:
    """M1.distortion: M0.pinhole's fields plus ``distortion`` = (k1, k2, p1, p2, k3), dimensionless."""

    fx_fy: Pair
    cx_cy: Pair
    extrinsics: Pose
    distortion: Distortion

    def __post_init__(self) -> None:
        object.__setattr__(self, "fx_fy", _pair("fx_fy", self.fx_fy))
        object.__setattr__(self, "cx_cy", _pair("cx_cy", self.cx_cy))
        object.__setattr__(self, "extrinsics", _pose(self.extrinsics))
        object.__setattr__(self, "distortion", _distortion(self.distortion))
        _check_focal(self.fx_fy)

    @classmethod
    def from_generic(cls, part: Any) -> DistortionParameters:
        """Every field read by name from a generic part (``robot_models.generic.generic("camera")``)."""
        return cls(fx_fy=part["fx_fy"], cx_cy=part["cx_cy"], extrinsics=part["extrinsics"],
                   distortion=part["distortion"])


@dataclass(frozen=True)
class ExposureLatencyParameters:
    """M2.exposure_latency: M1.distortion's fields plus ``exposure_response`` [DN/(lx·s)] and ``latency`` [s]."""

    fx_fy: Pair
    cx_cy: Pair
    extrinsics: Pose
    distortion: Distortion
    exposure_response: float
    latency: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "fx_fy", _pair("fx_fy", self.fx_fy))
        object.__setattr__(self, "cx_cy", _pair("cx_cy", self.cx_cy))
        object.__setattr__(self, "extrinsics", _pose(self.extrinsics))
        object.__setattr__(self, "distortion", _distortion(self.distortion))
        object.__setattr__(self, "exposure_response", float(self.exposure_response))
        object.__setattr__(self, "latency", float(self.latency))
        _check_focal(self.fx_fy)
        # WHY no sign check on latency or response: a fit of a zero-latency camera lands a hair either side of zero,
        # and that is the honest answer; only non-finite values are refused.
        if not (math.isfinite(self.exposure_response) and math.isfinite(self.latency)):
            raise ValueError(f"exposure_response and latency must be finite: {self}")

    @classmethod
    def from_generic(cls, part: Any) -> ExposureLatencyParameters:
        """Every field read by name from a generic part (``robot_models.generic.generic("camera")``)."""
        return cls(fx_fy=part["fx_fy"], cx_cy=part["cx_cy"], extrinsics=part["extrinsics"],
                   distortion=part["distortion"], exposure_response=part["exposure_response"],
                   latency=part["latency"])


@dataclass(frozen=True)
class Exposure:
    """One frame's conditions: the scene's ``illuminance_lx`` [lx], the ``exposure_time_s`` [s] and when the exposure
    happened, ``exposed_at_s`` [s] on the clock the arrival is read on."""

    illuminance_lx: float
    exposure_time_s: float
    exposed_at_s: float


@dataclass(frozen=True, eq=False)
class Frame:
    """What M2.exposure_latency reports for one exposure: the points' ``pixels`` (N, 2), the uniformly lit grey
    card's ``digital_number`` [DN] and the frame's ``arrival_time_s`` [s]."""

    pixels: np.ndarray
    digital_number: float
    arrival_time_s: float


# --- the rungs' equations ----------------------------------------------------------------------------------------------


def rotation_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """R = Rz(yaw)·Ry(pitch)·Rx(roll): the optical frame's axes in the world, as columns."""
    # WHY spelled-out names: cx, cy are the principal point in this module, so cy must never mean cos(yaw).
    cos_roll, sin_roll = math.cos(roll), math.sin(roll)
    cos_pitch, sin_pitch = math.cos(pitch), math.sin(pitch)
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cos_yaw * cos_pitch,
         cos_yaw * sin_pitch * sin_roll - sin_yaw * cos_roll,
         cos_yaw * sin_pitch * cos_roll + sin_yaw * sin_roll],
        [sin_yaw * cos_pitch,
         sin_yaw * sin_pitch * sin_roll + cos_yaw * cos_roll,
         sin_yaw * sin_pitch * cos_roll - cos_yaw * sin_roll],
        [-sin_pitch, cos_pitch * sin_roll, cos_pitch * cos_roll],
    ])


_GIMBAL_LOCK_TOLERANCE = 1e-9
"""|R[2, 0]| above 1 − this is gimbal lock: |pitch| within ~0.0026 deg of 90 deg, where roll and yaw merge."""


def rpy_from_rotation(rotation: np.ndarray) -> tuple[float, float, float]:
    """The inverse of ``rotation_from_rpy`` for |pitch| < 90 deg; raises ValueError at gimbal lock.

    WHY raise rather than pick a split: at |pitch| = 90 deg, R depends only on roll − yaw (or roll + yaw), so any
    returned (roll, yaw) would be one arbitrary member of a family; a caller fitting extrinsics must know that."""
    sin_pitch = -float(rotation[2, 0])
    if abs(sin_pitch) > 1.0 - _GIMBAL_LOCK_TOLERANCE:
        raise ValueError(f"gimbal lock: R[2, 0] = {float(rotation[2, 0])!r} (|pitch| = 90 deg), roll and yaw are "
                         "not separable")
    pitch = math.asin(sin_pitch)
    roll = math.atan2(float(rotation[2, 1]), float(rotation[2, 2]))
    yaw = math.atan2(float(rotation[1, 0]), float(rotation[0, 0]))
    return roll, pitch, yaw


def _rpy_seed(rotation: np.ndarray) -> tuple[float, float, float]:
    """``rpy_from_rotation``, but at gimbal lock it picks yaw = 0 instead of raising (the fit's LM start).

    WHY a private lock-tolerant split: any (roll, yaw) pair that reproduces R is an equally valid starting point for
    Levenberg-Marquardt, and the residual is smooth through pitch = 90 deg; only the public inverse must refuse."""
    sin_pitch = -float(rotation[2, 0])
    if abs(sin_pitch) <= 1.0 - _GIMBAL_LOCK_TOLERANCE:
        return rpy_from_rotation(rotation)
    # Candidate 1, the ordinary split, pitch by atan2 (asin loses ~1e-8 rad here): accurate inside the tolerance band.
    cos_pitch = math.hypot(float(rotation[2, 1]), float(rotation[2, 2]))
    near_lock = (math.atan2(float(rotation[2, 1]), float(rotation[2, 2])), math.atan2(sin_pitch, cos_pitch),
                 math.atan2(float(rotation[1, 0]), float(rotation[0, 0])))
    # Candidate 2, exactly at lock with yaw = 0 and pitch = ±90 deg: R[0, 1] = ±sin(roll), R[1, 1] = cos(roll).
    lock_sign = math.copysign(1.0, sin_pitch)
    at_lock = (math.atan2(lock_sign * float(rotation[0, 1]), float(rotation[1, 1])), math.asin(lock_sign), 0.0)
    # WHY keep whichever rebuilds R better: candidate 1 degrades as cos(pitch) -> 0, candidate 2 as it leaves 0.
    return min((near_lock, at_lock), key=lambda angles: float(np.abs(rotation_from_rpy(*angles) - rotation).max()))


def points_in_camera(extrinsics: Pose, points_world: np.ndarray) -> np.ndarray:
    """World points (N, 3) -> the optical frame: X_cam = Rᵀ (X_world − t)."""
    translation, (roll, pitch, yaw) = extrinsics
    points = np.asarray(points_world, dtype=float).reshape(-1, 3)
    return (points - np.asarray(translation, dtype=float)) @ rotation_from_rpy(roll, pitch, yaw)


def _project(fx_fy: Pair, cx_cy: Pair, extrinsics: Pose, distortion: Distortion,
             points_world: np.ndarray) -> np.ndarray:
    # WHY through PinholeCameraModel.project: one projection for the ladder's rungs and the renderer (camera_model.py),
    # so they can never drift apart. Width and height do not enter the projection; 1 x 1 only satisfies its checks.
    (fx, fy), (cx, cy) = fx_fy, cx_cy
    lens = PinholeCameraModel(width=1, height=1, fx=fx, fy=fy, cx=cx, cy=cy, distortion=distortion)
    return lens.project(points_in_camera(extrinsics, points_world))


def pinhole_pixels(parameters: PinholeParameters, points_world: np.ndarray) -> np.ndarray:
    """M0.pinhole: world points (N, 3) -> pixels (N, 2), u = fx·x/z + cx, v = fy·y/z + cy in the optical frame."""
    return _project(parameters.fx_fy, parameters.cx_cy, parameters.extrinsics, NO_DISTORTION, points_world)


def distortion_pixels(parameters: DistortionParameters, points_world: np.ndarray) -> np.ndarray:
    """M1.distortion: world points (N, 3) -> pixels (N, 2) through the Brown-Conrady lens (plumb_bob), then K.

    With zero coefficients this is ``pinhole_pixels`` bit for bit (the fallback M1.distortion -> M0.pinhole)."""
    return _project(parameters.fx_fy, parameters.cx_cy, parameters.extrinsics, parameters.distortion, points_world)


def exposure_latency_frame(parameters: ExposureLatencyParameters, points_world: np.ndarray,
                           exposure: Exposure) -> Frame:
    """M2.exposure_latency: one exposure's frame. Pixels are M1.distortion's (exposure never moves a pixel);
    DN = exposure_response·illuminance·exposure time, unclipped (the ladder's equation has no saturation); the frame
    arrives ``latency`` after the exposure."""
    pixels = _project(parameters.fx_fy, parameters.cx_cy, parameters.extrinsics, parameters.distortion, points_world)
    digital_number = parameters.exposure_response * exposure.illuminance_lx * exposure.exposure_time_s
    return Frame(pixels=pixels, digital_number=float(digital_number),
                 arrival_time_s=exposure.exposed_at_s + parameters.latency)


# --- fits --------------------------------------------------------------------------------------------------------------


def _hartley_normaliser(points: np.ndarray) -> np.ndarray:
    """The similarity that moves ``points`` (N, d) to zero mean and RMS distance sqrt(d) (Hartley 1997)."""
    dimension = points.shape[1]
    centre = points.mean(axis=0)
    spread = np.sqrt(((points - centre) ** 2).sum(axis=1).mean())
    scale = math.sqrt(dimension) / spread
    transform = np.eye(dimension + 1)
    transform[:dimension, :dimension] *= scale
    transform[:dimension, dimension] = -scale * centre
    return transform


def _rq(matrix: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """RQ decomposition of a 3 x 3 matrix: matrix = upper · orthogonal, the upper factor's diagonal positive."""
    flip = np.eye(3)[::-1]
    orthogonal_t, upper_t = np.linalg.qr((flip @ matrix).T)
    upper = flip @ upper_t.T @ flip
    orthogonal = flip @ orthogonal_t.T
    signs = np.diag(np.sign(np.diag(upper)))
    return upper @ signs, signs @ orthogonal


def _direct_linear_transform(points_world: np.ndarray, pixels: np.ndarray) -> tuple[Pair, Pair, Pose]:
    """K, R and t from one view of non-coplanar points, ignoring the lens (the fit's starting point)."""
    world_normaliser = _hartley_normaliser(points_world)
    pixel_normaliser = _hartley_normaliser(pixels)
    world = np.hstack([points_world, np.ones((len(points_world), 1))]) @ world_normaliser.T
    image = np.hstack([pixels, np.ones((len(pixels), 1))]) @ pixel_normaliser.T
    rows = []
    for (u, v, _), point in zip(image, world, strict=True):
        rows.append(np.concatenate([point, np.zeros(4), -u * point]))
        rows.append(np.concatenate([np.zeros(4), point, -v * point]))
    _, _, right = np.linalg.svd(np.asarray(rows))
    projection = np.linalg.inv(pixel_normaliser) @ right[-1].reshape(3, 4) @ world_normaliser
    # WHY fix the overall sign by the points' depth: P and −P project identically; only one puts them in front.
    depth_row = projection[2] / np.linalg.norm(projection[2, :3])
    if np.mean(np.hstack([points_world, np.ones((len(points_world), 1))]) @ depth_row) < 0.0:
        projection = -projection
    calibration, camera_from_world = _rq(projection[:, :3])
    if np.linalg.det(camera_from_world) < 0.0:
        camera_from_world, projection = -camera_from_world, -projection
        calibration, camera_from_world = _rq(projection[:, :3])
    translation = -np.linalg.solve(projection[:, :3], projection[:, 3])
    calibration = calibration / calibration[2, 2]
    roll, pitch, yaw = _rpy_seed(camera_from_world.T)
    return ((float(calibration[0, 0]), float(calibration[1, 1])), (float(calibration[0, 2]), float(calibration[1, 2])),
            (tuple(float(v) for v in translation), (roll, pitch, yaw)))  # type: ignore[return-value]


def _unpack(vector: np.ndarray) -> tuple[Pair, Pair, Pose, Distortion]:
    distortion = tuple(float(v) for v in vector[10:15]) + (0.0,) * (15 - len(vector))
    return ((float(vector[0]), float(vector[1])), (float(vector[2]), float(vector[3])),
            (tuple(float(v) for v in vector[4:7]), tuple(float(v) for v in vector[7:10])),  # type: ignore[return-value]
            distortion)  # type: ignore[return-value]


def _residual(vector: np.ndarray, points_world: np.ndarray, pixels: np.ndarray) -> np.ndarray:
    """Reprojection error (2N,) of the parameter vector [fx, fy, cx, cy, t(3), rpy(3), (k1, k2, p1, p2, k3)],
    laid out [u errors..., v errors...].

    WHY through ``_project``: the fit and the renderer share one projection (PinholeCameraModel.project), so a fitted
    camera reproduces exactly what the renderer draws; a private Brown-Conrady copy could drift from it."""
    fx_fy, cx_cy, extrinsics, distortion = _unpack(vector)
    if not (fx_fy[0] > 0.0 and fx_fy[1] > 0.0):
        # WHY infinite, not an exception: an LM trial step past fx = 0 is simply a worse candidate; the fit rejects a
        # non-finite cost and raises its damping (PinholeCameraModel refuses a non-positive focal length).
        return np.full(2 * len(pixels), math.inf)
    predicted = _project(fx_fy, cx_cy, extrinsics, distortion, points_world)
    return np.concatenate([predicted[:, 0] - pixels[:, 0], predicted[:, 1] - pixels[:, 1]])


def _jacobian(vector: np.ndarray, points_world: np.ndarray, pixels: np.ndarray) -> np.ndarray:
    """d(reprojection error)/d(parameters) (2N, P) at a feasible ``vector`` (finite residual), by central differences.

    WHY a one-sided difference when one probe is infeasible: at fx or fy within a step of 0 the probe behind lands
    on fx <= 0, where ``_residual`` is +inf, and the central difference would be inf (or inf - inf = nan), poisoning
    the whole normal matrix; the probe that stays feasible plus the point itself still give the slope."""
    error = _residual(vector, points_world, pixels)
    steps = 1e-6 * np.maximum(np.abs(vector), 1e-2)
    jacobian = np.empty((len(error), len(vector)))
    for index, step in enumerate(steps):
        ahead, behind = vector.copy(), vector.copy()
        ahead[index] += step
        behind[index] -= step
        error_ahead = _residual(ahead, points_world, pixels)
        error_behind = _residual(behind, points_world, pixels)
        ahead_ok, behind_ok = bool(np.all(np.isfinite(error_ahead))), bool(np.all(np.isfinite(error_behind)))
        if ahead_ok and behind_ok:
            jacobian[:, index] = (error_ahead - error_behind) / (2.0 * step)
        elif ahead_ok:
            jacobian[:, index] = (error_ahead - error) / step
        elif behind_ok:
            jacobian[:, index] = (error - error_behind) / step
        else:
            # WHY zero: a parameter no probe can move without leaving the feasible set carries no slope to follow;
            # LM then leaves it where it is rather than stepping on nan.
            jacobian[:, index] = 0.0
    return jacobian


def _levenberg_marquardt(vector: np.ndarray, points_world: np.ndarray, pixels: np.ndarray,
                         iterations: int = 200) -> np.ndarray:
    """Minimise the reprojection error from ``vector`` (Marquardt's diagonal damping, central-difference Jacobian).

    WHY central differences and not an analytic Jacobian: Gauss-Newton converges to the same zero-residual point
    whatever the Jacobian's small error, and the residual is cheap; one formula to keep right instead of two.
    A trial step to fx or fy <= 0 costs +inf and is rejected (the damping rises), so the fit never leaves fx, fy > 0."""
    current = vector.astype(float).copy()
    error = _residual(current, points_world, pixels)
    cost = float(error @ error)
    damping = 1e-3
    for _ in range(iterations):
        jacobian = _jacobian(current, points_world, pixels)
        normal = jacobian.T @ jacobian
        gradient = jacobian.T @ error
        improved = False
        while damping < 1e12:
            damped = normal + damping * np.diag(np.diag(normal))
            try:
                update = -np.linalg.solve(damped, gradient)
            except np.linalg.LinAlgError:
                damping *= 10.0
                continue
            candidate = current + update
            candidate_error = _residual(candidate, points_world, pixels)
            candidate_cost = float(candidate_error @ candidate_error)
            if math.isfinite(candidate_cost) and candidate_cost <= cost:
                small = np.all(np.abs(update) <= 1e-13 * np.maximum(np.abs(current), 1.0))
                current, error, cost = candidate, candidate_error, candidate_cost
                damping = max(damping / 10.0, 1e-12)
                improved = True
                if small:
                    return current
                break
            damping *= 10.0
        if not improved:
            break
    return current


def _checked_observations(points_world: np.ndarray, pixels: np.ndarray, parameters: int) -> tuple[np.ndarray,
                                                                                                    np.ndarray]:
    points = np.asarray(points_world, dtype=float).reshape(-1, 3)
    image = np.asarray(pixels, dtype=float).reshape(-1, 2)
    if len(points) != len(image):
        raise ValueError(f"{len(points)} points but {len(image)} pixels")
    # WHY at least 6 points: the DLT has 11 unknowns, two equations a point; the rung needs half its count too.
    if len(points) < max(6, (parameters + 1) // 2):
        raise ValueError(f"a single-view fit of {parameters} parameters needs more than {len(points)} points")
    return points, image


def fit_pinhole(points_world: np.ndarray, pixels: np.ndarray) -> PinholeParameters:
    """M0.pinhole from one view of non-coplanar world points (N, 3) and their pixels (N, 2): DLT, then LM."""
    points, image = _checked_observations(points_world, pixels, 10)
    fx_fy, cx_cy, (translation, angles) = _direct_linear_transform(points, image)
    start = np.array([*fx_fy, *cx_cy, *translation, *angles])
    fx_fy, cx_cy, extrinsics, _ = _unpack(_levenberg_marquardt(start, points, image))
    return PinholeParameters(fx_fy=fx_fy, cx_cy=cx_cy, extrinsics=extrinsics)


def fit_distortion(points_world: np.ndarray, pixels: np.ndarray) -> DistortionParameters:
    """M1.distortion from one view: the M0.pinhole fit first, then LM over every parameter with the lens added.

    WHY two stages: the DLT ignores the lens; refining the pinhole alone first puts K, R, t near the bottom of the
    valley before the five coefficients are freed, so the full fit starts close and does not wander."""
    points, image = _checked_observations(points_world, pixels, 15)
    pinhole = fit_pinhole(points, image)
    start = np.array([*pinhole.fx_fy, *pinhole.cx_cy, *pinhole.extrinsics[0], *pinhole.extrinsics[1],
                      *NO_DISTORTION])
    fx_fy, cx_cy, extrinsics, distortion = _unpack(_levenberg_marquardt(start, points, image))
    return DistortionParameters(fx_fy=fx_fy, cx_cy=cx_cy, extrinsics=extrinsics, distortion=distortion)


def fit_exposure_latency(points_world: np.ndarray, exposures: Sequence[Exposure],
                         frames: Sequence[Frame]) -> ExposureLatencyParameters:
    """M2.exposure_latency from frames of the same points under known exposures.

    Geometry: M1.distortion fitted on the frames' mean pixels (equal-weight least squares over every frame is the
    same as over their mean). Response: DN = exposure_response·(illuminance·exposure time), a line through the origin
    fitted by least squares. Latency: the mean of arrival − exposed_at."""
    if len(exposures) != len(frames) or not frames:
        raise ValueError(f"need one frame per exposure, got {len(exposures)} exposures and {len(frames)} frames")
    mean_pixels = np.mean([np.asarray(frame.pixels, dtype=float) for frame in frames], axis=0)
    geometry = fit_distortion(points_world, mean_pixels)
    light = np.array([exposure.illuminance_lx * exposure.exposure_time_s for exposure in exposures])
    digital_numbers = np.array([frame.digital_number for frame in frames], dtype=float)
    if not np.any(light):
        raise ValueError("every exposure was dark (illuminance·exposure time = 0): the response is unobservable")
    exposure_response = float(light @ digital_numbers / (light @ light))
    delays = np.array([frame.arrival_time_s - exposure.exposed_at_s
                       for exposure, frame in zip(exposures, frames, strict=True)])
    return ExposureLatencyParameters(fx_fy=geometry.fx_fy, cx_cy=geometry.cx_cy, extrinsics=geometry.extrinsics,
                                     distortion=geometry.distortion, exposure_response=exposure_response,
                                     latency=float(delays.mean()))


__all__ = [
    "IMPLEMENTED_RUNGS",
    "DistortionParameters",
    "Exposure",
    "ExposureLatencyParameters",
    "Frame",
    "PinholeParameters",
    "distortion_pixels",
    "exposure_latency_frame",
    "fit_distortion",
    "fit_exposure_latency",
    "fit_pinhole",
    "pinhole_pixels",
    "points_in_camera",
    "rotation_from_rpy",
    "rpy_from_rotation",
]
