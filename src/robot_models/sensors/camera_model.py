"""A camera's physics: a pinhole camera model and the scene in front of its lens (docs/peps/0008). numpy + robot_msgs.

The bottom of the camera burger. A camera's firmware twin (the code that runs on the device: auto exposure, the ISP,
the depth pipeline, the option table) lives in its driver package; under it sits this model, which says what an ideal
sensor would read::

    from robot_msgs.sensor import CameraSettings
    from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel

    model = PinholeCameraModel.ideal(64, 48)                     # fx = fy = width, principal point at the centre
    scene = IdealScene(depth_m=0.5)                              # IdealCamera's test card, a flat plane 0.5 m away
    render = model.render(scene, CameraSettings(exposure_time=0.004, gain=0.0))
    print(render.pixels.mean(), render.depth_m.mean())           # ideal pixels in [0, 1] and z-depth in metres

``Scene`` is what is in front of the lens: ``scene.look(model, camera_pose)`` returns a ``SceneView`` (linear radiance
and z-depth on the model's undistorted pinhole grid). ``IdealScene`` is the test card (no dependencies);
``robot_models.mujoco_world.MujocoScene`` renders a shared ``MujocoWorld`` from one of its cameras (the mujoco extra).
``render`` then applies the lens (Brown-Conrady distortion, resampled nearest-neighbour) and the sensor's response::

    pixel = clip(radiance · exposure_time · exposure_response · 10^(gain / 20), 0, 1)

so exposure and gain move the pixels and never the depth. That is the camera ladder's M0.pinhole, M1.distortion and the
response half of M2.exposure_latency (robot_models.sensors.camera); latency, a rolling shutter and gamma are the
twin's or a higher rung's. Depth 0.0 means no return (nothing in front of that pixel), the depth cameras' convention.

WHY a model and not a twin (Zach, 2026-12-10: "a twin copies software, a model approximates physics"): the radiance a
pixel collects and the distance to the surface are physics; what the device's firmware does with them is a copy of its
code, and belongs to the driver.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Any, Protocol, runtime_checkable

import numpy as np
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraInfo, CameraSettings
from robot_msgs.std import Header

# WHY 1 / 0.004 s: IdealCamera's test card reaches full scale at its default 4 ms exposure and 0 dB.
IDEAL_EXPOSURE_RESPONSE = 250.0


@dataclass(frozen=True)
class SceneView:
    """What the scene puts in front of an ideal pinhole: ``radiance`` (height, width, 3), linear, 1 = full scale at
    one second of exposure per unit response; ``depth_m`` (height, width), z-depth along the optical axis, 0 = none."""

    radiance: np.ndarray
    depth_m: np.ndarray


@dataclass(frozen=True)
class CameraRender:
    """What an ideal sensor reads: ``pixels`` (height, width, 3) in [0, 1] and ``depth_m`` (height, width)."""

    pixels: np.ndarray
    depth_m: np.ndarray


@runtime_checkable
class Scene(Protocol):
    """What is in front of the lens. ``camera_pose`` is the optical frame (x right, y down, z forward) in the scene's
    world; ``None`` means the scene's own camera (a MuJoCo camera's current pose, the test card's fixed one)."""

    def look(self, camera: PinholeCameraModel, camera_pose: Pose | None = None) -> SceneView: ...


@dataclass(frozen=True)
class PinholeCameraModel:
    """Intrinsics in pixels, Brown-Conrady distortion ``(k1, k2, p1, p2, k3)`` (OpenCV's plumb_bob order) and the
    sensor's ``exposure_response`` (full scale per unit radiance per second)."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    distortion: tuple[float, float, float, float, float] = (0.0, 0.0, 0.0, 0.0, 0.0)
    exposure_response: float = IDEAL_EXPOSURE_RESPONSE

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0 or self.fx <= 0 or self.fy <= 0 or self.exposure_response <= 0:
            raise ValueError(f"size, focal lengths and exposure_response must be > 0: {self}")
        object.__setattr__(self, "distortion", tuple(float(c) for c in self.distortion))
        if len(self.distortion) != 5:
            raise ValueError(f"distortion is (k1, k2, p1, p2, k3), got {self.distortion}")

    @classmethod
    def ideal(cls, width: int = 64, height: int = 48, **others: Any) -> PinholeCameraModel:
        """IdealCamera's lens: fx = fy = width (~53 deg across), the principal point at the centre, no distortion."""
        return cls(width=int(width), height=int(height), fx=float(width), fy=float(width), cx=width / 2.0,
                   cy=height / 2.0, **others)

    @classmethod
    def from_camera_info(cls, info: CameraInfo, **others: Any) -> PinholeCameraModel:
        k = np.asarray(info.k, dtype=float).reshape(3, 3)
        given = [float(c) for c in np.asarray(info.d if info.d is not None else (), dtype=float).ravel()[:5]]
        distortion = tuple(given) + (0.0,) * (5 - len(given))
        return cls(width=int(info.width), height=int(info.height), fx=float(k[0, 0]), fy=float(k[1, 1]),
                   cx=float(k[0, 2]), cy=float(k[1, 2]), distortion=distortion, **others)

    def scaled_to(self, width: int, height: int) -> PinholeCameraModel:
        """The same lens read out at ``width`` x ``height`` (a binned or resized stream): focal lengths scale with the
        frame, the principal point scales about the frame's outer pixel EDGES, distortion and response are kept.

        WHY about the edges: pixel centres sit on integers here (OpenCV's convention, see ``rays``), so the frame
        spans [-0.5, width - 0.5]; a resize maps u to (u + 0.5) * s - 0.5, and cx with it. Scaling cx by s alone would
        shift every ray by (s - 1) / 2 px."""
        if int(width) <= 0 or int(height) <= 0:
            raise ValueError(f"a readout needs a positive size, got {width} x {height}")
        scale_x, scale_y = int(width) / self.width, int(height) / self.height
        return replace(self, width=int(width), height=int(height), fx=self.fx * scale_x, fy=self.fy * scale_y,
                       cx=(self.cx + 0.5) * scale_x - 0.5, cy=(self.cy + 0.5) * scale_y - 0.5)

    def camera_info(self, frame_id: str = "") -> CameraInfo:
        k = [[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]]
        extra = {"d": list(self.distortion)} if any(self.distortion) else {}
        return CameraInfo(width=self.width, height=self.height, k=k, header=Header(frame_id=frame_id), **extra)

    # --- geometry ------------------------------------------------------------------------------------------------

    def distort(self, normalized: np.ndarray) -> np.ndarray:
        """Ideal normalized image points (N, 2) -> distorted ones (Brown 1966; OpenCV's plumb_bob)."""
        k1, k2, p1, p2, k3 = self.distortion
        x, y = np.asarray(normalized, dtype=float).T
        r2 = x * x + y * y
        radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
        return np.stack([x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x),
                         y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y], axis=-1)

    def undistort(self, distorted: np.ndarray, iterations: int = 20) -> np.ndarray:
        """Distorted normalized points (N, 2) -> ideal ones, by fixed-point iteration (OpenCV's undistortPoints)."""
        target = np.asarray(distorted, dtype=float)
        ideal = target.copy()
        if not any(self.distortion):
            return ideal
        for _ in range(iterations):
            ideal = ideal + (target - self.distort(ideal))
        return ideal

    def project(self, points_optical: np.ndarray) -> np.ndarray:
        """Points (N, 3) in the optical frame -> distorted pixel coordinates (N, 2) (u right, v down)."""
        points = np.asarray(points_optical, dtype=float).reshape(-1, 3)
        distorted = self.distort(points[:, :2] / points[:, 2:3])
        return np.stack([self.fx * distorted[:, 0] + self.cx, self.fy * distorted[:, 1] + self.cy], axis=-1)

    def rays(self) -> np.ndarray:
        """Each pixel of the undistorted grid as an optical-frame direction (height, width, 3) with z = 1."""
        rows, cols = np.mgrid[0:self.height, 0:self.width].astype(float)
        return np.stack([(cols - self.cx) / self.fx, (rows - self.cy) / self.fy, np.ones_like(rows)], axis=-1)

    # --- the sensor ----------------------------------------------------------------------------------------------

    def response(self, radiance: np.ndarray, settings: CameraSettings) -> np.ndarray:
        """Linear radiance -> pixel values in [0, 1] under the settings' exposure time [s] and gain [dB]."""
        exposure_s = 0.004 if settings.exposure_time is None else float(settings.exposure_time)
        gain_db = 0.0 if settings.gain is None else float(settings.gain)
        scale = exposure_s * self.exposure_response * 10.0 ** (gain_db / 20.0)
        return np.clip(np.asarray(radiance, dtype=float) * scale, 0.0, 1.0)

    def _through_lens(self, image: np.ndarray) -> np.ndarray:
        """Resample an undistorted-grid image onto the distorted sensor grid (nearest neighbour)."""
        if not any(self.distortion):
            return image
        rows, cols = np.mgrid[0:self.height, 0:self.width].astype(float)
        distorted = np.stack([((cols - self.cx) / self.fx).ravel(), ((rows - self.cy) / self.fy).ravel()], axis=-1)
        ideal = self.undistort(distorted)
        source_cols = np.rint(ideal[:, 0] * self.fx + self.cx).astype(int)
        source_rows = np.rint(ideal[:, 1] * self.fy + self.cy).astype(int)
        inside = (source_cols >= 0) & (source_cols < self.width) & (source_rows >= 0) & (source_rows < self.height)
        out = np.zeros_like(image).reshape(self.height * self.width, *image.shape[2:])
        out[inside] = image[source_rows[inside], source_cols[inside]]
        return out.reshape(image.shape)

    def render(self, scene: Scene, settings: CameraSettings, camera_pose: Pose | None = None) -> CameraRender:
        """The ideal sensor's frame of ``scene``: pixels through the lens and the sensor's response, and depth."""
        view = scene.look(self, camera_pose)
        return CameraRender(pixels=self._through_lens(self.response(view.radiance, settings)),
                            depth_m=self._through_lens(np.asarray(view.depth_m, dtype=float)))


@dataclass(frozen=True)
class IdealScene:
    """IdealCamera's test card: a 0..1 grey diagonal ramp on a flat plane ``depth_m`` in front of the home pose.

    The card is fixed in the world, not to the lens: its home optical frame (``camera_pose()``, the identity) is the
    world, and the card is the plane z = ``depth_m`` in it. From home a camera sees exactly the ramp it always has,
    ``(row + col) / (height + width)`` (byte for byte: tests/test_camera_model.py); a camera turned or moved away
    sees the same plane from there, the ramp continuing past the home frame and repeating every ``height + width``
    pixels (``ramp mod 1``: diagonal tiles), so a gimbal that pans or tilts moves the picture. A ray that never meets
    the plane (looking 90 deg or more away from it) has no return: depth 0, radiance 0.

    WHY world-fixed (2026-12-10, the OBSBOT twin): a card fixed to the lens did not change when the gimbal panned,
    which the twin's old TiledScene showed. WHY the home path is the old formula: frames at the default pose (every
    IdealCamera and every twin that never turns) stay byte-identical, so no recorded replay moves."""

    depth_m: float = 0.5

    def camera_pose(self) -> Pose:
        """The home optical frame in the card's world: the identity (the card is ``depth_m`` straight ahead)."""
        return Pose.from_matrix(np.eye(4))

    def look(self, camera: PinholeCameraModel, camera_pose: Pose | None = None) -> SceneView:
        pose = None if camera_pose is None else camera_pose.to_matrix()
        if pose is None or np.allclose(pose, np.eye(4), rtol=0.0, atol=1e-12):
            return self._home_view(camera)
        directions = camera.rays() @ pose[:3, :3].T          # optical rays (z = 1) in the world
        origin = pose[:3, 3]
        with np.errstate(divide="ignore", invalid="ignore"):
            along = (self.depth_m - origin[2]) / directions[..., 2]   # = z-depth along the turned axis (ray z = 1)
        hit = (directions[..., 2] > 0.0) & np.isfinite(along) & (along > 0.0)
        along = np.where(hit, along, 0.0)
        points = origin + along[..., None] * directions
        # where the home view of this lens draws that point of the plane, in (fractional) pixels
        home_cols = camera.fx * points[..., 0] / self.depth_m + camera.cx
        home_rows = camera.fy * points[..., 1] / self.depth_m + camera.cy
        ramp = np.mod((home_rows + home_cols) / float(camera.height + camera.width), 1.0)
        radiance = np.repeat(np.where(hit, ramp, 0.0)[..., None], 3, axis=-1)
        return SceneView(radiance=radiance, depth_m=along)

    def _home_view(self, camera: PinholeCameraModel) -> SceneView:
        rows, cols = np.mgrid[0:camera.height, 0:camera.width]
        ramp = (rows + cols) / float(camera.height + camera.width)  # 0..1 diagonal ramp
        # WHY radiance = the ramp: 4 ms x IDEAL_EXPOSURE_RESPONSE (250) = 1, so the card reads exactly the ramp at
        # IdealCamera's default 4 ms, 0 dB, as it always has.
        radiance = np.repeat(ramp[..., None], 3, axis=-1)
        return SceneView(radiance=radiance, depth_m=np.full((camera.height, camera.width), self.depth_m))


__all__ = ["CameraRender", "IdealScene", "PinholeCameraModel", "Scene", "SceneView"]
