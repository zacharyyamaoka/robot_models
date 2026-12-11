"""The INNER seam of a camera: the contract between a camera's firmware twin and the physics model under it.

    from robot_msgs.sensor import CameraSettings
    from robot_models.interfaces.camera_model import CAMERA_MODEL, camera_model_part
    from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel

    part = camera_model_part(PinholeCameraModel.ideal(), IdealScene(), name="overhead")
    part.command(CameraSettings(exposure_time=0.002), None)  # one frame, at this exposure and pose (None: the scene's)
    frame = part.read()                         # robot_msgs RgbdFrame: colour 32FC3 in [0, 1], depth 32FC1 m (0 = none)
    part.settings()                             # robot_msgs CameraInfo: the optics
    part.configure(part.settings().scaled(0.5)) # new optics: the next frame is rendered through them

The camera's outside (CAMERA_RGB / CAMERA_RGBD, PEP 0005) has no command; its firmware does (auto exposure picks an
exposure, a gimbal's loop a pose), and the physics model renders what those give. So, one level down (docs/peps/0011),
derived from the typed function `signatures.camera_model` (docs/peps/0013):

| | outside (CAMERA_RGBD) | inside (CAMERA_MODEL) |
|---|---|---|
| read() | RgbdFrame (what the device sends) | robot_msgs RgbdFrame: the ideal sensor, linear float colour + metric depth |
| command() | none | two ports: robot_msgs CameraSettings (the exposure) + the optical frame's Pose (None = the scene's own camera) |
| settings | CameraSettings (exposure, gain...) | robot_msgs CameraInfo (the optics: size, k, plumb_bob d) |
| utilities | check_comms, reset, identify | check_comms, reset |

One command renders one frame (it advances one frame period); a read returns the latest frame and never advances. The
scene (what is in front of the lens: `IdealScene`, a `MujocoScene`) is held by the part, not the contract: the twin
never sees it. WHY a read is RgbdFrame for every camera: the physics always has depth; an rgb-only twin uses `color`.
WHY float colour (32FC3) and not rgb8: quantising, gamma and the ISP are firmware, which lives in the twin.
"""

from __future__ import annotations

import warnings
from typing import Any, ClassVar, Protocol, runtime_checkable

import numpy as np
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraInfo, CameraSettings, Image, RgbdFrame
from robot_msgs.std import Header

from robot_models.interfaces.base import ActuatorBase
from robot_models.interfaces.core import Part, Utility
from robot_models.interfaces.signatures import CAMERA_MODEL_UTILITIES, camera_model, contract_from_signature
from robot_models.sensors.camera_model import PinholeCameraModel, Scene

# WHY 30 Hz: the frame period when a command names no frame rate; the twins on the rack run at 30 fps.
DEFAULT_FRAME_RATE_HZ = 30.0


@runtime_checkable
class CameraModelPart(Part, Protocol):
    def read(self) -> RgbdFrame: ...

    def command(self, settings: CameraSettings, pose: Pose | None = None, /) -> None: ...

    def settings(self) -> CameraInfo: ...

    def configure(self, changes: CameraInfo) -> CameraInfo: ...


CHECK_COMMS, RESET = CAMERA_MODEL_UTILITIES
UTILITIES = CAMERA_MODEL_UTILITIES

# WHY derived, and CameraSettings the command type with the pose beside it (PEP 0013 step 2; Zach, 2026-12-10: "the
# command type is CameraSettings"): the signature is the one declaration; CameraCommand, the bundle, is deprecated.
CAMERA_MODEL = contract_from_signature(camera_model, protocol=CameraModelPart, command_port="settings")


def _plumb_bob(info: CameraInfo) -> None:
    """Refuse optics the pinhole model cannot render (ValueError): another distortion model, or more than five terms."""
    if info.distortion_model not in ("plumb_bob", ""):
        raise ValueError(f"the pinhole camera model renders plumb_bob distortion (k1, k2, p1, p2, k3), not "
                         f"{info.distortion_model!r}")
    if len(info.d) > 5 and np.any(np.asarray(info.d)[5:] != 0.0):
        raise ValueError(f"plumb_bob has five terms; got {len(info.d)} with non-zero ones past the fifth")


class CameraModelBehindContract(ActuatorBase):
    """A `PinholeCameraModel` looking at a `Scene`, behind CAMERA_MODEL (build it with `camera_model_part`)."""

    settings_type = CameraInfo
    command_type = CameraSettings
    UTILITIES: ClassVar[tuple[Utility, ...]] = UTILITIES

    def __init__(self, model: PinholeCameraModel, scene: Scene, *, name: str = "camera",
                 frame_rate_hz: float = DEFAULT_FRAME_RATE_HZ) -> None:
        if not isinstance(scene, Scene):
            raise TypeError(f"a camera model looks at a robot_models Scene, got {type(scene).__name__}")
        super().__init__(name)
        self.scene = scene
        self.frame_rate_hz = float(frame_rate_hz)
        self._built_model = model
        self._built_info = model.camera_info(frame_id=f"{name}_optical")
        self.model, self._info = self._built_model, self._built_info
        self._exposure, self._pose = CameraSettings(), None
        self._stamp = 0.0
        self._frame: RgbdFrame | None = None

    def _render(self) -> RgbdFrame:
        # WHY float32 (0.9.1): the same bytes as the float64 frame cast down (tests/test_camera_render_parity.py)
        render = self.model.render(self.scene, self._exposure, self._pose, dtype=np.float32)
        header = Header(stamp=self._stamp, frame_id=self._info.header.frame_id)
        color = Image(data=render.pixels, encoding="32FC3", header=header)
        depth = Image(data=render.depth_m, encoding="32FC1", header=header)
        return RgbdFrame(color=color, depth=depth, header=header)

    def _read(self) -> RgbdFrame:
        if self._frame is None:  # WHY lazily: the first read before any command shows the built exposure and pose
            self._frame = self._render()
        return self._frame

    def command(self, settings: CameraSettings, pose: Pose | None = None, /) -> None:
        """One frame at this exposure and pose (None: the scene's own camera): it advances one frame period."""
        if self._closed:
            raise RuntimeError(f"{self.name!r} is closed")
        if hasattr(settings, "settings") and hasattr(settings, "pose") and pose is None:
            # WHY still taken (deprecated): robot_msgs 0.34 deprecates CameraCommand; twins outside this repo send it.
            warnings.warn("camera_model's command is two ports, command(settings, pose); a CameraCommand bundle is "
                          "deprecated (robot_models 0.9.0, docs/peps/0013)", DeprecationWarning, stacklevel=2)
            settings, pose = settings.settings, settings.pose
        if not isinstance(settings, CameraSettings):
            raise ValueError(f"{self.name!r} takes CameraSettings (and a Pose or None), got {type(settings).__name__}")
        if pose is not None and not isinstance(pose, Pose):
            raise ValueError(f"{self.name!r} takes a robot_msgs Pose or None as its pose, got {type(pose).__name__}")
        frame_rate = settings.frame_rate or self.frame_rate_hz
        if self._frame is not None:
            self._stamp += 1.0 / frame_rate
        self._exposure, self._pose = settings, pose
        self._frame = self._render()

    def _settings(self) -> CameraInfo:
        return self._info

    def _apply(self, changes: dict[str, Any]) -> None:
        info = CameraInfo(**changes, header=self._info.header)
        _plumb_bob(info)
        self.model = PinholeCameraModel.from_camera_info(info, exposure_response=self.model.exposure_response)
        self._info = info
        self._frame = None

    def _reset(self) -> None:
        self.model, self._info = self._built_model, self._built_info
        self._exposure, self._pose = CameraSettings(), None
        self._frame = None

    def _check_comms(self) -> dict[str, Any]:
        values = super()._check_comms()
        return {**values, "width": self._info.width, "height": self._info.height}


def camera_model_part(model: PinholeCameraModel, scene: Scene, *, name: str = "camera",
                      frame_rate_hz: float = DEFAULT_FRAME_RATE_HZ) -> CameraModelBehindContract:
    """`model` looking at `scene` behind CAMERA_MODEL, named `name`; a command names its frame rate in
    `settings.frame_rate`, else `frame_rate_hz`."""
    return CameraModelBehindContract(model, scene, name=name, frame_rate_hz=frame_rate_hz)


__all__ = ["CAMERA_MODEL", "DEFAULT_FRAME_RATE_HZ", "CameraModelBehindContract", "CameraModelPart", "UTILITIES",
           "camera_model_part"]
