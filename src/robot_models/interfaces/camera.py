"""The camera's outside, one for every camera: rgb, rgbd and hyperspectral differ only in the frame `read()` returns.

    from robot_models.interfaces import IdealCamera
    from robot_msgs.sensor import CameraSettings
    camera = IdealCamera("front", "rgb")       # or "rgbd", "hyperspectral": the same calls
    camera.read()                              # Image | RgbdFrame | SpectralFrame
    camera.camera_info()                       # robot_msgs CameraInfo
    camera.configure(CameraSettings(exposure_time=0.004))
    camera.run("identify")                     # Identify (snapshot)

WHY one outside (Zach, Daily Note 2026-11-29: "all cameras should look the same from the outside"; a sensor has no
command(), "but it doesn't mean you don't write config information and other things to it"): the settings are robot_msgs'
`CameraSettings` (exposure_time s, gain dB, white_balance K, ...), the same dataclass on every camera; a vendor knob is
an extra setting, never a new call. A simulated camera advances one frame per `read()`.

`RgbdFrame` and `SpectralFrame` are the two frames robot_msgs has no message for yet. WHY here and not invented per
driver: they are made of robot_msgs parts (two `Image`s; a cube with its `Header`) and are proposed for robot_msgs.sensor
(docs/peps/0005-part-outsides.md, stock change); until then they live here, frozen like a robot_msgs message.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol, TypeVar, runtime_checkable

import numpy as np
from robot_msgs.sensor import CameraInfo, CameraSettings, Image
from robot_msgs.std import Header

from robot_models.interfaces.core import Contract, Part, Utility
from robot_models.interfaces.pages import CAMERA_HYPERSPECTRAL_PAGE, CAMERA_RGB_PAGE, CAMERA_RGBD_PAGE


@dataclass(frozen=True, eq=False, kw_only=True)
class RgbdFrame:
    """A colour image and the depth image registered to it, taken together. `depth` is 16UC1 (mm) or 32FC1 (m), as ROS."""

    color: Image
    depth: Image
    header: Header = field(default_factory=Header)

    def __post_init__(self) -> None:
        for name in ("color", "depth"):
            if not isinstance(getattr(self, name), Image):
                raise TypeError(f"RgbdFrame.{name} must be a robot_msgs Image, got {type(getattr(self, name)).__name__}")


@dataclass(frozen=True, eq=False, kw_only=True)
class SpectralFrame:
    """A spectral cube: `data` is (lines, pixels, bands), `wavelengths` the band centres in m (SI), increasing.

    A line-scan (pushbroom) camera's read is `lines` lines of `pixels` across the belt; a snapshot imager's is its rows.
    """

    data: np.ndarray
    wavelengths: np.ndarray
    header: Header = field(default_factory=Header)

    def __post_init__(self) -> None:
        data = np.array(self.data, copy=True)
        wavelengths = np.array(self.wavelengths, dtype=float, copy=True)
        if data.ndim != 3:
            raise ValueError(f"SpectralFrame.data must be (lines, pixels, bands), got shape {data.shape}")
        if wavelengths.ndim != 1 or len(wavelengths) != data.shape[2]:
            raise ValueError(f"SpectralFrame.wavelengths must name each of {data.shape[2]} bands, got {wavelengths.shape}")
        if not (np.all(np.isfinite(wavelengths)) and np.all(wavelengths > 0) and np.all(np.diff(wavelengths) > 0)):
            raise ValueError("SpectralFrame.wavelengths must be finite, positive and increasing (m)")
        data.setflags(write=False)
        wavelengths.setflags(write=False)
        object.__setattr__(self, "data", data)
        object.__setattr__(self, "wavelengths", wavelengths)

    @property
    def bands(self) -> int:
        return int(self.data.shape[2])


Frame = TypeVar("Frame", Image, RgbdFrame, SpectralFrame, covariant=True)
CAMERA_FRAMES: dict[str, type] = {"rgb": Image, "rgbd": RgbdFrame, "hyperspectral": SpectralFrame}
"""Camera kind -> the frame its `read()` returns. The only thing that differs between cameras."""


@runtime_checkable
class Camera(Part, Protocol[Frame]):
    kind: str  # "rgb" | "rgbd" | "hyperspectral"

    def read(self) -> Frame: ...

    def camera_info(self) -> CameraInfo: ...

    def settings(self) -> CameraSettings: ...

    def configure(self, changes: CameraSettings) -> CameraSettings: ...


CHECK_COMMS = Utility("check_comms", "Check communication", "take one frame and report its size and how fast it came",
                      "query")
RESET = Utility("reset", "Reset…", "restart the camera: the stream drops and comes back at the stored settings", "interrupts")
IDENTIFY = Utility("identify", "Identify (snapshot)", "take one frame and report what it shows", "interrupts")
UTILITIES = (CHECK_COMMS, RESET, IDENTIFY)

_STANDARD = ("check_comms", "reset", "identify")
CAMERA_RGB = Contract("camera", Camera, CameraSettings, Image, None, _STANDARD, kind="rgb", page=CAMERA_RGB_PAGE)
CAMERA_RGBD = Contract("camera", Camera, CameraSettings, RgbdFrame, None, _STANDARD, kind="rgbd", page=CAMERA_RGBD_PAGE)
CAMERA_HYPERSPECTRAL = Contract("camera", Camera, CameraSettings, SpectralFrame, None, _STANDARD, kind="hyperspectral",
                                page=CAMERA_HYPERSPECTRAL_PAGE)

RgbCamera = Camera[Image]
RgbdCamera = Camera[RgbdFrame]
HyperspectralCamera = Camera[SpectralFrame]

__all__ = [
    "CAMERA_FRAMES", "CAMERA_HYPERSPECTRAL", "CAMERA_RGB", "CAMERA_RGBD", "Camera", "HyperspectralCamera", "RgbCamera",
    "RgbdCamera", "RgbdFrame", "SpectralFrame", "UTILITIES",
]
