"""The M0 (ideal) implementation of every part outside: pure numpy, no device, no simulator.

    from robot_models.interfaces import IdealCamera, IdealServo
    servo = IdealServo("hinge")               # rate-limited perfect tracking
    camera = IdealCamera("front", "rgbd")     # a deterministic test pattern and a flat depth plane

What they are for: the reference every conformance row is read against, a stand-in part for a wrapper (a like_keras
component lane) or a skill test, and proof that each contract can be met in a few dozen lines. They are each type's
ladder rung M0 (ideal) with time added: an actuator advances one `period_s` per `command()`, a sensor per `read()`.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from typing import Any

import numpy as np
from robot_msgs.control import GripperCommand, ServoCommand, ServoState
from robot_msgs.sensor import CameraInfo, CameraSettings, Image, JointState
from robot_msgs.std import Header

from robot_models.interfaces import camera as _camera
from robot_models.interfaces import compute as _compute
from robot_models.interfaces import conveyor as _conveyor
from robot_models.interfaces import encoder as _encoder
from robot_models.interfaces import gripper as _gripper
from robot_models.interfaces import servo as _servo
from robot_models.interfaces.base import ActuatorBase, PartBase, wiggle
from robot_models.interfaces.camera import CAMERA_FRAMES, RgbdFrame, SpectralFrame
from robot_models.interfaces.compute import ClockState, ComputerSettings, ComputerState, ReaderSettings
from robot_models.interfaces.computer_parts import (
    CpuSettings,
    CpuState,
    DiskSettings,
    DiskState,
    FanSettings,
    FanState,
    GpuSettings,
    GpuState,
    MemorySettings,
    MemoryState,
    NetworkInterfaceSettings,
    NetworkInterfaceState,
)
from robot_models.interfaces.conveyor import ConveyorSettings
from robot_models.interfaces.encoder import EncoderSettings
from robot_models.interfaces.gripper import GripperSettings
from robot_models.interfaces.servo import ServoSettings
from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel


def _within(owner: str, name: str, value: float, high: float) -> None:
    if value > high:
        raise ValueError(f"{owner}: {name}={value} is above its limit {high}")


def _mode(command: ServoCommand) -> str:
    return command.mode[0] if command.mode is not None else "position"


def _first(values: Any, default: float = math.nan) -> float:
    return default if values is None else float(np.asarray(values, dtype=float)[0])


class IdealServo(ActuatorBase):
    """Perfect tracking at most `max_velocity` per period; no load, so effort reads 0. `max_effort` is kept (an ideal
    servo never needs it) and capped at `effort_limit`; it has no watchdog."""

    settings_type = ServoSettings
    command_type = ServoCommand
    UTILITIES = _servo.UTILITIES

    def __init__(self, name: str, *, initial_rad: float = 0.0, period_s: float = 0.01, max_effort: float = 4.0,
                 max_velocity: float = 2.0, effort_limit: float = 10.0) -> None:
        super().__init__(name)
        self.period_s, self.effort_limit = float(period_s), float(effort_limit)
        self._q0 = self._q = float(initial_rad)
        self._qd = self._t = 0.0
        self._stored = {"max_effort": float(max_effort), "max_velocity": float(max_velocity)}
        self._live = dict(self._stored)

    def _read(self) -> ServoState:
        return ServoState(name=(self.name,), position=np.array([self._q]), velocity=np.array([self._qd]),
                          effort=np.zeros(1), header=Header(stamp=self._t))

    def _command(self, command: ServoCommand) -> None:
        limit = self._live["max_velocity"] * self.period_s
        target = _first(command.position)
        if _mode(command) != "position":
            step = 0.0
        elif math.isfinite(target):
            step = float(np.clip(target - self._q, -limit, limit))
        else:
            step = float(np.clip(_first(command.velocity, 0.0) * self.period_s, -limit, limit))
        self._q += step
        self._qd = step / self.period_s
        self._t += self.period_s

    def _settings(self) -> ServoSettings:
        return ServoSettings(**self._live)

    def _apply(self, changes: dict[str, Any]) -> None:
        if "max_effort" in changes:
            _within(self.name, "max_effort", changes["max_effort"], self.effort_limit)
        self._live.update(changes)

    def _reset(self) -> None:
        self._q, self._qd, self._t = self._q0, 0.0, 0.0
        self._live = dict(self._stored)

    def _identify(self) -> dict[str, Any]:
        return wiggle(self, amplitude_rad=math.radians(5.0), cycles=3, hz=1.0, period_s=self.period_s)


class IdealCamera(PartBase):
    """A pinhole camera of any `kind` ("rgb", "rgbd", "hyperspectral") looking at a fixed test pattern: brightness scales
    with exposure_time x 10^(gain/20); depth is a flat plane at `depth_m`; a hyperspectral cube has `bands` bands."""

    settings_type = CameraSettings
    UTILITIES = _camera.UTILITIES

    def __init__(self, name: str, kind: str, *, width: int = 64, height: int = 48, bands: int = 8,
                 frame_rate: float = 30.0, exposure_time: float = 0.004, gain: float = 0.0, depth_m: float = 0.5,
                 max_exposure_time: float = 0.1, max_gain: float = 24.0) -> None:
        super().__init__(name)
        if kind not in CAMERA_FRAMES:
            raise ValueError(f"camera kind {kind!r} is not one of {sorted(CAMERA_FRAMES)}")
        self.kind, self.width, self.height, self.bands = kind, int(width), int(height), int(bands)
        self.period_s, self.depth_m = 1.0 / float(frame_rate), float(depth_m)
        self._limits = {"exposure_time": float(max_exposure_time), "gain": float(max_gain)}
        self._stored = {"exposure_time": float(exposure_time), "gain": float(gain)}
        self._live = dict(self._stored)
        self._frames = 0
        # WHY the camera model + scene (docs/peps/0008): the ideal camera is the pinhole model rendering the test card,
        # the same physics a camera's firmware twin renders through; this part only adds time and the colour mapping.
        self.model = PinholeCameraModel.ideal(self.width, self.height)
        self.scene = IdealScene(depth_m=self.depth_m)

    def _read(self) -> Any:
        self._frames += 1
        header = Header(stamp=self._frames * self.period_s, frame_id=f"{self.name}_optical")
        rendered = self.model.render(self.scene, CameraSettings(**self._live))
        level = rendered.pixels[..., 0]
        if self.kind == "hyperspectral":
            response = np.linspace(0.5, 1.0, self.bands)
            cube = np.round(level[..., None] * response * 4095).astype(np.uint16)
            return SpectralFrame(data=cube, wavelengths=np.linspace(400e-9, 1000e-9, self.bands), header=header)
        rgb = np.round(np.stack([level, level[::-1], 1.0 - level], axis=-1) * 255).astype(np.uint8)
        color = Image(data=rgb, encoding="rgb8", header=header)
        if self.kind == "rgb":
            return color
        depth = Image(data=rendered.depth_m.astype(np.float32), encoding="32FC1", header=header)
        return RgbdFrame(color=color, depth=depth, header=header)

    def camera_info(self) -> CameraInfo:
        return self.model.camera_info(f"{self.name}_optical")  # fx = fy = width: ~53 deg horizontal field of view

    def _settings(self) -> CameraSettings:
        return CameraSettings(**self._live, frame_rate=1.0 / self.period_s)

    def _apply(self, changes: dict[str, Any]) -> None:
        if "frame_rate" in changes:
            raise ValueError(f"{self.name!r}: frame_rate is fixed at {1.0 / self.period_s:g} Hz")
        for key, value in changes.items():
            _within(self.name, key, value, self._limits[key])
        if "gain" in changes and changes["gain"] < 0:
            raise ValueError(f"{self.name!r}: gain {changes['gain']} dB is below 0")
        self._live.update(changes)

    def _reset(self) -> None:
        self._live = dict(self._stored)

    def _identify(self) -> dict[str, Any]:
        frame = self.read()
        return {"kind": self.kind, "stamp": float(frame.header.stamp), "width": self.width, "height": self.height}


class IdealGripper(ActuatorBase):
    """Parallel jaws from `open_width` (m) shut to 0 at `speed`; an item of `item_width` stops them there and the grip
    force is then the smaller of the command's and the setting's max_effort (N)."""

    settings_type = GripperSettings
    command_type = GripperCommand
    UTILITIES = _gripper.UTILITIES

    def __init__(self, name: str, *, open_width: float = 0.08, item_width: float | None = None, period_s: float = 0.01,
                 speed: float = 0.05, max_effort: float = 40.0, limit_n: float = 100.0) -> None:
        super().__init__(name)
        self.open_width, self.item_width, self.period_s, self.limit_n = float(open_width), item_width, float(period_s), limit_n
        self._width, self._force, self._t = self.open_width, 0.0, 0.0
        self._stored = {"max_effort": float(max_effort), "speed": float(speed)}
        self._live = dict(self._stored)

    def _read(self) -> JointState:
        return JointState(name=(self.name,), position=np.array([self._width]), velocity=np.zeros(1),
                          effort=np.array([self._force]), header=Header(stamp=self._t))

    def _command(self, command: GripperCommand) -> None:
        target = min(max(command.width, 0.0), self.open_width)
        floor = self.item_width if self.item_width is not None and target < self.item_width else target
        step = self._live["speed"] * self.period_s
        self._width = float(np.clip(floor, self._width - step, self._width + step))
        squeezing = self.item_width is not None and target < self.item_width and self._width <= self.item_width
        self._force = min(command.max_effort, self._live["max_effort"]) if squeezing else 0.0
        self._t += self.period_s

    def _settings(self) -> GripperSettings:
        return GripperSettings(**self._live)

    def _apply(self, changes: dict[str, Any]) -> None:
        if "max_effort" in changes:
            _within(self.name, "max_effort", changes["max_effort"], self.limit_n)
        self._live.update(changes)

    def _reset(self) -> None:
        self._width, self._force, self._t = self.open_width, 0.0, 0.0
        self._live = dict(self._stored)

    def _identify(self) -> dict[str, Any]:
        start = self._width
        twitch = max(0.0, start - 0.005) if start >= 0.005 else start + 0.005
        for target in (twitch, start):
            for _ in range(int(round(0.5 / self.period_s))):
                self.command(GripperCommand(width=target, max_effort=1.0))
        return {"start_m": start, "twitch_m": twitch, "end_m": self._width}


class IdealConveyor(ActuatorBase):
    """A belt whose speed follows the command at `acceleration`, never above `max_speed` (m/s); travel integrates."""

    settings_type = ConveyorSettings
    command_type = ServoCommand
    UTILITIES = _conveyor.UTILITIES

    def __init__(self, name: str, *, period_s: float = 0.01, max_speed: float = 0.5, acceleration: float = 1.0,
                 speed_limit: float = 2.0) -> None:
        super().__init__(name)
        self.period_s, self.speed_limit = float(period_s), float(speed_limit)
        self._x = self._v = self._t = 0.0
        self._stored = {"max_speed": float(max_speed), "acceleration": float(acceleration)}
        self._live = dict(self._stored)

    def _read(self) -> JointState:
        return JointState(name=(self.name,), position=np.array([self._x]), velocity=np.array([self._v]),
                          header=Header(stamp=self._t))

    def _command(self, command: ServoCommand) -> None:
        cap = self._live["max_speed"]
        goal = 0.0 if _mode(command) != "position" else float(np.clip(_first(command.velocity, 0.0), -cap, cap))
        dv = self._live["acceleration"] * self.period_s
        self._v = float(np.clip(goal, self._v - dv, self._v + dv))
        self._x += self._v * self.period_s
        self._t += self.period_s

    def _settings(self) -> ConveyorSettings:
        return ConveyorSettings(**self._live)

    def _apply(self, changes: dict[str, Any]) -> None:
        if "max_speed" in changes:
            _within(self.name, "max_speed", changes["max_speed"], self.speed_limit)
        self._live.update(changes)

    def _reset(self) -> None:
        self._v = 0.0
        self._live = dict(self._stored)

    def _identify(self) -> dict[str, Any]:
        start = self._x
        jog = ServoCommand(name=(self.name,), position=np.array([math.nan]), velocity=np.array([0.02]))
        for _ in range(int(round(1.0 / self.period_s))):
            self.command(jog)
        stop = ServoCommand(name=(self.name,), position=np.array([math.nan]), mode=("stop",))
        for _ in range(int(round(0.5 / self.period_s))):
            self.command(stop)
        return {"travel_m": round(self._x - start, 6)}


class IdealEncoder(PartBase):
    """A shaft at `angle_rad` (a constant, or a function of time s), quantised to `counts_per_rev`; the reading is the
    quantised angle minus zero_offset, its velocity a first-order low-pass at filter_bandwidth."""

    settings_type = EncoderSettings
    UTILITIES = _encoder.UTILITIES

    def __init__(self, name: str, *, angle_rad: float | Callable[[float], float] = 0.3, counts_per_rev: int = 2**14,
                 period_s: float = 0.001, zero_offset: float = 0.0, filter_bandwidth: float = 100.0) -> None:
        super().__init__(name)
        self._angle = angle_rad if callable(angle_rad) else (lambda _t, a=float(angle_rad): a)
        self.counts_per_rev, self.period_s = int(counts_per_rev), float(period_s)
        self._stored = {"zero_offset": float(zero_offset), "filter_bandwidth": float(filter_bandwidth)}
        self._apply_stored()

    def _apply_stored(self) -> None:
        self._live = dict(self._stored)
        self._t, self._last, self._velocity = 0.0, None, 0.0

    @property
    def _zero_offset(self) -> float:
        return self._live["zero_offset"]

    def _read(self) -> JointState:
        self._t += self.period_s
        count = round(self._angle(self._t) / (2 * math.pi) * self.counts_per_rev)
        angle = count * 2 * math.pi / self.counts_per_rev
        if self._last is not None:
            alpha = 1.0 - math.exp(-2 * math.pi * self._live["filter_bandwidth"] * self.period_s)
            self._velocity += alpha * ((angle - self._last) / self.period_s - self._velocity)
        self._last = angle
        return JointState(name=(self.name,), position=np.array([angle - self._zero_offset]),
                          velocity=np.array([self._velocity]), header=Header(stamp=self._t))

    def _settings(self) -> EncoderSettings:
        return EncoderSettings(**self._live)

    def _apply(self, changes: dict[str, Any]) -> None:
        if "filter_bandwidth" in changes:
            _within(self.name, "filter_bandwidth", changes["filter_bandwidth"], 0.5 / self.period_s)  # Nyquist
        self._live.update(changes)

    def _reset(self) -> None:
        self._apply_stored()


GIB = 2**30


class _IdealReader(PartBase):
    """What every ideal computer part shares: the reader's `sample_period` (up to `max_sample_period`, s), a read count and
    a clock that advances one period per `read()`. No psutil, no sysfs."""

    settings_type: type[ReaderSettings] = ReaderSettings  # each ideal part sets its contract's subclass
    UTILITIES = _compute.UTILITIES

    def __init__(self, name: str, *, sample_period: float = 1.0, max_sample_period: float = 10.0) -> None:
        super().__init__(name)
        self.max_sample_period = float(max_sample_period)
        self._stored = {"sample_period": float(sample_period)}
        self._live = dict(self._stored)
        self._reads = 0

    def _tick(self) -> tuple[bool, float, Header]:
        """(first read, time since the first read, this read's header)."""
        first = self._reads == 0
        self._reads += 1
        period = self._live["sample_period"]
        return first, self._reads * period, Header(stamp=self._reads * period)

    def _settings(self) -> ReaderSettings:
        return self.settings_type(**self._live)

    def _apply(self, changes: dict[str, Any]) -> None:
        if "sample_period" in changes:
            _within(self.name, "sample_period", changes["sample_period"], self.max_sample_period)
        self._live.update(changes)

    def _reset(self) -> None:
        self._live = dict(self._stored)


class IdealComputer(_IdealReader):
    """A made-up machine: its host name, board, uptime (from 1 h), a fixed load average, a synced clock and one
    filesystem. The reference the COMPUTE conformance rows are read against and a stand-in for viewer and recorder tests;
    its parts are `IdealCpu`, `IdealMemory`, `IdealGpu`, `IdealFan`, `IdealDisk`, `IdealNetworkInterface`."""

    settings_type = ComputerSettings

    def _read(self) -> ComputerState:
        _first, elapsed, header = self._tick()
        return ComputerState(name=self.name, board="Ideal Board", uptime=3600.0 + elapsed, load_average=np.array([1.0, 0.8, 0.6]),
                             clock=ClockState(source="chrony", synced=True, offset=2e-6, server="ideal.pool"),
                             filesystems=("/",), filesystem_total=np.array([1000.0 * GIB]),
                             filesystem_used=np.array([400.0 * GIB]), filesystem_free=np.array([600.0 * GIB]), header=header)


class IdealCpu(_IdealReader):
    """A made-up processor with `cores` logical cores, each loaded by a slow wave (one step per `read()`)."""

    settings_type = CpuSettings

    def __init__(self, name: str = "Ideal CPU", *, cores: int = 4, **reader: Any) -> None:
        super().__init__(name, **reader)
        self.cores = int(cores)

    def _read(self) -> CpuState:
        _first, elapsed, header = self._tick()
        load = 30.0 + 20.0 * np.sin(elapsed / 10.0 + np.arange(self.cores))
        return CpuState(model=self.name, load=load, frequency=np.full(self.cores, 4.7e9), temperature=45.0 + 0.2 * float(load.mean()),
                        logical_cores=self.cores, physical_cores=max(1, self.cores // 2), header=header)


class IdealMemory(_IdealReader):
    """A made-up 64 GiB of RAM, 24 GiB of it used, and 8 GiB of swap."""

    settings_type = MemorySettings

    def __init__(self, name: str = "memory", **reader: Any) -> None:
        super().__init__(name, **reader)

    def _read(self) -> MemoryState:
        _first, _elapsed, header = self._tick()
        return MemoryState(total=64 * GIB, available=40 * GIB, used=24 * GIB, swap_total=8 * GIB, swap_used=0, header=header)


class IdealGpu(_IdealReader):
    """A made-up 16 GiB graphics card at 10 % load."""

    settings_type = GpuSettings

    def __init__(self, name: str = "Ideal GPU", **reader: Any) -> None:
        super().__init__(name, **reader)

    def _read(self) -> GpuState:
        _first, _elapsed, header = self._tick()
        return GpuState(name=self.name, index=0, uuid="GPU-00000000", bus_id="00000000:01:00.0", load=10.0, memory_used=2 * GIB,
                        memory_total=16 * GIB, temperature=40.0, power=30.0, power_limit=320.0, fan_duty=np.array([30.0, 30.0]),
                        clock=2.6e9, memory_clock=11.2e9, header=header)


class IdealFan(_IdealReader):
    """A made-up fan at `rpm` and 40 % drive, its alarm clear."""

    settings_type = FanSettings

    def __init__(self, name: str = "CPU fan", *, rpm: float = 1200.0, **reader: Any) -> None:
        super().__init__(name, **reader)
        self.rpm = float(rpm)

    def _read(self) -> FanState:
        _first, _elapsed, header = self._tick()
        return FanState(name=self.name, rpm=self.rpm, duty=40.0, alarm=False, header=header)


class IdealDisk(_IdealReader):
    """A made-up 1 TB drive holding "/". WHY None rates on the first read: a rate needs two samples (the contract's rule)."""

    settings_type = DiskSettings

    def __init__(self, name: str = "ideal0", **reader: Any) -> None:
        super().__init__(name, **reader)

    def _read(self) -> DiskState:
        first, _elapsed, header = self._tick()
        return DiskState(name=self.name, model="Ideal SSD", serial="IDEAL0001", capacity=1000 * 10**9, temperature=38.0,
                         read_rate=None if first else 1e6, write_rate=None if first else 2e6, mountpoints=("/",), header=header)


class IdealNetworkInterface(_IdealReader):
    """A made-up 1 Gbit/s interface, up."""

    settings_type = NetworkInterfaceSettings

    def __init__(self, name: str = "eth0", **reader: Any) -> None:
        super().__init__(name, **reader)

    def _read(self) -> NetworkInterfaceState:
        first, _elapsed, header = self._tick()
        return NetworkInterfaceState(name=self.name, up=True, link_speed=1e9, receive_rate=None if first else 1e5,
                                     send_rate=None if first else 5e4, header=header)


__all__ = [
    "IdealCamera", "IdealComputer", "IdealConveyor", "IdealCpu", "IdealDisk", "IdealEncoder", "IdealFan", "IdealGpu", "IdealGripper",
    "IdealMemory", "IdealNetworkInterface", "IdealServo",
]
