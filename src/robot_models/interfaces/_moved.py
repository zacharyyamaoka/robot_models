"""Deprecated aliases for the part OUTSIDES that moved to robot_drivers (docs/peps/0014-the-outside-moved-to-robot-drivers.md).

`robot_models.interfaces.servo` (and every other moved module) is the very module object `robot_drivers.servo`, so a
monkeypatch or an `isinstance` through the old path still hits the real thing; `robot_models.interfaces.SERVO` (and every
other moved name) is read from `robot_drivers` on first use.

WHY lazy, and WHY robot_models does not depend on robot_drivers (Zach, 2026-12-10: "we use the types from robot models"):
robot_drivers imports robot_models, so robot_models importing robot_drivers at import time would be a cycle. Nothing here
runs until an old name is used, and robot_models itself never uses one. Remove this module and the alias files once no
importer uses the old paths (robot_models PEP 0014, "Left").
"""

from __future__ import annotations

import importlib
import sys
import warnings
from types import ModuleType

# WHY spelled out, not read from robot_drivers: robot_models must not import robot_drivers to know what moved.
MOVED_MODULES = frozenset({
    "adapters", "by_type", "camera", "can_bus", "compute", "computer_parts", "conformance", "conveyor", "driver_rulers",
    "driver_spec", "encoder", "generic", "generic_spec", "gripper", "ideal", "page", "pages", "replay", "servo",
    "triggered_camera",
})
# WHY no *Settings names (2026-12-11): robot_drivers dropped them for *Config (robot_msgs 0.38); a forwarded old name
# would only fail one step later with a less clear error.
MOVED_NAMES = frozenset({
    "CAMERA_FRAMES", "CAMERA_HYPERSPECTRAL", "CAMERA_RGB", "CAMERA_RGBD", "CONTRACTS", "CONVEYOR", "Camera", "Conveyor",
    "ENCODER", "Encoder", "GRIPPER", "Gripper", "HardwareInterfaceCamera", "HardwareInterfaceServo",
    "HyperspectralCamera", "IdealCamera", "IdealConveyor", "IdealEncoder", "IdealGripper", "IdealServo", "RgbCamera",
    "RgbdCamera", "RgbdFrame", "SERVO", "Servo", "ServoConveyor", "ServoEncoder", "ServoGripper", "SpectralFrame",
    "TaggedFrame", "TriggeredCamera", "CAN_BUS", "COMPUTE", "Computer", "ComputerState", "IdealComputer",
    "COMPUTER_PARTS", "CPU", "MEMORY", "GPU", "FAN", "DISK", "NETWORK_INTERFACE", "IdealCpu", "IdealMemory", "IdealGpu",
    "IdealFan", "IdealDisk", "IdealNetworkInterface", "GenericCamera", "GenericServo",
})
INSTALL = "install robot-drivers (/home/bam/robot_drivers) beside robot-models-lib"


def _warn(old: str, new: str) -> None:
    warnings.warn(f"{old} moved to {new} (robot_models 0.10.0, docs/peps/0014); import it from there",
                  DeprecationWarning, stacklevel=4)


def _import_drivers(module: str, old: str) -> ModuleType:
    try:
        return importlib.import_module(module)
    except ModuleNotFoundError as error:
        if error.name not in ("robot_drivers", module):
            raise
        raise ImportError(f"{old} moved to {module} (robot_models docs/peps/0014): {INSTALL}") from error


def alias_module(name: str) -> None:
    """Make the module being imported as `name` (robot_models.interfaces.<m>) be robot_drivers.<m> itself."""
    new = "robot_drivers." + name.rsplit(".", 1)[1]
    _warn(name, new)
    sys.modules[name] = _import_drivers(new, name)


def moved_attribute(package: str, name: str):
    """`robot_models.interfaces.<name>` for a name that moved: a moved module, or a name robot_drivers exports."""
    if name in MOVED_MODULES:
        return importlib.import_module(f"{package}.{name}")
    if name in MOVED_NAMES:
        _warn(f"{package}.{name}", f"robot_drivers.{name}")
        return getattr(_import_drivers("robot_drivers", f"{package}.{name}"), name)
    raise AttributeError(f"module {package!r} has no attribute {name!r}")
