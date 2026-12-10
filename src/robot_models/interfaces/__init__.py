"""One outside per robot part type: its streams, standard channels, settings and utilities (docs/peps/0005-part-outsides.md).

    from robot_models.interfaces import IdealCamera, IdealServo, ServoSettings
    from robot_msgs.sensor import CameraSettings

    servo = IdealServo("hinge")
    state = servo.read()                                    # ServoState
    servo.configure(ServoSettings(max_effort=2.0))          # the settings as they read back
    servo.run("identify")                                   # UtilityResult: Identify (wiggle)

    camera = IdealCamera("front", "rgbd")                   # "rgb" / "rgbd" / "hyperspectral": the same calls
    frame = camera.read()                                   # RgbdFrame (two robot_msgs Images)
    camera.configure(CameraSettings(exposure_time=0.002))   # a sensor takes settings, never a command

| type | read() | command() | settings | utilities |
|---|---|---|---|---|
| servo | ServoState | ServoCommand | ServoSettings | check_comms, reset, identify (wiggle) |
| camera | Image / RgbdFrame / SpectralFrame (+ camera_info()) | none | robot_msgs CameraSettings | check_comms, reset, identify (snapshot) |
| gripper | JointState (width m, force N) | GripperCommand | GripperSettings | check_comms, reset, identify (twitch) |
| conveyor | JointState (travel m, speed m/s) | ServoCommand (velocity m/s) | ConveyorSettings | check_comms, reset, identify (jog) |
| encoder | JointState (angle rad) | none | EncoderSettings | check_comms, reset |
| compute | ComputerState (name, board, uptime, load_average, clock, filesystems) | none | ComputerSettings | check_comms, reset |
| cpu | CpuState (model, load, frequency, temperature, cores) | none | CpuSettings | check_comms, reset |
| memory | MemoryState (total, available, used, swap) | none | MemorySettings | check_comms, reset |
| gpu | GpuState (load, memory, temperature, power, fan duty, clocks) | none | GpuSettings | check_comms, reset |
| fan | FanState (rpm, duty, alarm) | none | FanSettings | check_comms, reset |
| disk | DiskState (model, capacity, temperature, read/write rate, mountpoints) | none | DiskSettings | check_comms, reset |
| network_interface | NetworkInterfaceState (up, link speed, receive/send rate) | none | NetworkInterfaceSettings | check_comms, reset |
| can_bus | robot_msgs CanBusStatus (state, frame/error counts, bitrates, adapter) | none | robot_msgs CanBusSettings | check_comms, reset, identify (address) |

Every contract also carries its `page`, the page a viewer shows for that type, as data (`interfaces.page`).

Every part also answers `status()`, `diagnostics()`, `utilities()`, `run(name, dry_run=False)` and `close()`.

WHY (Zach, Daily Note 2026-11-29, 100% agreed): "each robot_models part type (servo, camera, gripper, belt) defines one
outside: its streams, settings and utilities. That is how all cameras look the same." And: "before we make like a
like_keras component ... we could almost just have a more pure functional robot part ... that later on you wrap inside a
component". So: pure and synchronous (no thread, asyncio, callback or buffer), robot_msgs messages only, no like_keras.
"""

from robot_models.interfaces.core import (
    PART_CALLS,
    SIDE_EFFECTS,
    STANDARD_TITLES,
    Contract,
    Part,
    Utility,
    UtilityResult,
    same_value,
    settings_changes,
    settings_values,
)

# isort: split
from robot_models.interfaces.camera import (
    CAMERA_FRAMES,
    CAMERA_HYPERSPECTRAL,
    CAMERA_RGB,
    CAMERA_RGBD,
    Camera,
    HyperspectralCamera,
    RgbCamera,
    RgbdCamera,
    RgbdFrame,
    SpectralFrame,
)
from robot_models.interfaces.can_bus import CAN_BUS
from robot_models.interfaces.compute import COMPUTE, Computer, ComputerSettings, ComputerState, ReaderSettings
from robot_models.interfaces.computer_parts import COMPUTER_PARTS, CPU, DISK, FAN, GPU, MEMORY, NETWORK_INTERFACE
from robot_models.interfaces.conveyor import CONVEYOR, Conveyor, ConveyorSettings
from robot_models.interfaces.encoder import ENCODER, Encoder, EncoderSettings
from robot_models.interfaces.gripper import GRIPPER, Gripper, GripperSettings
from robot_models.interfaces.servo import SERVO, Servo, ServoSettings

CONTRACTS: dict[str, Contract] = {c.key: c for c in (SERVO, CAMERA_RGB, CAMERA_RGBD, CAMERA_HYPERSPECTRAL, GRIPPER, CONVEYOR, ENCODER, COMPUTE, CPU, MEMORY, GPU, FAN, DISK, NETWORK_INTERFACE, CAN_BUS)}
"""Every part outside by key: ``servo``, ``camera/rgb``, ``camera/rgbd``, ``camera/hyperspectral``, ``gripper``,
``conveyor``, ``encoder``, ``compute`` and the computer's own parts ``cpu``, ``memory``, ``gpu``, ``fan``, ``disk``,
``network_interface``; ``can_bus``, a CAN adapter's bus."""

# isort: split
# WHY after the contracts: the base, the ideal parts and the adapters implement them.
from robot_models.interfaces.base import ActuatorBase, PartBase
# WHY the generic driver before the ideal parts: they are it, over the M0 models (docs/peps/0012)
from robot_models.interfaces.generic import GenericCamera, GenericServo
from robot_models.interfaces.ideal import (
    IdealCamera,
    IdealComputer,
    IdealConveyor,
    IdealCpu,
    IdealDisk,
    IdealEncoder,
    IdealFan,
    IdealGpu,
    IdealGripper,
    IdealMemory,
    IdealNetworkInterface,
    IdealServo,
)
from robot_models.interfaces.adapters import (
    HardwareInterfaceCamera,
    HardwareInterfaceServo,
    ServoConveyor,
    ServoEncoder,
    ServoGripper,
)
from robot_models.interfaces.backlash_transmission import BacklashTransmission
from robot_models.interfaces.triggered_camera import TaggedFrame, TriggeredCamera

# isort: split
# WHY apart from CONTRACTS (docs/peps/0011): these are the INNER seams, twin -> physics model, not part outsides.
from robot_models.interfaces.camera_model import CAMERA_MODEL, camera_model_part
from robot_models.interfaces.joint_model import JOINT_MODEL, JointPhysics, joint_model_part

INNER_CONTRACTS: dict[str, Contract] = {c.key: c for c in (JOINT_MODEL, CAMERA_MODEL)}
"""The inner seams by key: ``joint_model`` (JointCommand effort in, JointState out, JointPhysics settings) and
``camera_model`` (CameraSettings + Pose in, RgbdFrame out, CameraInfo optics). A driver's firmware twin pushes on a model
through one of these; both are derived from typed function signatures (``interfaces.signatures``, docs/peps/0013)."""


def __getattr__(name: str):
    # WHY a deprecated alias (PEP 0013 step 2): the joint's physics settings moved to robot_msgs as JointPhysics.
    if name == "JointModelSettings":
        import warnings  # noqa: PLC0415

        warnings.warn("robot_models JointModelSettings is deprecated (0.9.0): use robot_msgs.control.JointPhysics "
                      "(same fields, same None rule; docs/peps/0013)", DeprecationWarning, stacklevel=2)
        return JointPhysics
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

__all__ = [
    "ActuatorBase", "BacklashTransmission", "CAMERA_FRAMES", "CAMERA_HYPERSPECTRAL", "CAMERA_RGB", "CAMERA_RGBD", "CONTRACTS", "CONVEYOR", "Camera",
    "Contract", "Conveyor", "ConveyorSettings", "ENCODER", "Encoder", "EncoderSettings", "GRIPPER", "Gripper",
    "GripperSettings", "HardwareInterfaceCamera", "HardwareInterfaceServo", "HyperspectralCamera", "IdealCamera",
    "IdealConveyor", "IdealEncoder", "IdealGripper", "IdealServo", "PART_CALLS", "Part", "PartBase", "RgbCamera",
    "RgbdCamera", "RgbdFrame", "SERVO", "SIDE_EFFECTS", "STANDARD_TITLES", "Servo", "ServoConveyor", "ServoEncoder",
    "ServoGripper", "ServoSettings", "SpectralFrame", "TaggedFrame", "TriggeredCamera", "Utility", "UtilityResult",
    "same_value", "settings_changes", "settings_values",
    "CAN_BUS",
    "COMPUTE", "Computer", "ComputerSettings", "ComputerState", "IdealComputer", "ReaderSettings",
    "COMPUTER_PARTS", "CPU", "MEMORY", "GPU", "FAN", "DISK", "NETWORK_INTERFACE",
    "IdealCpu", "IdealMemory", "IdealGpu", "IdealFan", "IdealDisk", "IdealNetworkInterface",
    "GenericCamera", "GenericServo",
    "CAMERA_MODEL", "INNER_CONTRACTS", "JOINT_MODEL", "JointPhysics", "camera_model_part", "joint_model_part",
]
