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
| compute | ComputerState (cpu, memory, gpus, fans, disks, networks, clock, usb_buses) | none | ComputerSettings | check_comms, reset |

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
from robot_models.interfaces.compute import COMPUTE, Computer, ComputerSettings, ComputerState
from robot_models.interfaces.conveyor import CONVEYOR, Conveyor, ConveyorSettings
from robot_models.interfaces.encoder import ENCODER, Encoder, EncoderSettings
from robot_models.interfaces.gripper import GRIPPER, Gripper, GripperSettings
from robot_models.interfaces.servo import SERVO, Servo, ServoSettings

CONTRACTS: dict[str, Contract] = {c.key: c for c in (SERVO, CAMERA_RGB, CAMERA_RGBD, CAMERA_HYPERSPECTRAL, GRIPPER, CONVEYOR, ENCODER, COMPUTE)}
"""Every part outside by key: ``servo``, ``camera/rgb``, ``camera/rgbd``, ``camera/hyperspectral``, ``gripper``,
``conveyor``, ``encoder``, ``compute``."""

# isort: split
# WHY after the contracts: the base, the ideal parts and the adapters implement them.
from robot_models.interfaces.base import ActuatorBase, PartBase
from robot_models.interfaces.ideal import IdealCamera, IdealComputer, IdealConveyor, IdealEncoder, IdealGripper, IdealServo
from robot_models.interfaces.adapters import (
    HardwareInterfaceCamera,
    HardwareInterfaceServo,
    ServoConveyor,
    ServoEncoder,
    ServoGripper,
)
from robot_models.interfaces.backlash_transmission import BacklashTransmission
from robot_models.interfaces.triggered_camera import TaggedFrame, TriggeredCamera

__all__ = [
    "ActuatorBase", "BacklashTransmission", "CAMERA_FRAMES", "CAMERA_HYPERSPECTRAL", "CAMERA_RGB", "CAMERA_RGBD", "CONTRACTS", "CONVEYOR", "Camera",
    "Contract", "Conveyor", "ConveyorSettings", "ENCODER", "Encoder", "EncoderSettings", "GRIPPER", "Gripper",
    "GripperSettings", "HardwareInterfaceCamera", "HardwareInterfaceServo", "HyperspectralCamera", "IdealCamera",
    "IdealConveyor", "IdealEncoder", "IdealGripper", "IdealServo", "PART_CALLS", "Part", "PartBase", "RgbCamera",
    "RgbdCamera", "RgbdFrame", "SERVO", "SIDE_EFFECTS", "STANDARD_TITLES", "Servo", "ServoConveyor", "ServoEncoder",
    "ServoGripper", "ServoSettings", "SpectralFrame", "TaggedFrame", "TriggeredCamera", "Utility", "UtilityResult",
    "same_value", "settings_changes", "settings_values",
    "COMPUTE", "Computer", "ComputerSettings", "ComputerState", "IdealComputer",
]
