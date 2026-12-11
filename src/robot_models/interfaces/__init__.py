"""The INSIDE seam vocabulary of a robot part (docs/peps/0014-the-outside-moved-to-robot-drivers.md).

    from robot_msgs.control import JointCommand
    from robot_models.interfaces import JOINT_MODEL, joint_model_part
    from robot_models.joint_model import RigidJointModel

    part = joint_model_part(RigidJointModel(), name="hinge", period_s=0.001)
    part.command(JointCommand(joint="hinge", mode="effort", feedforward_effort=0.3))  # one period later
    state = part.read()                                       # robot_msgs JointState
    print(JOINT_MODEL.key, state.position)

Here: the shared contract vocabulary every part speaks (`core`: Contract, Part, Utility, UtilityResult, ...), the part
bookkeeping (`base`: PartBase, ActuatorBase), and the INNER contracts a firmware twin pushes on a physics model through
(`JOINT_MODEL`, `CAMERA_MODEL`, derived from the typed signatures in `signatures`, docs/peps/0013).

The OUTSIDE of every part type (SERVO, CAMERA_RGB/RGBD/HYPERSPECTRAL, GRIPPER, CONVEYOR, ENCODER, COMPUTE and the
computer's parts, CAN_BUS; `CONTRACTS`), the stock generic driver, the Ideal parts, the adapters and the driver
rulers live in robot_drivers since 2026-12-10. Their old names here (`robot_models.interfaces.SERVO`,
`robot_models.interfaces.conformance`, ...) still work as deprecated aliases of robot_drivers' (`_moved`).

WHY (Zach, 2026-12-10): "I am proposing a new robot_drivers package. we use the types from robot models ... we just make
different protocols for the drivers and the acceptance tests for each of them". robot_models is the inside: the models
and the inner contracts; robot_drivers imports it, never the reverse.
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
# WHY only the base here (docs/peps/0014): the part OUTSIDES (SERVO, CAMERA_*, ..., CONTRACTS), the generic driver, the
# Ideal parts, the adapters and the rulers moved to robot_drivers; the old names below resolve there lazily (_moved).
from robot_models.interfaces.base import ActuatorBase, PartBase
from robot_models.interfaces.backlash_transmission import BacklashTransmission

# isort: split
# WHY apart from CONTRACTS (docs/peps/0011): these are the INNER seams, twin -> physics model, not part outsides.
from robot_models.interfaces.camera_model import CAMERA_MODEL, camera_model_part
from robot_models.interfaces.joint_model import JOINT_MODEL, JointPhysics, joint_model_part
from robot_models.interfaces.switch_model import SWITCH_MODEL, SteppedSwitch

INNER_CONTRACTS: dict[str, Contract] = {c.key: c for c in (JOINT_MODEL, CAMERA_MODEL, SWITCH_MODEL)}
"""The inner seams by key: ``joint_model`` (JointCommand effort in, JointState out, JointPhysics settings) and
``camera_model`` (CameraSettings + Pose in, RgbdFrame out, CameraInfo optics) and ``switch_model`` (SwitchCommand in,
SwitchState out, SwitchSettings with the watchdog; 0.11). A driver's firmware twin pushes on a model
through one of these; both are derived from typed function signatures (``interfaces.signatures``, docs/peps/0013)."""


def __getattr__(name: str):
    # WHY a deprecated alias (docs/peps/0014): every outside name moved to robot_drivers; read from there on first use.
    from robot_models.interfaces._moved import MOVED_MODULES, MOVED_NAMES, moved_attribute  # noqa: PLC0415

    if name in MOVED_MODULES or name in MOVED_NAMES:
        return moved_attribute(__name__, name)
    # WHY a deprecated alias (PEP 0013 step 2): the joint's physics settings moved to robot_msgs as JointPhysics.
    if name == "JointModelSettings":
        import warnings  # noqa: PLC0415

        warnings.warn("robot_models JointModelSettings is deprecated (0.9.0): use robot_msgs.control.JointPhysics "
                      "(same fields, same None rule; docs/peps/0013)", DeprecationWarning, stacklevel=2)
        return JointPhysics
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

__all__ = [
    "ActuatorBase", "BacklashTransmission", "Contract", "PART_CALLS", "Part", "PartBase", "SIDE_EFFECTS",
    "STANDARD_TITLES", "Utility", "UtilityResult", "same_value", "settings_changes", "settings_values",
    "CAMERA_MODEL", "INNER_CONTRACTS", "JOINT_MODEL", "SWITCH_MODEL", "SteppedSwitch", "JointPhysics", "camera_model_part", "joint_model_part",
]
