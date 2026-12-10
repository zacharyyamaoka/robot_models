"""A contract is a typed function signature; today's `Contract` records are derived from it.

Decision: docs/peps/0013-a-contract-is-a-typed-function-signature-contract.md (proposed).

A contract is a `def` with no body. Its positional parameters are input ports, its keyword-only parameters are settings,
and its return (or each field of the NamedTuple it returns) the output ports. An implementation is any function with
that signature, or any class whose `__init__` takes the settings and whose `__call__` takes the ports (a Keras layer).

    from robot_models.interfaces.signatures import block_of_signature, contract_from_signature, joint_model

    block_of_signature(joint_model)   # Block: command in, returns out, physics + period_s settings
    DERIVED_CONTRACTS["joint_model"]  # == JOINT_MODEL, field for field

Step 1 (this module): the four contracts the report wrote out, plus the `Contract` records derived from them, equal to
the hand-written SERVO, CAMERA_RGBD, JOINT_MODEL and CAMERA_MODEL. No consumer reads from here yet. Step 2 (PEP 0013):
the hand-written records become these derived ones, `JointPhysics` lands in robot_msgs, GimbalJoints goes.

WHY a signature (Zach, 2026-12-10, on today's Protocol + Contract + generated component: "do we need yet another
thing"): one declaration, read by `inspect.signature`, with no like_keras import. like_keras already reads ports off
this shape (its `on_<input>` callbacks), so a component can be generated from it.
"""

from __future__ import annotations

import dataclasses
import inspect
import typing
from dataclasses import dataclass
from typing import Any, NamedTuple

from robot_msgs.control import JointCommand, ServoCommand, ServoSettings, ServoState
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraCommand, CameraInfo, CameraSettings, JointState, RgbdFrame

from robot_models.interfaces.camera import UTILITIES as CAMERA_UTILITIES
from robot_models.interfaces.camera import Camera
from robot_models.interfaces.camera_model import UTILITIES as CAMERA_MODEL_UTILITIES
from robot_models.interfaces.camera_model import CameraModelPart
from robot_models.interfaces.core import Contract
from robot_models.interfaces.joint_model import UTILITIES as JOINT_MODEL_UTILITIES
from robot_models.interfaces.joint_model import JointModelPart, JointModelSettings
from robot_models.interfaces.pages import CAMERA_RGBD_PAGE, SERVO_PAGE
from robot_models.interfaces.servo import UTILITIES as SERVO_UTILITIES
from robot_models.interfaces.servo import Servo

# ------------------------------------------------------------------------------------------ outside contracts


class ServoOutputs(NamedTuple):
    read: ServoState
    settings: ServoSettings  # what reads back


def servo(command: ServoCommand | None, /, *, settings: ServoSettings) -> ServoOutputs:
    """One joint, one tick: a `ServoCommand` (or none) in, its `ServoState` and the settings as they read back out."""


servo.utilities = SERVO_UTILITIES  # check_comms, reset, identify (wiggle)


class RgbdCameraOutputs(NamedTuple):
    read: RgbdFrame
    camera_info: CameraInfo
    settings: CameraSettings


def rgbd_camera(*, settings: CameraSettings) -> RgbdCameraOutputs:
    """Any RGBD camera, one frame. No ports in: what you write to a sensor is settings."""


rgbd_camera.utilities = CAMERA_UTILITIES  # check_comms, reset, identify (snapshot)

# -------------------------------------------------------------------------------------------- inner contracts


# WHY JointModelSettings, not JointPhysics: step 1 changes no consumer, and robot_msgs has no JointPhysics yet. Step 2
# moves it there under that name (same fields, same None rule).
# See docs/peps/0013-a-contract-is-a-typed-function-signature-contract.md.
def joint_model(command: JointCommand, /, *, physics: JointModelSettings, period_s: float) -> JointState:
    """The physics under a joint twin: one effort command in, the joint one period later out."""


joint_model.utilities = JOINT_MODEL_UTILITIES  # check_comms, reset


def camera_model(settings: CameraSettings, pose: Pose | None, /, *, optics: CameraInfo) -> RgbdFrame:
    """The optics and the world in front of them: one exposure and one pose in (None = the scene's own camera), one
    frame out. Zach, 2026-12-10: the command type is CameraSettings; the pose is its own port."""


camera_model.utilities = CAMERA_MODEL_UTILITIES  # check_comms, reset

# ---------------------------------------------------------------------------------- reading a signature


@dataclass(frozen=True)
class Port:
    """One named, typed port or setting."""

    name: str
    type: Any


@dataclass(frozen=True)
class Block:
    """A signature drawn: input ports on the left, output ports on the right, settings above, utilities below."""

    title: str
    inputs: tuple[Port, ...]
    outputs: tuple[Port, ...]
    settings: tuple[Port, ...]
    utilities: tuple[str, ...] = ()


def block_of_signature(signature, title: str | None = None) -> Block:
    """Positional parameters are input ports, keyword-only ones settings; the return (or each field of its NamedTuple)
    the output ports. Read with `inspect.signature`: nothing runs."""
    hints = typing.get_type_hints(signature)
    parameters = [p for p in inspect.signature(signature).parameters.values() if p.name != "self"]
    inputs = tuple(Port(p.name, hints[p.name]) for p in parameters if p.kind is p.POSITIONAL_ONLY)
    settings = tuple(Port(p.name, hints[p.name]) for p in parameters if p.kind is p.KEYWORD_ONLY)
    returned = hints["return"]
    if _is_named_tuple(returned):
        outputs = tuple(Port(name, kind) for name, kind in typing.get_type_hints(returned).items())
    else:
        outputs = (Port("returns", returned),)
    utilities = tuple(utility.name for utility in getattr(signature, "utilities", ()))
    return Block(signature.__name__ if title is None else title, inputs, outputs, settings, utilities)


def conforms(implementation, signature) -> bool:
    """A function with the signature's ports, settings and outputs; or a class whose `__call__` takes the ports and
    returns the outputs and whose `__init__` takes every setting (by name and type)."""
    wanted = block_of_signature(signature, "")
    if not inspect.isclass(implementation):
        found = block_of_signature(implementation, "")
        return (found.inputs, found.outputs, found.settings) == (wanted.inputs, wanted.outputs, wanted.settings)
    found = block_of_signature(implementation.__call__, "")
    init_hints = typing.get_type_hints(implementation.__init__)
    init = inspect.signature(implementation.__init__).parameters
    takes_settings = all(setting.name in init and init_hints.get(setting.name, setting.type) == setting.type
                         for setting in wanted.settings)
    return found.inputs == wanted.inputs and found.outputs == wanted.outputs and takes_settings


def contract_from_signature(signature, *, protocol: type, part_type: str | None = None, kind: str = "",
                            page: Any = None, command_bundle: type | None = None) -> Contract:
    """Today's `Contract` record, read off a signature.

    - `settings_type`: the one keyword-only setting that is a dataclass (a plain number like `period_s` is not it).
    - `read_type`: the return, or its NamedTuple's `read` field.
    - `command_type`: the one input port (None stripped: "no command this tick"), None with no ports (a sensor), or
      `command_bundle` with several: the message whose fields are exactly those ports, as `Contract` has one command
      slot (camera_model's settings + pose travel as CameraCommand until step 2).
    - `utilities`: the names of the signature's `.utilities`.

    `protocol`, `part_type` (default: the signature's name), `kind` and `page` are names, not types: passed in.
    """
    block = block_of_signature(signature)
    data_settings = [setting for setting in block.settings if dataclasses.is_dataclass(setting.type)]
    if len(data_settings) != 1:
        raise TypeError(f"{block.title}: a contract's settings are ONE dataclass setting, found {data_settings}")
    outputs = {port.name: port.type for port in block.outputs}
    read_type = outputs.get("read", outputs.get("returns"))
    if read_type is None:
        raise TypeError(f"{block.title}: outputs {sorted(outputs)} name no 'read'")
    return Contract(part_type or block.title, protocol, data_settings[0].type, read_type,
                    _command_type(block, command_bundle), block.utilities, kind=kind, page=page)


def _command_type(block: Block, bundle: type | None) -> type | None:
    if not block.inputs:
        return None
    if len(block.inputs) == 1 and bundle is None:
        return _without_none(block.inputs[0].type)
    bundle_ports = None
    if bundle is not None and dataclasses.is_dataclass(bundle):
        hints = typing.get_type_hints(bundle)
        bundle_ports = tuple(Port(f.name, hints[f.name]) for f in dataclasses.fields(bundle) if f.name != "header")
    if bundle_ports != block.inputs:
        raise TypeError(f"{block.title}: ports {block.inputs} travel in one command bundle whose fields are exactly "
                        f"those ports; {bundle!r} is not it")
    return bundle


def _without_none(annotation: Any) -> Any:
    arguments = [argument for argument in typing.get_args(annotation) if argument is not type(None)]
    return arguments[0] if len(arguments) == 1 else annotation


def _is_named_tuple(annotation: Any) -> bool:
    return isinstance(annotation, type) and issubclass(annotation, tuple) and hasattr(annotation, "_fields")


# ------------------------------------------------------------------------------------- the derived records

DERIVED_CONTRACTS: dict[str, Contract] = {c.key: c for c in (
    contract_from_signature(servo, protocol=Servo, page=SERVO_PAGE),
    contract_from_signature(rgbd_camera, protocol=Camera, part_type="camera", kind="rgbd", page=CAMERA_RGBD_PAGE),
    contract_from_signature(joint_model, protocol=JointModelPart),
    contract_from_signature(camera_model, protocol=CameraModelPart, command_bundle=CameraCommand),
)}
"""Today's SERVO, CAMERA_RGBD, JOINT_MODEL and CAMERA_MODEL, derived from the four signatures (tests prove equality)."""

__all__ = [
    "DERIVED_CONTRACTS", "Block", "Port", "RgbdCameraOutputs", "ServoOutputs", "block_of_signature", "camera_model",
    "conforms", "contract_from_signature", "joint_model", "rgbd_camera", "servo",
]
