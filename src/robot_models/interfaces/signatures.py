"""An inner contract is a typed function signature; today's JOINT_MODEL and CAMERA_MODEL records are derived from it.

Decision: docs/peps/0013-a-contract-is-a-typed-function-signature-contract.md (proposed).

An inner contract (a firmware twin -> its physics model, docs/peps/0011) is a `def` with no body. Its positional
parameters are the input ports, the keyword-only `dt_s` is the clock, the other keyword-only parameters are settings,
and the return is the output port. Zach, 2026-12-10: "for the inside contract ... basically just a function is fine.
Just something going in and something coming out". It runs in one of two modes:

- **stepped**: we drive the clock. `state = model(command, dt_s=0.001)` (MuJoCo's mj_step, Pinocchio). A function with
  the signature, or a class whose `__init__` takes the settings and whose `__call__` takes the ports and `dt_s`.
- **free-running**: the sim (or a remote like_keras component) runs on its own clock; we `write(command)` and
  `read()` the latest state, no `dt_s`. `FreeRunning` turns any stepped model into one.

    from robot_msgs.control import JointCommand
    from robot_models.interfaces import JointModelSettings
    from robot_models.interfaces.signatures import FreeRunning, SteppedRigidJoint, block_of_signature, joint_model

    block_of_signature(joint_model)        # command in, returns out, physics setting, dt_s clock
    joint = SteppedRigidJoint(physics=JointModelSettings(inertia_kg_m2=0.01), name="hinge")
    state = joint(JointCommand(joint="hinge", mode="effort", feedforward_effort=0.3), dt_s=0.001)

Step 1 (this module): the two inner signatures, the `Contract` records derived from them (equal to today's
hand-written JOINT_MODEL and CAMERA_MODEL), the stepped rigid joint and the free-running adapter. No consumer reads from
here yet. The OUTSIDE contracts (SERVO, CAMERA_RGBD, ...) are not signatures: they become like_keras components per part
type (Zach, 2026-12-10), a like_keras lane.
"""

from __future__ import annotations

import dataclasses
import inspect
import math
import time
import typing
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

from robot_msgs.control import JointCommand
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraCommand, CameraInfo, CameraSettings, JointState, RgbdFrame

from robot_models.interfaces.camera_model import UTILITIES as CAMERA_MODEL_UTILITIES
from robot_models.interfaces.camera_model import CameraModelPart
from robot_models.interfaces.core import Contract
from robot_models.interfaces.joint_model import UTILITIES as JOINT_MODEL_UTILITIES
from robot_models.interfaces.joint_model import JointModelPart, JointModelSettings
from robot_models.joint_model import RigidJointModel

CLOCK = "dt_s"
"""The keyword-only parameter that is the stepped mode's clock: how far one call advances the model, in s."""

# -------------------------------------------------------------------------------------------- inner contracts


# WHY JointModelSettings, not JointPhysics: step 1 changes no consumer, and robot_msgs has no JointPhysics yet. Step 2
# moves it there under that name (same fields, same None rule).
def joint_model(command: JointCommand, /, *, dt_s: float, physics: JointModelSettings) -> JointState:
    """The physics under a joint twin: one effort command in, the joint `dt_s` later out."""


joint_model.utilities = JOINT_MODEL_UTILITIES  # check_comms, reset


def camera_model(settings: CameraSettings, pose: Pose | None, /, *, dt_s: float, optics: CameraInfo) -> RgbdFrame:
    """The optics and the world in front of them: one exposure and one pose in (None = the scene's own camera), the
    frame `dt_s` later out. Zach, 2026-12-10: the command type is CameraSettings; the pose is its own port."""


camera_model.utilities = CAMERA_MODEL_UTILITIES  # check_comms, reset

# ---------------------------------------------------------------------------------- reading a signature


@dataclass(frozen=True)
class Port:
    """One named, typed port or setting."""

    name: str
    type: Any


@dataclass(frozen=True)
class Block:
    """A signature drawn: input ports left, output port right, settings above, clock (stepped) and utilities below."""

    title: str
    inputs: tuple[Port, ...]
    outputs: tuple[Port, ...]
    settings: tuple[Port, ...]
    clock: Port | None = None
    utilities: tuple[str, ...] = ()


def block_of_signature(signature, title: str | None = None) -> Block:
    """Positional parameters are input ports, keyword-only `dt_s` the clock, other keyword-only ones settings, the
    return the output port. Read with `inspect.signature`: nothing runs."""
    hints = typing.get_type_hints(signature)
    parameters = [p for p in inspect.signature(signature).parameters.values() if p.name != "self"]
    inputs = tuple(Port(p.name, hints[p.name]) for p in parameters if p.kind is p.POSITIONAL_ONLY)
    keywords = [Port(p.name, hints[p.name]) for p in parameters if p.kind is p.KEYWORD_ONLY]
    clock = next((port for port in keywords if port.name == CLOCK), None)
    settings = tuple(port for port in keywords if port.name != CLOCK)
    utilities = tuple(utility.name for utility in getattr(signature, "utilities", ()))
    return Block(signature.__name__ if title is None else title, inputs, (Port("returns", hints["return"]),),
                 settings, clock, utilities)


def conforms(implementation, signature) -> bool:
    """Stepped mode: a function with the signature's ports, clock, settings and output; or a class whose `__call__`
    takes the ports and the clock and returns the output, and whose `__init__` takes every setting (name and type)."""
    wanted = block_of_signature(signature, "")
    if not inspect.isclass(implementation):
        found = block_of_signature(implementation, "")
        return (found.inputs, found.outputs, found.clock, set(found.settings)) == (
            wanted.inputs, wanted.outputs, wanted.clock, set(wanted.settings))
    found = block_of_signature(implementation.__call__, "")
    init_hints = typing.get_type_hints(implementation.__init__)
    takes_settings = all(init_hints.get(setting.name) == setting.type for setting in wanted.settings)
    same_ports = (found.inputs, found.outputs, found.clock) == (wanted.inputs, wanted.outputs, wanted.clock)
    return same_ports and takes_settings


def contract_from_signature(signature, *, protocol: type, part_type: str | None = None, kind: str = "",
                            page: Any = None, command_bundle: type | None = None) -> Contract:
    """Today's `Contract` record, read off a signature.

    - `settings_type`: the one keyword-only setting that is a dataclass.
    - `read_type`: the return.
    - `command_type`: the one input port, or `command_bundle` with several: the message whose fields are exactly those
      ports, since `Contract` has one command slot (camera_model's settings + pose travel as CameraCommand until
      step 2).
    - `utilities`: the names of the signature's `.utilities`.

    `protocol`, `part_type` (default: the signature's name), `kind` and `page` are names, not types: passed in.
    """
    block = block_of_signature(signature)
    data_settings = [setting for setting in block.settings if dataclasses.is_dataclass(setting.type)]
    if len(data_settings) != 1:
        raise TypeError(f"{block.title}: a contract's settings are ONE dataclass setting, found {data_settings}")
    return Contract(part_type or block.title, protocol, data_settings[0].type, block.outputs[0].type,
                    _command_type(block, command_bundle), block.utilities, kind=kind, page=page)


def _command_type(block: Block, bundle: type | None) -> type | None:
    if not block.inputs:
        return None
    if len(block.inputs) == 1 and bundle is None:
        return block.inputs[0].type
    bundle_ports = None
    if bundle is not None and dataclasses.is_dataclass(bundle):
        hints = typing.get_type_hints(bundle)
        bundle_ports = tuple(Port(f.name, hints[f.name]) for f in dataclasses.fields(bundle) if f.name != "header")
    if bundle_ports != block.inputs:
        raise TypeError(f"{block.title}: ports {block.inputs} travel in one command bundle whose fields are exactly "
                        f"those ports; {bundle!r} is not it")
    return bundle


# ---------------------------------------------------------------------------------------------- the two modes


class SteppedRigidJoint:
    """`joint_model` in stepped mode over the rigid joint (`step_rigid_joint`): the settings go to `__init__`, the
    command and the clock to `__call__` (a Keras layer). Same physics as today's JOINT_MODEL part over
    `RigidJointModel`."""

    def __init__(self, *, physics: JointModelSettings, name: str = "joint"):
        self.physics, self.name = physics, name
        # WHY armature dropped: the rigid joint has no reflected-inertia term; the JOINT_MODEL part reads it as None.
        values = {key: value for key, value in dataclasses.asdict(physics).items()
                  if value is not None and key != "armature_kg_m2"}
        self.model = RigidJointModel(**values)

    def __call__(self, command: JointCommand, /, *, dt_s: float) -> JointState:
        torque_nm = command.feedforward_effort
        self.model.step(torque_nm, dt_s)
        return JointState(name=(self.name,), position=[self.model.position_rad],
                          velocity=[self.model.velocity_rad_s], effort=[torque_nm])


class FreeRunning:
    """Free-running mode over any stepped model: the model runs on its own clock in whole `dt_s` ticks; we `write` the
    ports and `read` the latest output, never stepping it ourselves.

    Each tick holds the last command written (zero-order hold); a `write` first brings the model up to now under the
    previous command. In-process and lazy (it catches up when touched), so a test can drive `clock`; a real
    free-running backend (a MuJoCo viewer loop, a remote like_keras component) offers the same `write` / `read`.
    """

    def __init__(self, stepped: Callable[..., Any], *, dt_s: float, clock: Callable[[], float] = time.monotonic):
        if not dt_s > 0.0:
            raise ValueError(f"dt_s must be > 0, got {dt_s}")
        self.stepped, self.dt_s, self.clock = stepped, dt_s, clock
        self.start_s = clock()
        self.ticks = 0
        self._ports: tuple[Any, ...] | None = None
        self._latest: Any = None

    def write(self, *ports: Any) -> None:
        self._catch_up()
        self._ports = ports

    def read(self) -> Any:
        """The latest output, None before the first tick under a written command."""
        self._catch_up()
        return self._latest

    def _catch_up(self) -> None:
        # WHY count ticks from the start, not add dt_s per tick: a float sum drifts; whole ticks since start do not.
        due = math.floor((self.clock() - self.start_s) / self.dt_s + 1e-9)
        if self._ports is None:
            self.ticks = due  # nothing written yet: the clock runs, the model idles
            return
        while self.ticks < due:
            self._latest = self.stepped(*self._ports, dt_s=self.dt_s)
            self.ticks += 1


# ------------------------------------------------------------------------------------- the derived records

DERIVED_CONTRACTS: dict[str, Contract] = {c.key: c for c in (
    contract_from_signature(joint_model, protocol=JointModelPart),
    contract_from_signature(camera_model, protocol=CameraModelPart, command_bundle=CameraCommand),
)}
"""Today's JOINT_MODEL and CAMERA_MODEL, derived from the two signatures (tests prove equality field for field)."""

__all__ = [
    "CLOCK", "DERIVED_CONTRACTS", "Block", "FreeRunning", "Port", "SteppedRigidJoint", "block_of_signature",
    "camera_model", "conforms", "contract_from_signature", "joint_model",
]
