"""An inner contract is a typed function signature; the JOINT_MODEL and CAMERA_MODEL records are derived from it.

Decision: docs/peps/0013-a-contract-is-a-typed-function-signature-contract.md (accepted 2026-12-10; step 2 built).

An inner contract (a firmware twin -> its physics model, docs/peps/0011) is a `def` with no body. Its positional
parameters are the input ports, the keyword-only `dt_s` is the clock, the other keyword-only parameters are settings,
and the return is the output port. Zach, 2026-12-10: "for the inside contract ... basically just a function is fine.
Just something going in and something coming out". It runs in one of two modes:

- **stepped**: we drive the clock. `state = model(command, dt_s=0.001)` (MuJoCo's mj_step, Pinocchio). A function with
  the signature, or a class whose `__init__` takes the settings and whose `__call__` takes the ports and `dt_s`.
- **free-running**: the sim (or a remote like_keras component) runs on its own clock; we `write(command)` and
  `read()` the latest state, no `dt_s`. `FreeRunning` turns any stepped model into one.

    from robot_msgs.control import JointCommand, JointPhysics
    from robot_models.interfaces.signatures import FreeRunning, SteppedRigidJoint, block_of_signature, joint_model

    block_of_signature(joint_model)        # command in, returns out, physics setting, dt_s clock
    joint = SteppedRigidJoint(physics=JointPhysics(inertia_kg_m2=0.01), name="hinge")
    state = joint(JointCommand(joint="hinge", mode="effort", feedforward_effort=0.3), dt_s=0.001)

A firmware twin pushes on whatever model it is given through `InnerModel.of(model)`: a stepped callable, a
free-running model, or a part behind the record (`joint_model_part`, `camera_model_part`). One adapter, chosen by what
the model is (`GenericServo`, `GenericCamera`). The OUTSIDE contracts (SERVO, CAMERA_RGBD, ...) are not signatures:
they become like_keras components per part type (Zach, 2026-12-10), a like_keras lane.
"""

from __future__ import annotations

import dataclasses
import functools
import inspect
import math
import time
import typing
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any, Protocol, runtime_checkable

import numpy as np
from robot_msgs.control import JointCommand, JointPhysics, SwitchCommand, SwitchSettings, SwitchState
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraInfo, CameraSettings, Image, JointState, RgbdFrame
from robot_msgs.std import Header

from robot_models.interfaces.core import Contract, Utility, UtilityResult, settings_changes
from robot_models.joint_model import RigidJointModel
from robot_models.sensors.camera_model import PinholeCameraModel, Scene

# WHY this module imports neither interfaces.joint_model nor interfaces.camera_model: those build their JOINT_MODEL /
# CAMERA_MODEL records from the signatures here, so the import runs one way only (DERIVED_CONTRACTS is read lazily).

CLOCK = "dt_s"
"""The keyword-only parameter that is the stepped mode's clock: how far one call advances the model, in s."""

# ----------------------------------------------------------------------------------- the inner seams' utilities

JOINT_MODEL_UTILITIES = (
    Utility("check_comms", "Check communication", "read the model once and report the joint that answered", "query"),
    Utility("reset", "Reset…", "put the joint back where it was built (position, velocity, internal state) at its "
            "built parameters; the clock keeps running", "interrupts"),
)
CAMERA_MODEL_UTILITIES = (
    Utility("check_comms", "Check communication", "read the latest frame and report its size", "query"),
    Utility("reset", "Reset…", "back to the optics, exposure and pose it was built with; the next read renders anew",
            "interrupts"),
)

# -------------------------------------------------------------------------------------------- inner contracts


# WHY JointPhysics (robot_msgs 0.34, PEP 0013 step 2): the joint's physical parameters are a message like every other
# port, so a remote model (a like_keras component) is configured over the same wire. Same fields as the old
# robot_models JointModelSettings, same None rule.
def joint_model(command: JointCommand, /, *, dt_s: float, physics: JointPhysics) -> JointState:
    """The physics under a joint twin: one effort command in, the joint `dt_s` later out."""


joint_model.utilities = JOINT_MODEL_UTILITIES  # check_comms, reset


def camera_model(settings: CameraSettings, pose: Pose | None, /, *, dt_s: float, optics: CameraInfo) -> RgbdFrame:
    """The optics and the world in front of them: one exposure and one pose in (None = the scene's own camera), the
    frame `dt_s` later out. Zach, 2026-12-10: the command type is CameraSettings; the pose is its own port."""


camera_model.utilities = CAMERA_MODEL_UTILITIES  # check_comms, reset

SWITCH_MODEL_UTILITIES = (
    Utility("check_comms", "Check communication", "read the switch once and report whether it is on", "query"),
    Utility("reset", "Reset…", "switch it off at its built settings; the clock starts again", "changes"),
)


# WHY a model for a part this simple (robot_drivers PEP 0001: every driver's twin runs on robot_models' standard model
# for its type) and WHY the watchdog lives in it: the dead-man is the one behaviour a relay-switched halogen has besides
# on and off, so every twin (robot_drivers' IdealSwitch, driver_iot_relay's) times out the same way.
def switch_model(command: SwitchCommand | None, /, *, dt_s: float, switching: SwitchSettings) -> SwitchState:
    """A relay: on or off as commanded (None = no command this tick), the switch `dt_s` later out. With
    `switching.watchdog_timeout` > 0 it switches off on its own once that long passes with no command; any command is
    the keep-alive; 0 = latched. Zach, 2026-12-03: "its very simple interface just supports on and off"."""


switch_model.utilities = SWITCH_MODEL_UTILITIES  # check_comms, reset

SERVO_MODEL_UTILITIES = (
    Utility("reset", "Reset…", "put the servo back where it was built (position, velocity, internal state)",
            "interrupts"),
)


# WHY current, not torque (Zach, 2026-12-11: "the contract should actually be set at the current level. as that is what
# the driver really controls. the physics starts where that stops") — see docs/peps/0015-the-servo-s-inner-seam-is-current-and.md.
# WHY no settings parameter: the parts are bound when the model is built (servo_model_from_parts, a class's __init__, or
# functools.partial), so a model is anything callable with this signature.
def servo_model(current: JointCommand, /, *, dt_s: float) -> JointState:
    """q-axis current in (mode "current", `q_axis_current` A, optional `d_axis_current` A), the output shaft `dt_s`
    later out: position rad, velocity rad/s, effort = output torque N.m (the model's truth)."""


servo_model.utilities = SERVO_MODEL_UTILITIES  # reset


@runtime_checkable
class ServoModel(Protocol):
    """Anything callable as `servo_model`: a function (`functools.partial` binding its parts) or a class (PEP 544's
    callback protocol). WHY a protocol, not a base class (PEP 0015): the strategy is a value passed in, never inherited.
    `isinstance` checks only that it is callable; `conforms(model, servo_model)` checks the signature."""

    def __call__(self, current: JointCommand, /, *, dt_s: float) -> JointState: ...


@runtime_checkable
class ResettableServoModel(ServoModel, Protocol):
    """A `ServoModel` with state that can go back to where it was built."""

    def reset(self) -> None: ...


SIGNATURES: dict[str, Callable[..., Any]] = {"joint_model": joint_model, "camera_model": camera_model,
                                             "switch_model": switch_model, "servo_model": servo_model}
"""The inner signatures by name."""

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
    bound: set[str] = set()
    named = signature
    if isinstance(signature, functools.partial):
        # WHY: a partial binds a pure function's parts (PEP 0015); its bound keywords are no longer settings.
        bound, named = set(signature.keywords), signature.func
    hints = typing.get_type_hints(named)
    parameters = [p for p in inspect.signature(signature).parameters.values()
                  if p.name != "self" and p.name not in bound]
    inputs = tuple(Port(p.name, hints[p.name]) for p in parameters if p.kind is p.POSITIONAL_ONLY)
    keywords = [Port(p.name, hints[p.name]) for p in parameters if p.kind is p.KEYWORD_ONLY]
    clock = next((port for port in keywords if port.name == CLOCK), None)
    settings = tuple(port for port in keywords if port.name != CLOCK)
    utilities = tuple(utility.name for utility in getattr(named, "utilities", ()))
    return Block(named.__name__ if title is None else title, inputs, (Port("returns", hints["return"]),),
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
                            page: Any = None, command_bundle: type | None = None,
                            command_port: str | None = None) -> Contract:
    """The `Contract` record, read off a signature.

    - `settings_type`: the one keyword-only setting that is a dataclass.
    - `read_type`: the return.
    - `command_type`: the one input port; with several, the port named `command_port` (the others travel beside it
      as further positional arguments: camera_model's `command(settings, pose)`), or `command_bundle`, a message
      whose fields are exactly those ports.
    - `utilities`: the names of the signature's `.utilities`; `signature`: the signature itself, so every port is
      one `block_of_signature(contract.signature)` away.

    `protocol`, `part_type` (default: the signature's name), `kind` and `page` are names, not types: passed in.
    """
    block = block_of_signature(signature)
    data_settings = [setting for setting in block.settings if dataclasses.is_dataclass(setting.type)]
    if len(data_settings) != 1:
        raise TypeError(f"{block.title}: a contract's settings are ONE dataclass setting, found {data_settings}")
    return Contract(part_type or block.title, protocol, data_settings[0].type, block.outputs[0].type,
                    _command_type(block, command_bundle, command_port), block.utilities, kind=kind, page=page,
                    signature=signature)


def _required(kind: Any) -> Any:
    """`X | None` -> X: a port that may be None on the stepped call ("no command this tick", switch_model) is still
    commanded with an X through a part behind the record."""
    arguments = typing.get_args(kind)
    if arguments and type(None) in arguments and len(arguments) == 2:
        return next(argument for argument in arguments if argument is not type(None))
    return kind


def _command_type(block: Block, bundle: type | None, port_name: str | None) -> type | None:
    if not block.inputs:
        return None
    if len(block.inputs) == 1 and bundle is None:
        return _required(block.inputs[0].type)
    if port_name is not None and bundle is None:
        named = [port for port in block.inputs if port.name == port_name]
        if not named:
            raise TypeError(f"{block.title}: no input port {port_name!r} in {block.inputs}")
        return named[0].type
    bundle_ports = None
    if bundle is not None and dataclasses.is_dataclass(bundle):
        hints = typing.get_type_hints(bundle)
        bundle_ports = tuple(Port(f.name, hints[f.name]) for f in dataclasses.fields(bundle) if f.name != "header")
    if bundle_ports != block.inputs:
        raise TypeError(f"{block.title}: ports {block.inputs} travel in one command bundle whose fields are exactly "
                        f"those ports, or name the command_port the others travel beside; {bundle!r} is not it")
    return bundle


# ---------------------------------------------------------------------------------------------- the two modes


class SteppedRigidJoint:
    """`joint_model` in stepped mode over the rigid joint (`step_rigid_joint`): the settings go to `__init__`, the
    command and the clock to `__call__` (a Keras layer). Same physics as the JOINT_MODEL part over `RigidJointModel`:
    effort mode only (a position or velocity loop is firmware, docs/peps/0011), clamped to the command's max_effort."""

    def __init__(self, *, physics: JointPhysics, name: str = "joint"):
        self.physics, self.name = physics, name
        # WHY armature dropped: the rigid joint has no reflected-inertia term; the JOINT_MODEL part reads it as None.
        values = {key: value for key, value in settings_changes(physics).items() if key != "armature_kg_m2"}
        self._values = values
        self.model = RigidJointModel(**values)

    def __call__(self, command: JointCommand, /, *, dt_s: float) -> JointState:
        if command.mode != "effort":
            raise ValueError(f"{self.name!r} is a physics model: it takes mode 'effort' (feedforward_effort = torque), "
                             f"not {command.mode!r}; a position or velocity loop belongs to the firmware twin")
        torque_nm = command.feedforward_effort
        if command.max_effort is not None:
            torque_nm = min(max(torque_nm, -command.max_effort), command.max_effort)
        self.model.step(torque_nm, dt_s)
        return JointState(name=(self.name,), position=[self.model.position_rad],
                          velocity=[self.model.velocity_rad_s], effort=[torque_nm])

    def reset(self) -> None:
        """Back where it was built: at rest, at its built physics."""
        self.model = RigidJointModel(**self._values)


class SteppedCamera:
    """`camera_model` in stepped mode over the pinhole camera: the optics (robot_msgs CameraInfo) and what is in front
    of the lens (`scene`, an `IdealScene` or a `MujocoScene`) go to `__init__`; one exposure and one pose to
    `__call__`, which renders the frame `dt_s` later: linear float colour (32FC3, [0, 1]) and z-depth (32FC1, m).
    Same rendering as the CAMERA_MODEL part over `PinholeCameraModel.from_camera_info(optics)`."""

    def __init__(self, *, optics: CameraInfo, scene: Scene, name: str = "camera"):
        if not isinstance(scene, Scene):
            raise TypeError(f"a camera model looks at a robot_models Scene, got {type(scene).__name__}")
        self.optics, self.scene, self.name = optics, scene, name
        self.model = PinholeCameraModel.from_camera_info(optics)
        self.time_s = 0.0

    def __call__(self, settings: CameraSettings, pose: Pose | None, /, *, dt_s: float) -> RgbdFrame:
        self.time_s += dt_s
        # WHY render in float32 (0.9.1): the same bytes as the float64 frame cast down, without the float64 frame
        render = self.model.render(self.scene, settings, pose, dtype=np.float32)
        header = Header(stamp=self.time_s, frame_id=self.optics.header.frame_id or f"{self.name}_optical")
        color = Image(data=render.pixels, encoding="32FC3", header=header)
        depth = Image(data=render.depth_m, encoding="32FC1", header=header)
        return RgbdFrame(color=color, depth=depth, header=header)

    def reset(self) -> None:
        """Back to its clock's start; the optics and the scene are as built."""
        self.time_s = 0.0


class SteppedSwitch:
    """`switch_model` in stepped mode: a relay with its watchdog. The settings (`switching`, robot_msgs
    SwitchSettings) go to `__init__`; one command or None (no command this tick) and the clock to `__call__`.

    Any command is the keep-alive: it sets the switch and restarts the watchdog. With `watchdog_timeout` > 0 the switch
    goes off once that long has passed with no command; 0 or None = latched (never times out)."""

    def __init__(self, *, switching: SwitchSettings, name: str = "switch"):
        if not isinstance(switching, SwitchSettings):
            raise TypeError(f"a switch model takes robot_msgs SwitchSettings, got {type(switching).__name__}")
        self.switching, self.name = switching, name
        self.reset()

    def __call__(self, command: SwitchCommand | None, /, *, dt_s: float) -> SwitchState:
        if command is not None:
            if tuple(command.name) != (self.name,):
                raise ValueError(f"{self.name!r} takes a command naming ({self.name!r},), got {tuple(command.name)}")
            self.on, self.quiet_s = command.on, 0.0
        else:
            self.quiet_s += dt_s
        self.time_s += dt_s
        timeout = self.switching.watchdog_timeout or 0.0
        # WHY 1e-9: whole ticks summed in floats (ten 0.1 s ticks are 0.9999999999999999 s) still reach the timeout
        if timeout > 0.0 and self.quiet_s >= timeout - 1e-9:
            self.on = False
        return SwitchState(name=(self.name,), on=self.on, header=Header(stamp=self.time_s))

    def reset(self) -> None:
        """Off, at its built settings; the clock and the watchdog start again."""
        self.on, self.quiet_s, self.time_s = False, 0.0, 0.0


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

    @property
    def name(self) -> str:
        return getattr(self.stepped, "name", "model")

    def write(self, *ports: Any) -> None:
        self._catch_up()
        self._ports = ports

    def read(self) -> Any:
        """The latest output, None before the first tick under a written command."""
        self._catch_up()
        return self._latest

    def reset(self) -> None:
        """The stepped model's own reset (when it has one); nothing written, nothing read, the clock starts again."""
        reset = getattr(self.stepped, "reset", None)
        if callable(reset):
            reset()
        self.start_s, self.ticks, self._ports, self._latest = self.clock(), 0, None, None

    def _catch_up(self) -> None:
        # WHY count ticks from the start, not add dt_s per tick: a float sum drifts; whole ticks since start do not.
        due = math.floor((self.clock() - self.start_s) / self.dt_s + 1e-9)
        if self._ports is None:
            self.ticks = due  # nothing written yet: the clock runs, the model idles
            return
        while self.ticks < due:
            self._latest = self.stepped(*self._ports, dt_s=self.dt_s)
            self.ticks += 1


# ------------------------------------------------------------------------- one adapter, whatever the model is


class InnerModel:
    """How a firmware twin pushes on its model, whatever the model is: `push(*ports, dt_s=...)` once per tick, then
    `read()` the latest output (None before anything was computed), `settings()` and `reset()`. Build it with `of`:

    - a **free-running** model (`write` + `read`): `push` writes the ports; `dt_s` is ignored (its own clock runs);
    - a **part** behind JOINT_MODEL / CAMERA_MODEL (`command` + `read`): `push` is `command(*ports)`, one model period;
    - a **stepped** callable (a function or a `SteppedRigidJoint`): `push` is `model(*ports, dt_s=dt_s)`.

    WHY one adapter chosen by what the model is (PEP 0013 step 2): the generic driver's firmware is written once, and
    swapping a part for a plain function or a free-running sim is one argument, never a second driver."""

    mode = ""

    def __init__(self, model: Any) -> None:
        self.model = model
        self.name = getattr(model, "name", "model")

    @staticmethod
    def of(model: Any) -> InnerModel:
        if isinstance(model, InnerModel):
            return model
        if callable(getattr(model, "write", None)) and callable(getattr(model, "read", None)):
            return _FreeRunningModel(model)
        if callable(getattr(model, "command", None)) and callable(getattr(model, "read", None)):
            return _PartModel(model)
        if callable(model):
            return _SteppedModel(model)
        raise TypeError(f"{type(model).__name__} is no inner model: give a stepped callable (model(*ports, dt_s=...)), "
                        f"a free-running one (write / read) or a part (command / read)")

    @property
    def period_s(self) -> float | None:
        """The model's own tick when it has one (a part); None: the twin's period is the model's step."""
        return None

    def push(self, *ports: Any, dt_s: float) -> None:
        raise NotImplementedError

    def read(self) -> Any:
        raise NotImplementedError

    def settings(self) -> Any:
        """The model's one settings dataclass, as it holds it (a part: `settings()`; a callable: the attribute named
        like the setting, `physics`, `optics` or `switching`)."""
        settings = getattr(self.model, "settings", None)
        if callable(settings):
            return settings()
        held = getattr(self.model, "stepped", self.model)
        for name in ("physics", "optics", "switching"):
            if hasattr(held, name):
                return getattr(held, name)
        return None

    def reset(self) -> UtilityResult:
        run = getattr(self.model, "run", None)
        if callable(run):
            return run("reset")
        reset = getattr(self.model, "reset", None)
        if not callable(reset):
            return UtilityResult("reset", False, f"{type(self.model).__name__} has no reset")
        reset()
        self._forget()
        return UtilityResult("reset", True, "Reset…: done")

    def _forget(self) -> None:
        pass


class _PartModel(InnerModel):
    mode = "part"

    @property
    def period_s(self) -> float | None:
        return getattr(self.model, "period_s", None)

    def push(self, *ports: Any, dt_s: float) -> None:
        del dt_s  # WHY: a part advances its own period per command (one clock per seam)
        self.model.command(*ports)

    def read(self) -> Any:
        return self.model.read()


class _SteppedModel(InnerModel):
    mode = "stepped"

    def __init__(self, model: Any) -> None:
        super().__init__(model)
        self._latest: Any = None

    def push(self, *ports: Any, dt_s: float) -> None:
        self._latest = self.model(*ports, dt_s=dt_s)

    def read(self) -> Any:
        return self._latest

    def _forget(self) -> None:
        self._latest = None


class _FreeRunningModel(InnerModel):
    mode = "free_running"

    def push(self, *ports: Any, dt_s: float) -> None:
        del dt_s  # WHY: a free-running model runs on its own clock; we only write the ports
        self.model.write(*ports)

    def read(self) -> Any:
        return self.model.read()


# ------------------------------------------------------------------------------------- the derived records


def __getattr__(name: str) -> Any:
    # WHY lazy (PEP 562): interfaces.joint_model / camera_model build JOINT_MODEL / CAMERA_MODEL from the signatures
    # above, so this module cannot import them while it loads.
    if name == "DERIVED_CONTRACTS":
        from robot_models.interfaces.camera_model import CAMERA_MODEL  # noqa: PLC0415
        from robot_models.interfaces.joint_model import JOINT_MODEL  # noqa: PLC0415

        derived = {c.key: c for c in (JOINT_MODEL, CAMERA_MODEL)}
        globals()["DERIVED_CONTRACTS"] = derived
        return derived
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = [
    "CAMERA_MODEL_UTILITIES", "CLOCK", "DERIVED_CONTRACTS", "Block", "FreeRunning", "InnerModel",
    "JOINT_MODEL_UTILITIES", "Port", "ResettableServoModel", "SERVO_MODEL_UTILITIES", "SIGNATURES", "ServoModel",
    "SteppedCamera", "SteppedRigidJoint", "block_of_signature", "camera_model", "conforms", "contract_from_signature",
    "joint_model", "servo_model",
]
