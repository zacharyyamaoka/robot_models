"""The INNER seam of a joint: the contract between a driver's firmware twin and the physics model it pushes on.

    from robot_msgs.control import JointCommand
    from robot_models.interfaces.joint_model import JOINT_MODEL, JointModelSettings, joint_model_part
    from robot_models.joint_model import RigidJointModel

    part = joint_model_part(RigidJointModel(), name="hinge", period_s=0.001)
    part.command(JointCommand(joint="hinge", mode="effort", feedforward_effort=0.3))  # one period later
    state = part.read()                                       # robot_msgs JointState: position, velocity, effort
    part.configure(JointModelSettings(damping_nm_s_rad=0.05))  # the model's physical parameters
    part.run("reset")                                         # back to where it was built, at its built parameters

Zach, 2026-12-10: "just like there is the contract between the outside world and the model there is a contract between
the driver and the physics model. That allows us to just switch in and out the model and the driver doesn't care". So
the inner seam is a `Contract` like the outsides (PEP 0005), one level down (docs/peps/0011):

| | outside (SERVO) | inside (JOINT_MODEL) |
|---|---|---|
| read() | ServoState | robot_msgs JointState (position rad, velocity rad/s, effort N.m applied) |
| command() | ServoCommand (position loop) | robot_msgs JointCommand, mode "effort" only: feedforward_effort is the torque |
| settings | ServoSettings (the board's) | JointModelSettings (the model's physics) |
| utilities | check_comms, reset, identify | check_comms, reset |

One command advances the model one `period_s`; a read never advances it. Any other mode is refused (ValueError, nothing
changed): a position or velocity loop is firmware, and firmware lives in the twin. `joint_model_part` wraps ANY float
`robot_models.joint_model.JointModel`: `RigidJointModel`, every steppable servo rung (`joint_model_of`), a joint of a
shared `MujocoWorld` (whose tick contract holds: the world steps once every part on it has been commanded).

The fast path: the part is ALSO a float `JointModel` on the same clock (`part.step(torque_nm, period_s)`,
`part.position_rad`, `part.velocity_rad_s`), for a twin loop where a message per tick costs too much (docs/peps/0011
measures it). Both paths are the same tick: same model, same clock, same effort read back.
"""

from __future__ import annotations

import copy
import math
from dataclasses import dataclass, fields, replace
from typing import Any, ClassVar, Protocol, runtime_checkable

import numpy as np
from robot_msgs.control import JointCommand
from robot_msgs.sensor import JointState
from robot_msgs.std import Header

from robot_models.interfaces.base import ActuatorBase
from robot_models.interfaces.core import Contract, Part, Utility, finite_or_none
from robot_models.joint_model import JointModel, RigidJointModel, restore_joint, snapshot_joint

# WHY 1 ms (a model that has no clock of its own): moteus' position loop and driver_moteus' twin tick at 1 kHz or faster.
DEFAULT_PERIOD_S = 0.001


@dataclass(frozen=True)
class JointModelSettings:
    """A joint model's physical parameters (SI, at the output). None: not supported by this model (read) / leave as is
    (configure), PEP 0005's rule.

    WHY not `RigidJoint` itself (the existing parameter type): its fields all have defaults and a value, so a blank one
    cannot say "change nothing" or "not supported", and a servo rung or a MuJoCo joint supports only some of them. The
    field names are `RigidJoint`'s, so `RigidJoint(**settings_changes(settings))` reads one back; `armature_kg_m2` is
    MuJoCo's rotor inertia added to the joint (`dof_armature`)."""

    inertia_kg_m2: float | None = None
    damping_nm_s_rad: float | None = None
    coulomb_nm: float | None = None
    gravity_nm: float | None = None
    gravity_bottom_rad: float | None = None
    armature_kg_m2: float | None = None

    def __post_init__(self) -> None:
        for spec in fields(self):
            value = finite_or_none("JointModelSettings", spec.name, getattr(self, spec.name),
                                   positive=spec.name == "inertia_kg_m2")
            if value is not None and spec.name not in ("gravity_bottom_rad", "inertia_kg_m2") and value < 0.0:
                raise ValueError(f"JointModelSettings.{spec.name} must be >= 0, got {value}")
            object.__setattr__(self, spec.name, value)


# ---------------------------------------------------------------------------------------------- each model's physics


class _Physics:
    """How one kind of model reads and sets its JointModelSettings fields. A model this does not know: none supported."""

    def __init__(self, model: Any) -> None:
        self.model = model

    def values(self) -> dict[str, float]:
        return {}

    def apply(self, changes: dict[str, float]) -> None:
        raise ValueError(f"{type(self.model).__name__} exposes no physical parameters")


class _RigidPhysics(_Physics):
    _NAMES = ("inertia_kg_m2", "damping_nm_s_rad", "coulomb_nm", "gravity_nm", "gravity_bottom_rad")

    def values(self) -> dict[str, float]:
        return {name: float(getattr(self.model.joint, name)) for name in self._NAMES}

    def apply(self, changes: dict[str, float]) -> None:
        self.model.joint = replace(self.model.joint, **changes)


class _ServoPhysics(_Physics):
    """A servo rung's joint: inertia and gravity on the `ServoJoint`; damping and Coulomb are the rung's own
    `viscous_friction` / `coulomb_friction` where it has them. A change rebuilds the rung from its canonical values, so
    a rung that reads them under its reference's own symbols (LuGre) reads the new ones."""

    _TERMS: ClassVar[dict[str, str]] = {"damping_nm_s_rad": "viscous_friction", "coulomb_nm": "coulomb_friction"}

    def values(self) -> dict[str, float]:
        joint = self.model.joint
        found = {"inertia_kg_m2": joint.inertia_kg_m2, "gravity_nm": joint.gravity_nm,
                 "gravity_bottom_rad": joint.gravity_bottom_rad}
        found.update({name: float(joint.terms[term]) for name, term in self._TERMS.items() if term in joint.terms})
        return found

    def apply(self, changes: dict[str, float]) -> None:
        from robot_models.actuators.servo.integrated_servo_family import IntegratedServo  # noqa: PLC0415
        from robot_models.actuators.servo.joint_models import joint_model_of  # noqa: PLC0415

        joint = self.model.joint
        model_class = IntegratedServo[joint.rung]
        canonical = {name: value for name, value in joint.terms.items() if name in model_class.parameters}
        canonical["output_inertia"] = changes.get("inertia_kg_m2", joint.inertia_kg_m2)
        canonical.update({term: changes[name] for name, term in self._TERMS.items() if name in changes})
        rebuilt = joint_model_of(model_class(**canonical)).joint
        self.model.joint = replace(rebuilt, gravity_nm=changes.get("gravity_nm", joint.gravity_nm),
                                   gravity_bottom_rad=changes.get("gravity_bottom_rad", joint.gravity_bottom_rad))


class _MujocoPhysics(_Physics):
    """A joint of a shared MujocoWorld: its dof's damping, friction loss (Coulomb) and armature, in the world's model.
    WHY no inertia: a MuJoCo joint's inertia is the bodies' it moves (and changes with the pose of the joints past it),
    not a parameter of the joint; gravity is the world's."""

    _DOF: ClassVar[dict[str, str]] = {"damping_nm_s_rad": "dof_damping", "coulomb_nm": "dof_frictionloss",
                                      "armature_kg_m2": "dof_armature"}

    def values(self) -> dict[str, float]:
        compiled, dof = self.model.world.model, self.model.dof_address
        return {name: float(getattr(compiled, array)[dof]) for name, array in self._DOF.items()}

    def apply(self, changes: dict[str, float]) -> None:
        compiled, dof = self.model.world.model, self.model.dof_address
        for name, value in changes.items():
            getattr(compiled, self._DOF[name])[dof] = value


def _physics_of(model: Any) -> _Physics:
    from robot_models.actuators.servo.joint_models import ServoJointModel  # noqa: PLC0415  WHY lazy: import order

    if isinstance(model, RigidJointModel):
        return _RigidPhysics(model)
    if isinstance(model, ServoJointModel):
        return _ServoPhysics(model)
    if type(model).__name__ == "MujocoJointModel":  # WHY by name: importing mujoco_world imports mujoco (an extra)
        return _MujocoPhysics(model)
    return _Physics(model)


def _period_of(model: Any, period_s: float | None) -> float:
    if period_s is None:
        world = getattr(model, "world", None)
        period_s = float(world.timestep_s) if world is not None and hasattr(world, "timestep_s") else DEFAULT_PERIOD_S
    period_s = float(period_s)
    if not (math.isfinite(period_s) and period_s > 0.0):
        raise ValueError(f"period_s must be finite and > 0, got {period_s}")
    return period_s


# ---------------------------------------------------------------------------------------------- the part


@runtime_checkable
class JointModelPart(Part, Protocol):
    def read(self) -> JointState: ...

    def command(self, command: JointCommand) -> None: ...

    def settings(self) -> JointModelSettings: ...

    def configure(self, changes: JointModelSettings) -> JointModelSettings: ...


CHECK_COMMS = Utility("check_comms", "Check communication", "read the model once and report the joint that answered",
                      "query")
RESET = Utility("reset", "Reset…", "put the joint back where it was built (position, velocity, internal state) at its "
                "built parameters; the clock keeps running", "interrupts")
UTILITIES = (CHECK_COMMS, RESET)

JOINT_MODEL = Contract("joint_model", JointModelPart, JointModelSettings, JointState, JointCommand,
                       ("check_comms", "reset"))


class JointModelBehindContract(ActuatorBase):
    """A float `JointModel` behind JOINT_MODEL (build it with `joint_model_part`). `model` is the float model it holds."""

    settings_type = JointModelSettings
    command_type = JointCommand
    UTILITIES: ClassVar[tuple[Utility, ...]] = UTILITIES

    def __init__(self, model: JointModel, *, name: str = "joint", period_s: float | None = None) -> None:
        if not isinstance(model, JointModel):
            raise TypeError(f"joint_model_part wraps a robot_models.joint_model.JointModel, got {type(model).__name__}")
        super().__init__(name)
        self.model = model
        self.period_s = _period_of(model, period_s)
        self._physics = _physics_of(model)
        self._start = snapshot_joint(model)
        self._built = dict(self._physics.values())
        self._ticks = 0
        self._effort = 0.0
        self._state: JointState | None = None

    def __copy__(self) -> JointModelBehindContract:
        """An independent part over `copy.copy(model)`: the same instant, clock, effort and reset point.
        WHY: a twin whose core is pure functions forks its state with `copy.copy` (driver_moteus' FirmwareState), as
        it did the bare model; a shallow copy would push the original's model. A joint of a shared MujocoWorld copies
        to a second handle on the same world, as the bare model does."""
        fork = object.__new__(type(self))
        fork.__dict__.update(self.__dict__)
        fork.model = copy.copy(self.model)
        fork._physics = _physics_of(fork.model)
        fork._built = dict(self._built)
        return fork

    # ---- the float fast path: the same tick as an effort command, without the messages
    @property
    def position_rad(self) -> float:
        return float(self.model.position_rad)

    @position_rad.setter
    def position_rad(self, value: float) -> None:
        self.model.position_rad = float(value)
        self._state = None

    @property
    def velocity_rad_s(self) -> float:
        return float(self.model.velocity_rad_s)

    @velocity_rad_s.setter
    def velocity_rad_s(self, value: float) -> None:
        self.model.velocity_rad_s = float(value)
        self._state = None

    def step(self, torque_nm: float, dt_s: float) -> None:
        """One tick of `torque_nm`: exactly `command(JointCommand(mode="effort", feedforward_effort=torque_nm))`.
        `dt_s` must be this part's `period_s` (one clock per seam)."""
        if dt_s != self.period_s and not math.isclose(dt_s, self.period_s, rel_tol=1e-12):
            raise ValueError(f"{self.name!r} ticks every period_s {self.period_s} s, got dt {dt_s} s")
        if self._closed:
            raise RuntimeError(f"{self.name!r} is closed")
        self._push(float(torque_nm))

    def _push(self, torque_nm: float) -> None:
        self.model.step(torque_nm, self.period_s)
        self._effort = torque_nm
        self._ticks += 1
        self._state = None

    # ---- the contract
    def _read(self) -> JointState:
        if self._state is None:  # WHY cached: a read never advances the model, so two reads are the same message
            self._state = JointState(name=(self.name,), position=np.array([float(self.model.position_rad)]),
                                     velocity=np.array([float(self.model.velocity_rad_s)]),
                                     effort=np.array([self._effort]), header=Header(stamp=self._ticks * self.period_s))
        return self._state

    def _command(self, command: JointCommand) -> None:
        if command.joint != self.name:
            raise ValueError(f"{self.name!r} takes a JointCommand for joint {self.name!r}, got {command.joint!r}")
        if command.mode != "effort":
            # WHY (docs/peps/0011): a model is pushed on, never servoed; a position or velocity loop is firmware.
            raise ValueError(f"{self.name!r} is a physics model: it takes mode 'effort' (feedforward_effort = torque), "
                             f"not {command.mode!r}; a position or velocity loop belongs to the firmware twin")
        torque = command.feedforward_effort
        if command.max_effort is not None:
            torque = min(max(torque, -command.max_effort), command.max_effort)
        self._push(torque)

    def _settings(self) -> JointModelSettings:
        return JointModelSettings(**self._physics.values())

    def _apply(self, changes: dict[str, Any]) -> None:
        self._physics.apply(changes)
        self._state = None

    def _reset(self) -> None:
        restore_joint(self.model, self._start)
        if self._built:
            self._physics.apply(dict(self._built))
        self._effort = 0.0
        self._state = None

    def _check_comms(self) -> dict[str, Any]:
        values = super()._check_comms()
        return {**values, "joint": self.name, "model": type(self.model).__name__}


def joint_model_part(model: JointModel, *, name: str = "joint", period_s: float | None = None) -> JointModelBehindContract:
    """Any float `JointModel` behind JOINT_MODEL, named `name`, advancing `period_s` per command (default: a MuJoCo
    joint's world timestep, else 1 ms)."""
    return JointModelBehindContract(model, name=name, period_s=period_s)


__all__ = ["DEFAULT_PERIOD_S", "JOINT_MODEL", "JointModelBehindContract", "JointModelPart", "JointModelSettings",
           "UTILITIES", "joint_model_part"]
