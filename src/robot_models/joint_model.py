"""The rigid joint a firmware twin drives: data types, one pure step, and a thin mutable shell. Stdlib only.

One rigid inertia on a hinge, in output units (rad, rad/s, N.m)::

    J qdd = tau - b qd - Fc sign(qd) - G sin(q - q_bottom)

integrated semi-implicitly (velocity first, then position with the new velocity). Coulomb friction sticks: a joint at
rest stays at rest while the net torque is inside +-Fc, and a velocity that would cross zero under friction stops at
zero (it never reverses).

    from robot_models.joint_model import JointMotion, RigidJoint, step_rigid_joint

    joint = RigidJoint(inertia_kg_m2=0.01, damping_nm_s_rad=0.05, coulomb_nm=0.02)
    motion = JointMotion()                                  # at rest at 0 rad
    motion = step_rigid_joint(joint, motion, 0.3, 0.001)    # a new JointMotion; the old one is unchanged

``RigidJointModel`` is the same physics behind the protocol a device's firmware twin needs (``JointModel``:
``position_rad``, ``velocity_rad_s``, ``step(torque_nm, dt_s)``), e.g. driver_moteus' ``FirmwareTwin``.

WHY "model", not "plant" (Zach, 2026-12-10: "a twin copies software, a model approximates physics"): this is the
physics side of the twin/model split, so it carries robot_models' word. ``robot_models.joint_plant`` keeps the old
names (``RigidJointPlant``, ``JointPlant``) as deprecated aliases for driver_moteus (docs/peps/0008).

WHY here and not in a driver (Zach, 2026-12-10: "it belongs to robot models not sim2real", of the physics behind a
twin): a driver's firmware twin copies what runs on the device; the world it pushes on is a model, and robot_models
holds the models. This is the first, analytical rung; the servo ladder's steppable rungs
(``robot_models.actuators.servo.joint_models``) and a joint of a shared MuJoCo world (``robot_models.mujoco_world``)
plug into the same ``JointModel`` protocol. Moved from driver_moteus ``plant.py`` (2026-12-10), behaviour unchanged;
its terms are the ones bam_rack_twin identified first (inertia, viscous damping, Coulomb, gravity), and
``RigidJoint.from_terms`` reads the ``coulomb_viscous`` friction rung's canonical names (``robot_models.actuators.rungs.coulomb_viscous``).
Reference: Siciliano et al. 2009 (``robot_models.references.SICILIANO_2009``), rigid-body joint dynamics.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, replace
from typing import Protocol, runtime_checkable


@runtime_checkable
class JointModel(Protocol):
    """What a firmware twin needs from the physical world: where the joint is, and a way to push on it."""

    position_rad: float
    velocity_rad_s: float

    def step(self, torque_nm: float, dt_s: float) -> None: ...


@dataclass(frozen=True)
class JointSnapshot:
    """Everything a joint model needs to come back to one instant: its motion and any internal state (a LuGre
    bristle deflection), as ``(name, value)`` pairs. A value: taking one never copies the model."""

    position_rad: float
    velocity_rad_s: float
    internal: tuple[tuple[str, float], ...] = ()

    @property
    def motion(self) -> JointMotion:
        return JointMotion(self.position_rad, self.velocity_rad_s)


@runtime_checkable
class ResettableJointModel(JointModel, Protocol):
    """A ``JointModel`` that can come back to an earlier instant in place: ``restore(snapshot())``.

    WHY in place and not a copy (2026-12-10, the driver migration): a part reset its joint by deep-copying the model
    at build; a joint of a shared ``MujocoWorld`` cannot be copied without copying the whole arm. Every model here
    snapshots its own state; a MuJoCo joint restores only its own dof in the shared world (docs/peps/0008)."""

    def snapshot(self) -> JointSnapshot: ...

    def restore(self, snapshot: JointSnapshot) -> None: ...


def snapshot_joint(model: JointModel) -> JointSnapshot:
    """``model.snapshot()``, or, for a model without one, its position and velocity (all a bare ``JointModel`` has)."""
    if isinstance(model, ResettableJointModel):
        return model.snapshot()
    return JointSnapshot(float(model.position_rad), float(model.velocity_rad_s))


def restore_joint(model: JointModel, snapshot: JointSnapshot) -> None:
    """``model.restore(snapshot)``, or, for a model without one, set its position and velocity."""
    if isinstance(model, ResettableJointModel):
        model.restore(snapshot)
        return
    model.position_rad, model.velocity_rad_s = snapshot.position_rad, snapshot.velocity_rad_s


def _check(name: str, value: float, *, positive: bool = False) -> None:
    if not math.isfinite(value) or (value <= 0.0 if positive else value < 0.0):
        raise ValueError(f"{name} must be finite and {'> 0' if positive else '>= 0'}, got {value}")


@dataclass(frozen=True)
class RigidJoint:
    """The joint's parameters (SI, at the output): inertia, viscous damping, Coulomb level, gravity torque amplitude and
    the angle where gravity's torque is zero and stable (``gravity_bottom_rad``)."""

    inertia_kg_m2: float = 0.01
    damping_nm_s_rad: float = 0.0
    coulomb_nm: float = 0.0
    gravity_nm: float = 0.0
    gravity_bottom_rad: float = 0.0

    def __post_init__(self) -> None:
        _check("inertia_kg_m2", self.inertia_kg_m2, positive=True)
        for name in ("damping_nm_s_rad", "coulomb_nm", "gravity_nm"):
            _check(name, getattr(self, name))

    @classmethod
    def from_terms(cls, terms: Mapping[str, float], **others: float) -> RigidJoint:
        """From a friction fit's SI terms by the ``coulomb_viscous`` rung's names (``coulomb_friction``,
        ``viscous_friction``); everything else (inertia, gravity) as keywords."""

        return cls(coulomb_nm=float(terms.get("coulomb_friction", 0.0)),
                   damping_nm_s_rad=float(terms.get("viscous_friction", 0.0)), **others)


@dataclass(frozen=True)
class JointMotion:
    """Where the joint is and how fast it turns."""

    position_rad: float = 0.0
    velocity_rad_s: float = 0.0


def step_rigid_joint(joint: RigidJoint, motion: JointMotion, torque_nm: float, dt_s: float) -> JointMotion:
    """The motion ``dt_s`` later under a constant applied ``torque_nm``. Pure: returns a new ``JointMotion``."""

    q, v = motion.position_rad, motion.velocity_rad_s
    drive = torque_nm - joint.damping_nm_s_rad * v - joint.gravity_nm * math.sin(q - joint.gravity_bottom_rad)
    friction = joint.coulomb_nm
    if v == 0.0 and abs(drive) <= friction:
        return JointMotion(position_rad=q, velocity_rad_s=0.0)
    direction = v if v != 0.0 else drive
    net = drive - math.copysign(friction, direction)
    v_new = v + net / joint.inertia_kg_m2 * dt_s
    # WHY: friction alone cannot reverse a joint; a velocity it would carry across zero stops there.
    if v != 0.0 and friction > 0.0 and (v_new * v) < 0.0 and abs(drive) <= friction:
        v_new = 0.0
    return JointMotion(position_rad=q + v_new * dt_s, velocity_rad_s=v_new)


class RigidJointModel:
    """``step_rigid_joint`` behind the ``JointModel`` protocol: holds a ``RigidJoint`` and the current ``JointMotion``.

    Keyword-compatible with driver_moteus' former ``RigidJointPlant`` dataclass (same fields, same defaults).
    """

    def __init__(self, inertia_kg_m2: float = 0.01, damping_nm_s_rad: float = 0.0, coulomb_nm: float = 0.0,
                 gravity_nm: float = 0.0, gravity_bottom_rad: float = 0.0, position_rad: float = 0.0,
                 velocity_rad_s: float = 0.0):
        self.joint = RigidJoint(inertia_kg_m2, damping_nm_s_rad, coulomb_nm, gravity_nm, gravity_bottom_rad)
        self.motion = JointMotion(float(position_rad), float(velocity_rad_s))

    @property
    def position_rad(self) -> float:
        return self.motion.position_rad

    @position_rad.setter
    def position_rad(self, value: float) -> None:
        self.motion = replace(self.motion, position_rad=float(value))

    @property
    def velocity_rad_s(self) -> float:
        return self.motion.velocity_rad_s

    @velocity_rad_s.setter
    def velocity_rad_s(self, value: float) -> None:
        self.motion = replace(self.motion, velocity_rad_s=float(value))

    def step(self, torque_nm: float, dt_s: float) -> None:
        self.motion = step_rigid_joint(self.joint, self.motion, torque_nm, dt_s)

    def snapshot(self) -> JointSnapshot:
        return JointSnapshot(self.motion.position_rad, self.motion.velocity_rad_s)

    def restore(self, snapshot: JointSnapshot) -> None:
        self.motion = snapshot.motion

    def __repr__(self) -> str:
        return f"RigidJointModel({self.joint!r}, {self.motion!r})"


__all__ = ["JointModel", "JointMotion", "JointSnapshot", "ResettableJointModel", "RigidJoint", "RigidJointModel",
           "restore_joint", "snapshot_joint", "step_rigid_joint"]
