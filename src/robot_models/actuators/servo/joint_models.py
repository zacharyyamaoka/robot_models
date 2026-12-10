"""The integrated servo's rungs as steppable joints: torque in, ``JointMotion`` out (docs/peps/0008).

A rung of ``IntegratedServo`` is parameters + an equation for the resisting torque ``tau_r`` (its ``model.py``). A
firmware twin needs more: a joint it can push on. This module puts each rung's ``tau_r`` on the rung's own inertia::

    output_inertia qdd = tau - tau_r(v, ...) - G sin(q - q_bottom)

integrated semi-implicitly (velocity first, then position with the new velocity), exactly as the rigid joint
(``robot_models.joint_model``) does. Friction sticks: a joint at rest stays at rest while the net torque is inside the
rung's ``static_level`` (Coulomb for M2, breakaway for M3.stribeck, Fc + mu |tau| for M3.load), and friction alone
never reverses a moving joint. LuGre (M3.lugre) sticks through its own bristle state, so it is integrated as written.

    from robot_models import IntegratedServo

    stribeck = IntegratedServo.m3.stribeck(output_inertia=0.02, gear_ratio=10.0, coulomb_friction=0.1,
                                           viscous_friction=0.03, breakaway_torque=0.25, stribeck_velocity=0.05)
    joint = stribeck.joint_model(gravity_nm=0.4)    # a ServoJointModel: satisfies robot_models.joint_model.JointModel
    joint.step(0.3, 0.001)                           # torque [N.m], dt [s]
    print(joint.position_rad, joint.velocity_rad_s)

The pure core is ``step_servo_joint(joint, motion, torque_nm, dt_s, friction_state)``; ``ServoJointModel`` is the thin
mutable shell a twin holds. Steppable: every rung with reference physics (``STEPPABLE``). M5.dcmotor is MuJoCo's own
electrics (no ``model.py``): run it as a joint of a ``robot_models.mujoco_world.MujocoWorld``. The rungs above M4.ripple
declare their equations but carry no reference physics here, so they raise ``NotSteppable`` rather than fake a step.

WHY a separate module and not a method in each rung folder: the rung folders are byte-pinned copies of robotparts'
published definitions (actuators/rungs/README.md); this reads their ``torque`` and ``static_level`` and adds the joint.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field, replace
from functools import cache
from types import ModuleType
from typing import Any

from robot_models.joint_model import JointMotion, JointSnapshot
from robot_models.model_family import PACKAGE, Model, _load

STEPPABLE = ("M0.ideal", "M1.datasheet", "M2.coulomb_viscous", "M3.stribeck", "M3.load", "M3.lugre", "M4.ripple")
"""The rungs that step: each has a ``model.py`` the joint can run."""


class NotSteppable(Exception):
    """A rung that cannot be stepped here, and why."""


@dataclass(frozen=True)
class ServoJoint:
    """One rung on a joint: its key, its reference code folder, its terms (SI, by the names its ``model.py`` reads), the
    joint's inertia and ratio, and a gravity torque (amplitude and the angle where it is zero and stable)."""

    rung: str
    code: str
    terms: Mapping[str, Any] = field(default_factory=dict)
    inertia_kg_m2: float = 0.01
    gear_ratio: float = 1.0
    gravity_nm: float = 0.0
    gravity_bottom_rad: float = 0.0

    def __post_init__(self) -> None:
        for name in ("inertia_kg_m2", "gear_ratio"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and > 0, got {value}")
        if not math.isfinite(self.gravity_nm) or self.gravity_nm < 0.0:
            raise ValueError(f"gravity_nm must be finite and >= 0, got {self.gravity_nm}")


@cache
def _rung_module(code: str) -> ModuleType:
    """The rung's model.py, run from its text, stdlib math (model_family._load: no __pycache__ beside pinned bytes)."""
    return _load(PACKAGE / code / "model.py", f"robot_models_joint_rung_{code.rsplit('/', 1)[-1]}")


def _inputs(joint: ServoJoint, motion: JointMotion, velocity: float, torque_nm: float, dt_s: float) -> dict[str, float]:
    # WHY tau_load = the applied torque: M3.load's load is the torque the part transmits, which at the output is the
    # torque the drive applies. theta_rotor = gear_ratio * q: M4.ripple is locked to the rotor angle.
    return {"v": velocity, "tau_load": torque_nm, "theta_rotor": joint.gear_ratio * motion.position_rad, "dt": dt_s}


def step_servo_joint(joint: ServoJoint, motion: JointMotion, torque_nm: float, dt_s: float,
                     friction_state: Mapping[str, float] | None = None) -> tuple[JointMotion, dict[str, float]]:
    """The motion ``dt_s`` later under a constant applied ``torque_nm``, and the rung's friction state (LuGre's bristle
    deflection ``z``; empty for the others). Pure: returns new values, never changes its inputs."""

    rung = _rung_module(joint.code)
    resisting: Callable = rung.torque
    q, v = motion.position_rad, motion.velocity_rad_s
    gravity = joint.gravity_nm * math.sin(q - joint.gravity_bottom_rad)
    static: Callable | None = getattr(rung, "static_level", None)
    if static is None:  # M0 (nothing resists) and LuGre (its bristles stick): integrate as written
        tau_r, state = resisting(joint.terms, _inputs(joint, motion, v, torque_nm, dt_s), dict(friction_state or {}), dt_s)
        v_new = v + (torque_nm - gravity - tau_r) / joint.inertia_kg_m2 * dt_s
        return JointMotion(q + v_new * dt_s, v_new), state
    inputs = _inputs(joint, motion, v, torque_nm, dt_s)
    level = static(joint.terms, inputs, friction_state)
    tau_r, state = resisting(joint.terms, inputs, dict(friction_state or {}), dt_s)
    # The torque on the joint besides the friction level: at rest tau_r is only the position-locked part (ripple),
    # sign(0) being 0; moving, it is tau_r less the level at v -> 0+ (the viscous part, Stribeck's drop).
    drive = torque_nm - gravity - (tau_r - level * ((v > 0) - (v < 0)))
    if v == 0.0:
        if abs(drive) <= level:
            return JointMotion(q, 0.0), state
        net = drive - math.copysign(level, drive)
    else:
        net = torque_nm - gravity - tau_r
    v_new = v + net / joint.inertia_kg_m2 * dt_s
    # WHY: friction alone cannot reverse a joint; a velocity it would carry across zero stops there (as the rigid joint).
    if v != 0.0 and level > 0.0 and v_new * v < 0.0 and abs(drive) <= level:
        v_new = 0.0
    return JointMotion(q + v_new * dt_s, v_new), state


# WHY the rigid joint's defaults for a rung named by key (0.8.0, the inner seam): ``joint_model_of("M0.ideal")`` is the
# servo ladder's bottom rung on the same 0.01 kg.m2 joint ``RigidJointModel()`` is, so the two swap behind JOINT_MODEL.
RUNG_DEFAULTS = {"output_inertia": 0.01, "gear_ratio": 1.0}


def joint_model_of(model: Model | str, *, parameters: Mapping[str, float] | None = None, gravity_nm: float = 0.0,
                   gravity_bottom_rad: float = 0.0, position_rad: float = 0.0,
                   velocity_rad_s: float = 0.0) -> ServoJointModel:
    """A fitted or stated rung instance (``IntegratedServo.m3.stribeck(...)``) as a ``ServoJointModel``; or a rung's key
    (``"M2.coulomb_viscous"``) with its ``parameters`` by canonical name, inertia and gear ratio defaulting to
    ``RUNG_DEFAULTS`` (a rung that needs more says which, TypeError)."""

    if isinstance(model, str):
        from robot_models.actuators.servo.integrated_servo_family import IntegratedServo  # noqa: PLC0415  WHY lazy: it imports this module

        model = IntegratedServo[model](**{**RUNG_DEFAULTS, **dict(parameters or {})})
    elif parameters is not None:
        raise TypeError("parameters go with a rung key; a rung instance already holds its values")
    key = getattr(model, "key", type(model).__name__)
    if key not in STEPPABLE or not model.runnable():
        why = ("MuJoCo's own DC-motor electrics, no reference physics here: step it as a joint of a "
               "robot_models.mujoco_world.MujocoWorld") if key == "M5.dcmotor" else \
            "declared, no reference physics here (no model.py)"
        raise NotSteppable(f"{key} cannot step: {why}")
    values = model.values()
    joint = ServoJoint(rung=key, code=model.code, terms=type(model)._reference_terms(values),
                       inertia_kg_m2=float(values["output_inertia"]), gear_ratio=float(values["gear_ratio"]),
                       gravity_nm=gravity_nm, gravity_bottom_rad=gravity_bottom_rad)
    return ServoJointModel(joint, position_rad=position_rad, velocity_rad_s=velocity_rad_s)


class ServoJointModel:
    """``step_servo_joint`` behind the ``JointModel`` protocol: holds a ``ServoJoint``, the current ``JointMotion`` and
    the rung's friction state."""

    def __init__(self, joint: ServoJoint, position_rad: float = 0.0, velocity_rad_s: float = 0.0):
        self.joint = joint
        self.motion = JointMotion(float(position_rad), float(velocity_rad_s))
        self.friction_state: dict[str, float] = {}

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
        self.motion, self.friction_state = step_servo_joint(self.joint, self.motion, torque_nm, dt_s,
                                                            self.friction_state)

    def snapshot(self) -> JointSnapshot:
        """The motion and the rung's friction state (LuGre's bristle deflection): ``restore`` brings both back."""
        return JointSnapshot(self.motion.position_rad, self.motion.velocity_rad_s,
                             tuple(sorted(self.friction_state.items())))

    def restore(self, snapshot: JointSnapshot) -> None:
        self.motion = snapshot.motion
        self.friction_state = dict(snapshot.internal)

    def __repr__(self) -> str:
        return f"ServoJointModel({self.joint.rung}, {self.motion!r})"


__all__ = ["RUNG_DEFAULTS", "STEPPABLE", "NotSteppable", "ServoJoint", "ServoJointModel", "joint_model_of", "step_servo_joint"]
