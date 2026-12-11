"""`servo_model_from_parts`: a servo's physics as one callable, q-axis current in, the output shaft out (PEP 0015).

    from robot_msgs.control import JointCommand, JointPhysics
    from robot_models.actuators.servo import BldcMotor, Gearbox
    from robot_models.actuators.servo.servo_model import servo_model_from_parts

    motor = BldcMotor(kt=0.0636, rotor_inertia=0.32e-4)
    gearbox = Gearbox(gear_ratio=10.0, efficiency=0.97, gearbox_input_inertia=0.13e-4)
    load = JointPhysics(inertia_kg_m2=0.12, damping_nm_s_rad=0.05)

    model = servo_model_from_parts(motor, gearbox, load, name="j1")
    state = model(JointCommand.current("j1", 5.0), dt_s=0.001)
    print(state.position[0], state.effort[0])

The physics is `drivetrain.py`'s pure core, unchanged: `Drivetrain` (a motor rung then a gearbox rung, picked by ladder
key) and `step_current(drivetrain, joint, motion, current, dt)`. This module adds only what PEP 0015 step 2 asks on top:

- the load: robot_msgs `JointPhysics` at the output, read as the rigid joint, its inertia plus the rotor and gearbox
  input inertia reflected through the ratio (`gearbox.models.reflected_inertia`): `J_load + N²·(J_rotor + J_gb_in)`;
- `ServoModelFromParts`, the thin shell holding the motion: `__call__` is the `servo_model` signature
  (`interfaces/signatures.py`), so it is a `ServoModel`; `reset()` makes it a `ResettableServoModel`; and a float fast
  path for a firmware twin's hot loop (`step_current(q_axis_current, dt_s)`, `position_rad`, `velocity_rad_s`),
  because PEP 0011 measured a message pair at ~8.5 us a tick.

A direct-drive joint is the same function with no gearbox (an ideal 1:1 gearbox stands in for it). The d-axis current
makes no torque in these rungs: accepted and ignored.

WHY a callable class and a pure core under it: docs/peps/0015-the-servo-s-inner-seam-is-current-and.md (Zach: "doesn't
matter if class or function if it supprot certain things"; "mabye the model though you may want to like reset it").
"""

from __future__ import annotations

import math
from dataclasses import replace
from typing import Any

from robot_msgs.control import JointCommand, JointPhysics
from robot_msgs.sensor import JointState

from robot_models.joint_model import JointMotion, JointSnapshot, RigidJoint

from .bldc.models import MOTOR_MODELS
from .bldc.models import NOT_RUNNABLE as MOTOR_NOT_RUNNABLE
from .drivetrain import Drivetrain, step_current
from .gearbox.models import GEARBOX_MODELS, IdealGearbox, reflected_inertia
from .gearbox.models import NOT_RUNNABLE as GEARBOX_NOT_RUNNABLE

__all__ = ["ServoModelFromParts", "load_joint", "servo_model_from_parts"]

DIRECT_DRIVE = IdealGearbox(gear_ratio=1.0, gearbox_input_inertia=0.0)
"""No gearbox: a 1:1 ideal stage, which passes the rotor torque through unchanged (1.0·1.0·τ is τ, bit for bit)."""

_LOAD_FIELDS = ("inertia_kg_m2", "damping_nm_s_rad", "coulomb_nm", "gravity_nm", "gravity_bottom_rad")


def load_joint(drivetrain: Drivetrain, load: JointPhysics | RigidJoint | None) -> RigidJoint:
    """The rigid joint the drivetrain pushes: the load at the output with the rotor and gearbox input inertia
    reflected onto it. Pure.

    WHY a load WITH `armature_kg_m2` is refused: armature IS the reflected drive inertia, which the parts give here;
    taking it too would count the rotor twice. WHY an unstated field takes the `RigidJoint` default (inertia 0.01):
    `SteppedRigidJoint` reads `JointPhysics` the same way."""
    if load is None:
        base = RigidJoint()
    elif isinstance(load, RigidJoint):
        base = load
    elif isinstance(load, JointPhysics):
        if load.armature_kg_m2 is not None:
            raise ValueError("a servo model reflects the rotor and gearbox inertia itself: give the load without "
                             f"armature_kg_m2 (got {load.armature_kg_m2})")
        base = RigidJoint(**{name: float(getattr(load, name)) for name in _LOAD_FIELDS
                             if getattr(load, name) is not None})
    else:
        raise TypeError(f"a servo model's load is robot_msgs JointPhysics or a RigidJoint, got {type(load).__name__}")
    reflected = reflected_inertia(drivetrain.gearbox, drivetrain.motor.rotor_inertia)
    return replace(base, inertia_kg_m2=base.inertia_kg_m2 + reflected)


def _q_axis_current(command: JointCommand, name: str) -> float:
    if command.mode != "current":
        raise ValueError(f"{name!r} is a servo model: it takes mode 'current' (q_axis_current, A), not "
                         f"{command.mode!r}; a torque or position loop belongs to the firmware twin (PEP 0015)")
    return command.q_axis_current


class ServoModelFromParts:
    """The `servo_model` signature in stepped mode over `drivetrain.step_current`: the drivetrain and the joint are bound
    at build; the current and the clock go to `__call__`. `reset` puts the built motion back. `copy.copy` forks it
    (the motion is an immutable value), as a firmware twin's state forks its model."""

    def __init__(self, drivetrain: Drivetrain, joint: RigidJoint, *, name: str = "joint", position_rad: float = 0.0,
                 velocity_rad_s: float = 0.0):
        if not (math.isfinite(position_rad) and math.isfinite(velocity_rad_s)):
            raise ValueError("the built position and velocity must be finite")
        self.drivetrain, self.joint, self.name = drivetrain, joint, name
        self._built = JointMotion(float(position_rad), float(velocity_rad_s))
        self.motion = self._built

    def __call__(self, current: JointCommand, /, *, dt_s: float) -> JointState:
        q_axis_current = _q_axis_current(current, self.name)
        # the output torque this tick applies: the number drivetrain.step_current pushes, read before it steps
        effort_nm = self.drivetrain.output_torque(q_axis_current, self.motion.velocity_rad_s)
        self.step_current(q_axis_current, dt_s)
        return JointState(name=(self.name,), position=[self.motion.position_rad],
                          velocity=[self.motion.velocity_rad_s], effort=[effort_nm])

    def step_current(self, q_axis_current: float, dt_s: float) -> None:
        """The float fast path: one tick under `q_axis_current` (A), no message built and no torque read back (WHY:
        the twin reports the board's own torque; computing it here would double the tick's cost)."""
        self.motion = step_current(self.drivetrain, self.joint, self.motion, q_axis_current, dt_s)

    @property
    def position_rad(self) -> float:
        return self.motion.position_rad

    @property
    def velocity_rad_s(self) -> float:
        return self.motion.velocity_rad_s

    def reset(self) -> None:
        """Back where it was built: the built position and velocity."""
        self.motion = self._built

    def snapshot(self) -> JointSnapshot:
        return JointSnapshot(self.motion.position_rad, self.motion.velocity_rad_s)

    def restore(self, snapshot: JointSnapshot) -> None:
        self.motion = snapshot.motion

    def __repr__(self) -> str:
        return f"ServoModelFromParts({self.drivetrain!r}, {self.joint!r}, {self.motion!r})"


def _rung(models: dict[str, type], not_runnable: dict[str, str], part: Any, key: str, kind: str) -> Any:
    if isinstance(part, tuple(models.values())):
        return part  # a rung already built (plain numbers)
    if key not in models:
        why = not_runnable.get(key, f"not a {kind} ladder key: {sorted(models)}")
        raise ValueError(f"{kind} model {key!r} does not run here: {why}")
    return models[key].from_part(part)


def servo_model_from_parts(motor: Any, gearbox: Any = None, load: JointPhysics | RigidJoint | None = None, *,
                           name: str = "joint", motor_model: str = "M0.ideal", gearbox_model: str = "M1.datasheet",
                           position_rad: float = 0.0, velocity_rad_s: float = 0.0) -> ServoModelFromParts:
    """One `ServoModel` from a motor, an optional gearbox and the load at the output.

    `motor` / `gearbox`: a rung already built from plain numbers (`IdealMotor(kt=..., rotor_inertia=...)`,
    `IdealGearbox` / `DatasheetGearbox`), or a datasheet (a bound `BldcMotor` / `Gearbox`, or a robotparts datasheet),
    bound to the rung named by `motor_model` / `gearbox_model` (`Drivetrain.from_parts`' defaults). `gearbox=None`:
    direct drive. `load`: robot_msgs `JointPhysics` (None = the default `RigidJoint`), without armature."""
    motor_rung = _rung(MOTOR_MODELS, MOTOR_NOT_RUNNABLE, motor, motor_model, "motor")
    gearbox_rung = DIRECT_DRIVE if gearbox is None else _rung(GEARBOX_MODELS, GEARBOX_NOT_RUNNABLE, gearbox,
                                                              gearbox_model, "gearbox")
    drivetrain = Drivetrain(motor_rung, gearbox_rung)
    return ServoModelFromParts(drivetrain, load_joint(drivetrain, load), name=name, position_rad=position_rad,
                               velocity_rad_s=velocity_rad_s)
