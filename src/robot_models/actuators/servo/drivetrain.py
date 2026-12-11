"""Current in, joint out: a motor rung and a gearbox rung, composed as data and run as pure functions (PEP 0015).

The FOC drive commands a q-axis current, not a torque. Today every joint model takes `step(torque_nm, dt_s)` and the
drive's twin multiplies by ITS OWN belief of kt before it pushes (driver_moteus firmware_twin.advance_to), so the motor's
physics never runs. PEP 0015 moves the servo's inner seam to current; this module is its pure core:

    from robot_models.actuators.servo import BldcMotor, Gearbox
    from robot_models.actuators.servo.drivetrain import Drivetrain, step_current
    from robot_models.joint_model import JointMotion, RigidJoint

    drivetrain = Drivetrain.from_parts(BldcMotor(kt=0.0636, rotor_inertia=0.32e-4),
                                       Gearbox(gear_ratio=10.0, efficiency=0.97, gearbox_input_inertia=0.13e-4))
    motion = step_current(drivetrain, RigidJoint(inertia_kg_m2=0.12), JointMotion(), 5.0, 0.001)   # 5 A for 1 ms
    drivetrain.current_for(3.0, 1.0)   # the feedforward current for 3 N·m out at 1 rad/s

`Drivetrain` holds two rungs (data); `output_torque` and `current_for` are the forward map and its inverse. The joint
keeps the inertia: rotor and gearbox inertia belong in the joint's (`compose.output_inertia`), never counted here.

WHY current in (Zach, Daily Note 2026-12-11; PEP 0015): "the physical model for an FOC driver I think should actually
be Current in... the driver cannot directly control torque right? in the simplest then model you find torque by just
multiple by its torque constant but I think you can do much more complex things possibily."
WHY data + pure functions, no wrapper class around a joint (PEP 0015, Zach's point 5): "with funcitonal programming goal
is to stop using so many wrapper and just compose at run time". `JointModel.step(torque)` is untouched.
WHY rungs chosen by name (Zach, same note): "you need to kinda like has a bunch of named models that it can switch
between ... you are basically just swithcing what you pass in".

Not here yet (PEP 0015 step 2, after robot_msgs' `JointCommand` mode "current", step 1): the `servo_model` signature,
the `ServoModel` protocol and `servo_model_from_parts`; they compose these same functions.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from robot_models.joint_model import JointMotion, RigidJoint, step_rigid_joint

from .bldc.models import MOTOR_MODELS, MotorModel, current_for_torque, motor_torque
from .gearbox.models import GEARBOX_MODELS, GearboxModel, gearbox_torque, input_torque_for


@dataclass(frozen=True)
class Drivetrain:
    """A motor rung then a gearbox rung: q-axis current in, output torque out (and the inverse)."""

    motor: MotorModel
    gearbox: GearboxModel

    @classmethod
    def from_parts(cls, motor: Any, gearbox: Any, *, motor_model: str = "M0.ideal",
                   gearbox_model: str = "M1.datasheet") -> Drivetrain:
        """Both rungs from their parts (robotparts datasheets or bound `BldcMotor` / `Gearbox`), picked by ladder key.

        WHY these defaults: the highest rungs the pendulum's JMC 60ASM200 and AD60 datasheets fill (the motor states no
        friction, so its M1 equals M0; the box states its efficiency, read at M1)."""
        return cls(MOTOR_MODELS[motor_model].from_part(motor), GEARBOX_MODELS[gearbox_model].from_part(gearbox))

    def output_torque(self, current_a: Any, output_velocity_rad_s: Any = 0.0) -> Any:
        """Output torque [N·m] for a q-axis current amplitude at an output speed: gearbox_torque(motor_torque(i))."""
        rotor_torque = motor_torque(self.motor, current_a, self.gearbox.gear_ratio * output_velocity_rad_s)
        return gearbox_torque(self.gearbox, rotor_torque, output_velocity_rad_s)

    def current_for(self, output_torque_nm: Any, output_velocity_rad_s: Any = 0.0) -> Any:
        """The q-axis current amplitude [A] that delivers `output_torque_nm` at the output turning at ω_out: the
        feedforward current."""
        rotor_torque = input_torque_for(self.gearbox, output_torque_nm, output_velocity_rad_s)
        return current_for_torque(self.motor, rotor_torque, self.gearbox.gear_ratio * output_velocity_rad_s)


def step_current(drivetrain: Drivetrain, joint: RigidJoint, motion: JointMotion, current_a: float,
                 dt_s: float) -> JointMotion:
    """The joint's motion `dt_s` later under a constant q-axis current: the drivetrain's output torque at the current
    speed, then the rigid joint's own step (`step_rigid_joint`). Pure: new values out, inputs untouched.

    PEP 0015's ruler holds here: with N = 1 and η = 1 this is exactly `step_rigid_joint` driven with kt·i."""
    torque = drivetrain.output_torque(current_a, motion.velocity_rad_s)
    return step_rigid_joint(joint, motion, torque, dt_s)


__all__ = ["Drivetrain", "step_current"]
