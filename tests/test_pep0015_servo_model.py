"""PEP 0015 step 2, the ruler (frozen before the build): the servo's inner seam is current.

- `servo_model(current: JointCommand, /, *, dt_s) -> JointState` is a signature; `ServoModel` / `ResettableServoModel`
  are runtime-checkable callback protocols that a class and a `functools.partial`'d function both satisfy.
- M0 parts (the drivetrain's, `bldc/models.py` / `gearbox/models.py`): `motor_torque` = kt * Iq,
  `gearbox_torque` = N * eta * tau while driving.
- `servo_model_from_parts(motor, gearbox, load)`: at N = 1, eta = 1, J_rotor = 0 it moves EXACTLY like
  `SteppedRigidJoint` driven with effort kt * Iq, over a command sequence.
- A mode other than "current" is refused with ValueError.
"""

from __future__ import annotations

import copy
import functools

import pytest
from robot_msgs.control import JointCommand, JointPhysics
from robot_msgs.sensor import JointState

from robot_models.actuators.servo import BldcMotor, Gearbox
from robot_models.actuators.servo.bldc.models import IdealMotor, motor_torque
from robot_models.actuators.servo.gearbox.models import DatasheetGearbox, IdealGearbox, gearbox_torque
from robot_models.actuators.servo.servo_model import servo_model_from_parts
from robot_models.interfaces.signatures import (
    ResettableServoModel,
    ServoModel,
    SteppedRigidJoint,
    block_of_signature,
    conforms,
    servo_model,
)

pytestmark = pytest.mark.ruler

LOAD = JointPhysics(inertia_kg_m2=0.02, damping_nm_s_rad=0.05, coulomb_nm=0.03, gravity_nm=0.4,
                    gravity_bottom_rad=0.1)
KT = 0.11
# a sequence of q-axis currents (A) that starts the joint from rest, reverses it through friction and lets it settle
CURRENTS = [0.0, 0.1, 2.0, 2.0, 5.0, -1.0, -6.0, -6.0, 0.3, 0.0, 0.0, 3.3, -0.2] * 40
DT_S = 0.001


# --------------------------------------------------------------------------------------------- the signature


def test_servo_model_is_a_signature_current_in_joint_state_out():
    block = block_of_signature(servo_model)
    assert [(port.name, port.type) for port in block.inputs] == [("current", JointCommand)]
    assert block.outputs[0].type is JointState
    assert block.clock is not None and block.clock.name == "dt_s"
    assert block.settings == ()


def test_the_built_class_conforms_and_is_a_resettable_servo_model():
    model = servo_model_from_parts(IdealMotor(kt=KT, rotor_inertia=0.0), None, LOAD)
    assert conforms(type(model), servo_model)
    assert isinstance(model, ServoModel)
    assert isinstance(model, ResettableServoModel)


def test_a_partial_function_conforms_and_is_a_servo_model_but_not_a_resettable_one():
    def torque_only(current: JointCommand, /, *, dt_s: float, kt: float) -> JointState:
        torque = kt * current.q_axis_current
        return JointState(name=(current.joint,), position=[0.0], velocity=[0.0], effort=[torque])

    bound = functools.partial(torque_only, kt=KT)
    assert conforms(bound, servo_model)
    assert isinstance(bound, ServoModel)
    assert not isinstance(bound, ResettableServoModel)
    assert bound(JointCommand.current("j", 2.0), dt_s=DT_S).effort[0] == pytest.approx(0.22)


def test_a_function_with_the_wrong_port_does_not_conform():
    def effort_in(command: float, /, *, dt_s: float) -> JointState: ...

    assert not conforms(effort_in, servo_model)


# --------------------------------------------------------------------------------------------- the M0 parts


def test_motor_torque_is_kt_times_iq():
    assert motor_torque(IdealMotor(kt=KT, rotor_inertia=0.0), 3.0, 12.0) == KT * 3.0
    assert motor_torque(IdealMotor(kt=KT, rotor_inertia=0.0), -2.0, 0.0) == KT * -2.0


def test_gearbox_torque_is_ratio_times_efficiency_times_torque():
    gearbox = DatasheetGearbox(gear_ratio=9.0, gearbox_input_inertia=0.0, efficiency=0.9)
    assert gearbox_torque(gearbox, 0.5, 1.0) == pytest.approx(9.0 * 0.9 * 0.5, rel=1e-15)


def test_the_servo_model_reads_the_datasheet_types():
    model = servo_model_from_parts(BldcMotor(kt=0.2, rotor_inertia=3e-5),
                                   Gearbox(gear_ratio=6.0, efficiency=0.95, gearbox_input_inertia=1e-6), LOAD)
    assert (model.drivetrain.motor.kt, model.drivetrain.motor.rotor_inertia) == (0.2, 3e-5)
    assert (model.drivetrain.gearbox.gear_ratio, model.drivetrain.gearbox.efficiency) == (6.0, 0.95)
    assert model.joint.inertia_kg_m2 == pytest.approx(0.02 + 36.0 * (3e-5 + 1e-6), rel=1e-15)
    with pytest.raises(ValueError, match="kt"):
        servo_model_from_parts(BldcMotor(rotor_inertia=3e-5), None, LOAD)


# ------------------------------------------------------------------------------------------ the composed model


def _rigid_run(physics):
    joint = SteppedRigidJoint(physics=physics, name="j")
    return [joint(JointCommand(joint="j", mode="effort", feedforward_effort=KT * current), dt_s=DT_S)
            for current in CURRENTS]


def _servo_run(model):
    return [model(JointCommand.current("j", current), dt_s=DT_S) for current in CURRENTS]


def _trace(states):
    return [(s.position[0], s.velocity[0], s.effort[0]) for s in states]


@pytest.mark.parametrize("gearbox", [None, IdealGearbox(gear_ratio=1.0, gearbox_input_inertia=0.0),
                                     DatasheetGearbox(gear_ratio=1.0, gearbox_input_inertia=0.0, efficiency=1.0)])
def test_an_m0_servo_at_unit_ratio_moves_exactly_like_the_rigid_joint_driven_with_kt_iq(gearbox):
    model = servo_model_from_parts(IdealMotor(kt=KT, rotor_inertia=0.0), gearbox, LOAD, name="j")
    expected = _trace(_rigid_run(LOAD))
    actual = _trace(_servo_run(model))
    assert actual == expected  # exactly, not approximately
    assert any(abs(p) > 1e-3 for p, _, _ in actual)  # it really moved


def test_reflected_inertia_and_output_torque_through_a_gearbox():
    # WHY efficiency 1 here: the drivetrain's M1 gearbox loses N·tau/eta when back-driven, which a rigid joint
    # driven with one fixed N·eta·kt·i cannot copy; efficiency is held by the test above.
    motor, gearbox = IdealMotor(kt=KT, rotor_inertia=2e-5), IdealGearbox(gear_ratio=10.0, gearbox_input_inertia=0.0)
    model = servo_model_from_parts(motor, gearbox, LOAD, name="j")
    reflected = JointPhysics(inertia_kg_m2=0.02 + 10.0 ** 2 * 2e-5, damping_nm_s_rad=0.05, coulomb_nm=0.03,
                             gravity_nm=0.4, gravity_bottom_rad=0.1)
    rigid = SteppedRigidJoint(physics=reflected, name="j")
    for current in CURRENTS[:200]:
        got = model(JointCommand.current("j", current), dt_s=DT_S)
        want = rigid(JointCommand(joint="j", mode="effort", feedforward_effort=10.0 * KT * current), dt_s=DT_S)
        assert got.effort[0] == pytest.approx(want.effort[0], rel=1e-12, abs=1e-15)
        assert got.position[0] == pytest.approx(want.position[0], rel=1e-9, abs=1e-15)


def test_reset_puts_the_built_state_back():
    model = servo_model_from_parts(IdealMotor(kt=KT, rotor_inertia=0.0), None, LOAD, name="j")
    first = _trace(_servo_run(model))
    model.reset()
    assert _trace(_servo_run(model)) == first


def test_a_copy_steps_independently():
    model = servo_model_from_parts(IdealMotor(kt=KT, rotor_inertia=0.0), None, LOAD, name="j")
    model(JointCommand.current("j", 4.0), dt_s=DT_S)
    fork = copy.copy(model)
    fork(JointCommand.current("j", 4.0), dt_s=DT_S)
    assert fork.position_rad != model.position_rad


@pytest.mark.parametrize("command", [
    JointCommand.effort("j", 0.3),
    JointCommand.limp("j"),
    JointCommand.heat("j", 0.5),
])
def test_a_mode_other_than_current_is_refused(command):
    model = servo_model_from_parts(IdealMotor(kt=KT, rotor_inertia=0.0), None, LOAD, name="j")
    with pytest.raises(ValueError, match="current"):
        model(command, dt_s=DT_S)
    assert model.position_rad == 0.0 and model.velocity_rad_s == 0.0


def test_a_rung_that_does_not_run_is_refused_with_why():
    with pytest.raises(ValueError, match="M5.dcmotor"):
        servo_model_from_parts(BldcMotor(kt=KT, rotor_inertia=0.0), None, LOAD, motor_model="M5.dcmotor")


def test_a_load_with_armature_is_refused():
    with pytest.raises(ValueError, match="armature"):
        servo_model_from_parts(IdealMotor(kt=KT, rotor_inertia=0.0), None,
                               JointPhysics(inertia_kg_m2=0.02, armature_kg_m2=0.001))


def test_the_fast_path_moves_exactly_like_the_message_path():
    by_message = servo_model_from_parts(IdealMotor(kt=KT, rotor_inertia=1e-5),
                                        IdealGearbox(gear_ratio=6.0, gearbox_input_inertia=0.0), LOAD, name="j")
    by_float = copy.copy(by_message)
    for current in CURRENTS:
        state = by_message(JointCommand.current("j", current), dt_s=DT_S)
        by_float.step_current(current, DT_S)
        assert (by_float.position_rad, by_float.velocity_rad_s) == (state.position[0], state.velocity[0])
