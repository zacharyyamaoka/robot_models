"""robot_models.actuators.servo.joint_models: the servo ladder's rungs as steppable joint models (docs/peps/0008).

Each rung a firmware twin would push on (M0 ideal .. M4 ripple) builds, from the family's own Model instance, a
``JointModel``: torque in, ``JointMotion`` out, one ``step(torque, dt)``. The oracles are closed forms and the physics'
invariants (semi-implicit Euler, a breakaway band, a load-widened stick band, LuGre's pre-sliding), plus the independent
rigid joint (tests/test_joint_model.py) for the rung it shares terms with. A rung that cannot step says so.
"""

from __future__ import annotations

import math

import pytest

from robot_models import IntegratedServo
from robot_models.actuators.servo.joint_models import (
    STEPPABLE,
    NotSteppable,
    ServoJoint,
    ServoJointModel,
    joint_model_of,
    step_servo_joint,
)
from robot_models.joint_model import JointModel, JointMotion, RigidJoint, step_rigid_joint

INERTIA, RATIO = 0.02, 10.0
M0 = IntegratedServo.m0.ideal(output_inertia=INERTIA, gear_ratio=RATIO)
M2 = IntegratedServo.m2.coulomb_viscous(output_inertia=INERTIA, gear_ratio=RATIO, coulomb_friction=0.1,
                                        viscous_friction=0.03)
M3_STRIBECK = IntegratedServo.m3.stribeck(output_inertia=INERTIA, gear_ratio=RATIO, coulomb_friction=0.1,
                                          viscous_friction=0.03, breakaway_torque=0.25, stribeck_velocity=0.05)
M3_LOAD = IntegratedServo.m3.load(output_inertia=INERTIA, gear_ratio=RATIO, coulomb_friction=0.1,
                                  viscous_friction=0.0, friction_load_coefficient=0.5)
M3_LUGRE = IntegratedServo.m3.lugre(output_inertia=INERTIA, gear_ratio=RATIO, coulomb_friction=0.1,
                                    viscous_friction=0.01, breakaway_torque=0.25, stribeck_velocity=0.05,
                                    sigma0=1e4, sigma1=10.0)
M4_RIPPLE = IntegratedServo.m4.ripple(output_inertia=INERTIA, gear_ratio=RATIO, coulomb_friction=0.0,
                                      viscous_friction=0.0,
                                      harmonics=[{"rotor_harmonic": 1, "amplitude": 0.05, "phase": 0.0}])


def test_the_steppable_rungs_are_the_ones_with_reference_physics():
    assert set(STEPPABLE) == {"M0.ideal", "M1.datasheet", "M2.coulomb_viscous", "M3.stribeck", "M3.load", "M3.lugre",
                              "M4.ripple"}


@pytest.mark.parametrize("model", [M0, M2, M3_STRIBECK, M3_LOAD, M3_LUGRE, M4_RIPPLE], ids=lambda m: m.key)
def test_every_steppable_rung_builds_a_joint_model_from_its_family_instance(model):
    joint_model = model.joint_model()
    assert isinstance(joint_model, JointModel)
    assert isinstance(joint_model, ServoJointModel) and joint_model.joint.rung == model.key
    assert joint_model.step(0.5, 0.001) is None
    assert joint_model.velocity_rad_s > 0.0  # 0.5 N.m beats every rung's friction here
    assert joint_model.joint == joint_model_of(model).joint


def test_m0_ideal_is_semi_implicit_euler_on_the_stated_inertia_exactly():
    joint, motion, dt, torque = M0.joint_model().joint, JointMotion(), 0.001, 0.3
    for n in range(1, 101):
        motion, _ = step_servo_joint(joint, motion, torque, dt)
        accel = torque / INERTIA
        assert motion.velocity_rad_s == pytest.approx(n * accel * dt, rel=1e-12)
        assert motion.position_rad == pytest.approx(accel * dt * dt * n * (n + 1) / 2, rel=1e-12)


def test_m2_coulomb_viscous_steps_exactly_like_the_rigid_joint_with_the_same_terms():
    servo = M2.joint_model(gravity_nm=0.4, gravity_bottom_rad=0.2).joint
    rigid = RigidJoint.from_terms(M2.values(), inertia_kg_m2=INERTIA, gravity_nm=0.4, gravity_bottom_rad=0.2)
    servo_motion = rigid_motion = JointMotion(position_rad=0.7)
    state = None
    for k in range(3000):
        torque = 0.6 * math.sin(k * 0.004)
        servo_motion, state = step_servo_joint(servo, servo_motion, torque, 0.001, state)
        rigid_motion = step_rigid_joint(rigid, rigid_motion, torque, 0.001)
        assert servo_motion.position_rad == pytest.approx(rigid_motion.position_rad, rel=1e-9, abs=1e-12)
        assert servo_motion.velocity_rad_s == pytest.approx(rigid_motion.velocity_rad_s, rel=1e-9, abs=1e-12)


def test_m3_stribeck_holds_up_to_breakaway_not_just_coulomb():
    joint = M3_STRIBECK.joint_model().joint
    for torque in (0.11, 0.2, 0.25, -0.25):  # above Coulomb (0.1), inside breakaway (0.25): stuck
        assert step_servo_joint(joint, JointMotion(), torque, 0.001)[0] == JointMotion()
    moved, _ = step_servo_joint(joint, JointMotion(), 0.26, 0.001)
    assert moved.velocity_rad_s == pytest.approx((0.26 - 0.25) / INERTIA * 0.001, rel=1e-12)


def test_m3_load_widens_the_stick_band_with_the_transmitted_torque():
    # level = Fc + mu |tau|: stuck while |tau| <= Fc / (1 - mu) = 0.2, the rigid joint would slip past 0.1
    joint = M3_LOAD.joint_model().joint
    assert step_servo_joint(joint, JointMotion(), 0.19, 0.001)[0] == JointMotion()
    assert step_servo_joint(joint, JointMotion(), 0.2, 0.001)[0] == JointMotion()
    assert step_servo_joint(joint, JointMotion(), 0.21, 0.001)[0].velocity_rad_s > 0.0


def test_m3_lugre_creeps_a_bounded_presliding_distance_below_breakaway_and_carries_bristle_state():
    joint_model = M3_LUGRE.joint_model()
    for _ in range(2000):
        joint_model.step(0.15, 0.0005)  # under breakaway: bristles deflect, no gross slide
    assert 0.0 < joint_model.position_rad < 0.15 / 1e4 * 3  # ~tau / sigma0, never sliding away
    assert "z" in joint_model.friction_state
    for _ in range(2000):
        joint_model.step(0.6, 0.0005)  # past breakaway: it slides
    assert joint_model.velocity_rad_s > 1.0


def test_m4_ripple_pushes_a_frictionless_rotor_toward_its_detent():
    # tau_r = A sin(N theta_rotor) with theta_rotor = gear_ratio * q: at q = 0.05 the joint feels -A sin(0.5) < 0
    joint_model = M4_RIPPLE.joint_model(position_rad=0.05)
    joint_model.step(0.0, 0.001)
    expected = -0.05 * math.sin(RATIO * 0.05) / INERTIA * 0.001
    assert joint_model.velocity_rad_s == pytest.approx(expected, rel=1e-12)


@pytest.mark.parametrize("key", ["M5.dcmotor", "M3.weakening_capture", "M4.drivetrain", "M5.envelope", "M5.wear",
                                 "M6.residual"])
def test_a_rung_without_reference_physics_refuses_to_step_and_says_why(key):
    model_class = IntegratedServo[key]
    with pytest.raises(NotSteppable, match=key):
        joint_model_of(model_class._of({"output_inertia": INERTIA, "gear_ratio": RATIO}))


def test_the_step_is_pure_and_the_shell_can_be_placed():
    joint = M3_STRIBECK.joint_model().joint
    before = JointMotion(position_rad=0.1, velocity_rad_s=0.3)
    after, _ = step_servo_joint(joint, before, 0.4, 0.001)
    assert before == JointMotion(position_rad=0.1, velocity_rad_s=0.3)
    assert step_servo_joint(joint, before, 0.4, 0.001)[0] == after
    shell = ServoJointModel(joint, position_rad=0.1, velocity_rad_s=0.3)
    shell.step(0.4, 0.001)
    assert shell.motion == after
    shell.position_rad = -1.0
    assert shell.position_rad == -1.0


def test_unphysical_joint_parameters_are_refused():
    with pytest.raises(ValueError, match="inertia_kg_m2"):
        ServoJoint(rung="M0.ideal", code="actuators/rungs/ideal", terms={}, inertia_kg_m2=0.0)
