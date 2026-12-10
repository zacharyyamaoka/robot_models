"""robot_models.joint_model: the rigid joint a firmware twin drives, as data + a pure step, with a thin mutable shell.

The oracles are closed forms and the physics' own invariants, never the module's arithmetic replayed: semi-implicit
Euler under a constant torque, a stuck joint inside its Coulomb band, a friction stop that never reverses, and the
small-angle pendulum period.
"""

from __future__ import annotations

import dataclasses
import math

import pytest

from robot_models.joint_model import JointModel, JointMotion, RigidJoint, RigidJointModel, step_rigid_joint


def test_constant_torque_on_a_free_joint_is_semi_implicit_euler_exactly():
    joint = RigidJoint(inertia_kg_m2=0.02)
    motion = JointMotion()
    dt, torque = 0.001, 0.3
    for n in range(1, 201):
        motion = step_rigid_joint(joint, motion, torque, dt)
        # v_n = n a dt; q_n = sum_k v_k dt = a dt^2 n (n + 1) / 2 (velocity first, then position with the new one)
        accel = torque / joint.inertia_kg_m2
        assert motion.velocity_rad_s == pytest.approx(n * accel * dt, rel=1e-12)
        assert motion.position_rad == pytest.approx(accel * dt * dt * n * (n + 1) / 2, rel=1e-12)


def test_the_step_is_pure_it_returns_new_motion_and_leaves_its_inputs_alone():
    joint = RigidJoint(inertia_kg_m2=0.01, damping_nm_s_rad=0.1, coulomb_nm=0.05, gravity_nm=0.2)
    before = JointMotion(position_rad=0.3, velocity_rad_s=-0.4)
    after = step_rigid_joint(joint, before, 0.5, 0.002)
    assert before == JointMotion(position_rad=0.3, velocity_rad_s=-0.4)
    assert after != before
    assert step_rigid_joint(joint, before, 0.5, 0.002) == after  # same inputs, same answer
    with pytest.raises(dataclasses.FrozenInstanceError):
        before.position_rad = 1.0  # type: ignore[misc]
    with pytest.raises(dataclasses.FrozenInstanceError):
        joint.inertia_kg_m2 = 1.0  # type: ignore[misc]


def test_a_joint_at_rest_sticks_while_the_net_torque_is_inside_coulomb():
    joint = RigidJoint(coulomb_nm=0.2)
    motion = JointMotion(position_rad=0.1)
    for torque in (0.0, 0.19, -0.2, 0.2):
        assert step_rigid_joint(joint, motion, torque, 0.01) == motion


def test_past_breakaway_it_accelerates_by_the_torque_left_over():
    joint = RigidJoint(inertia_kg_m2=0.01, coulomb_nm=0.2)
    moved = step_rigid_joint(joint, JointMotion(), 0.5, 0.01)
    assert moved.velocity_rad_s == pytest.approx((0.5 - 0.2) / 0.01 * 0.01, rel=1e-12)


def test_friction_stops_a_coasting_joint_at_zero_and_never_reverses_it():
    joint = RigidJoint(inertia_kg_m2=0.01, coulomb_nm=0.5)
    motion = JointMotion(velocity_rad_s=0.2)
    seen = []
    for _ in range(50):
        motion = step_rigid_joint(joint, motion, 0.0, 0.001)
        seen.append(motion.velocity_rad_s)
    assert min(seen) == 0.0  # stopped, exactly
    assert all(v >= 0.0 for v in seen)
    assert seen[-1] == 0.0


def test_gravity_small_angle_period_is_two_pi_root_inertia_over_gravity():
    joint = RigidJoint(inertia_kg_m2=0.01, gravity_nm=1.0, gravity_bottom_rad=0.5)
    motion = JointMotion(position_rad=0.5 + 0.01)
    dt, crossings, t = 1e-5, [], 0.0
    previous = motion.position_rad - 0.5
    while len(crossings) < 3:
        motion = step_rigid_joint(joint, motion, 0.0, dt)
        t += dt
        offset = motion.position_rad - 0.5
        if previous > 0.0 >= offset:
            crossings.append(t)
        previous = offset
    period = crossings[2] - crossings[1]
    assert period == pytest.approx(2.0 * math.pi * math.sqrt(0.01 / 1.0), rel=1e-3)


def test_viscous_damping_decays_like_exp_minus_b_over_j():
    joint = RigidJoint(inertia_kg_m2=0.01, damping_nm_s_rad=0.02)
    motion = JointMotion(velocity_rad_s=1.0)
    dt = 1e-5
    for _ in range(int(0.5 / dt)):
        motion = step_rigid_joint(joint, motion, 0.0, dt)
    assert motion.velocity_rad_s == pytest.approx(math.exp(-0.02 / 0.01 * 0.5), rel=1e-3)


def test_the_shell_meets_the_joint_model_protocol_and_steps_through_the_pure_core():
    model = RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05, position_rad=0.2)
    assert isinstance(model, JointModel)
    expected = step_rigid_joint(model.joint, model.motion, 0.4, 0.002)
    assert model.step(0.4, 0.002) is None
    assert (model.position_rad, model.velocity_rad_s) == (expected.position_rad, expected.velocity_rad_s)
    model.position_rad = -1.0  # a caller may place the joint (a test, a reset)
    assert model.motion == JointMotion(position_rad=-1.0, velocity_rad_s=expected.velocity_rad_s)


def test_from_terms_reads_the_coulomb_viscous_rungs_canonical_names():
    # robot_models.actuators.rungs.coulomb_viscous: terms["coulomb_friction"], terms["viscous_friction"] (SI)
    joint = RigidJoint.from_terms({"coulomb_friction": 0.07, "viscous_friction": 0.003}, inertia_kg_m2=0.02)
    assert (joint.coulomb_nm, joint.damping_nm_s_rad, joint.inertia_kg_m2) == (0.07, 0.003, 0.02)


@pytest.mark.parametrize("field, value", [("inertia_kg_m2", 0.0), ("inertia_kg_m2", math.nan),
                                          ("damping_nm_s_rad", -1.0), ("coulomb_nm", math.inf),
                                          ("gravity_nm", -0.1)])
def test_unphysical_parameters_are_refused(field, value):
    with pytest.raises(ValueError, match=field):
        RigidJoint(**{field: value})
    with pytest.raises(ValueError, match=field):
        RigidJointModel(**{field: value})


def test_the_old_joint_plant_names_still_import_with_a_deprecation_warning():
    # WHY kept (2026-12-10): driver_moteus imports robot_models.joint_plant.RigidJointPlant; a rename must not break it.
    import importlib
    import sys
    import warnings

    sys.modules.pop("robot_models.joint_plant", None)
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        old = importlib.import_module("robot_models.joint_plant")
    assert any(issubclass(w.category, DeprecationWarning) and "joint_model" in str(w.message) for w in caught)
    assert old.RigidJointPlant is RigidJointModel and old.JointPlant is JointModel
    assert old.step_rigid_joint is step_rigid_joint and old.JointMotion is JointMotion and old.RigidJoint is RigidJoint
    shell = old.RigidJointPlant(inertia_kg_m2=0.01, coulomb_nm=0.0)
    shell.step(0.1, 0.01)
    assert shell.velocity_rad_s > 0.0
