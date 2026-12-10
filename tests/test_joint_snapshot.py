"""A part resets its joint without copying it: ``snapshot()`` / ``restore(snapshot)`` (docs/peps/0008, 2026-12-10).

WHY: driver_moteus' MoteusServoPart deep-copied its model on every build so ``reset`` brought the joint back; a joint
of a shared MujocoWorld deep-copies the whole world (every other joint with it), and the copy waits forever for joints
nobody steps. Now every model the package hands out snapshots and restores its own state in place, and a MuJoCo joint
is shared by reference (``copy.deepcopy`` returns the same handle).
"""

from __future__ import annotations

import copy

import pytest

from robot_models import IntegratedServo
from robot_models.joint_model import (
    JointMotion,
    JointSnapshot,
    ResettableJointModel,
    RigidJointModel,
    restore_joint,
    snapshot_joint,
)


def push(model, torque_nm: float = 0.4, steps: int = 50, dt_s: float = 0.001) -> None:
    for _ in range(steps):
        model.step(torque_nm, dt_s)


def test_a_rigid_joint_comes_back_to_its_snapshot_and_steps_the_same_again():
    joint = RigidJointModel(inertia_kg_m2=0.02, coulomb_nm=0.01, position_rad=0.3)
    assert isinstance(joint, ResettableJointModel)
    start = joint.snapshot()
    push(joint)
    first_run = (joint.position_rad, joint.velocity_rad_s)
    assert first_run != (0.3, 0.0)
    joint.restore(start)
    assert (joint.position_rad, joint.velocity_rad_s) == (0.3, 0.0)
    push(joint)
    assert (joint.position_rad, joint.velocity_rad_s) == first_run


def test_a_lugre_servo_joint_restores_its_bristle_state_too():
    lugre = IntegratedServo.m3.lugre(output_inertia=0.02, gear_ratio=10.0, coulomb_friction=0.1,
                                     viscous_friction=0.01, breakaway_torque=0.25, stribeck_velocity=0.05,
                                     sigma0=1e4, sigma1=10.0)
    joint = lugre.joint_model()
    push(joint, 0.15, 20)                       # below breakaway: pre-sliding loads the bristles
    loaded = joint.snapshot()
    assert loaded.internal                      # the bristle deflection is part of the state
    push(joint, 0.15, 30)
    after = (joint.position_rad, joint.velocity_rad_s, dict(joint.friction_state))
    joint.restore(loaded)
    push(joint, 0.15, 30)
    assert (joint.position_rad, joint.velocity_rad_s, dict(joint.friction_state)) == after


def test_any_joint_model_snapshots_through_the_helpers_even_without_the_methods():
    class Bare:                                 # a driver's own JointModel: only the protocol's three members
        def __init__(self):
            self.position_rad, self.velocity_rad_s = 1.0, 0.5

        def step(self, torque_nm, dt_s):
            self.position_rad += self.velocity_rad_s * dt_s

    bare = Bare()
    start = snapshot_joint(bare)
    assert start == JointSnapshot(1.0, 0.5)
    bare.step(0.0, 1.0)
    restore_joint(bare, start)
    assert (bare.position_rad, bare.velocity_rad_s) == (1.0, 0.5)
    assert JointSnapshot(1.0, 0.5).motion == JointMotion(1.0, 0.5)


def test_a_mujoco_joint_resets_in_place_and_is_never_duplicated_by_a_copy():
    pytest.importorskip("mujoco")
    from robot_models.mujoco_world import MujocoWorld

    world = MujocoWorld.from_xml("""
<mujoco>
  <option timestep="0.001" gravity="0 0 0" integrator="Euler"/>
  <worldbody>
    <body name="upper"><joint name="shoulder" type="hinge" axis="0 0 1"/>
      <geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.02" mass="1"/>
      <body name="lower" pos="0.3 0 0"><joint name="elbow" type="hinge" axis="0 0 1"/>
        <geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.02" mass="1"/></body>
    </body>
  </worldbody>
</mujoco>""")
    shoulder, elbow = world.joint("shoulder"), world.joint("elbow")
    assert isinstance(shoulder, ResettableJointModel)
    assert copy.deepcopy(shoulder) is shoulder              # shared by reference: one world, one joint
    assert copy.copy(shoulder).world is world
    start = shoulder.snapshot()
    for _ in range(100):
        shoulder.step(0.5, 0.001)
        elbow.step(0.0, 0.001)
    assert shoulder.position_rad > 0.01 and elbow.position_rad < 0.0
    elbow_now = elbow.position_rad
    shoulder.restore(start)                                 # the shoulder's part resets: only its own joint
    assert (shoulder.position_rad, shoulder.velocity_rad_s) == (0.0, 0.0)
    assert elbow.position_rad == elbow_now
    shoulder.step(0.0, 0.001)                               # and the shared world still ticks
    elbow.step(0.0, 0.001)
    assert world.time_s == pytest.approx(0.101)
