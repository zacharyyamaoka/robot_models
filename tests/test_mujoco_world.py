"""robot_models.mujoco_world: one arm = one MuJoCo world, each joint's firmware twin drives ITS joint (docs/peps/0008).

The tick contract: every joint stages its torque with ``step(torque, dt)``; the world advances once, when the last
registered joint has staged. Oracles: the closed form of a torque on a free hinge, and coupling a one-model-per-joint
setup cannot show (torque on the shoulder swings the elbow).
"""

from __future__ import annotations

import pytest

mujoco = pytest.importorskip("mujoco")

from robot_models.joint_model import JointModel, RigidJointModel  # noqa: E402
from robot_models.mujoco_world import MujocoJointModel, MujocoWorld, TickError  # noqa: E402

TIMESTEP = 0.001
ONE_HINGE = f"""
<mujoco>
  <option timestep="{TIMESTEP}" gravity="0 0 0" integrator="Euler"/>
  <worldbody>
    <body name="link">
      <joint name="hinge" type="hinge" axis="0 0 1" armature="0.01"/>
      <geom type="sphere" size="0.01" mass="1e-9"/>
    </body>
  </worldbody>
</mujoco>
"""

# Two links in a plane, no gravity: a planar double pendulum lying on a table.
TWO_LINKS = f"""
<mujoco>
  <option timestep="{TIMESTEP}" gravity="0 0 0" integrator="Euler"/>
  <worldbody>
    <body name="upper">
      <joint name="shoulder" type="hinge" axis="0 0 1"/>
      <geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.02" mass="1"/>
      <body name="lower" pos="0.3 0 0">
        <joint name="elbow" type="hinge" axis="0 0 1"/>
        <geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.02" mass="1"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"""


def test_a_torque_on_a_free_hinge_is_torque_over_armature():
    world = MujocoWorld.from_xml(ONE_HINGE)
    hinge = world.joint("hinge")
    assert isinstance(hinge, JointModel)
    for n in range(1, 101):
        hinge.step(0.3, TIMESTEP)
        assert hinge.velocity_rad_s == pytest.approx(n * 0.3 / 0.01 * TIMESTEP, rel=1e-6)
    assert world.time_s == pytest.approx(100 * TIMESTEP)


def test_torque_on_the_shoulder_moves_the_elbow_through_the_shared_world():
    world = MujocoWorld.from_xml(TWO_LINKS)
    shoulder, elbow = world.joint("shoulder"), world.joint("elbow")
    for _ in range(200):
        shoulder.step(0.5, TIMESTEP)
        elbow.step(0.0, TIMESTEP)  # the elbow's twin applies nothing
    assert shoulder.position_rad > 0.01
    assert abs(elbow.position_rad) > 1e-3  # coupled: the lower link lags the upper one
    assert elbow.position_rad < 0.0

    # one model per joint cannot show it: the same commands leave a lone elbow where it was
    lone_elbow = RigidJointModel(inertia_kg_m2=0.03)
    for _ in range(200):
        lone_elbow.step(0.0, TIMESTEP)
    assert lone_elbow.position_rad == 0.0


def test_the_world_steps_once_per_tick_after_every_joint_has_applied_its_torque():
    world = MujocoWorld.from_xml(TWO_LINKS)
    shoulder, elbow = world.joint("shoulder"), world.joint("elbow")
    shoulder.step(0.5, TIMESTEP)
    assert world.time_s == 0.0  # waiting for the elbow
    assert shoulder.velocity_rad_s == 0.0
    elbow.step(0.0, TIMESTEP)
    assert world.time_s == pytest.approx(TIMESTEP)
    assert shoulder.velocity_rad_s > 0.0


def test_a_joint_that_steps_twice_in_one_tick_or_with_another_dt_breaks_the_contract():
    world = MujocoWorld.from_xml(TWO_LINKS)
    shoulder, elbow = world.joint("shoulder"), world.joint("elbow")
    shoulder.step(0.1, TIMESTEP)
    with pytest.raises(TickError, match="shoulder"):
        shoulder.step(0.1, TIMESTEP)
    with pytest.raises(TickError, match="dt"):
        elbow.step(0.0, 2 * TIMESTEP)


def test_a_driver_can_close_the_tick_itself_for_joints_without_a_twin():
    world = MujocoWorld.from_xml(TWO_LINKS)
    shoulder, _ = world.joint("shoulder"), world.joint("elbow")
    shoulder.step(0.5, TIMESTEP)
    world.step(TIMESTEP)  # the elbow gets no torque this tick
    assert world.time_s == pytest.approx(TIMESTEP)
    assert shoulder.velocity_rad_s > 0.0


def test_a_dt_that_is_several_timesteps_substeps_and_placing_a_joint_reads_back():
    world = MujocoWorld.from_xml(ONE_HINGE)
    hinge = world.joint("hinge")
    hinge.step(0.3, 5 * TIMESTEP)
    assert world.time_s == pytest.approx(5 * TIMESTEP)
    with pytest.raises(ValueError, match="multiple"):
        hinge.step(0.3, 1.5 * TIMESTEP)
    hinge.position_rad = 1.25
    hinge.velocity_rad_s = 0.0
    assert (hinge.position_rad, hinge.velocity_rad_s) == (1.25, 0.0)


def test_an_unknown_or_multi_dof_joint_is_refused_and_one_name_is_one_model():
    world = MujocoWorld.from_xml(TWO_LINKS)
    with pytest.raises(KeyError, match="wrist"):
        world.joint("wrist")
    assert world.joint("shoulder") is world.joint("shoulder")
    assert isinstance(world.joint("shoulder"), MujocoJointModel)


def test_hinge_and_slide_are_accepted_and_ball_and_free_refused_on_every_mujoco():
    # WHY: jnt_type is numpy.int32; ``in`` on a tuple of mjtJoint members was False on mujoco >= 3.17 for a hinge
    # (drivers pinned mujoco==3.11.0 to dodge it). The test extra now takes the newest mujoco; this checks both ways.
    world = MujocoWorld.from_xml("""
<mujoco>
  <worldbody>
    <body name="a"><joint name="turn" type="hinge"/><geom type="sphere" size="0.01"/>
      <body name="b"><joint name="push" type="slide"/><geom type="sphere" size="0.01"/>
        <body name="c"><joint name="ball" type="ball"/><geom type="sphere" size="0.01"/></body>
      </body>
    </body>
    <body name="d"><freejoint name="loose"/><geom type="sphere" size="0.01"/></body>
  </worldbody>
</mujoco>
""")
    assert isinstance(world.joint("turn"), MujocoJointModel)
    assert isinstance(world.joint("push"), MujocoJointModel)
    for name in ("ball", "loose"):
        with pytest.raises(KeyError, match="one dof"):
            world.joint(name)
