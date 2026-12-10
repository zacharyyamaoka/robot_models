"""The inner seam's parts, beyond the frozen acceptance (tests/test_inner_seam_contracts.py): what each model supports,
that configure moves the physics, that reset comes back, the shared MuJoCo world's one-step-per-tick, and the camera
model's exposure / pose / optics.

    cd ~/bam_ws/src/core/robot_models && uv run --extra test pytest -q tests/test_inner_seam_parts.py
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from robot_msgs.control import JointCommand, ServoCommand
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraCommand, CameraInfo, CameraSettings, JointState, RgbdFrame

from robot_models import IntegratedServo
from robot_models.actuators.servo.joint_models import STEPPABLE, joint_model_of
from robot_models.interfaces import conformance
from robot_models.interfaces.camera_model import CAMERA_MODEL, camera_model_part
from robot_models.interfaces.core import same_value
from robot_models.interfaces.driver_spec import IgnoringCommands
from robot_models.interfaces.joint_model import JOINT_MODEL, JointModelSettings, joint_model_part
from robot_models.joint_model import JointModel, RigidJointModel
from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel


def effort(part, torque_nm: float, **others) -> JointCommand:
    return JointCommand(joint=part.name, mode="effort", feedforward_effort=torque_nm, **others)


def push(part, torque_nm: float, ticks: int) -> JointState:
    for _ in range(ticks):
        part.command(effort(part, torque_nm))
    return part.read()


# ------------------------------------------------------------------------------------------ joint: rungs by key


def test_a_rung_key_builds_the_rung_with_the_rigid_joints_defaults():
    joint_model = joint_model_of("M0.ideal")
    assert joint_model.joint.rung == "M0.ideal"
    assert joint_model.joint.inertia_kg_m2 == RigidJointModel().joint.inertia_kg_m2
    assert joint_model.joint.gear_ratio == 1.0


def test_a_rung_key_takes_the_rungs_parameters_and_says_what_is_missing():
    joint_model = joint_model_of("M2.coulomb_viscous", parameters={"coulomb_friction": 0.1, "viscous_friction": 0.03})
    assert joint_model.joint.terms["coulomb_friction"] == 0.1
    with pytest.raises(TypeError, match="coulomb_friction"):
        joint_model_of("M2.coulomb_viscous")
    with pytest.raises(KeyError):
        joint_model_of("M9.not_a_rung")


@pytest.mark.parametrize("rung", STEPPABLE)
def test_every_steppable_rung_passes_conformance_behind_the_inner_seam(rung):
    parameters = {"coulomb_friction": 0.05, "viscous_friction": 0.01, "breakaway_torque": 0.08,
                  "stribeck_velocity": 0.05, "friction_load_coefficient": 0.5, "sigma0": 1e4, "sigma1": 10.0,
                  "harmonics": [{"rotor_harmonic": 1, "amplitude": 0.05, "phase": 0.0}]}
    model_class = IntegratedServo[rung]
    given = {name: value for name, value in parameters.items() if name in model_class.parameters}
    case = conformance.Case(f"joint_model[{rung}]", JOINT_MODEL,
                            lambda: joint_model_part(joint_model_of(rung, parameters=given)))
    failed = [o for o in conformance.run_case(case) if o.result == "fail"]
    assert not failed, failed


# ------------------------------------------------------------------------------------------ joint: settings


def test_each_model_says_which_physical_parameters_it_supports():
    rigid = joint_model_part(RigidJointModel(inertia_kg_m2=0.02, coulomb_nm=0.1)).settings()
    assert isinstance(rigid, JointModelSettings)
    assert rigid.inertia_kg_m2 == 0.02 and rigid.coulomb_nm == 0.1 and rigid.armature_kg_m2 is None
    ideal = joint_model_part(joint_model_of("M0.ideal")).settings()
    assert ideal.inertia_kg_m2 == 0.01 and ideal.coulomb_nm is None and ideal.damping_nm_s_rad is None
    coulomb = joint_model_part(joint_model_of("M2.coulomb_viscous", parameters={
        "coulomb_friction": 0.1, "viscous_friction": 0.03})).settings()
    assert coulomb.coulomb_nm == 0.1 and coulomb.damping_nm_s_rad == 0.03


def test_configure_moves_the_physics_and_reset_brings_it_and_the_motion_back():
    part = joint_model_part(RigidJointModel())
    start = part.read()
    free = push(part, 1.0, 100)
    part.run("reset")
    assert part.read().position == start.position and part.read().velocity == start.velocity
    part.configure(JointModelSettings(damping_nm_s_rad=0.5))
    damped = push(part, 1.0, 100)
    assert damped.velocity[0] < free.velocity[0], "more damping, slower joint"
    part.run("reset")
    assert part.settings().damping_nm_s_rad == 0.0
    assert push(part, 1.0, 100).velocity[0] == pytest.approx(free.velocity[0], rel=1e-12)


def test_an_unsupported_parameter_is_refused_and_nothing_changes():
    part = joint_model_part(joint_model_of("M0.ideal"))
    before = part.settings()
    with pytest.raises(ValueError, match="coulomb_nm"):
        part.configure(JointModelSettings(coulomb_nm=0.1))
    assert part.settings() == before


# ------------------------------------------------------------------------------------------ joint: the command


def test_max_effort_caps_the_push_as_the_message_says():
    part = joint_model_part(RigidJointModel())
    part.command(effort(part, 5.0, max_effort=2.0))
    assert part.read().effort[0] == 2.0


def test_a_command_naming_another_joint_is_refused_and_changes_nothing():
    part = joint_model_part(RigidJointModel(), name="elbow")
    before = part.read()
    with pytest.raises(ValueError, match="elbow"):
        part.command(JointCommand(joint="shoulder", mode="effort", feedforward_effort=1.0))
    with pytest.raises(ValueError):
        part.command(ServoCommand(name=("elbow",), position=np.array([0.0])))
    assert part.read() == before


def test_one_command_advances_one_period_and_the_stamp_is_model_time():
    part = joint_model_part(RigidJointModel(), period_s=0.002)
    assert part.read().header.stamp == 0.0
    push(part, 0.0, 5)
    assert part.read().header.stamp == pytest.approx(0.010)
    assert part.read() == part.read(), "a read never advances the model"


def test_the_part_is_also_the_float_fast_path_on_the_same_clock():
    """The twin's hot loop may skip the messages: ``part.step(torque, dt)`` is the same tick as an effort command."""
    by_message = joint_model_part(RigidJointModel(), period_s=0.001)
    by_float = joint_model_part(RigidJointModel(), period_s=0.001)
    assert isinstance(by_float, JointModel)
    for _ in range(50):
        by_message.command(effort(by_message, 0.7))
        by_float.step(0.7, 0.001)
    assert by_float.read() == by_message.read()
    with pytest.raises(ValueError, match="period"):
        by_float.step(0.7, 0.002)


def test_a_copy_of_the_part_is_an_independent_part_over_a_copy_of_its_model():
    """A firmware twin whose core is pure functions forks its state with ``copy.copy`` (driver_moteus' FirmwareState):
    the fork must push its own copy of the model, keep the clock, the effort and where reset goes, and leave the
    original untouched, as ``copy.copy`` of the bare model already does."""
    import copy

    original = joint_model_part(RigidJointModel(), name="hinge", period_s=0.001)
    for _ in range(10):
        original.command(effort(original, 0.7))
    before = original.read()

    fork = copy.copy(original)
    assert fork.model is not original.model and fork.read() == before, "same instant, its own model"
    for _ in range(10):
        fork.step(0.7, 0.001)
    fork.configure(JointModelSettings(damping_nm_s_rad=0.5))
    assert original.read() == before and original.settings().damping_nm_s_rad == 0.0, "the original never moves"
    assert fork.read().header.stamp == pytest.approx(0.02), "the fork keeps the clock"

    fork.run("reset")
    assert fork.position_rad == 0.0 and fork.settings().damping_nm_s_rad == 0.0, "reset goes where the original's goes"


def test_a_twin_that_ignores_its_commands_fails_the_inner_seams_command_check():
    case = conformance.Case("joint_model[ignoring]", JOINT_MODEL,
                            lambda: IgnoringCommands(joint_model_part(RigidJointModel())))
    failed = {o.check for o in conformance.run_case(case) if o.result == "fail"}
    assert "command" in failed


# ------------------------------------------------------------------------------------------ joint: MuJoCo


TWO_LINKS = """<mujoco><option timestep="0.001"/><worldbody>
  <body name="upper"><joint name="shoulder" type="hinge" axis="0 0 1"/>
    <geom type="box" size="0.1 0.02 0.02" pos="0.1 0 0" mass="1"/>
    <body name="lower" pos="0.2 0 0"><joint name="elbow" type="hinge" axis="0 0 1"/>
      <geom type="box" size="0.1 0.02 0.02" pos="0.1 0 0" mass="1"/></body></body></worldbody></mujoco>"""


def test_two_parts_on_one_world_step_it_once_per_tick():
    pytest.importorskip("mujoco")
    from robot_models.mujoco_world import MujocoWorld

    world = MujocoWorld.from_xml(TWO_LINKS)
    shoulder = joint_model_part(world.joint("shoulder"), name="shoulder")
    elbow = joint_model_part(world.joint("elbow"), name="elbow")
    assert shoulder.period_s == world.timestep_s
    shoulder.command(effort(shoulder, 0.5))
    assert world.time_s == 0.0, "the world waits for the elbow's twin"
    elbow.command(effort(elbow, 0.0))
    assert world.time_s == pytest.approx(0.001), "one world step for the tick"
    for _ in range(200):
        shoulder.command(effort(shoulder, 0.5))
        elbow.command(effort(elbow, 0.0))
    assert abs(elbow.read().position[0]) > 1e-3, "the coupled elbow swings while only the shoulder is pushed"


def test_mujoco_settings_configure_and_reset_only_this_joint():
    pytest.importorskip("mujoco")
    from robot_models.mujoco_world import MujocoWorld

    world = MujocoWorld.from_xml(TWO_LINKS)
    shoulder = joint_model_part(world.joint("shoulder"), name="shoulder")
    elbow = joint_model_part(world.joint("elbow"), name="elbow")
    settings = shoulder.settings()
    assert settings.damping_nm_s_rad == 0.0 and settings.coulomb_nm == 0.0 and settings.armature_kg_m2 == 0.0
    assert settings.inertia_kg_m2 is None, "a MuJoCo joint's inertia is its bodies', not a parameter of the joint"
    case = conformance.Case("joint_model[mujoco, damping]", JOINT_MODEL,
                            lambda: joint_model_part(MujocoWorld.from_xml(TWO_LINKS).joint("shoulder"), name="shoulder"),
                            change=JointModelSettings(damping_nm_s_rad=0.5))
    outcomes = {o.check: o.result for o in conformance.run_case(case)}
    assert outcomes["configure"] == outcomes["reset"] == outcomes["command"] == "pass", outcomes
    for _ in range(50):
        shoulder.command(effort(shoulder, 0.5))
        elbow.command(effort(elbow, 0.0))
    elbow_now = elbow.read().position[0]
    shoulder.run("reset")
    assert shoulder.read().position[0] == 0.0
    assert elbow.read().position[0] == elbow_now, "reset puts back this joint only"


# ------------------------------------------------------------------------------------------ camera


def camera(**others):
    return camera_model_part(PinholeCameraModel.ideal(), IdealScene(), **others)


def test_the_camera_model_reads_a_float_colour_frame_and_metric_depth():
    frame = camera().read()
    assert isinstance(frame, RgbdFrame)
    assert frame.color.encoding == "32FC3" and frame.depth.encoding == "32FC1"
    assert (frame.color.width, frame.color.height) == (64, 48)
    assert np.allclose(frame.depth.data, 0.5)


def test_exposure_moves_the_pixels_and_never_the_depth():
    part = camera()
    part.command(CameraCommand(settings=CameraSettings(exposure_time=0.001)))
    short = part.read()
    part.command(CameraCommand(settings=CameraSettings(exposure_time=0.002)))
    long = part.read()
    assert np.mean(long.color.data) == pytest.approx(2 * np.mean(short.color.data), rel=1e-6)
    assert np.array_equal(long.depth.data, short.depth.data)
    assert long.header.stamp > short.header.stamp


def test_the_commanded_pose_moves_the_picture():
    part = camera()
    part.command(CameraCommand())
    home = part.read()
    turned = Pose.from_matrix(np.array([[math.cos(0.1), 0.0, math.sin(0.1), 0.0], [0.0, 1.0, 0.0, 0.0],
                                        [-math.sin(0.1), 0.0, math.cos(0.1), 0.0], [0.0, 0.0, 0.0, 1.0]]))
    part.command(CameraCommand(pose=turned))
    assert not np.array_equal(part.read().color.data, home.color.data)


def test_the_optics_are_camera_info_and_configure_changes_the_frame():
    part = camera()
    info = part.settings()
    assert isinstance(info, CameraInfo) and (info.width, info.height) == (64, 48)
    half = info.scaled(0.5)
    back = part.configure(half)
    assert (back.width, back.height) == (32, 24)
    part.command(CameraCommand())
    assert (part.read().color.width, part.read().color.height) == (32, 24)
    part.run("reset")
    assert part.settings().width == 64 and part.read().color.width == 64


def test_optics_the_model_cannot_render_are_refused_and_nothing_changes():
    part = camera()
    before = part.settings()
    unsupported = CameraInfo(width=64, height=48, k=before.k, d=np.zeros(8), distortion_model="rational_polynomial")
    with pytest.raises(ValueError, match="rational_polynomial"):
        part.configure(unsupported)
    assert part.settings() == before


def test_a_camera_twin_that_ignores_its_commands_fails_the_command_check():
    case = conformance.Case("camera_model[ignoring]", CAMERA_MODEL, lambda: IgnoringCommands(camera()))
    failed = {o.check for o in conformance.run_case(case) if o.result == "fail"}
    assert "command" in failed


# ------------------------------------------------------------------------------------------ the shared rules


def test_same_value_compares_arrays_by_value():
    assert same_value(np.eye(3), np.eye(3) * (1 + 1e-12))
    assert not same_value(np.eye(3), np.zeros((3, 3)))
    assert not same_value(np.zeros(2), np.zeros(3))
