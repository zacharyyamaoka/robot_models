"""Acceptance for the INNER seam: the contract between a driver's firmware twin and a robot_models physics model.

Frozen before it was built (the builder may not edit this file).

Zach, 2026-12-10: "can you please show be the interface between the firmware twin and the robot models? I feel that is
basically should just be standard robot_msgs and like another control. just like there is the contract between the
outside world and the model there is a contract between the driver and the physics model. That allows us to just switch
in and out the model and the driver doesn't care".

So the inner seam is a `Contract` exactly like the outside ones (SERVO, CAMERA_RGBD; PEP 0005):
- JOINT_MODEL (robot_models.interfaces.joint_model): the twin commands robot_msgs JointCommand in effort mode only
  (feedforward_effort = the torque its onboard loop produced) and reads robot_msgs JointState (position, velocity,
  effort). Its settings are the model's physical parameters. One command advances the model one period.
- CAMERA_MODEL (robot_models.interfaces.camera_model): the twin reads the frame robot_msgs carries (RgbdFrame / Image);
  its settings are the optics as robot_msgs CameraInfo; its command is robot_msgs: the exposure settings and the
  camera's pose (what the firmware / gimbal decides). What is in front of the lens (the Scene) is held by the model.
- robot_models' shared conformance suite runs on the inner seam, unchanged, for every model behind it.

    cd ~/bam_ws/src/core/robot_models && uv run --extra test pytest -q tests/test_inner_seam_contracts.py
"""

from __future__ import annotations

import dataclasses
import math

import pytest

from robot_models.interfaces import conformance
from robot_models.interfaces.core import Contract


def _from_robot_msgs(message_type: type) -> bool:
    return message_type.__module__.split(".")[0] == "robot_msgs"


# ------------------------------------------------------------------------------------------ the contracts exist


def test_joint_model_contract_is_robot_msgs_on_both_wires():
    from robot_msgs.control import JointCommand
    from robot_msgs.sensor import JointState

    from robot_models.interfaces.joint_model import JOINT_MODEL

    assert isinstance(JOINT_MODEL, Contract)
    assert JOINT_MODEL.key == "joint_model"
    assert JOINT_MODEL.read_type is JointState
    assert JOINT_MODEL.command_type is JointCommand
    assert dataclasses.is_dataclass(JOINT_MODEL.settings_type), "the model's physical parameters, a frozen dataclass"
    assert "reset" in JOINT_MODEL.utilities


def test_camera_model_contract_is_robot_msgs_on_every_wire():
    from robot_msgs.sensor import CameraInfo

    from robot_models.interfaces.camera_model import CAMERA_MODEL

    assert isinstance(CAMERA_MODEL, Contract)
    assert CAMERA_MODEL.key == "camera_model"
    assert CAMERA_MODEL.settings_type is CameraInfo, "the optics are robot_msgs CameraInfo"
    assert _from_robot_msgs(CAMERA_MODEL.read_type), CAMERA_MODEL.read_type
    assert CAMERA_MODEL.command_type is not None, "a camera model is commanded: exposure settings + the camera pose"
    assert _from_robot_msgs(CAMERA_MODEL.command_type), CAMERA_MODEL.command_type
    assert "reset" in CAMERA_MODEL.utilities


# ------------------------------------------------------------------------------------------ every model plugs in


def _joint_models():
    from robot_models.joint_model import RigidJointModel

    yield "rigid", lambda: RigidJointModel()
    from robot_models.actuators.servo.joint_models import STEPPABLE, joint_model_of

    rung = sorted(STEPPABLE)[0]
    yield f"servo_rung:{rung}", lambda: joint_model_of(rung)


def _joint_parts():
    from robot_models.interfaces.joint_model import joint_model_part

    for label, make_model in _joint_models():
        yield label, (lambda make_model=make_model: joint_model_part(make_model()))
    mujoco = pytest.importorskip("mujoco")  # noqa: F841  the MuJoCo joint is an optional extra
    from robot_models.mujoco_world import MujocoWorld

    xml = """<mujoco><worldbody><body name="link"><joint name="hinge" type="hinge" axis="0 0 1"/>
             <geom type="box" size="0.1 0.02 0.02" pos="0.1 0 0" mass="1"/></body></worldbody></mujoco>"""
    yield "mujoco_joint", lambda: joint_model_part(MujocoWorld.from_xml(xml).joint("hinge"))


@pytest.mark.parametrize("label", [label for label, _ in _joint_models()] + ["mujoco_joint"])
def test_shared_conformance_suite_passes_on_every_joint_model(label):
    from robot_models.interfaces.joint_model import JOINT_MODEL

    makers = dict(_joint_parts())
    case = conformance.Case(f"joint_model[{label}]", JOINT_MODEL, makers[label])
    failed = [o for o in conformance.run_case(case) if o.result == "fail"]
    assert not failed, failed


def test_effort_command_moves_the_joint_and_reads_back_as_joint_state():
    from robot_msgs.control import JointCommand
    from robot_msgs.sensor import JointState

    from robot_models.interfaces.joint_model import joint_model_part
    from robot_models.joint_model import RigidJointModel

    part = joint_model_part(RigidJointModel())
    before = part.read()
    assert isinstance(before, JointState)
    for _ in range(50):
        part.command(JointCommand(joint=part.name, mode="effort", feedforward_effort=1.0))
    after = part.read()
    assert after.velocity[0] > before.velocity[0] > -1e-12, "positive effort accelerates the joint positively"
    assert after.position[0] > before.position[0]
    assert math.isclose(after.effort[0], 1.0, rel_tol=1e-9), "the effort the model was pushed with reads back"


@pytest.mark.parametrize("mode", ["position", "velocity"])
def test_only_effort_crosses_the_inner_seam(mode):
    """A model is pushed on, never servoed: position/velocity loops are firmware, which lives in the twin."""
    from robot_msgs.control import JointCommand

    from robot_models.interfaces.joint_model import joint_model_part
    from robot_models.joint_model import RigidJointModel

    part = joint_model_part(RigidJointModel())
    before = part.read()
    with pytest.raises(ValueError):
        part.command(JointCommand(joint=part.name, mode=mode, position=1.0, velocity=1.0))
    assert part.read() == before, "a refused command changes nothing"


def test_swapping_the_model_does_not_change_the_wire():
    """The driver doesn't care: rigid and a servo rung answer the same command with the same message type."""
    from robot_msgs.control import JointCommand

    from robot_models.interfaces.joint_model import joint_model_part

    reads = []
    for _, make_model in _joint_models():
        part = joint_model_part(make_model())
        part.command(JointCommand(joint=part.name, mode="effort", feedforward_effort=0.5))
        reads.append(type(part.read()))
    assert len(set(reads)) == 1


def test_shared_conformance_suite_passes_on_the_camera_model():
    from robot_models.interfaces.camera_model import CAMERA_MODEL, camera_model_part
    from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel

    def make():
        return camera_model_part(PinholeCameraModel.ideal(), IdealScene())

    failed = [o for o in conformance.run_case(conformance.Case("camera_model[ideal]", CAMERA_MODEL, make))
              if o.result == "fail"]
    assert not failed, failed
