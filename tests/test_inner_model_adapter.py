"""PEP 0013 step 2, the builder's own tests beside the frozen acceptance (tests/test_pep0013_step2.py).

- the deprecated names still work and warn (JointModelSettings, a CameraCommand bundle);
- JOINT_MODEL / CAMERA_MODEL are read off their signatures (camera_model: CameraSettings + pose, two ports);
- `InnerModel.of` picks the adapter by what the model is; the rulers check stepped and free-running models;
- SteppedCamera renders exactly what the CAMERA_MODEL part renders.

    cd ~/bam_ws/src/core/robot_models && uv run --extra test pytest -q tests/test_inner_model_adapter.py
"""

from __future__ import annotations

import math
import warnings

import numpy as np
import pytest
from robot_msgs.control import JointCommand, JointPhysics
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraSettings

from robot_models.interfaces import conformance
from robot_models.interfaces.camera_model import CAMERA_MODEL, camera_model_part
from robot_models.interfaces.joint_model import JOINT_MODEL, joint_model_part
from robot_models.interfaces.signatures import (
    FreeRunning,
    InnerModel,
    SteppedCamera,
    SteppedRigidJoint,
    block_of_signature,
    camera_model,
    joint_model,
)
from robot_models.joint_model import RigidJointModel
from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel


def effort(torque_nm: float) -> JointCommand:
    return JointCommand(joint="hinge", mode="effort", feedforward_effort=torque_nm)


# ------------------------------------------------------------------------------------------ deprecated names


@pytest.mark.parametrize("module", ["robot_models.interfaces", "robot_models.interfaces.joint_model"])
def test_joint_model_settings_is_a_deprecated_alias_of_joint_physics(module):
    imported = __import__(module, fromlist=["x"])
    with pytest.warns(DeprecationWarning, match="JointPhysics"):
        alias = imported.JointModelSettings
    assert alias is JointPhysics


def test_a_camera_command_bundle_still_drives_the_camera_part_with_a_warning():
    from robot_msgs.sensor import CameraCommand

    bundled, ported = (camera_model_part(PinholeCameraModel.ideal(), IdealScene()) for _ in range(2))
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", DeprecationWarning)  # robot_msgs' own warning on building one
        command = CameraCommand(settings=CameraSettings(exposure_time=0.002))
    with pytest.warns(DeprecationWarning, match="two ports"):
        bundled.command(command)
    ported.command(CameraSettings(exposure_time=0.002), None)
    assert np.array_equal(bundled.read().color.data, ported.read().color.data)


def test_the_camera_part_refuses_a_pose_that_is_not_a_pose():
    part = camera_model_part(PinholeCameraModel.ideal(), IdealScene())
    with pytest.raises(ValueError):
        part.command(CameraSettings(), "not a pose")


# ------------------------------------------------------------------------------------ records from signatures


def test_the_inner_records_carry_their_signatures():
    assert JOINT_MODEL.signature is joint_model and CAMERA_MODEL.signature is camera_model
    assert JOINT_MODEL.settings_type is JointPhysics


def test_camera_models_command_is_camera_settings_with_the_pose_beside_it():
    assert CAMERA_MODEL.command_type is CameraSettings
    ports = [port.name for port in block_of_signature(CAMERA_MODEL.signature).inputs]
    assert ports == ["settings", "pose"]


# ------------------------------------------------------------------------------ one adapter, by what it is


def test_the_adapter_is_chosen_by_what_the_model_is():
    stepped = SteppedRigidJoint(physics=JointPhysics(inertia_kg_m2=0.01), name="hinge")
    assert InnerModel.of(stepped).mode == "stepped"
    assert InnerModel.of(FreeRunning(stepped, dt_s=0.001)).mode == "free_running"
    assert InnerModel.of(joint_model_part(RigidJointModel(), name="hinge")).mode == "part"
    with pytest.raises(TypeError):
        InnerModel.of(42)


def test_a_plain_function_is_a_stepped_model():
    def frozen_joint(command: JointCommand, /, *, dt_s: float, physics: JointPhysics):
        return None

    assert InnerModel.of(frozen_joint).mode == "stepped"


def test_reset_puts_a_stepped_joint_back_at_rest():
    joint = SteppedRigidJoint(physics=JointPhysics(inertia_kg_m2=0.01), name="hinge")
    inner = InnerModel.of(joint)
    for _ in range(10):
        inner.push(effort(1.0), dt_s=0.001)
    assert inner.read().velocity[0] > 0
    assert inner.reset().ok
    assert inner.read() is None and joint.model.position_rad == 0.0 and joint.model.velocity_rad_s == 0.0


def test_the_stepped_joint_refuses_a_servoing_mode():
    joint = SteppedRigidJoint(physics=JointPhysics(inertia_kg_m2=0.01), name="hinge")
    with pytest.raises(ValueError):
        joint(JointCommand(joint="hinge", mode="position", position=1.0), dt_s=0.001)


# ------------------------------------------------------------------------------------- the stepped camera


def test_stepped_camera_renders_what_the_camera_part_renders():
    optics = PinholeCameraModel.ideal().camera_info(frame_id="front_optical")
    stepped = SteppedCamera(optics=optics, scene=IdealScene(), name="front")
    part = camera_model_part(PinholeCameraModel.ideal(), IdealScene(), name="front")
    turned = Pose.from_matrix(np.array([[math.cos(0.1), 0.0, math.sin(0.1), 0.0], [0.0, 1.0, 0.0, 0.0],
                                        [-math.sin(0.1), 0.0, math.cos(0.1), 0.0], [0.0, 0.0, 0.0, 1.0]]))
    for exposure_s, pose in ((0.001, None), (0.004, None), (0.002, turned)):
        frame = stepped(CameraSettings(exposure_time=exposure_s), pose, dt_s=1 / 30)
        part.command(CameraSettings(exposure_time=exposure_s), pose)
        theirs = part.read()
        assert np.array_equal(frame.color.data, theirs.color.data)
        assert np.array_equal(frame.depth.data, theirs.depth.data)
        assert frame.color.encoding == theirs.color.encoding == "32FC3"


def test_stepped_camera_refuses_what_is_not_a_scene():
    with pytest.raises(TypeError):
        SteppedCamera(optics=PinholeCameraModel.ideal().camera_info(), scene="a wall")


# --------------------------------------------------------------------------- the rulers, stepped and free-running


def _cases():
    physics = JointPhysics(inertia_kg_m2=0.01, damping_nm_s_rad=0.02, coulomb_nm=0.01)
    yield conformance.ModelCase("joint_model[stepped rigid]", joint_model,
                                lambda: SteppedRigidJoint(physics=physics, name="hinge"))
    yield conformance.ModelCase("joint_model[free-running rigid]", joint_model,
                                lambda: FreeRunning(SteppedRigidJoint(physics=physics, name="hinge"), dt_s=0.001))
    yield conformance.ModelCase(
        "camera_model[stepped pinhole]", camera_model,
        lambda: SteppedCamera(optics=PinholeCameraModel.ideal().camera_info(), scene=IdealScene()), dt_s=1 / 30)


@pytest.mark.parametrize("case", list(_cases()), ids=lambda case: case.name)
def test_the_model_rulers_pass_on_stepped_and_free_running_models(case):
    outcomes = list(conformance.run_model_case(case))
    failed = [o for o in outcomes if o.result == "fail"]
    assert not failed, failed
    assert {o.check for o in outcomes if o.result == "pass"} >= {"model_signature", "model_output"}


def test_the_model_rulers_fail_a_model_that_does_not_conform():
    class NoClock:
        name = "hinge"

        def __init__(self, *, physics: JointPhysics): ...

        def __call__(self, command: JointCommand, /) -> None: ...

    outcomes = {o.check: o.result for o in
                conformance.run_model_case(conformance.ModelCase("no clock", joint_model, lambda: NoClock(physics=None)))}
    assert outcomes["model_signature"] == "fail" and outcomes["model_output"] == "fail"


def test_the_physics_ruler_fails_a_joint_that_does_not_move():
    class Stuck(SteppedRigidJoint):
        def __call__(self, command: JointCommand, /, *, dt_s: float):
            return super().__call__(effort(0.0), dt_s=dt_s)

    case = conformance.ModelCase("stuck", joint_model, lambda: Stuck(physics=JointPhysics(inertia_kg_m2=0.01)))
    outcomes = {o.check: o.result for o in conformance.run_model_case(case)}
    assert outcomes["model_physics"] == "fail"
