"""Acceptance for PEP 0013 step 2 + the generic driver calling through the inner signatures.

Frozen before it was built (the builder may not edit this file).

Zach (2026-12-10) picked: OUTSIDE = like_keras Component per part type; INSIDE = "a plain function or callable,
something going in and something coming out", stepped (we drive dt) or free-running. PEP 0013 step 1 landed the
signatures (robot_models.interfaces.signatures); step 2: the joint's physics settings become a robot_msgs message
(JointPhysics), the records are derived from the signatures, CameraCommand is deprecated, GimbalJoints goes.

    cd ~/bam_ws/src/core/robot_models && uv run --extra test pytest -q tests/test_pep0013_step2.py
"""

from __future__ import annotations

import inspect
import typing
import warnings

import numpy as np
import pytest
from robot_msgs.control import ServoCommand

from robot_models.interfaces import conformance
from robot_models.interfaces.camera import CAMERA_RGBD
from robot_models.interfaces.servo import SERVO


def _setting_type(signature, name):
    return typing.get_type_hints(signature)[name]


def test_joint_physics_is_a_robot_msgs_message_and_the_signature_uses_it():
    from robot_msgs.control import JointPhysics  # noqa: F401  (where robot_msgs keeps joint-level control types)

    from robot_models.interfaces.signatures import joint_model

    physics_type = _setting_type(joint_model, "physics")
    assert physics_type.__module__.split(".")[0] == "robot_msgs", physics_type
    assert physics_type.__name__ == "JointPhysics"


def test_camera_command_is_deprecated():
    import robot_msgs.sensor as sensor

    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        sensor.CameraCommand(settings=sensor.CameraSettings())
    assert any(issubclass(w.category, DeprecationWarning) for w in caught), "CameraCommand warns it is deprecated"


def _physics():
    from robot_models.interfaces.signatures import joint_model

    physics_type = _setting_type(joint_model, "physics")
    return physics_type(inertia_kg_m2=0.01)


def test_generic_servo_runs_over_a_plain_stepped_callable():
    from robot_models.interfaces.generic import GenericServo
    from robot_models.interfaces.signatures import SteppedRigidJoint, conforms, joint_model

    assert conforms(SteppedRigidJoint, joint_model)

    def make():
        return GenericServo("hinge", model=SteppedRigidJoint(physics=_physics(), name="hinge"))

    failed = [o for o in conformance.run_case(conformance.Case("generic_servo[callable]", SERVO, make))
              if o.result == "fail"]
    assert not failed, failed

    servo = make()
    for _ in range(2000):
        servo.command(ServoCommand(name=("hinge",), position=np.array([0.5])))
    assert float(servo.read().position[0]) == pytest.approx(0.5, abs=1e-3)


def test_generic_servo_runs_over_a_free_running_model():
    from robot_models.interfaces.generic import GenericServo
    from robot_models.interfaces.signatures import FreeRunning, SteppedRigidJoint

    now = [0.0]
    sim = FreeRunning(SteppedRigidJoint(physics=_physics(), name="hinge"), dt_s=0.001, clock=lambda: now[0])
    servo = GenericServo("hinge", model=sim)
    for _ in range(500):
        now[0] += 0.001
        servo.command(ServoCommand(name=("hinge",), position=np.array([0.2])))
    assert float(servo.read().position[0]) > 0.05, "the free-running model moved under the generic servo's effort"


def test_generic_camera_runs_over_a_plain_callable_camera_model():
    from robot_models.interfaces.generic import GenericCamera
    from robot_models.interfaces.signatures import camera_model, conforms

    stepped_camera = getattr(__import__("robot_models.interfaces.signatures", fromlist=["x"]), "SteppedCamera", None)
    assert stepped_camera is not None, "a stepped-mode camera callable ships beside SteppedRigidJoint"
    assert conforms(stepped_camera, camera_model)
    init = inspect.signature(stepped_camera.__init__).parameters
    assert "scene" in init, "what is in front of the lens is held by the camera callable"

    from robot_models.sensors.camera_model import IdealScene
    from robot_msgs.sensor import CameraInfo

    optics_type = _setting_type(camera_model, "optics")
    assert optics_type is CameraInfo

    def make():
        from robot_models.sensors.camera_model import PinholeCameraModel

        return GenericCamera("front", model=stepped_camera(optics=PinholeCameraModel.ideal().camera_info(),
                                                           scene=IdealScene()))

    failed = [o for o in conformance.run_case(conformance.Case("generic_camera[callable]", CAMERA_RGBD, make))
              if o.result == "fail"]
    assert not failed, failed
