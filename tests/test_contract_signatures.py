"""Acceptance for step 1 of "a contract is a typed function signature" (docs/peps/0013, Proposal 4 of
reports/contract-styles-2026-12-10.html). Written before the module it tests.

A contract is a `def` with no body: positional parameters are input ports, keyword-only parameters are settings, and the
return (or each field of the NamedTuple it returns) the output ports. Step 1 changes nothing for any consumer: today's
`Contract` records are DERIVED from the four signatures and must equal the hand-written ones field for field.

    cd ~/bam_ws/src/core/robot_models && uv run --extra test pytest -q tests/test_contract_signatures.py
"""

from __future__ import annotations

import dataclasses
from typing import NamedTuple

import pytest
from robot_msgs.control import JointCommand, ServoCommand, ServoSettings, ServoState
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraInfo, CameraSettings, JointState, RgbdFrame

from robot_models.interfaces import CAMERA_MODEL, CAMERA_RGBD, JOINT_MODEL, SERVO, JointModelSettings
from robot_models.interfaces.core import Contract
from robot_models.interfaces.signatures import (
    DERIVED_CONTRACTS,
    Block,
    Port,
    block_of_signature,
    camera_model,
    conforms,
    contract_from_signature,
    joint_model,
    rgbd_camera,
    servo,
)

class OtherServoOutputs(NamedTuple):  # WHY module level: string annotations resolve against module globals
    read: ServoState
    settings: ServoSettings


TODAY = {"servo": SERVO, "camera/rgbd": CAMERA_RGBD, "joint_model": JOINT_MODEL, "camera_model": CAMERA_MODEL}


# ------------------------------------------------------------------------- the derived contracts are today's


@pytest.mark.parametrize("key", sorted(TODAY))
def test_derived_contract_equals_todays_field_for_field(key):
    derived, today = DERIVED_CONTRACTS[key], TODAY[key]
    for field in dataclasses.fields(Contract):
        assert getattr(derived, field.name) == getattr(today, field.name), (key, field.name)
    assert derived == today
    assert derived.key == today.key and derived.calls == today.calls


def test_every_derived_contract_is_keyed_like_today():
    assert set(DERIVED_CONTRACTS) == set(TODAY)


def test_contract_from_signature_reads_the_types_off_the_signature():
    """The types come from the signature; only the names and the page (not types) are passed in."""

    def other_servo(command: ServoCommand | None, /, *, settings: ServoSettings) -> OtherServoOutputs: ...

    other_servo.utilities = ()
    contract = contract_from_signature(other_servo, protocol=object)
    assert contract.part_type == "other_servo"
    assert (contract.settings_type, contract.read_type, contract.command_type) == (ServoSettings, ServoState,
                                                                                  ServoCommand)
    assert contract.utilities == ()


def test_a_signature_with_no_ports_is_a_sensor():
    assert contract_from_signature(rgbd_camera, part_type="camera", kind="rgbd", protocol=object).command_type is None


def test_two_ports_need_their_bundle_and_it_must_hold_exactly_those_ports():
    with pytest.raises(TypeError, match="bundle"):
        contract_from_signature(camera_model, protocol=object)  # two ports, no bundle named
    with pytest.raises(TypeError, match="bundle"):
        contract_from_signature(camera_model, protocol=object, command_bundle=JointCommand)  # wrong fields


def test_settings_must_be_one_dataclass():
    def no_settings(command: JointCommand, /, *, period_s: float) -> JointState: ...

    with pytest.raises(TypeError, match="settings"):
        contract_from_signature(no_settings, protocol=object)


# ------------------------------------------------------------------------------- the block from the signature


def test_block_of_servo():
    assert block_of_signature(servo, "servo") == Block(
        "servo",
        inputs=(Port("command", ServoCommand | None),),
        outputs=(Port("read", ServoState), Port("settings", ServoSettings)),
        settings=(Port("settings", ServoSettings),),
        utilities=("check_comms", "reset", "identify"),
    )


def test_block_of_rgbd_camera():
    assert block_of_signature(rgbd_camera, "rgbd_camera") == Block(
        "rgbd_camera",
        inputs=(),
        outputs=(Port("read", RgbdFrame), Port("camera_info", CameraInfo), Port("settings", CameraSettings)),
        settings=(Port("settings", CameraSettings),),
        utilities=("check_comms", "reset", "identify"),
    )


def test_block_of_joint_model():
    assert block_of_signature(joint_model, "joint_model") == Block(
        "joint_model",
        inputs=(Port("command", JointCommand),),
        outputs=(Port("returns", JointState),),
        settings=(Port("physics", JointModelSettings), Port("period_s", float)),
        utilities=("check_comms", "reset"),
    )


def test_block_of_camera_model_has_two_inputs():
    assert block_of_signature(camera_model, "camera_model") == Block(
        "camera_model",
        inputs=(Port("settings", CameraSettings), Port("pose", Pose | None)),
        outputs=(Port("returns", RgbdFrame),),
        settings=(Port("optics", CameraInfo),),
        utilities=("check_comms", "reset"),
    )


def test_the_title_defaults_to_the_signatures_name():
    assert block_of_signature(joint_model).title == "joint_model"


def test_every_port_is_robot_msgs_and_every_setting_a_dataclass_or_a_number():
    for signature in (servo, rgbd_camera, joint_model, camera_model):
        block = block_of_signature(signature)
        for port in block.inputs + block.outputs:
            for kind in getattr(port.type, "__args__", (port.type,)):
                assert kind is type(None) or kind.__module__.split(".")[0] == "robot_msgs", (signature.__name__, port)
        for setting in block.settings:
            assert setting.type is float or dataclasses.is_dataclass(setting.type), (signature.__name__, setting)


# ------------------------------------------------------------------------------------ conforming by shape


def test_a_callable_class_conforms_settings_in_init_ports_in_call():
    class RigidJoint:
        def __init__(self, *, physics: JointModelSettings, period_s: float, name: str = "joint"): ...

        def __call__(self, command: JointCommand, /) -> JointState: ...

    assert conforms(RigidJoint, joint_model)


def test_a_function_with_the_same_signature_conforms_and_a_wrong_return_does_not():
    def rigid(command: JointCommand, /, *, physics: JointModelSettings, period_s: float) -> JointState: ...

    def wrong(command: JointCommand, /, *, physics: JointModelSettings, period_s: float) -> float: ...

    assert conforms(rigid, joint_model)
    assert not conforms(wrong, joint_model)


def test_a_class_missing_a_setting_does_not_conform():
    class NoPeriod:
        def __init__(self, *, physics: JointModelSettings): ...

        def __call__(self, command: JointCommand, /) -> JointState: ...

    assert not conforms(NoPeriod, joint_model)
