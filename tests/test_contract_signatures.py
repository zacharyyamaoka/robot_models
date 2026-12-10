"""Acceptance for step 1 of "an inner contract is a typed function signature" (docs/peps/0013, Proposal 4 of
reports/contract-styles-2026-12-10.html, narrowed by Zach the same day to the INNER contracts). Written before the code.

Zach, 2026-12-10: "for the inside contract ... basically just a function is fine. Just something going in and something
coming out", in "two different modes": we drive the simulation (stepped: `model(command, *, dt_s) -> state`), or the
simulation runs anyway and we write to it and read from it (free-running: `write(command)`, `read() -> state`).

Step 1 changes nothing for any consumer: today's JOINT_MODEL and CAMERA_MODEL records are DERIVED from the signatures
and must equal the hand-written ones field for field.

    cd ~/bam_ws/src/core/robot_models && uv run --extra test pytest -q tests/test_contract_signatures.py
"""

from __future__ import annotations

import dataclasses

import pytest
from robot_msgs.control import JointCommand
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraCommand, CameraInfo, CameraSettings, JointState, RgbdFrame

from robot_models.interfaces import CAMERA_MODEL, JOINT_MODEL, JointModelSettings, joint_model_part
from robot_models.interfaces.core import Contract
from robot_models.interfaces.signatures import (
    DERIVED_CONTRACTS,
    Block,
    FreeRunning,
    Port,
    SteppedRigidJoint,
    block_of_signature,
    camera_model,
    conforms,
    contract_from_signature,
    joint_model,
)
from robot_models.joint_model import RigidJointModel

TODAY = {"joint_model": JOINT_MODEL, "camera_model": CAMERA_MODEL}
DT_S = 0.001


def effort(torque_nm: float) -> JointCommand:
    return JointCommand(joint="hinge", mode="effort", feedforward_effort=torque_nm)


# A torque profile with a reversal and a hold, each command held for 3 ticks.
PROFILE = [effort(torque) for torque in (0.3, 0.3, 0.1, 0.0, -0.2, -0.4, 0.0, 0.05)]
TICKS_PER_COMMAND = 3


# ------------------------------------------------------------------------- the derived contracts are today's


@pytest.mark.parametrize("key", sorted(TODAY))
def test_derived_contract_equals_todays_field_for_field(key):
    derived, today = DERIVED_CONTRACTS[key], TODAY[key]
    for field in dataclasses.fields(Contract):
        assert getattr(derived, field.name) == getattr(today, field.name), (key, field.name)
    assert derived == today
    assert derived.key == today.key and derived.calls == today.calls


def test_only_the_inner_contracts_are_derived():
    """The outsides (SERVO, CAMERA_RGBD) become like_keras components per part type: not signatures, not here."""
    assert set(DERIVED_CONTRACTS) == set(TODAY)


def test_two_ports_need_their_bundle_and_it_must_hold_exactly_those_ports():
    with pytest.raises(TypeError, match="bundle"):
        contract_from_signature(camera_model, protocol=object)  # two ports, no bundle named
    with pytest.raises(TypeError, match="bundle"):
        contract_from_signature(camera_model, protocol=object, command_bundle=JointCommand)  # wrong fields
    assert contract_from_signature(camera_model, protocol=object, command_bundle=CameraCommand).command_type \
        is CameraCommand


def test_settings_must_be_one_dataclass():
    def no_settings(command: JointCommand, /, *, dt_s: float) -> JointState: ...

    with pytest.raises(TypeError, match="settings"):
        contract_from_signature(no_settings, protocol=object)


# ------------------------------------------------------------------------------- the block from the signature


def test_block_of_joint_model():
    assert block_of_signature(joint_model, "joint_model") == Block(
        "joint_model",
        inputs=(Port("command", JointCommand),),
        outputs=(Port("returns", JointState),),
        settings=(Port("physics", JointModelSettings),),
        clock=Port("dt_s", float),
        utilities=("check_comms", "reset"),
    )


def test_block_of_camera_model_has_two_inputs():
    assert block_of_signature(camera_model, "camera_model") == Block(
        "camera_model",
        inputs=(Port("settings", CameraSettings), Port("pose", Pose | None)),
        outputs=(Port("returns", RgbdFrame),),
        settings=(Port("optics", CameraInfo),),
        clock=Port("dt_s", float),
        utilities=("check_comms", "reset"),
    )


def test_the_title_defaults_to_the_signatures_name():
    assert block_of_signature(joint_model).title == "joint_model"


def test_every_port_is_robot_msgs_and_every_setting_a_dataclass():
    for signature in (joint_model, camera_model):
        block = block_of_signature(signature)
        for port in block.inputs + block.outputs:
            for kind in getattr(port.type, "__args__", (port.type,)):
                assert kind is type(None) or kind.__module__.split(".")[0] == "robot_msgs", (signature.__name__, port)
        for setting in block.settings:
            assert dataclasses.is_dataclass(setting.type), (signature.__name__, setting)


# ------------------------------------------------------------------------------------ conforming by shape


def test_the_stepped_rigid_joint_conforms():
    assert conforms(SteppedRigidJoint, joint_model)


def test_a_function_with_the_same_signature_conforms_and_a_wrong_return_does_not():
    def rigid(command: JointCommand, /, *, dt_s: float, physics: JointModelSettings) -> JointState: ...

    def wrong(command: JointCommand, /, *, dt_s: float, physics: JointModelSettings) -> float: ...

    assert conforms(rigid, joint_model)
    assert not conforms(wrong, joint_model)


def test_a_class_without_the_clock_or_a_setting_does_not_conform():
    class NoClock:
        def __init__(self, *, physics: JointModelSettings): ...

        def __call__(self, command: JointCommand, /) -> JointState: ...

    class NoPhysics:
        def __init__(self): ...

        def __call__(self, command: JointCommand, /, *, dt_s: float) -> JointState: ...

    assert not conforms(NoClock, joint_model)
    assert not conforms(NoPhysics, joint_model)


# ------------------------------------------------------------------------------ the two modes, one physics


def run_stepped(joint: SteppedRigidJoint) -> list[JointState]:
    states = []
    for command in PROFILE:
        for _ in range(TICKS_PER_COMMAND):
            state = joint(command, dt_s=DT_S)
        states.append(state)
    return states


def test_stepped_rigid_joint_moves_like_todays_joint_model_part():
    """The stepped form is the same physics as today's JOINT_MODEL part over RigidJointModel."""
    physics = JointModelSettings(inertia_kg_m2=0.01, damping_nm_s_rad=0.02, coulomb_nm=0.01)
    stepped = run_stepped(SteppedRigidJoint(physics=physics, name="hinge"))

    part = joint_model_part(RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.02, coulomb_nm=0.01),
                            name="hinge", period_s=DT_S)
    today = []
    for command in PROFILE:
        for _ in range(TICKS_PER_COMMAND):
            part.command(command)
        today.append(part.read())

    for mine, theirs in zip(stepped, today, strict=True):
        assert (mine.name, list(mine.position), list(mine.velocity)) == (
            theirs.name, list(theirs.position), list(theirs.velocity))


def test_free_running_agrees_with_stepped_for_the_same_command_sequence():
    """We write a command and read the latest state; the sim's own clock decides how far it got."""
    physics = JointModelSettings(inertia_kg_m2=0.01, damping_nm_s_rad=0.02, coulomb_nm=0.01)
    stepped = run_stepped(SteppedRigidJoint(physics=physics, name="hinge"))

    now = [0.0]
    sim = FreeRunning(SteppedRigidJoint(physics=physics, name="hinge"), dt_s=DT_S, clock=lambda: now[0])
    free = []
    for command in PROFILE:
        sim.write(command)
        now[0] += TICKS_PER_COMMAND * DT_S  # the sim's clock runs on; we do not step it
        free.append(sim.read())

    for mine, theirs in zip(free, stepped, strict=True):
        assert list(mine.position) == list(theirs.position) and list(mine.velocity) == list(theirs.velocity)
    assert sim.ticks == len(PROFILE) * TICKS_PER_COMMAND


def test_free_running_reads_are_latest_and_never_advance_it():
    now = [0.0]
    sim = FreeRunning(SteppedRigidJoint(physics=JointModelSettings(inertia_kg_m2=0.01), name="hinge"), dt_s=DT_S,
                      clock=lambda: now[0])
    assert sim.read() is None  # nothing written, nothing simulated yet
    sim.write(effort(0.3))
    now[0] += 5 * DT_S
    first = sim.read()
    assert sim.read() == first and sim.ticks == 5  # same clock, same state: a read does not step
    now[0] += 0.4 * DT_S
    assert sim.read() == first  # less than one tick: still the latest whole tick
