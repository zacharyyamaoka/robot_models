"""Device-free acceptance for frame checks, carried rests, and zero changes.

Run with ``BAM_LANE_NO_DEVICES=1 python -m pytest -q -s tests/test_homing_frames.py``
and the migration's robot_msgs on PYTHONPATH. The two observations use the
``frame`` component of RobotConfig and the W0.5 ObservedState. Both store named
joint-frame positions. Optional rotor phases are board encoder fractions of a
turn in ``JointState.header.meta['rotor_rev/<joint>']``. The configured rotor
turn is output-referred radians in ``RobotConfig.header.meta['rotor_turn_rad/<joint>']``.
These use the stock Header strings because neither Servo nor ServoState has a
typed field for them. The caller has already verified session continuity when
it hands the final rest reading to carry_frame.
"""

from __future__ import annotations

import ast
import math
from pathlib import Path

import pytest
from robot_msgs.control import JointTable, Servo, ServoState
from robot_msgs.robot import ObservedState, RobotConfig
from robot_msgs.sensor import JointState
from robot_msgs.std import Header


SHOULDER = "arm/shoulder"
CRANK = "arm/crank"
ROTOR_TURN = math.tau / 10
TURN_KEY = "rotor_turn_rad/"
PHASE_KEY = "rotor_rev/"
REFERENCE_STAMP = 1_795_893_200.0
ROTOR_PHASES = {SHOULDER: 0.97, CRANK: 0.4}
REFERENCE_ANGLES = {SHOULDER: math.radians(27), CRANK: math.radians(-14)}


def _config():
    table = JointTable(
        bus="bench",
        joints={
            SHOULDER: Servo(can_id=12, sign=-1, offset_rad=0.31),
            CRANK: Servo(can_id=13, sign=1, offset_rad=-0.23),
        },
    )
    metadata = {f"{TURN_KEY}{joint}": repr(ROTOR_TURN) for joint in table.joints}
    return RobotConfig(
        name="frame fixture",
        header=Header(frame_id="fixture/base", meta=metadata),
        components={"joints": table, "nominal": _sample(REFERENCE_ANGLES, REFERENCE_STAMP)},
    )


def _sample(angles, time_s, phases=None):
    metadata = {f"{PHASE_KEY}{joint}": repr(rev) for joint, rev in (phases or {}).items()}
    return JointState(
        name=tuple(angles),
        position=list(angles.values()),
        velocity=[0.0] * len(angles),
        header=Header(stamp=time_s, frame_id="fixture/base", meta=metadata),
    )


def _reference(with_phase=True, *, verified=True):
    return ObservedState(
        joints=_sample(REFERENCE_ANGLES, REFERENCE_STAMP, ROTOR_PHASES if with_phase else None),
        homed={SHOULDER: verified, CRANK: True},
        source="recorded session end",
    )


@pytest.mark.parametrize("with_phase", [False, True], ids=["position-only", "wrapped-rotor"])
@pytest.mark.parametrize("turns", [-1, 1])
def test_a_single_relatched_turn_is_refused_by_the_joint_name(with_phase, turns):
    from robot_models.homing.frames import FrameVerdict, frame_check

    config = _config()
    reference = _reference(with_phase)
    stamp = REFERENCE_STAMP + 60
    # The physical shoulder moved -0.06 rotor turns across the phase wrap with its frame intact.
    # Use joint names in the opposite order to the reference and fixture's servo table.
    healthy_angles = {CRANK: REFERENCE_ANGLES[CRANK], SHOULDER: REFERENCE_ANGLES[SHOULDER] - 0.06 * ROTOR_TURN}
    phases = {**ROTOR_PHASES, SHOULDER: 0.03} if with_phase else None
    healthy = config.with_components(frame=_sample(healthy_angles, stamp, phases))
    assert frame_check(healthy, reference).ok

    # For the position-only fallback use a motionless rest, so the change is exactly one turn.
    # The rotor-aware case proves the re-latch from the change exceeding the real movement.
    physical_angle = healthy_angles[SHOULDER] if with_phase else REFERENCE_ANGLES[SHOULDER]
    measured = physical_angle + turns * ROTOR_TURN
    mutant_angles = {**healthy_angles, SHOULDER: measured}
    mutant = config.with_components(frame=_sample(mutant_angles, stamp, phases))
    result = frame_check(mutant, reference)
    print(f"{SHOULDER}: hidden frame shift {math.degrees(measured - physical_angle):+.3f}°, {result.detail}")
    assert isinstance(result, FrameVerdict)
    assert not result.ok
    assert SHOULDER in result.detail
    assert "turn" in result.detail.lower()


def test_rotor_evidence_also_refuses_a_fractional_frame_change():
    from robot_models.homing.frames import frame_check

    # Same physical pose and rotor phase, but the joint reading gained a 4° frame offset.
    angles = {**REFERENCE_ANGLES, SHOULDER: REFERENCE_ANGLES[SHOULDER] + math.radians(4)}
    config = _config().with_components(frame=_sample(angles, REFERENCE_STAMP + 60, ROTOR_PHASES))
    result = frame_check(config, _reference())
    assert not result.ok
    assert SHOULDER in result.detail


def test_an_unverified_record_does_not_turn_a_matching_read_into_a_pass():
    from robot_models.homing.frames import frame_check

    current = _sample(REFERENCE_ANGLES, REFERENCE_STAMP + 60, ROTOR_PHASES)
    config = _config().with_components(frame=current)
    assert frame_check(config, _reference()).ok
    unverified = frame_check(config, _reference(verified=False))
    assert not unverified.ok
    assert SHOULDER in unverified.detail
    assert "verif" in unverified.detail.lower()

    # The donor distinguishes an unchecked record from a board with no recording to compare.
    unrecorded = frame_check(config, None)
    assert unrecorded.ok
    assert "no" in unrecorded.detail.lower() and "frame" in unrecorded.detail.lower()


def test_a_time_reversed_observation_cannot_certify_the_frame():
    from robot_models.homing.frames import frame_check

    # The timestamps are from the readings, so copying a receipt cannot make it current.
    stale = _sample(REFERENCE_ANGLES, REFERENCE_STAMP - 60, ROTOR_PHASES)
    result = frame_check(_config().with_components(frame=stale), _reference())
    assert not result.ok
    assert SHOULDER in result.detail
    assert any(word in result.detail.lower() for word in ("stale", "older", "before", "stamp", "time"))


def test_carry_preserves_the_verified_rest_round_trip(tmp_path, monkeypatch):
    from robot_models.homing.frames import carry_frame, frame_check

    monkeypatch.chdir(tmp_path)
    old = _reference()
    original = _config().with_components(frame=old.joints)
    original_path = original.save("original.json")
    original_bytes = original_path.read_bytes()
    # A continuous session moved one output rotor turn without losing its frame. At the
    # next check the old rest alone would make that normal motion look like a re-latch.
    end_angles = {CRANK: REFERENCE_ANGLES[CRANK], SHOULDER: REFERENCE_ANGLES[SHOULDER] + ROTOR_TURN}
    trusted_rest = _sample(end_angles, REFERENCE_STAMP + 60, ROTOR_PHASES)
    carried = carry_frame(original, trusted_rest)
    assert isinstance(carried, RobotConfig)
    assert carried == original.with_components(frame=trusted_rest)
    assert set(tmp_path.iterdir()) == {original_path.resolve()}
    assert original_path.read_bytes() == original_bytes
    assert original["frame"] == old.joints

    # Save is the caller's choice. Use the existing typed storage, outside carry_frame.
    loaded = RobotConfig.load(carried.save("carried.json"))
    assert loaded.to_dict() == carried.to_dict()
    new_reference = old.replace(joints=loaded["frame"])
    fresh = _sample(end_angles, REFERENCE_STAMP + 61, ROTOR_PHASES)
    next_config = loaded.with_components(frame=fresh)
    assert frame_check(next_config, new_reference).ok
    assert not frame_check(next_config, old).ok
    error_deg = math.degrees(loaded["frame"].position_of(SHOULDER) - trusted_rest.position_of(SHOULDER))
    print(f"carried rest: {error_deg:+.3f}° round-trip error")


@pytest.mark.parametrize("joint,delta_deg", [(SHOULDER, 6.5), (CRANK, -3.25)])
def test_shift_zero_changes_only_the_named_joint_at_the_same_board_reading(joint, delta_deg):
    from robot_models.homing.frames import shift_zero

    original = _config()
    names = original.joints.names
    raw = ServoState(name=tuple(original.joints.key(name) for name in names), position=[0.19, -0.46])
    delta = math.radians(delta_deg)
    shifted = shift_zero(original, joint, delta)
    expected_offset = original.joints.joints[joint].offset_rad + delta
    expected = original.with_zero({joint: expected_offset})
    assert isinstance(shifted, RobotConfig)
    assert shifted == expected
    before = original.joints.to_joints(raw).joint_state()
    after = shifted.joints.to_joints(raw).joint_state()
    for name in names:
        actual_shift = after.position_of(name) - before.position_of(name)
        assert actual_shift == pytest.approx(delta if name == joint else 0.0, abs=1e-12)
    shift_error = (after.position_of(joint) - before.position_of(joint)) - delta
    print(f"{joint}: commanded zero shift {delta_deg:+.3f}°, readback error {math.degrees(shift_error):+.9f}°")
    assert shift_zero(shifted, joint, -delta).joints.joints[joint].offset_rad == pytest.approx(
        original.joints.joints[joint].offset_rad, abs=1e-12
    )
    with pytest.raises((KeyError, ValueError), match="unknown_joint"):
        shift_zero(original, "unknown_joint", delta)


def _impure_lines(source):
    backend_roots = {"sim2real", "bam_rack_twin", "bam_ws", "serial", "can", "mujoco", "moteus", "moteus_servo"}
    io_calls = {"open", "write", "write_text", "write_bytes", "save", "savez", "save_npz", "unlink", "mkdir"}
    bad = []
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            modules = [alias.name for alias in node.names]
            if isinstance(node, ast.ImportFrom) and node.module:
                modules.append(node.module)
            if any(module.split(".")[0] in backend_roots or "hardware_interface" in module.lower()
                   or module == "HardwareInterface" for module in modules):
                bad.append(node.lineno)
        elif isinstance(node, ast.Call):
            function = node.func
            name = function.id if isinstance(function, ast.Name) else getattr(function, "attr", "")
            if name in io_calls:
                bad.append(node.lineno)
    return sorted(bad)


def test_frames_have_no_file_writes_or_backend_imports():
    from robot_models.homing import frames

    assert _impure_lines(Path(frames.__file__).read_text(encoding="utf-8")) == []


def test_purity_ruler_rejects_planted_write_and_lazy_backend_import():
    planted = "def write_frame(path):\n    import sim2real\n    path.write_bytes(b'frame')\n"
    assert _impure_lines(planted) == [2, 3]
