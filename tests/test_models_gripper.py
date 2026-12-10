"""Frozen acceptance ruler for the gripper's runnable rungs: M0.tcp, M1.width_map, M2.contact.

The spec is src/robot_models/end_effectors/gripper/ladder.py:

    M0.tcp        tool = flange · tcp_offset
    M1.width_map  width = finger_width_map(command)
    M2.contact    force = grip_force_map(command), each pad's normal force; the object holds while, at each
                  contact, |tangential| <= contact_friction·force (two pads hold about twice one pad's)

The implementation lives in robot_models.end_effectors.gripper.models and may NOT edit this file.

API pinned here (all SI; poses are 4x4 homogeneous numpy matrices):

    TcpParameters(tcp_offset)                                   M0.tcp, frozen
    WidthMapParameters(tcp_offset, finger_width_map)            M1.width_map, frozen, subclasses TcpParameters
    ContactParameters(tcp_offset, finger_width_map,
                      grip_force_map, contact_friction)         M2.contact, frozen, subclasses WidthMapParameters

        tcp_offset        ((x, y, z) m, (roll, pitch, yaw) rad), rotation = Rz(yaw)·Ry(pitch)·Rx(roll)
                          (the generic IDENTITY_POSE convention, fixed-axis roll-pitch-yaw as URDF)
        finger_width_map  {command: width m}, piecewise linear between knots, clamped outside them
        grip_force_map    {command: pad normal force N}, piecewise linear, clamped
        contact_friction  Coulomb coefficient, dimensionless

    tool_pose(parameters, flange_pose) -> 4x4                  M0.tcp
    finger_width(parameters, command) -> float m               M1.width_map
    pad_force(parameters, command) -> float N                  M2.contact (one pad)
    max_holding_load(parameters, command, contacts=2) -> N     M2.contact: contacts·contact_friction·pad_force
    holds(parameters, command, tangential_load_n, contacts=2) -> bool   |load| <= max_holding_load

    fit_tcp(flange_poses, tool_poses) -> TcpParameters
    fit_width_map(base, knot_commands, commands, widths) -> WidthMapParameters      (base: TcpParameters)
    fit_contact(base, knot_commands, commands, pad_forces_n, slip_commands, slip_loads_n, contacts=2)
        -> ContactParameters                                                        (base: WidthMapParameters)
    Each fit raises ValueError when it has fewer observations than unknowns.
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from robot_models.end_effectors.gripper.models import (
    ContactParameters,
    TcpParameters,
    WidthMapParameters,
    finger_width,
    fit_contact,
    fit_tcp,
    fit_width_map,
    holds,
    max_holding_load,
    pad_force,
    tool_pose,
)
from robot_models.generic import generic

SEEDS = (3, 17, 2026)
GENERIC = generic("gripper")


# --- hand-written geometry, independent of the implementation ------------------------------------------------------

def rotation_x(angle: float) -> np.ndarray:
    cosine, sine = math.cos(angle), math.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, cosine, -sine], [0.0, sine, cosine]])


def rotation_y(angle: float) -> np.ndarray:
    cosine, sine = math.cos(angle), math.sin(angle)
    return np.array([[cosine, 0.0, sine], [0.0, 1.0, 0.0], [-sine, 0.0, cosine]])


def rotation_z(angle: float) -> np.ndarray:
    cosine, sine = math.cos(angle), math.sin(angle)
    return np.array([[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]])


def pose_matrix(offset) -> np.ndarray:
    """((x, y, z), (roll, pitch, yaw)) -> 4x4, rotation Rz(yaw)·Ry(pitch)·Rx(roll)."""
    (x, y, z), (roll, pitch, yaw) = offset
    pose = np.eye(4)
    pose[:3, :3] = rotation_z(yaw) @ rotation_y(pitch) @ rotation_x(roll)
    pose[:3, 3] = (x, y, z)
    return pose


def random_offset(rng: np.random.Generator):
    # WHY a box around the generic default and not generic's range: tcp_offset has no range in generic("gripper")
    # (a pose is unbounded); ±0.1 m and ±0.5 rad cover real grippers and stay far from roll-pitch-yaw gimbal lock.
    default_position, _ = GENERIC.tcp_offset
    position = tuple(float(value) for value in np.asarray(default_position) + rng.uniform(-0.1, 0.1, 3))
    angles = tuple(float(value) for value in rng.uniform(-0.5, 0.5, 3))
    return (position, angles)


def random_flange_pose(rng: np.random.Generator) -> np.ndarray:
    position = tuple(float(value) for value in rng.uniform(-0.8, 0.8, 3))
    angles = tuple(float(value) for value in rng.uniform(-math.pi, math.pi, 3))
    return pose_matrix((position, angles))


def generic_range(name: str) -> tuple[float, float]:
    default = GENERIC.defaults[name]
    return default.low, default.high


def contact_from_generic(**overrides) -> ContactParameters:
    values = dict(tcp_offset=GENERIC.tcp_offset, finger_width_map=dict(GENERIC.finger_width_map),
                  grip_force_map=dict(GENERIC.grip_force_map), contact_friction=GENERIC.contact_friction)
    values.update(overrides)
    return ContactParameters(**values)


# --- the dataclasses ------------------------------------------------------------------------------------------------

def test_parameter_fields_are_the_ladder_canonical_names():
    assert [field.name for field in dataclasses.fields(TcpParameters)] == ["tcp_offset"]
    assert [field.name for field in dataclasses.fields(WidthMapParameters)] == ["tcp_offset", "finger_width_map"]
    assert [field.name for field in dataclasses.fields(ContactParameters)] == [
        "tcp_offset", "finger_width_map", "grip_force_map", "contact_friction"]


def test_parameters_are_frozen_and_chain_their_base_rungs():
    parameters = contact_from_generic()
    with pytest.raises(dataclasses.FrozenInstanceError):
        parameters.contact_friction = 0.1  # type: ignore[misc]
    assert isinstance(parameters, WidthMapParameters)
    assert isinstance(parameters, TcpParameters)
    assert issubclass(WidthMapParameters, TcpParameters)


# --- M0.tcp: tool = flange · tcp_offset -----------------------------------------------------------------------------

def test_m0_identity_offset_puts_the_tool_on_the_flange():
    flange = random_flange_pose(np.random.default_rng(1))
    tool = tool_pose(TcpParameters(tcp_offset=((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))), flange)
    np.testing.assert_allclose(tool, flange, atol=1e-12)


def test_m0_offset_is_expressed_in_the_flange_frame():
    # Hand-derived: flange turned +90° about x sends its z axis to world -y, so a 0.15 m tcp along flange z lands at
    # flange position + (0, -0.15, 0).
    flange = np.eye(4)
    flange[:3, :3] = rotation_x(math.pi / 2)
    flange[:3, 3] = (0.2, 0.3, 0.4)
    tool = tool_pose(TcpParameters(tcp_offset=((0.0, 0.0, 0.15), (0.0, 0.0, 0.0))), flange)
    np.testing.assert_allclose(tool[:3, 3], (0.2, 0.15, 0.4), atol=1e-12)
    np.testing.assert_allclose(tool[:3, :3], flange[:3, :3], atol=1e-12)
    np.testing.assert_allclose(tool[3], (0.0, 0.0, 0.0, 1.0), atol=0.0)


def test_m0_roll_pitch_yaw_is_fixed_axis_z_y_x():
    roll, pitch, yaw = 0.3, -0.2, 0.4
    tool = tool_pose(TcpParameters(tcp_offset=((0.0, 0.0, 0.0), (roll, pitch, yaw))), np.eye(4))
    expected = rotation_z(yaw) @ rotation_y(pitch) @ rotation_x(roll)
    np.testing.assert_allclose(tool[:3, :3], expected, atol=1e-12)
    # and NOT the other order: the ruler would otherwise accept either convention
    assert not np.allclose(tool[:3, :3], rotation_x(roll) @ rotation_y(pitch) @ rotation_z(yaw), atol=1e-6)


def test_m0_generic_tool_is_150_mm_along_the_flange_axis():
    tool = tool_pose(TcpParameters(tcp_offset=GENERIC.tcp_offset), np.eye(4))
    np.testing.assert_allclose(tool[:3, 3], (0.0, 0.0, 0.15), atol=1e-12)


def test_m0_composes_as_a_matrix_product_and_is_pure():
    rng = np.random.default_rng(5)
    offset = random_offset(rng)
    flange = random_flange_pose(rng)
    flange_before = flange.copy()
    tool = tool_pose(TcpParameters(tcp_offset=offset), flange)
    np.testing.assert_allclose(tool, flange @ pose_matrix(offset), atol=1e-12)
    np.testing.assert_array_equal(flange, flange_before)


@pytest.mark.parametrize("seed", SEEDS)
def test_m0_fit_recovers_a_sealed_tcp_offset(seed):
    rng = np.random.default_rng(seed)
    truth = random_offset(rng)
    flanges = [random_flange_pose(rng) for _ in range(40)]
    tools = []
    for flange in flanges:
        tool = flange @ pose_matrix(truth)
        tool[:3, 3] += rng.normal(0.0, 1e-4, 3)  # 0.1 mm position noise, a tracker's
        tools.append(tool)
    fitted = fit_tcp(flanges, tools)
    assert isinstance(fitted, TcpParameters)
    recovered = tool_pose(fitted, np.eye(4))
    # WHY 0.1 mm: 40 poses of 0.1 mm noise average to ~0.016 mm per axis; 0.1 mm is >5 sigma, yet far below the
    # 1 mm tool gate (sim2real TOOL_GATE_MM) and below any offset a wrong fit would give.
    np.testing.assert_allclose(recovered[:3, 3], pose_matrix(truth)[:3, 3], atol=1e-4)
    # WHY 1e-6: the rotations carry no noise, so the orientation must come back exactly up to float rounding.
    np.testing.assert_allclose(recovered[:3, :3], pose_matrix(truth)[:3, :3], atol=1e-6)


def test_m0_fit_needs_at_least_one_pose():
    with pytest.raises(ValueError):
        fit_tcp([], [])


# --- M1.width_map: width = finger_width_map(command) ----------------------------------------------------------------

def test_m1_width_map_is_exact_at_knots_linear_between_and_clamped_outside():
    parameters = WidthMapParameters(tcp_offset=GENERIC.tcp_offset, finger_width_map={0.0: 0.085, 1.0: 0.0})
    assert finger_width(parameters, 0.0) == pytest.approx(0.085, abs=1e-15)
    assert finger_width(parameters, 1.0) == pytest.approx(0.0, abs=1e-15)
    assert finger_width(parameters, 0.5) == pytest.approx(0.0425, abs=1e-15)
    assert finger_width(parameters, 0.25) == pytest.approx(0.06375, abs=1e-15)
    # beyond the stroke the fingers stop at the last knot
    assert finger_width(parameters, -0.5) == pytest.approx(0.085, abs=1e-15)
    assert finger_width(parameters, 1.5) == pytest.approx(0.0, abs=1e-15)


def test_m1_width_map_reads_knots_in_command_order_whatever_the_dict_order():
    parameters = WidthMapParameters(tcp_offset=GENERIC.tcp_offset,
                                    finger_width_map={1.0: 0.0, 0.0: 0.1, 0.5: 0.08})
    assert finger_width(parameters, 0.25) == pytest.approx(0.09, abs=1e-15)
    assert finger_width(parameters, 0.75) == pytest.approx(0.04, abs=1e-15)


def test_m1_rejects_an_empty_width_map():
    with pytest.raises(ValueError):
        WidthMapParameters(tcp_offset=GENERIC.tcp_offset, finger_width_map={})


def random_width_map(rng: np.random.Generator) -> dict[float, float]:
    low, high = generic_range("finger_width_map")  # [0, 1] m
    open_width = float(rng.uniform(0.03, 0.3))
    closed_width = float(rng.uniform(low, 0.01))
    middle_width = float(rng.uniform(closed_width, open_width))
    widths = {0.0: open_width, 0.5: middle_width, 1.0: closed_width}
    assert all(low <= width <= high for width in widths.values())
    return widths


@pytest.mark.parametrize("seed", SEEDS)
def test_m1_fit_recovers_a_sealed_width_map(seed):
    rng = np.random.default_rng(seed)
    truth = WidthMapParameters(tcp_offset=random_offset(rng), finger_width_map=random_width_map(rng))
    commands = rng.uniform(0.0, 1.0, 200)
    widths = [finger_width(truth, float(command)) + rng.normal(0.0, 5e-5) for command in commands]  # 0.05 mm caliper
    base = TcpParameters(tcp_offset=truth.tcp_offset)
    fitted = fit_width_map(base, (0.0, 0.5, 1.0), commands, widths)
    assert isinstance(fitted, WidthMapParameters)
    assert fitted.tcp_offset == truth.tcp_offset  # the base rung's values pass through unchanged
    # WHY 0.05 mm: 200 samples over 3 hat functions put ~67 behind each knot, ~0.006 mm std; 0.05 mm is ~8 sigma and
    # still well inside a millimetre a wrong map would miss by.
    for knot, width in truth.finger_width_map.items():
        assert finger_width(fitted, knot) == pytest.approx(width, abs=5e-5)


def test_m1_fit_needs_more_samples_than_knots():
    base = TcpParameters(tcp_offset=GENERIC.tcp_offset)
    with pytest.raises(ValueError):
        fit_width_map(base, (0.0, 0.5, 1.0), [0.1, 0.9], [0.08, 0.01])


# --- M2.contact: per-pad force, Coulomb cone at each contact ---------------------------------------------------------

def test_m2_generic_pad_force_and_holding_load_by_hand():
    parameters = contact_from_generic()
    assert pad_force(parameters, 1.0) == pytest.approx(50.0, abs=1e-12)
    assert pad_force(parameters, 0.5) == pytest.approx(25.0, abs=1e-12)
    assert pad_force(parameters, 0.0) == pytest.approx(0.0, abs=1e-12)
    # two pads at 50 N each, mu 0.8: 2 · 0.8 · 50 = 80 N of tangential load
    assert max_holding_load(parameters, 1.0) == pytest.approx(80.0, abs=1e-12)
    assert max_holding_load(parameters, 1.0, contacts=1) == pytest.approx(40.0, abs=1e-12)


def test_m2_holds_inside_the_cone_and_slips_just_outside_it():
    parameters = contact_from_generic()
    limit = max_holding_load(parameters, 1.0)
    assert holds(parameters, 1.0, limit)          # on the cone: |tangential| <= mu·force holds
    assert holds(parameters, 1.0, -limit)         # the cone is symmetric: |tangential|
    assert holds(parameters, 1.0, 0.5 * limit)
    assert not holds(parameters, 1.0, limit * (1.0 + 1e-6))
    assert not holds(parameters, 1.0, -limit * (1.0 + 1e-6))
    assert not holds(parameters, 0.0, 1e-9)       # an open gripper presses nothing, holds nothing


@pytest.mark.parametrize("command", (0.2, 0.6, 1.0))
def test_m2_two_pads_hold_twice_one_pad(command):
    parameters = contact_from_generic(contact_friction=0.6)
    one_pad = max_holding_load(parameters, command, contacts=1)
    assert one_pad > 0.0
    assert max_holding_load(parameters, command, contacts=2) == pytest.approx(2.0 * one_pad, rel=1e-12)
    load = 1.5 * one_pad
    assert holds(parameters, command, load, contacts=2)
    assert not holds(parameters, command, load, contacts=1)


def random_force_map(rng: np.random.Generator) -> dict[float, float]:
    low, high = generic_range("grip_force_map")  # [0, 2000] N per pad
    full_force = float(rng.uniform(20.0, 1500.0))
    middle_force = float(rng.uniform(0.3, 0.7)) * full_force
    forces = {0.0: 0.0, 0.5: middle_force, 1.0: full_force}
    assert all(low <= force <= high for force in forces.values())
    return forces


@pytest.mark.parametrize("seed", SEEDS)
def test_m2_fit_recovers_a_sealed_force_map_and_friction(seed):
    rng = np.random.default_rng(seed)
    friction_low, friction_high = generic_range("contact_friction")
    truth = ContactParameters(tcp_offset=random_offset(rng), finger_width_map=random_width_map(rng),
                              grip_force_map=random_force_map(rng),
                              contact_friction=float(rng.uniform(friction_low, friction_high)))
    # a force gauge squeezed between the jaws: one pad's normal force, 0.5 N noise
    commands = rng.uniform(0.0, 1.0, 200)
    pad_forces = [pad_force(truth, float(command)) + rng.normal(0.0, 0.5) for command in commands]
    # pull tests: the tangential load at which the held object slips, 1 % noise
    slip_commands = rng.uniform(0.3, 1.0, 50)
    slip_loads = [max_holding_load(truth, float(command)) * (1.0 + rng.normal(0.0, 0.01))
                  for command in slip_commands]
    base = WidthMapParameters(tcp_offset=truth.tcp_offset, finger_width_map=truth.finger_width_map)
    fitted = fit_contact(base, (0.0, 0.5, 1.0), commands, pad_forces, slip_commands, slip_loads)
    assert isinstance(fitted, ContactParameters)
    assert fitted.tcp_offset == truth.tcp_offset
    assert fitted.finger_width_map == truth.finger_width_map
    # WHY 0.3 N: ~67 gauge readings of 0.5 N noise behind each knot give ~0.06 N std; 0.3 N is ~5 sigma and tiny next
    # to the 20-1500 N forces drawn.
    for knot, force in truth.grip_force_map.items():
        assert pad_force(fitted, knot) == pytest.approx(force, abs=0.3)
    # WHY 1 % relative: 50 slips of 1 % noise give ~0.14 % std on the friction, plus the force map's small error.
    assert fitted.contact_friction == pytest.approx(truth.contact_friction, rel=0.01)


def test_m2_fit_needs_slip_observations_for_friction():
    base = WidthMapParameters(tcp_offset=GENERIC.tcp_offset, finger_width_map=dict(GENERIC.finger_width_map))
    commands = np.linspace(0.0, 1.0, 20)
    with pytest.raises(ValueError):
        fit_contact(base, (0.0, 1.0), commands, 50.0 * commands, [], [])


# --- the fallback chain: a rung with its extras neutral is its base rung -------------------------------------------

@pytest.mark.parametrize("seed", SEEDS)
def test_m1_tool_pose_is_m0s(seed):
    rng = np.random.default_rng(seed)
    offset = random_offset(rng)
    flange = random_flange_pose(rng)
    m0 = TcpParameters(tcp_offset=offset)
    m1 = WidthMapParameters(tcp_offset=offset, finger_width_map=random_width_map(rng))
    np.testing.assert_array_equal(tool_pose(m1, flange), tool_pose(m0, flange))


@pytest.mark.parametrize("seed", SEEDS)
def test_m2_tool_pose_and_width_are_m1s(seed):
    rng = np.random.default_rng(seed)
    m1 = WidthMapParameters(tcp_offset=random_offset(rng), finger_width_map=random_width_map(rng))
    m2 = ContactParameters(tcp_offset=m1.tcp_offset, finger_width_map=m1.finger_width_map,
                           grip_force_map=random_force_map(rng), contact_friction=0.8)
    flange = random_flange_pose(rng)
    np.testing.assert_array_equal(tool_pose(m2, flange), tool_pose(m1, flange))
    for command in np.linspace(-0.2, 1.2, 15):
        assert finger_width(m2, float(command)) == finger_width(m1, float(command))


@pytest.mark.parametrize("neutral", (
    {"contact_friction": 0.0},
    {"grip_force_map": {0.0: 0.0, 1.0: 0.0}},
))
def test_m2_with_no_friction_or_no_force_holds_nothing_beyond_the_rigid_tool(neutral):
    # M2.contact's extras at neutral: the cone collapses, so M2 grips nothing, as M1 (no contact model) states.
    parameters = contact_from_generic(**neutral)
    for command in (0.0, 0.5, 1.0):
        assert max_holding_load(parameters, command) == 0.0
        assert holds(parameters, command, 0.0)
        assert not holds(parameters, command, 1e-9)
