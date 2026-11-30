"""Generic parts (PEP 0006): a parametric part of every type, the one every description can fall back to.

Written before robot_models.generic: each test states one behaviour of the PEP, and test_the_gates_go_red proves the
checks that guard the defaults can fail.
"""

from __future__ import annotations

import math
import subprocess
import sys

import pytest

from robot_models.ladder import ladders

generic_module = pytest.importorskip("robot_models.generic")
from robot_models.generic import (  # noqa: E402
    BASES,
    REALNESS,
    Default,
    Filled,
    GenericPart,
    OutsideRange,
    UnknownParameter,
    defaults,
    fill,
    generic,
)

TYPES = sorted(ladders())


def test_all_thirteen_types_have_a_generic_part():
    assert len(TYPES) == 13
    for type_name in TYPES:
        assert isinstance(generic(type_name), GenericPart)


@pytest.mark.parametrize("type_name", TYPES)
def test_every_vocabulary_parameter_has_a_default_with_its_basis(type_name):
    ladder = ladders()[type_name]
    table = defaults(type_name)
    assert sorted(table) == sorted(ladder.names), "one default per vocabulary parameter, no more, no less"
    for name, default in table.items():
        assert isinstance(default, Default), name
        assert default.basis in BASES, name
        assert default.why.strip(), f"{type_name}.{name}: say why this value"
        if default.has_range:
            assert default.range_basis in BASES, name
            assert default.low is None or default.high is None or default.low <= default.high, name
            assert default.contains(default.value), f"{type_name}.{name}: the default sits outside its own range"


@pytest.mark.parametrize("type_name", TYPES)
def test_every_rung_runs_on_the_generic_part_alone(type_name):
    """Every parameter any rung needs or reads is filled, so every rung can run on a generic part."""
    ladder = ladders()[type_name]
    for key in ladder.keys:
        filled = fill(type_name, key)
        assert set(filled.values) == set(ladder.holds(key)), key
        assert filled.realness == "generic"
        assert set(filled.generic) == set(ladder.holds(key))


def test_a_generic_value_is_never_presented_as_maker_or_measured_data():
    """WHY (Zach, 2026-11-30, and the brief): a generic value is chosen, never a maker's or a measured value."""
    assert "datasheet" not in BASES and "measured" not in BASES and "manufacturer" not in BASES
    servo = generic("integrated_servo", peak_torque=40.0)
    values = servo.as_values()
    for name, value in values.items():
        assert value.basis.value == "chosen", name
        assert value.source.startswith("generic integrated_servo"), (name, value.source)
    assert "set by the caller" in values["peak_torque"].source
    assert "default" in values["rated_torque"].source


def test_one_call_builds_a_conveyor_by_length_width_and_speed():
    belt = generic("conveyor", belt_length=3.0, belt_width=0.6, max_belt_speed=0.4)
    assert (belt.belt_length, belt.belt_width, belt.max_belt_speed) == (3.0, 0.6, 0.4)
    assert belt.overridden == ("belt_length", "belt_width", "max_belt_speed")
    assert belt.part_id == "generic/conveyor"
    assert belt.realness == "generic"


def test_one_call_builds_a_servo_by_torque_and_speed():
    servo = generic("integrated_servo", peak_torque=40.0, max_output_speed=3.0)
    assert servo["peak_torque"] == 40.0 and servo.max_output_speed == 3.0
    assert servo.rated_torque == defaults("integrated_servo")["rated_torque"].value


def test_one_call_builds_an_arm_with_its_limits_set():
    limits = ((-math.pi, math.pi),) * 6
    arm = generic("rigid_body_chain", joint_position_limits=limits)
    assert arm.joint_position_limits == limits
    assert len(arm.link_geometry) == 6


def test_an_override_outside_the_range_is_a_named_error_unless_allowed():
    with pytest.raises(OutsideRange, match="peak_torque"):
        generic("integrated_servo", peak_torque=1e6)
    with pytest.raises(OutsideRange, match="joint_position_limits"):
        generic("rigid_body_chain", joint_position_limits=((-100.0, 100.0),) * 6)
    allowed = generic("integrated_servo", peak_torque=1e6, allow_outside=True)
    assert allowed.peak_torque == 1e6
    assert allowed.outside_range == ("peak_torque",)


def test_an_unknown_name_is_a_named_error_with_a_hint():
    with pytest.raises(UnknownParameter, match="peak_torque"):
        generic("integrated_servo", peak_torq=3.0)
    with pytest.raises(UnknownParameter, match="coulomb_friction"):
        generic("integrated_servo", frictionloss_nm=0.1)  # an alias: say the type's own name
    with pytest.raises(KeyError, match="conveyor"):
        generic("conveyer")


def test_with_values_returns_a_new_part_and_leaves_the_old_one():
    servo = generic("integrated_servo")
    stronger = servo.with_values(peak_torque=50.0)
    assert stronger.peak_torque == 50.0 and servo.peak_torque != 50.0
    assert stronger.overridden == ("peak_torque",) and servo.overridden == ()


def test_fill_tops_up_a_catalogue_part_and_says_which_values_are_generic():
    stated = {"output_inertia": 0.002, "gear_ratio": 6.0, "coulomb_friction": 0.1}
    filled = fill("integrated_servo", "M3.stribeck", stated, part="some-catalogue-part")
    assert isinstance(filled, Filled)
    assert filled.values["gear_ratio"] == 6.0
    assert set(filled.generic) >= {"viscous_friction", "breakaway_torque", "stribeck_velocity"}
    assert set(filled.stated) == set(stated)
    assert filled.realness == "catalogue + generic"
    # the ladder's own fallback: the stated values alone reach M0.ideal (M2 also needs viscous_friction)
    assert filled.reached == "M1.datasheet"
    assert filled.part == "some-catalogue-part"


def test_fill_with_every_needed_value_stated_has_no_generic_values():
    stated = {"output_inertia": 0.002, "gear_ratio": 6.0, "coulomb_friction": 0.1, "viscous_friction": 0.01}
    filled = fill("integrated_servo", "M2.coulomb_viscous", stated, part="p", optional=False)
    assert filled.generic == ()
    assert filled.realness == "catalogue"
    assert filled.reached == "M2.coulomb_viscous"


def test_fill_keeps_a_real_value_outside_the_generic_range():
    """A range guards what a caller sets on a generic part; a real part's stated value is what it is."""
    filled = fill("integrated_servo", "M0.ideal", {"output_inertia": 1e4, "gear_ratio": 6.0}, part="p")
    assert filled.values["output_inertia"] == 1e4


def test_fill_from_no_part_is_the_generic_part():
    filled = fill("conveyor", "M2.coulomb_viscous")
    assert filled.part == "generic/conveyor" and filled.realness == "generic" and filled.reached == ""


def test_realness_names_the_three_machines():
    assert tuple(REALNESS) == ("generic", "catalogue", "calibrated")


def test_the_generic_core_imports_with_the_stdlib_only():
    code = ("import sys; import robot_models.generic as g; g.generic('integrated_servo'); "
            "heavy = [m for m in ('numpy', 'robot_msgs') if m in sys.modules]; print(heavy)")
    result = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True)
    assert result.stdout.strip() == "[]", result.stdout


def test_the_gates_go_red():
    """Each guard on a Default fails on a planted bad record."""
    with pytest.raises(ValueError, match="basis"):
        Default(1.0, "datasheet", "a maker's number")
    with pytest.raises(ValueError, match="why"):
        Default(1.0, "chosen", " ")
    with pytest.raises(ValueError, match="outside"):
        Default(5.0, "chosen", "x", low=0.0, high=1.0)
    with pytest.raises(ValueError, match="reference"):
        Default(1.0, "typical", "a population", low=0.0, high=2.0)  # typical needs its reference
