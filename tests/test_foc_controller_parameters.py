"""`FocController`: a field-oriented-control drive board's parameters in SI, bound from a part's datasheet.

Held red: every field the foc_controller ladder also knows is spelled the ladder's canonical way (never an alias), the
ladder's M1.delay_loop and M2.ceiling_heat names are all fields, and a stated value in a unit the field does not take
refuses rather than binding a wrong number.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import pytest

from robot_models.actuators.servo.foc_controller.foc_controller import FocController
from robot_models.ladder import ladders
from robot_models.part_parameters import PartParameters

LADDER = ladders()["foc_controller"]


@dataclass(frozen=True)
class Said:
    """What robotparts' Stated looks like to robot_models: a value and its unit."""

    value: object
    unit: str = ""


def test_it_is_a_part_type():
    assert issubclass(FocController, PartParameters)


def test_the_ladders_delay_loop_and_ceiling_heat_names_are_all_fields():
    needed = set(LADDER.parameters("M2.ceiling_heat"))  # M2 includes M1's names
    assert {"command_latency", "current_loop_bandwidth", "torque_scale", "voltage_available",
            "board_thermal_resistance", "board_thermal_time_constant"} <= needed
    assert needed <= set(FocController.typed_fields())


def test_every_field_the_ladder_knows_is_its_canonical_name():
    known = set(LADDER.names) | {alias.name for alias in LADDER.aliases}
    for name in FocController.typed_fields():
        if name in known:
            assert LADDER.canonical(name) == name, f"{name} is an alias of {LADDER.canonical(name)}"
    # no field is spelled as one of the ladder's aliases (command_delay_s, current_loop_hz, ...)
    assert not set(FocController.typed_fields()) & {alias.name for alias in LADDER.aliases}


def test_the_datasheet_fields_a_drive_board_states():
    for name in ("voltage_min", "voltage_max", "max_phase_current", "continuous_phase_current", "pwm_frequency",
                 "mass"):
        assert name in FocController.typed_fields()


def test_from_part_converts_to_si_and_leaves_gaps_as_none():
    drive = FocController.from_part({
        "voltage_min": Said(10.0, "V"), "voltage_max": Said(44.0, "V"), "max_phase_current": Said(100.0, "A"),
        "continuous_phase_current": Said(12.0, "A"), "mass": Said(14.2, "g"), "pwm_frequency": Said(30.0, "kHz"),
        "command_latency": Said(0.5, "ms"), "current_loop_bandwidth": Said(1.2, "kHz"),
        "board_thermal_resistance": Said(3.0, "K/W"), "torque_scale": Said(98, "%"),
    })
    assert drive.voltage_max == 44.0 and drive.max_phase_current == 100.0
    assert math.isclose(drive.mass, 0.0142) and math.isclose(drive.pwm_frequency, 30e3)
    assert math.isclose(drive.command_latency, 5e-4) and math.isclose(drive.current_loop_bandwidth, 1200.0)
    assert drive.board_thermal_resistance == 3.0 and math.isclose(drive.torque_scale, 0.98)
    assert drive.voltage_available is None and drive.board_thermal_time_constant is None  # never guessed


def test_a_value_in_a_unit_the_field_does_not_take_refuses():
    with pytest.raises(ValueError, match=r"FocController\.command_latency: unit 'Hz'"):
        FocController.from_part({"command_latency": Said(1.0, "Hz")})
