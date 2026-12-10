"""`<Type>.from_part(datasheet, mapping=None)`: a part's datasheet, assembled in robotparts, bound into a type's
parameters in SI (robotparts PEP 0012, Zach 2026-12-10: "you can optionally pass in a mapping between spec and the
values").

robot_models never imports robotparts, so the datasheet here is a stand-in with the same duck type: a field is None
or a value with `.value`, `.si`; the real parts are robotparts' user/acceptance. Held red: a mapping naming no field
refuses, and a field the datasheet does not state stays None rather than a guessed number.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import pytest

from robot_models import IntegratedServo as ServoFamily
from robot_models.actuators.servo import BldcMotor, Gearbox, IntegratedServo
from robot_models.units import to_si


@dataclass(frozen=True)
class Said:
    """What robotparts' Stated looks like to robot_models: a value, its unit, and that value in SI."""

    value: object
    unit: str = ""

    @property
    def si(self) -> float:
        return to_si(self.value, self.unit)


@dataclass(frozen=True)
class Sheet:
    rated_torque: Said | None = None
    peak_torque: Said | None = None
    kv: Said | None = None
    pole_pairs: Said | None = None
    rotor_inertia: Said | None = None
    gear_ratio: Said | None = None
    extra: dict = field(default_factory=dict)


SHEET = Sheet(rated_torque=Said(0.64, "N·m"), peak_torque=Said(1.28, "N·m"), kv=Said(129, "rpm/V"),
              pole_pairs=Said(5), rotor_inertia=Said(0.32, "kg·cm²"), gear_ratio=Said(10, ":1"),
              extra={"momentary_torque": Said(2.0, "N·m")})


def test_from_part_binds_every_stated_field_in_si():
    motor = BldcMotor.from_part(SHEET)
    assert motor.peak_torque == 1.28 and math.isclose(motor.kv, 129 * 2 * math.pi / 60)
    assert math.isclose(motor.rotor_inertia, 0.32e-4)
    assert motor.pole_pairs == 5 and isinstance(motor.pole_pairs, int)  # a count keeps its integer
    assert motor.mass is None and motor.encoder_bits is None  # a gap stays a gap, never a guessed number


def test_a_plain_number_is_already_si():
    assert BldcMotor.from_part(Sheet(rated_torque=0.5)).rated_torque == 0.5


def test_a_mapping_reads_a_model_field_from_a_differently_named_part_field():
    motor = BldcMotor.from_part(SHEET, mapping={"peak_torque": "rated_torque"})
    assert motor.peak_torque == 0.64 and motor.rated_torque == 0.64
    gearbox = Gearbox.from_part(SHEET, mapping={"peak_torque": "momentary_torque"})  # an extra, by its source's name
    assert gearbox.peak_torque == 2.0 and gearbox.gear_ratio == 10
    with pytest.raises(KeyError, match="mapping names peak_torq, no field of BldcMotor"):
        BldcMotor.from_part(SHEET, mapping={"peak_torq": "rated_torque"})


def test_the_servo_extends_the_motor_and_m1_binds_the_same_way():
    servo = IntegratedServo.from_part(SHEET)
    assert servo.gear_ratio == 10 and servo.peak_torque == 1.28
    assert set(BldcMotor.typed_fields()) < set(IntegratedServo.typed_fields())
    m1 = ServoFamily.m1.datasheet.from_part(SHEET, mapping={"output_inertia": "rotor_inertia"})  # M0 needs it
    assert m1.params["gear_ratio"].value == 10 and math.isclose(m1.params["output_inertia"].value, 0.32e-4)
    bound = ServoFamily.m1.datasheet.from_part(servo, mapping={"output_inertia": "rotor_inertia"})
    assert bound.params["peak_torque"].value == 1.28  # already bound: SI as is
