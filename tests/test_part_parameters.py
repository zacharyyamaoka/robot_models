"""`<Type>.from_part(datasheet, mapping=None)`: a part's datasheet, assembled in robotparts, bound into a type's
parameters in SI (robotparts PEP 0012, Zach 2026-12-10: "you can optionally pass in a mapping between spec and the
values").

robot_models never imports robotparts, so the datasheet here is a stand-in with the same duck type: robotparts'
free-form `Datasheet` is anything with `.specs`, {part key: Stated} (PEP 0012, revised 2026-12-10), and a Stated is a
`.value` in a `.unit`; the real parts are robotparts' user/acceptance. from_part is the first and only place a model
type meets a part, so each field's unit, kind and sign are checked HERE. Held red: a mapping naming no field refuses, a
value in a unit the field does not take, of the wrong kind or ≤ 0 refuses, and a field the datasheet does not state
stays None rather than a guessed number.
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


# --- a free-form datasheet: `.specs`, or a plain mapping (robotparts PEP 0012, revised 2026-12-10) -------------------

@dataclass(frozen=True)
class FreeForm:
    """What robotparts' free-form Datasheet looks like to robot_models: its specs, {part key: Stated}."""

    specs: dict


FREE = FreeForm({"rated_torque": Said(0.64, "N·m"), "peak_torque": Said(1.28, "N·m"), "kv": Said(129, "rpm/V"),
                 "pole_pairs": Said(5), "rotor_inertia": Said(0.32, "kg·cm²"), "gear_ratio": Said(10, ":1"),
                 "momentary_torque": Said(2.0, "N·m"), "ip_rating": Said("IP54"),
                 "nominal_votlage": Said(36, "V")})


def test_from_part_reads_a_free_form_datasheets_specs_or_a_plain_mapping():
    for datasheet in (FREE, FREE.specs):
        motor = BldcMotor.from_part(datasheet)
        assert motor.peak_torque == 1.28 and math.isclose(motor.kv, 129 * 2 * math.pi / 60)
        assert math.isclose(motor.rotor_inertia, 0.32e-4) and motor.pole_pairs == 5
        assert isinstance(motor.pole_pairs, int) and motor.mass is None
    assert Gearbox.from_part(FREE, mapping={"peak_torque": "momentary_torque"}).peak_torque == 2.0
    servo_m1 = ServoFamily.m1.datasheet.from_part(FREE, mapping={"output_inertia": "rotor_inertia"})
    assert servo_m1.params["gear_ratio"].value == 10


@pytest.mark.parametrize("key, said, message", [
    ("peak_torque", Said(1.28, "N.M"), r"BldcMotor\.peak_torque: unit 'N\.M' is not one this field takes \('N·m'"),
    ("rotor_inertia", Said(0.32, "kg·m"), r"BldcMotor\.rotor_inertia: unit 'kg·m'"),
    ("mass", Said(-140, "g"), r"BldcMotor\.mass is -140: it must be > 0"),
    ("pole_pairs", Said(14.5), r"BldcMotor\.pole_pairs is 14\.5: a whole number"),
    ("rated_torque", Said("1.05", "N·m"), r"BldcMotor\.rated_torque is '1\.05': a number"),
    ("peak_torque", Said({"A": 3.82, "B": 3.47}, "N·m"), r"BldcMotor\.peak_torque is stated per column"),
])
def test_a_value_that_does_not_fit_the_field_refuses_naming_it(key, said, message):
    with pytest.raises((ValueError, TypeError), match=message):
        BldcMotor.from_part({**FREE.specs, key: said})
    with pytest.raises((ValueError, TypeError), match=r"\(part key momentary_torque\)"):
        BldcMotor.from_part({"momentary_torque": Said(2.0, "V")}, mapping={"peak_torque": "momentary_torque"})


def test_missing_counts_the_fields_a_part_states_none_of_and_near_misses_catch_a_typo():
    missing = BldcMotor.missing(FREE)
    assert "mass" in missing and "nominal_voltage" in missing and "peak_torque" not in missing
    assert len(BldcMotor.typed_fields()) - len(missing) == 5  # peak, rated, kv, pole_pairs, rotor_inertia
    assert "peak_torque" in Gearbox.missing({}) and Gearbox.missing(FREE, mapping={"peak_torque": "momentary_torque"}) \
        .count("peak_torque") == 0
    # a free-form datasheet takes any key, so a typo is caught here, beside the field it was meant for
    assert BldcMotor.near_misses(FREE) == {"nominal_votlage": "nominal_voltage"}


# --- a part carries its own parameter_mapping (Zach, 2026-12-11) -------------------------------------------------------

class _Stated:  # a robotparts Spec, duck-typed: a value and a unit (and .si; these tests state SI units only)
    def __init__(self, value, unit):
        self.value, self.unit, self.si = value, unit, value


class _Sheet:  # a robotparts Datasheet, duck-typed: .specs
    def __init__(self, **specs):
        self.specs = specs


class _Part:  # a robotparts RobotPart, duck-typed: its datasheet and its {standard parameter: datasheet key}
    def __init__(self, datasheet, parameter_mapping):
        self.datasheet, self.parameter_mapping = datasheet, parameter_mapping


MOTEUS_LIKE = _Part(_Sheet(peak_phase_current=_Stated(20.0, "A"), voltage_max=_Stated(51.0, "V")),
                    # max_current_a is a driver's name, not FocController's: a shared mapping, read per type
                    {"max_phase_current": "peak_phase_current", "max_current_a": "peak_phase_current"})


def test_from_part_reads_the_parts_own_parameter_mapping():
    from robot_models.actuators.servo.foc_controller.foc_controller import FocController

    drive = FocController.from_part(MOTEUS_LIKE)
    assert (drive.max_phase_current, drive.voltage_max) == (20.0, 51.0)
    assert "max_phase_current" not in FocController.missing(MOTEUS_LIKE)
    assert "peak_phase_current" not in FocController.near_misses(MOTEUS_LIKE)
    # the bare datasheet has no mapping: the field stays unfilled, and the near miss says why
    assert FocController.from_part(MOTEUS_LIKE.datasheet).max_phase_current is None
    assert FocController.near_misses(MOTEUS_LIKE.datasheet)["peak_phase_current"] == "max_phase_current"


def test_an_explicit_mapping_overrides_the_parts_and_still_refuses_a_name_the_type_lacks():
    from robot_models.actuators.servo.foc_controller.foc_controller import FocController

    part = _Part(_Sheet(peak_phase_current=_Stated(20.0, "A"), continuous_phase_current=_Stated(5.0, "A")),
                 {"max_phase_current": "peak_phase_current"})
    drive = FocController.from_part(part, mapping={"max_phase_current": "continuous_phase_current"})
    assert drive.max_phase_current == 5.0
    with pytest.raises(KeyError, match="max_current_a"):
        FocController.from_part(part, mapping={"max_current_a": "peak_phase_current"})


def test_a_model_rung_binds_from_a_part_through_its_mapping_and_refuses_what_it_cannot_fill():
    from robot_models import IntegratedServo as ServoFamily

    part = _Part(_Sheet(inertia_at_output=_Stated(2e-3, "kg·m²"), ratio=_Stated(10.0, "")),
                 {"output_inertia": "inertia_at_output", "gear_ratio": "ratio"})
    ideal = ServoFamily["M0.ideal"].from_part(part)
    assert ideal.values() == {"output_inertia": 2e-3, "gear_ratio": 10.0}
    # Zach, 2026-12-11: "you should get a controlled error if you try to use a model that you cannot fill"
    with pytest.raises(TypeError, match="needs coulomb_friction, viscous_friction"):
        ServoFamily["M2.coulomb_viscous"].from_part(part)
