"""`with_drive(servo, drive)`: an integrated servo narrowed by the drive board that runs it.

Hand-computed numbers on a synthetic servo + drive; None stays None (never invented); the derived output inertia makes
the family's joint rungs steppable. The integration test binds the real SteadyWin GIM4305-10 + mjbots moteus-c1
datasheets from robotparts, and is skipped where robotparts is not on disk.
"""

from __future__ import annotations

import math
import pathlib
import sys

import pytest

from robot_models import IntegratedServo as ServoFamily
from robot_models.actuators.servo import IntegratedServo
from robot_models.actuators.servo.compose_drive import drive_torque_ceiling, servo_output_inertia, with_drive
from robot_models.actuators.servo.foc_controller.foc_controller import FocController

SERVO = IntegratedServo(gear_ratio=10.0, kt=0.062, rotor_inertia=1.4e-5, peak_torque=3.47, rated_torque=1.0,
                        max_phase_current=5.6, voltage_min=12.0, voltage_max=36.0, mass=0.14,
                        coulomb_friction=0.05, viscous_friction=0.005)
DRIVE = FocController(voltage_min=10.0, voltage_max=51.0, nominal_voltage=24.0, max_phase_current=20.0,
                      continuous_phase_current=5.0, mass=0.0089)


def test_hand_computed_values():
    station = with_drive(SERVO, DRIVE)
    assert station.max_phase_current == 5.6  # the servo's 5.6 A binds below the c1's 20 A
    assert station.rated_phase_current == 5.0  # the servo states none: the drive's continuous current
    assert (station.voltage_min, station.voltage_max) == (12.0, 36.0)  # max of floors, min of ceilings
    assert math.isclose(station.output_inertia, 1.4e-5 * 100)  # rotor inertia reflected by 10²
    assert math.isclose(drive_torque_ceiling(SERVO, DRIVE), 0.062 * 20.0 * 10.0)  # 12.4 N·m, efficiency 1
    assert station.peak_torque == 3.47  # the servo's own peak binds below the drive's 12.4
    assert math.isclose(station.mass, 0.1489)
    assert station.nominal_voltage == 24.0  # the servo states none: the drive's
    assert station.coulomb_friction == 0.05 and station.rated_torque == 1.0  # untouched fields carried
    assert SERVO.output_inertia is None  # the input is not changed


def test_a_weak_drive_caps_current_and_torque():
    weak = FocController(max_phase_current=2.0)
    station = with_drive(SERVO, weak)
    assert station.max_phase_current == 2.0
    assert math.isclose(station.peak_torque, 0.062 * 2.0 * 10.0)  # 1.24 N·m: the drive binds
    assert (station.voltage_min, station.voltage_max) == (12.0, 36.0)  # the drive states no range: the servo's


def test_never_invents():
    bare = with_drive(IntegratedServo(gear_ratio=10.0), FocController())
    assert bare.output_inertia is None and bare.peak_torque is None and bare.max_phase_current is None
    assert bare.voltage_min is None and bare.mass is None
    assert servo_output_inertia(IntegratedServo(rotor_inertia=1e-5)) is None  # no ratio: nothing to reflect through
    assert drive_torque_ceiling(IntegratedServo(gear_ratio=10.0), DRIVE) is None  # no kt


def test_stated_output_inertia_wins_and_gearbox_inertia_adds():
    assert servo_output_inertia(IntegratedServo(output_inertia=0.003, rotor_inertia=1e-5, gear_ratio=10.0)) == 0.003
    assert math.isclose(servo_output_inertia(IntegratedServo(rotor_inertia=1e-5, gearbox_input_inertia=2e-6,
                                                             gear_ratio=10.0)), 1.2e-3)


@pytest.mark.parametrize("key", ["M1.datasheet", "M2.coulomb_viscous"])
def test_the_station_steps_on_a_named_rung(key):
    joint = ServoFamily[key].from_part(with_drive(SERVO, DRIVE)).joint_model()
    joint.step(0.5, 0.001)
    assert joint.velocity_rad_s > 0.0


def test_without_the_drive_the_servo_alone_cannot_step():
    """The seam this closes: the servo's datasheet states no output inertia, so its rungs could not step."""
    with pytest.raises(Exception, match="output_inertia"):
        ServoFamily["M2.coulomb_viscous"].from_part(SERVO).joint_model()


def test_gim4305_on_a_moteus_c1_from_their_datasheets():
    robotparts = pathlib.Path("/home/bam/bam_ws/src/core/robotparts")
    if not (robotparts / "user" / "parts" / "actuators" / "servo" / "steadywin-gim4305-10").is_dir():
        pytest.skip("robotparts user parts not on this machine")
    sys.path[:0] = [str(robotparts / "python"), str(robotparts)]
    import user

    servo = IntegratedServo.from_part(user.datasheet("steadywin-gim4305-10"))
    drive = FocController.from_part(user.datasheet("mjbots-moteus-c1"), mapping={"max_phase_current": "peak_phase_current"})
    station = with_drive(servo, drive)
    assert station.max_phase_current == min(servo.max_phase_current, drive.max_phase_current)
    assert station.voltage_min == max(servo.voltage_min, drive.voltage_min)
    assert station.voltage_max == min(servo.voltage_max, drive.voltage_max)
    assert math.isclose(station.output_inertia, servo.rotor_inertia * servo.gear_ratio ** 2)
    joint = ServoFamily["M2.coulomb_viscous"].from_part(station).joint_model()
    joint.step(1.0, 0.001)
    assert joint.velocity_rad_s > 0.0
