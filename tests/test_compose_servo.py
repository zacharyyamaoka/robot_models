"""`compose_servo(motor, gearbox, drive=None)`: one nominal integrated servo from its constituents' datasheets.

Held red: hand-computed numbers for a synthetic motor + gearbox (reflected inertia, torque capped by the weaker of
motor and gearbox, speed divided by the ratio); a needed input that is None gives None, never a guessed number; the
drive narrows the supply range and the phase currents. The integration test composes the CAN 11 pendulum's real JMC
60ASM200 + StepperOnline AD60 1:10 datasheets from robotparts, and is skipped where robotparts is not on disk.
"""

from __future__ import annotations

import math
import pathlib
import subprocess

import pytest

from robot_models import IntegratedServo as ServoFamily
from robot_models.actuators.servo import BldcMotor, Gearbox, IntegratedServo
from robot_models.actuators.servo.compose import compose_servo
from robot_models.actuators.servo.foc_controller.foc_controller import FocController

RPM = 2 * math.pi / 60

MOTOR = BldcMotor(peak_torque=2.0, rated_torque=0.5, max_output_speed=3000 * RPM, rated_speed=2000 * RPM,
                  rated_power=100.0, kt=0.1, kv=100 * RPM, rotor_inertia=4e-5, max_phase_current=20.0,
                  rated_phase_current=5.0, voltage_min=12.0, voltage_max=48.0, nominal_voltage=36.0, mass=0.8,
                  pole_pairs=7, encoder_lines=1024, coulomb_friction=0.03)
GEARBOX = Gearbox(gear_ratio=5.0, efficiency=0.9, gearbox_input_inertia=1e-5, peak_torque=7.0, rated_torque=4.0,
                  backlash=1e-3, mass=0.5, max_axial_load=500.0)


def test_hand_computed_values_for_a_synthetic_motor_and_gearbox():
    servo = compose_servo(MOTOR, GEARBOX)
    assert isinstance(servo, IntegratedServo)
    assert servo.gear_ratio == 5.0
    assert math.isclose(servo.output_inertia, (4e-5 + 1e-5) * 25)  # 1.25e-3 kg·m²
    assert math.isclose(servo.peak_torque, 7.0)  # motor 2·5·0.9 = 9.0, the gearbox's 7.0 binds
    assert math.isclose(servo.rated_torque, 0.5 * 5 * 0.9)  # 2.25 < 4.0: the motor binds
    assert math.isclose(servo.max_output_speed, 600 * RPM) and math.isclose(servo.rated_speed, 400 * RPM)
    assert math.isclose(servo.rated_power, 90.0)  # 100 W · 0.9
    assert math.isclose(servo.mass, 1.3)
    # rotor-side constants stay rotor-side (IntegratedServo's definitions); the gearbox's own carry through
    assert servo.kt == 0.1 and servo.rotor_inertia == 4e-5 and servo.pole_pairs == 7 and servo.encoder_lines == 1024
    assert servo.backlash == 1e-3 and servo.efficiency == 0.9 and servo.gearbox_input_inertia == 1e-5
    assert servo.max_axial_load == 500.0
    assert servo.coulomb_friction is None  # the gearbox's own friction is unstated: the motor's alone would understate


def test_efficiency_defaults_to_one_when_the_gearbox_states_none():
    servo = compose_servo(MOTOR, Gearbox(gear_ratio=5.0, gearbox_input_inertia=1e-5))
    assert math.isclose(servo.peak_torque, 10.0) and math.isclose(servo.rated_torque, 2.5)
    assert servo.efficiency is None  # the default is the composition's, never written back as stated


def test_a_needed_input_that_is_none_gives_none():
    servo = compose_servo(BldcMotor(peak_torque=2.0), Gearbox(gear_ratio=5.0))
    assert servo.output_inertia is None  # neither inertia stated
    assert servo.rated_torque is None and servo.max_output_speed is None and servo.mass is None
    assert math.isclose(servo.peak_torque, 10.0)  # no gearbox limit stated: the motor's is the only one known
    no_ratio = compose_servo(MOTOR, Gearbox(gearbox_input_inertia=1e-5, peak_torque=7.0))
    assert no_ratio.gear_ratio is None and no_ratio.output_inertia is None
    assert no_ratio.peak_torque is None and no_ratio.max_output_speed is None and no_ratio.rated_power is not None
    only_rotor = compose_servo(BldcMotor(rotor_inertia=4e-5), Gearbox(gear_ratio=5.0))
    assert only_rotor.output_inertia is None  # gearbox_input_inertia is needed too


def test_the_drive_narrows_supply_and_currents_and_caps_torque_by_its_current():
    drive = FocController(voltage_min=10.0, voltage_max=44.0, max_phase_current=15.0, continuous_phase_current=12.0,
                          mass=0.0142)
    servo = compose_servo(MOTOR, GEARBOX, drive)
    assert servo.voltage_min == 12.0 and servo.voltage_max == 44.0
    assert servo.max_phase_current == 15.0 and servo.rated_phase_current == 5.0
    # kt · 15 A · 5 · 0.9 = 6.75 < 7.0 (gearbox) < 9.0 (motor): the drive's current binds
    assert math.isclose(servo.peak_torque, 6.75)
    assert math.isclose(servo.mass, 1.3142)
    assert compose_servo(MOTOR, GEARBOX, FocController()).mass is None  # a drive of unknown mass: total unknown


def test_the_composed_servo_feeds_the_families_m1_rung():
    servo = compose_servo(MOTOR, GEARBOX)
    m1 = ServoFamily.m1.datasheet.from_part(servo)
    assert math.isclose(m1.params["output_inertia"].value, 1.25e-3) and m1.params["gear_ratio"].value == 5.0


# --- the CAN 11 pendulum: JMC 60ASM200 + StepperOnline AD60 1:10 from robotparts ------------------------------------

def test_a_motor_with_no_supply_or_current_limits_takes_the_drives():
    # Found composing the CAN 11 pendulum: the JMC states no supply range, the moteus states 10-44 V, and the
    # composed servo came back with no range at all. A limit is the tightest of the limits that ARE stated.
    motor = BldcMotor(peak_torque=1.28, kt=0.1)
    drive = FocController(voltage_min=10.0, voltage_max=44.0, max_phase_current=100.0, continuous_phase_current=20.0)
    servo = compose_servo(motor, Gearbox(gear_ratio=10.0), drive)
    assert servo.voltage_min == 10.0 and servo.voltage_max == 44.0
    assert servo.max_phase_current == 100.0 and servo.rated_phase_current == 20.0
    # and the other way round: a motor's limits stand alone when the drive states none
    alone = compose_servo(MOTOR, GEARBOX, FocController())
    assert alone.voltage_min == 12.0 and alone.voltage_max == 48.0
    assert alone.max_phase_current == 20.0 and alone.rated_phase_current == 5.0
    # nobody states one: unknown, never invented
    neither = compose_servo(motor, Gearbox(gear_ratio=10.0))
    assert neither.voltage_min is None and neither.voltage_max is None and neither.max_phase_current is None


ROBOTPARTS = pathlib.Path("/home/bam/robotparts")
REPO = pathlib.Path(__file__).resolve().parents[1]
PENDULUM = """
import math, sys
sys.path.insert(0, '/home/bam/robotparts')
import user
from robot_models.actuators.servo import BldcMotor, Gearbox
from robot_models.actuators.servo.compose import compose_servo
from robot_models.actuators.servo.foc_controller.foc_controller import FocController
motor = BldcMotor.from_part(user.datasheet('jmc-60asm200-5-1024c'))
gearbox = Gearbox.from_part(user.datasheet('stepperonline-ad60-g10-d14'))
servo = compose_servo(motor, gearbox)
drive = FocController.from_part(user.datasheet('mjbots-moteus-r4-11'), mapping={'max_phase_current': 'peak_phase_current'})
with_drive = compose_servo(motor, gearbox, drive)
assert (with_drive.voltage_min, with_drive.voltage_max) == (drive.voltage_min, drive.voltage_max) == (10.0, 44.0), \
    (with_drive.voltage_min, with_drive.voltage_max)
assert servo.gear_ratio == 10, servo.gear_ratio
assert servo.output_inertia > 0, servo.output_inertia
print(servo.output_inertia, servo.peak_torque, servo.rated_torque, servo.max_output_speed)
"""


@pytest.mark.skipif(not (ROBOTPARTS / "user").is_dir() or not (ROBOTPARTS / "python").is_dir(),
                    reason="robotparts is not on disk")
def test_the_can11_pendulum_composes_from_its_robotparts_datasheets():
    # WHY a subprocess on robotparts' own project: robot_models never imports robotparts (test_no_robotparts_import),
    # so its datasheets load in robotparts' environment with this checkout installed beside it.
    run = subprocess.run(["uv", "run", "--project", str(ROBOTPARTS / "python"), "--with-editable", str(REPO),
                          "python", "-c", PENDULUM], capture_output=True, text=True, timeout=300)
    if run.returncode and "ModuleNotFoundError" in run.stderr and "user" in run.stderr:
        pytest.skip("robotparts' user package does not import here")
    assert run.returncode == 0, run.stderr[-2000:]
    inertia, peak, rated, speed = (float(x) for x in run.stdout.split()[-4:])
    assert math.isclose(inertia, (0.32e-4 + 0.13e-4) * 100)  # 4.5e-3 kg·m²
    assert math.isclose(peak, 1.28 * 10 * 0.97) and math.isclose(rated, 0.64 * 10 * 0.97)
    assert math.isclose(speed, 3200 * RPM / 10)
