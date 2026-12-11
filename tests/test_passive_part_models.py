"""The passive parts' runnable rungs, each run by itself: a bare motor (bldc/models.py), a gearbox (gearbox/models.py),
and the current-in drivetrain that composes them in front of a joint (drivetrain.py).

WHY synthetic values and no robotparts: robot_models never imports robotparts (test_no_robotparts_import); the real
JMC 60ASM200 / AD60 datasheets run through these in robotparts' examples/pendulum_passive_parts.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from robot_models.actuators.servo import BldcMotor, Gearbox
from robot_models.actuators.servo.bldc import models as motor_models
from robot_models.actuators.servo.bldc.ladder import LADDER as MOTOR_LADDER
from robot_models.actuators.servo.drivetrain import Drivetrain, step_current
from robot_models.actuators.servo.gearbox import models as gearbox_models
from robot_models.actuators.servo.gearbox.ladder import LADDER as GEARBOX_LADDER
from robot_models.joint_model import JointMotion, RigidJoint, step_rigid_joint

MOTOR = BldcMotor(kt=0.0636, rotor_inertia=0.32e-4, resistance_line_to_line=0.4, inductance_line_to_line=0.7e-3)
GEARBOX = Gearbox(gear_ratio=10.0, efficiency=0.97, gearbox_input_inertia=0.13e-4, backlash=3 * math.pi / 10800)


# --- named switching: the ladder's keys, nothing of its own -----------------------------------------------------------

def test_every_ladder_key_is_runnable_or_says_why_not():
    for runnable, refused, ladder in ((motor_models.MOTOR_MODELS, motor_models.NOT_RUNNABLE, MOTOR_LADDER),
                                      (gearbox_models.GEARBOX_MODELS, gearbox_models.NOT_RUNNABLE, GEARBOX_LADDER)):
        assert set(runnable).isdisjoint(refused)
        assert set(runnable) | set(refused) == set(ladder.keys)
        for key, model in runnable.items():
            assert model.rung == key


def test_a_rung_picked_by_name_from_the_part():
    ideal = motor_models.MOTOR_MODELS["M0.ideal"].from_part(MOTOR)
    assert ideal == motor_models.IdealMotor(kt=0.0636, rotor_inertia=0.32e-4)
    box = gearbox_models.GEARBOX_MODELS["M1.datasheet"].from_part(GEARBOX)
    assert (box.gear_ratio, box.efficiency) == (10.0, 0.97)


def test_missing_names_the_ladders_needs_and_from_part_refuses_with_them():
    assert motor_models.CoulombViscousMotor.missing(MOTOR) == ["coulomb_friction", "viscous_friction"]
    assert motor_models.StribeckMotor.missing(MOTOR) == ["coulomb_friction", "viscous_friction", "breakaway_torque",
                                                         "stribeck_velocity"]
    with pytest.raises(ValueError, match="coulomb_friction, viscous_friction"):
        motor_models.CoulombViscousMotor.from_part(MOTOR)
    assert gearbox_models.CoulombViscousGearbox.missing(GEARBOX) == ["coulomb_friction", "viscous_friction"]
    assert motor_models.IdealMotor.missing(BldcMotor(kt=0.1)) == ["rotor_inertia"]


def test_from_part_reads_a_free_form_datasheet_mapping():
    class Stated:  # a robotparts Spec, duck-typed: a value and a unit
        def __init__(self, value, unit):
            self.value, self.unit = value, unit

    datasheet = {"kt": Stated(0.064, "N·m/A"), "rotor_inertia": Stated(0.32, "kg·cm²")}
    motor = motor_models.IdealMotor.from_part(datasheet)
    assert (motor.kt, motor.rotor_inertia) == (0.064, pytest.approx(0.32e-4))


# --- the motor alone ---------------------------------------------------------------------------------------------------

def test_m0_motor_current_in_torque_out_and_back():
    motor = motor_models.IdealMotor.from_part(MOTOR)
    assert motor_models.motor_torque(motor, 5.0) == pytest.approx(0.318)
    assert motor_models.current_for_torque(motor, 0.318) == pytest.approx(5.0)
    currents = np.linspace(-20, 20, 9)
    assert np.allclose(motor_models.current_for_torque(motor, motor_models.motor_torque(motor, currents)), currents)


def test_m0_back_emf_balances_power():
    """(3/2)·e_phase·i = τ·ω: the back-EMF from kt is the one that conserves power."""
    motor = motor_models.IdealMotor.from_part(MOTOR)
    speed, current = 300.0, 4.0
    phase_emf = motor_models.back_emf(motor, speed) / math.sqrt(3.0)
    assert 1.5 * phase_emf * current == pytest.approx(motor_models.motor_torque(motor, current) * speed)


def test_m2_and_m3_friction_oppose_motion_and_the_inverse_pays_for_it():
    m2 = motor_models.CoulombViscousMotor(kt=0.1, rotor_inertia=1e-5, coulomb_friction=0.02, viscous_friction=1e-4)
    assert motor_models.motor_torque(m2, 1.0, 100.0) == pytest.approx(0.1 - 0.02 - 0.01)
    assert motor_models.motor_torque(m2, 1.0, -100.0) == pytest.approx(0.1 + 0.02 + 0.01)
    assert motor_models.current_for_torque(m2, 0.07, 100.0) == pytest.approx(1.0)
    m3 = motor_models.StribeckMotor(**vars(m2), breakaway_torque=0.05, stribeck_velocity=1.0)
    assert motor_models.friction_torque(m3, 1e-6) == pytest.approx(0.05, abs=1e-6)       # breakaway near rest
    assert motor_models.friction_torque(m3, 50.0) == pytest.approx(0.02 + 50 * 1e-4)   # Coulomb once moving


def test_m1_is_m0_when_no_friction_is_stated():
    m0, m1 = motor_models.IdealMotor.from_part(MOTOR), motor_models.DatasheetMotor.from_part(MOTOR)
    assert motor_models.motor_torque(m1, 3.0, 200.0) == motor_models.motor_torque(m0, 3.0, 200.0)


def test_phase_voltage_is_ir_plus_back_emf():
    motor = motor_models.IdealMotor.from_part(MOTOR)
    volts = motor_models.phase_voltage(motor, 0.4, 10.0, 100.0)
    assert volts == pytest.approx(0.2 * 10.0 + 0.0636 / 1.5 * 100.0)


def test_rms_conversions_match_the_registry_rule():
    assert motor_models.kt_from_rms(0.09) == pytest.approx(0.0636, abs=1e-4)
    five_point_five_v_per_krpm = 5.5 / (1000 * 2 * math.pi / 60)
    assert motor_models.kv_from_back_emf_rms(five_point_five_v_per_krpm) * 60 / (2 * math.pi) == pytest.approx(128.6,
                                                                                                                abs=0.1)


# --- the gearbox alone -------------------------------------------------------------------------------------------------

def test_m0_gearbox_ratio_and_reflected_inertia():
    box = gearbox_models.IdealGearbox.from_part(GEARBOX)
    assert gearbox_models.output_speed(box, 100.0) == pytest.approx(10.0)
    assert gearbox_models.gearbox_torque(box, 0.5, 10.0) == pytest.approx(5.0)
    assert gearbox_models.reflected_inertia(box, 0.32e-4) == pytest.approx(0.45e-4 * 100)


def test_m1_gearbox_loses_power_both_ways():
    box = gearbox_models.DatasheetGearbox.from_part(GEARBOX)
    driving = gearbox_models.gearbox_torque(box, 0.5, 10.0)
    backdriven = gearbox_models.gearbox_torque(box, 0.5, -10.0)
    assert driving == pytest.approx(0.97 * 5.0)
    assert backdriven == pytest.approx(5.0 / 0.97)
    for torque_in, speed_out in ((0.5, 10.0), (0.5, -10.0), (-0.3, 5.0), (-0.3, -5.0)):
        out = gearbox_models.gearbox_torque(box, torque_in, speed_out)
        power_in, power_out = torque_in * speed_out * 10.0, out * speed_out
        if power_in >= 0:  # driving: less comes out than goes in
            assert power_out <= power_in + 1e-12
        else:  # back-driven: the load puts in more than reaches the motor
            assert -power_out >= -power_in - 1e-12
        assert gearbox_models.input_torque_for(box, out, speed_out) == pytest.approx(torque_in)


def test_m2_gearbox_friction_at_the_output_and_its_inverse():
    box = gearbox_models.CoulombViscousGearbox(gear_ratio=10.0, gearbox_input_inertia=1e-5, coulomb_friction=0.5,
                                               viscous_friction=0.05, efficiency=0.9)
    out = gearbox_models.gearbox_torque(box, 1.0, 10.0)
    assert out == pytest.approx(0.9 * 10.0 - 0.5 - 0.05 * 10.0)
    assert gearbox_models.input_torque_for(box, out, 10.0) == pytest.approx(1.0)


def test_backlash_from_the_datasheet_is_a_dead_zone():
    model = gearbox_models.backlash_model(GEARBOX)
    assert (model.kind, model.gap_rad) == ("B1", pytest.approx(3 * math.pi / 10800))
    assert gearbox_models.backlash_model(Gearbox(gear_ratio=10.0)).kind == "B0"


# --- current in: the drivetrain in front of a joint --------------------------------------------------------------------

def test_drivetrain_current_to_output_torque_and_the_feedforward_inverse():
    drivetrain = Drivetrain.from_parts(MOTOR, GEARBOX)
    assert drivetrain.output_torque(5.0, 1.0) == pytest.approx(0.0636 * 5.0 * 10.0 * 0.97)
    for torque, speed in ((3.0, 1.0), (-3.0, 1.0), (3.0, -2.0), (0.0, 0.0)):
        assert drivetrain.output_torque(drivetrain.current_for(torque, speed), speed) == pytest.approx(torque)


def test_drivetrain_picks_its_rungs_by_name():
    drivetrain = Drivetrain.from_parts(MOTOR, GEARBOX, motor_model="M1.datasheet", gearbox_model="M0.ideal")
    assert (drivetrain.motor.rung, drivetrain.gearbox.rung) == ("M1.datasheet", "M0.ideal")
    with pytest.raises(KeyError):
        Drivetrain.from_parts(MOTOR, GEARBOX, motor_model="M9.nonsense")


def test_step_current_at_ratio_1_and_efficiency_1_is_the_rigid_joint_driven_with_kt_i():
    """PEP 0015's ruler for the M0 servo model: N = 1, η = 1 moves exactly like step_rigid_joint with kt·i."""
    direct = Drivetrain.from_parts(BldcMotor(kt=0.08, rotor_inertia=1e-5),
                                   Gearbox(gear_ratio=1.0, efficiency=1.0, gearbox_input_inertia=1e-6))
    joint = RigidJoint(inertia_kg_m2=0.12, damping_nm_s_rad=0.08, coulomb_nm=0.5, gravity_nm=4.4)
    by_current = by_torque = JointMotion()
    for tick in range(2000):
        current = 30.0 * math.sin(tick * 0.01)
        by_current = step_current(direct, joint, by_current, current, 1e-3)
        by_torque = step_rigid_joint(joint, by_torque, 0.08 * current, 1e-3)
        assert by_current == by_torque
    assert abs(by_current.position_rad) > 0.01


def test_step_current_through_the_gearbox_pushes_n_eta_kt_i():
    drivetrain = Drivetrain.from_parts(MOTOR, GEARBOX)
    joint = RigidJoint(inertia_kg_m2=0.12)
    moved = step_current(drivetrain, joint, JointMotion(), 2.0, 1e-3)
    expected = step_rigid_joint(joint, JointMotion(), 0.0636 * 2.0 * 10.0 * 0.97, 1e-3)
    assert moved.velocity_rad_s == pytest.approx(expected.velocity_rad_s)
