"""Ruler: the gear-gap model run both ways, and its transmission at the hardware boundary (frozen 2026-12-02, before the code).

The oracles are the textbook ones, written out here so they can't drift with the code under test:
- the pressed mesh: twist = sign(τ)·(gap/2 + compliance·|τ|);
- the free link: the play operator, link = clip(previous, motor − gap/2, motor + gap/2);
- a fake hardware interface whose physics is exactly that: the motor goes where it is told, and the link is pressed onto
  a face by a constant load (gravity) or, with no load, follows the play operator.

The physics check on a real simulator (the bam_fb_v2 full-arm twin, MuJoCo, hidden gaps) is the study in
backlash_compensation_agent, not this file. An implementer never edits this file.
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from robot_msgs.control import GroundTruth, ServoCommand, ServoState
from robot_msgs.trajectory import JointTrajectory

from robot_models.actuators.servo.gearbox.backlash import (
    compensate_step,
    compensate_trajectory,
    estimate_step,
    link_from_motor,
    twist_for,
)
from robot_models.actuators.servo.gearbox.mesh_state import MeshState
from robot_models.homing.types import BacklashModel
from robot_models.interfaces.backlash_transmission import BacklashTransmission

pytestmark = pytest.mark.ruler

GAP = 0.004  # rad, about 14 arcmin: a wrist-sized gap
COMPLIANCE = 2e-4  # rad per N·m
BAND = 0.05  # N·m
B0 = BacklashModel("B0")
B1 = BacklashModel("B1", gap_rad=GAP)
B2 = BacklashModel("B2", gap_rad=GAP, compliance_rad_per_nm=COMPLIANCE)


def play(previous_link: float, motor: float, gap: float) -> float:
    """The textbook play operator: the link stays put until the motor pushes it from one side."""
    return min(max(previous_link, motor - gap / 2), motor + gap / 2)


# --- the model, one joint ------------------------------------------------------------------------------------------


def test_b0_is_the_identity():
    assert twist_for(B0, 2.0, band_nm=BAND) == 0.0
    assert link_from_motor(B0, 0.3, 2.0, band_nm=BAND) == 0.3
    assert link_from_motor(B0, 0.3, 0.0, band_nm=BAND, previous_link_rad=0.1) == 0.3
    state, command = compensate_step(
        B0, MeshState(), link_target_rad=0.3, torque_nm=2.0, band_nm=BAND, max_twist_speed_rad_s=1.0, dt_s=0.01
    )
    assert command == 0.3
    assert state.commanded_twist_rad == 0.0


@pytest.mark.parametrize("torque", [1.5, -0.7, 0.051, -3.0])
def test_a_pressed_mesh_twists_by_half_the_gap_plus_the_windup(torque):
    twist = twist_for(B2, torque, band_nm=BAND)
    assert twist == pytest.approx(math.copysign(GAP / 2 + COMPLIANCE * abs(torque), torque), abs=1e-15)

    target = 0.25
    assert link_from_motor(B2, target + twist, torque, band_nm=BAND) == pytest.approx(target, abs=1e-15)


def test_inside_the_band_the_face_last_pressed_is_held():
    assert twist_for(B1, 0.0, band_nm=BAND) == 0.0
    assert twist_for(B1, 0.01, band_nm=BAND, held_twist_rad=+0.0017) == pytest.approx(+GAP / 2)
    assert twist_for(B1, -0.04, band_nm=BAND, held_twist_rad=-0.002) == pytest.approx(-GAP / 2)
    assert twist_for(B2, 0.02, band_nm=BAND, held_twist_rad=0.003) == pytest.approx(+GAP / 2)


def test_the_first_read_inside_the_band_is_the_gaps_centre():
    assert link_from_motor(B1, 0.2, 0.0, band_nm=BAND) == 0.2


def test_a_free_link_follows_the_play_operator_and_is_never_off_by_more_than_half_a_gap():
    motors = np.concatenate([np.linspace(0.0, 0.01, 21), np.linspace(0.01, 0.0, 21), np.linspace(0.0, 0.006, 13)])
    state = MeshState()
    truth = float(motors[0])
    for motor in motors:
        truth = play(truth, float(motor), GAP)
        state, estimate = estimate_step(B1, state, motor_rad=float(motor), torque_nm=0.0, band_nm=BAND)
        assert estimate == pytest.approx(truth, abs=1e-15)
        assert state.estimated_link_rad == estimate
        assert abs(estimate - motor) <= GAP / 2 + 1e-15


def test_the_twist_is_ramped_across_a_torque_reversal_and_reaches_the_new_face():
    max_speed, dt = 0.1, 0.01  # 1 mrad per tick, so the 4 mrad crossing takes 4 ticks
    state = MeshState()
    for _ in range(10):
        state, _ = compensate_step(
            B1, state, link_target_rad=0.0, torque_nm=1.0, band_nm=BAND, max_twist_speed_rad_s=max_speed, dt_s=dt
        )
    assert state.commanded_twist_rad == pytest.approx(GAP / 2)

    twists = [state.commanded_twist_rad]
    for _ in range(10):
        state, command = compensate_step(
            B1, state, link_target_rad=0.1, torque_nm=-1.0, band_nm=BAND, max_twist_speed_rad_s=max_speed, dt_s=dt
        )
        twists.append(state.commanded_twist_rad)
        assert command == pytest.approx(0.1 + state.commanded_twist_rad, abs=1e-15)

    assert np.all(np.abs(np.diff(twists)) <= max_speed * dt + 1e-15)
    assert twists[4] == pytest.approx(-GAP / 2)
    assert twists[-1] == pytest.approx(-GAP / 2)


def test_inside_the_band_the_compensator_keeps_its_face():
    state = MeshState(commanded_twist_rad=GAP / 2)
    state, command = compensate_step(
        B1, state, link_target_rad=0.3, torque_nm=0.0, band_nm=BAND, max_twist_speed_rad_s=0.1, dt_s=0.01
    )
    assert state.commanded_twist_rad == pytest.approx(GAP / 2)
    assert command == pytest.approx(0.3 + GAP / 2)


def test_estimating_and_compensating_touch_only_their_own_half_of_the_state():
    state = MeshState(commanded_twist_rad=0.001, estimated_link_rad=0.5)
    estimated, _ = estimate_step(B1, state, motor_rad=0.2, torque_nm=1.0, band_nm=BAND)
    assert estimated.commanded_twist_rad == 0.001
    compensated, _ = compensate_step(
        B1, state, link_target_rad=0.2, torque_nm=1.0, band_nm=BAND, max_twist_speed_rad_s=1.0, dt_s=0.01
    )
    assert compensated.estimated_link_rad == 0.5


# --- the same inverse over a planned trajectory (proposal 1's placement) -------------------------------------------


def _plan(samples: int = 50, dt: float = 0.01) -> JointTrajectory:
    t = np.arange(samples) * dt
    positions = np.column_stack([0.1 * np.sin(3.0 * t), 0.2 + 0.05 * t, np.zeros_like(t)])
    effort = np.column_stack([np.cos(3.0 * t), np.full_like(t, 2.0), np.zeros_like(t)])
    velocities = np.gradient(positions, t, axis=0)
    return JointTrajectory(
        t=t, joint_names=("j1", "j2", "claw"), positions=positions, velocities=velocities, effort=effort
    )


def test_compensating_a_trajectory_moves_only_the_modelled_positions():
    plan = _plan()
    compensated, end = compensate_trajectory(plan, {"j1": B2, "j2": B1}, band_nm=BAND, max_twist_speed_rad_s=0.1)

    assert np.array_equal(compensated.t, plan.t)
    assert compensated.joint_names == plan.joint_names
    assert np.array_equal(compensated.velocities, plan.velocities)
    assert np.array_equal(compensated.effort, plan.effort)
    assert np.array_equal(compensated.positions[:, 2], plan.positions[:, 2])
    assert not np.array_equal(compensated.positions[:, 0], plan.positions[:, 0])
    assert set(end) == {"j1", "j2"}


def test_compensating_a_trajectory_needs_the_planned_torque():
    plan = _plan().replace(effort=None)
    with pytest.raises(ValueError):
        compensate_trajectory(plan, {"j1": B1}, band_nm=BAND, max_twist_speed_rad_s=0.1)


def test_the_trajectory_form_is_the_per_tick_step_run_over_every_sample():
    plan = _plan()
    models = {"j1": B2, "j2": B1}
    bands = {"j1": 0.3, "j2": BAND}
    speeds = {"j1": 0.05, "j2": 0.2}
    start = {"j1": MeshState(commanded_twist_rad=-GAP / 2), "j2": MeshState()}
    compensated, end = compensate_trajectory(plan, models, band_nm=bands, max_twist_speed_rad_s=speeds, start=start)

    for column, name in enumerate(("j1", "j2")):
        state = start[name]
        for k in range(len(plan.t)):
            dt = 0.0 if k == 0 else float(plan.t[k] - plan.t[k - 1])
            state, command = compensate_step(
                models[name],
                state,
                link_target_rad=float(plan.positions[k, column]),
                torque_nm=float(plan.effort[k, column]),
                band_nm=bands[name],
                max_twist_speed_rad_s=speeds[name],
                dt_s=dt,
            )
            assert compensated.positions[k, column] == pytest.approx(command, abs=1e-15)
        assert end[name].commanded_twist_rad == pytest.approx(state.commanded_twist_rad, abs=1e-15)


# --- the transmission at the hardware boundary (proposal 3) --------------------------------------------------------


class GearedFake:
    """A hardware interface whose physics is the model's: the motor goes where it is told; the link is pressed onto a
    face by a constant load torque (what the board reports as effort), or follows the play operator with no load."""

    simulated = True
    period_s = 0.01

    def __init__(self, models, load_nm, start_rad):
        self.models = dict(models)
        self.joint_names = tuple(start_rad)
        self.motor = dict(start_rad)
        self.link = dict(start_rad)
        self.load = dict(load_nm)
        self.written: list[ServoCommand] = []
        self._settle()

    def _settle(self):
        for name in self.joint_names:
            model = self.models.get(name, B0)
            load = self.load.get(name, 0.0)
            motor = self.motor[name]
            if load:
                self.link[name] = motor - math.copysign(model.gap_rad / 2 + model.compliance_rad_per_nm * abs(load), load)
            else:
                self.link[name] = play(self.link[name], motor, model.gap_rad)

    def read(self) -> ServoState:
        names = self.joint_names
        truth = GroundTruth(name=names, position=np.array([self.link[name] for name in names]))
        return ServoState(
            name=names,
            position=np.array([self.motor[name] for name in names]),
            velocity=np.zeros(len(names)),
            effort=np.array([self.load.get(name, 0.0) for name in names]),
            truth=truth,
        )

    def write(self, command: ServoCommand, defines=None):
        self.written.append(command)
        for name, position in zip(command.name, command.position, strict=True):
            if math.isfinite(position):
                self.motor[name] = float(position)
        self._settle()
        return "written"

    def status(self) -> str:
        return "operational"


MODELS = {"j2": B2, "w1": B1}
LOAD = {"j2": 1.2, "w1": -0.4, "claw": 0.0}
START = {"j2": 0.5, "w1": -0.2, "claw": 0.3}
NAMES = tuple(START)


def _command(target, feedforward=None) -> ServoCommand:
    return ServoCommand(
        name=NAMES,
        position=np.array([target[name] for name in NAMES]),
        feedforward_effort=None if feedforward is None else np.array([feedforward[name] for name in NAMES]),
    )


def test_read_reports_the_link_angle_and_passes_everything_else_through():
    hw = GearedFake(MODELS, LOAD, START)
    arm = BacklashTransmission(hw, MODELS, band_nm=BAND, max_twist_speed_rad_s=0.1)
    state = arm.read()
    raw = hw.read()

    for name in ("j2", "w1"):
        assert state.position[state.name.index(name)] == pytest.approx(hw.link[name], abs=1e-12)
        assert arm.motor_positions[name] == pytest.approx(hw.motor[name], abs=0.0)
    assert state.position[state.name.index("claw")] == raw.position[raw.name.index("claw")]
    assert np.array_equal(state.effort, raw.effort)
    assert np.array_equal(state.velocity, raw.velocity)
    assert state.truth is not None
    assert np.array_equal(state.truth.position, raw.truth.position)


def test_with_the_estimate_off_read_reports_the_motor_angle():
    hw = GearedFake(MODELS, LOAD, START)
    arm = BacklashTransmission(hw, MODELS, estimate=False)
    assert np.array_equal(arm.read().position, hw.read().position)


def test_write_lands_the_link_on_target():
    hw = GearedFake(MODELS, LOAD, START)
    arm = BacklashTransmission(hw, MODELS, band_nm=BAND, max_twist_speed_rad_s=0.1)
    target = {"j2": 0.6, "w1": -0.1, "claw": 0.35}
    arm.read()
    for _ in range(20):  # 1 mrad a tick: the largest twist, 2.24 mrad, is reached in 3
        arm.write(_command(target))
        arm.read()
    for name in NAMES:
        assert hw.link[name] == pytest.approx(target[name], abs=1e-12)


def test_without_compensation_the_link_misses_by_the_twist():
    hw = GearedFake(MODELS, LOAD, START)
    arm = BacklashTransmission(hw, MODELS, compensate=False)
    target = {"j2": 0.6, "w1": -0.1, "claw": 0.35}
    arm.read()
    arm.write(_command(target))
    assert hw.link["j2"] == pytest.approx(0.6 - (GAP / 2 + COMPLIANCE * 1.2), abs=1e-12)
    assert hw.link["w1"] == pytest.approx(-0.1 + GAP / 2, abs=1e-12)


def test_the_feedforward_picks_the_face_when_asked():
    hw = GearedFake(MODELS, LOAD, START)
    arm = BacklashTransmission(hw, MODELS, torque_from="command", max_twist_speed_rad_s=10.0)
    target = {"j2": 0.6, "w1": -0.1, "claw": 0.35}
    arm.read()
    arm.write(_command(target, feedforward={"j2": -2.0, "w1": 1.0, "claw": 0.0}))
    sent = hw.written[-1]
    assert sent.position[NAMES.index("j2")] == pytest.approx(0.6 - (GAP / 2 + COMPLIANCE * 2.0), abs=1e-12)
    assert sent.position[NAMES.index("w1")] == pytest.approx(-0.1 + GAP / 2, abs=1e-12)
    assert sent.position[NAMES.index("claw")] == 0.35


def test_measured_torque_ignores_the_feedforward():
    hw = GearedFake(MODELS, LOAD, START)
    arm = BacklashTransmission(hw, MODELS, torque_from="measured", max_twist_speed_rad_s=10.0)
    target = {"j2": 0.6, "w1": -0.1, "claw": 0.35}
    arm.read()
    arm.write(_command(target, feedforward={"j2": -2.0, "w1": 1.0, "claw": 0.0}))
    sent = hw.written[-1]
    assert sent.position[NAMES.index("j2")] == pytest.approx(0.6 + GAP / 2 + COMPLIANCE * 1.2, abs=1e-12)
    assert sent.position[NAMES.index("w1")] == pytest.approx(-0.1 - GAP / 2, abs=1e-12)


def test_command_or_measured_falls_back_to_the_measurement_inside_the_band():
    hw = GearedFake(MODELS, LOAD, START)
    arm = BacklashTransmission(hw, MODELS, max_twist_speed_rad_s=10.0)
    target = {"j2": 0.6, "w1": -0.1, "claw": 0.35}
    arm.read()
    arm.write(_command(target, feedforward={"j2": 0.0, "w1": 1.0, "claw": 0.0}))
    sent = hw.written[-1]
    assert sent.position[NAMES.index("j2")] == pytest.approx(0.6 + GAP / 2 + COMPLIANCE * 1.2, abs=1e-12)
    assert sent.position[NAMES.index("w1")] == pytest.approx(-0.1 + GAP / 2, abs=1e-12)


def test_an_unknown_torque_source_is_refused():
    with pytest.raises(ValueError):
        BacklashTransmission(GearedFake(MODELS, LOAD, START), MODELS, torque_from="velocity")


def test_non_position_commands_unmodelled_joints_and_attributes_pass_through():
    hw = GearedFake(MODELS, LOAD, START)
    arm = BacklashTransmission(hw, {**MODELS, "claw": B0})
    assert arm.joint_names == hw.joint_names
    assert arm.period_s == hw.period_s
    assert arm.simulated is True
    assert arm.status() == "operational"

    arm.read()
    command = ServoCommand(name=NAMES, position=np.array([math.nan, -0.1, 0.35]))
    assert arm.write(command) == "written"
    sent = hw.written[-1]
    assert math.isnan(sent.position[NAMES.index("j2")])
    assert sent.position[NAMES.index("claw")] == 0.35


def test_mesh_is_a_copy_of_each_modelled_joints_state():
    hw = GearedFake(MODELS, LOAD, START)
    arm = BacklashTransmission(hw, MODELS, max_twist_speed_rad_s=10.0)
    arm.read()
    arm.write(_command({"j2": 0.6, "w1": -0.1, "claw": 0.35}))
    mesh = arm.mesh
    assert set(mesh) == {"j2", "w1"}
    assert all(isinstance(state, MeshState) for state in mesh.values())
    assert mesh["j2"].commanded_twist_rad == pytest.approx(GAP / 2 + COMPLIANCE * 1.2, abs=1e-12)
    assert mesh["w1"].commanded_twist_rad == pytest.approx(-GAP / 2, abs=1e-12)
    mesh.clear()
    assert set(arm.mesh) == {"j2", "w1"}
