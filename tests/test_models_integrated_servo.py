"""robot_models.actuators.servo.fit: hidden-truth recovery for the integrated servo's rungs (PEP 0009 gate 1).

RULER (frozen: the implementer may not edit this file). The integrated servo is the reference outside type, yet no test
draws a hidden parameter set, simulates it and recovers it. This file is that test for M0.ideal, M1.datasheet,
M2.coulomb_viscous and M3.stribeck.

The API it holds (``robot_models.actuators.servo.fit``):

    ServoLog            frozen dataclass: dt_s (float), torque_nm (n,) the applied torque held over each step,
                        position_rad and velocity_rad_s (n + 1,) the joint before step 0 .. after step n-1
    simulate(model, torque_nm, dt_s, *, position_rad=0.0, velocity_rad_s=0.0) -> ServoLog
                        steps ``model`` (an IntegratedServo rung instance) through joint_models.step_servo_joint, no
                        gravity: the fit and the forward model share one physics
    fit_ideal(log, *, gear_ratio)            -> IntegratedServo M0.ideal       (output_inertia)
    fit_datasheet(log, *, gear_ratio)        -> IntegratedServo M1.datasheet   (output_inertia, coulomb, viscous)
    fit_coulomb_viscous(log, *, gear_ratio)  -> IntegratedServo M2.coulomb_viscous
    fit_stribeck(log, *, gear_ratio)         -> IntegratedServo M3.stribeck    (+ breakaway_torque, stribeck_velocity)
    replay_velocity_error(model, log) -> float
                        RMS [rad/s] of (velocity replayed from the log's torque and start) - logged velocity
    every fit raises ValueError on a log where the joint never moved.

WHY gear_ratio is given, never fitted: the log is torque and motion at the OUTPUT; the ratio only maps rotor to output
and no output-side log can see it, so it is read off the part (as the conveyor's drum radius is measured).

The oracle is robot_models.generic.generic("integrated_servo"): every sealed value is drawn inside its range.
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from robot_models import IntegratedServo
from robot_models.actuators.servo.fit import (
    ServoLog,
    fit_coulomb_viscous,
    fit_datasheet,
    fit_ideal,
    fit_stribeck,
    replay_velocity_error,
    simulate,
)
from robot_models.actuators.servo.joint_models import STEPPABLE
from robot_models.generic import generic

GENERIC = generic("integrated_servo")
SEEDS = (3, 17, 2026)
DT_S = 0.0005
SECONDS = 10.0
# WHY a multi-sine: three incommensurate tones (0.37, 1.1, 2.9 Hz) reverse the joint many times at varied speeds, so
# inertia (acceleration), Coulomb (the sign), viscous (speed) and the low-speed Stribeck window are all excited; a
# zero-mean sum keeps a frictionless M0 from running away.
TONES_HZ = (0.37, 1.1, 2.9)
TONE_PHASES = (0.0, 1.3, 2.4)


def _draw(rng: np.random.Generator, name: str, low: float, high: float) -> float:
    """A log-uniform draw in [low, high], asserted inside the generic servo's range for that parameter.

    WHY a sub-range of the generic range: the generic ranges span up to nine decades (output_inertia 1e-7..100); a
    draw anywhere in them is mostly a joint that never moves or never feels friction, which tests nothing.
    """
    value = float(np.exp(rng.uniform(np.log(low), np.log(high))))
    default = GENERIC.defaults[name]
    assert default.low is None or value >= default.low, name
    assert default.high is None or value <= default.high, name
    return value


def _sealed_truth(seed: int, key: str):
    """The hidden rung instance: drawn once per seed, never shown to the fit except through its simulated log."""
    rng = np.random.default_rng(seed)
    values = {"output_inertia": _draw(rng, "output_inertia", 1e-3, 5e-2),
              "gear_ratio": _draw(rng, "gear_ratio", 5.0, 50.0)}
    if key != "M0.ideal":
        values["coulomb_friction"] = _draw(rng, "coulomb_friction", 0.05, 0.5)
        values["viscous_friction"] = _draw(rng, "viscous_friction", 0.005, 0.1)
    if key == "M3.stribeck":
        values["breakaway_torque"] = _draw(rng, "breakaway_torque", 1.3 * values["coulomb_friction"],
                                           2.0 * values["coulomb_friction"])
        values["stribeck_velocity"] = _draw(rng, "stribeck_velocity", 0.02, 0.2)
    return IntegratedServo[key]._of(values)


def _multi_sine(amplitude_nm: float, seconds: float = SECONDS) -> np.ndarray:
    times = np.arange(int(round(seconds / DT_S))) * DT_S
    tones = sum(np.sin(2.0 * math.pi * hz * times + phase) for hz, phase in zip(TONES_HZ, TONE_PHASES))
    return amplitude_nm * tones / len(TONES_HZ)


def _excite(truth) -> ServoLog:
    """The sealed rung driven by a multi-sine whose peak beats its static level by a margin set by its inertia."""
    values = truth.values()
    static = max(values.get("breakaway_torque", 0.0), values.get("coulomb_friction", 0.0))
    return simulate(truth, _multi_sine(2.0 * static + 30.0 * values["output_inertia"]), DT_S)


def _assert_recovered(fitted, truth, tolerances: dict[str, float]):
    assert fitted.key == truth.key
    got, want = fitted.values(), truth.values()
    assert got["gear_ratio"] == want["gear_ratio"]  # given, passed through untouched
    for name, rel in tolerances.items():
        assert got[name] == pytest.approx(want[name], rel=rel), name


# --- the log is the joint model's own physics -------------------------------------------------------------------------


def test_the_log_is_a_frozen_record_of_the_steppable_joint():
    truth = _sealed_truth(SEEDS[0], "M2.coulomb_viscous")
    torque = _multi_sine(0.5, seconds=0.5)
    log = simulate(truth, torque, DT_S)
    assert dataclasses.is_dataclass(log) and log.__dataclass_params__.frozen
    assert log.dt_s == DT_S
    assert len(log.torque_nm) == len(torque) and len(log.position_rad) == len(log.velocity_rad_s) == len(torque) + 1
    # WHY step by step through the joint model: the fit and the forward model must share one physics (PEP 0008).
    joint_model = truth.joint_model()
    for k in range(len(torque)):
        joint_model.step(float(torque[k]), DT_S)
        assert log.position_rad[k + 1] == joint_model.position_rad
        assert log.velocity_rad_s[k + 1] == joint_model.velocity_rad_s


def test_the_fitted_rungs_are_steppable():
    assert {"M0.ideal", "M1.datasheet", "M2.coulomb_viscous", "M3.stribeck"} <= set(STEPPABLE)


# --- hidden truth: sealed values inside the generic ranges, simulated, fitted, recovered ------------------------------


@pytest.mark.parametrize("seed", SEEDS)
def test_fit_ideal_recovers_the_sealed_output_inertia(seed):
    truth = _sealed_truth(seed, "M0.ideal")
    log = _excite(truth)
    assert np.ptp(log.velocity_rad_s) > 1.0  # the run moved the joint
    fitted = fit_ideal(log, gear_ratio=truth.values()["gear_ratio"])
    # WHY 0.1 %: the log is noise-free and M0 is tau = J * dv/dt exactly under semi-implicit Euler; any consistent
    # estimator lands on round-off.
    _assert_recovered(fitted, truth, {"output_inertia": 1e-3})


@pytest.mark.parametrize("seed", SEEDS)
def test_fit_datasheet_recovers_the_sealed_inertia_and_friction(seed):
    truth = _sealed_truth(seed, "M1.datasheet")
    log = _excite(truth)
    fitted = fit_datasheet(log, gear_ratio=truth.values()["gear_ratio"])
    # WHY M1 is fitted at all: M1 states output_inertia, coulomb and viscous, and on the joint it steps as M2 does; this
    # is how a datasheet's stated values get checked against motion. 1 % as for M2 (same physics, same estimator room).
    _assert_recovered(fitted, truth, {"output_inertia": 0.01, "coulomb_friction": 0.01, "viscous_friction": 0.01})


@pytest.mark.parametrize("seed", SEEDS)
def test_fit_coulomb_viscous_recovers_the_sealed_friction(seed):
    truth = _sealed_truth(seed, "M2.coulomb_viscous")
    log = _excite(truth)
    moving = log.velocity_rad_s[log.velocity_rad_s != 0.0]
    # WHY >= 5 reversals: Coulomb is identified by sign(v); both signs, seen several times each, keep it apart from the
    # inertia term (this multi-sine gives 7-9 in ten seconds over the seeds; a fit cannot ask for a richer log).
    assert np.count_nonzero(np.diff(np.sign(moving))) >= 5
    fitted = fit_coulomb_viscous(log, gear_ratio=truth.values()["gear_ratio"])
    # WHY 1 %: noise-free and linear in (inertia, Coulomb, viscous) on the sliding steps; 1 % leaves room for an
    # estimator that also drops the breakaway steps and the steps where friction stopped the joint.
    _assert_recovered(fitted, truth, {"output_inertia": 0.01, "coulomb_friction": 0.01, "viscous_friction": 0.01})


@pytest.mark.parametrize("seed", SEEDS)
def test_fit_stribeck_recovers_the_sealed_breakaway_and_stribeck_velocity(seed):
    truth = _sealed_truth(seed, "M3.stribeck")
    log = _excite(truth)
    speeds = np.abs(log.velocity_rad_s)
    stribeck_velocity = truth.values()["stribeck_velocity"]
    assert np.count_nonzero((speeds > 0.0) & (speeds < stribeck_velocity)) >= 20  # the low-speed window was seen
    fitted = fit_stribeck(log, gear_ratio=truth.values()["gear_ratio"])
    # WHY 2 % on the linear terms, 5 % on breakaway and 10 % on stribeck_velocity: the Stribeck pair is seen only in
    # the brief low-speed windows around each reversal and enters nonlinearly (a search, not a linear solve).
    _assert_recovered(fitted, truth, {"output_inertia": 0.02, "coulomb_friction": 0.02, "viscous_friction": 0.02,
                                      "breakaway_torque": 0.05, "stribeck_velocity": 0.10})


@pytest.mark.parametrize("seed", SEEDS)
def test_a_fitted_model_replays_its_own_log(seed):
    truth = _sealed_truth(seed, "M2.coulomb_viscous")
    log = _excite(truth)
    fitted = fit_coulomb_viscous(log, gear_ratio=truth.values()["gear_ratio"])
    # WHY 2 % of the velocity spread: recovered within 1 % per term, a free replay drifts by at most a few percent.
    assert replay_velocity_error(fitted, log) < 0.02 * float(np.std(log.velocity_rad_s))
    assert replay_velocity_error(truth, log) == 0.0  # the truth replays its own log exactly: one physics


# --- fallback: a rung with its added terms at neutral values is its base rung -----------------------------------------


@pytest.mark.parametrize("seed", SEEDS)
def test_m2_with_zero_friction_steps_exactly_as_m0(seed):
    ideal = _sealed_truth(seed, "M0.ideal")
    frictionless = IntegratedServo.m2.coulomb_viscous._of({**ideal.values(), "coulomb_friction": 0.0,
                                                           "viscous_friction": 0.0})
    torque = _multi_sine(30.0 * ideal.values()["output_inertia"])
    ideal_log, frictionless_log = simulate(ideal, torque, DT_S), simulate(frictionless, torque, DT_S)
    np.testing.assert_array_equal(frictionless_log.position_rad, ideal_log.position_rad)
    np.testing.assert_array_equal(frictionless_log.velocity_rad_s, ideal_log.velocity_rad_s)


@pytest.mark.parametrize("seed", SEEDS)
def test_fit_coulomb_viscous_on_ideal_data_falls_back_to_zero_friction(seed):
    truth = _sealed_truth(seed, "M0.ideal")
    fitted = fit_coulomb_viscous(_excite(truth), gear_ratio=truth.values()["gear_ratio"])
    values = fitted.values()
    assert values["output_inertia"] == pytest.approx(truth.values()["output_inertia"], rel=1e-3)
    # WHY 1e-6 N.m absolute: the log has no friction in it; a fit that invents more than round-off is wrong.
    assert values["coulomb_friction"] == pytest.approx(0.0, abs=1e-6)
    assert values["viscous_friction"] == pytest.approx(0.0, abs=1e-6)


# --- the ruler can fail: the wrong rung on the data shows ------------------------------------------------------------


@pytest.mark.parametrize("seed", SEEDS)
def test_fitting_m0_to_m2_data_leaves_a_large_residual(seed):
    truth = _sealed_truth(seed, "M2.coulomb_viscous")
    log = _excite(truth)
    gear_ratio = truth.values()["gear_ratio"]
    wrong = replay_velocity_error(fit_ideal(log, gear_ratio=gear_ratio), log)
    right = replay_velocity_error(fit_coulomb_viscous(log, gear_ratio=gear_ratio), log)
    spread = float(np.std(log.velocity_rad_s))
    # WHY 10 % of the spread and 10x the right rung: friction at least 2/3 of the drive's static margin acts all run;
    # an M0 with no friction must replay visibly wrong, or this ruler could not tell M0 from M2.
    assert wrong > 0.10 * spread
    assert wrong > 10.0 * right


def test_every_fit_refuses_a_log_where_the_joint_never_moved():
    still = simulate(IntegratedServo.m2.coulomb_viscous(output_inertia=0.01, gear_ratio=10.0, coulomb_friction=0.2,
                                                         viscous_friction=0.01),
                     np.full(1000, 0.1), DT_S)  # inside Coulomb: stuck the whole run
    assert not np.any(still.velocity_rad_s)
    for fit in (fit_ideal, fit_datasheet, fit_coulomb_viscous, fit_stribeck):
        with pytest.raises(ValueError):
            fit(still, gear_ratio=10.0)
