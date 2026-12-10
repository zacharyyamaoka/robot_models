"""Guards on the integrated servo fits (``robot_models.actuators.servo.fit``) that the hidden-truth suite
(``test_models_integrated_servo.py``, frozen) does not pin:

1. friction is held >= 0 even where an unconstrained least-squares solve returns a negative term (noisy,
   near-frictionless data), so disabling the active set goes red here;
2. ``fit_stribeck`` recovers a Stribeck exponent other than the rung's default 2: data generated with exponent 1 or 3
   is fitted to that exponent, not silently forced to 2.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from robot_models import IntegratedServo
from robot_models.actuators.servo.fit import ServoLog, fit_coulomb_viscous, fit_datasheet, fit_stribeck, simulate
from robot_models.generic import generic

DT_S = 0.0005
TONES_HZ = (0.37, 1.1, 2.9)
TONE_PHASES = (0.0, 1.3, 2.4)
GENERIC = generic("integrated_servo")


def _multi_sine(amplitude_nm: float, seconds: float = 10.0) -> np.ndarray:
    times = np.arange(int(round(seconds / DT_S))) * DT_S
    tones = sum(np.sin(2.0 * math.pi * hz * times + phase) for hz, phase in zip(TONES_HZ, TONE_PHASES))
    return amplitude_nm * tones / len(TONES_HZ)


def _unconstrained_friction(log: ServoLog) -> tuple[float, float]:
    """(coulomb, viscous) from a plain least-squares solve on the sliding and breakaway steps: the oracle that shows
    the guard's premise, written here from the step equation rather than borrowed from the fit."""

    before, after = log.velocity_rad_s[:-1], log.velocity_rad_s[1:]
    acceleration = (after - before) / log.dt_s
    sliding = (before != 0.0) & (after != 0.0) & (np.sign(before) == np.sign(after))
    breakaway = (before == 0.0) & (after != 0.0)
    design = np.vstack([
        np.column_stack([acceleration[sliding], np.sign(before[sliding]), before[sliding]]),
        np.column_stack([acceleration[breakaway], np.sign(log.torque_nm[breakaway]),
                         np.zeros(np.count_nonzero(breakaway))]),
    ])
    target = np.concatenate([log.torque_nm[sliding], log.torque_nm[breakaway]])
    (_, coulomb, viscous), *_ = np.linalg.lstsq(design, target, rcond=None)
    return float(coulomb), float(viscous)


def _noisy_frictionless_log(noise_seed: int) -> ServoLog:
    """A frictionless joint whose logged torque carries 10 mN.m of sensor noise: the noise, not the joint, sets the
    sign of the friction an unconstrained solve returns."""

    truth = IntegratedServo.m2.coulomb_viscous(output_inertia=0.01, gear_ratio=10.0, coulomb_friction=0.0,
                                               viscous_friction=0.0)
    log = simulate(truth, _multi_sine(0.3), DT_S)
    noise = np.random.default_rng(noise_seed).normal(0.0, 0.01, len(log.torque_nm))
    return ServoLog(log.dt_s, log.torque_nm + noise, log.position_rad, log.velocity_rad_s)


# --- (1) friction >= 0 where unconstrained least squares goes negative ----------------------------------------------


# WHY these noise seeds: 2 and 5 drive the unconstrained Coulomb negative, 0 and 1 the viscous, 7 both (measured).
@pytest.mark.parametrize("noise_seed", (0, 1, 2, 5, 7))
@pytest.mark.parametrize("fit", (fit_datasheet, fit_coulomb_viscous))
def test_friction_stays_nonnegative_where_unconstrained_least_squares_goes_negative(fit, noise_seed):
    log = _noisy_frictionless_log(noise_seed)
    assert min(_unconstrained_friction(log)) < 0.0  # the premise: a plain solve would ship a negative friction
    values = fit(log, gear_ratio=10.0).values()
    # WHY >= 0 exactly, not approx: friction cannot push the joint along; a negative term is not a part.
    assert values["coulomb_friction"] >= 0.0
    assert values["viscous_friction"] >= 0.0
    # WHY 1 % on inertia: the clamp re-solves the free terms; it must not trade the friction sign for a wrong inertia.
    assert values["output_inertia"] == pytest.approx(0.01, rel=0.01)


# --- (2) the Stribeck exponent is fitted, not fixed at 2 -------------------------------------------------------------


@pytest.mark.parametrize("exponent", (1.0, 3.0))
@pytest.mark.parametrize("seed", (3, 2026))
def test_fit_stribeck_recovers_an_exponent_other_than_two(seed, exponent):
    rng = np.random.default_rng(seed)
    coulomb = float(rng.uniform(0.05, 0.5))
    values = {"output_inertia": float(np.exp(rng.uniform(np.log(1e-3), np.log(5e-2)))), "gear_ratio": 10.0,
              "coulomb_friction": coulomb, "viscous_friction": float(np.exp(rng.uniform(np.log(5e-3), np.log(0.1)))),
              "breakaway_torque": float(rng.uniform(1.3, 2.0)) * coulomb,
              "stribeck_velocity": float(np.exp(rng.uniform(np.log(0.02), np.log(0.2)))),
              "stribeck_exponent": exponent}
    exponent_default = GENERIC.defaults["stribeck_exponent"]
    assert exponent_default.low <= exponent <= exponent_default.high  # inside the generic servo's range
    truth = IntegratedServo["M3.stribeck"]._of(values)
    log = simulate(truth, _multi_sine(2.0 * values["breakaway_torque"] + 30.0 * values["output_inertia"]), DT_S)
    fitted = fit_stribeck(log, gear_ratio=10.0).values()
    # WHY these tolerances: the frozen suite's for exponent 2 (2 % linear terms, 5 % breakaway, 10 % stribeck_velocity),
    # and 5 % on the exponent. Forced to 2, such data fits the exponent 33-100 % off and stribeck_velocity up to 18 %.
    assert fitted.get("stribeck_exponent", 2.0) == pytest.approx(exponent, rel=0.05)
    for name, rel in {"output_inertia": 0.02, "coulomb_friction": 0.02, "viscous_friction": 0.02,
                      "breakaway_torque": 0.05, "stribeck_velocity": 0.10}.items():
        assert fitted[name] == pytest.approx(values[name], rel=rel), name
