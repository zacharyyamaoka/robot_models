"""Acceptance ruler for the encoder's runnable rungs: M0.quantiser, M1.noise_latency, M2.eccentricity.

FROZEN: written before the implementation; the implementer may not edit it. The spec is the equations in
src/robot_models/sensors/encoder/ladder.py:

    M0.quantiser      q_reported = round(q/lsb)·lsb, lsb = 2π/counts_per_rev
    M1.noise_latency  q_reported(t) = round((q(t − latency) + n)/lsb)·lsb, n ~ N(0, noise_sigma²)
    M2.eccentricity   q_reported = round((q + e(q) + n)/lsb)·lsb, delayed; e(q) the eccentricity harmonics

The API this ruler pins (robot_models.sensors.encoder.models):

    QuantiserParameters(counts_per_rev)                                       .rung == "M0.quantiser"
    NoiseLatencyParameters(counts_per_rev, noise_sigma, latency)              .rung == "M1.noise_latency"
    EccentricityParameters(counts_per_rev, noise_sigma, latency,
                           eccentricity_harmonics)                            .rung == "M2.eccentricity"
        eccentricity_harmonics: tuple of (harmonic, amplitude [rad], phase [rad])

    quantise(parameters, angle_rad) -> reported angle [rad]                  (M0; also accepts M1/M2 params)
    eccentricity_error(harmonics, angle_rad) -> e(q) = Σ amplitude·sin(harmonic·q + phase)  [rad]
    read_noise_latency(parameters, angle_at, time_s, rng) -> reported [rad]  (M1; angle_at: time -> true angle)
    read_eccentricity(parameters, angle_at, time_s, rng) -> reported [rad]   (M2; e evaluated at the delayed angle)

    fit_quantiser(angle_rad, reported_rad) -> QuantiserParameters
    fit_noise_latency(time_s, angle_rad, reported_rad) -> NoiseLatencyParameters
    fit_eccentricity(time_s, angle_rad, reported_rad, harmonic_orders) -> EccentricityParameters
        angle_rad here: the TRUE angle sampled at time_s (a reference encoder's reading)

Angles are numpy arrays in, numpy arrays out (same shape); SI units throughout. No wrapping: the reading is a
multi-turn angle, exactly as the ladder writes it (no modulo in the equation).
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from robot_models.generic import defaults, generic
from robot_models.sensors.encoder.ladder import LADDER
from robot_models.sensors.encoder.models import (
    EccentricityParameters,
    NoiseLatencyParameters,
    QuantiserParameters,
    eccentricity_error,
    fit_eccentricity,
    fit_noise_latency,
    fit_quantiser,
    quantise,
    read_eccentricity,
    read_noise_latency,
)

SEEDS = (11, 2026, 90210)

# --- helpers ---------------------------------------------------------------------------------------------------------


def lsb_of(counts_per_rev: int) -> float:
    return 2.0 * math.pi / counts_per_rev


def assert_on_grid(reported: np.ndarray, counts_per_rev: int) -> None:
    """Every reading is an integer multiple of the resolution (the quantiser's defining invariant)."""
    steps = np.asarray(reported) / lsb_of(counts_per_rev)
    assert np.allclose(steps, np.round(steps), rtol=0.0, atol=1e-6), "a reading is off the lsb grid"


def wobbling_turns(time_s: np.ndarray) -> np.ndarray:
    """One turn per second plus a 3 Hz wobble: varying speed separates latency (∝ speed) from the harmonics (∝ angle)."""
    return 2.0 * math.pi * time_s + 0.3 * np.sin(2.0 * math.pi * 3.0 * time_s)


def assert_inside_generic(**values: object) -> None:
    """A sealed draw must be a legal generic encoder: generic() raises OutsideRange otherwise."""
    generic("encoder", **values)


def phasors(harmonics) -> dict[int, complex]:
    """{harmonic: amplitude·e^{i·phase}}: compares harmonics without the (−A, φ+π) ambiguity of sin."""
    table: dict[int, complex] = {}
    for harmonic, amplitude, phase in harmonics:
        table[int(harmonic)] = table.get(int(harmonic), 0j) + amplitude * complex(math.cos(phase), math.sin(phase))
    return table


# --- the parameter dataclasses mirror the ladder ---------------------------------------------------------------------


@pytest.mark.parametrize("parameters_type", [QuantiserParameters, NoiseLatencyParameters, EccentricityParameters])
def test_parameter_fields_are_the_ladders_canonical_names(parameters_type):
    rung = parameters_type.rung
    field_names = tuple(field.name for field in dataclasses.fields(parameters_type))
    assert set(field_names) == set(LADDER.parameters(rung))
    assert parameters_type.__dataclass_params__.frozen


def test_a_quantiser_needs_a_positive_count():
    with pytest.raises(ValueError):
        QuantiserParameters(counts_per_rev=0)


# --- M0.quantiser ----------------------------------------------------------------------------------------------------


def test_m0_hand_values_four_counts_per_rev():
    # lsb = π/2: 0.7/lsb = 0.446 -> 0; 1.0/lsb = 0.637 -> 1; −1.0 -> −1; 7.0/lsb = 4.456 -> 4 (= 2π, no wrapping)
    parameters = QuantiserParameters(counts_per_rev=4)
    reported = quantise(parameters, np.array([0.7, 1.0, -1.0, 7.0]))
    assert np.allclose(reported, [0.0, math.pi / 2, -math.pi / 2, 2.0 * math.pi], atol=1e-12)


@pytest.mark.parametrize("counts_per_rev", [2, 360, 16384, 2**20])
def test_m0_on_grid_within_half_lsb_and_idempotent(counts_per_rev):
    parameters = QuantiserParameters(counts_per_rev=counts_per_rev)
    angle = np.random.default_rng(0).uniform(-20.0, 20.0, 5000)
    reported = quantise(parameters, angle)
    assert reported.shape == angle.shape
    assert_on_grid(reported, counts_per_rev)
    assert np.max(np.abs(reported - angle)) <= lsb_of(counts_per_rev) / 2 + 1e-12
    assert np.array_equal(quantise(parameters, reported), reported)


def test_m0_finer_resolution_tracks_closer():
    angle = np.linspace(0.0, 2.0 * math.pi, 10001)
    coarse = np.max(np.abs(quantise(QuantiserParameters(counts_per_rev=64), angle) - angle))
    fine = np.max(np.abs(quantise(QuantiserParameters(counts_per_rev=4096), angle) - angle))
    assert fine < coarse / 32


@pytest.mark.parametrize("seed", SEEDS)
def test_m0_recovers_hidden_counts_per_rev(seed):
    rng = np.random.default_rng(seed)
    sealed = int(rng.integers(100, 2**18))
    assert_inside_generic(counts_per_rev=sealed)
    angle = np.sort(rng.uniform(-math.pi, math.pi, 4 * sealed))  # ~4 samples per count: every step is seen
    reported = quantise(QuantiserParameters(counts_per_rev=sealed), angle)
    fitted = fit_quantiser(angle, reported)
    # WHY exact: noise-free readings sit on the lsb grid, so the count is an integer the data pins exactly
    assert isinstance(fitted, QuantiserParameters)
    assert fitted.counts_per_rev == sealed


# --- M1.noise_latency ------------------------------------------------------------------------------------------------


def test_m1_noise_free_is_the_quantiser_of_the_delayed_angle():
    parameters = NoiseLatencyParameters(counts_per_rev=1000, noise_sigma=0.0, latency=0.004)
    time_s = np.linspace(0.0, 1.0, 2001)
    speed = 3.0  # rad/s ramp: q(t) = 3 t

    reported = read_noise_latency(parameters, lambda t: speed * t, time_s, np.random.default_rng(0))

    expected = np.round(speed * (time_s - 0.004) / lsb_of(1000)) * lsb_of(1000)
    assert np.allclose(reported, expected, atol=1e-12)


def test_m1_statistics_at_standstill():
    # Large noise against a fine grid: the reading's mean is the angle and its variance noise² + lsb²/12 (Widrow).
    parameters = NoiseLatencyParameters(counts_per_rev=2**14, noise_sigma=0.01, latency=0.0)
    time_s = np.arange(100_000) * 1e-4
    reported = read_noise_latency(parameters, lambda t: np.full_like(t, 0.3), time_s, np.random.default_rng(5))
    assert_on_grid(reported, 2**14)
    expected_std = math.sqrt(0.01**2 + lsb_of(2**14) ** 2 / 12)
    # WHY these bounds: 1e5 samples put the mean's std at 3e-5 rad and the std's relative error at 0.2 %
    assert abs(np.mean(reported) - 0.3) < 2e-4
    assert abs(np.std(reported) / expected_std - 1.0) < 0.02


def test_m1_is_deterministic_for_a_seed_and_noisy_across_seeds():
    parameters = NoiseLatencyParameters(counts_per_rev=2**14, noise_sigma=0.002, latency=0.001)
    time_s = np.linspace(0.0, 0.5, 501)
    first = read_noise_latency(parameters, wobbling_turns, time_s, np.random.default_rng(1))
    again = read_noise_latency(parameters, wobbling_turns, time_s, np.random.default_rng(1))
    other = read_noise_latency(parameters, wobbling_turns, time_s, np.random.default_rng(2))
    assert np.array_equal(first, again)
    assert not np.array_equal(first, other)


@pytest.mark.parametrize("seed", SEEDS)
def test_m1_falls_back_to_m0_at_neutral_noise_and_latency(seed):
    rng = np.random.default_rng(seed)
    counts_per_rev = int(rng.integers(2, 2**20))
    time_s = np.sort(rng.uniform(0.0, 2.0, 3000))
    m1 = NoiseLatencyParameters(counts_per_rev=counts_per_rev, noise_sigma=0.0, latency=0.0)
    reported = read_noise_latency(m1, wobbling_turns, time_s, np.random.default_rng(seed))
    assert np.array_equal(reported, quantise(QuantiserParameters(counts_per_rev=counts_per_rev), wobbling_turns(time_s)))


def draw_m1(rng: np.random.Generator) -> tuple[int, float, float]:
    """Sealed M1 values inside the generic ranges, in the identifiable part of them.

    WHY the sub-range: noise between 2 and 4 lsb dithers the quantiser (so sigma is seen through it) and a latency of
    0.1-5 ms is what a drive's encoder has; the generic range also holds pathological corners (2 counts per rev).
    """
    counts_per_rev = int(2 ** rng.integers(12, 17))
    noise_sigma = float(rng.uniform(2.0, 4.0) * lsb_of(counts_per_rev))
    latency = float(rng.uniform(1e-4, 5e-3))
    assert_inside_generic(counts_per_rev=counts_per_rev, noise_sigma=noise_sigma, latency=latency)
    return counts_per_rev, noise_sigma, latency


@pytest.mark.parametrize("seed", SEEDS)
def test_m1_recovers_hidden_parameters(seed):
    rng = np.random.default_rng(seed)
    counts_per_rev, noise_sigma, latency = draw_m1(rng)
    sealed = NoiseLatencyParameters(counts_per_rev=counts_per_rev, noise_sigma=noise_sigma, latency=latency)
    time_s = np.arange(40_000) * 1e-4  # 4 s at 10 kHz

    reported = read_noise_latency(sealed, wobbling_turns, time_s, rng)
    fitted = fit_noise_latency(time_s, wobbling_turns(time_s), reported)

    assert isinstance(fitted, NoiseLatencyParameters)
    assert fitted.counts_per_rev == counts_per_rev  # WHY exact: readings stay on the lsb grid whatever the noise
    # WHY 2e-5 s: least squares on speed·latency gives ~2e-6 s std here; 10x margin, still 5x under the smallest draw
    assert abs(fitted.latency - latency) < 2e-5
    # WHY 10 %: 4e4 samples estimate a std to ~0.4 %; the rest covers the quantiser's lsb²/12 correction
    assert abs(fitted.noise_sigma / noise_sigma - 1.0) < 0.10


# --- M2.eccentricity -------------------------------------------------------------------------------------------------


def test_eccentricity_error_closed_form():
    angle = np.linspace(-7.0, 7.0, 1001)
    harmonics = ((1, 0.002, 0.5), (3, 0.0007, -1.2))
    expected = 0.002 * np.sin(angle + 0.5) + 0.0007 * np.sin(3 * angle - 1.2)
    assert np.allclose(eccentricity_error(harmonics, angle), expected, atol=1e-15)
    assert np.array_equal(eccentricity_error((), angle), np.zeros_like(angle))


def test_m2_noise_free_closed_form():
    # No noise, no delay: round((q + A·sin(k q + φ))/lsb)·lsb, read straight off the ladder equation
    harmonics = ((1, 0.003, 0.4), (2, 0.001, 2.0))
    parameters = EccentricityParameters(counts_per_rev=4096, noise_sigma=0.0, latency=0.0,
                                        eccentricity_harmonics=harmonics)
    time_s = np.linspace(0.0, 2.0, 4001)
    angle = wobbling_turns(time_s)

    reported = read_eccentricity(parameters, wobbling_turns, time_s, np.random.default_rng(0))

    lsb = lsb_of(4096)
    distorted = angle + 0.003 * np.sin(angle + 0.4) + 0.001 * np.sin(2 * angle + 2.0)
    assert np.allclose(reported, np.round(distorted / lsb) * lsb, atol=1e-12)
    assert not np.allclose(reported, quantise(QuantiserParameters(counts_per_rev=4096), angle), atol=1e-12)


def test_m2_harmonics_ride_the_delayed_angle():
    # "delayed": the whole reading, eccentricity included, is of q(t − latency)
    harmonics = ((1, 0.004, 0.0),)
    parameters = EccentricityParameters(counts_per_rev=2**16, noise_sigma=0.0, latency=0.01,
                                        eccentricity_harmonics=harmonics)
    time_s = np.linspace(0.0, 1.0, 1001)
    reported = read_eccentricity(parameters, wobbling_turns, time_s, np.random.default_rng(0))
    delayed = wobbling_turns(time_s - 0.01)
    lsb = lsb_of(2**16)
    assert np.allclose(reported, np.round((delayed + 0.004 * np.sin(delayed)) / lsb) * lsb, atol=1e-12)


@pytest.mark.parametrize("seed", SEEDS)
@pytest.mark.parametrize("neutral", [(), ((1, 0.0, 0.7), (2, 0.0, -1.0))])
def test_m2_falls_back_to_m1_without_eccentricity(seed, neutral):
    rng = np.random.default_rng(seed)
    counts_per_rev, noise_sigma, latency = draw_m1(rng)
    time_s = np.arange(5000) * 1e-4
    m1 = NoiseLatencyParameters(counts_per_rev=counts_per_rev, noise_sigma=noise_sigma, latency=latency)
    m2 = EccentricityParameters(counts_per_rev=counts_per_rev, noise_sigma=noise_sigma, latency=latency,
                                eccentricity_harmonics=neutral)
    # WHY the same seed: a fallback is the same model, so it draws the same noise from the same generator
    from_m1 = read_noise_latency(m1, wobbling_turns, time_s, np.random.default_rng(seed))
    from_m2 = read_eccentricity(m2, wobbling_turns, time_s, np.random.default_rng(seed))
    assert np.array_equal(from_m1, from_m2)


def test_m2_falls_back_to_m0_at_every_neutral_value():
    m2 = EccentricityParameters(counts_per_rev=777, noise_sigma=0.0, latency=0.0, eccentricity_harmonics=())
    time_s = np.linspace(0.0, 3.0, 3001)
    reported = read_eccentricity(m2, wobbling_turns, time_s, np.random.default_rng(3))
    assert np.array_equal(reported, quantise(QuantiserParameters(counts_per_rev=777), wobbling_turns(time_s)))


@pytest.mark.parametrize("seed", SEEDS)
def test_m2_recovers_hidden_parameters(seed):
    rng = np.random.default_rng(seed)
    counts_per_rev, noise_sigma, latency = draw_m1(rng)
    # WHY 1-5 mrad: an off-centre magnet's first harmonics; the generic default is () with no range to bound it
    harmonics = tuple((order, float(rng.uniform(1e-3, 5e-3)), float(rng.uniform(-math.pi, math.pi)))
                      for order in (1, 2))
    assert_inside_generic(counts_per_rev=counts_per_rev, noise_sigma=noise_sigma, latency=latency,
                          eccentricity_harmonics=harmonics)
    sealed = EccentricityParameters(counts_per_rev=counts_per_rev, noise_sigma=noise_sigma, latency=latency,
                                    eccentricity_harmonics=harmonics)
    time_s = np.arange(40_000) * 1e-4  # 4 s at 10 kHz: four turns

    reported = read_eccentricity(sealed, wobbling_turns, time_s, rng)
    fitted = fit_eccentricity(time_s, wobbling_turns(time_s), reported, harmonic_orders=(1, 2))

    assert isinstance(fitted, EccentricityParameters)
    assert fitted.counts_per_rev == counts_per_rev
    assert abs(fitted.latency - latency) < 2e-5           # WHY: as M1; harmonics are fitted jointly, not absorbed
    assert abs(fitted.noise_sigma / noise_sigma - 1.0) < 0.10
    sealed_phasors, fitted_phasors = phasors(harmonics), phasors(fitted.eccentricity_harmonics)
    assert set(fitted_phasors) == {1, 2}
    for order in (1, 2):
        # WHY 2e-4 rad: each phasor's std is ~sigma·sqrt(2/N) <= 4e-5 rad here; 5x margin, 5x under the smallest draw
        assert abs(fitted_phasors[order] - sealed_phasors[order]) < 2e-4


def test_the_oracle_ranges_are_the_ones_this_ruler_draws_inside():
    # Guards the hidden-truth draws: if the generic ranges tighten, this ruler must be revisited, not silently pass.
    table = defaults("encoder")
    assert table["counts_per_rev"].low <= 2 and table["counts_per_rev"].high >= 2**20
    assert table["noise_sigma"].high >= 4.0 * lsb_of(2**12)
    assert table["latency"].high >= 5e-3
