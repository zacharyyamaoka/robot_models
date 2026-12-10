"""The encoder's runnable rungs: true shaft angle in, reported angle out, and fits that recover each rung's parameters.

Each rung is a frozen parameters dataclass (field names = the ladder's canonical names, SI units) and a pure function
that applies the equation written in ``ladder.py``:

    M0.quantiser      q_reported = round(q/lsb)·lsb, lsb = 2π/counts_per_rev
    M1.noise_latency  q_reported(t) = round((q(t − latency) + n)/lsb)·lsb, n ~ N(0, noise_sigma²)
    M2.eccentricity   q_reported = round((q + e(q) + n)/lsb)·lsb, delayed; e(q) the eccentricity harmonics

    import numpy as np
    from robot_models.sensors.encoder.models import NoiseLatencyParameters, fit_noise_latency, read_noise_latency

    sensor = NoiseLatencyParameters(counts_per_rev=4096, noise_sigma=0.003, latency=0.001)
    time_s = np.arange(40_000) * 1e-4
    reported = read_noise_latency(sensor, lambda t: 6.0 * t + 0.3 * np.sin(20.0 * t), time_s, np.random.default_rng(0))
    fitted = fit_noise_latency(time_s, 6.0 * time_s + 0.3 * np.sin(20.0 * time_s), reported)

The reading is a multi-turn angle (no wrapping), exactly as the ladder writes it. M2.wear is not here: it changes the
eccentricity's amplitude over vibration hours, which is a parameter schedule, not a different reading.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass
from typing import ClassVar

import numpy as np

Harmonic = tuple[int, float, float]
"""One eccentricity harmonic: (harmonic order, amplitude [rad], phase [rad]) of amplitude·sin(harmonic·q + phase)."""

AngleAt = Callable[[np.ndarray], np.ndarray]
"""The true shaft angle [rad] as a function of time [s]."""

# --- parameters, one dataclass per rung --------------------------------------------------------------------------------


def _check_counts_per_rev(counts_per_rev: int) -> None:
    if int(counts_per_rev) != counts_per_rev or counts_per_rev < 1:
        raise ValueError(f"counts_per_rev must be an integer >= 1, got {counts_per_rev!r}")


def _check_noise_latency(noise_sigma: float, latency: float) -> None:
    if not math.isfinite(noise_sigma) or noise_sigma < 0.0:
        raise ValueError(f"noise_sigma must be finite and >= 0, got {noise_sigma!r}")
    # WHY latency's sign is free: a fit on a zero-latency sensor lands a hair either side of zero, and that is honest.
    if not math.isfinite(latency):
        raise ValueError(f"latency must be finite, got {latency!r}")


def _normalised_harmonics(harmonics: Iterable[Sequence[float]]) -> tuple[Harmonic, ...]:
    table = []
    for entry in harmonics:
        order, amplitude, phase = entry
        if int(order) != order or order < 1:
            raise ValueError(f"an eccentricity harmonic's order must be an integer >= 1, got {order!r}")
        table.append((int(order), float(amplitude), float(phase)))
    return tuple(table)


@dataclass(frozen=True)
class QuantiserParameters:
    """M0.quantiser: an ideal quantiser of the shaft angle, ``counts_per_rev`` readings per revolution."""

    rung: ClassVar[str] = "M0.quantiser"

    counts_per_rev: int

    def __post_init__(self) -> None:
        _check_counts_per_rev(self.counts_per_rev)


@dataclass(frozen=True)
class NoiseLatencyParameters:
    """M1.noise_latency: the M0 quantiser reading a delayed angle (``latency`` [s]) plus Gaussian noise
    (``noise_sigma`` [rad])."""

    rung: ClassVar[str] = "M1.noise_latency"

    counts_per_rev: int
    noise_sigma: float
    latency: float

    def __post_init__(self) -> None:
        _check_counts_per_rev(self.counts_per_rev)
        _check_noise_latency(self.noise_sigma, self.latency)


@dataclass(frozen=True)
class EccentricityParameters:
    """M2.eccentricity: M1 plus an angle error periodic in the shaft angle, a tuple of (harmonic, amplitude [rad],
    phase [rad])."""

    rung: ClassVar[str] = "M2.eccentricity"

    counts_per_rev: int
    noise_sigma: float
    latency: float
    eccentricity_harmonics: tuple[Harmonic, ...] = ()

    def __post_init__(self) -> None:
        _check_counts_per_rev(self.counts_per_rev)
        _check_noise_latency(self.noise_sigma, self.latency)
        object.__setattr__(self, "eccentricity_harmonics", _normalised_harmonics(self.eccentricity_harmonics))


# WHY a runtime PEP 604 union (not a string annotation): its __args__ are read at runtime.
EncoderParameters = QuantiserParameters | NoiseLatencyParameters | EccentricityParameters

# --- the rungs as pure functions -------------------------------------------------------------------------------------


def resolution_rad(counts_per_rev: int) -> float:
    """The quantiser's step, lsb = 2π/counts_per_rev [rad] (M0.quantiser)."""
    return 2.0 * math.pi / counts_per_rev


def quantise(parameters: EncoderParameters, angle_rad: np.ndarray) -> np.ndarray:
    """M0.quantiser: round(q/lsb)·lsb. Multi-turn, no wrapping. Takes any rung's parameters (reads counts_per_rev)."""
    lsb = resolution_rad(parameters.counts_per_rev)
    return np.round(np.asarray(angle_rad, dtype=float) / lsb) * lsb


def eccentricity_error(harmonics: Iterable[Sequence[float]], angle_rad: np.ndarray) -> np.ndarray:
    """M2.eccentricity's e(q) = Σ amplitude·sin(harmonic·q + phase) [rad]; no harmonics give exact zeros."""
    angle = np.asarray(angle_rad, dtype=float)
    error = np.zeros_like(angle)
    for order, amplitude, phase in _normalised_harmonics(harmonics):
        error = error + amplitude * np.sin(order * angle + phase)
    return error


def _delayed_angle_and_noise(parameters: NoiseLatencyParameters | EccentricityParameters, angle_at: AngleAt,
                             time_s: np.ndarray, random_generator: np.random.Generator
                             ) -> tuple[np.ndarray, np.ndarray]:
    time_s = np.asarray(time_s, dtype=float)
    delayed = np.asarray(angle_at(time_s - parameters.latency), dtype=float)
    # WHY always draw, even at noise_sigma = 0: M2 must draw the very same noise as M1 for one seed, so a rung that
    # falls back to the one below it is the same model, sample for sample.
    noise = random_generator.normal(0.0, parameters.noise_sigma, size=delayed.shape)
    return delayed, noise


def read_noise_latency(parameters: NoiseLatencyParameters | EccentricityParameters, angle_at: AngleAt,
                       time_s: np.ndarray, random_generator: np.random.Generator) -> np.ndarray:
    """M1.noise_latency: round((q(t − latency) + n)/lsb)·lsb, n ~ N(0, noise_sigma²), at each ``time_s``."""
    delayed, noise = _delayed_angle_and_noise(parameters, angle_at, time_s, random_generator)
    lsb = resolution_rad(parameters.counts_per_rev)
    return np.round((delayed + noise) / lsb) * lsb


def read_eccentricity(parameters: EccentricityParameters, angle_at: AngleAt, time_s: np.ndarray,
                      random_generator: np.random.Generator) -> np.ndarray:
    """M2.eccentricity: round((qd + e(qd) + n)/lsb)·lsb with qd = q(t − latency): the error rides the delayed angle."""
    delayed, noise = _delayed_angle_and_noise(parameters, angle_at, time_s, random_generator)
    lsb = resolution_rad(parameters.counts_per_rev)
    distorted = delayed + eccentricity_error(parameters.eccentricity_harmonics, delayed)
    return np.round((distorted + noise) / lsb) * lsb


# --- fits: recover each rung's parameters from (true angle, reading) pairs -------------------------------------------


def fit_counts_per_rev(reported_rad: np.ndarray, max_multiple: int = 16) -> int:
    """The smallest counts_per_rev whose lsb grid holds every reading (M0.quantiser, shared by every rung's fit).

    Readings are integer multiples of lsb, so so are their differences: the smallest nonzero difference is a whole
    number of lsb, and the grid test then picks the smallest multiple of it that every reading sits on.
    """
    reported = np.unique(np.asarray(reported_rad, dtype=float).ravel())
    steps = np.diff(reported)
    scale = max(1.0, float(np.max(np.abs(reported)))) if reported.size else 1.0
    steps = steps[steps > 1e-12 * scale]
    if steps.size == 0:
        raise ValueError("need at least two distinct readings to fit counts_per_rev")
    smallest_step = float(np.min(steps))
    base_counts = max(1, round(2.0 * math.pi / smallest_step))
    for multiple in range(1, max_multiple + 1):
        counts_per_rev = base_counts * multiple
        position = reported * counts_per_rev / (2.0 * math.pi)
        # WHY 1e-6 counts: a reading k·lsb divides back to k with float error ~1e-10 even a million counts out
        if np.max(np.abs(position - np.round(position))) < 1e-6:
            return int(counts_per_rev)
    raise ValueError("the readings sit on no quantiser grid near the smallest step between them")


def fit_quantiser(angle_rad: np.ndarray, reported_rad: np.ndarray) -> QuantiserParameters:
    """M0.quantiser: counts_per_rev from the lsb grid the readings sit on (``angle_rad`` is only a shape check)."""
    if np.shape(angle_rad) != np.shape(reported_rad):
        raise ValueError("angle_rad and reported_rad must have the same shape")
    return QuantiserParameters(counts_per_rev=fit_counts_per_rev(reported_rad))


def _delayed_samples(time_s: np.ndarray, angle_rad: np.ndarray, speed_rad_s: np.ndarray,
                     latency: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The true angle and speed at t − latency, interpolated from the samples, and which samples have a past to read."""
    delayed_time = time_s - latency
    inside = (delayed_time >= time_s[0]) & (delayed_time <= time_s[-1])
    # WHY linear interpolation: at 10 kHz its error is ~q''·dt²/8 ≈ 1e-7 rad, a hundredth of the noise it sits in
    delayed_angle = np.interp(delayed_time, time_s, angle_rad)
    delayed_speed = np.interp(delayed_time, time_s, speed_rad_s)
    return delayed_angle, delayed_speed, inside


def _harmonic_basis(orders: Sequence[int], angle_rad: np.ndarray) -> np.ndarray:
    columns = []
    for order in orders:
        columns.append(np.sin(order * angle_rad))
        columns.append(np.cos(order * angle_rad))
    return np.column_stack(columns) if columns else np.zeros((angle_rad.size, 0))


def _fit_latency_and_harmonics(time_s: np.ndarray, angle_rad: np.ndarray, reported_rad: np.ndarray,
                               harmonic_orders: Sequence[int], iterations: int = 12
                               ) -> tuple[float, np.ndarray, np.ndarray]:
    """Gauss-Newton on reported ≈ qd + Σ (s_k sin(k qd) + c_k cos(k qd)), qd = q(t − latency).

    Returns (latency, the sin/cos coefficients, the residual on the samples used). WHY joint: the harmonics depend on
    the angle and the latency on the speed; a varying speed separates them, but only if both are fitted together.
    """
    time_s = np.asarray(time_s, dtype=float).ravel()
    angle_rad = np.asarray(angle_rad, dtype=float).ravel()
    reported_rad = np.asarray(reported_rad, dtype=float).ravel()
    if not (time_s.shape == angle_rad.shape == reported_rad.shape):
        raise ValueError("time_s, angle_rad and reported_rad must have the same shape")
    order_index = np.argsort(time_s, kind="stable")
    time_s, angle_rad, reported_rad = time_s[order_index], angle_rad[order_index], reported_rad[order_index]
    speed_rad_s = np.gradient(angle_rad, time_s)

    latency = 0.0
    coefficients = np.zeros(2 * len(harmonic_orders))
    for _ in range(iterations):
        delayed_angle, delayed_speed, inside = _delayed_samples(time_s, angle_rad, speed_rad_s, latency)
        basis = _harmonic_basis(harmonic_orders, delayed_angle[inside])
        residual = reported_rad[inside] - delayed_angle[inside] - basis @ coefficients
        # d(model)/d(latency) = −q'(t − latency)·(1 + e'(qd)); e' is a few mrad, kept for an exact Jacobian
        slope_of_error = np.zeros(int(inside.sum()))
        for index, order in enumerate(harmonic_orders):
            sin_coefficient, cos_coefficient = coefficients[2 * index], coefficients[2 * index + 1]
            slope_of_error += order * (sin_coefficient * np.cos(order * delayed_angle[inside])
                                       - cos_coefficient * np.sin(order * delayed_angle[inside]))
        latency_column = -delayed_speed[inside] * (1.0 + slope_of_error)
        jacobian = np.column_stack([latency_column, basis])
        step, *_ = np.linalg.lstsq(jacobian, residual, rcond=None)
        latency += float(step[0])
        coefficients = coefficients + step[1:]
        if abs(step[0]) < 1e-10 and (step.size == 1 or np.max(np.abs(step[1:])) < 1e-10):
            break

    delayed_angle, _, inside = _delayed_samples(time_s, angle_rad, speed_rad_s, latency)
    residual = reported_rad[inside] - delayed_angle[inside] - _harmonic_basis(harmonic_orders,
                                                                              delayed_angle[inside]) @ coefficients
    return latency, coefficients, residual


def _noise_sigma_from_residual(residual: np.ndarray, counts_per_rev: int) -> float:
    # WHY subtract lsb²/12: the quantiser's error is uniform on ±lsb/2 and independent of the noise whenever the input
    # is uniform modulo lsb (Widrow) - dithered by noise of an lsb or more, or by a moving shaft sweeping many lsb even
    # at sub-lsb noise - so the residual's variance is noise_sigma² + lsb²/12. Pinned by test_models_encoder_guards.py.
    variance = float(np.var(residual)) - resolution_rad(counts_per_rev) ** 2 / 12.0
    return math.sqrt(max(variance, 0.0))


def fit_noise_latency(time_s: np.ndarray, angle_rad: np.ndarray, reported_rad: np.ndarray) -> NoiseLatencyParameters:
    """M1.noise_latency from the true angle sampled at ``time_s`` (a reference) and the encoder's readings.

    counts_per_rev from the readings' grid, latency by least squares of the reading on the delayed true angle (needs
    the shaft moving), noise_sigma from the residual's variance less the quantiser's lsb²/12.
    """
    counts_per_rev = fit_counts_per_rev(reported_rad)
    latency, _, residual = _fit_latency_and_harmonics(time_s, angle_rad, reported_rad, harmonic_orders=())
    return NoiseLatencyParameters(counts_per_rev=counts_per_rev,
                                  noise_sigma=_noise_sigma_from_residual(residual, counts_per_rev),
                                  latency=latency)


def fit_eccentricity(time_s: np.ndarray, angle_rad: np.ndarray, reported_rad: np.ndarray,
                     harmonic_orders: Sequence[int] = (1, 2)) -> EccentricityParameters:
    """M2.eccentricity: M1's fit plus one (harmonic, amplitude, phase) per requested order, fitted jointly.

    s·sin(kq) + c·cos(kq) = A·sin(kq + φ) with A = hypot(s, c), φ = atan2(c, s): the phasor A·e^{iφ} = s + i·c.
    """
    orders = tuple(int(order) for order in harmonic_orders)
    if len(set(orders)) != len(orders) or any(order < 1 for order in orders):
        raise ValueError(f"harmonic_orders must be distinct integers >= 1, got {harmonic_orders!r}")
    counts_per_rev = fit_counts_per_rev(reported_rad)
    latency, coefficients, residual = _fit_latency_and_harmonics(time_s, angle_rad, reported_rad, orders)
    harmonics = tuple(
        (order, math.hypot(coefficients[2 * index], coefficients[2 * index + 1]),
         math.atan2(coefficients[2 * index + 1], coefficients[2 * index]))
        for index, order in enumerate(orders))
    return EccentricityParameters(counts_per_rev=counts_per_rev,
                                  noise_sigma=_noise_sigma_from_residual(residual, counts_per_rev),
                                  latency=latency, eccentricity_harmonics=harmonics)
