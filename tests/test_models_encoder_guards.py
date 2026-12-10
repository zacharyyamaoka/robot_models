"""Hardening guards for the encoder lane (robot_models.sensors.encoder.models), on top of the frozen ruler.

FROZEN: written before the implementation change; the implementer may not edit it.

Why this file exists: the frozen ruler draws noise of 2-4 lsb, where the quantiser's lsb²/12 is under 2 % of the
residual's variance, so deleting the dither correction in ``_noise_sigma_from_residual`` still passed it. These guards
fit noise of 0.3 lsb, where lsb²/12 is ~48 % of the residual's variance: dropping the correction reports
sqrt(0.09 + 1/12) ≈ 0.42 lsb for a true 0.30 lsb, a +39 % error against a 10 % tolerance. THIS TEST GOES RED IF THE
lsb²/12 CORRECTION IS REMOVED (each guard also proves its own sharpness: the uncorrected estimate must miss).

WHY the correction still holds below one lsb here: on a moving shaft the true angle is uniform modulo lsb and
independent of the noise, so the quantiser's error is uniform and uncorrelated with the noise even without dither;
the residual's variance is noise_sigma² + lsb²/12 exactly, and the corrected fit recovers sigma to about 1 %.

The API these guards pin, beyond the frozen ruler:

    read_noise_latency(parameters, angle_at, time_s, random_generator) -> reported [rad]
    read_eccentricity(parameters, angle_at, time_s, random_generator) -> reported [rad]
        the 4th argument is named ``random_generator`` (a numpy Generator); passing it positionally still works
    EncoderParameters is written in PEP 604 ``X | Y`` style; models.py never imports typing.Union
    the module docstring's example runs verbatim in a fresh ``python -I`` (every name it uses is imported)
"""

from __future__ import annotations

import ast
import inspect
import math
import subprocess
import sys
import textwrap

import numpy as np
import pytest

from robot_models.sensors.encoder import models as encoder_models
from robot_models.sensors.encoder.models import (
    EccentricityParameters,
    NoiseLatencyParameters,
    eccentricity_error,
    fit_eccentricity,
    fit_noise_latency,
    read_eccentricity,
    read_noise_latency,
)

SEEDS = (11, 2026, 90210)
SUB_LSB_NOISE = 0.3  # noise_sigma in lsb: far enough below one lsb that lsb²/12 dominates the residual
SIGMA_TOLERANCE = 0.10  # the frozen ruler's own sigma tolerance, kept so the two rulers agree


def lsb_of(counts_per_rev: int) -> float:
    return 2.0 * math.pi / counts_per_rev


def wobbling_turns(time_s: np.ndarray) -> np.ndarray:
    """One turn per second plus a 3 Hz wobble: the shaft sweeps thousands of lsb, so it is uniform modulo lsb."""
    return 2.0 * math.pi * time_s + 0.3 * np.sin(2.0 * math.pi * 3.0 * time_s)


def uncorrected_sigma(time_s: np.ndarray, reported: np.ndarray, latency: float) -> float:
    """The estimate a fit WITHOUT the lsb²/12 correction would make: the raw residual's std at the true latency."""
    return float(np.std(reported - wobbling_turns(time_s - latency)))


# --- the dither-correction guard -------------------------------------------------------------------------------------


@pytest.mark.parametrize("counts_per_rev", (4096, 16384, 65536))
@pytest.mark.parametrize("seed", SEEDS)
def test_m1_fit_recovers_sub_lsb_noise_sigma(seed, counts_per_rev):
    """Red if ``_noise_sigma_from_residual`` stops subtracting lsb²/12: the fit then reads ~0.42 lsb for 0.30 lsb."""
    noise_sigma = SUB_LSB_NOISE * lsb_of(counts_per_rev)
    latency = 1.5e-3
    sealed = NoiseLatencyParameters(counts_per_rev=counts_per_rev, noise_sigma=noise_sigma, latency=latency)
    time_s = np.arange(40_000) * 1e-4  # 4 s at 10 kHz, as the frozen ruler

    reported = read_noise_latency(sealed, wobbling_turns, time_s, np.random.default_rng(seed))
    fitted = fit_noise_latency(time_s, wobbling_turns(time_s), reported)

    # the guard is sharp: without the correction the same data misses the tolerance by a wide margin
    assert uncorrected_sigma(time_s, reported, latency) / noise_sigma - 1.0 > 2.0 * SIGMA_TOLERANCE
    assert fitted.counts_per_rev == counts_per_rev
    assert abs(fitted.noise_sigma / noise_sigma - 1.0) < SIGMA_TOLERANCE


@pytest.mark.parametrize("seed", SEEDS)
def test_m2_fit_recovers_sub_lsb_noise_sigma(seed):
    """M2 shares the correction: red too if lsb²/12 is dropped, with harmonics fitted alongside."""
    counts_per_rev = 16384
    noise_sigma = SUB_LSB_NOISE * lsb_of(counts_per_rev)
    latency = 2e-3
    harmonics = ((1, 3e-3, 0.4), (2, 1e-3, -1.1))
    sealed = EccentricityParameters(counts_per_rev=counts_per_rev, noise_sigma=noise_sigma, latency=latency,
                                    eccentricity_harmonics=harmonics)
    time_s = np.arange(40_000) * 1e-4

    reported = read_eccentricity(sealed, wobbling_turns, time_s, np.random.default_rng(seed))
    fitted = fit_eccentricity(time_s, wobbling_turns(time_s), reported, harmonic_orders=(1, 2))

    delayed = wobbling_turns(time_s - latency)
    raw_residual = reported - delayed - eccentricity_error(harmonics, delayed)
    assert float(np.std(raw_residual)) / noise_sigma - 1.0 > 2.0 * SIGMA_TOLERANCE
    assert abs(fitted.noise_sigma / noise_sigma - 1.0) < SIGMA_TOLERANCE


# --- API hygiene: domain name for the random generator, PEP 604 unions, a standalone docstring example ----------------


@pytest.mark.parametrize("read", (read_noise_latency, read_eccentricity))
def test_readers_name_their_random_generator(read):
    """The noise source is ``random_generator``, never the abbreviation ``rng``; positional calls keep working."""
    assert list(inspect.signature(read).parameters)[3] == "random_generator"
    sealed = EccentricityParameters(counts_per_rev=4096, noise_sigma=1e-3, latency=1e-3)
    time_s = np.arange(100) * 1e-3
    by_keyword = read(sealed, wobbling_turns, time_s, random_generator=np.random.default_rng(7))
    by_position = read(sealed, wobbling_turns, time_s, np.random.default_rng(7))
    assert np.array_equal(by_keyword, by_position)


def test_models_use_pep604_unions_not_typing_union():
    tree = ast.parse(inspect.getsource(encoder_models))
    imported_from_typing = {alias.name for node in ast.walk(tree)
                            if isinstance(node, ast.ImportFrom) and node.module == "typing" for alias in node.names}
    assert "Union" not in imported_from_typing, "write EncoderParameters as A | B | C, not typing.Union"
    union_uses = [node.lineno for node in ast.walk(tree)
                  if isinstance(node, ast.Attribute) and node.attr == "Union"]
    assert not union_uses, f"typing.Union used at lines {union_uses}"
    members = set(getattr(encoder_models.EncoderParameters, "__args__", ()))
    assert members == {encoder_models.QuantiserParameters, NoiseLatencyParameters, EccentricityParameters}


def test_module_docstring_example_runs_verbatim_in_a_fresh_interpreter():
    docstring = encoder_models.__doc__ or ""
    example_lines = []
    for line in docstring.splitlines():
        if line.startswith("    ") and (example_lines or line.strip().startswith(("import", "from"))):
            example_lines.append(line)
        elif example_lines and line.strip():
            break
        elif example_lines:
            example_lines.append(line)
    example = textwrap.dedent("\n".join(example_lines)).strip()
    assert "fit_noise_latency" in example, "the module docstring must carry a runnable fit example"
    completed = subprocess.run([sys.executable, "-I", "-c", example], capture_output=True, text=True, timeout=120)
    assert completed.returncode == 0, completed.stderr
