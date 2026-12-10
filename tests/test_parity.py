"""robot_models.parity: the backend-parity ruler (frozen acceptance test, written before the module exists).

One command tape (torque or position commands over time) runs through each backend; every pair of backends is held to
agree on the highest rung both implement, at or below the rung asked for. The generic integrated servo
(``robot_models.generic.generic("integrated_servo")``) is the hidden truth every backend is fed.

The pinned API (``from robot_models.parity import ...``)::

    BACKENDS = ("analytical", "mujoco", "kinematic", "mock")
    GREEN, RED, NOT_SHARED = "green", "red", "not_shared"

    @dataclass(frozen=True)
    class CommandTape:            # mode: "torque" [N.m] or "position" [rad]; one command held per dt_s
        mode: str
        dt_s: float
        commands: tuple[float, ...]

    @dataclass(frozen=True)
    class Backend:                # kind in BACKENDS; name defaults to kind; overrides replace the part's values
        kind: str                 # for this backend only (e.g. a deliberately wrong friction)
        name: str = ""
        overrides: Mapping[str, float] = {}

    @dataclass(frozen=True)
    class ParityResult:
        backends: tuple[str, str] # the two backends' names, in the order given
        rung: str | None          # the shared rung compared ("M2.coulomb_viscous"), None when not_shared
        max_error: float | None   # max |position_a - position_b| over the tape [rad], None when not_shared
        tolerance: float          # [rad]
        verdict: str              # GREEN (max_error <= tolerance), RED, or NOT_SHARED
        def to_json(self) -> str: ...
        @classmethod
        def from_json(cls, text: str) -> ParityResult: ...

    def run_tape(tape, backend, rung, part=None) -> tuple[float, ...]:
        '''Joint position [rad] after each command of the tape (len == len(tape.commands)).'''

    def compare(tape, backends, rung, tolerance, *, part=None) -> tuple[ParityResult, ...]:
        '''One result per pair (i < j) of ``backends`` (str or Backend), in the order given; part defaults to
        generic("integrated_servo").'''

What each backend implements (the rule the ruler holds):

- ``analytical``: torque tapes, the servo rungs of actuators/servo/joint_models.py (M0.ideal, M2.coulomb_viscous, ...).
- ``mujoco``: torque tapes, a hinge of a ``robot_models.mujoco_world.MujocoWorld`` (lazy import), M0 and M2 at least.
- ``kinematic``: position tapes only, position = command: M0.ideal.
- ``mock``: position tapes only, ``interfaces/ideal.py`` ``IdealServo`` (contract behaviour): M0.ideal.

A pair whose shared set is empty for the tape's mode is ``not_shared``: never green, never red.
"""

from __future__ import annotations

import json
import math

import pytest

from robot_models.generic import generic
from robot_models.parity import (
    BACKENDS,
    GREEN,
    NOT_SHARED,
    RED,
    Backend,
    CommandTape,
    ParityResult,
    compare,
    run_tape,
)

M0 = "M0.ideal"
M2 = "M2.coulomb_viscous"
DT_S = 0.001

# Accelerate, reverse, then coast until Coulomb friction sticks the joint: every phase where friction matters.
SWING_TAPE = CommandTape(mode="torque", dt_s=DT_S, commands=(0.5,) * 300 + (-0.5,) * 300 + (0.0,) * 400)
# Friction-sensitive: torques just under and over the generic servo's Coulomb level (0.15 N.m), so the joint sticks,
# breaks away, stops and reverses; a backend that ignores friction moves where the truth stays put.
FRICTION_TAPE = CommandTape(mode="torque", dt_s=DT_S,
                            commands=(0.12,) * 200 + (0.3,) * 200 + (0.0,) * 300 + (-0.4,) * 200 + (0.1,) * 100)
# The same story as positions (a slow sweep, 0.5 rad/s, well under IdealServo's default 2 rad/s): what kinematic and mock take.
POSITION_TAPE = CommandTape(mode="position", dt_s=DT_S,
                            commands=tuple(0.0005 * step for step in range(1, 401))
                            + tuple(0.2 - 0.0005 * step for step in range(1, 401)))

# WHY 1e-6 rad at M0: both backends are semi-implicit Euler on the same inertia with no friction, so they differ only
# by float rounding (measured ~1e-9 rad over these tapes with mujoco 4.1).
M0_TOLERANCE_RAD = 1e-6
# WHY 0.02 rad (~1.1 deg) at M2: MuJoCo's frictionloss is a soft constraint (its stop lags exact Coulomb sticking by a
# few timesteps), so the backends cannot match to rounding; with the friction constraint's time constant at 2 timesteps
# (solreffriction="0.002 1") the measured gap is 0.013 rad on SWING_TAPE and 0.002 rad on FRICTION_TAPE (MuJoCo's
# default 0.02 s gives 0.08 rad and must not pass), while doubling the friction moves the joint by 0.6-1.5 rad. The
# ruler therefore separates "same physics, different integrator" from "wrong physics" by more than 25x.
M2_TOLERANCE_RAD = 0.02

TRUTH = generic("integrated_servo").values
FRICTION_DOUBLED = Backend("analytical", name="analytical_friction_x2",
                           overrides={"coulomb_friction": 2.0 * TRUTH["coulomb_friction"],
                                      "viscous_friction": 2.0 * TRUTH["viscous_friction"]})


def _consistent(result: ParityResult) -> None:
    """A verdict says what its numbers say: no output passes this by accident."""
    assert isinstance(result, ParityResult)
    assert result.verdict in (GREEN, RED, NOT_SHARED)
    if result.verdict == NOT_SHARED:
        assert result.rung is None and result.max_error is None
    else:
        assert isinstance(result.rung, str) and math.isfinite(result.max_error) and result.max_error >= 0.0
        assert result.verdict == (GREEN if result.max_error <= result.tolerance else RED)


# --- the vocabulary ---------------------------------------------------------------------------------------------------


def test_the_backends_and_verdicts_are_named():
    assert BACKENDS == ("analytical", "mujoco", "kinematic", "mock")
    assert (GREEN, RED, NOT_SHARED) == ("green", "red", "not_shared")


def test_a_tape_is_frozen_and_checked():
    with pytest.raises(Exception):
        SWING_TAPE.dt_s = 0.002  # frozen
    with pytest.raises(ValueError):
        CommandTape(mode="velocity", dt_s=DT_S, commands=(0.0,))
    with pytest.raises(ValueError):
        CommandTape(mode="torque", dt_s=0.0, commands=(0.0,))


def test_an_unknown_backend_is_refused():
    with pytest.raises(ValueError):
        compare(SWING_TAPE, ["analytical", "bullet"], M0, M0_TOLERANCE_RAD)


# --- run_tape: each backend actually runs the tape (independent closed-form oracle) -----------------------------------


def _semi_implicit_constant_torque(torque_nm: float, inertia: float, steps: int) -> list[float]:
    # Velocity first, then position with the new velocity: q_n = a dt^2 n (n + 1) / 2.
    acceleration = torque_nm / inertia
    return [acceleration * DT_S ** 2 * n * (n + 1) / 2.0 for n in range(1, steps + 1)]


def test_analytical_m0_runs_the_tape_on_the_generic_inertia():
    tape = CommandTape(mode="torque", dt_s=DT_S, commands=(0.3,) * 200)
    positions = run_tape(tape, "analytical", M0)
    expected = _semi_implicit_constant_torque(0.3, generic("integrated_servo").values["output_inertia"], 200)
    assert len(positions) == 200
    assert max(abs(got - want) for got, want in zip(positions, expected)) < 1e-9


def test_kinematic_position_is_the_command():
    assert run_tape(POSITION_TAPE, "kinematic", M0) == pytest.approx(POSITION_TAPE.commands, abs=1e-12)


def test_mock_tracks_a_slow_position_tape():
    assert run_tape(POSITION_TAPE, "mock", M0) == pytest.approx(POSITION_TAPE.commands, abs=1e-9)


# --- (1) analytical vs mujoco agree on M0 and M2 with identical parameters -------------------------------------------


@pytest.mark.parametrize("tape", [SWING_TAPE, FRICTION_TAPE], ids=["swing", "friction"])
@pytest.mark.parametrize("rung, tolerance", [(M0, M0_TOLERANCE_RAD), (M2, M2_TOLERANCE_RAD)], ids=["M0", "M2"])
def test_analytical_and_mujoco_agree(tape, rung, tolerance):
    pytest.importorskip("mujoco")
    (result,) = compare(tape, ["analytical", "mujoco"], rung, tolerance)
    _consistent(result)
    assert result.backends == ("analytical", "mujoco")
    assert result.rung == rung
    assert result.tolerance == tolerance
    assert result.verdict == GREEN, f"max error {result.max_error} rad over tolerance {tolerance} rad"


def test_mujoco_m0_runs_the_tape_on_the_generic_inertia():
    pytest.importorskip("mujoco")
    tape = CommandTape(mode="torque", dt_s=DT_S, commands=(0.3,) * 200)
    positions = run_tape(tape, "mujoco", M0)
    expected = _semi_implicit_constant_torque(0.3, generic("integrated_servo").values["output_inertia"], 200)
    assert max(abs(got - want) for got, want in zip(positions, expected)) < M0_TOLERANCE_RAD


def test_the_part_given_feeds_every_backend():
    pytest.importorskip("mujoco")
    heavier = generic("integrated_servo", output_inertia=0.013, coulomb_friction=0.1)
    (result,) = compare(SWING_TAPE, ["analytical", "mujoco"], M2, M2_TOLERANCE_RAD, part=heavier)
    _consistent(result)
    assert result.verdict == GREEN
    # ... and it really is fed: the same backend on the default part disagrees with itself on the heavier one.
    default_run = run_tape(SWING_TAPE, "analytical", M2)
    heavier_run = run_tape(SWING_TAPE, "analytical", M2, part=heavier)
    assert max(abs(a - b) for a, b in zip(default_run, heavier_run)) > 10 * M2_TOLERANCE_RAD


# --- (2) kinematic vs analytical: not_shared, never red ---------------------------------------------------------------


@pytest.mark.parametrize("tape", [FRICTION_TAPE, POSITION_TAPE], ids=["torque", "position"])
@pytest.mark.parametrize("rung", [M0, M2])
def test_kinematic_and_analytical_share_nothing(tape, rung):
    (result,) = compare(tape, ["kinematic", "analytical"], rung, M2_TOLERANCE_RAD)
    _consistent(result)
    assert result.backends == ("kinematic", "analytical")
    assert result.verdict == NOT_SHARED


def test_kinematic_and_mock_compare_on_the_highest_shared_rung():
    (result,) = compare(POSITION_TAPE, ["kinematic", "mock"], M2, M0_TOLERANCE_RAD)
    _consistent(result)
    assert result.rung == M0  # asked for M2; M0 is the highest both implement
    assert result.verdict == GREEN


def test_every_pair_is_reported_in_order():
    results = compare(FRICTION_TAPE, ["analytical", "kinematic", "mock"], M2, M2_TOLERANCE_RAD)
    assert [result.backends for result in results] == [("analytical", "kinematic"), ("analytical", "mock"),
                                                       ("kinematic", "mock")]
    for result in results:
        _consistent(result)
        assert result.verdict == NOT_SHARED  # a torque tape: kinematic and mock implement position only


# --- (3) the ruler can fail: friction doubled is RED ------------------------------------------------------------------


@pytest.mark.parametrize("tape", [SWING_TAPE, FRICTION_TAPE], ids=["swing", "friction"])
def test_doubled_friction_is_red_against_the_truth(tape):
    (result,) = compare(tape, ["analytical", FRICTION_DOUBLED], M2, M2_TOLERANCE_RAD)
    _consistent(result)
    assert result.backends == ("analytical", "analytical_friction_x2")
    assert result.rung == M2
    assert result.verdict == RED
    assert result.max_error > 10 * M2_TOLERANCE_RAD


def test_doubled_friction_is_red_against_mujoco():
    pytest.importorskip("mujoco")
    (result,) = compare(SWING_TAPE, ["mujoco", FRICTION_DOUBLED], M2, M2_TOLERANCE_RAD)
    _consistent(result)
    assert result.verdict == RED


def test_doubled_friction_does_not_matter_on_m0():
    # M0 has no friction: the override is real but the rung never reads it, so the two agree to rounding.
    (result,) = compare(SWING_TAPE, ["analytical", FRICTION_DOUBLED], M0, M0_TOLERANCE_RAD)
    _consistent(result)
    assert result.rung == M0 and result.verdict == GREEN


# --- (4) parity.json --------------------------------------------------------------------------------------------------


def test_results_round_trip_through_json():
    results = compare(FRICTION_TAPE, ["analytical", FRICTION_DOUBLED, "kinematic"], M2, M2_TOLERANCE_RAD)
    verdicts = {result.verdict for result in results}
    assert verdicts == {RED, NOT_SHARED}
    for result in results:
        text = result.to_json()
        payload = json.loads(text)
        assert {"backends", "rung", "max_error", "tolerance", "verdict"} <= set(payload)
        assert payload["verdict"] == result.verdict
        again = ParityResult.from_json(text)
        assert again == result
        assert isinstance(again.backends, tuple)
