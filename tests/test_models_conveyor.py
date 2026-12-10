"""robot_models.conveyors.conveyor.models: the conveyor ladder's rungs M0.ideal, M2.coulomb_viscous and M3.stribeck as
runnable reference code (FROZEN ruler: the implementer may not edit this file).

The spec is conveyors/conveyor/ladder.py:

    M0.ideal           x = θ_motor·drum_radius/gear_ratio;  (moving_mass + load)·ẍ = F
    M2.coulomb_viscous F_f = coulomb_friction·sign(ẋ) + viscous_friction·ẋ
    M3.stribeck        F_f = (coulomb_friction + (breakaway_force − coulomb_friction)·exp(−(|ẋ|/stribeck_velocity)²))
                             ·sign(ẋ) + viscous_friction·ẋ

Each rung is a frozen parameters dataclass (field names = the ladder's canonical names, SI) and the pure functions apply
it: ``belt_position`` (motor angle -> belt travel), ``drive_force`` (motor torque -> force on the belt),
``friction_force`` (belt speed -> friction), ``step_conveyor`` (state + drive force -> state ``dt_s`` later) and
``simulate`` (a force series -> a ``ConveyorRecord``). A ``fit_*`` per rung recovers the rung's parameters from a record.

The integrator is pinned to the servo family's (actuators/servo/joint_models.py, PEP 0008), so a conveyor twin and a
servo twin agree: semi-implicit Euler (velocity first with friction at the current velocity, then position with the new
velocity); a belt at rest stays at rest while |F| is inside the rung's static level (0 for M0, coulomb_friction for M2,
breakaway_force for M3); friction alone never carries a moving belt across zero speed (it stops there).

The three checks per rung: (1) closed forms derived by hand from the ladder equation, (2) hidden-truth recovery: sealed
values drawn inside robot_models.generic.generic("conveyor")'s ranges, three seeds, simulate, fit, compare, (3) the
fallback chain: a rung with its added parameters at neutral values steps exactly as its base rung.
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from robot_models.conveyors.conveyor.ladder import LADDER
from robot_models.conveyors.conveyor.models import (
    BeltState,
    CoulombViscousConveyor,
    ConveyorRecord,
    IdealConveyor,
    StribeckConveyor,
    belt_position,
    drive_force,
    fit_coulomb_viscous,
    fit_ideal,
    fit_stribeck,
    friction_force,
    simulate,
    step_conveyor,
)
from robot_models.generic import generic

GENERIC = generic("conveyor")
RUNG_CLASSES = {"M0.ideal": IdealConveyor, "M2.coulomb_viscous": CoulombViscousConveyor,
                "M3.stribeck": StribeckConveyor}
SEEDS = (3, 17, 2026)
DT_S = 0.0005


def _rung(key: str):
    (rung,) = [rung for rung in LADDER.rungs if rung.key == key]
    return rung


def _from_generic(cls, **overrides):
    """The rung built from the generic conveyor's defaults: also proves the field names are the generic's names."""
    required = [field.name for field in dataclasses.fields(cls)
                if field.default is dataclasses.MISSING and field.default_factory is dataclasses.MISSING]
    return cls(**{name: float(GENERIC.values[name]) for name in required} | overrides)


M0 = _from_generic(IdealConveyor)
M2 = _from_generic(CoulombViscousConveyor)
M3 = _from_generic(StribeckConveyor)


# --- the dataclasses are the ladder's rungs ---------------------------------------------------------------------------


@pytest.mark.parametrize("key", RUNG_CLASSES)
def test_each_rung_dataclass_is_frozen_and_named_by_the_ladder(key):
    cls = RUNG_CLASSES[key]
    assert dataclasses.is_dataclass(cls) and cls.__dataclass_params__.frozen
    assert cls.rung == key  # a class attribute naming the rung it implements
    fields = dataclasses.fields(cls)
    required = {field.name for field in fields
                if field.default is dataclasses.MISSING and field.default_factory is dataclasses.MISSING}
    # The rung's required parameters (its own adds plus every base's) are exactly the dataclass's required fields;
    # any optional field must be a name the ladder lets the rung read when stated.
    assert required == set(LADDER.parameters(key))
    assert {field.name for field in fields} <= set(LADDER.holds(key))
    with pytest.raises(dataclasses.FrozenInstanceError):
        setattr(_from_generic(cls), "moving_mass", 1.0)


@pytest.mark.parametrize("name", ["drum_radius", "gear_ratio", "moving_mass"])
@pytest.mark.parametrize("bad", [0.0, -1.0, math.nan])
def test_a_rung_refuses_a_non_positive_geometry_or_mass(name, bad):
    with pytest.raises(ValueError):
        _from_generic(StribeckConveyor, **{name: bad})


@pytest.mark.parametrize("name", ["coulomb_friction", "viscous_friction", "breakaway_force"])
def test_a_rung_refuses_negative_friction(name):
    with pytest.raises(ValueError):
        _from_generic(StribeckConveyor, **{name: -0.1})


# --- M0.ideal: closed forms -------------------------------------------------------------------------------------------


@pytest.mark.parametrize("motor_angle_rad", [0.0, 1.0, -7.5, 1234.5])
def test_m0_belt_travel_is_motor_angle_times_drum_radius_over_ratio(motor_angle_rad):
    conveyor = IdealConveyor(drum_radius=0.04, gear_ratio=16.0, moving_mass=8.0)
    assert belt_position(conveyor, motor_angle_rad) == pytest.approx(motor_angle_rad * 0.04 / 16.0, rel=1e-12,
                                                                     abs=1e-15)


def test_m0_drive_force_is_the_motor_torque_through_ratio_and_drum():
    # WHY: power balance of the M0 kinematics (F·ẋ = τ·θ̇ with ẋ = θ̇·r/N) gives F = N·τ/r, as M4.stretch writes it.
    conveyor = IdealConveyor(drum_radius=0.05, gear_ratio=20.0, moving_mass=10.0)
    assert drive_force(conveyor, 0.5) == pytest.approx(20.0 * 0.5 / 0.05, rel=1e-12)
    assert drive_force(conveyor, -0.25) == pytest.approx(-100.0, rel=1e-12)


def test_m0_has_no_friction_at_any_speed():
    for velocity in (-3.0, -1e-6, 0.0, 1e-6, 2.0):
        assert friction_force(M0, velocity) == 0.0


@pytest.mark.parametrize("load_mass_kg", [0.0, 2.5])
def test_m0_is_semi_implicit_euler_on_moving_mass_plus_load_exactly(load_mass_kg):
    conveyor = IdealConveyor(drum_radius=0.05, gear_ratio=20.0, moving_mass=10.0)
    force, state = 7.0, BeltState()
    acceleration = force / (10.0 + load_mass_kg)
    for n in range(1, 201):
        previous = state
        state = step_conveyor(conveyor, state, force, DT_S, load_mass_kg=load_mass_kg)
        assert previous == BeltState() or previous.velocity_m_s == pytest.approx((n - 1) * acceleration * DT_S)
        assert state.velocity_m_s == pytest.approx(n * acceleration * DT_S, rel=1e-12)
        assert state.position_m == pytest.approx(acceleration * DT_S * DT_S * n * (n + 1) / 2, rel=1e-12)


def test_belt_state_is_frozen_and_starts_at_rest_at_zero():
    state = BeltState()
    assert (state.position_m, state.velocity_m_s) == (0.0, 0.0)
    with pytest.raises(dataclasses.FrozenInstanceError):
        state.position_m = 1.0  # type: ignore[misc]


def test_simulate_is_step_conveyor_in_a_loop_and_records_the_motor_angle():
    rng = np.random.default_rng(5)
    forces = rng.uniform(-80.0, 80.0, size=400)
    start = BeltState(position_m=0.3, velocity_m_s=-0.1)
    record = simulate(M3, forces, DT_S, start=start, load_mass_kg=1.5)
    assert isinstance(record, ConveyorRecord) and record.dt_s == DT_S
    assert len(record.drive_force_n) == 400
    assert len(record.belt_position_m) == len(record.belt_velocity_m_s) == len(record.motor_angle_rad) == 401
    np.testing.assert_array_equal(record.drive_force_n, forces)
    state = start
    for k, force in enumerate(forces):
        assert record.belt_position_m[k] == state.position_m and record.belt_velocity_m_s[k] == state.velocity_m_s
        state = step_conveyor(M3, state, float(force), DT_S, load_mass_kg=1.5)
    assert record.belt_position_m[-1] == state.position_m and record.belt_velocity_m_s[-1] == state.velocity_m_s
    # The motor angle is the M0 kinematics inverted: belt_position(motor angle) gives back the belt position.
    for angle, position in zip(record.motor_angle_rad, record.belt_position_m):
        assert belt_position(M3, float(angle)) == pytest.approx(float(position), rel=1e-12, abs=1e-15)


# --- M2.coulomb_viscous: closed forms ---------------------------------------------------------------------------------


@pytest.mark.parametrize("velocity", [-2.0, -0.01, 0.0, 0.003, 1.5])
def test_m2_friction_is_coulomb_sign_plus_viscous(velocity):
    conveyor = CoulombViscousConveyor(drum_radius=0.05, gear_ratio=20.0, moving_mass=10.0, coulomb_friction=20.0,
                                      viscous_friction=10.0)
    expected = 20.0 * ((velocity > 0) - (velocity < 0)) + 10.0 * velocity
    assert friction_force(conveyor, velocity) == pytest.approx(expected, rel=1e-12, abs=1e-15)


def test_m2_holds_at_rest_inside_coulomb_and_moves_beyond_it():
    held = simulate(M2, np.full(500, 0.95 * M2.coulomb_friction), DT_S)
    assert np.all(held.belt_velocity_m_s == 0.0) and np.all(held.belt_position_m == 0.0)
    pushed = simulate(M2, np.full(500, -1.05 * M2.coulomb_friction), DT_S)
    assert pushed.belt_velocity_m_s[-1] < 0.0 and pushed.belt_position_m[-1] < 0.0


def test_m2_friction_alone_stops_a_moving_belt_and_never_reverses_it():
    record = simulate(M2, np.zeros(20000), DT_S, start=BeltState(velocity_m_s=0.4))
    velocities = record.belt_velocity_m_s
    assert np.all(velocities >= 0.0)
    assert np.all(np.diff(velocities) <= 0.0)
    assert velocities[-1] == 0.0  # stopped exactly, not crawling or oscillating about zero
    stopped = int(np.argmax(velocities == 0.0))
    assert np.all(record.belt_position_m[stopped:] == record.belt_position_m[stopped])


def test_m2_terminal_speed_under_a_constant_force_is_force_less_coulomb_over_viscous():
    force = M2.coulomb_friction + 3.0
    record = simulate(M2, np.full(40000, force), DT_S)  # 20 s, many times the m/b = 1 s time constant
    assert record.belt_velocity_m_s[-1] == pytest.approx(3.0 / M2.viscous_friction, rel=1e-6)


# --- M3.stribeck: closed forms ----------------------------------------------------------------------------------------


def test_m3_friction_by_hand_at_its_landmarks():
    conveyor = StribeckConveyor(drum_radius=0.05, gear_ratio=20.0, moving_mass=10.0, coulomb_friction=20.0,
                                viscous_friction=10.0, breakaway_force=30.0, stribeck_velocity=0.01)
    # just off rest: the breakaway level (the exp term is ~1)
    assert friction_force(conveyor, 1e-9) == pytest.approx(30.0, rel=1e-9)
    # at the Stribeck velocity: the drop has fallen to 1/e
    assert friction_force(conveyor, 0.01) == pytest.approx(20.0 + 10.0 / math.e + 10.0 * 0.01, rel=1e-12)
    # far above it: plain Coulomb + viscous
    assert friction_force(conveyor, 1.0) == pytest.approx(20.0 + 10.0, rel=1e-12)
    # odd in speed, zero at rest
    for velocity in (1e-4, 0.005, 0.02, 0.3):
        assert friction_force(conveyor, -velocity) == pytest.approx(-friction_force(conveyor, velocity), rel=1e-12)
    assert friction_force(conveyor, 0.0) == 0.0


def test_m3_holds_at_rest_up_to_breakaway_not_just_coulomb():
    between = 0.5 * (M3.coulomb_friction + M3.breakaway_force)  # above Coulomb, below breakaway
    held = simulate(M3, np.full(500, between), DT_S)
    assert np.all(held.belt_velocity_m_s == 0.0) and np.all(held.belt_position_m == 0.0)
    pushed = simulate(M3, np.full(500, 1.05 * M3.breakaway_force), DT_S)
    assert pushed.belt_velocity_m_s[-1] > 0.0


def test_m3_friction_alone_stops_a_moving_belt_and_never_reverses_it():
    record = simulate(M3, np.zeros(20000), DT_S, start=BeltState(velocity_m_s=-0.4))
    assert np.all(record.belt_velocity_m_s <= 0.0)
    assert record.belt_velocity_m_s[-1] == 0.0


# --- the fallback chain: neutral added parameters step as the base rung -----------------------------------------------


def _rich_forces(peak_n: float, seconds: float = 4.0) -> np.ndarray:
    times = np.arange(int(seconds / DT_S)) * DT_S
    return peak_n * (np.sin(2 * np.pi * 0.6 * times) + 0.5 * np.sin(2 * np.pi * 1.9 * times + 0.4))


def _assert_same_run(record, base_record):
    # WHY rel 1e-12: the neutral term is exactly zero in the equation, so the runs differ only by float operation order.
    np.testing.assert_allclose(record.belt_velocity_m_s, base_record.belt_velocity_m_s, rtol=1e-12, atol=1e-15)
    np.testing.assert_allclose(record.belt_position_m, base_record.belt_position_m, rtol=1e-12, atol=1e-15)


def test_m2_with_zero_friction_is_m0():
    neutral = CoulombViscousConveyor(drum_radius=M0.drum_radius, gear_ratio=M0.gear_ratio,
                                     moving_mass=M0.moving_mass, coulomb_friction=0.0, viscous_friction=0.0)
    forces = _rich_forces(40.0)
    for velocity in (-1.0, 0.0, 0.2):
        assert friction_force(neutral, velocity) == friction_force(M0, velocity) == 0.0
    _assert_same_run(simulate(neutral, forces, DT_S, load_mass_kg=3.0), simulate(M0, forces, DT_S, load_mass_kg=3.0))


@pytest.mark.parametrize("stribeck_velocity", [0.001, 0.01, 0.5])
def test_m3_with_breakaway_equal_to_coulomb_is_m2(stribeck_velocity):
    # WHY breakaway = coulomb is M3's neutral value: the Stribeck drop (breakaway − coulomb) is then zero at any
    # stribeck_velocity, which is why the test sweeps it.
    neutral = StribeckConveyor(**dataclasses.asdict(M2), breakaway_force=M2.coulomb_friction,
                               stribeck_velocity=stribeck_velocity)
    for velocity in (-0.5, -0.004, 0.0, 0.0007, 0.3):
        assert friction_force(neutral, velocity) == pytest.approx(friction_force(M2, velocity), rel=1e-12, abs=1e-15)
    forces = _rich_forces(3.0 * M2.coulomb_friction + 2.0 * M2.moving_mass)
    _assert_same_run(simulate(neutral, forces, DT_S), simulate(M2, forces, DT_S))


# --- hidden truth: sealed values inside the generic ranges, simulated, fitted, recovered ------------------------------


def _draw(rng: np.random.Generator, name: str, low: float, high: float) -> float:
    """A log-uniform draw in [low, high], asserted inside the generic conveyor's range for that parameter.

    WHY a sub-range of the generic range: the generic ranges span six decades (0..1e5 N of friction); a draw anywhere
    in them would mostly be a belt that never moves or never feels friction, which tests nothing.
    """
    value = float(np.exp(rng.uniform(np.log(low), np.log(high))))
    default = GENERIC.defaults[name]
    assert default.low is None or value >= default.low, name
    assert default.high is None or value <= default.high, name
    return value


def _sealed_truth(seed: int, cls):
    rng = np.random.default_rng(seed)
    values = {
        "drum_radius": _draw(rng, "drum_radius", 0.02, 0.15),
        "gear_ratio": _draw(rng, "gear_ratio", 5.0, 60.0),
        "moving_mass": _draw(rng, "moving_mass", 2.0, 50.0),
    }
    if cls in (CoulombViscousConveyor, StribeckConveyor):
        values["coulomb_friction"] = _draw(rng, "coulomb_friction", 5.0, 60.0)
        values["viscous_friction"] = _draw(rng, "viscous_friction", 2.0, 30.0)
    if cls is StribeckConveyor:
        values["breakaway_force"] = _draw(rng, "breakaway_force", 1.3 * values["coulomb_friction"],
                                          2.0 * values["coulomb_friction"])
        values["stribeck_velocity"] = _draw(rng, "stribeck_velocity", 0.01, 0.05)
    return cls(**values)


def _excite(truth) -> ConveyorRecord:
    """Ten seconds of a two-tone force that beats the static level and reverses the belt about ten times, so every
    term (inertia, both friction levels, the low-speed Stribeck window) is seen."""
    static = max(getattr(truth, "breakaway_force", 0.0), getattr(truth, "coulomb_friction", 0.0))
    return simulate(truth, _rich_forces(1.5 * static + 1.5 * truth.moving_mass, seconds=10.0), DT_S)


def _assert_recovered(fitted, truth, tolerances: dict[str, float]):
    assert type(fitted) is type(truth)
    for name, rel in tolerances.items():
        assert getattr(fitted, name) == pytest.approx(getattr(truth, name), rel=rel), name


@pytest.mark.parametrize("seed", SEEDS)
def test_fit_ideal_recovers_the_sealed_ratio_and_mass(seed):
    truth = _sealed_truth(seed, IdealConveyor)
    record = _excite(truth)
    assert np.ptp(record.belt_velocity_m_s) > 0.05  # the run moved the belt
    # WHY drum_radius is given: belt travel = θ·r/N and force = N·τ/r see only r/N, so the drum is measured (calipers)
    # and the ratio is what the record identifies.
    fitted = fit_ideal(record, drum_radius=truth.drum_radius)
    assert fitted.drum_radius == truth.drum_radius
    # WHY 0.1 %: the record is noise-free and M0 is linear in 1/mass, so any consistent estimator lands on round-off.
    _assert_recovered(fitted, truth, {"gear_ratio": 1e-3, "moving_mass": 1e-3})


@pytest.mark.parametrize("seed", SEEDS)
def test_fit_coulomb_viscous_recovers_the_sealed_friction(seed):
    truth = _sealed_truth(seed, CoulombViscousConveyor)
    record = _excite(truth)
    assert np.count_nonzero(np.diff(np.sign(record.belt_velocity_m_s[record.belt_velocity_m_s != 0.0]))) >= 10
    fitted = fit_coulomb_viscous(record, drum_radius=truth.drum_radius)
    # WHY 1 %: noise-free and linear in (mass, Coulomb, viscous) once stuck steps are set aside; 1 % leaves room for an
    # estimator that also drops the steps where friction stopped the belt.
    _assert_recovered(fitted, truth, {"gear_ratio": 1e-3, "moving_mass": 0.01, "coulomb_friction": 0.01,
                                      "viscous_friction": 0.01})


@pytest.mark.parametrize("seed", SEEDS)
def test_fit_stribeck_recovers_the_sealed_breakaway_and_stribeck_velocity(seed):
    truth = _sealed_truth(seed, StribeckConveyor)
    record = _excite(truth)
    low_speed = np.abs(record.belt_velocity_m_s)
    assert np.count_nonzero((low_speed > 0.0) & (low_speed < truth.stribeck_velocity)) >= 50  # the window was seen
    fitted = fit_stribeck(record, drum_radius=truth.drum_radius)
    # WHY 2 % on the linear terms, 5 % on breakaway and 10 % on stribeck_velocity: the Stribeck pair is seen only in
    # the brief low-speed windows around each reversal and enters nonlinearly (a grid or iterative fit).
    _assert_recovered(fitted, truth, {"gear_ratio": 1e-3, "moving_mass": 0.02, "coulomb_friction": 0.02,
                                      "viscous_friction": 0.02, "breakaway_force": 0.05, "stribeck_velocity": 0.10})


@pytest.mark.parametrize("seed", SEEDS)
def test_a_fitted_model_reproduces_its_own_record(seed):
    truth = _sealed_truth(seed, CoulombViscousConveyor)
    record = _excite(truth)
    replay = simulate(fit_coulomb_viscous(record, drum_radius=truth.drum_radius), record.drive_force_n, DT_S)
    # WHY 2 % of the run's speed span: recovered within 1 % per term, the replay drifts by at most a few percent.
    span = float(np.ptp(record.belt_velocity_m_s))
    assert np.max(np.abs(replay.belt_velocity_m_s - record.belt_velocity_m_s)) < 0.02 * span


def test_a_fit_refuses_a_record_that_never_moved():
    still = simulate(M2, np.zeros(1000), DT_S)
    with pytest.raises(ValueError):
        fit_coulomb_viscous(still, drum_radius=M2.drum_radius)
