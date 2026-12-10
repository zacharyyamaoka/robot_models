"""The conveyor ladder's rungs M0.ideal, M2.coulomb_viscous and M3.stribeck as runnable reference code.

The spec is ``ladder.py`` in this folder (PEP 0004 §5.12):

    M0.ideal           x = θ_motor·drum_radius/gear_ratio;  (moving_mass + load)·ẍ = F
    M2.coulomb_viscous F_f = coulomb_friction·sign(ẋ) + viscous_friction·ẋ
    M3.stribeck        F_f = (coulomb_friction + (breakaway_force − coulomb_friction)·exp(−(|ẋ|/stribeck_velocity)²))
                             ·sign(ẋ) + viscous_friction·ẋ

Each rung is a frozen parameters dataclass (field names = the ladder's canonical names, SI units); the pure functions
apply it, and a ``fit_*`` per rung recovers its parameters from a ``ConveyorRecord``. The integrator is the servo
family's (``actuators/servo/joint_models.step_servo_joint``, PEP 0008), so a conveyor twin and a servo twin agree.

Example: 0.1 m of belt travel to a motor angle and back (20 rad at the motor), the drive force of a motor torque,
and the M2 friction:

>>> from robot_models.conveyors.conveyor.models import (
...     CoulombViscousConveyor, IdealConveyor, belt_position, drive_force, friction_force, motor_angle)
>>> conveyor = IdealConveyor(drum_radius=0.05, gear_ratio=10.0, moving_mass=20.0)
>>> round(motor_angle(conveyor, 0.1), 9)
20.0
>>> round(belt_position(conveyor, motor_angle(conveyor, 0.1)), 9)
0.1
>>> round(drive_force(conveyor, 0.5), 9)
100.0
>>> lossy = CoulombViscousConveyor(drum_radius=0.05, gear_ratio=10.0, moving_mass=20.0,
...                                coulomb_friction=5.0, viscous_friction=2.0)
>>> round(friction_force(lossy, 0.5), 9), friction_force(lossy, 0.0)
(6.0, 0.0)

Runtime dependencies: numpy + stdlib only.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import ClassVar, Union

import numpy as np

__all__ = [
    "BeltState",
    "ConveyorRecord",
    "CoulombViscousConveyor",
    "IdealConveyor",
    "StribeckConveyor",
    "belt_position",
    "drive_force",
    "fit_coulomb_viscous",
    "fit_ideal",
    "fit_stribeck",
    "friction_force",
    "motor_angle",
    "simulate",
    "static_friction_level",
    "step_conveyor",
]


# --- the rungs' parameters --------------------------------------------------------------------------------------------


def _require_positive(conveyor, *names: str) -> None:
    for name in names:
        value = getattr(conveyor, name)
        # WHY `not value > 0`: also refuses NaN, which every ordered comparison answers False.
        if not float(value) > 0.0:
            raise ValueError(f"{type(conveyor).__name__}.{name} must be > 0, got {value!r}")


def _require_non_negative(conveyor, *names: str) -> None:
    for name in names:
        value = getattr(conveyor, name)
        if not float(value) >= 0.0:
            raise ValueError(f"{type(conveyor).__name__}.{name} must be >= 0, got {value!r}")


def _check_optional_sizes(conveyor) -> None:
    for name in ("belt_length", "belt_width", "max_belt_speed"):
        value = getattr(conveyor, name)
        if value is not None and not float(value) > 0.0:
            raise ValueError(f"{type(conveyor).__name__}.{name} must be > 0 when stated, got {value!r}")


@dataclass(frozen=True)
class IdealConveyor:
    """M0.ideal: the drum turns motor rotation into belt travel; one rigid mass moves under the drive force.

    ``belt_length``, ``belt_width`` and ``max_belt_speed`` are the rung's optional parameters (PEP 0006): no equation
    reads them, but a generic conveyor is set by them."""

    rung: ClassVar[str] = "M0.ideal"

    drum_radius: float
    gear_ratio: float
    moving_mass: float
    belt_length: float | None = None
    belt_width: float | None = None
    max_belt_speed: float | None = None

    def __post_init__(self) -> None:
        _require_positive(self, "drum_radius", "gear_ratio", "moving_mass")
        _check_optional_sizes(self)


@dataclass(frozen=True)
class CoulombViscousConveyor:
    """M2.coulomb_viscous: M0.ideal plus Coulomb and viscous friction on the belt."""

    rung: ClassVar[str] = "M2.coulomb_viscous"

    drum_radius: float
    gear_ratio: float
    moving_mass: float
    coulomb_friction: float
    viscous_friction: float
    belt_length: float | None = None
    belt_width: float | None = None
    max_belt_speed: float | None = None

    def __post_init__(self) -> None:
        _require_positive(self, "drum_radius", "gear_ratio", "moving_mass")
        _require_non_negative(self, "coulomb_friction", "viscous_friction")
        _check_optional_sizes(self)


@dataclass(frozen=True)
class StribeckConveyor:
    """M3.stribeck: M2.coulomb_viscous plus static friction that falls to Coulomb over ``stribeck_velocity``.

    ``breakaway_force`` below ``coulomb_friction`` is allowed (a negative Stribeck drop): the ladder does not forbid
    it, and a fit near the M2 fallback can land a hair either side."""

    rung: ClassVar[str] = "M3.stribeck"

    drum_radius: float
    gear_ratio: float
    moving_mass: float
    coulomb_friction: float
    viscous_friction: float
    breakaway_force: float
    stribeck_velocity: float
    belt_length: float | None = None
    belt_width: float | None = None
    max_belt_speed: float | None = None

    def __post_init__(self) -> None:
        _require_positive(self, "drum_radius", "gear_ratio", "moving_mass", "stribeck_velocity")
        _require_non_negative(self, "coulomb_friction", "viscous_friction", "breakaway_force")
        _check_optional_sizes(self)


Conveyor = Union[IdealConveyor, CoulombViscousConveyor, StribeckConveyor]


@dataclass(frozen=True)
class BeltState:
    """Where the belt is and how fast it moves; the default is at rest at zero."""

    position_m: float = 0.0
    velocity_m_s: float = 0.0


@dataclass(frozen=True, eq=False)
class ConveyorRecord:
    """A run: ``drive_force_n[k]`` acts from sample k to k+1; the state arrays carry the start state at index 0.

    WHY eq=False: the fields are numpy arrays, whose ``==`` is elementwise and cannot answer one bool."""

    dt_s: float
    drive_force_n: np.ndarray
    belt_position_m: np.ndarray
    belt_velocity_m_s: np.ndarray
    motor_angle_rad: np.ndarray


# --- the rungs' equations ---------------------------------------------------------------------------------------------


def belt_position(conveyor: Conveyor, motor_angle_rad: float) -> float:
    """M0.ideal kinematics: belt travel x = θ_motor·drum_radius/gear_ratio."""
    return float(motor_angle_rad) * conveyor.drum_radius / conveyor.gear_ratio


def motor_angle(conveyor: Conveyor, belt_position_m: float) -> float:
    """M0.ideal kinematics inverted: θ_motor = x·gear_ratio/drum_radius."""
    return float(belt_position_m) * conveyor.gear_ratio / conveyor.drum_radius


def drive_force(conveyor: Conveyor, motor_torque_nm: float) -> float:
    """M0.ideal: the force the motor puts on the belt, F = gear_ratio·τ/drum_radius.

    WHY: power balance of the kinematics (F·ẋ = τ·θ̇ with ẋ = θ̇·r/N), the drive term M4.stretch writes."""
    return conveyor.gear_ratio * float(motor_torque_nm) / conveyor.drum_radius


def _sign(value: float) -> float:
    return float((value > 0.0) - (value < 0.0))


def friction_force(conveyor: Conveyor, belt_velocity_m_s: float) -> float:
    """The friction force on the belt at ``belt_velocity_m_s`` (signed with the velocity; 0.0 at rest).

    M0.ideal: none. M2.coulomb_viscous: Fc·sign(v) + b·v. M3.stribeck: (Fc + (Fs − Fc)·exp(−(|v|/vs)²))·sign(v) + b·v.
    """
    velocity = float(belt_velocity_m_s)
    if isinstance(conveyor, IdealConveyor):
        return 0.0
    if isinstance(conveyor, CoulombViscousConveyor):
        return conveyor.coulomb_friction * _sign(velocity) + conveyor.viscous_friction * velocity
    if isinstance(conveyor, StribeckConveyor):
        drop = conveyor.breakaway_force - conveyor.coulomb_friction
        level = conveyor.coulomb_friction + drop * math.exp(-(abs(velocity) / conveyor.stribeck_velocity) ** 2)
        return level * _sign(velocity) + conveyor.viscous_friction * velocity
    raise TypeError(f"not a conveyor rung: {type(conveyor).__name__}")


def static_friction_level(conveyor: Conveyor) -> float:
    """The force a belt at rest holds against: 0 for M0.ideal, coulomb_friction for M2, breakaway_force for M3
    (the M3 friction's limit as v -> 0+)."""
    if isinstance(conveyor, IdealConveyor):
        return 0.0
    if isinstance(conveyor, CoulombViscousConveyor):
        return conveyor.coulomb_friction
    if isinstance(conveyor, StribeckConveyor):
        return conveyor.breakaway_force
    raise TypeError(f"not a conveyor rung: {type(conveyor).__name__}")


def step_conveyor(conveyor: Conveyor, state: BeltState, drive_force_n: float, dt_s: float, *,
                  load_mass_kg: float = 0.0) -> BeltState:
    """The belt ``dt_s`` later under a constant ``drive_force_n`` (M0.ideal's (moving_mass + load)·ẍ = F − F_f).

    WHY this integrator: it is ``step_servo_joint``'s (PEP 0008), so conveyor and servo twins agree. Semi-implicit
    Euler: velocity first with the friction at the current velocity, then position with the new velocity. A belt at
    rest stays put while |F| is inside the static level; beyond it the level opposes F. Friction alone never carries a
    moving belt across zero speed: it stops there, at exactly 0.0. Pure: returns a new state.
    """
    force = float(drive_force_n)
    position, velocity = float(state.position_m), float(state.velocity_m_s)
    mass = conveyor.moving_mass + float(load_mass_kg)
    level = static_friction_level(conveyor)
    friction = friction_force(conveyor, velocity)
    # The force on the belt besides the friction level: at rest just F; moving, F less the friction's part beyond the
    # level at v -> 0+ (the viscous part, Stribeck's drop), as the servo's `drive`.
    drive = force - (friction - level * _sign(velocity))
    if velocity == 0.0:
        if abs(drive) <= level:
            return BeltState(position, 0.0)
        net = drive - math.copysign(level, drive)
    else:
        net = force - friction
    new_velocity = velocity + net / mass * dt_s
    # WHY: friction alone cannot reverse a belt; a velocity it would carry across zero stops there.
    if velocity != 0.0 and level > 0.0 and new_velocity * velocity < 0.0 and abs(drive) <= level:
        new_velocity = 0.0
    return BeltState(position + new_velocity * dt_s, new_velocity)


def simulate(conveyor: Conveyor, drive_force_n, dt_s: float, *, start: BeltState = BeltState(),
             load_mass_kg: float = 0.0) -> ConveyorRecord:
    """``step_conveyor`` over a force series; the motor angle is the M0.ideal kinematics inverted."""
    forces = np.asarray(drive_force_n, dtype=float).reshape(-1)
    positions = np.empty(len(forces) + 1)
    velocities = np.empty(len(forces) + 1)
    state = BeltState(float(start.position_m), float(start.velocity_m_s))
    positions[0], velocities[0] = state.position_m, state.velocity_m_s
    for index, force in enumerate(forces):
        # WHY float(): a numpy scalar would leak numpy semantics into the step (numpy bool subtraction raises).
        state = step_conveyor(conveyor, state, float(force), dt_s, load_mass_kg=load_mass_kg)
        positions[index + 1], velocities[index + 1] = state.position_m, state.velocity_m_s
    angles = positions * conveyor.gear_ratio / conveyor.drum_radius
    return ConveyorRecord(dt_s=float(dt_s), drive_force_n=forces, belt_position_m=positions,
                          belt_velocity_m_s=velocities, motor_angle_rad=angles)


# --- fits: a record -> the rung's parameters ----------------------------------------------------------------------------


def _fit_gear_ratio(record: ConveyorRecord, drum_radius: float) -> float:
    """M0.ideal kinematics: motor angle = belt position·gear_ratio/drum_radius, least squares through the origin.

    WHY drum_radius is given: travel and force see only r/N, so the drum is measured and the ratio identified."""
    positions = np.asarray(record.belt_position_m, dtype=float)
    angles = np.asarray(record.motor_angle_rad, dtype=float)
    spread = float(positions @ positions)
    if not spread > 0.0:
        raise ValueError("the belt never left zero: the gear ratio is not identifiable from this record")
    return float(drum_radius) * float(angles @ positions) / spread


def _steps(record: ConveyorRecord):
    """Per step k: drive force, velocity before, velocity after, acceleration (Δv/dt)."""
    forces = np.asarray(record.drive_force_n, dtype=float)
    velocities = np.asarray(record.belt_velocity_m_s, dtype=float)
    before, after = velocities[:-1], velocities[1:]
    return forces, before, after, (after - before) / float(record.dt_s)


def _moving_rows(before: np.ndarray, after: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Steps where the plain friction law acts (moving before and after) and breakaway steps (rest -> moving).

    WHY: a held step (rest -> rest) and a step friction stopped at exactly 0.0 carry an unknown sticking force, not
    the friction law; they are set aside rather than modelled."""
    sliding = (before != 0.0) & (after != 0.0) & (before * after > 0.0)
    breaking_away = (before == 0.0) & (after != 0.0)
    return sliding, breaking_away


def fit_ideal(record: ConveyorRecord, *, drum_radius: float) -> IdealConveyor:
    """M0.ideal from a record: gear_ratio from motor angle vs belt travel, moving_mass from F = m·ẍ (load assumed 0)."""
    gear_ratio = _fit_gear_ratio(record, drum_radius)
    forces, _, _, accelerations = _steps(record)
    excitation = float(accelerations @ accelerations)
    if not excitation > 0.0:
        raise ValueError("the belt never accelerated: moving_mass is not identifiable from this record")
    moving_mass = float(forces @ accelerations) / excitation
    return IdealConveyor(drum_radius=float(drum_radius), gear_ratio=gear_ratio, moving_mass=moving_mass)


def _solve(design: np.ndarray, target: np.ndarray) -> tuple[np.ndarray, float]:
    """Least squares, columns scaled to unit norm first (mass, newtons and N·s/m differ by decades)."""
    scale = np.linalg.norm(design, axis=0)
    scale[scale == 0.0] = 1.0
    solution, *_ = np.linalg.lstsq(design / scale, target, rcond=None)
    solution = solution / scale
    residual = target - design @ solution
    return solution, float(residual @ residual)


def fit_coulomb_viscous(record: ConveyorRecord, *, drum_radius: float) -> CoulombViscousConveyor:
    """M2.coulomb_viscous from a record: F = m·ẍ + Fc·sign(ẋ) + b·ẋ is linear in (m, Fc, b) on the sliding steps;
    a breakaway step adds F = m·ẍ + Fc·sign(F). Load assumed 0.

    Raises ValueError when the belt never moved."""
    gear_ratio = _fit_gear_ratio(record, drum_radius)
    forces, before, _after, accelerations = _steps(record)
    sliding, breaking_away = _moving_rows(before, _after)
    if np.count_nonzero(sliding) < 3:
        raise ValueError("the belt never moved enough to see friction: M2.coulomb_viscous is not identifiable")
    design = np.concatenate([
        np.column_stack([accelerations[sliding], np.sign(before[sliding]), before[sliding]]),
        np.column_stack([accelerations[breaking_away], np.sign(forces[breaking_away]),
                         np.zeros(np.count_nonzero(breaking_away))]),
    ])
    target = np.concatenate([forces[sliding], forces[breaking_away]])
    (moving_mass, coulomb, viscous), _ = _solve(design, target)
    return CoulombViscousConveyor(drum_radius=float(drum_radius), gear_ratio=gear_ratio, moving_mass=float(moving_mass),
                                  coulomb_friction=max(float(coulomb), 0.0), viscous_friction=max(float(viscous), 0.0))


def _stribeck_linear_fit(stribeck_velocity: float, rows) -> tuple[np.ndarray, float]:
    """For a fixed stribeck_velocity the M3 law is linear in (m, Fc, Fs − Fc, b)."""
    sliding_a, sliding_v, sliding_f, breakaway_a, breakaway_sign, breakaway_f = rows
    shape = np.exp(-(np.abs(sliding_v) / stribeck_velocity) ** 2) * np.sign(sliding_v)
    design = np.concatenate([
        np.column_stack([sliding_a, np.sign(sliding_v), shape, sliding_v]),
        # A breakaway step meets the level at v -> 0+, Fc + (Fs − Fc) = Fs.
        np.column_stack([breakaway_a, breakaway_sign, breakaway_sign, np.zeros_like(breakaway_a)]),
    ])
    return _solve(design, np.concatenate([sliding_f, breakaway_f]))


def fit_stribeck(record: ConveyorRecord, *, drum_radius: float) -> StribeckConveyor:
    """M3.stribeck from a record: a 1-D search over stribeck_velocity (log scale), each candidate solved linearly
    for (m, Fc, Fs − Fc, b) on the sliding and breakaway steps. Load assumed 0.

    WHY a search on one parameter: stribeck_velocity is the only term entering nonlinearly; the rest stay exact
    least squares, so the fit cannot wander in a 6-D landscape."""
    gear_ratio = _fit_gear_ratio(record, drum_radius)
    forces, before, after, accelerations = _steps(record)
    sliding, breaking_away = _moving_rows(before, after)
    if np.count_nonzero(sliding) < 5:
        raise ValueError("the belt never moved enough to see friction: M3.stribeck is not identifiable")
    rows = (accelerations[sliding], before[sliding], forces[sliding],
            accelerations[breaking_away], np.sign(forces[breaking_away]), forces[breaking_away])
    speeds = np.abs(before[sliding])

    def cost(log_velocity: float) -> float:
        return _stribeck_linear_fit(math.exp(log_velocity), rows)[1]

    # Coarse log grid over the speeds the record saw, then golden-section refinement around the best grid point.
    low, high = math.log(max(float(speeds.min()), 1e-9)), math.log(float(speeds.max()))
    grid = np.linspace(low, high, 121)
    costs = [cost(float(point)) for point in grid]
    best = int(np.argmin(costs))
    left, right = float(grid[max(best - 1, 0)]), float(grid[min(best + 1, len(grid) - 1)])
    ratio = (math.sqrt(5.0) - 1.0) / 2.0
    inner_left, inner_right = right - ratio * (right - left), left + ratio * (right - left)
    cost_left, cost_right = cost(inner_left), cost(inner_right)
    for _ in range(80):
        if cost_left < cost_right:
            right, inner_right, cost_right = inner_right, inner_left, cost_left
            inner_left = right - ratio * (right - left)
            cost_left = cost(inner_left)
        else:
            left, inner_left, cost_left = inner_left, inner_right, cost_right
            inner_right = left + ratio * (right - left)
            cost_right = cost(inner_right)
    stribeck_velocity = math.exp(0.5 * (left + right))
    (moving_mass, coulomb, drop, viscous), _ = _stribeck_linear_fit(stribeck_velocity, rows)
    return StribeckConveyor(drum_radius=float(drum_radius), gear_ratio=gear_ratio, moving_mass=float(moving_mass),
                            coulomb_friction=max(float(coulomb), 0.0), viscous_friction=max(float(viscous), 0.0),
                            breakaway_force=max(float(coulomb + drop), 0.0), stribeck_velocity=stribeck_velocity)

