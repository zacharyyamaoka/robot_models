"""Fit the integrated servo's rungs to a torque -> motion log: hidden-truth recovery (PEP 0009 gate 1).

A log is the torque the drive applied over each step and the joint's position and velocity before and after it, at the
OUTPUT. ``simulate`` writes such a log by stepping a rung through ``joint_models.step_servo_joint`` (no gravity), and
every fit inverts that same step, so the fit and the forward model share one physics::

    import numpy as np
    from robot_models import IntegratedServo
    from robot_models.actuators.servo.fit import fit_coulomb_viscous, replay_velocity_error, simulate

    truth = IntegratedServo.m2.coulomb_viscous(output_inertia=0.01, gear_ratio=10.0, coulomb_friction=0.2,
                                               viscous_friction=0.02)
    times = np.arange(20000) * 0.0005
    log = simulate(truth, 0.8 * np.sin(2 * np.pi * 0.7 * times) + 0.5 * np.sin(2 * np.pi * 2.3 * times), 0.0005)
    fitted = fit_coulomb_viscous(log, gear_ratio=10.0)
    print(fitted.values())                   # output_inertia 0.01, coulomb_friction 0.2, viscous_friction 0.02
    print(replay_velocity_error(fitted, log))  # ~0 rad/s

What one step says (semi-implicit Euler, ``joint_models``), with ``acceleration = (v_after - v_before) / dt``:

- sliding (moving before and after, same sign): ``output_inertia * acceleration = torque - friction(v_before)``
- breakaway (at rest before, moving after): ``output_inertia * acceleration = torque - sign(torque) * static_level``
- every other step (held at rest, or stopped by friction at a reversal) carries a clipped velocity and says nothing
  linear about the parameters, so it is left out.

Both kinds of row are linear in the parameters for M0, M1 and M2, so those fits are one least-squares solve. Stribeck is
linear once ``stribeck_velocity`` and ``stribeck_exponent`` are fixed, so it is a search over that pair around a linear
solve.

WHY gear_ratio is given, never fitted: the log sees only the output, and the ratio only maps rotor to output; it is read
off the part, the way a conveyor's drum radius is measured.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from robot_models import IntegratedServo
from robot_models.actuators.servo.joint_models import joint_model_of, step_servo_joint
from robot_models.model_family import Model

STRIBECK_EXPONENT = 2.0
"""The rung's own Stribeck shape exponent when ``stribeck_exponent`` is absent. ``fit_stribeck`` fits the exponent
within ``STRIBECK_EXPONENT_RANGE`` rather than assuming this value."""

STRIBECK_EXPONENT_RANGE = (0.5, 3.0)
"""The exponents ``fit_stribeck`` searches: the generic integrated servo's typical range for ``stribeck_exponent``."""

_GOLDEN = (math.sqrt(5.0) - 1.0) / 2.0


@dataclass(frozen=True)
class ServoLog:
    """A torque -> motion record at the output: ``torque_nm[k]`` was held over step ``k``, which took the joint from
    ``position_rad[k], velocity_rad_s[k]`` to ``position_rad[k + 1], velocity_rad_s[k + 1]``."""

    dt_s: float
    torque_nm: np.ndarray
    position_rad: np.ndarray
    velocity_rad_s: np.ndarray


def simulate(model: Model, torque_nm: Sequence[float] | np.ndarray, dt_s: float, *, position_rad: float = 0.0,
             velocity_rad_s: float = 0.0) -> ServoLog:
    """The log of ``model`` (an ``IntegratedServo`` rung instance) driven by ``torque_nm``, one value per step of
    ``dt_s``, from the given start, with no gravity: each logged state is ``ServoJointModel.step``'s, exactly."""

    joint_model = joint_model_of(model, position_rad=position_rad, velocity_rad_s=velocity_rad_s)
    joint, motion, friction_state = joint_model.joint, joint_model.motion, {}
    torque = np.array(torque_nm, dtype=float)
    positions = np.empty(len(torque) + 1)
    velocities = np.empty(len(torque) + 1)
    positions[0], velocities[0] = motion.position_rad, motion.velocity_rad_s
    for step, applied in enumerate(torque):
        motion, friction_state = step_servo_joint(joint, motion, float(applied), dt_s, friction_state)
        positions[step + 1], velocities[step + 1] = motion.position_rad, motion.velocity_rad_s
    return ServoLog(float(dt_s), torque, positions, velocities)


def replay_velocity_error(model: Model, log: ServoLog) -> float:
    """RMS [rad/s] of the velocity ``model`` replays from the log's torque and start state, less the logged velocity."""

    replay = simulate(model, log.torque_nm, log.dt_s, position_rad=float(log.position_rad[0]),
                      velocity_rad_s=float(log.velocity_rad_s[0]))
    return float(np.sqrt(np.mean((replay.velocity_rad_s - log.velocity_rad_s) ** 2)))


# --- the rows a step gives ----------------------------------------------------------------------------------------


@dataclass(frozen=True)
class _Rows:
    """The log's informative steps: sliding ones (velocity, acceleration, torque) and breakaway ones."""

    sliding_velocity: np.ndarray
    sliding_acceleration: np.ndarray
    sliding_torque: np.ndarray
    breakaway_acceleration: np.ndarray
    breakaway_torque: np.ndarray


def _rows(log: ServoLog, *, minimum_sliding: int = 3) -> _Rows:
    before, after = log.velocity_rad_s[:-1], log.velocity_rad_s[1:]
    acceleration = (after - before) / log.dt_s
    # WHY same sign before and after: a step friction stopped at zero, or that crossed zero, was clipped by the joint
    # (joint_models: friction alone never reverses it), so its acceleration is not tau - friction.
    sliding = (before != 0.0) & (after != 0.0) & (np.sign(before) == np.sign(after))
    breakaway = (before == 0.0) & (after != 0.0)
    if np.count_nonzero(sliding) < minimum_sliding:
        raise ValueError(f"the joint barely moved: {np.count_nonzero(sliding)} sliding steps, need {minimum_sliding}")
    return _Rows(before[sliding], acceleration[sliding], log.torque_nm[sliding], acceleration[breakaway],
                 log.torque_nm[breakaway])


def _least_squares(design: np.ndarray, target: np.ndarray) -> tuple[np.ndarray, float]:
    """The solution and its squared residual; columns are scaled first since inertia and friction differ by decades."""

    scale = np.linalg.norm(design, axis=0)
    scale[scale == 0.0] = 1.0
    solution, *_ = np.linalg.lstsq(design / scale, target, rcond=None)
    solution = solution / scale
    residual = target - design @ solution
    return solution, float(residual @ residual)


def _nonnegative_friction(design: np.ndarray, target: np.ndarray, friction_columns: Sequence[int]) -> np.ndarray:
    """Least squares with the friction columns held >= 0 (a small active set: a negative one is fixed at 0 and the rest
    re-solved). WHY: friction cannot push the joint along; on frictionless data an unconstrained solve returns round-off
    of either sign, and a negative Coulomb level is not a part."""

    free = list(range(design.shape[1]))
    while True:
        solution = np.zeros(design.shape[1])
        solution[free], _ = _least_squares(design[:, free], target)
        negative = [column for column in friction_columns if column in free and solution[column] < 0.0]
        if not negative:
            return solution
        free.remove(min(negative, key=lambda column: solution[column]))


def _coulomb_viscous_terms(log: ServoLog) -> tuple[float, float, float]:
    """(output_inertia, coulomb_friction, viscous_friction) from the sliding and breakaway steps."""

    rows = _rows(log)
    # columns: output_inertia, coulomb_friction, viscous_friction
    sliding = np.column_stack([rows.sliding_acceleration, np.sign(rows.sliding_velocity), rows.sliding_velocity])
    breakaway = np.column_stack([rows.breakaway_acceleration, np.sign(rows.breakaway_torque),
                                 np.zeros(len(rows.breakaway_torque))])
    inertia, coulomb, viscous = _nonnegative_friction(np.vstack([sliding, breakaway]),
                                                      np.concatenate([rows.sliding_torque, rows.breakaway_torque]),
                                                      friction_columns=(1, 2))
    return float(inertia), float(coulomb), float(viscous)


# --- the fits -----------------------------------------------------------------------------------------------------


def fit_ideal(log: ServoLog, *, gear_ratio: float) -> Model:
    """M0.ideal: ``output_inertia`` from ``torque = output_inertia * acceleration`` on every step that moved freely."""

    rows = _rows(log)
    design = np.concatenate([rows.sliding_acceleration, rows.breakaway_acceleration])[:, None]
    (inertia,), _ = _least_squares(design, np.concatenate([rows.sliding_torque, rows.breakaway_torque]))
    return IntegratedServo.m0.ideal(output_inertia=float(inertia), gear_ratio=gear_ratio)


def fit_datasheet(log: ServoLog, *, gear_ratio: float) -> Model:
    """M1.datasheet's motion terms (output_inertia, coulomb_friction, viscous_friction): on the joint M1 steps as M2
    does, so this checks a datasheet's stated values against motion."""

    inertia, coulomb, viscous = _coulomb_viscous_terms(log)
    return IntegratedServo.m1.datasheet(output_inertia=inertia, gear_ratio=gear_ratio, coulomb_friction=coulomb,
                                        viscous_friction=viscous)


def fit_coulomb_viscous(log: ServoLog, *, gear_ratio: float) -> Model:
    """M2.coulomb_viscous; friction is held >= 0. On frictionless data a term the unconstrained solve would drive
    negative is fixed at exactly 0, while one it leaves positive keeps that solve's round-off (or the noise's share):
    "zero" there means 0 or round-off, not exactly 0 for both terms."""

    inertia, coulomb, viscous = _coulomb_viscous_terms(log)
    return IntegratedServo.m2.coulomb_viscous(output_inertia=inertia, gear_ratio=gear_ratio, coulomb_friction=coulomb,
                                              viscous_friction=viscous)


def fit_stribeck(log: ServoLog, *, gear_ratio: float) -> Model:
    """M3.stribeck, ``stribeck_exponent`` included: a search over (``stribeck_exponent``, ``stribeck_velocity``), each
    candidate scored by the linear solve for (output_inertia, coulomb_friction, breakaway - coulomb, viscous_friction).

    WHY the exponent is fitted, not fixed at 2: data from a curve with exponent 1 or 3 fitted with 2 replays within a
    fraction of a percent of the velocity spread, yet puts stribeck_velocity off by up to ~18 % and breakaway by ~5 %;
    a replay check cannot flag that, so the fit searches the exponent instead of assuming it."""

    rows = _rows(log, minimum_sliding=5)
    speeds = np.abs(rows.sliding_velocity)
    direction = np.sign(rows.sliding_velocity)
    # WHY breakaway rows carry both Coulomb and the drop: at rest the joint holds breakaway = coulomb + drop exactly.
    breakaway = np.column_stack([rows.breakaway_acceleration, np.sign(rows.breakaway_torque),
                                 np.sign(rows.breakaway_torque), np.zeros(len(rows.breakaway_torque))])
    target = np.concatenate([rows.sliding_torque, rows.breakaway_torque])

    def design(stribeck_velocity: float, stribeck_exponent: float) -> np.ndarray:
        drop_shape = np.exp(-((speeds / stribeck_velocity) ** stribeck_exponent)) * direction
        sliding = np.column_stack([rows.sliding_acceleration, direction, drop_shape, rows.sliding_velocity])
        return np.vstack([sliding, breakaway])

    # WHY a Gram-matrix score inside the search: the search scores ~900 candidates, and only the drop column
    # changes between them, so the fixed columns' products are formed once; the final values come from a full
    # least-squares solve on the chosen pair.
    sliding_fixed = np.column_stack([rows.sliding_acceleration, direction, rows.sliding_velocity])
    breakaway_fixed, breakaway_drop = breakaway[:, [0, 1, 3]], breakaway[:, 2]
    fixed = np.vstack([sliding_fixed, breakaway_fixed])
    fixed_gram, fixed_target, target_square = fixed.T @ fixed, fixed.T @ target, float(target @ target)
    breakaway_drop_fixed = breakaway_fixed.T @ breakaway_drop
    breakaway_drop_square = float(breakaway_drop @ breakaway_drop)
    breakaway_drop_target = float(breakaway_drop @ rows.breakaway_torque)
    log_speeds = np.log(np.maximum(speeds, 1e-300))

    def cost(log_velocity: float, log_exponent: float) -> float:
        drop = np.exp(-np.exp(math.exp(log_exponent) * (log_speeds - log_velocity))) * direction
        gram = np.empty((4, 4))
        gram[np.ix_([0, 1, 3], [0, 1, 3])] = fixed_gram
        cross = sliding_fixed.T @ drop + breakaway_drop_fixed
        gram[[0, 1, 3], 2] = gram[2, [0, 1, 3]] = cross
        gram[2, 2] = float(drop @ drop) + breakaway_drop_square
        right = np.empty(4)
        right[[0, 1, 3]] = fixed_target
        right[2] = float(drop @ rows.sliding_torque) + breakaway_drop_target
        scale = np.sqrt(np.diag(gram))
        scale[scale == 0.0] = 1.0
        scaled = np.linalg.lstsq(gram / np.outer(scale, scale), right / scale, rcond=None)[0] / scale
        return target_square - 2.0 * float(scaled @ right) + float(scaled @ gram @ scaled)

    # WHY a log grid then golden section: the residual is smooth but not convex in stribeck_velocity, and only speeds
    # the joint actually passed through can be told apart, so the velocity grid spans the logged sliding speeds; the
    # exponent grid spans the generic servo's typical range. A coarse grid over the pair finds the basin, then golden
    # sections refine each axis in turn (the pair is correlated, so a few rounds, each bracketing one grid step).
    velocity_grid = np.linspace(math.log(max(float(speeds.min()), 1e-9)), math.log(float(speeds.max())), 61)
    exponent_grid = np.linspace(math.log(STRIBECK_EXPONENT_RANGE[0]), math.log(STRIBECK_EXPONENT_RANGE[1]), 11)
    costs = np.array([[cost(log_velocity, log_exponent) for log_velocity in velocity_grid]
                      for log_exponent in exponent_grid])
    exponent_index, velocity_index = np.unravel_index(int(np.argmin(costs)), costs.shape)
    log_exponent, log_velocity = float(exponent_grid[exponent_index]), float(velocity_grid[velocity_index])
    velocity_step = float(velocity_grid[1] - velocity_grid[0])
    exponent_step = float(exponent_grid[1] - exponent_grid[0])
    for _ in range(4):
        log_velocity = _golden(lambda candidate: cost(candidate, log_exponent),
                               max(log_velocity - velocity_step, float(velocity_grid[0])),
                               min(log_velocity + velocity_step, float(velocity_grid[-1])))
        log_exponent = _golden(lambda candidate: cost(log_velocity, candidate),
                               max(log_exponent - exponent_step, float(exponent_grid[0])),
                               min(log_exponent + exponent_step, float(exponent_grid[-1])))
    stribeck_velocity, stribeck_exponent = math.exp(log_velocity), math.exp(log_exponent)
    (inertia, coulomb, drop, viscous), _ = _least_squares(design(stribeck_velocity, stribeck_exponent), target)
    return IntegratedServo.m3.stribeck(output_inertia=float(inertia), gear_ratio=gear_ratio,
                                       coulomb_friction=float(coulomb), viscous_friction=float(viscous),
                                       breakaway_torque=float(coulomb + drop), stribeck_velocity=stribeck_velocity,
                                       stribeck_exponent=stribeck_exponent)


def _golden(score, low: float, high: float, iterations: int = 24) -> float:
    """The argument in [low, high] that minimises a unimodal ``score``: golden section, one new score per iteration."""

    lower_probe, upper_probe = high - _GOLDEN * (high - low), low + _GOLDEN * (high - low)
    lower_cost, upper_cost = score(lower_probe), score(upper_probe)
    for _ in range(iterations):
        if lower_cost < upper_cost:
            high, upper_probe, upper_cost = upper_probe, lower_probe, lower_cost
            lower_probe = high - _GOLDEN * (high - low)
            lower_cost = score(lower_probe)
        else:
            low, lower_probe, lower_cost = lower_probe, upper_probe, upper_cost
            upper_probe = low + _GOLDEN * (high - low)
            upper_cost = score(upper_probe)
    return (low + high) / 2.0


__all__ = ["STRIBECK_EXPONENT", "STRIBECK_EXPONENT_RANGE", "ServoLog", "fit_coulomb_viscous", "fit_datasheet",
           "fit_ideal", "fit_stribeck", "replay_velocity_error", "simulate"]
