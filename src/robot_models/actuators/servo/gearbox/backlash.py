"""The gearbox's M4.drivetrain rung as code: ``q_out = q_in/gear_ratio + lash(τ, backlash) + τ/torsional_stiffness``.

One model of a joint's gear gap, run in two directions. Zach, Daily Note 2026-12-02: "we have our model for estimating
the backlash, then we have our model for estimating the true location of the joint... and then now USING that
information is about like adding that to the controller".

- **Forward** (`link_from_motor`, `estimate_step`): where the link really is, read from the motor encoder and the torque.
- **Inverse** (`twist_for`, `compensate_step`): where to aim the motor so that the link lands on the plan.
- **The same inverse over a whole plan** (`compensate_trajectory`): proposal 1's placement, kept so the planner-side
  ruler and the per-tick transmission run one function.

The model is homing's `BacklashModel` (B0 none, B1 dead zone, B2 dead zone plus a series compliance), output-referred
radians. **Twist** is motor minus link. A joint carrying positive torque has its motor ahead of its link:
``twist = +(gap/2 + compliance·τ)``; negative torque puts it behind.

WHY the face from torque, not from velocity: CNC firmware keys backlash on the commanded velocity's sign, which is
wrong for an arm joint whose gravity load rarely reverses when its motion does (Backlash Identification &
Compensation, Prior Art, 2026-10-24).

WHY a band, and the play operator inside it: near zero torque nothing presses the mesh, so the face is unknown. There
the link stays where it was until the motor pushes it from one side or the other: the textbook play operator (Tao &
Kokotović), ``link = clip(previous_link, motor − gap/2, motor + gap/2)``. So the estimate is never more than half a gap
off, which is all the motor encoder alone promises.

WHY ramped: switching faces in one tick steps the command by the whole gap. Our October sim saw in-flight error grow
1.8 → 5.3 mm with acceleration for exactly that reason, and LinuxCNC gives the correction its own profile at a fraction
of the joint's limits.

Pure functions: no thread, no clock, no hidden state. The state a tick needs is a `MeshState`, passed in and returned.
Plan: Backlash Compensation in the Trajectory Stack, Five Proposals (2026-12-02), proposal 3.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import replace

import numpy as np

from robot_msgs.trajectory import JointTrajectory

from robot_models.homing.types import BacklashModel

from .mesh_state import MeshState


def twist_for(model: BacklashModel, torque_nm: float, *, band_nm: float, held_twist_rad: float = 0.0) -> float:
    """Motor minus link for a joint carrying ``torque_nm``: the twist the motor must be aimed at.

    - B0: always 0.
    - ``|torque_nm| > band_nm``: the mesh is pressed. Returns ``sign(τ)·(gap/2 + compliance·|τ|)``.
    - Inside the band: hold the face last pressed. Returns ``±gap/2`` with the sign of ``held_twist_rad``, or 0 when
      ``held_twist_rad`` is 0 (no face pressed yet).
    """
    if model.kind == "B0":
        return 0.0
    half_gap_rad = model.gap_rad / 2
    if abs(torque_nm) > band_nm:
        return math.copysign(half_gap_rad + model.compliance_rad_per_nm * abs(torque_nm), torque_nm)
    return math.copysign(half_gap_rad, held_twist_rad) if held_twist_rad != 0.0 else 0.0


def link_from_motor(
    model: BacklashModel,
    motor_rad: float,
    torque_nm: float,
    *,
    band_nm: float,
    previous_link_rad: float | None = None,
) -> float:
    """Where the link is, read from the motor encoder ``motor_rad`` and the transmitted torque ``torque_nm``.

    - B0: ``motor_rad``.
    - ``|torque_nm| > band_nm``: ``motor_rad − sign(τ)·(gap/2 + compliance·|τ|)``.
    - Inside the band, the play operator: ``clip(previous_link_rad, motor_rad − gap/2, motor_rad + gap/2)``, with
      ``previous_link_rad = motor_rad`` (the gap's centre) when it is None.
    """
    if model.kind == "B0":
        return motor_rad
    if abs(torque_nm) > band_nm:
        return motor_rad - math.copysign(model.gap_rad / 2 + model.compliance_rad_per_nm * abs(torque_nm), torque_nm)
    half_gap_rad = model.gap_rad / 2
    held_rad = motor_rad if previous_link_rad is None else previous_link_rad
    return min(max(held_rad, motor_rad - half_gap_rad), motor_rad + half_gap_rad)


def estimate_step(
    model: BacklashModel,
    state: MeshState,
    *,
    motor_rad: float,
    torque_nm: float,
    band_nm: float,
) -> tuple[MeshState, float]:
    """One tick of the forward model: ``link_from_motor`` with the previous estimate taken from ``state``.

    Returns the new state (``estimated_link_rad`` updated, ``commanded_twist_rad`` unchanged) and the link estimate.
    """
    link_rad = link_from_motor(
        model, motor_rad, torque_nm, band_nm=band_nm, previous_link_rad=state.estimated_link_rad
    )
    return replace(state, estimated_link_rad=link_rad), link_rad


def compensate_step(
    model: BacklashModel,
    state: MeshState,
    *,
    link_target_rad: float,
    torque_nm: float,
    band_nm: float,
    max_twist_speed_rad_s: float,
    dt_s: float,
) -> tuple[MeshState, float]:
    """One tick of the inverse: the motor command that lands the link on ``link_target_rad``.

    The target twist is ``twist_for(model, torque_nm, band_nm=band_nm, held_twist_rad=state.commanded_twist_rad)``.
    The commanded twist moves toward it by at most ``max_twist_speed_rad_s · dt_s``.
    Returns the new state (``commanded_twist_rad`` updated, ``estimated_link_rad`` unchanged) and the motor command
    ``link_target_rad + commanded_twist_rad``.
    """
    target_twist_rad = twist_for(model, torque_nm, band_nm=band_nm, held_twist_rad=state.commanded_twist_rad)
    max_step_rad = max_twist_speed_rad_s * dt_s
    # WHY a ramp: one tick across the whole gap steps the command (see the module docstring).
    step_rad = min(max(target_twist_rad - state.commanded_twist_rad, -max_step_rad), max_step_rad)
    twist_rad = state.commanded_twist_rad + step_rad
    return replace(state, commanded_twist_rad=twist_rad), link_target_rad + twist_rad


def compensate_trajectory(
    trajectory: JointTrajectory,
    models: Mapping[str, BacklashModel],
    *,
    band_nm: float | Mapping[str, float],
    max_twist_speed_rad_s: float | Mapping[str, float],
    start: Mapping[str, MeshState] | None = None,
) -> tuple[JointTrajectory, dict[str, MeshState]]:
    """Proposal 1's placement of the same inverse: `compensate_step` run over every sample of a planned trajectory.

    - The planned torque comes from ``trajectory.effort``. Raises ValueError when it is None.
    - ``dt_s`` is the time since the previous sample, and 0 at the first.
    - Only ``positions`` change, and only for joints named in ``models``; times, names and every other column are the
      plan's.
    - ``start`` gives each joint's state at the first sample (default `MeshState()`).
    - Returns the compensated trajectory and each modelled joint's state after the last sample, so the next trajectory
      starts where this one ended.

    ``band_nm`` and ``max_twist_speed_rad_s`` are one value for every joint or a value per joint name.
    """
    if trajectory.effort is None:
        raise ValueError("compensating a trajectory needs the planned torque: trajectory.effort is None")
    names = tuple(trajectory.joint_names)
    positions = np.array(trajectory.positions, dtype=float)
    end: dict[str, MeshState] = {}
    for name, model in models.items():
        if name not in names:
            continue
        column = names.index(name)
        band = band_nm[name] if isinstance(band_nm, Mapping) else band_nm
        speed = max_twist_speed_rad_s[name] if isinstance(max_twist_speed_rad_s, Mapping) else max_twist_speed_rad_s
        state = MeshState() if start is None or name not in start else start[name]
        for sample in range(len(trajectory.t)):
            dt_s = 0.0 if sample == 0 else float(trajectory.t[sample] - trajectory.t[sample - 1])
            state, positions[sample, column] = compensate_step(
                model,
                state,
                link_target_rad=float(trajectory.positions[sample, column]),
                torque_nm=float(trajectory.effort[sample, column]),
                band_nm=band,
                max_twist_speed_rad_s=speed,
                dt_s=dt_s,
            )
        end[name] = state
    return trajectory.replace(positions=positions), end
