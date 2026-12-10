"""Runnable reference code for the gripper's rungs M0.tcp, M1.width_map and M2.contact (spec: ``ladder.py`` here).

Each rung is a frozen parameters dataclass (field names = the ladder's canonical parameter names, SI units) plus pure
functions that apply it, and a fit that recovers its parameters from observations:

    M0.tcp         tool = flange · tcp_offset                       tool_pose, fit_tcp
    M1.width_map   width = finger_width_map(command)                finger_width, fit_width_map
    M2.contact     force = grip_force_map(command, width), one pad; pad_force, max_holding_load, holds, fit_contact
                   holds while |tangential| <= contacts·contact_friction·force

grip_force_map takes two shapes. {command: N} is width-independent: every width reads the same value. A
{(command, width): N} full rectangular grid is read bilinearly (piecewise linear on each axis, clamped outside), the
tensor product of the 1-D map, so a grid whose width rows are equal reduces to it. Physically the width axis is the
linkage's mechanical advantage changing over the stroke (PRATTICHIZZO_2016, the rung's reference); the ladder names
no width coefficient, so the width term is the map itself read on a second axis. Left out, the width is where M1 puts
the fingers, finger_width(command).

    from robot_models.end_effectors.gripper.models import ContactParameters, holds
    gripper = ContactParameters(tcp_offset=((0, 0, 0.15), (0, 0, 0)), finger_width_map={0.0: 0.085, 1.0: 0.0},
                                grip_force_map={0.0: 0.0, 1.0: 50.0}, contact_friction=0.8)
    holds(gripper, 1.0, tangential_load_n=60.0)   # True: 2 pads · 0.8 · 50 N = 80 N

    from robot_models.end_effectors.gripper.models import pad_force
    linkage = ContactParameters(tcp_offset=((0, 0, 0.15), (0, 0, 0)), finger_width_map={0.0: 0.08, 1.0: 0.0},
                                grip_force_map={(0.0, 0.0): 0.0, (0.0, 0.08): 0.0, (1.0, 0.0): 60.0, (1.0, 0.08): 40.0},
                                contact_friction=0.8)
    pad_force(linkage, 1.0, width=0.04)   # 50.0: full command, halfway between 60 N shut and 40 N at 80 mm

Each rung subclasses its base rung, so every function written for a lower rung reads a higher one unchanged (the
fallback chain: M2's tool pose and width are M1's, M1's tool pose is M0's).
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass

import numpy as np

Offset = tuple[tuple[float, float, float], tuple[float, float, float]]
"""((x, y, z) m, (roll, pitch, yaw) rad): rotation Rz(yaw)·Ry(pitch)·Rx(roll), URDF's fixed-axis convention."""


# --- pose helpers ---------------------------------------------------------------------------------------------------

def offset_matrix(offset: Offset) -> np.ndarray:
    """((x, y, z), (roll, pitch, yaw)) -> 4x4 homogeneous pose, rotation Rz(yaw)·Ry(pitch)·Rx(roll)."""
    (x, y, z), (roll, pitch, yaw) = offset
    cos_roll, sin_roll = math.cos(roll), math.sin(roll)
    cos_pitch, sin_pitch = math.cos(pitch), math.sin(pitch)
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    rotation_roll = np.array([[1.0, 0.0, 0.0], [0.0, cos_roll, -sin_roll], [0.0, sin_roll, cos_roll]])
    rotation_pitch = np.array([[cos_pitch, 0.0, sin_pitch], [0.0, 1.0, 0.0], [-sin_pitch, 0.0, cos_pitch]])
    rotation_yaw = np.array([[cos_yaw, -sin_yaw, 0.0], [sin_yaw, cos_yaw, 0.0], [0.0, 0.0, 1.0]])
    pose = np.eye(4)
    pose[:3, :3] = rotation_yaw @ rotation_pitch @ rotation_roll
    pose[:3, 3] = (x, y, z)
    return pose


def matrix_offset(pose: np.ndarray) -> Offset:
    """4x4 homogeneous pose -> ((x, y, z), (roll, pitch, yaw)), the inverse of ``offset_matrix`` away from
    pitch = ±90° (gimbal lock, where roll and yaw share one axis and only their difference is defined)."""
    rotation = pose[:3, :3]
    pitch = math.asin(max(-1.0, min(1.0, -float(rotation[2, 0]))))
    roll = math.atan2(float(rotation[2, 1]), float(rotation[2, 2]))
    yaw = math.atan2(float(rotation[1, 0]), float(rotation[0, 0]))
    position = tuple(float(value) for value in pose[:3, 3])
    return (position, (roll, pitch, yaw))  # type: ignore[return-value]


def _interpolate(knot_map: Mapping[float, float], command: float) -> float:
    """Piecewise-linear between knots sorted by command, clamped to the end knots outside them (np.interp)."""
    knots = sorted(knot_map.items())
    commands = [float(knot) for knot, _ in knots]
    values = [float(value) for _, value in knots]
    return float(np.interp(float(command), commands, values))


def _hat_basis(knot_commands: Sequence[float], commands: np.ndarray) -> np.ndarray:
    """Design matrix of the piecewise-linear map: column k is knot k's hat function at each command, so
    ``basis @ knot_values`` equals ``np.interp(commands, knot_commands, knot_values)``."""
    basis = np.empty((len(commands), len(knot_commands)))
    for column in range(len(knot_commands)):
        unit = np.zeros(len(knot_commands))
        unit[column] = 1.0
        basis[:, column] = np.interp(commands, knot_commands, unit)
    return basis


def _distinct_knots(knots: Sequence[float], what: str, axis: str) -> list[float]:
    """Sorted float knots, rejecting an empty or repeated set."""
    sorted_knots = sorted(float(knot) for knot in knots)
    if not sorted_knots:
        raise ValueError(f"{what}: needs at least one knot {axis}")
    if len(set(sorted_knots)) != len(sorted_knots):
        raise ValueError(f"{what}: knot {axis}s must be distinct, got {sorted_knots}")
    return sorted_knots


def _matching_samples(name: str, samples: Sequence[float] | None, reference: np.ndarray, reference_name: str,
                      what: str) -> np.ndarray:
    """``samples`` as a flat float array the length of ``reference``; missing or mismatched raises ValueError."""
    if samples is None:
        raise ValueError(f"{what}: a width-dependent grid needs {name}, one per {reference_name[:-1]}")
    sample_array = np.asarray(samples, dtype=float).ravel()
    if sample_array.shape != reference.shape:
        raise ValueError(f"{what}: {reference.size} {reference_name} but {sample_array.size} {name}")
    return sample_array


def _fit_force_grid(knot_commands: Sequence[float], knot_widths: Sequence[float], commands: Sequence[float],
                    widths: Sequence[float] | None, forces: Sequence[float],
                    what: str) -> dict[tuple[float, float], float]:
    """Least-squares knot values of a bilinear {(command, width): N} grid from (command, width, force) samples.

    WHY the row-wise Kronecker product: the bilinear grid's basis is the tensor product of each axis's hat basis, so
    a sample's design row is hat_command(c) ⊗ hat_width(w), and ``row @ forces.ravel()`` is its bilinear value."""
    command_knots = _distinct_knots(knot_commands, what, "command")
    width_knots = _distinct_knots(knot_widths, what, "width")
    command_array = np.asarray(commands, dtype=float).ravel()
    force_array = np.asarray(forces, dtype=float).ravel()
    if command_array.shape != force_array.shape:
        raise ValueError(f"{what}: {command_array.size} commands but {force_array.size} values")
    width_array = _matching_samples("widths", widths, command_array, "commands", what)
    unknowns = len(command_knots) * len(width_knots)
    if command_array.size <= unknowns:
        raise ValueError(f"{what}: needs more samples than grid knots ({unknowns}), got {command_array.size}")
    command_basis = _hat_basis(command_knots, command_array)
    width_basis = _hat_basis(width_knots, width_array)
    basis = (command_basis[:, :, None] * width_basis[:, None, :]).reshape(command_array.size, unknowns)
    if np.linalg.matrix_rank(basis) < unknowns:
        raise ValueError(f"{what}: the samples do not reach every grid knot, so some knot values are unobservable")
    knot_values, *_ = np.linalg.lstsq(basis, force_array, rcond=None)
    grid_values = knot_values.reshape(len(command_knots), len(width_knots))
    return {(command, width): float(grid_values[row, column])
            for row, command in enumerate(command_knots) for column, width in enumerate(width_knots)}


def _fit_knot_map(knot_commands: Sequence[float], commands: Sequence[float], values: Sequence[float],
                  what: str) -> dict[float, float]:
    """Least-squares knot values of a piecewise-linear map from (command, value) samples."""
    knots = _distinct_knots(knot_commands, what, "command")
    command_array = np.asarray(commands, dtype=float).ravel()
    value_array = np.asarray(values, dtype=float).ravel()
    if command_array.shape != value_array.shape:
        raise ValueError(f"{what}: {command_array.size} commands but {value_array.size} values")
    # WHY strictly more samples than knots: with as many samples as unknowns the fit interpolates the noise and
    # leaves nothing to judge it by; the ruler pins this boundary.
    if command_array.size <= len(knots):
        raise ValueError(f"{what}: needs more samples than knots ({len(knots)}), got {command_array.size}")
    basis = _hat_basis(knots, command_array)
    if np.linalg.matrix_rank(basis) < len(knots):
        raise ValueError(f"{what}: the samples do not reach every knot, so some knot values are unobservable")
    knot_values, *_ = np.linalg.lstsq(basis, value_array, rcond=None)
    return {knot: float(value) for knot, value in zip(knots, knot_values)}


ForceGrid = tuple[tuple[float, ...], tuple[float, ...], np.ndarray]
"""(commands ascending, widths ascending, forces[command index, width index]) of a {(command, width): N} map."""


def _is_force_grid(force_map: Mapping) -> bool:
    """True for a {(command, width): N} map, False for a {command: N} one; a mix of both key shapes is an error."""
    pair_keys = [isinstance(key, tuple) for key in force_map]
    if all(pair_keys):
        return True
    if not any(pair_keys):
        return False
    raise ValueError("grip_force_map mixes {command: N} and {(command, width): N} keys; use one shape")


def _force_grid(force_map: Mapping[tuple[float, float], float]) -> ForceGrid:
    """Split a {(command, width): N} map into its axes and value table, rejecting anything but a full rectangle.

    WHY a full rectangle: bilinear interpolation needs every (command, width) corner; a missing knot has no
    unambiguous fill, so it is an authoring error, not something to guess."""
    for key in force_map:
        if len(key) != 2:
            raise ValueError(f"grip_force_map grid keys are (command, width) pairs, got {key!r}")
    commands = tuple(sorted({float(command) for command, _ in force_map}))
    widths = tuple(sorted({float(width) for _, width in force_map}))
    forces = np.full((len(commands), len(widths)), np.nan)
    for (command, width), force in force_map.items():
        forces[commands.index(float(command)), widths.index(float(width))] = float(force)
    if len(force_map) != forces.size or np.isnan(forces).any():
        missing = [(command, width) for row, command in enumerate(commands) for column, width in enumerate(widths)
                   if np.isnan(forces[row, column])]
        raise ValueError(f"grip_force_map grid is not a full rectangle over commands {commands} x widths {widths}"
                         f"{f'; missing {missing}' if missing else '; duplicate (command, width) keys'}")
    return commands, widths, forces


def _interpolate_grid(force_map: Mapping[tuple[float, float], float], command: float, width: float) -> float:
    """Bilinear over a {(command, width): N} grid: piecewise linear on each axis, clamped outside (np.interp twice)."""
    commands, widths, forces = _force_grid(force_map)
    along_width = np.array([np.interp(float(width), widths, row) for row in forces])
    return float(np.interp(float(command), commands, along_width))


# --- the rungs' parameters ------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class TcpParameters:
    """M0.tcp: a rigid gripper at the tool centre point. ``tcp_offset`` is the TCP's pose in the flange frame."""

    tcp_offset: Offset


@dataclass(frozen=True)
class WidthMapParameters(TcpParameters):
    """M1.width_map: M0.tcp + ``finger_width_map`` {command: finger opening m}."""

    finger_width_map: Mapping[float, float]

    def __post_init__(self) -> None:
        if not self.finger_width_map:
            raise ValueError("finger_width_map needs at least one knot (M1.width_map)")


@dataclass(frozen=True)
class ContactParameters(WidthMapParameters):
    """M2.contact: M1.width_map + ``grip_force_map`` (one pad's normal force N, either {command: N} or a full
    {(command, width): N} grid) and the pads' Coulomb ``contact_friction``."""

    grip_force_map: Mapping[float, float]
    contact_friction: float

    def __post_init__(self) -> None:
        super().__post_init__()
        if not self.grip_force_map:
            raise ValueError("grip_force_map needs at least one knot (M2.contact)")
        if _is_force_grid(self.grip_force_map):
            _force_grid(self.grip_force_map)  # raises on a ragged grid
        if not math.isfinite(self.contact_friction) or self.contact_friction < 0.0:
            raise ValueError(f"contact_friction must be finite and >= 0, got {self.contact_friction}")


# --- the rungs' equations -------------------------------------------------------------------------------------------

def tool_pose(parameters: TcpParameters, flange_pose: np.ndarray) -> np.ndarray:
    """M0.tcp: tool = flange · tcp_offset, a new 4x4 (``flange_pose`` is not mutated)."""
    return np.asarray(flange_pose, dtype=float) @ offset_matrix(parameters.tcp_offset)


def finger_width(parameters: WidthMapParameters, command: float) -> float:
    """M1.width_map: finger opening [m] at ``command``, piecewise linear between knots, clamped outside them."""
    return _interpolate(parameters.finger_width_map, command)


def pad_force(parameters: ContactParameters, command: float, width: float | None = None) -> float:
    """M2.contact: one pad's normal force [N] at ``command`` and finger ``width`` [m] (what a gauge of that thickness
    between the jaws reads). ``width`` None: the fingers stand where M1 puts them, finger_width(command).

    WHY the {command: N} branch never reads the width: it keeps today's command-only maps bit-for-bit unchanged."""
    force_map = parameters.grip_force_map
    if not _is_force_grid(force_map):
        return _interpolate(force_map, command)
    if width is None:
        width = finger_width(parameters, command)
    return _interpolate_grid(force_map, command, width)


def max_holding_load(parameters: ContactParameters, command: float, contacts: int = 2, *,
                     width: float | None = None) -> float:
    """M2.contact: the largest tangential load [N] the grasp holds, contacts · contact_friction · pad_force.

    WHY a sum over contacts: each pad carries its own Coulomb cone (ladder M2.contact), so two pads hold twice one."""
    return contacts * parameters.contact_friction * pad_force(parameters, command, width)


def holds(parameters: ContactParameters, command: float, tangential_load_n: float, contacts: int = 2, *,
          width: float | None = None) -> bool:
    """M2.contact: True while |tangential load| stays inside the friction cone (on the cone counts as holding)."""
    return abs(tangential_load_n) <= max_holding_load(parameters, command, contacts, width=width)


# --- fits: recover each rung's parameters from observations ----------------------------------------------------------

def fit_tcp(flange_poses: Sequence[np.ndarray], tool_poses: Sequence[np.ndarray]) -> TcpParameters:
    """M0.tcp: the tcp_offset from paired flange and tool poses (e.g. a tracker on the TCP).

    Each pair gives one estimate inv(flange) · tool. Positions average; rotations average as matrices and project back
    onto SO(3) by SVD (the chordal L2 mean), which is exact when the rotations carry no noise."""
    if len(flange_poses) != len(tool_poses):
        raise ValueError(f"fit_tcp: {len(flange_poses)} flange poses but {len(tool_poses)} tool poses")
    if not flange_poses:
        raise ValueError("fit_tcp: needs at least one flange/tool pose pair")
    estimates = [np.linalg.inv(np.asarray(flange, dtype=float)) @ np.asarray(tool, dtype=float)
                 for flange, tool in zip(flange_poses, tool_poses)]
    mean_position = np.mean([estimate[:3, 3] for estimate in estimates], axis=0)
    mean_rotation = np.mean([estimate[:3, :3] for estimate in estimates], axis=0)
    left, _, right = np.linalg.svd(mean_rotation)
    # WHY the determinant guard: keeps the projection a proper rotation, never a reflection.
    correction = np.diag([1.0, 1.0, np.sign(np.linalg.det(left @ right))])
    offset = np.eye(4)
    offset[:3, :3] = left @ correction @ right
    offset[:3, 3] = mean_position
    return TcpParameters(tcp_offset=matrix_offset(offset))


def fit_width_map(base: TcpParameters, knot_commands: Sequence[float], commands: Sequence[float],
                  widths: Sequence[float]) -> WidthMapParameters:
    """M1.width_map: least-squares finger_width_map knot values from (command, measured width) samples; the base
    rung's tcp_offset passes through unchanged."""
    width_map = _fit_knot_map(knot_commands, commands, widths, "fit_width_map")
    return WidthMapParameters(tcp_offset=base.tcp_offset, finger_width_map=width_map)


def fit_contact(base: WidthMapParameters, knot_commands: Sequence[float], commands: Sequence[float],
                pad_forces_n: Sequence[float], slip_commands: Sequence[float], slip_loads_n: Sequence[float],
                contacts: int = 2, *, knot_widths: Sequence[float] | None = None,
                widths: Sequence[float] | None = None,
                slip_widths: Sequence[float] | None = None) -> ContactParameters:
    """M2.contact: grip_force_map from gauge readings (one pad's force) and contact_friction from pull tests (the
    tangential load at slip onset). The base rung's fields pass through unchanged.

    ``knot_widths`` None fits today's {command: N} map. Given, it fits a {(command, width): N} grid over
    knot_commands x knot_widths from readings at (commands[i], widths[i]), and reads the pull tests at
    (slip_commands[j], slip_widths[j]); both width lists are then required, one per command.

    WHY friction after the force map: at slip, load = contacts · mu · pad_force(command, width), linear in mu once the
    map is known, so mu is the one-parameter least-squares slope of load on contacts · pad_force."""
    slip_command_array = np.asarray(slip_commands, dtype=float).ravel()
    slip_load_array = np.asarray(slip_loads_n, dtype=float).ravel()
    if slip_command_array.size == 0:
        raise ValueError("fit_contact: needs at least one slip observation to fit contact_friction")
    if slip_command_array.shape != slip_load_array.shape:
        raise ValueError(f"fit_contact: {slip_command_array.size} slip commands but {slip_load_array.size} loads")
    if knot_widths is None:
        # WHY refuse stray widths: silently dropping them would fit a width-blind map the caller did not ask for.
        if widths is not None or slip_widths is not None:
            raise ValueError("fit_contact: widths or slip_widths given without knot_widths; pass knot_widths to fit "
                             "a width-dependent grid")
        force_map = _fit_knot_map(knot_commands, commands, pad_forces_n, "fit_contact force map")
        slip_forces = [_interpolate(force_map, command) for command in slip_command_array]
    else:
        slip_width_array = _matching_samples("slip_widths", slip_widths, slip_command_array, "slip commands",
                                             "fit_contact")
        force_map = _fit_force_grid(knot_commands, knot_widths, commands, widths, pad_forces_n,
                                    "fit_contact force grid")
        slip_forces = [_interpolate_grid(force_map, command, width)
                       for command, width in zip(slip_command_array, slip_width_array)]
    normal_capacity = contacts * np.array(slip_forces)
    denominator = float(normal_capacity @ normal_capacity)
    if denominator <= 0.0:
        raise ValueError("fit_contact: the slip commands press no force, so contact_friction is unobservable")
    contact_friction = max(0.0, float(normal_capacity @ slip_load_array) / denominator)
    return ContactParameters(tcp_offset=base.tcp_offset, finger_width_map=base.finger_width_map,
                             grip_force_map=force_map, contact_friction=contact_friction)
