"""Guard ruler: the gripper's grip force reads the finger width, as the ladder's M2.contact says.

The spec (src/robot_models/end_effectors/gripper/ladder.py, M2.contact and the grip_force_map vocabulary entry):

    force = grip_force_map(command, width), each pad's normal force
    grip_force_map: "The normal force each finger pad presses the object with, as a function of the command and the
                     width"

The code and the frozen ruler (tests/test_models_gripper.py) read the command only. This guard pins the width.

WHY a two-dimensional map and not a new scalar parameter: the ladder names no width coefficient, only that
grip_force_map is a map over (command, width); a new parameter would also break the frozen ruler's pinned
ContactParameters fields. So the width term is the map itself, read on a second axis:

    grip_force_map  {command: N}              width-independent (today's maps: unchanged, every width reads the same)
                    {(command, width): N}     a full rectangular grid of knots, read by bilinear interpolation
                                              (piecewise linear on each axis, as the 1-D maps are), clamped outside

    WHY bilinear: it is the tensor product of the piecewise-linear map the 1-D grip_force_map and finger_width_map
    already use, so a grid with every width row equal reduces exactly to the 1-D map. Physically the width axis is the
    linkage's mechanical advantage changing over the stroke (a parallel-adaptive gripper's force varies with finger
    position; Prattichizzo & Trinkle, Springer Handbook of Robotics ch. 38, 2016 = PRATTICHIZZO_2016, the rung's own
    reference).

API pinned here (all SI):

    pad_force(parameters, command, width=None) -> N
        width None (the neutral default): the fingers stand where M1 puts them, width = finger_width(parameters,
        command). With a {command: N} map the width never matters, so every call equals today's command-only value.
    max_holding_load(parameters, command, contacts=2, *, width=None) -> N    contacts·contact_friction·pad_force
    holds(parameters, command, tangential_load_n, contacts=2, *, width=None) -> bool
    fit_contact(base, knot_commands, commands, pad_forces_n, slip_commands, slip_loads_n, contacts=2, *,
                knot_widths=None, widths=None, slip_widths=None) -> ContactParameters
        knot_widths given: fits a {(command, width): N} grid over knot_commands x knot_widths from gauge readings at
        (commands[i], widths[i]); slip_widths are the widths of the pull tests. Raises ValueError when widths are
        missing or their count differs from the commands'.
    ContactParameters rejects a {(command, width): N} map that is not a full rectangular grid (ValueError).
"""

from __future__ import annotations

import numpy as np
import pytest

from robot_models.end_effectors.gripper.models import (
    ContactParameters,
    WidthMapParameters,
    finger_width,
    fit_contact,
    holds,
    max_holding_load,
    pad_force,
)
from robot_models.generic import generic

SEEDS = (3, 17, 2026)
GENERIC = generic("gripper")


def contact_from_generic(**overrides) -> ContactParameters:
    values = dict(tcp_offset=GENERIC.tcp_offset, finger_width_map=dict(GENERIC.finger_width_map),
                  grip_force_map=dict(GENERIC.grip_force_map), contact_friction=GENERIC.contact_friction)
    values.update(overrides)
    return ContactParameters(**values)


# A hand-written grid: full command at 60 N per pad with the fingers shut, 40 N at 80 mm open (the linkage's
# mechanical advantage falls as the fingers open); an open command presses nothing at any width.
LINKAGE_GRID = {(0.0, 0.0): 0.0, (0.0, 0.08): 0.0, (1.0, 0.0): 60.0, (1.0, 0.08): 40.0}
STROKE_MAP = {0.0: 0.08, 1.0: 0.0}  # command 0 open at 80 mm, 1 shut


def linkage_gripper(**overrides) -> ContactParameters:
    return contact_from_generic(finger_width_map=STROKE_MAP, grip_force_map=LINKAGE_GRID, **overrides)


# --- neutral default: today's command-only map, exactly --------------------------------------------------------------

@pytest.mark.parametrize("command", (-0.3, 0.0, 0.2, 0.5, 0.77, 1.0, 1.4))
def test_a_command_only_map_ignores_width_exactly(command):
    parameters = contact_from_generic()
    command_only = pad_force(parameters, command)
    # bit-for-bit: the frozen ruler's command-only values must not move by a single ulp
    for width in (None, 0.0, 0.01, 0.0425, 0.085, 0.2):
        assert pad_force(parameters, command, width) == command_only
        assert max_holding_load(parameters, command, width=width) == max_holding_load(parameters, command)
        assert holds(parameters, command, command_only, width=width) == holds(parameters, command, command_only)


def test_the_neutral_width_is_where_m1_puts_the_fingers():
    # Hand-derived: command 1 shuts the fingers (width 0) -> 60 N; command 0.5 opens them to 40 mm, where the grid
    # reads 0.5·(0 + (60 + 40)/2) = 25 N; command 0 is open -> 0 N.
    parameters = linkage_gripper()
    assert finger_width(parameters, 0.5) == pytest.approx(0.04, abs=1e-15)
    assert pad_force(parameters, 1.0) == pytest.approx(60.0, abs=1e-12)
    assert pad_force(parameters, 0.5) == pytest.approx(25.0, abs=1e-12)
    assert pad_force(parameters, 0.0) == pytest.approx(0.0, abs=1e-12)
    for command in np.linspace(-0.2, 1.2, 15):
        width = finger_width(parameters, float(command))
        assert pad_force(parameters, float(command)) == pad_force(parameters, float(command), width)


# --- width varied: the grid's bilinear width dependence, by hand -----------------------------------------------------

@pytest.mark.parametrize(("command", "width", "expected"), (
    (1.0, 0.0, 60.0),     # a knot
    (1.0, 0.08, 40.0),    # a knot
    (1.0, 0.04, 50.0),    # halfway along the width axis
    (1.0, 0.02, 55.0),    # a quarter along it
    (0.5, 0.02, 27.5),    # bilinear: 0.5·(60 - 20·0.25) = 27.5
    (0.25, 0.06, 11.25),  # 0.25·(60 - 20·0.75) = 11.25
    (1.0, 0.12, 40.0),    # clamped past the widest knot
    (1.0, -0.01, 60.0),   # clamped below the narrowest knot
    (1.5, 0.04, 50.0),    # clamped past the last command knot
))
def test_pad_force_follows_the_grid_bilinearly(command, width, expected):
    assert pad_force(linkage_gripper(), command, width) == pytest.approx(expected, abs=1e-12)


def test_the_grid_reads_in_axis_order_whatever_the_dict_order():
    shuffled = dict(reversed(list(LINKAGE_GRID.items())))
    parameters = contact_from_generic(finger_width_map=STROKE_MAP, grip_force_map=shuffled)
    assert pad_force(parameters, 0.5, 0.02) == pytest.approx(27.5, abs=1e-12)


def test_holding_load_and_holds_read_the_width():
    parameters = linkage_gripper(contact_friction=0.5)
    # two pads, mu 0.5: at 80 mm 2·0.5·40 = 40 N; shut, 2·0.5·60 = 60 N
    assert max_holding_load(parameters, 1.0, width=0.08) == pytest.approx(40.0, abs=1e-12)
    assert max_holding_load(parameters, 1.0, contacts=1, width=0.08) == pytest.approx(20.0, abs=1e-12)
    assert max_holding_load(parameters, 1.0, width=0.0) == pytest.approx(60.0, abs=1e-12)
    # a 50 N pull holds a narrow object but slips a wide one, at the same command
    assert holds(parameters, 1.0, 50.0, width=0.0)
    assert not holds(parameters, 1.0, 50.0, width=0.08)


def test_a_ragged_grid_is_rejected():
    ragged = {(0.0, 0.0): 0.0, (1.0, 0.0): 60.0, (1.0, 0.08): 40.0}  # (0, 0.08) missing
    with pytest.raises(ValueError):
        contact_from_generic(grip_force_map=ragged)


# --- hidden truth: fit the grid back from gauge readings and pull tests ---------------------------------------------

KNOT_COMMANDS = (0.0, 0.5, 1.0)
KNOT_WIDTHS = (0.0, 0.0425, 0.085)  # the generic gripper's 85 mm stroke


def random_force_grid(rng: np.random.Generator) -> dict[tuple[float, float], float]:
    low, high = GENERIC.defaults["grip_force_map"].low, GENERIC.defaults["grip_force_map"].high  # [0, 2000] N
    grid = {}
    for width in KNOT_WIDTHS:
        full_force = float(rng.uniform(20.0, 1500.0))
        grid[(0.0, width)] = 0.0
        grid[(0.5, width)] = float(rng.uniform(0.3, 0.7)) * full_force
        grid[(1.0, width)] = full_force
    assert all(low <= force <= high for force in grid.values())
    # the drawn truth is a part generic("gripper") accepts (its range check reads every value in the map)
    generic("gripper", grip_force_map=grid)
    return grid


@pytest.mark.parametrize("seed", SEEDS)
def test_fit_recovers_a_sealed_width_dependent_force_grid(seed):
    rng = np.random.default_rng(seed)
    friction_low, friction_high = GENERIC.defaults["contact_friction"].low, GENERIC.defaults["contact_friction"].high
    truth = contact_from_generic(grip_force_map=random_force_grid(rng),
                                 contact_friction=float(rng.uniform(friction_low, friction_high)))
    # a force gauge of varying thickness between the jaws: one pad's force at (command, width), 0.5 N noise
    commands = rng.uniform(0.0, 1.0, 600)
    widths = rng.uniform(0.0, 0.085, 600)
    pad_forces = [pad_force(truth, float(command), float(width)) + rng.normal(0.0, 0.5)
                  for command, width in zip(commands, widths)]
    # pull tests on objects of varying width: the tangential load at slip onset, 1 % noise
    slip_commands = rng.uniform(0.3, 1.0, 80)
    slip_widths = rng.uniform(0.0, 0.085, 80)
    slip_loads = [max_holding_load(truth, float(command), width=float(width)) * (1.0 + rng.normal(0.0, 0.01))
                  for command, width in zip(slip_commands, slip_widths)]
    base = WidthMapParameters(tcp_offset=truth.tcp_offset, finger_width_map=truth.finger_width_map)
    fitted = fit_contact(base, KNOT_COMMANDS, commands, pad_forces, slip_commands, slip_loads,
                         knot_widths=KNOT_WIDTHS, widths=widths, slip_widths=slip_widths)
    assert isinstance(fitted, ContactParameters)
    assert fitted.finger_width_map == truth.finger_width_map
    # WHY 1.0 N: measured over 300 seeds (2026-12-10), the knot error's std is 0.08-0.11 N inside the grid and
    # 0.14-0.15 N at the four corners, where the tensor-product hats see the fewest readings (worst |error| 0.63 N);
    # 1.0 N is ~6.7 sigma of the worst corner, and still tiny next to the 20-1500 N forces and the hundreds of
    # newtons a width-blind fit would miss by. (0.5 N was ~3.3 sigma: seed 17 failed it at a corner.)
    for (knot_command, knot_width), force in truth.grip_force_map.items():
        assert pad_force(fitted, knot_command, knot_width) == pytest.approx(force, abs=1.0)
    # WHY 1 % relative: 80 slips of 1 % noise give ~0.11 % std on the friction, plus the grid's small error.
    assert fitted.contact_friction == pytest.approx(truth.contact_friction, rel=0.01)


def test_a_grid_fit_needs_the_gauge_widths():
    base = WidthMapParameters(tcp_offset=GENERIC.tcp_offset, finger_width_map=dict(GENERIC.finger_width_map))
    commands = np.linspace(0.0, 1.0, 40)
    forces = 50.0 * commands
    with pytest.raises(ValueError):
        fit_contact(base, (0.0, 1.0), commands, forces, [1.0], [80.0], knot_widths=(0.0, 0.085))
    with pytest.raises(ValueError):
        fit_contact(base, (0.0, 1.0), commands, forces, [1.0], [80.0], knot_widths=(0.0, 0.085),
                    widths=np.zeros(39), slip_widths=[0.0])
