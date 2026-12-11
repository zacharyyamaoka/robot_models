"""The backend-parity ruler: one command tape through several backends, held to agree on the rung they share.

    from robot_models.parity import Backend, CommandTape, compare

    tape = CommandTape(mode="torque", dt_s=0.001, commands=(0.5,) * 300 + (-0.5,) * 300 + (0.0,) * 400)
    (result,) = compare(tape, ["analytical", "mujoco"], "M2.coulomb_viscous", tolerance=0.02)
    print(result.verdict, result.max_error)       # green 0.011...
    open("parity.json", "w").write(result.to_json())

A backend is one way of running an integrated servo (``BACKENDS``):

- ``analytical``: torque tapes, the servo ladder's steppable rungs (``actuators/servo/joint_models.py``:
  M0.ideal, M1.datasheet, M2.coulomb_viscous, ...).
- ``mujoco``: torque tapes, one hinge of a ``robot_models.mujoco_world.MujocoWorld`` (the ``mujoco`` extra, imported
  only when this backend runs): M0.ideal and M2.coulomb_viscous.
- ``kinematic``: position tapes, position = command: M0.ideal.
- ``mock``: position tapes, robot_drivers' ``IdealServo`` (needs robot-drivers installed) (the contract's behaviour): M0.ideal.

Every backend is fed the same part (default ``generic("integrated_servo")``, the hidden truth); a ``Backend`` may
override some of its values for itself only, which is how the ruler proves it can fail (friction doubled is red).

Which rung a pair is compared on: the requested rung's fallback chain (``IntegratedServo[rung].fallback()``, the rung
then each rung it builds on, down to M0) read top first; the first rung both backends implement for the tape's mode
wins. None shared -> ``NOT_SHARED``, never green and never red. Otherwise GREEN iff the largest position gap over the
tape is within the tolerance.

Runtime deps: numpy + stdlib + robot_msgs (through ``interfaces.ideal``); mujoco is imported lazily.
"""

from __future__ import annotations

import json
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Any

BACKENDS = ("analytical", "mujoco", "kinematic", "mock")
GREEN, RED, NOT_SHARED = "green", "red", "not_shared"
TAPE_MODES = ("torque", "position")
PART_TYPE = "integrated_servo"

# What each backend can run, per tape mode. WHY the analytical set is the steppable rungs: those are the rungs with
# reference physics (joint_models.STEPPABLE); above them the ladder declares equations but nothing runs them.
_ANALYTICAL_RUNGS = ("M0.ideal", "M1.datasheet", "M2.coulomb_viscous", "M3.stribeck", "M3.load", "M3.lugre",
                     "M4.ripple")
IMPLEMENTS: Mapping[str, Mapping[str, tuple[str, ...]]] = MappingProxyType({
    "analytical": MappingProxyType({"torque": _ANALYTICAL_RUNGS, "position": ()}),
    "mujoco": MappingProxyType({"torque": ("M0.ideal", "M2.coulomb_viscous"), "position": ()}),
    "kinematic": MappingProxyType({"torque": (), "position": ("M0.ideal",)}),
    "mock": MappingProxyType({"torque": (), "position": ("M0.ideal",)}),
})

# The MuJoCo joint's name inside the one-hinge world.
_HINGE = "servo"


@dataclass(frozen=True)
class CommandTape:
    """Commands over time: ``mode`` "torque" [N.m] or "position" [rad], each command held for ``dt_s`` [s]."""

    mode: str
    dt_s: float
    commands: tuple[float, ...]

    def __post_init__(self) -> None:
        if self.mode not in TAPE_MODES:
            raise ValueError(f"tape mode must be one of {TAPE_MODES}, got {self.mode!r}")
        if not math.isfinite(self.dt_s) or self.dt_s <= 0.0:
            raise ValueError(f"dt_s must be finite and > 0, got {self.dt_s}")
        object.__setattr__(self, "commands", tuple(float(command) for command in self.commands))


@dataclass(frozen=True)
class Backend:
    """One backend: its ``kind`` (one of ``BACKENDS``), a display ``name`` (defaults to the kind) and ``overrides`` that
    replace the part's values for this backend only (e.g. a deliberately wrong friction)."""

    kind: str
    name: str = ""
    overrides: Mapping[str, float] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.kind not in BACKENDS:
            raise ValueError(f"unknown backend {self.kind!r}: one of {BACKENDS}")
        if not self.name:
            object.__setattr__(self, "name", self.kind)
        object.__setattr__(self, "overrides", MappingProxyType(dict(self.overrides)))

    def __hash__(self) -> int:  # WHY: a MappingProxyType is unhashable; hash what identifies the backend.
        return hash((self.kind, self.name, tuple(sorted(self.overrides.items()))))

    def implements(self, mode: str) -> tuple[str, ...]:
        """The rungs this backend runs for a tape of ``mode``."""
        return IMPLEMENTS[self.kind][mode]


@dataclass(frozen=True)
class ParityResult:
    """One pair's verdict: the two backends' names (in the order given), the shared rung compared (None when not
    shared), the largest |position_a - position_b| over the tape [rad] (None when not shared), the tolerance [rad]
    and GREEN (max_error <= tolerance), RED or NOT_SHARED."""

    backends: tuple[str, str]
    rung: str | None
    max_error: float | None
    tolerance: float
    verdict: str

    def to_json(self) -> str:
        """One entry of a parity.json."""
        return json.dumps({"backends": list(self.backends), "rung": self.rung, "max_error": self.max_error,
                           "tolerance": self.tolerance, "verdict": self.verdict})

    @classmethod
    def from_json(cls, text: str) -> ParityResult:
        payload = json.loads(text)
        max_error = payload["max_error"]
        return cls(backends=tuple(payload["backends"]), rung=payload["rung"],
                   max_error=None if max_error is None else float(max_error),
                   tolerance=float(payload["tolerance"]), verdict=payload["verdict"])


# --- running one tape ---------------------------------------------------------------------------------------------


def _as_backend(backend: str | Backend) -> Backend:
    return backend if isinstance(backend, Backend) else Backend(backend)


def _part_values(part: Any, overrides: Mapping[str, float]) -> dict[str, Any]:
    """The part's values (a GenericPart, a fitted Model or a plain mapping) with this backend's overrides on top."""
    if part is None:
        from robot_models.generic import generic  # noqa: PLC0415  WHY lazy: the oracle is only needed by default

        part = generic(PART_TYPE)
    values = part.values() if callable(getattr(part, "values", None)) and not isinstance(part, Mapping) \
        else getattr(part, "values", part)
    return {**dict(values), **dict(overrides)}


def _servo_family() -> Any:
    from robot_models import IntegratedServo  # noqa: PLC0415  WHY lazy: robot_models loads its types lazily

    return IntegratedServo


def _run_analytical(tape: CommandTape, rung: str, values: Mapping[str, Any]) -> tuple[float, ...]:
    """The rung's own model (e.g. ``IntegratedServo.m2.coulomb_viscous(...).joint_model()``), stepped per command:
    output_inertia qdd = tau - tau_r(v) (joint_models.step_servo_joint, semi-implicit Euler)."""
    model_class = _servo_family()[rung]
    stated = {name: values[name] for name in model_class.parameters if name in values}
    joint = model_class(**stated).joint_model()
    positions = []
    for torque_nm in tape.commands:
        joint.step(torque_nm, tape.dt_s)
        positions.append(float(joint.position_rad))
    return tuple(positions)


def mujoco_hinge_xml(rung: str, values: Mapping[str, Any], dt_s: float) -> str:
    """One hinge, gravity off, the servo's output inertia as the joint's armature; at M2 its viscous friction as
    damping and its Coulomb friction as frictionloss (``M2.coulomb_viscous``)."""
    friction = rung == "M2.coulomb_viscous"
    damping = float(values["viscous_friction"]) if friction else 0.0
    frictionloss = float(values["coulomb_friction"]) if friction else 0.0
    # WHY solreffriction = 2 timesteps: MuJoCo's frictionloss is a soft constraint; its default time constant (0.02 s)
    # lets the joint creep through what exact Coulomb sticking holds (~0.08 rad on a swing), while 2 timesteps is the
    # stiffest MuJoCo keeps stable and lands within 0.011 rad of the analytical rung on a swing (mujoco 4.1).
    # WHY eulerdamp disabled: MuJoCo's Euler integrates joint damping implicitly by default; the analytical rung is
    # explicit in damping (semi-implicit Euler on the full torque), so both run the same equation.
    # WHY a near-massless body: the hinge's inertia must be the armature alone (the part's output_inertia).
    return f"""<mujoco model="parity_{_HINGE}">
  <option timestep="{dt_s!r}" gravity="0 0 0" integrator="Euler">
    <flag eulerdamp="disable"/>
  </option>
  <worldbody>
    <body name="output">
      <inertial pos="0 0 0" mass="1e-9" diaginertia="1e-15 1e-15 1e-15"/>
      <joint name="{_HINGE}" type="hinge" axis="0 0 1" armature="{float(values['output_inertia'])!r}"
             damping="{damping!r}" frictionloss="{frictionloss!r}" solreffriction="{2.0 * dt_s!r} 1"/>
    </body>
  </worldbody>
</mujoco>"""


def _run_mujoco(tape: CommandTape, rung: str, values: Mapping[str, Any]) -> tuple[float, ...]:
    from robot_models.mujoco_world import MujocoWorld  # noqa: PLC0415  WHY lazy: the 'mujoco' extra

    world = MujocoWorld.from_xml(mujoco_hinge_xml(rung, values, tape.dt_s))
    joint = world.joint(_HINGE)
    positions = []
    for torque_nm in tape.commands:
        joint.step(torque_nm, tape.dt_s)  # the only joint of the world: staging it closes the tick
        positions.append(joint.position_rad)
    return tuple(positions)


def _run_kinematic(tape: CommandTape) -> tuple[float, ...]:
    """M0.ideal as pure kinematics: the joint is wherever it is told to be."""
    return tape.commands


def _run_mock(tape: CommandTape, values: Mapping[str, Any]) -> tuple[float, ...]:
    """``IdealServo`` (the contract's M0 behaviour), one ``command()`` per tape step with ``period_s = dt_s``."""
    import numpy as np  # noqa: PLC0415
    from robot_msgs.control import ServoCommand  # noqa: PLC0415

    # WHY lazy and from robot_drivers (docs/peps/0014): the mock backend IS the servo outside's M0 behaviour, which moved
    # there; robot_models never needs robot_drivers until someone runs this one backend.
    from robot_drivers.ideal import IdealServo  # noqa: PLC0415

    options: dict[str, float] = {"period_s": tape.dt_s}
    # WHY the part's top speed: the mock is fed the same part as every other backend; it rate-limits at it.
    if "max_output_speed" in values:
        options["max_velocity"] = float(values["max_output_speed"])
    servo = IdealServo(_HINGE, **options)
    positions = []
    for target_rad in tape.commands:
        servo.command(ServoCommand(name=(_HINGE,), position=np.array([target_rad]), velocity=np.zeros(1)))
        positions.append(float(np.asarray(servo.read().position, dtype=float)[0]))
    return tuple(positions)


def run_tape(tape: CommandTape, backend: str | Backend, rung: str, part: Any = None) -> tuple[float, ...]:
    """Joint position [rad] after each command of the tape, one per command. ``part`` defaults to
    ``generic("integrated_servo")``; the backend's overrides replace its values. Raises ValueError when the backend
    does not implement ``rung`` for the tape's mode."""
    backend = _as_backend(backend)
    if rung not in backend.implements(tape.mode):
        raise ValueError(f"backend {backend.name!r} ({backend.kind}) does not run {rung} on a {tape.mode} tape; "
                         f"it runs {backend.implements(tape.mode) or 'nothing'}")
    values = _part_values(part, backend.overrides)
    if backend.kind == "analytical":
        return _run_analytical(tape, rung, values)
    if backend.kind == "mujoco":
        return _run_mujoco(tape, rung, values)
    if backend.kind == "kinematic":
        return _run_kinematic(tape)
    return _run_mock(tape, values)


# --- comparing ----------------------------------------------------------------------------------------------------


def shared_rung(tape_mode: str, first: Backend, second: Backend, rung: str) -> str | None:
    """The highest rung at or below ``rung`` (its fallback chain, top first) that both backends run, or None."""
    chain = _servo_family()[rung].fallback()
    both = set(first.implements(tape_mode)) & set(second.implements(tape_mode))
    return next((candidate for candidate in chain if candidate in both), None)


def compare(tape: CommandTape, backends: Sequence[str | Backend], rung: str, tolerance: float, *,
            part: Any = None) -> tuple[ParityResult, ...]:
    """One ``ParityResult`` per pair (i < j) of ``backends``, in the order given. Each backend runs the tape at most once
    per rung. An unknown backend kind raises ValueError."""
    resolved = [_as_backend(backend) for backend in backends]
    runs: dict[tuple[int, str], tuple[float, ...]] = {}

    def positions(index: int, compared: str) -> tuple[float, ...]:
        if (index, compared) not in runs:
            runs[index, compared] = run_tape(tape, resolved[index], compared, part=part)
        return runs[index, compared]

    results = []
    for first_index in range(len(resolved)):
        for second_index in range(first_index + 1, len(resolved)):
            first, second = resolved[first_index], resolved[second_index]
            names = (first.name, second.name)
            compared = shared_rung(tape.mode, first, second, rung)
            if compared is None:
                results.append(ParityResult(names, None, None, float(tolerance), NOT_SHARED))
                continue
            gaps = [abs(a - b) for a, b in zip(positions(first_index, compared), positions(second_index, compared))]
            # WHY a non-finite gap is infinite: a backend that blew up must read RED, never pass by a NaN comparison.
            max_error = max((gap if math.isfinite(gap) else math.inf for gap in gaps), default=0.0)
            verdict = GREEN if max_error <= tolerance else RED
            results.append(ParityResult(names, compared, float(max_error), float(tolerance), verdict))
    return tuple(results)


__all__ = ["BACKENDS", "GREEN", "IMPLEMENTS", "NOT_SHARED", "RED", "TAPE_MODES", "Backend", "CommandTape",
           "ParityResult", "compare", "mujoco_hinge_xml", "run_tape", "shared_rung"]
