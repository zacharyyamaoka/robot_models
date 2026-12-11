"""The gearbox's runnable rungs: input torque and speed in, output torque and speed out, each built from the part alone.

A gearbox is a PASSIVE part: in use a motor drives it (and a drive drives the motor); during development these run on
their own, straight from a datasheet:

    M0.ideal            ω_out = ω_in/N;  τ_out = N·τ_in;  reflected inertia = N²·gearbox_input_inertia
    M1.datasheet        τ_out = η·N·τ_in driving (power flows in → out), N·τ_in/η back-driven; η = 1 when unstated
    M2.coulomb_viscous  M1 less coulomb_friction·sign(ω_out) + viscous_friction·ω_out at the output

N is gear_ratio (input turns per output turn), η efficiency. Every function takes numpy arrays or floats.

    from robot_models.actuators.servo.gearbox.models import GEARBOX_MODELS, gearbox_torque
    gearbox = GEARBOX_MODELS["M1.datasheet"].from_part(datasheet)   # robotparts datasheet, or a bound Gearbox
    gearbox_torque(gearbox, 0.5, 10.0)                              # N·m at the output: 0.5 N·m in, output at 10 rad/s

Backlash: the datasheet's figure runs as homing's dead zone through `backlash.py` (`backlash_model(gearbox)` builds
it); the ladder's M4.drivetrain also needs friction and torsional_stiffness, which no source here states.
"""

from __future__ import annotations

from dataclasses import dataclass, fields
from typing import Any, ClassVar

import numpy as np

from robot_models.homing.types import BacklashModel

from .gearbox import Gearbox
from .ladder import LADDER


def _bound(source: Any) -> Gearbox:
    """A Gearbox: `source` itself, or a robotparts datasheet bound through `Gearbox.from_part`."""
    return source if isinstance(source, Gearbox) else Gearbox.from_part(source)


class _Rung:
    """from_part / missing for every rung dataclass below: the needs are the LADDER's, never re-typed here."""

    rung: ClassVar[str]

    @classmethod
    def missing(cls, source: Any) -> list[str]:
        """The parameters this rung NEEDS (the ladder's `parameters(rung)`) that `source` does not state."""
        gearbox = _bound(source)
        return [name for name in LADDER.parameters(cls.rung) if getattr(gearbox, name, None) is None]

    @classmethod
    def from_part(cls, source: Any):
        """This rung from a robotparts datasheet (or a bound `Gearbox`); refuses, naming what is missing."""
        gearbox = _bound(source)
        missing = cls.missing(gearbox)
        if missing:
            raise ValueError(f"gearbox {cls.rung} needs {', '.join(missing)}: the datasheet does not state "
                             f"{'it' if len(missing) == 1 else 'them'}")
        return cls(**{f.name: getattr(gearbox, f.name) for f in fields(cls)})


@dataclass(frozen=True)
class IdealGearbox(_Rung):
    """M0.ideal: an ideal ratio and its reflected inertia, no losses."""

    rung: ClassVar[str] = "M0.ideal"
    gear_ratio: float
    gearbox_input_inertia: float


@dataclass(frozen=True)
class DatasheetGearbox(_Rung):
    """M1.datasheet: the ideal ratio with the stated efficiency (1 when unstated) and torque limits."""

    rung: ClassVar[str] = "M1.datasheet"
    gear_ratio: float
    gearbox_input_inertia: float
    efficiency: float | None = None
    peak_torque: float | None = None
    rated_torque: float | None = None
    backlash: float | None = None


@dataclass(frozen=True)
class CoulombViscousGearbox(_Rung):
    """M2.coulomb_viscous: M1 less Coulomb and viscous friction at the output, both needed."""

    rung: ClassVar[str] = "M2.coulomb_viscous"
    gear_ratio: float
    gearbox_input_inertia: float
    coulomb_friction: float
    viscous_friction: float
    efficiency: float | None = None


GearboxModel = IdealGearbox | DatasheetGearbox | CoulombViscousGearbox

GEARBOX_MODELS: dict[str, type] = {model.rung: model for model in (IdealGearbox, DatasheetGearbox,
                                                                     CoulombViscousGearbox)}
"""{ladder rung key: the rung's dataclass}: pick a rung by name; keys checked against the ladder below."""

NOT_RUNNABLE = {
    "M3.load": "needs output_friction_fraction, which nothing states yet; no load-friction code here",
    "M4.drivetrain": "backlash.py runs its backlash + compliance (homing's B1/B2); friction and stiffness unstated",
    "M4.wear": "a parameter schedule on M4.drivetrain",
    "M6.residual": "a fitted residual: needs a rig log",
    "M7.learned": "a fitted network: needs a rig log",
}

if set(GEARBOX_MODELS) | set(NOT_RUNNABLE) != set(LADDER.keys):  # pragma: no cover - a ladder edit lands here first
    raise AssertionError(f"gearbox models drifted from the ladder: "
                         f"{sorted(set(LADDER.keys) ^ (set(GEARBOX_MODELS) | set(NOT_RUNNABLE)))}")


# --- the rungs as pure functions -------------------------------------------------------------------------------------


def _out(value: Any) -> Any:
    return float(value) if np.ndim(value) == 0 else value


def _efficiency(gearbox: GearboxModel) -> float:
    return getattr(gearbox, "efficiency", None) or 1.0


def output_speed(gearbox: GearboxModel, input_speed_rad_s: Any) -> Any:
    """M0.ideal, M1.datasheet, M2.coulomb_viscous: ω_out = ω_in / gear_ratio [rad/s]."""
    return _out(np.asarray(input_speed_rad_s, dtype=float) / gearbox.gear_ratio)


def reflected_inertia(gearbox: GearboxModel, input_side_inertia_kg_m2: float = 0.0) -> float:
    """M0.ideal: (gearbox_input_inertia + what else sits on the input, a rotor) · gear_ratio² [kg·m²] at the output."""
    return (gearbox.gearbox_input_inertia + input_side_inertia_kg_m2) * gearbox.gear_ratio ** 2


def _output_friction(gearbox: GearboxModel, output_speed_rad_s: Any) -> Any:
    if not isinstance(gearbox, CoulombViscousGearbox):
        return 0.0
    speed = np.asarray(output_speed_rad_s, dtype=float)
    return gearbox.coulomb_friction * np.sign(speed) + gearbox.viscous_friction * speed


def gearbox_torque(gearbox: GearboxModel, rotor_torque_nm: Any, output_velocity_rad_s: Any = 0.0) -> Any:
    """M0.ideal, M1.datasheet, M2.coulomb_viscous: the output torque [N·m] for a torque on the input (rotor) shaft,
    the output turning at ω_out: N·τ_in·η when the input drives (τ_in·ω_out ≥ 0), N·τ_in/η when the load back-drives
    it, less M2's friction at the output. The signature is PEP 0015's `gearbox_torque(params, rotor_torque,
    output_velocity)`.

    WHY one η both ways: a datasheet states one efficiency at an unstated point; back-driving loses at least as much,
    and N·τ/η is the simplest law that loses power in both directions (M3.load is where a fit refines it). At rest
    (ω_out = 0) the input is taken as driving."""
    torque = np.asarray(rotor_torque_nm, dtype=float)
    speed = np.asarray(output_velocity_rad_s, dtype=float)
    efficiency = _efficiency(gearbox)
    driving = torque * speed >= 0.0
    through = np.where(driving, efficiency, 1.0 / efficiency) * gearbox.gear_ratio * torque
    return _out(through - _output_friction(gearbox, speed))


def input_torque_for(gearbox: GearboxModel, output_torque_nm: Any, output_speed_rad_s: Any = 0.0) -> Any:
    """M0.ideal, M1.datasheet, M2.coulomb_viscous: the inverse of `gearbox_torque`, the input torque [N·m] that
    delivers `output_torque_nm` at the output turning at ω_out. What a feedforward asks of the gearbox."""
    torque = np.asarray(output_torque_nm, dtype=float) + _output_friction(gearbox, output_speed_rad_s)
    speed = np.asarray(output_speed_rad_s, dtype=float)
    efficiency = _efficiency(gearbox)
    # Driving when the needed output torque and the motion agree in sign (the motor supplies power).
    driving = torque * speed >= 0.0
    return _out(torque / (gearbox.gear_ratio * np.where(driving, efficiency, 1.0 / efficiency)))


def backlash_model(gearbox: Gearbox | DatasheetGearbox) -> BacklashModel:
    """The datasheet's backlash as homing's dead zone (B1, output-referred gap), for backlash.py's forward and inverse
    functions; B0 when no backlash is stated. The ladder's M4.drivetrain adds torsional_stiffness on top (B2)."""
    gap = getattr(gearbox, "backlash", None)
    return BacklashModel("B1", gap_rad=gap) if gap else BacklashModel()


__all__ = ["CoulombViscousGearbox", "DatasheetGearbox", "GEARBOX_MODELS", "GearboxModel", "IdealGearbox",
           "NOT_RUNNABLE", "backlash_model", "gearbox_torque", "input_torque_for", "output_speed", "reflected_inertia"]
