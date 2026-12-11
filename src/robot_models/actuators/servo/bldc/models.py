"""The bare motor's runnable rungs: phase current in, shaft torque out, each rung built from the part on its own.

A motor is a PASSIVE part: in use it is always driven by an active one (the FOC drive sets its current), so these are
the functions that drive's model calls, and during development they run alone, straight from a datasheet:

    M0.ideal            τ = kt·i;  e_ll = √3·(kt/1.5)·ω (line-to-line peak back-EMF, the M5.dcmotor convention)
    M1.datasheet        τ = kt·i − (coulomb_friction·sign(ω) + viscous_friction·ω), each term 0 when unstated
    M2.coulomb_viscous  the same, both friction terms needed
    M3.stribeck         τ = kt·i − ((Fc + (Fs − Fc)·exp(−(|ω|/ωs)^δ))·sign(ω) + b·ω)

i is the phase-current amplitude [A] (the q-axis current a FOC drive commands), ω the shaft speed [rad/s], τ the shaft
torque [N·m]; a bare motor's output is its shaft. Every function takes numpy arrays or floats.

    from robot_models.actuators.servo.bldc.models import IdealMotor, motor_torque, back_emf
    motor = IdealMotor.from_part(datasheet)          # a robotparts datasheet, or a BldcMotor already bound
    motor_torque(motor, 5.0)                         # N·m at 5 A
    IdealMotor.missing(datasheet)                    # what this rung needs that the datasheet does not state

Switching rungs by name: `MOTOR_MODELS["M2.coulomb_viscous"].from_part(datasheet)`, keys = the ladder's (`LADDER.keys`).

WHY current in, not torque (Zach, Daily Note 2026-12-11, "JMC motor end to end"): "the physical model for an FOC driver
I think should actually be Current in... the driver cannot directly control torque right? in the simplest then model
you find torque by just multiple by its torque constant but I think you can do much more complex things". So every rung
here takes the current; τ = kt·i is only M0's answer, and richer rungs (saturation, ripple, temperature) replace it
behind the same signature.

Not runnable here: M4.ripple, M5.dcmotor and above (`NOT_RUNNABLE` says why); the servo family steps M4 and runs
M5.dcmotor as MuJoCo's own DC motor (joint_models.py, mujoco_world.py).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, fields
from typing import Any, ClassVar

import numpy as np

from .bldc_motor import BldcMotor
from .ladder import LADDER

# WHY 1.5 and √3 (the ladder's M5.dcmotor WHY, word for word in meaning): kt is per phase-current AMPLITUDE, so
# τ = (3/2)·λ·i and the per-phase EMF amplitude is λ·ω = (kt/1.5)·ω; line to line on a wye winding is √3 times that.
PHASE_EMF_PER_KT = 1.0 / 1.5
LINE_TO_LINE = math.sqrt(3.0)


def _bound(source: Any) -> BldcMotor:
    """A BldcMotor: `source` itself, or a robotparts datasheet bound through `BldcMotor.from_part`."""
    return source if isinstance(source, BldcMotor) else BldcMotor.from_part(source)


class _Rung:
    """from_part / missing for every rung dataclass below: the rung's needs are the LADDER's, never re-typed here."""

    rung: ClassVar[str]

    @classmethod
    def missing(cls, source: Any) -> list[str]:
        """The parameters this rung NEEDS (the ladder's `parameters(rung)`) that `source` does not state."""
        motor = _bound(source)
        return [name for name in LADDER.parameters(cls.rung) if getattr(motor, name, None) is None]

    @classmethod
    def from_part(cls, source: Any):
        """This rung from a robotparts datasheet (or a bound `BldcMotor`); refuses, naming what is missing, when the
        datasheet does not state every parameter the rung needs. Optional terms unstated stay None."""
        motor = _bound(source)
        missing = cls.missing(motor)
        if missing:
            raise ValueError(f"bldc_motor {cls.rung} needs {', '.join(missing)}: the datasheet does not state "
                             f"{'it' if len(missing) == 1 else 'them'}")
        return cls(**{f.name: getattr(motor, f.name) for f in fields(cls)})


@dataclass(frozen=True)
class IdealMotor(_Rung):
    """M0.ideal: an ideal torque source, τ = kt·i, on the rotor inertia."""

    rung: ClassVar[str] = "M0.ideal"
    kt: float
    rotor_inertia: float


@dataclass(frozen=True)
class DatasheetMotor(_Rung):
    """M1.datasheet: M0 less the stated bearing friction (none stated is none applied)."""

    rung: ClassVar[str] = "M1.datasheet"
    kt: float
    rotor_inertia: float
    coulomb_friction: float | None = None
    viscous_friction: float | None = None


@dataclass(frozen=True)
class CoulombViscousMotor(_Rung):
    """M2.coulomb_viscous: M0 less Coulomb and viscous bearing friction, both needed."""

    rung: ClassVar[str] = "M2.coulomb_viscous"
    kt: float
    rotor_inertia: float
    coulomb_friction: float
    viscous_friction: float


@dataclass(frozen=True)
class StribeckMotor(_Rung):
    """M3.stribeck: M2 with breakaway friction falling to Coulomb with shaft speed."""

    rung: ClassVar[str] = "M3.stribeck"
    kt: float
    rotor_inertia: float
    coulomb_friction: float
    viscous_friction: float
    breakaway_torque: float
    stribeck_velocity: float
    stribeck_exponent: float = 2.0
    # WHY no datasheet path: BldcMotor holds no Stribeck fields (no maker states them), so from_part always refuses
    # here, naming breakaway_torque and stribeck_velocity; a fit or a hand-built instance reaches this rung.


MotorModel = IdealMotor | DatasheetMotor | CoulombViscousMotor | StribeckMotor

MOTOR_MODELS: dict[str, type] = {model.rung: model for model in (IdealMotor, DatasheetMotor, CoulombViscousMotor,
                                                                   StribeckMotor)}
"""{ladder rung key: the rung's dataclass}: pick a rung by name. WHY derived from each class's `rung` and checked against
the ladder below, not a list of its own: the ladder is the one registry of rung names (PEP 0004)."""

NOT_RUNNABLE = {
    "M4.ripple": "steps as the integrated servo's M4.ripple (joint_models.STEPPABLE); no shaft-only code here",
    "M5.dcmotor": "MuJoCo's own DC-motor electrics (mujoco_world.py); `phase_voltage` runs its electrical half",
    "M5.wear": "a parameter schedule on M5.dcmotor",
    "M6.residual": "a fitted residual: needs a rig log",
    "M7.learned": "a fitted network: needs a rig log",
}

if set(MOTOR_MODELS) | set(NOT_RUNNABLE) != set(LADDER.keys):  # pragma: no cover - a ladder edit lands here first
    raise AssertionError(f"bldc models drifted from the ladder: {sorted(set(LADDER.keys) ^ (set(MOTOR_MODELS) | set(NOT_RUNNABLE)))}")


# --- the rungs as pure functions -------------------------------------------------------------------------------------


def friction_torque(motor: MotorModel, speed_rad_s: Any) -> Any:
    """M1.datasheet, M2.coulomb_viscous, M3.stribeck: the bearing friction torque [N·m] at shaft speed ω; 0 on M0.

    sign(0) = 0: at rest the friction is whatever holds the shaft, which a joint integrator decides (joint_models.py),
    not this function."""
    speed = np.asarray(speed_rad_s, dtype=float)
    coulomb = getattr(motor, "coulomb_friction", None) or 0.0
    viscous = getattr(motor, "viscous_friction", None) or 0.0
    level = coulomb
    if isinstance(motor, StribeckMotor):
        level = coulomb + (motor.breakaway_torque - coulomb) * np.exp(
            -(np.abs(speed) / motor.stribeck_velocity) ** motor.stribeck_exponent)
    result = level * np.sign(speed) + viscous * speed
    return float(result) if np.ndim(result) == 0 else result


def motor_torque(motor: MotorModel, current_a: Any, rotor_velocity_rad_s: Any = 0.0) -> Any:
    """M0.ideal, M1.datasheet, M2.coulomb_viscous, M3.stribeck: rotor (shaft) torque [N·m] = kt·i − friction(ω).

    `current_a` is the phase-current amplitude (the q-axis current the drive commands). The signature is PEP 0015's
    `motor_torque(params, current, rotor_velocity)`."""
    torque = motor.kt * np.asarray(current_a, dtype=float) - friction_torque(motor, rotor_velocity_rad_s)
    return float(torque) if np.ndim(torque) == 0 else torque


def current_for_torque(motor: MotorModel, torque_nm: Any, speed_rad_s: Any = 0.0) -> Any:
    """M0.ideal, M1.datasheet, M2.coulomb_viscous, M3.stribeck: the inverse of `motor_torque`, the current [A] that
    gives `torque_nm` at the shaft while turning at ω: i = (τ + friction(ω))/kt. What a feedforward asks."""
    current = (np.asarray(torque_nm, dtype=float) + friction_torque(motor, speed_rad_s)) / motor.kt
    return float(current) if np.ndim(current) == 0 else current


def back_emf(motor: MotorModel, speed_rad_s: Any) -> Any:
    """M0.ideal: the line-to-line PEAK back-EMF [V] at shaft speed ω, √3·(kt/1.5)·ω, from kt alone.

    WHY from kt and not back_emf_constant: a datasheet's back_emf_constant leaves rms-or-peak unsaid (the ladder's
    M5.dcmotor WHY), while kt has one convention; power balance (3/2)·e_phase·i = τ·ω then fixes the EMF."""
    emf = LINE_TO_LINE * PHASE_EMF_PER_KT * motor.kt * np.asarray(speed_rad_s, dtype=float)
    return float(emf) if np.ndim(emf) == 0 else emf


def phase_voltage(motor: MotorModel, resistance_line_to_line: float, current_a: Any, speed_rad_s: Any,
                  current_rate_a_s: Any = 0.0, inductance_line_to_line: float = 0.0) -> Any:
    """Per-phase voltage amplitude [V] a drive must apply on a wye winding.

    The electrical half of the ladder's M5.dcmotor equation, V = (R_ll/2)·i + (L_ll/2)·di/dt + (kt/1.5)·ω, without its
    heat (thermal terms) and without dq cross-coupling: enough for a headroom check against a bus voltage, not a
    current-loop model."""
    current = np.asarray(current_a, dtype=float)
    volts = (resistance_line_to_line / 2.0) * current + (inductance_line_to_line / 2.0) * np.asarray(
        current_rate_a_s, dtype=float) + PHASE_EMF_PER_KT * motor.kt * np.asarray(speed_rad_s, dtype=float)
    return float(volts) if np.ndim(volts) == 0 else volts


def kt_from_rms(kt_per_ampere_rms: float) -> float:
    """A torque constant stated per ampere RMS, as kt [N·m/A] per ampere of AMPLITUDE: ÷ √2.

    The registry's kt rule ("A source quoting torque per RMS ampere is divided by sqrt(2), with its definition cited")
    as a function, so a part's estimate of it can be checked against its stated figure (JMC 60ASM200: 0.09 → 0.0636)."""
    return kt_per_ampere_rms / math.sqrt(2.0)


def kv_from_back_emf_rms(back_emf_line_to_line_rms: float) -> float:
    """kv [rad/(s·V)] from a line-to-line RMS back-EMF constant [V·s/rad]: kv = 1/(√2·ke_rms), the registry's kv being
    per volt of line-to-line PEAK back-EMF (JMC 60ASM200: 5.5 V/krpm rms → 128.6 rpm/V)."""
    return 1.0 / (math.sqrt(2.0) * back_emf_line_to_line_rms)


__all__ = ["CoulombViscousMotor", "DatasheetMotor", "IdealMotor", "MOTOR_MODELS", "MotorModel", "NOT_RUNNABLE",
           "StribeckMotor", "back_emf", "current_for_torque", "friction_torque", "kt_from_rms", "kv_from_back_emf_rms",
           "phase_voltage", "motor_torque"]
