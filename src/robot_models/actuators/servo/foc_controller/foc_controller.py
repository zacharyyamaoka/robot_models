"""FocController: the parameters of a field-oriented-control (FOC) drive board, in SI.

Two groups. The datasheet fields a drive board's maker states (supply range, phase currents, PWM rate, mass), bound
from a part's datasheet assembled free form in robotparts (robotparts PEP 0012, revised 2026-12-10) by
`FocController.from_part(datasheet)`. And the foc_controller ladder's M1.delay_loop and M2.ceiling_heat names
(ladder.py), spelled as the ladder spells them, so a value a bench measured or a fit found binds to the same field;
makers rarely state these, so from a datasheet they are usually None.

    from robot_models.actuators.servo.foc_controller.foc_controller import FocController
    drive = FocController(voltage_min=10.0, voltage_max=44.0, max_phase_current=100.0)
    print(drive.max_phase_current, drive.command_latency)   # 100.0 None

Names: `max_phase_current` matches BldcMotor's (the catalogue's motor name); a part file that says `peak_phase_current`
instead binds with `mapping={"max_phase_current": "peak_phase_current"}`.
"""

from __future__ import annotations

from dataclasses import dataclass

from ....part_parameters import Field, PartParameters
from ....units import CURRENT, FRACTION, MASS, POWER, VOLTAGE

# WHY local unit families, not robot_models.units: units.py is shared with peer lanes and holds the registry's
# families; these three are only this type's so far. Each SI spelling (factor 1) comes first, as the ladder reads it.
TIME = {"s": 1.0, "ms": 1e-3, "µs": 1e-6}
FREQUENCY = {"Hz": 1.0, "kHz": 1e3}
THERMAL_RESISTANCE = {"K/W": 1.0}


@dataclass(frozen=True)
class FocController(PartParameters):
    """A drive board's parameters. One SI number per field, or None when nothing states it."""

    # --- datasheet: what a drive board's maker states ---
    voltage_min: float | None = Field(VOLTAGE, "Lowest supply (bus) voltage the board is rated for.", positive=True)
    voltage_max: float | None = Field(VOLTAGE, "Highest supply (bus) voltage the board is rated for.", positive=True)
    nominal_voltage: float | None = Field(VOLTAGE, "Nominal supply voltage.", positive=True)
    max_phase_current: float | None = Field(CURRENT, "Peak phase current the board can drive (catalogue name, as "
                                            "BldcMotor's).", positive=True)
    continuous_phase_current: float | None = Field(CURRENT, "Phase current the board sustains without added cooling "
                                                   "(catalogue name).", positive=True)
    peak_power: float | None = Field(POWER, "Peak electrical power the board passes (catalogue name); its derating "
                                     "with voltage and PWM rate stays in the source's note.", positive=True)
    pwm_frequency: float | None = Field(FREQUENCY, "PWM switching frequency the board runs at.", positive=True)
    mass: float | None = Field(MASS, "Mass as sold.", positive=True)

    # --- ladder M1.delay_loop: the command's path to the current ---
    command_latency: float | None = Field(TIME, "Time from a command reaching the drive to its first response: the "
                                          "transport delay before the current loop.", positive=True)
    current_loop_bandwidth: float | None = Field(FREQUENCY, "The drive's closed-loop current (torque) bandwidth: the "
                                                 "corner of its first-order current loop.", positive=True)
    torque_scale: float | None = Field(FRACTION, "Torque the drive delivers over the torque it was commanded: its "
                                       "torque-constant calibration error.", positive=True)

    # --- ladder M2.ceiling_heat: what the bus can supply and what the board does with the losses ---
    voltage_available: float | None = Field(VOLTAGE, "The largest phase voltage the drive can apply: its bus voltage "
                                             "times its modulation limit.", positive=True)
    board_thermal_resistance: float | None = Field(THERMAL_RESISTANCE, "The board's temperature rise per watt it "
                                                   "dissipates.", positive=True)
    board_thermal_time_constant: float | None = Field(TIME, "Time constant of the board temperature's first-order "
                                                      "rise.", positive=True)


__all__ = ["FocController"]
