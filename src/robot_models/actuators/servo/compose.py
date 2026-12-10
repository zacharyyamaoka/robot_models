"""`compose_servo(motor, gearbox, drive=None)`: one nominal integrated servo from the datasheets of its parts.

A joint built from a bare motor, a reducer bought on its own and a drive board has no servo datasheet; this composes
one, in the existing `IntegratedServo`
parameters, so the servo family's M1 rung reads it like a servo sold as one SKU.

    from robot_models import IntegratedServo as ServoFamily
    from robot_models.actuators.servo import BldcMotor, Gearbox
    from robot_models.actuators.servo.compose import compose_servo

    motor = BldcMotor(peak_torque=1.28, rated_torque=0.64, max_output_speed=335.1, rotor_inertia=0.32e-4)
    gearbox = Gearbox(gear_ratio=10, efficiency=0.97, peak_torque=18.0, gearbox_input_inertia=0.13e-4)
    servo = compose_servo(motor, gearbox)
    print(round(servo.output_inertia, 6), round(servo.peak_torque, 3), round(servo.max_output_speed, 2))
    # 0.0045 12.416 33.51

    m1 = ServoFamily.m1.datasheet.from_part(servo)   # the family's M1.datasheet rung, bound from it

Never invents: a derived field whose needed input is None is None. A limit (a torque cap, a supply range, a current)
is the tightest of the limits that ARE stated; it is None only when the quantity it limits is unstated.
"""

from __future__ import annotations

from .bldc.bldc_motor import BldcMotor
from .foc_controller.foc_controller import FocController
from .gearbox.gearbox import Gearbox
from .integrated_servo import IntegratedServo


def _tightest(value: float | None, *limits: float | None, keep=min) -> float | None:
    """`value` narrowed by every stated limit (`keep=min` for a ceiling, `max` for a floor); None when value is."""
    if value is None:
        return None
    stated = [limit for limit in limits if limit is not None]
    return keep([value, *stated])


def _shared_limit(*limits: float | None, keep=min) -> float | None:
    """The limit every part accepts: the tightest of the STATED limits (`keep=min` for a ceiling, `max` for a floor),
    None only when no part states one.

    WHY not `_tightest`: a supply range or a current rating is a limit on every side, not a value narrowed by caps.
    A motor that states no supply range still runs only inside its drive's, so the drive's range is the servo's
    (found composing a joint whose motor states no range and whose drive states 10-44 V: the servo had none).
    """
    stated = [limit for limit in limits if limit is not None]
    return keep(stated) if stated else None

def _times(*factors: float | None) -> float | None:
    """The product of the factors, or None when any is None."""
    product = 1.0
    for factor in factors:
        if factor is None:
            return None
        product *= factor
    return product


def _sum(*terms: float | None) -> float | None:
    """The sum of the terms, or None when any is None (a total with an unknown term is unknown)."""
    return None if any(term is None for term in terms) else sum(terms)


def output_inertia(motor: BldcMotor, gearbox: Gearbox) -> float | None:
    """The servo's own inertia at its output [kg·m²]:

        output_inertia = (rotor_inertia + gearbox_input_inertia) · gear_ratio²

    Both inertias are on the input (rotor) side, so the reducer reflects them by its ratio squared (kinetic energy
    ½·J·ω², with ω_rotor = gear_ratio·ω_output). None unless all three are stated.
    """
    rotor_side = _sum(motor.rotor_inertia, gearbox.gearbox_input_inertia)
    ratio = gearbox.gear_ratio
    return _times(rotor_side, ratio, ratio)


def output_torque(motor_torque: float | None, gearbox: Gearbox, gearbox_limit: float | None,
                  drive_torque: float | None = None) -> float | None:
    """A torque at the servo's output [N·m]:

        output_torque = min(motor_torque · gear_ratio · efficiency, gearbox_limit, drive_torque)

    the motor's torque carried through the reducer, capped by what the reducer and the drive allow. A cap that is
    not stated drops out of the min; the motor's term needs motor_torque and gear_ratio, else None.
    WHY efficiency 1 when unstated: the min must not drop the motor's term for a missing efficiency, and 1 is the
    upper bound of power out over power in (an ideal reducer), so the result is a ceiling, never a lowered guess.
    """
    efficiency = 1.0 if gearbox.efficiency is None else gearbox.efficiency
    through = _times(motor_torque, gearbox.gear_ratio, efficiency)
    return _tightest(through, gearbox_limit, drive_torque)


def output_speed(motor_speed: float | None, gearbox: Gearbox) -> float | None:
    """A speed at the servo's output [rad/s]: output_speed = motor_speed / gear_ratio. None unless both are stated."""
    if motor_speed is None or gearbox.gear_ratio is None:
        return None
    return motor_speed / gearbox.gear_ratio


def drive_torque_ceiling(motor: BldcMotor, gearbox: Gearbox, drive: FocController | None) -> float | None:
    """The output torque the drive's peak current allows [N·m]:

        drive_torque = kt · drive.max_phase_current · gear_ratio · efficiency

    kt is the motor's rotor torque per ampere of phase-current amplitude. None (no cap) without a drive, or when kt,
    the drive's current or the ratio is unstated. Efficiency as in `output_torque` (1 when unstated).
    """
    if drive is None:
        return None
    efficiency = 1.0 if gearbox.efficiency is None else gearbox.efficiency
    return _times(motor.kt, drive.max_phase_current, gearbox.gear_ratio, efficiency)


def compose_servo(motor: BldcMotor, gearbox: Gearbox, drive: FocController | None = None) -> IntegratedServo:
    """One nominal `IntegratedServo` (the parameters the family's M1.datasheet rung reads) from a motor, a reducer
    and, optionally, a drive board. Every field, with its formula:

    - gear_ratio, backlash, efficiency, gearbox_input_inertia, max_axial_load, max_radial_load: the gearbox's.
    - output_inertia = (rotor_inertia + gearbox_input_inertia) · gear_ratio² (`output_inertia`).
    - peak_torque = min(motor.peak_torque · gear_ratio · efficiency, gearbox.peak_torque,
      kt · drive.max_phase_current · gear_ratio · efficiency) (`output_torque`, `drive_torque_ceiling`).
    - rated_torque = min(motor.rated_torque · gear_ratio · efficiency, gearbox.rated_torque, gearbox.peak_torque).
    - max_output_speed, rated_speed = the motor's / gear_ratio (`output_speed`).
    - rated_power = motor.rated_power · efficiency (mechanical power out of the reducer; efficiency 1 when unstated,
      as for torque: a ceiling).
    - kv, kt, back_emf_constant, resistance_line_to_line, inductance_line_to_line, pole_pairs, rotor_inertia,
      encoder_lines, encoder_bits: the motor's, as is (IntegratedServo keeps them on the rotor).
    - nominal_voltage: the motor's. voltage_min = max(motor's, drive's); voltage_max = min(motor's, drive's).
    - max_phase_current = min(motor's, drive.max_phase_current);
      rated_phase_current = min(motor's, drive.continuous_phase_current).
      Each over the parts that state it: the drive's alone when the motor states none, and the reverse
      (`_shared_limit`).
    - mass = motor.mass + gearbox.mass (+ drive.mass with a drive); None when any is unstated.
    - None: coulomb_friction, viscous_friction, torque_ripple (WHY: the reducer's own losses are unstated, and the
      motor's reflected alone would understate the servo's), and the housing dimensions (outer_diameter,
      axial_length, flange_size, body_length, shaft_diameter: the assembly's, which no part states).
    """
    drive_ceiling = drive_torque_ceiling(motor, gearbox, drive)
    with_drive = drive or FocController()
    efficiency = gearbox.efficiency
    return IntegratedServo(
        # the reducer's own
        gear_ratio=gearbox.gear_ratio,
        backlash=gearbox.backlash,
        efficiency=efficiency,
        gearbox_input_inertia=gearbox.gearbox_input_inertia,
        max_axial_load=gearbox.max_axial_load,
        max_radial_load=gearbox.max_radial_load,
        # at the output
        output_inertia=output_inertia(motor, gearbox),
        peak_torque=output_torque(motor.peak_torque, gearbox, gearbox.peak_torque, drive_ceiling),
        # WHY the gearbox's peak also caps rated: a continuous torque above the reducer's peak cannot be continuous
        rated_torque=output_torque(motor.rated_torque, gearbox, gearbox.rated_torque, gearbox.peak_torque),
        max_output_speed=output_speed(motor.max_output_speed, gearbox),
        rated_speed=output_speed(motor.rated_speed, gearbox),
        rated_power=_times(motor.rated_power, 1.0 if efficiency is None else efficiency),
        # on the rotor, as IntegratedServo defines them
        kv=motor.kv,
        kt=motor.kt,
        back_emf_constant=motor.back_emf_constant,
        resistance_line_to_line=motor.resistance_line_to_line,
        inductance_line_to_line=motor.inductance_line_to_line,
        pole_pairs=motor.pole_pairs,
        rotor_inertia=motor.rotor_inertia,
        encoder_lines=motor.encoder_lines,
        encoder_bits=motor.encoder_bits,
        # supply and currents: the range both the motor and the drive accept
        nominal_voltage=motor.nominal_voltage,
        voltage_min=_shared_limit(motor.voltage_min, with_drive.voltage_min, keep=max),
        voltage_max=_shared_limit(motor.voltage_max, with_drive.voltage_max),
        max_phase_current=_shared_limit(motor.max_phase_current, with_drive.max_phase_current),
        rated_phase_current=_shared_limit(motor.rated_phase_current, with_drive.continuous_phase_current),
        mass=_sum(motor.mass, gearbox.mass, *((drive.mass,) if drive is not None else ())),
    )


__all__ = ["compose_servo", "drive_torque_ceiling", "output_inertia", "output_speed", "output_torque"]
