"""`with_drive(servo, drive)`: an integrated servo sold as one SKU, slotted onto the drive board that runs it.

`compose_servo(motor, gearbox, drive)` builds a joint from three parts bought separately. Many joints are two: a motor
with its reducer in one housing (an `IntegratedServo` datasheet) and a drive board bought on its own (a
`FocController` datasheet). This narrows the servo by what the drive allows, so the
servo family's rungs and a driver's config read one set of parameters for the station as wired:

    from robot_models import IntegratedServo as ServoFamily
    from robot_models.actuators.servo import IntegratedServo
    from robot_models.actuators.servo.compose_drive import with_drive
    from robot_models.actuators.servo.foc_controller.foc_controller import FocController

    servo = IntegratedServo(gear_ratio=10.0, kt=0.062, rotor_inertia=1.4e-5, peak_torque=3.47, max_phase_current=5.6,
                            voltage_min=12.0, voltage_max=36.0)
    drive = FocController(voltage_min=10.0, voltage_max=51.0, max_phase_current=20.0, continuous_phase_current=5.0)
    station = with_drive(servo, drive)
    print(station.max_phase_current, station.voltage_min, station.voltage_max, round(station.output_inertia, 6))
    # 5.6 12.0 36.0 0.0014
    joint = ServoFamily["M1.datasheet"].from_part(station).joint_model()   # a ServoJointModel

WHY (Zach, Daily Note 2026-12-11): "an integrated servo is like a very small robotdescription where we have put 3 parts
together" — `JointModel.from_servo_part()` is this: parts slotted together (`compose_servo` for three, `with_drive` for
a servo + its board), then a rung of the family by name. robot_models never imports a driver; a vendor driver reads the
result into its board's config.

Never invents, as `compose_servo`: a limit is the tightest of the limits that ARE stated; a derived value whose needed
input is None stays None. Helpers are compose.py's, imported, so the two compositions cannot drift apart.
"""

from __future__ import annotations

from dataclasses import replace

from .compose import _shared_limit, _sum, _tightest, _times
from .foc_controller.foc_controller import FocController
from .integrated_servo import IntegratedServo


def servo_output_inertia(servo: IntegratedServo) -> float | None:
    """The servo's inertia at its output [kg·m²]: the stated `output_inertia`, else

        output_inertia = (rotor_inertia + gearbox_input_inertia) · gear_ratio²

    (the rotor-side inertia reflected through the reducer, as compose.py's `output_inertia`). None unless rotor_inertia
    and gear_ratio are stated.

    WHY gearbox_input_inertia only when stated (unlike compose.py, where a missing term makes the total None): an
    integrated servo's datasheet states one rotor-side inertia for what spins with the rotor and rarely splits the
    reducer out (a planetary gearmotor's sheet often states rotor_inertia only). Leaving the reducer out gives a floor on the true inertia from
    stated numbers alone; requiring it would leave every such servo without the one value every joint rung needs.
    """
    if servo.output_inertia is not None:
        return servo.output_inertia
    if servo.rotor_inertia is None:
        return None
    rotor_side = servo.rotor_inertia + (servo.gearbox_input_inertia or 0.0)
    return _times(rotor_side, servo.gear_ratio, servo.gear_ratio)


def drive_torque_ceiling(servo: IntegratedServo, drive: FocController) -> float | None:
    """The output torque the drive's peak current allows [N·m]:

        drive_torque = kt · drive.max_phase_current · gear_ratio · efficiency

    as compose.py's `drive_torque_ceiling`, with kt and the ratio read from the servo (kt on the rotor, as
    IntegratedServo defines it). Efficiency 1 when unstated: a ceiling, never a lowered guess. None when kt, the drive's
    current or the ratio is unstated.
    """
    efficiency = 1.0 if servo.efficiency is None else servo.efficiency
    return _times(servo.kt, drive.max_phase_current, servo.gear_ratio, efficiency)


def with_drive(servo: IntegratedServo, drive: FocController) -> IntegratedServo:
    """The servo as run by `drive`: a new `IntegratedServo` (the servo is not changed). Every field is the servo's,
    except:

    - voltage_min = max(servo's, drive's); voltage_max = min(servo's, drive's): the supply both accept.
    - max_phase_current = min(servo's, drive.max_phase_current);
      rated_phase_current = min(servo's, drive.continuous_phase_current). Each over the parts that state it.
    - peak_torque = min(servo.peak_torque, kt · drive.max_phase_current · gear_ratio · efficiency)
      (`drive_torque_ceiling`); None when the servo states no peak torque.
    - output_inertia = the servo's, else derived (`servo_output_inertia`).
    - mass = servo.mass + drive.mass (the station as wired); None when either is unstated.
    - nominal_voltage: the servo's, else the drive's.
    """
    return replace(
        servo,
        voltage_min=_shared_limit(servo.voltage_min, drive.voltage_min, keep=max),
        voltage_max=_shared_limit(servo.voltage_max, drive.voltage_max),
        max_phase_current=_shared_limit(servo.max_phase_current, drive.max_phase_current),
        rated_phase_current=_shared_limit(servo.rated_phase_current, drive.continuous_phase_current),
        peak_torque=_tightest(servo.peak_torque, drive_torque_ceiling(servo, drive)),
        output_inertia=servo_output_inertia(servo),
        mass=_sum(servo.mass, drive.mass),
        nominal_voltage=servo.nominal_voltage if servo.nominal_voltage is not None else drive.nominal_voltage,
    )


__all__ = ["drive_torque_ceiling", "servo_output_inertia", "with_drive"]
