"""One constructor per cable kind: a power pair, motor phases, a CAN FD pair, a thermistor pair, USB 2.0, 100BASE-TX.

Each takes the gauge (AWG), the length and the insulation from your wire's datasheet; nothing about the insulation is
assumed for you. Conductor counts are the kind's own: a USB 2.0 cable's VBUS, GND, D+ and D−; Ethernet's four pairs.
"""

from __future__ import annotations

from robot_models.electrical.cable.cable import Cable
from robot_models.electrical.cable.gauge import awg_cross_section


def _cable(kind: str, conductors: int, loaded: int, twisted: bool, name: str, awg: int, length: float,
           insulation_thickness: float, insulation_temperature_rating: float, **more) -> Cable:
    more.setdefault("current_carrying_conductors", loaded)
    return Cable(name=name, kind=kind, conductor_count=conductors, cross_section=awg_cross_section(awg),
                 length=length, insulation_thickness=insulation_thickness,
                 insulation_temperature_rating=insulation_temperature_rating, awg=awg, twisted=twisted, **more)


def power_pair(name: str, *, awg: int, length: float, insulation_thickness: float,
               insulation_temperature_rating: float, **more) -> Cable:
    """A supply's + and − conductors: both carry the load current."""
    return _cable("power_pair", 2, 2, False, name, awg, length, insulation_thickness, insulation_temperature_rating,
                  **more)


def motor_phase(name: str, *, awg: int, length: float, insulation_thickness: float,
                insulation_temperature_rating: float, **more) -> Cable:
    """A brushless motor's three phase conductors, all three loaded."""
    return _cable("motor_phase", 3, 3, False, name, awg, length, insulation_thickness, insulation_temperature_rating,
                  **more)


def can_fd_pair(name: str, *, awg: int, length: float, insulation_thickness: float,
                insulation_temperature_rating: float, **more) -> Cable:
    """CAN_H and CAN_L, twisted; its length limit is read at the bus's arbitration bit rate."""
    return _cable("can_fd_pair", 2, 1, True, name, awg, length, insulation_thickness,
                  insulation_temperature_rating, **more)


def thermistor_pair(name: str, *, awg: int, length: float, insulation_thickness: float,
                    insulation_temperature_rating: float, **more) -> Cable:
    """A thermistor's two leads: microamps, so only their resistance (an offset in the reading) matters."""
    return _cable("thermistor_pair", 2, 1, False, name, awg, length, insulation_thickness,
                  insulation_temperature_rating, **more)


def usb2(name: str, *, awg: int, length: float, insulation_thickness: float,
         insulation_temperature_rating: float, **more) -> Cable:
    """A USB 2.0 cable: VBUS and GND (loaded) and the D+/D− twisted pair."""
    return _cable("usb2", 4, 2, True, name, awg, length, insulation_thickness, insulation_temperature_rating, **more)


def ethernet_100base_tx(name: str, *, awg: int, length: float, insulation_thickness: float,
                        insulation_temperature_rating: float, **more) -> Cable:
    """A twisted-pair Ethernet cable: four pairs, two of them used by 100BASE-TX."""
    return _cable("ethernet_100base_tx", 8, 1, True, name, awg, length, insulation_thickness,
                  insulation_temperature_rating, **more)
