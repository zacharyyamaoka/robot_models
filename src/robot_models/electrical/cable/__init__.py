"""Cables: insulated copper conductors carrying power, motor phases or a signal. The type's model ladder (resistance,
loop inductance, conductor heating) is `ladder.py`; `Cable` runs its rungs; one constructor per kind is `kinds.py`.
"""

from robot_models.electrical.cable.cable import Cable
from robot_models.electrical.cable.kinds import (
    can_fd_pair,
    ethernet_100base_tx,
    motor_phase,
    power_pair,
    thermistor_pair,
    usb2,
)
from robot_models.electrical.cable.signal_limit import SignalLimit

__all__ = ["Cable", "SignalLimit", "can_fd_pair", "ethernet_100base_tx", "motor_phase", "power_pair",
           "thermistor_pair", "usb2"]
