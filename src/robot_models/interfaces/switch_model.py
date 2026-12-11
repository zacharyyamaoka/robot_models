"""The INNER seam of a switch: the contract between a relay's firmware twin and the switch model under it.

    from robot_msgs.control import SwitchCommand, SwitchSettings
    from robot_models.interfaces.signatures import SteppedSwitch
    from robot_models.interfaces.switch_model import SWITCH_MODEL

    lamps = SteppedSwitch(switching=SwitchSettings(watchdog_timeout=1.0), name="lamps")
    print(lamps(SwitchCommand(name=("lamps",), on=True), dt_s=0.1).on)   # True
    print(lamps(None, dt_s=1.0).on)                                       # False: a second with no command
    print(SWITCH_MODEL.key, SWITCH_MODEL.command_type.__name__)           # switch_model SwitchCommand

| | outside (robot_drivers' switch/light) | inside (SWITCH_MODEL) |
|---|---|---|
| read() | SwitchState | SwitchState |
| command() | SwitchCommand | SwitchCommand, or None on a stepped tick with no command |
| settings | SwitchSettings (the board's watchdog) | SwitchSettings (the model's watchdog) |
| utilities | check_comms, reset, identify | check_comms, reset |

Derived from the typed function `signatures.switch_model` (docs/peps/0013); the model is `signatures.SteppedSwitch`.
The outside and inside share their messages: a relay's firmware adds a transport, not a different physics.
"""

from __future__ import annotations

from typing import Protocol, runtime_checkable

from robot_msgs.control import SwitchCommand, SwitchSettings, SwitchState

from robot_models.interfaces.core import Part
from robot_models.interfaces.signatures import SWITCH_MODEL_UTILITIES, SteppedSwitch, contract_from_signature, switch_model


@runtime_checkable
class SwitchModelPart(Part, Protocol):
    def read(self) -> SwitchState: ...

    def command(self, command: SwitchCommand) -> None: ...

    def settings(self) -> SwitchSettings: ...

    def configure(self, changes: SwitchSettings) -> SwitchSettings: ...


UTILITIES = SWITCH_MODEL_UTILITIES
SWITCH_MODEL = contract_from_signature(switch_model, protocol=SwitchModelPart)

__all__ = ["SWITCH_MODEL", "SteppedSwitch", "SwitchModelPart", "UTILITIES"]
