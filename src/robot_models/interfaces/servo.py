"""The servo's outside: one joint, `ServoCommand` in, `ServoState` out, on any maker and any backend.

    from robot_models.interfaces import IdealServo, ServoSettings
    servo = IdealServo("hinge")
    servo.read()                                   # ServoState named ("hinge",)
    servo.configure(ServoSettings(max_effort=2.0)) # ServoSettings read back
    servo.run("identify")                          # Identify (wiggle): +-5 deg, three cycles, back where it started

A servo is one joint (an arm is a tree of servos: P1, not this contract). Its `read()` names exactly `(servo.name,)`;
`command()` takes a robot_msgs `ServoCommand` naming exactly that joint (anything else is refused with ValueError,
nothing sent). A simulated servo advances one `period_s` per `command()`, never on `read()`.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol, runtime_checkable

from robot_msgs.control import ServoCommand, ServoState

from robot_models.interfaces.core import Contract, Part, Utility, finite_or_none


@dataclass(frozen=True, kw_only=True)
class ServoSettings:
    """The knobs every servo board has, SI. None = not supported (read) / leave as is (configure).

    - `max_effort`: N.m, the cap on the board's output when a command names none (moteus `servo.max_current_A` x Kt).
    - `max_velocity`: rad/s, the board's velocity limit.
    - `watchdog_timeout`: s, how long the board holds a command before it stops on its own.
    """

    max_effort: float | None = None
    max_velocity: float | None = None
    watchdog_timeout: float | None = None

    def __post_init__(self) -> None:
        for name in ("max_effort", "max_velocity", "watchdog_timeout"):
            object.__setattr__(self, name, finite_or_none("ServoSettings", name, getattr(self, name), positive=True))


@runtime_checkable
class Servo(Part, Protocol):
    def read(self) -> ServoState: ...

    def command(self, command: ServoCommand) -> None: ...

    def settings(self) -> ServoSettings: ...

    def configure(self, changes: ServoSettings) -> ServoSettings: ...


CHECK_COMMS = Utility("check_comms", "Check communication", "read it once and report the joint that answered and how fast",
                      "query")
RESET = Utility("reset", "Reset…", "restart it: live settings return to the stored ones, the joint stops", "interrupts")
IDENTIFY = Utility("identify", "Identify (wiggle)", "a slow +-5 deg wiggle about where it is, three cycles at ~1 Hz, then "
                   "hold where it started", "moves")
UTILITIES = (CHECK_COMMS, RESET, IDENTIFY)

SERVO = Contract("servo", Servo, ServoSettings, ServoState, ServoCommand, ("check_comms", "reset", "identify"))

__all__ = ["SERVO", "Servo", "ServoSettings", "UTILITIES"]
