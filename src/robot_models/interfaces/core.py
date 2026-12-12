"""What every part type's outside shares: the utility descriptor, its result, the settings rules and the `Contract` record.

A part has five surfaces (hardware_interface_agent analysis/context.md); four are here, the fifth (skills) is a plan run
through `command()` and lives in robot_skills:

- **streams**: `read()` returns the type's robot_msgs message; an actuator also takes `command()`.
- **standard channels**: `status()` (the lifecycle mode, robot_msgs `MODES`) and `diagnostics()` (a `DiagnosticRecord`
  whose `path` is the part's name).
- **settings**: `settings()` reads the type's frozen settings dataclass; `configure(changes)` applies the fields that are
  not None and returns what reads back. None means "not supported here" when read, "leave as is" when applied.
- **utilities**: `utilities()` lists `Utility` descriptors; `run(name, dry_run=False)` returns a `UtilityResult`.
"""

from __future__ import annotations

import math
import re
from collections.abc import Mapping
from dataclasses import dataclass, field, fields
from types import MappingProxyType
from typing import Any, Protocol, runtime_checkable

import numpy as np
from robot_msgs.std import DiagnosticRecord

SIDE_EFFECTS = ("query", "interrupts", "changes", "moves")
"""RobotDx's danger classes (io-diagnostics docs/actions-vocabulary-v0.1.md): `query` reads only; `interrupts` stops or
resets what runs; `changes` writes stored state; `moves` makes hardware move."""

STANDARD_TITLES = {"check_comms": "Check communication", "reboot": "Reboot…", "reset": "Reset…", "identify": "Identify"}
"""RobotDx's labels for the standard names. Same name, same meaning, same label on every part. `reboot` restarts a
device (a part outside's standard utility since docs/peps/0016); `reset` stays the inner models' "back to how it was
built" (RobotDx's own `reset` is its recovery ladder, never a driver's)."""

# WHY identify alone may add a bracket: RobotDx's rule ("Identify carries its way in brackets": "Identify (wiggle)").
_QUALIFIED = re.compile(r"^Identify \([a-z0-9][a-z0-9 ,'-]*\)$")
_NAME = re.compile(r"^[a-z][a-z0-9_]*$")


@dataclass(frozen=True)
class Utility:
    """One one-shot operation the part's own driver performs: machine `name`, the `title` a person reads, a one-line
    `summary` of what it does, and its `side_effect` (one of `SIDE_EFFECTS`)."""

    name: str
    title: str
    summary: str
    side_effect: str

    def __post_init__(self) -> None:
        if not _NAME.match(self.name):
            raise ValueError(f"Utility name {self.name!r} must be snake_case")
        if self.side_effect not in SIDE_EFFECTS:
            raise ValueError(f"Utility {self.name!r}: side effect {self.side_effect!r} is not one of {SIDE_EFFECTS}")
        if not self.summary.strip():
            raise ValueError(f"Utility {self.name!r} needs a one-line summary")
        label = STANDARD_TITLES.get(self.name)
        if label is not None and self.title != label and not (self.name == "identify" and _QUALIFIED.match(self.title)):
            raise ValueError(f"Utility {self.name!r} is a standard name: its title is {label!r}, not {self.title!r}")


@dataclass(frozen=True)
class UtilityResult:
    """What one `run` did: `ok`, a sentence for a person, whether it was a `dry_run` (nothing done), and plain `values`."""

    name: str
    ok: bool
    message: str = ""
    dry_run: bool = False
    values: Mapping[str, float | int | str | bool] = field(default_factory=dict)

    def __post_init__(self) -> None:
        for key, value in self.values.items():
            if not isinstance(value, (float, int, str, bool)):
                raise TypeError(f"UtilityResult value {key!r} must be a plain number, str or bool, got {type(value).__name__}")
        object.__setattr__(self, "values", MappingProxyType(dict(self.values)))


@runtime_checkable
class Part(Protocol):
    """The surface every part type shares. Each type adds `read()` (and `command()` for an actuator) and fixes the
    settings dataclass."""

    name: str
    simulated: bool

    def status(self) -> str: ...

    def diagnostics(self) -> DiagnosticRecord: ...

    def settings(self) -> Any: ...

    def configure(self, changes: Any) -> Any: ...

    def utilities(self) -> tuple[Utility, ...]: ...

    def run(self, name: str, *, dry_run: bool = False) -> UtilityResult: ...

    def close(self) -> None: ...


PART_CALLS = ("read", "status", "diagnostics", "settings", "configure", "utilities", "run", "close")


@dataclass(frozen=True)
class Contract:
    """One part type's outside as data, for the conformance suite and a wrapper (a like_keras component) to read:
    its protocol, settings dataclass, `read()` message type, `command()` message type (None for a sensor), the calls
    it answers, the standard utilities it must offer, and its `page` (an `interfaces.page.Page`: what a viewer shows for
    every part of this type, described as data; docs/peps/0007-page-described-as-data.md). An inner contract also keeps
    the typed function `signature` it was derived from (docs/peps/0013): its ports, clock and settings, by name."""

    part_type: str
    protocol: type
    settings_type: type
    read_type: type
    command_type: type | None
    utilities: tuple[str, ...]
    kind: str = ""
    page: Any = None
    signature: Any = None

    @property
    def key(self) -> str:
        return f"{self.part_type}/{self.kind}" if self.kind else self.part_type

    @property
    def calls(self) -> tuple[str, ...]:
        extra = ("command",) if self.command_type is not None else ()
        extra += ("camera_info",) if self.part_type == "camera" else ()
        return PART_CALLS + extra


# ---------------------------------------------------------------------------------------------------- settings rules


def settings_values(settings: Any) -> dict[str, Any]:
    """Field name -> value of a settings dataclass, without its `header` (robot_msgs CameraSettings carries one)."""
    return {f.name: getattr(settings, f.name) for f in fields(settings) if f.name != "header"}


def settings_changes(settings: Any) -> dict[str, Any]:
    """The fields that are not None: what a `configure` sets, or what a part supports."""
    return {name: value for name, value in settings_values(settings).items() if value is not None}


def same_value(a: Any, b: Any) -> bool:
    """Equal, numbers to 1e-9 relative (a read back through a unit conversion is still the same value); arrays (a
    CameraInfo's `k`) element by element, to the same tolerance, and only at the same shape."""
    if hasattr(a, "shape") or hasattr(b, "shape"):
        # WHY (0.8.0, the camera_model contract): its settings are robot_msgs CameraInfo, whose k / d / r / p are arrays;
        # `==` on two arrays is an array, never a verdict. Scalars take the branch below exactly as before.
        try:
            left, right = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
        except (TypeError, ValueError):
            return False
        return left.shape == right.shape and bool(np.allclose(left, right, rtol=1e-9, atol=1e-12))
    if isinstance(a, bool) or isinstance(b, bool) or a is None or b is None:
        return a == b
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return math.isclose(float(a), float(b), rel_tol=1e-9, abs_tol=1e-12)
    return a == b


def finite_or_none(owner: str, name: str, value: Any, *, positive: bool = False) -> float | None:
    """A settings field's value: None, or a finite float (> 0 when `positive`). Raises ValueError otherwise."""
    if value is None:
        return None
    if isinstance(value, bool):
        raise TypeError(f"{owner}.{name} is a number, got a bool")
    number = float(value)
    if not math.isfinite(number) or (positive and number <= 0.0):
        raise ValueError(f"{owner}.{name} must be finite{' and > 0' if positive else ''}, got {number}")
    return number


__all__ = [
    "Contract", "PART_CALLS", "Part", "SIDE_EFFECTS", "STANDARD_TITLES", "Utility", "UtilityResult", "finite_or_none",
    "same_value", "settings_changes", "settings_values",
]
