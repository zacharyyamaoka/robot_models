"""`PartBase`: the bookkeeping every implementation of a part outside repeats, written once.

A driver, a twin or an adapter subclasses it and writes only what is its own:

- `_read()` -> the type's message; `_command(command)` for an actuator (the base checks the names first);
- `_settings()` -> the settings dataclass as the device reports it now; `_apply(changes)` sets the named fields (raise
  ValueError to refuse; nothing may change then);
- `_reboot()` (or, written before docs/peps/0016, `_reset()`) brings it back at its stored settings; `_identify()` /
  `_check_comms()` return plain values.

Each standard utility is also a public method, `part.check_comms()`, `part.reboot()`, `part.identify()`: `run(name)`.

The base answers `status()` / `diagnostics()` from what it saw (closed -> offline; a raised read -> error ReadFailed), checks
every `configure` (type, unsupported field, read back), dispatches `run()` with its dry run, and refuses a command that
names another part. No thread, no clock of its own, no buffer: every call returns when it is done.
"""

from __future__ import annotations

import time
from dataclasses import fields
from typing import Any, ClassVar

from robot_msgs.std import DiagnosticRecord, Header

from robot_models.interfaces.core import Utility, UtilityResult, same_value, settings_changes, settings_values


class PartBase:
    settings_type: ClassVar[type]
    UTILITIES: ClassVar[tuple[Utility, ...]] = ()
    simulated: bool = True

    def __init__(self, name: str) -> None:
        if not isinstance(name, str) or not name:
            raise ValueError(f"a part needs a non-empty name, got {name!r}")
        self.name = name
        self._opened = time.monotonic()
        self._closed = False
        self._answered = False
        self._fault: tuple[str, BaseException] | None = None

    # ---- streams
    def read(self) -> Any:
        if self._closed:
            raise RuntimeError(f"{self.name!r} is closed")
        try:
            sample = self._read()
        except Exception as error:
            self._fault = ("read", error)
            raise
        self._answered, self._fault = True, None
        return sample

    def _names_this_part(self, command: Any) -> None:
        names = tuple(getattr(command, "name", ()))
        if names != (self.name,):
            raise ValueError(f"{self.name!r} takes a command naming ({self.name!r},), got {names}")

    # ---- standard channels
    def status(self) -> str:
        if self._closed:
            return "offline"
        return "operational" if self._answered else "initialization"

    def diagnostics(self) -> DiagnosticRecord:
        level, code, message = "ok", "", ""
        if self._closed:
            message = "closed"
        elif self._fault is not None:
            op, error = self._fault
            level, code, message = "error", f"{op.capitalize()}Failed", f"{op}() raised {type(error).__name__}: {error}"
        elif not self._answered:
            message = "open; nothing read yet"
        return DiagnosticRecord(header=Header(stamp=time.time()), path=self.name, level=level, code=code, message=message,
                                mode=self.status(), uptime_s=time.monotonic() - self._opened)

    # ---- settings
    def settings(self) -> Any:
        return self._settings()

    def configure(self, changes: Any) -> Any:
        """Apply the fields of `changes` that are not None, then return the settings as they read back."""
        if not isinstance(changes, self.settings_type):
            raise TypeError(f"{self.name!r} is configured with a {self.settings_type.__name__}, got {type(changes).__name__}")
        if self._closed:
            raise ValueError(f"{self.name!r} is closed")
        wanted = settings_changes(changes)
        if not wanted:
            raise ValueError(f"configure({changes!r}) names nothing to change")
        current = settings_values(self._settings())
        unsupported = sorted(name for name in wanted if current[name] is None)
        if unsupported:
            supported = sorted(name for name, value in current.items() if value is not None)
            raise ValueError(f"{self.name!r} does not support {unsupported}; it supports {supported}")
        self._apply(wanted)
        back = self._settings()
        differ = {name: (value, getattr(back, name)) for name, value in wanted.items() if not same_value(getattr(back, name), value)}
        if differ:
            raise RuntimeError(f"{self.name!r}: configure did not read back as set: {differ} (set, read)")
        return back

    # ---- utilities
    def utilities(self) -> tuple[Utility, ...]:
        return tuple(self.UTILITIES)

    def run(self, name: str, *, dry_run: bool = False) -> UtilityResult:
        offered = {u.name: u for u in self.utilities()}
        name = _offered_name(name, offered)
        if name not in offered:
            raise KeyError(f"{self.name!r} offers no utility {name!r}; it offers {sorted(offered)}")
        utility = offered[name]
        if dry_run:
            return UtilityResult(name, True, f"would {utility.summary}", dry_run=True)
        restarts = name in _RESTARTS
        if self._closed and not restarts:
            return UtilityResult(name, False, f"{self.name!r} is closed")
        try:
            values = getattr(self, f"_{name}")()
        except Exception as error:  # noqa: BLE001  WHY: a utility's failure is its result, not the caller's crash
            return UtilityResult(name, False, f"{type(error).__name__}: {error}")
        if restarts:
            self._closed, self._answered, self._fault = False, False, None
        return UtilityResult(name, True, f"{utility.title}: done", values=dict(values or {}))

    # ---- the standard utilities as methods (docs/peps/0016)
    # WHY public methods on the base (robot_drivers PEP 0008, 2026-12-11): a driver type's protocol declares each standard
    # utility as a method (`ServoDriver.identify`), so every PartBase driver in every driver_* repo answers it without
    # an edit. Each is `run(name)`: one path, the one RobotDx and the components call (failure is the result, a closed
    # part refuses, a reboot reopens it). No public `reset()`: on the inner-model seam `reset()` means "back to the
    # built sim state" (signatures.InnerModel.reset), a different thing from restarting a device.

    def check_comms(self) -> UtilityResult:
        return self.run("check_comms")

    def reboot(self) -> UtilityResult:
        return self.run("reboot")

    def identify(self) -> UtilityResult:
        return self.run("identify")

    def _reboot(self) -> Any:
        # WHY the fallback: every driver written before the rename implements `_reset`; it is the same restart.
        return self._reset()

    def _check_comms(self) -> dict[str, Any]:
        started = time.perf_counter()
        self.read()
        return {"read_ms": round((time.perf_counter() - started) * 1e3, 3)}

    # ---- lifecycle
    def close(self) -> None:
        if not self._closed:
            self._closed = True
            self._close()

    def _close(self) -> None:
        pass

    def __enter__(self) -> PartBase:
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()

    def __repr__(self) -> str:
        return f"{type(self).__name__}({self.name!r}, {self.status()})"

    # ---- what a subclass writes
    def _read(self) -> Any:
        raise NotImplementedError

    def _settings(self) -> Any:
        raise NotImplementedError

    def _apply(self, changes: dict[str, Any]) -> None:
        raise NotImplementedError

    def _reset(self) -> None:
        raise NotImplementedError


_RESTARTS = frozenset({"reboot", "reset"})
"""The utilities that reopen a closed part: `reboot` (a device restart) and `reset` (an inner model back to how it was
built, and the outside's name for reboot before docs/peps/0016)."""

_ALIASES = {"reset": "reboot", "reboot": "reset"}


def _offered_name(name: str, offered: dict[str, Any]) -> str:
    """The utility `name` runs as on a part offering `offered`: itself when offered; `reset` on a part that now offers
    `reboot` (deprecated, warns); `reboot` on a part that still offers only `reset` (a driver from before the rename)."""
    if name in offered or _ALIASES.get(name) not in offered:
        return name
    if name == "reset":
        import warnings  # noqa: PLC0415

        warnings.warn("run('reset') is run('reboot') now (robot_models docs/peps/0016; RobotDx's own `reset` is its "
                      "recovery ladder)", DeprecationWarning, stacklevel=3)
    return _ALIASES[name]


class ActuatorBase(PartBase):
    """A part that takes `command()`: the base refuses a command of another type, or naming another part, before
    `_command` sees it (ValueError, nothing sent)."""

    command_type: ClassVar[type]

    def command(self, command: Any) -> None:
        if self._closed:
            raise RuntimeError(f"{self.name!r} is closed")
        if not isinstance(command, self.command_type):
            raise ValueError(f"{self.name!r} takes a {self.command_type.__name__}, got {type(command).__name__}")
        if hasattr(command, "name"):
            self._names_this_part(command)
        self._command(command)

    def _command(self, command: Any) -> None:
        raise NotImplementedError


def wiggle(servo: Any, *, amplitude_rad: float, cycles: int, hz: float, period_s: float, hold_s: float = 0.5) -> dict[str, Any]:
    """RobotDx's Identify (wiggle) on any servo outside: a sine of `amplitude_rad` about where it is, `cycles` at `hz`,
    one `command()` + `read()` per `period_s`, then hold where it started for `hold_s`. Returns what it saw (degrees)."""
    import math  # noqa: PLC0415

    import numpy as np  # noqa: PLC0415
    from robot_msgs.control import ServoCommand  # noqa: PLC0415

    origin = float(np.asarray(servo.read().position, dtype=float)[0])
    ticks = int(round(cycles / hz / period_s))
    seen = []
    for k in range(1, ticks + 1):
        target = origin + amplitude_rad * math.sin(2 * math.pi * hz * k * period_s)
        servo.command(ServoCommand(name=(servo.name,), position=np.array([target]), velocity=np.zeros(1)))
        seen.append(float(np.asarray(servo.read().position, dtype=float)[0]) - origin)
    end = origin
    for _ in range(max(1, int(round(hold_s / period_s)))):
        servo.command(ServoCommand(name=(servo.name,), position=np.array([origin]), velocity=np.zeros(1)))
        end = float(np.asarray(servo.read().position, dtype=float)[0])
    return {"ticks": ticks, "peak_to_peak_deg": round(math.degrees(max(seen) - min(seen)), 4),
            "end_error_deg": round(math.degrees(end - origin), 4)}


def settings_from(settings_type: type, values: dict[str, Any]) -> Any:
    """A settings dataclass with `values` set (missing fields None): what a `_settings()` builds."""
    names = {f.name for f in fields(settings_type)}
    return settings_type(**{k: v for k, v in values.items() if k in names})


__all__ = ["ActuatorBase", "PartBase", "settings_from", "wiggle"]
