"""PartBase answers each standard utility as a method too (docs/peps/0016): `check_comms()`, `reboot()`, `identify()`,
each `run(name)`; `reset` on an outside is `reboot` now (run("reset") still works, warning), and a driver that implements
only `_reset` (or still offers a `reset` utility) keeps working."""

from __future__ import annotations

import warnings
from typing import Any

import pytest

from robot_models.interfaces.base import PartBase
from robot_models.interfaces.core import STANDARD_TITLES, Utility, UtilityResult

CHECK = Utility("check_comms", "Check communication", "read it once", "query")
REBOOT = Utility("reboot", "Reboot…", "restart it at its stored settings", "interrupts")
RESET = Utility("reset", "Reset…", "restart it at its stored settings", "interrupts")
IDENTIFY = Utility("identify", "Identify (blink)", "blink once", "changes")


class _Counter(PartBase):
    settings_type = dict
    UTILITIES = (CHECK, REBOOT, IDENTIFY)

    def __init__(self) -> None:
        super().__init__("counter")
        self.restarts = 0

    def _read(self) -> int:
        return 1

    def _reset(self) -> None:  # written before the rename: reboot falls back to it
        self.restarts += 1

    def _identify(self) -> dict[str, Any]:
        return {"blinked": True}


class _Rebooter(_Counter):
    def _reboot(self) -> None:
        self.restarts += 10


class _StillReset(_Counter):  # a driver whose UTILITIES still name `reset`
    UTILITIES = (CHECK, RESET, IDENTIFY)


def test_reboot_is_a_standard_name_and_reset_still_is():
    assert STANDARD_TITLES["reboot"] == "Reboot…" and STANDARD_TITLES["reset"] == "Reset…"


def test_each_standard_utility_is_a_method_that_is_run():
    part = _Counter()
    for method in (part.check_comms, part.reboot, part.identify):
        result = method()
        assert isinstance(result, UtilityResult) and result.ok, result
    assert part.restarts == 1 and part.identify().values == {"blinked": True}


def test_reboot_prefers_reboot_then_falls_back_to_reset():
    assert _Rebooter().reboot().ok and _Rebooter().run("reboot").ok
    part = _Rebooter()
    part.reboot()
    assert part.restarts == 10


def test_reboot_reopens_a_closed_part_and_other_utilities_refuse():
    part = _Counter()
    part.close()
    assert part.identify().ok is False
    assert part.reboot().ok is True and part.status() != "offline"


def test_run_reset_on_a_rebooting_part_warns_and_reboots():
    part = _Counter()
    with pytest.warns(DeprecationWarning, match="reboot"):
        result = part.run("reset")
    assert result.name == "reboot" and result.ok and part.restarts == 1


def test_a_part_still_offering_reset_answers_reboot_without_a_warning():
    part = _StillReset()
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        assert part.reboot().ok and part.run("reset").ok
    assert part.restarts == 2


def test_an_unoffered_utility_is_still_refused():
    class _NoIdentify(_Counter):
        UTILITIES = (CHECK, REBOOT)

    with pytest.raises(KeyError):
        _NoIdentify().identify()
