"""The shared driver rulers, as pytest tests a driver inherits (docs/peps/0008). Imports pytest; the runtime never does.

In a driver package's tests (one file, nothing else)::

    from driver_moteus.spec import SPEC                      # a robot_models.interfaces.driver_spec.DriverSpec
    from robot_models.interfaces.driver_rulers import DriverRulers

    class TestMoteusRulers(DriverRulers):
        spec = SPEC

pytest then collects, for that driver:

- ``test_twin_conformance[<check>]``: every conformance check on the twin backend (n/a is a skip, never a pass);
- ``test_recorded_sessions_replay_identically``: each recorded real session in the bundle, replayed on a fresh twin,
  answers identically (accept / reject / clamp); a declared bundle that is on this machine but empty fails;
- ``test_a_doctored_recording_fails_the_replay``: the replay can say no;
- ``test_a_twin_that_ignores_commands_fails_conformance``: the mutant twin fails at least one check that acts
  (command, configure, reset, identify): a suite the mutant passes proves nothing;
- ``test_inner_model_conformance[<check>]`` and ``test_an_inner_model_that_ignores_commands_fails_conformance``: the
  same two on the inner seam (the physics model behind the twin, JOINT_MODEL / CAMERA_MODEL, docs/peps/0011) when the
  spec declares ``inner``; skipped otherwise, so a driver that declares none is unchanged.

WHY a base class and not an auto-loaded plugin: nothing runs in a package that did not ask for it, and the driver's
own file names its spec in one line. The oracle for the replay is the device's recorded replies, never the twin's code.
"""

from __future__ import annotations

from typing import ClassVar

import pytest

from robot_models.interfaces.conformance import NotApplicable, checks, run_case
from robot_models.interfaces.driver_spec import DriverSpec

# The checks that act on a part: a twin that ignores its commands must fail at least one of them.
ACTING_CHECKS = frozenset({"command", "configure", "configure_refuses", "reset", "identify"})


class DriverRulers:
    """Inherit and set ``spec``; every ``test_*`` here runs against it."""

    spec: ClassVar[DriverSpec]

    @pytest.mark.parametrize("check", checks(None), ids=lambda check: check.name)
    def test_twin_conformance(self, check):
        try:
            check.fn(self.spec.case())
        except NotApplicable as why:
            pytest.skip(f"n/a: {why}")

    def test_recorded_sessions_replay_identically(self):
        if self.spec.replay_bundle is None:
            pytest.skip(f"{self.spec.name}: no replay bundle declared yet")
        if not self.spec.replay_bundle.is_dir():
            pytest.skip(f"{self.spec.name}: the replay bundle {self.spec.replay_bundle} is not on this machine")
        sessions = self.spec.sessions()
        assert sessions, f"{self.spec.replay_bundle} holds no {self.spec.session_glob}: record a real session first"
        failures = {path.name: mismatches for path in sessions if (mismatches := self.spec.replay_one(path))}
        assert not failures, "\n".join(f"{name}: {'; '.join(map(str, found))}" for name, found in failures.items())

    def test_a_doctored_recording_fails_the_replay(self):
        if self.spec.doctored_replay is None and not self.spec.sessions():
            pytest.skip(f"{self.spec.name}: no recorded session to doctor and no doctored_replay given")
        assert self.spec.replay_doctored(), "a doctored recording replayed clean: the replay cannot say no"

    @pytest.mark.parametrize("check", checks(None), ids=lambda check: check.name)
    def test_inner_model_conformance(self, check):
        case = self.spec.inner_case()
        if case is None:
            pytest.skip(f"{self.spec.name}: no inner seam declared (DriverSpec.inner)")
        try:
            check.fn(case)
        except NotApplicable as why:
            pytest.skip(f"n/a: {why}")

    def test_an_inner_model_that_ignores_commands_fails_conformance(self):
        case = self.spec.inner_case()
        if case is None:
            pytest.skip(f"{self.spec.name}: no inner seam declared (DriverSpec.inner)")
        mutant = type(case)(f"{case.name} ignoring commands", case.contract, make=self.spec.inner_mutant,
                            change=case.change, refused=case.refused)
        failed = {outcome.check for outcome in run_case(mutant) if outcome.result == "fail"}
        assert failed & ACTING_CHECKS, (
            f"the inner model made to ignore its commands still passes every acting check {sorted(ACTING_CHECKS)}")

    def test_a_twin_that_ignores_commands_fails_conformance(self):
        case = self.spec.case()
        mutant = type(case)(f"{case.name} ignoring commands", case.contract, make=self.spec.mutant,
                            change=case.change, refused=case.refused)
        failed = {outcome.check for outcome in run_case(mutant) if outcome.result == "fail"}
        assert failed & ACTING_CHECKS, (
            f"the twin made to ignore its commands still passes every acting check {sorted(ACTING_CHECKS)}: "
            "the conformance suite cannot tell a twin that works from one that does not")


__all__ = ["ACTING_CHECKS", "DriverRulers"]
