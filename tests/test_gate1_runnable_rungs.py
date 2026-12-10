"""PEP 0009 gate 1, held as a whole: every type with an outside has runnable M0-M2 rungs and a hidden-truth recovery test.

docs/peps/0009-which-types-have-an-outside.md, "Definition of done for 1.0", item 1: for every laddered type with an
outside, each rung at levels 0-2 its ladder declares (`.wear` variants excepted) has code that runs, and a test draws
hidden values from `robot_models.generic.generic("<type>")` and recovers them. `compute` has no ladder, so its gate is
`IdealComputer` passing the conformance suite.

WHY one test over all types and not one per lane: each lane's own tests prove its rungs, but nothing noticed a type
whose models.py lost a rung's docstring key, or a recovery test that was deleted or stopped calling the oracle. This
file is the finish line read as one row per type, so a regression anywhere turns it red.

WHY detect runnable code the way tools/make_type_docs.py `_runnable` does: the docs site's "runs" column and this gate
must agree; reading the same function means one rule (a public name in `<type>/models.py` whose docstring's first line
names the rung, `joint_models.STEPPABLE` for the servo, and the tool's explicit map), never two drifting copies.

WHY the gate's own self-tests at the bottom: a gate that passes everything proves nothing (an independent oracle needs a
metric that can fail), so a dropped rung and a missing recovery test are each fed through it and must be named.
"""

from __future__ import annotations

import ast
import importlib.util
import sys
from pathlib import Path

import pytest

from robot_models.interfaces import COMPUTE, IdealComputer
from robot_models.interfaces.conformance import Case, run_case
from robot_models.ladder import discover

ROOT = Path(__file__).resolve().parents[1]
TESTS = ROOT / "tests"
PACKAGE = ROOT / "src" / "robot_models"
TOOL = ROOT / "tools" / "make_type_docs.py"

# WHY written out (PEP 0009 decision 2): the seven laddered types with an outside. The test below checks this set
# against the docs tool's CONTRACT_OF, so the PEP's table, the docs and this gate cannot drift apart silently.
TYPES_WITH_AN_OUTSIDE = ("integrated_servo", "camera", "depth_camera", "hyperspectral_camera", "encoder", "gripper",
                         "conveyor")
# WHY written out too: the PEP names the in-scope rungs. Read from the ladders alone, a ladder that dropped a rung
# would shrink the gate along with it; this pins the PEP's list (conveyor has no M1, PEP 0004 §5.12).
PEP_RUNGS = {
    "integrated_servo": {"M0.ideal", "M1.datasheet", "M2.coulomb_viscous"},
    "camera": {"M0.pinhole", "M1.distortion", "M2.exposure_latency"},
    "depth_camera": {"M0.stereo", "M1.disparity_noise", "M2.depth_bias"},
    "hyperspectral_camera": {"M0.bands", "M1.band_widths", "M2.smile_keystone"},
    "encoder": {"M0.quantiser", "M1.noise_latency", "M2.eccentricity"},
    "gripper": {"M0.tcp", "M1.width_map", "M2.contact"},
    "conveyor": {"M0.ideal", "M2.coulomb_viscous"},
}
GATE_LEVELS = (0, 1, 2)


def _docs_tool():
    # WHY loaded by path: tools/ is not a package, and the gate must read the very `_runnable` the docs site renders.
    spec = importlib.util.spec_from_file_location("_gate1_make_type_docs", TOOL)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


DOCS_TOOL = _docs_tool()
FOUND = discover()


def gate_rungs(type_name: str) -> list[str]:
    """The rung keys gate 1 covers for `type_name`: levels 0-2 of its ladder, `.wear` excepted."""
    return [rung.key for rung in FOUND[type_name].ladder.rungs if rung.level in GATE_LEVELS and rung.name != "wear"]


def rungs_without_code(type_name: str, runnable: dict[str, dict[str, tuple[str, str]]]) -> list[str]:
    """Gate rungs with no runnable entry, or whose named code file does not exist."""
    has_code = runnable.get(type_name, {})
    missing = []
    for key in gate_rungs(type_name):
        if key not in has_code:
            missing.append(f"{type_name} {key}: no runnable code")
        elif not (PACKAGE / has_code[key][0]).is_file():
            missing.append(f"{type_name} {key}: names {has_code[key][0]}, which does not exist")
    return missing


def calls_generic_on(source: str, type_name: str) -> bool:
    """True when `source` calls `generic("<type_name>", ...)` in code (a docstring mention does not count)."""
    for node in ast.walk(ast.parse(source)):
        if not isinstance(node, ast.Call) or not node.args:
            continue
        func = node.func
        name = func.id if isinstance(func, ast.Name) else func.attr if isinstance(func, ast.Attribute) else None
        first = node.args[0]
        if name == "generic" and isinstance(first, ast.Constant) and first.value == type_name:
            return True
    return False


def defines_tests(source: str) -> bool:
    return any(isinstance(node, ast.FunctionDef) and node.name.startswith("test_") for node in ast.walk(ast.parse(source)))


def recovery_tests(type_name: str, tests: Path = TESTS) -> list[str]:
    """tests/test_models_<type>*.py files that hold tests and draw from the generic oracle `generic("<type>")`."""
    found = []
    for path in sorted(tests.glob(f"test_models_{type_name}*.py")):
        source = path.read_text(encoding="utf-8")
        if defines_tests(source) and calls_generic_on(source, type_name):
            found.append(path.name)
    return found


# ---------------------------------------------------------------------------------------------------- the gate


def test_the_gate_types_are_the_peps_and_the_docs_contract_map():
    assert set(TYPES_WITH_AN_OUTSIDE) == set(DOCS_TOOL.CONTRACT_OF), "PEP 0009 table vs tools/make_type_docs.py"
    assert set(TYPES_WITH_AN_OUTSIDE) <= set(FOUND), "every type with an outside has a ladder"


@pytest.mark.parametrize("type_name", TYPES_WITH_AN_OUTSIDE)
def test_the_ladder_declares_the_peps_rungs(type_name):
    assert set(gate_rungs(type_name)) == PEP_RUNGS[type_name]


def test_every_m0_to_m2_rung_of_every_type_with_an_outside_has_runnable_code():
    runnable = DOCS_TOOL._runnable(FOUND)
    missing = [line for name in TYPES_WITH_AN_OUTSIDE for line in rungs_without_code(name, runnable)]
    assert not missing, "PEP 0009 gate 1, runnable M0-M2:\n" + "\n".join(missing)


def test_every_type_with_an_outside_has_a_hidden_truth_recovery_test_on_the_generic_oracle():
    missing = [name for name in TYPES_WITH_AN_OUTSIDE if not recovery_tests(name)]
    assert not missing, f"no tests/test_models_<type>*.py calling generic('<type>'): {missing}"


def test_compute_has_no_ladder_and_its_ideal_computer_passes_conformance():
    assert "compute" not in FOUND, "PEP 0009: compute is the one outside with no ladder"
    outcomes = list(run_case(Case("ideal computer", COMPUTE, lambda: IdealComputer("host"))))
    assert outcomes, "the conformance suite ran no checks"
    failed = [f"{o.check}: {o.detail}" for o in outcomes if o.result == "fail"]
    assert not failed, failed
    assert any(o.result == "pass" for o in outcomes)


# ---------------------------------------------------------------------------------------------------- the gate can fail


def test_the_gate_names_a_rung_that_lost_its_code():
    runnable = DOCS_TOOL._runnable(FOUND)
    dropped = {**runnable, "encoder": {k: v for k, v in runnable["encoder"].items() if k != "M1.noise_latency"}}
    assert rungs_without_code("encoder", dropped) == ["encoder M1.noise_latency: no runnable code"]
    moved = {**runnable, "camera": {**runnable["camera"], "M0.pinhole": ("sensors/gone.py", "")}}
    assert rungs_without_code("camera", moved) == ["camera M0.pinhole: names sensors/gone.py, which does not exist"]


def test_the_gate_names_a_type_whose_recovery_test_is_gone_or_skips_the_oracle(tmp_path):
    good = "from robot_models.generic import generic\nG = generic('conveyor')\ndef test_fit():\n    assert G\n"
    (tmp_path / "test_models_conveyor.py").write_text(good, encoding="utf-8")
    assert recovery_tests("conveyor", tmp_path) == ["test_models_conveyor.py"]
    (tmp_path / "test_models_conveyor.py").write_text('"""draws from generic("conveyor")"""\ndef test_fit():\n    pass\n',
                                                      encoding="utf-8")
    assert recovery_tests("conveyor", tmp_path) == [], "a docstring mention is not a call"
    (tmp_path / "test_models_conveyor.py").unlink()
    assert recovery_tests("conveyor", tmp_path) == []
