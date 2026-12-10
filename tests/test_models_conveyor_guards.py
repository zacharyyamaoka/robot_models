"""Guards on robot_models.conveyors.conveyor.models' public surface (FROZEN ruler: the implementer may not edit this file).

Three checks:

1. ``__all__`` is exactly the module's public API: every non-underscore function and class *defined in the module*
   is listed, nothing else is, and no name is listed twice. WHY: ``motor_angle`` shipped public but unlisted, so
   ``from ... import *`` and the docs generator silently dropped it.
2. Every name in ``__all__`` imports by name from a fresh interpreter.
3. The module docstring carries a runnable ``>>>`` example, and it runs in a fresh ``python -I`` with empty globals,
   so every name it uses must be imported by the example itself (a reader can paste it verbatim).
"""

from __future__ import annotations

import ast
import doctest
import inspect
import subprocess
import sys
from pathlib import Path

import robot_models.conveyors.conveyor.models as conveyor_models

MODULE_NAME = "robot_models.conveyors.conveyor.models"
MODULE_PATH = Path(conveyor_models.__file__)


def _public_definitions() -> set[str]:
    """Non-underscore functions and classes whose ``__module__`` is this module (imports and aliases excluded)."""
    names = set()
    for name, value in vars(conveyor_models).items():
        if name.startswith("_"):
            continue
        if (inspect.isfunction(value) or inspect.isclass(value)) and value.__module__ == MODULE_NAME:
            names.add(name)
    return names


def test_all_has_no_duplicates():
    assert len(conveyor_models.__all__) == len(set(conveyor_models.__all__))


def test_all_equals_public_definitions():
    declared = set(conveyor_models.__all__)
    defined = _public_definitions()
    assert defined - declared == set(), f"public but missing from __all__: {sorted(defined - declared)}"
    assert declared - defined == set(), f"in __all__ but not a public function/class here: {sorted(declared - defined)}"


def test_motor_angle_is_exported():
    assert "motor_angle" in conveyor_models.__all__


def test_every_name_in_all_imports_in_a_fresh_interpreter():
    names = ", ".join(conveyor_models.__all__)
    script = f"from {MODULE_NAME} import {names}\nfrom {MODULE_NAME} import *\nprint('ok')"
    completed = subprocess.run([sys.executable, "-I", "-c", script], capture_output=True, text=True, timeout=120)
    assert completed.returncode == 0, completed.stderr
    assert completed.stdout.strip() == "ok"


def _module_docstring() -> str:
    # WHY parse the source, not import it: the example is checked as text a reader sees, before any import runs.
    return ast.get_docstring(ast.parse(MODULE_PATH.read_text(encoding="utf-8"))) or ""


def test_module_docstring_has_an_example():
    examples = doctest.DocTestParser().get_examples(_module_docstring())
    assert examples, f"{MODULE_NAME}'s module docstring has no >>> example"
    sources = "".join(example.source for example in examples)
    assert f"from {MODULE_NAME} import" in sources, "the example must import what it uses from the module itself"


def test_module_docstring_example_runs_standalone_in_python_isolated():
    # The docstring travels as a literal argument; the child runs it through doctest with EMPTY globals, so a name
    # the example forgot to import fails here even though the module defines it.
    script = (
        "import doctest, sys\n"
        "text = sys.argv[1]\n"
        "test = doctest.DocTestParser().get_doctest(text, {}, 'module_docstring', None, 0)\n"
        "if not test.examples:\n"
        "    print('NO EXAMPLES'); sys.exit(2)\n"
        "runner = doctest.DocTestRunner(optionflags=doctest.ELLIPSIS | doctest.NORMALIZE_WHITESPACE)\n"
        "runner.run(test)\n"
        "result = runner.summarize(verbose=False)\n"
        "sys.exit(1 if result.failed else 0)\n"
    )
    completed = subprocess.run([sys.executable, "-I", "-c", script, _module_docstring()],
                               capture_output=True, text=True, timeout=120)
    assert completed.returncode == 0, completed.stdout + completed.stderr
