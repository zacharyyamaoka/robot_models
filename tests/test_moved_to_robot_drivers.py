"""The part outsides moved to robot_drivers (docs/peps/0014); every old name still answers, as robot_drivers' own object.

Held red: robot_models itself never imports robot_drivers at import time (a cycle: robot_drivers imports robot_models).
"""

from __future__ import annotations

import subprocess
import sys

import pytest

robot_drivers = pytest.importorskip("robot_drivers", reason="the aliases resolve to robot_drivers (docs/peps/0014)")
from robot_models.interfaces._moved import MOVED_MODULES, MOVED_NAMES


@pytest.mark.parametrize("module", sorted(MOVED_MODULES))
def test_an_old_module_path_is_robot_drivers_module_itself(module, monkeypatch):
    # WHY drop the cached alias: an earlier test may have imported the old path already, and a cached module warns no more.
    monkeypatch.delitem(sys.modules, f"robot_models.interfaces.{module}", raising=False)
    package = sys.modules["robot_models.interfaces"]
    if module in vars(package):  # WHY vars: getattr would run the package's alias __getattr__ and import it here
        monkeypatch.delattr(package, module)
    with pytest.warns(DeprecationWarning, match=f"robot_drivers.{module}"):
        old = __import__(f"robot_models.interfaces.{module}", fromlist=["_"])
    assert old is sys.modules[f"robot_drivers.{module}"]


@pytest.mark.parametrize("name", sorted(MOVED_NAMES))
def test_an_old_name_is_robot_drivers_object(name):
    import robot_models.interfaces as interfaces

    with pytest.warns(DeprecationWarning, match=f"robot_drivers.{name}"):
        old = getattr(interfaces, name)
    assert old is getattr(robot_drivers, name)


def test_every_moved_name_is_one_robot_drivers_exports():
    assert MOVED_NAMES <= set(robot_drivers.__all__) | {"CONTRACTS"}


def test_robot_models_imports_without_robot_drivers():
    script = ("import sys, importlib.abc\n"
              "class Block(importlib.abc.MetaPathFinder):\n"
              "    def find_spec(self, name, path=None, target=None):\n"
              "        if name.split('.')[0] == 'robot_drivers': raise ModuleNotFoundError(name, name=name)\n"
              "sys.meta_path.insert(0, Block())\n"
              "import robot_models, robot_models.interfaces as i\n"
              "print(sorted(i.INNER_CONTRACTS))\n"
              "try:\n    i.SERVO\nexcept ImportError as e:\n    print('refused:', e)\n")
    out = subprocess.run([sys.executable, "-W", "ignore", "-c", script], capture_output=True, text=True, check=True).stdout
    assert "['camera_model', 'joint_model']" in out
    assert "refused: robot_models.interfaces.SERVO moved to robot_drivers" in out
