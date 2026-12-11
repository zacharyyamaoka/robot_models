"""Tests that need robot_drivers are skipped, saying so, where it is not installed (docs/peps/0014).

WHY: the part outsides and their rulers moved to robot_drivers, which imports robot_models, so robot_models cannot
depend on it. These files use it as a test oracle (the conformance rulers on the inner seams, the old-path aliases, the
docs generator's outside sections). Locally they run: `uv run --extra test --with-editable /home/bam/robot_drivers
pytest`. CI's `--no-sources` install has no robot_drivers until it has a public remote, so they skip there.
"""

from __future__ import annotations

import importlib.util

import pytest

NEEDS_ROBOT_DRIVERS = (
    "test_camera_model.py", "test_contract_by_type.py", "test_docs_site_layout.py", "test_gate1_runnable_rungs.py",
    "test_inner_model_adapter.py", "test_inner_seam_contracts.py", "test_inner_seam_parts.py", "test_pep0013_step2.py",
    "test_type_docs.py", "test_moved_to_robot_drivers.py",
)
HAVE_ROBOT_DRIVERS = importlib.util.find_spec("robot_drivers") is not None

collect_ignore = [] if HAVE_ROBOT_DRIVERS else list(NEEDS_ROBOT_DRIVERS)


def pytest_collection_modifyitems(config, items):
    if HAVE_ROBOT_DRIVERS:
        return
    skip = pytest.mark.skip(reason="needs robot_drivers (the mock backend is its IdealServo; docs/peps/0014)")
    for item in items:
        if "mock" in item.name and item.path.name == "test_parity.py":
            item.add_marker(skip)
