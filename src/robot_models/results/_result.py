"""Common evidence shared by the skill result messages."""

from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from robot_msgs._core import FrozenDict


# WHY a local copy (2026-11-28): robot_msgs.behavior.bt_state._frozen_json is private and unreleased (PyPI robot-msgs
# 0.3.x has no robot_msgs.behavior), so importing it broke `from robot_models import results` for every PyPI install.
def _frozen_json(value: Any, label: str) -> Any:
    """`value` as immutable JSON: mappings -> FrozenDict (str keys), lists -> tuples."""
    if isinstance(value, Mapping):
        out = {}
        for key, item in value.items():
            if not isinstance(key, str):
                raise ValueError(f"{label} keys are strings; got {key!r}")
            out[key] = _frozen_json(item, f"{label}[{key!r}]")
        return FrozenDict(out)
    if isinstance(value, (list, tuple)):
        return tuple(_frozen_json(item, f"{label}[{index}]") for index, item in enumerate(value))
    if isinstance(value, np.generic) and not isinstance(value, np.ndarray):
        value = value.item()
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    raise ValueError(
        f"{label} holds JSON values only (None, bool, int, float, str, lists, dicts); got "
        f"{type(value).__name__}. Put arrays and messages in their own RobotState entry."
    )


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class _Result:
    """JSON evidence travels with the verdict. Typed robot data has its own result fields."""

    ok: bool = False
    detail: str = ""
    evidence: Mapping[str, object] = field(default_factory=FrozenDict)

    def __post_init__(self) -> None:
        # WHY snapshot nested evidence: a saved verdict must not change when the caller reuses its run data.
        if not isinstance(self.evidence, Mapping):
            raise TypeError("result evidence must be a mapping")
        object.__setattr__(self, "evidence", _frozen_json(self.evidence, "evidence"))
