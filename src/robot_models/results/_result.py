"""Common evidence shared by the skill result messages."""

from collections.abc import Mapping
from dataclasses import dataclass, field

from robot_msgs._core import FrozenDict
from robot_msgs.behavior.bt_state import _frozen_json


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
