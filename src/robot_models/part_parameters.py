"""`PartParameters`: a part type's parameters as the models read them, SI numbers, bound from a part's datasheet.

    from robot_models.actuators.servo import BldcMotor
    motor = BldcMotor.from_part(datasheet)                                  # every field the datasheet states, in SI
    motor = BldcMotor.from_part(datasheet, mapping={"peak_torque": "rated_torque"})   # model field <- part field
    motor.kv                                                                # 13.5 (rad/(s·V)), from 129 rpm/V

A type is a frozen dataclass, one field per parameter, each declared with `Field(units, definition)`; its fields ARE
rung M1.datasheet of the type's ladder (`ladder.datasheet_vocabulary`).

WHY `from_part` (Zach, Daily Note 2026-12-10: "`BldcMotor.from_part()` ... a clean way of doing the binding. and then
you can optionally pass in a mapping between spec and the values"): the datasheet is assembled in robotparts, from
its sources; robot_models only binds it. Duck-typed: a value with `.si` (a robotparts `Stated`) is converted, a plain
number is taken as SI already, so robot_models never imports robotparts (tests/test_no_robotparts_import.py).
Stdlib only.
"""

from __future__ import annotations

import dataclasses
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any


@dataclass(frozen=True)
class FieldSpec:
    """What a parameter is: its unit family (`units`: each spelling with its SI factor; `ladder.si_unit` names the SI
    one), its definition, and its kind (number | integer | text)."""

    units: Mapping[str, float]
    definition: str
    kind: str = "number"

    @property
    def unit(self) -> str:
        return next(iter(self.units), "")


def Field(units: Mapping[str, float], definition: str, *, kind: str = "number") -> Any:
    """Declare a parameter of a part type. WHY a capitalised function returning a dataclass field: the pydantic /
    SQLModel spelling (`x: T = Field(...)`), as robotparts' datasheet types declare theirs."""
    return field(default=None, kw_only=True, metadata={"parameter": FieldSpec(dict(units), definition, kind)})


def part_value(datasheet: Any, name: str, kind: str = "number") -> Any:
    """`name` as a part's datasheet states it, in SI, or None. A typed field first, then the datasheet's `extra` (a
    value its sources name beyond the type). A value with `.si` (robotparts' `Stated`) converts; a plain value is SI."""
    value = getattr(datasheet, name, None)
    if value is None:
        value = (getattr(datasheet, "extra", None) or {}).get(name)
    if value is None:
        return None
    if hasattr(value, "si"):
        return value.si if kind == "number" else value.value
    return value


@dataclass(frozen=True)
class PartParameters:
    """The base of every part type's parameters. A field nobody states is None."""

    @classmethod
    def typed_fields(cls) -> dict[str, FieldSpec]:
        """Every parameter of this type, {name: FieldSpec}, in declaration order."""
        return {f.name: f.metadata["parameter"] for f in dataclasses.fields(cls) if "parameter" in f.metadata}

    @classmethod
    def from_part(cls, datasheet: Any, mapping: Mapping[str, str] | None = None) -> PartParameters:
        """Every parameter the part's datasheet states, in SI. `mapping={model field: part field}` reads a model field
        from a differently named part field; every other field is read under its own name."""
        fields = cls.typed_fields()
        mapping = dict(mapping or {})
        unknown = sorted(set(mapping) - set(fields))
        if unknown:
            raise KeyError(f"{cls.__name__}.from_part: mapping names {', '.join(unknown)}, no field of {cls.__name__}")
        return cls(**{name: part_value(datasheet, mapping.get(name, name), spec.kind) for name, spec in fields.items()})


__all__ = ["Field", "FieldSpec", "PartParameters", "part_value"]
