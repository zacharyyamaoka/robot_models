"""`PartParameters`: a part type's parameters as the models read them, SI numbers, bound from a part's datasheet.

    from robot_models.actuators.servo import BldcMotor
    motor = BldcMotor.from_part(datasheet)                                  # every field the datasheet states, in SI
    motor = BldcMotor.from_part(datasheet, mapping={"peak_torque": "rated_torque"})   # model field <- part key
    drive = FocController.from_part(part)       # a robotparts part: its datasheet, through its own parameter_mapping
    motor.kv                                                                # 13.5 (rad/(s·V)), from 129 rpm/V
    BldcMotor.missing(datasheet)                                            # ["mass", ...]: fields it lacks

A type is a frozen dataclass, one field per parameter, each declared with `Field(units, definition)`; its fields ARE
rung M1.datasheet of the type's ladder (`ladder.datasheet_vocabulary`).

WHY `from_part` (Zach, Daily Note 2026-12-10: "`BldcMotor.from_part()` ... a clean way of doing the binding. and then
you can optionally pass in a mapping between spec and the values"): the datasheet is assembled in robotparts, from
its sources, FREE FORM (robotparts PEP 0012, revised 2026-12-10: "the datasheet should be type Datasheet. and it just
holds free form spec. you shouldn't directly fill in the Bldc motor from here. thats a later step"). This is that later
step, and the first and only place a model type meets a part: each field's unit, kind and sign are checked here,
against the type's own declaration, never in robotparts.

Duck-typed: the datasheet is anything with `.specs` (a robotparts `Datasheet`) or a plain mapping, {part key: value};
a value with `.value` and `.unit` (a robotparts `Spec`) is converted with this package's own units, a plain number
is taken as SI already. robot_models never imports robotparts (tests/test_no_robotparts_import.py). Stdlib only.
"""

from __future__ import annotations

import dataclasses
import difflib
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any


@dataclass(frozen=True)
class FieldSpec:
    """What a parameter is: its unit family (`units`: each spelling with its SI factor; `ladder.si_unit` names the SI
    one), its definition, its kind (number | integer | text), and whether it must be > 0."""

    units: Mapping[str, float]
    definition: str
    kind: str = "number"
    positive: bool = False

    @property
    def unit(self) -> str:
        return next(iter(self.units), "")


def Field(units: Mapping[str, float], definition: str, *, kind: str = "number", positive: bool = False) -> Any:
    """Declare a parameter of a part type. WHY a capitalised function returning a dataclass field: the pydantic /
    SQLModel spelling (`x: T = Field(...)`), read as a declaration."""
    return field(default=None, kw_only=True, metadata={"parameter": FieldSpec(dict(units), definition, kind, positive)})


def from_part_source(source: Any, mapping: Mapping[str, str] | None, fields: Any) -> tuple[Any, dict[str, str]]:
    """(datasheet, mapping) for `from_part(source, mapping)`. `source` is a robotparts part (it has `parameter_mapping`:
    its datasheet, then the part's own {standard parameter: datasheet key}, the entries for `fields` only, with an
    explicit `mapping` laid over it) or anything else from_part reads (a datasheet, a mapping, bound parameters),
    passed through with `mapping` as given.

    WHY the part carries the mapping (Zach, 2026-12-11): "each robot part has its own datasheet, and it can just hold an
    internal mapping from its datasheet to our standard parameters". WHY only `fields`: one part's mapping serves
    every type that reads it (a moteus board's model and its driver config), so a name another type reads is no error
    here, while an explicit `mapping=` still refuses a name this type does not have."""
    part_mapping = getattr(source, "parameter_mapping", None)
    explicit = dict(mapping or {})
    if part_mapping is None or isinstance(source, Mapping):
        return source, explicit
    sheet = getattr(source, "datasheet", None)
    merged = {name: key for name, key in dict(part_mapping).items() if name in fields}
    merged.update(explicit)
    return (sheet if sheet is not None else source), merged


def part_specs(datasheet: Any) -> Mapping[str, Any] | None:
    """A part's datasheet as {part key: value}: its `.specs` (robotparts' free-form `Datasheet`), or itself when it is
    a mapping; None for an object read by attribute (a type's parameters already bound)."""
    specs = getattr(datasheet, "specs", None)
    if isinstance(specs, Mapping):
        return specs
    if isinstance(datasheet, Mapping):
        return datasheet
    return None


def part_value(datasheet: Any, name: str, kind: str = "number", spec: FieldSpec | None = None,
               where: str = "") -> Any:
    """`name` as a part's datasheet states it, in SI, or None. Read from its specs (or, for an object with none, its
    attribute). With the field's `spec`, a stated value (`.value`, `.unit`) is checked and converted with the field's
    own units; without one, a value with `.si` converts itself. A plain value is SI already."""
    specs = part_specs(datasheet)
    if specs is not None:
        value = specs.get(name)
    else:
        value = getattr(datasheet, name, None)
        if value is None:
            value = (getattr(datasheet, "extra", None) or {}).get(name)
    if value is None:
        return None
    if spec is not None and hasattr(value, "value") and hasattr(value, "unit"):
        return converted(value, spec, where or name)
    if hasattr(value, "si"):
        return value.si if kind == "number" else value.value
    return value


def converted(stated: Any, spec: FieldSpec, where: str) -> Any:
    """One stated value as the field reads it: in one of its units, of its kind, positive when it must be; else a loud
    refusal naming the field and the units it takes."""
    value, unit = stated.value, stated.unit or ""
    if isinstance(value, dict):
        raise TypeError(f"{where} is stated per column ({value!r}): the part file picks one column")
    if spec.kind == "text":
        if not isinstance(value, str):
            raise TypeError(f"{where} is {value!r}: a text is needed")
        return value
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise TypeError(f"{where} is {value!r}: a number is needed")
    if unit not in spec.units:
        accepted = ", ".join(repr(u) for u in spec.units) or "none"
        raise ValueError(f"{where}: unit {unit!r} is not one this field takes ({accepted}); {spec.definition}")
    if spec.kind == "integer" and not float(value).is_integer():
        raise ValueError(f"{where} is {value!r}: a whole number is needed")
    if spec.positive and value <= 0:
        raise ValueError(f"{where} is {value!r}: it must be > 0")
    if spec.kind == "integer":
        return int(value)
    return value * spec.units[unit]


@dataclass(frozen=True)
class PartParameters:
    """The base of every part type's parameters. A field nobody states is None."""

    @classmethod
    def typed_fields(cls) -> dict[str, FieldSpec]:
        """Every parameter of this type, {name: FieldSpec}, in declaration order."""
        return {f.name: f.metadata["parameter"] for f in dataclasses.fields(cls) if "parameter" in f.metadata}

    @classmethod
    def _mapping(cls, mapping: Mapping[str, str] | None) -> dict[str, str]:
        mapping = dict(mapping or {})
        unknown = sorted(set(mapping) - set(cls.typed_fields()))
        if unknown:
            raise KeyError(f"{cls.__name__}.from_part: mapping names {', '.join(unknown)}, no field of {cls.__name__}")
        return mapping

    @classmethod
    def _source(cls, datasheet: Any, mapping: Mapping[str, str] | None) -> tuple[Any, dict[str, str]]:
        cls._mapping(mapping)  # an explicit mapping naming no field refuses, as before
        return from_part_source(datasheet, mapping, cls.typed_fields())

    @classmethod
    def from_part(cls, datasheet: Any, mapping: Mapping[str, str] | None = None) -> PartParameters:
        """Every parameter the part's datasheet states, in SI. `datasheet` is a robotparts part (its datasheet, read
        through the part's own `parameter_mapping`) or a datasheet. `mapping={model field: part key}` reads a model
        field from a differently named part key, over the part's own mapping; every other field is read under its own
        name. A value in a unit the field does not take, of the wrong kind, or ≤ 0 where it must be positive refuses,
        naming the field."""
        datasheet, mapping = cls._source(datasheet, mapping)
        values = {}
        for name, spec in cls.typed_fields().items():
            key = mapping.get(name, name)
            where = f"{cls.__name__}.{name}" + (f" (part key {key})" if key != name else "")
            values[name] = part_value(datasheet, key, spec.kind, spec, where)
        return cls(**values)

    @classmethod
    def missing(cls, datasheet: Any, mapping: Mapping[str, str] | None = None) -> list[str]:
        """The fields of this type the part's datasheet states nothing for, in declaration order: so "N of M fields
        stated" is `len(fields) - len(missing)`, computed where the type lives."""
        datasheet, mapping = cls._source(datasheet, mapping)
        return [name for name in cls.typed_fields() if part_value(datasheet, mapping.get(name, name)) is None]

    @classmethod
    def near_misses(cls, datasheet: Any, mapping: Mapping[str, str] | None = None) -> dict[str, str]:
        """{part key: field} for each key the type does not read that is spelled almost like one of its fields
        (`nominal_votlage` -> nominal_voltage): a free-form datasheet takes any key, so a typo shows up here, even
        when another source states the field under its right name."""
        datasheet, mapping = cls._source(datasheet, mapping)
        specs = part_specs(datasheet) or {}
        fields = list(cls.typed_fields())
        read = {mapping.get(name, name) for name in fields}
        out = {}
        for key in specs:
            if key not in read:
                near = difflib.get_close_matches(key, fields, n=1, cutoff=0.8)
                if near:
                    out[key] = near[0]
        return out


__all__ = ["Field", "FieldSpec", "PartParameters", "converted", "from_part_source", "part_specs", "part_value"]
