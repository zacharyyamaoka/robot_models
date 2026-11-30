"""Generic parts (PEP 0006): a parametric part of every type, with a default and a reasonable range per parameter.

    from robot_models.generic import generic, fill
    servo = generic("integrated_servo", peak_torque=40.0, max_output_speed=3.0)
    belt = generic("conveyor", belt_length=3.0, belt_width=0.6, max_belt_speed=0.4)
    filled = fill("integrated_servo", "M3.stribeck", {"gear_ratio": 6.0}, part="<catalogue id>")
    filled.generic        # the names the generic servo filled: the label travels with the values

WHY (Zach, Daily Note 2026-11-30, "robot parts indepdent"): "First you can solve it basically with generic robot parts.
These are like paramteric robot parts, where you can set the values often your self ... the idea is to let you optimize
over a smooth surface, and then you can pick the rea part later on that gets cloests to what you actually want"; in chat:
"an abstract, generic or parametric, perhaps generic is the right word for each robot model, that we can always fall
back to!".

- A type's defaults live in `generic/by_type/<type>.py` as `DEFAULTS = {name: Default(...)}`, found by file name (no
  registry). They are out of the type folders on purpose: a type folder holds names and equations only (PEP 0004).
- `generic(type, **values)` sets values by the type's own parameter names; one outside its range raises
  `OutsideRange` unless `allow_outside=True`, an unknown name raises `UnknownParameter`.
- `fill(type, rung, stated)` tops a part's stated values up from the generic part for everything the rung reads, and
  reports which are generic. It builds on the ladder's fallback: `reached` is how far down the chain the stated
  values alone would have had to fall.

Stdlib only, like robot_models.ladder; `GenericPart.as_values()` imports robot_msgs when called.
"""

from __future__ import annotations

import difflib
import functools
import importlib
from collections.abc import Mapping

from robot_models.generic.default import BASES, Default, numbers_in
from robot_models.generic.errors import OutsideRange, UnknownParameter
from robot_models.generic.filled import Filled
from robot_models.generic.generic_part import GENERIC_PREFIX, GenericPart
from robot_models.ladder import Ladder, ladders

# WHY these three, in this order (Zach's "3 machines", Daily Note 2026-11-30: "First we can see like what would the
# ideal use machin elook like? Then ... what parts avaliable are there that can get use as close as possible ... and
# then finally we can calibrate the real robot to thoose actual parts"): how real a robot's PARTS are. How real its
# SIMULATION is is a different axis: the rung (M0..M7) a model runs at.
REALNESS = {
    "generic": "the ideal machine: a part of the type with values you set",
    "catalogue": "the practical machine: a real part from the catalogue, at its maker's or seller's values",
    "calibrated": "the real copy: that part's values fitted on one unit",
}


@functools.lru_cache(maxsize=None)
def _ladders() -> dict[str, Ladder]:
    return ladders()


def _ladder(type_name: str) -> Ladder:
    found = _ladders()
    if type_name not in found:
        near = difflib.get_close_matches(type_name, list(found), n=1)
        hint = f" (did you mean {near[0]!r}?)" if near else ""
        raise KeyError(f"no part type {type_name!r}{hint}; the types: {', '.join(sorted(found))}")
    return found[type_name]


@functools.lru_cache(maxsize=None)
def _defaults(type_name: str) -> Mapping[str, Default]:
    ladder = _ladder(type_name)
    module = importlib.import_module(f"robot_models.generic.by_type.{type_name}")
    table = dict(module.DEFAULTS)
    missing = sorted(set(ladder.names) - set(table))
    extra = sorted(set(table) - set(ladder.names))
    if missing or extra:
        raise ValueError(f"generic {type_name}: defaults must cover its vocabulary exactly (missing {missing or 'none'};"
                         f" not parameters: {extra or 'none'})")
    return table


def defaults(type_name: str) -> dict[str, Default]:
    """{parameter: Default} of a type's generic part, in vocabulary order."""
    table = _defaults(type_name)
    return {name: table[name] for name in _ladder(type_name).names}


def _check_name(ladder: Ladder, name: str) -> None:
    if name in ladder.names:
        return
    try:
        canonical = ladder.canonical(name)
        raise UnknownParameter(f"{name!r} is another name for {ladder.type}'s {canonical!r}: set {canonical}=... (in "
                               f"{ladder.parameter(canonical).unit or 'its SI unit'})")
    except KeyError as error:
        if isinstance(error, UnknownParameter):
            raise
    near = difflib.get_close_matches(name, ladder.names, n=1)
    hint = f" (did you mean {near[0]!r}?)" if near else ""
    raise UnknownParameter(f"{ladder.type} has no parameter {name!r}{hint}")


def generic(type_name: str, *, allow_outside: bool = False, **values: object) -> GenericPart:
    """A generic part of `type_name`, its defaults with `values` set on top (by the type's own names, SI units).

    A value outside its reasonable range raises OutsideRange, unless `allow_outside` (the part then lists it in
    `outside_range`, and its Values carry no range for it).
    """
    ladder = _ladder(type_name)
    table = defaults(type_name)
    outside = []
    for name, value in values.items():
        _check_name(ladder, name)
        if not table[name].contains(value):
            if not allow_outside:
                default = table[name]
                raise OutsideRange(f"{type_name}.{name} = {value!r} is outside its range [{default.low}, "
                                   f"{default.high}] ({default.range_basis}: {default.range_why or default.why}); "
                                   f"pass allow_outside=True to mean it")
            outside.append(name)
    merged = {name: default.value for name, default in table.items()}
    merged.update(values)
    units = {parameter.name: parameter.unit for parameter in ladder.vocabulary}
    return GenericPart(type_name, merged, table, tuple(values), tuple(outside), units)


def fill(type_name: str, rung: str, stated: Mapping[str, object] | None = None, *, part: str = "",
         optional: bool = True, part_realness: str = "catalogue") -> Filled:
    """Every value `rung` reads for one part: the part's `stated` values, the type's generic values for the rest.

    `optional` False fills only what the rung needs (`ladder.parameters`); True also what it reads when stated
    (`ladder.holds`). A stated value is kept as stated, even outside the generic range: it is the part's.
    """
    if part_realness not in ("catalogue", "calibrated"):
        raise ValueError(f"part_realness is 'catalogue' or 'calibrated', not {part_realness!r}")
    ladder = _ladder(type_name)
    stated = dict(stated or {})
    for name in stated:
        _check_name(ladder, name)
    wanted = ladder.holds(rung) if optional else ladder.parameters(rung)
    table = defaults(type_name)
    values = {name: stated[name] if name in stated else table[name].value for name in wanted}
    filled_by_generic = tuple(name for name in wanted if name not in stated)
    reached = ""
    if stated:
        # WHY the ladder's own chain (PEP 0004 fallback): the generic part fills values; it never invents a rung
        reached = next((key for key in ladder.fallback(rung) if set(ladder.parameters(key)) <= set(stated)), "")
    return Filled(type_name, rung, values, tuple(name for name in wanted if name in stated), filled_by_generic,
                  reached, part or GENERIC_PREFIX + type_name, part_realness)


def is_generic(part_id: str | None) -> bool:
    """True for a generic part's id (generic/<type>)."""
    return bool(part_id) and str(part_id).startswith(GENERIC_PREFIX)


__all__ = [
    "BASES",
    "GENERIC_PREFIX",
    "REALNESS",
    "Default",
    "Filled",
    "GenericPart",
    "OutsideRange",
    "UnknownParameter",
    "defaults",
    "fill",
    "generic",
    "is_generic",
    "numbers_in",
]
