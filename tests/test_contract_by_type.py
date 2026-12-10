"""The part type -> contract map is code, and PEP 0009's table is held to it.

WHY parse the PEP (docs/peps/0009-which-types-have-an-outside.md, decision 5): the map used to live only in the docs
generator, so nothing joined the record of *why* a type has an outside to the code that says it does. Reading the
markdown table here means the PEP and `robot_models.interfaces.by_type` cannot drift apart without a red test.
"""

from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

from robot_models.interfaces import CONTRACTS
from robot_models.interfaces.by_type import CONTRACT_BY_TYPE, TYPES_WITHOUT_OUTSIDE
from robot_models.ladder import ladders

ROOT = Path(__file__).resolve().parents[1]
PEP = next((ROOT / "docs" / "peps").glob("0009-*.md"))
NO_LADDER = "—"  # WHY: the PEP's table writes the host computer's (COMPUTE) missing ladder as an em dash


def _code_spans(cell: str) -> list[str]:
    return re.findall(r"`([^`]+)`", cell)


def pep_table() -> dict[str, tuple[str, str]]:
    """{part type: (contract constant, Contract.key)} for every row of PEP 0009's "types with an outside" table,
    COMPUTE's no-ladder row keyed by NO_LADDER."""
    rows: dict[str, tuple[str, str]] = {}
    lines = PEP.read_text(encoding="utf-8").splitlines()
    header = next(i for i, line in enumerate(lines) if line.lstrip().startswith("| part type (ladder)"))
    for line in lines[header + 2:]:
        line = line.strip()
        if not line.startswith("|"):
            break
        type_cell, contract_cell, key_cell = [cell.strip() for cell in line.strip("|").split("|")][:3]
        type_spans = _code_spans(type_cell)
        part_type = type_spans[0] if type_spans else NO_LADDER
        rows[part_type] = (_code_spans(contract_cell)[0], _code_spans(key_cell)[0])
    return rows


def test_the_pep_table_parses():
    table = pep_table()
    assert NO_LADDER in table and table[NO_LADDER] == ("COMPUTE", "compute")
    assert len(table) == 8


def test_every_ladder_type_is_in_exactly_one_set():
    types = set(ladders())
    with_outside = set(CONTRACT_BY_TYPE)
    without = set(TYPES_WITHOUT_OUTSIDE)
    assert not with_outside & without, f"in both: {sorted(with_outside & without)}"
    assert with_outside | without == types, (
        f"missing: {sorted(types - with_outside - without)}; not a ladder: {sorted((with_outside | without) - types)}")


def test_every_contract_is_one_of_interfaces_contracts():
    for part_type, contract in CONTRACT_BY_TYPE.items():
        assert CONTRACTS.get(contract.key) is contract, part_type


def test_the_map_equals_pep_0009s_table():
    import robot_models.interfaces as interfaces  # noqa: PLC0415

    table = pep_table()
    laddered = {part_type: row for part_type, row in table.items() if part_type != NO_LADDER}
    assert {part_type: contract.key for part_type, contract in CONTRACT_BY_TYPE.items()} == {
        part_type: key for part_type, (_, key) in laddered.items()}
    for part_type, (constant, key) in laddered.items():
        assert getattr(interfaces, constant) is CONTRACT_BY_TYPE[part_type], part_type
        assert CONTRACTS[key] is CONTRACT_BY_TYPE[part_type], part_type
    # WHY: the one outside without a ladder must stay out of the type map (it has no part type to key it by).
    assert CONTRACTS[table[NO_LADDER][1]] not in CONTRACT_BY_TYPE.values()


def test_types_without_outside_are_the_ones_pep_0009_names():
    text = PEP.read_text(encoding="utf-8")
    decisions = text[text.index("3. **Inside + generic only**"):text.index("5. **One source of the map.**")]
    named = set(_code_spans(decisions))
    for part_type in TYPES_WITHOUT_OUTSIDE:
        assert part_type in named, f"{part_type} has no outside, but PEP 0009 decisions 3-4 do not name it"


def test_make_type_docs_check_still_passes():
    result = subprocess.run([sys.executable, str(ROOT / "tools" / "make_type_docs.py"), "--check"],
                            cwd=ROOT, capture_output=True, text=True, check=False)
    assert result.returncode == 0, f"{result.stdout}{result.stderr}"
