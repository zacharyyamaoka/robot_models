"""Acceptance ruler for the docs site's layout (Zach's feedback on the live site, 2026-12-10). FROZEN: builders do not
edit this file; a check they cannot pass is reported as FAIL, never loosened here.

What it pins, observably, from the files the site is built from:

- nav: Home / Tutorial / How-to / Reference / Explanation (Diátaxis, as package_template lays it out), Decisions under
  Explanation, Reference = the all-types table then the 13 type pages in their current order; every nav file exists.
- each type page (docs/reference/types/<type>.md): front-matter title; H1 sections Parameters, Models, Outside,
  Generic in that order; no tabs; Parameters leads with the stock dataclass as Python; Models has a summary table of
  EVERY model with a numeric parameters column and one H2 per model; Outside has a block diagram with the contract's
  port types and a section per port kind (or says plainly the type has no outside).
- the all-types table lists every model key of every type, with a parameters column and no "top physics" column.
- vocabulary: a model is M{rung}.{name}; models sharing a rung are variants; "rung key" is gone from the prose.
- dark mode: every mermaid classDef sets its text colour.
- tutorial: every ```python block runs as shown in a fresh `python -I`.

Zach (2026-12-10): "Diagrams don't show well on dark mode", "to the rung tables please add the columns that shows the
number of paramteres", "update docs to follow our standard layout of daxias", "You are also missing the variant of
rungs in the naming convention", "H1 Models and then H2 for each one with its name", "can we please call them models
agian? and in this table you should show all the models not just the top ones", "lead essential with waht the stock
dataclass clook slike", "I don't see any of the state, status, config, diaginstics, etc associated with each type".
"""

from __future__ import annotations

import dataclasses
import importlib.util
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

from robot_models.interfaces.by_type import CONTRACT_BY_TYPE, TYPES_WITHOUT_OUTSIDE
from robot_models.ladder import discover

pytestmark = pytest.mark.ruler

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"
TOOL = ROOT / "tools" / "make_type_docs.py"
REFERENCE_INDEX = DOCS / "reference" / "index.md"
TYPE_PAGES = DOCS / "reference" / "types"
TUTORIAL = DOCS / "tutorial" / "index.md"
# WHY this order (the frozen path contract): the Reference nav keeps today's type order.
TYPE_ORDER = ("integrated_servo", "bldc_motor", "foc_controller", "gearbox", "conveyor", "gripper", "rigid_body_chain",
              "camera", "depth_camera", "hyperspectral_camera", "encoder", "cable", "aruco_marker")
TOP_NAV = ["Home", "Tutorial", "How-to", "Reference", "Explanation"]
SECTIONS = ["Parameters", "Models", "Outside", "Generic"]
PORT_SECTIONS = ("Command", "State", "Settings", "Status", "Diagnostics", "Utilities")
# A parameter count: "12", "1,417", or "1,417 (8 named + 1,409 weights)".
COUNT = re.compile(r"^\d{1,3}(,\d{3})*(\s*\(.*\))?$")
NAMING = re.compile(r"model key is M\{rung\}\.\{name\}", re.IGNORECASE)

FOUND = discover()
LADDERS = {name: item.ladder for name, item in FOUND.items()}
WITH_OUTSIDE = sorted(CONTRACT_BY_TYPE)
WITHOUT_OUTSIDE = sorted(TYPES_WITHOUT_OUTSIDE)


# --- reading markdown ------------------------------------------------------------------------------------------------

class _TolerantLoader(yaml.SafeLoader):
    """mkdocs.yml carries !!python/name tags (superfences' fence format); read them as plain strings."""


_TolerantLoader.add_multi_constructor(
    "tag:yaml.org,2002:python/", lambda loader, suffix, node: f"python/{suffix}")


def read(path: Path) -> str:
    assert path.is_file(), f"missing: {path.relative_to(ROOT)}"
    return path.read_text(encoding="utf-8")


def mkdocs_config() -> dict:
    return yaml.load(read(ROOT / "mkdocs.yml"), Loader=_TolerantLoader)


def without_fences(text: str) -> str:
    """The text with fenced code blocks blanked, so a '#' comment in code is never read as a heading."""
    out, fenced = [], False
    for line in text.split("\n"):
        if line.lstrip().startswith("```"):
            fenced = not fenced
            out.append("")
            continue
        out.append("" if fenced else line)
    return "\n".join(out)


def fences(text: str) -> list[tuple[str, str]]:
    """[(info string, body)] of every fenced block, in order."""
    return [(match.group(1).strip(), match.group(2))
            for match in re.finditer(r"^```([^\n]*)\n(.*?)^```\s*$", text, re.MULTILINE | re.DOTALL)]


def front_matter(text: str) -> dict:
    match = re.match(r"^---\n(.*?)\n---\n", text, re.DOTALL)
    return yaml.safe_load(match.group(1)) if match else {}


def sections(text: str, level: int) -> list[tuple[str, str]]:
    """[(heading, body)] split on headings of exactly `level` hashes (fenced code ignored)."""
    plain = without_fences(text).split("\n")
    raw = text.split("\n")
    marker = "#" * level + " "
    starts = [index for index, line in enumerate(plain) if line.startswith(marker)]
    return [(plain[start][len(marker):].strip(), "\n".join(raw[start + 1:end]))
            for start, end in zip(starts, [*starts[1:], len(raw)])]


def h1_sections(text: str) -> dict[str, str]:
    return {heading: body for heading, body in sections(text, 1)}


def plain_heading(heading: str) -> str:
    return heading.replace("`", "").replace("\\", "").strip()


def tables(text: str) -> list[tuple[list[str], list[list[str]]]]:
    """[(header cells, rows of cells)] of every pipe table outside code fences."""
    found, lines = [], without_fences(text).split("\n")
    index = 0
    while index < len(lines) - 1:
        if lines[index].lstrip().startswith("|") and re.match(r"^\s*\|?\s*:?-{3,}", lines[index + 1]):
            header = cells(lines[index])
            rows = []
            index += 2
            while index < len(lines) and lines[index].lstrip().startswith("|"):
                rows.append(cells(lines[index]))
                index += 1
            found.append((header, rows))
            continue
        index += 1
    return found


def cells(line: str) -> list[str]:
    line = line.strip().strip("|")
    return [cell.strip() for cell in re.split(r"(?<!\\)\|", line)]


def clean(cell: str) -> str:
    """A cell's text without markdown links' targets, code ticks, emphasis or HTML tags."""
    cell = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", cell)
    cell = re.sub(r"<[^>]+>", "", cell)
    return cell.replace("`", "").replace("*", "").replace("\\", "").strip()


def without_code_spans(text: str) -> str:
    return re.sub(r"`[^`\n]*`", "", without_fences(text))


_SNIPPET = re.compile(r'^(\s*)--8<-- "([^":]+):(\d+):(\d+)"\s*$', re.MULTILINE)
_TAB = re.compile(r'^===[+!]?\s+"([^"]*)"\s*$')


def expanded(text: str) -> str:
    """The text with each `--8<-- "path:first:last"` replaced by those lines of the file, as pymdownx.snippets does."""
    def lines(match: re.Match) -> str:
        indent, path, first, last = match.group(1), match.group(2), int(match.group(3)), int(match.group(4))
        source = (ROOT / path).read_text().split("\n")[first - 1:last]
        assert source, f"snippet {path}:{first}:{last} is empty"
        return "\n".join(indent + line for line in source)
    return _SNIPPET.sub(lines, text)


def untabbed(text: str) -> str:
    """The text with each tab's `=== "Title"` line dropped and its four-space body dedented: what a reader sees."""
    out, in_tab = [], False
    for line in text.split("\n"):
        if _TAB.match(line):
            in_tab = True
            continue
        if in_tab and line and not line.startswith("    "):
            in_tab = False
        out.append(line[4:] if in_tab and line.startswith("    ") else line)
    return "\n".join(out)


def tab_titles(text: str) -> list[str]:
    return [match.group(1) for line in text.split("\n") if (match := _TAB.match(line))]


def tab_bodies(text: str) -> list[str]:
    """The dedented body of every tab."""
    bodies, current = [], None
    for line in text.split("\n"):
        if _TAB.match(line):
            current = []
            bodies.append(current)
            continue
        if current is not None:
            if line and not line.startswith("    "):
                current = None
                continue
            current.append(line[4:])
    return ["\n".join(body) for body in bodies]


def raw_type_page(type_name: str) -> str:
    return read(TYPE_PAGES / f"{type_name}.md")


def type_page(type_name: str) -> str:
    """The page as a reader sees it: tabs flattened, snippets pulled in from the source files."""
    return untabbed(expanded(raw_type_page(type_name)))


def flatten_nav(nav) -> list[str]:
    files = []
    for entry in nav:
        if isinstance(entry, str):
            files.append(entry)
        elif isinstance(entry, dict):
            for value in entry.values():
                files += flatten_nav(value) if isinstance(value, list) else [value]
    return files


def nav_section(nav, title: str):
    for entry in nav:
        if isinstance(entry, dict) and title in entry:
            return entry[title]
    raise AssertionError(f"nav has no {title!r}: {[list(entry) if isinstance(entry, dict) else entry for entry in nav]}")


# --- generated files are current -------------------------------------------------------------------------------------

@pytest.mark.parametrize("flags", [["--check"], ["--site", "--check"]], ids=["readmes", "site"])
def test_generated_files_are_current(flags):
    result = subprocess.run([sys.executable, str(TOOL), *flags], cwd=ROOT, capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr


def test_old_page_locations_are_gone():
    leftovers = [path for path in (DOCS / "overview.md", DOCS / "types") if path.exists()]
    assert not leftovers, f"moved to reference/ (Diátaxis): {[str(path.relative_to(ROOT)) for path in leftovers]}"


# --- nav (Diátaxis) --------------------------------------------------------------------------------------------------

def test_nav_top_level_is_diataxis():
    nav = mkdocs_config()["nav"]
    top = [entry if isinstance(entry, str) else next(iter(entry)) for entry in nav]
    assert top == TOP_NAV


def test_decisions_live_under_explanation_and_list_every_pep():
    explanation = nav_section(mkdocs_config()["nav"], "Explanation")
    assert isinstance(explanation, list)
    decisions = nav_section(explanation, "Decisions")
    listed = set(flatten_nav(decisions if isinstance(decisions, list) else [decisions]))
    assert "peps/index.md" in listed
    peps = {f"peps/{path.name}" for path in (DOCS / "peps").glob("[0-9][0-9][0-9][0-9]-*.md")}
    assert peps - listed == set(), f"PEPs missing from Decisions: {sorted(peps - listed)}"


def test_reference_nav_is_the_table_then_every_type_in_order():
    reference = nav_section(mkdocs_config()["nav"], "Reference")
    files = flatten_nav(reference if isinstance(reference, list) else [reference])
    assert files == ["reference/index.md", *[f"reference/types/{name}.md" for name in TYPE_ORDER]]
    assert set(TYPE_ORDER) == set(LADDERS), "a type was added or removed: the ruler's TYPE_ORDER is stale"


def test_every_nav_file_exists():
    missing = [path for path in flatten_nav(mkdocs_config()["nav"])
               if not path.startswith(("http://", "https://")) and not (DOCS / path).is_file()]
    assert not missing, f"nav files that do not exist: {missing}"


# --- each type page --------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("type_name", TYPE_ORDER)
def test_type_page_title_sections_and_no_tabs(type_name):
    text = type_page(type_name)
    assert str(front_matter(text).get("title", "")).strip(), "front matter needs a title"
    headings = [plain_heading(heading) for heading, _ in sections(text, 1)]
    assert headings == SECTIONS, f"H1 sections: {headings}"
    # WHY tabs are allowed but never hold a heading (Zach 2026-12-10, Table | Source tabs): Material's table of
    # contents cannot see a heading inside a tab, which is why the old Outside / Inside / Generic tabs went.
    for body in tab_bodies(raw_type_page(type_name)):
        inner = [line for line in without_fences(body).split("\n") if line.startswith("#")]
        assert not inner, f"a heading inside a tab: {inner[:3]}"


@pytest.mark.parametrize("type_name", TYPE_ORDER)
def test_parameters_section_leads_with_the_stock_dataclass(type_name):
    ladder = LADDERS[type_name]
    body = h1_sections(type_page(type_name)).get("Parameters", "")
    blocks = fences(body)
    assert blocks, "the Parameters section has no code block"
    info, code = blocks[0]
    assert info.split()[0:1] == ["python"], f"first code block is {info!r}, not python"
    if ladder.datasheet is not None:
        cls = ladder.datasheet
        assert cls.__name__ in code, f"{cls.__name__} not named in the first code block"
        # A subclass's Source tab also shows the classes it inherits fields from, each its own block.
        every_block = "\n".join(body for info_, body in blocks if info_.split()[0:1] == ["python"])
        missing = [field.name for field in dataclasses.fields(cls)
                   if not re.search(rf"\b{re.escape(field.name)}\b", every_block)]
        assert not missing, f"{cls.__name__} fields missing from the code block: {missing}"
        source = cls.__module__.replace(".", "/") + ".py"
        assert f"github.com/zacharyyamaoka/robot_models/blob/main/src/{source}" in body, \
            f"no link to the class's source src/{source}"
    else:
        missing = [name for name in ladder.names if not re.search(rf"\b{re.escape(name)}\b", code)]
        assert not missing, f"vocabulary names missing from the code block: {missing}"
    vocabulary = [header for header, _ in tables(body)]
    assert any("name" in [clean(cell).lower() for cell in header] for header in vocabulary), \
        "no vocabulary table (name, unit, meaning, which models read it)"
    raw = h1_sections(raw_type_page(type_name)).get("Parameters", "")
    assert tab_titles(raw)[:2] == ["Table", "Source"], f"Parameters tabs: {tab_titles(raw)}"
    assert _SNIPPET.search(raw), "the Source tab must include the real file lines (--8<-- path:first:last)"


def _models_summary(body: str) -> tuple[list[str], list[list[str]]]:
    plain = without_fences(body).split("\n")
    first_h2 = next((index for index, line in enumerate(plain) if line.startswith("## ")), len(plain))
    before = "\n".join(body.split("\n")[:first_h2])
    for header, rows in tables(before):
        if any(clean(cell).lower().startswith("parameters") for cell in header):
            return header, rows
    raise AssertionError("no Models summary table with a 'parameters' column before the first model's H2")


@pytest.mark.parametrize("type_name", TYPE_ORDER)
def test_models_section_has_every_model(type_name):
    ladder = LADDERS[type_name]
    body = h1_sections(type_page(type_name)).get("Models", "")
    assert any(info.startswith("mermaid") for info, _ in fences(body)), "no ladder diagram in Models"
    header, rows = _models_summary(body)
    names = [clean(cell).lower() for cell in header]
    assert not any(re.search(r"rungs|rung\(s\)", name) for name in names), f"summary header: {header}"
    column = next(index for index, name in enumerate(names) if name.startswith("parameters"))
    counts = [clean(row[column]) if column < len(row) else "" for row in rows]
    bad = [count for count in counts if not COUNT.match(count)]
    assert not bad, f"parameters cells that are not counts: {bad}"
    in_table = [key for key in ladder.keys if any(re.search(rf"(?<![\w.]){re.escape(key)}(?!\w)", clean(" ".join(row)))
                                                     for row in rows)]
    assert sorted(in_table) == sorted(ladder.keys), f"models missing from the summary: {set(ladder.keys) - set(in_table)}"
    assert len(rows) == len(ladder.keys), f"{len(rows)} summary rows for {len(ladder.keys)} models"
    h2_keys = [plain_heading(heading).split()[0] for heading, _ in sections(body, 2)]
    assert sorted(h2_keys) == sorted(ladder.keys), f"H2 per model: {h2_keys} vs {list(ladder.keys)}"


@pytest.mark.parametrize("type_name", WITH_OUTSIDE)
def test_outside_section_has_the_block_diagram_and_port_sections(type_name):
    contract = CONTRACT_BY_TYPE[type_name]
    body = h1_sections(type_page(type_name)).get("Outside", "")
    diagrams = [code for info, code in fences(body) if info.startswith("mermaid")]
    flowcharts = [code for code in diagrams if re.match(r"\s*(%%.*\n\s*)*(flowchart|graph)\s+LR", code)]
    assert flowcharts, "no mermaid 'flowchart LR' block diagram in Outside"
    diagram = flowcharts[0]
    types = [contract.read_type, contract.settings_type] + ([contract.command_type] if contract.command_type else [])
    missing = [kind.__name__ for kind in types if kind.__name__ not in diagram]
    assert not missing, f"port types missing from the block diagram: {missing}"
    headings = [plain_heading(heading) for heading, _ in sections(body, 2)]
    absent = [name for name in PORT_SECTIONS if not any(heading.startswith(name) for heading in headings)]
    assert not absent, f"Outside lacks sections {absent}; has {headings}"


@pytest.mark.parametrize("type_name", WITHOUT_OUTSIDE)
def test_types_without_an_outside_say_so(type_name):
    body = h1_sections(type_page(type_name)).get("Outside", "")
    assert re.search(r"no outside|has no outside|without an outside|does not have an outside", body, re.IGNORECASE), \
        "the Outside section must say plainly that this type has no outside, and why"


# --- the all-types table ---------------------------------------------------------------------------------------------

def test_reference_index_lists_every_model_of_every_type():
    text = read(REFERENCE_INDEX)
    assert "top physics" not in text.lower()
    candidates = [(header, rows) for header, rows in tables(text)
                  if any(clean(cell).lower().startswith("parameters") for cell in header)]
    assert candidates, "no all-types table with a 'parameters' column"
    header, rows = max(candidates, key=lambda table_: len(table_[1]))
    lines = [" ".join(row) for row in rows]

    def starts(type_name: str) -> int:
        page = f"types/{type_name}.md"
        for index, line in enumerate(lines):
            if page in line:
                return index
        raise AssertionError(f"{type_name}: no row links its page {page}")

    order = sorted((starts(name), name) for name in LADDERS)
    problems = {}
    for position, (start, name) in enumerate(order):
        end = order[position + 1][0] if position + 1 < len(order) else len(lines)
        group = clean(" ".join(lines[start:end]))
        missing = [key for key in LADDERS[name].keys if not re.search(rf"(?<![\w.]){re.escape(key)}(?!\w)", group)]
        if missing:
            problems[name] = missing
    assert not problems, f"model keys missing from the all-types table: {problems}"


# --- vocabulary ------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("path", ["README.md", "docs/TYPES.md", "docs/reference/index.md",
                                  "docs/explanation/domain-model.md"])
def test_naming_convention_names_variants(path):
    text = read(ROOT / path).replace("`", "").replace("\\", "")
    match = NAMING.search(text)
    assert match, f"{path}: no 'A model key is M{{rung}}.{{name}}' naming sentence"
    nearby = text[match.start():match.start() + 800]
    assert "variant" in nearby.lower(), f"{path}: the naming sentence does not say models sharing a rung are variants"


def _generated_site_files() -> list[Path]:
    return [DOCS / "index.md", REFERENCE_INDEX, DOCS / "TYPES.md",
            *[TYPE_PAGES / f"{name}.md" for name in TYPE_ORDER],
            *[ROOT / "src" / "robot_models" / item.folder / "README.md" for item in FOUND.values()]]


def test_generated_prose_never_says_rung_key():
    offenders = [str(path.relative_to(ROOT)) for path in _generated_site_files()
                 if re.search(r"\brung keys?\b", without_code_spans(read(path)), re.IGNORECASE)]
    assert not offenders, f"'rung key' in generated prose (a model key is M{{rung}}.{{name}}): {offenders}"


def test_no_table_header_lists_models_as_rungs():
    offenders = []
    for path in [REFERENCE_INDEX, *[TYPE_PAGES / f"{name}.md" for name in TYPE_ORDER]]:
        for header, _ in tables(read(path)):
            for cell in header:
                if re.search(r"\brungs\b|rung\(s\)", clean(cell), re.IGNORECASE):
                    offenders.append(f"{path.relative_to(ROOT)}: {cell}")
    assert not offenders, f"columns that call models rungs: {offenders}"


# --- dark mode -------------------------------------------------------------------------------------------------------

def test_every_class_def_sets_its_text_colour():
    lines = [(path, line.strip()) for path in _generated_site_files() for line in read(path).split("\n")
             if line.strip().startswith("classDef ")]
    assert lines, "no classDef found: the ladder diagrams lost their styling"
    bare = [f"{path.relative_to(ROOT)}: {line}" for path, line in lines if not re.search(r"(^|[\s,])color\s*:", line)]
    assert not bare, f"classDef without an explicit text colour (unreadable in slate): {bare[:5]}"


# --- tutorial --------------------------------------------------------------------------------------------------------

def _interpreter() -> str:
    venv = ROOT / ".venv" / "bin" / "python"
    return str(venv) if venv.is_file() else sys.executable


def test_tutorial_python_blocks_run_standalone(tmp_path):
    blocks = [code for info, code in fences(read(TUTORIAL)) if info.split()[0:1] == ["python"]]
    assert blocks, "the tutorial has no python code block"
    environment = {**os.environ, "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1", "MKL_NUM_THREADS": "1"}
    environment.pop("PYTHONPATH", None)
    for number, code in enumerate(blocks, start=1):
        script = tmp_path / f"block_{number}.py"
        script.write_text(code, encoding="utf-8")
        result = subprocess.run([_interpreter(), "-I", str(script)], cwd=tmp_path, capture_output=True, text=True,
                                env=environment, timeout=300)
        assert result.returncode == 0, f"tutorial block {number} failed:\n{code}\n---\n{result.stderr[-2000:]}"


# --- the site builds -------------------------------------------------------------------------------------------------

@pytest.mark.skipif(any(importlib.util.find_spec(name) is None for name in ("mkdocs", "material")),
                    reason="the docs group is not installed (uv sync --group docs)")
def test_mkdocs_build_strict(tmp_path):
    result = subprocess.run([sys.executable, "-m", "mkdocs", "build", "--strict", "-f", str(ROOT / "mkdocs.yml"),
                             "-d", str(tmp_path / "site")], cwd=ROOT, capture_output=True, text=True, timeout=600)
    assert result.returncode == 0, result.stdout[-3000:] + result.stderr[-3000:]
