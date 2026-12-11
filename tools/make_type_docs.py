"""Write the browsable docs of the type ladders (PEP 0004): a README.md in each type folder, and docs/TYPES.md.

    python tools/make_type_docs.py            # write every generated file whose text changed
    python tools/make_type_docs.py --check    # name each stale or missing file and exit 1; writes nothing
    python tools/make_type_docs.py --site     # the docs site's pages (docs/index.md, docs/reference/**)

Each type folder's README.md is generated from that folder's `ladder.py` (its `LADDER`) and the works in
`robot_models.references`: the ladder as a mermaid flowchart, the models (base, parameter count, needed and optional
names, code folder, equation, references), the wear, the vocabulary, the aliases, the packed and deployment-only names,
and the reference list. docs/TYPES.md indexes the types.

Words (Zach, 2026-12-10: "can we please call them models agian?"): a MODEL is one entry, M2.ceiling_heat; its RUNG
(level) is the M-number, M0 to M7; models sharing a rung are VARIANTS of each other. The code's own identifiers
(`Rung`, `Ladder.rung()`, the `rung-m3-stribeck` anchors) keep their names: only the prose changed.

Edit a ladder, never a generated file, then run this from the repo root; tests/test_type_docs.py fails while any
generated file is stale.

WHY one README per type folder, with an anchored row per rung (the v1 browsing choice of 2026-11-16: "the folder
tree in Obsidian and VS Code, with a README per rung", as robotparts' rungs already have): a rung that runs code has a
folder of its own (actuators/rungs/<word>/), and its README.md came with that code; the rung's row links it. Every
other rung is data in its type's ladder.py with no folder to hold a README, so its README is its row in the type
folder's README, one link away (#rung-m3-stribeck). A folder per rung that holds no code would be a deliberate
deviation from mirroring the parts tree; an anchored row keeps one link per rung without one.

WHY generated: a README written by hand drifts from its ladder the first time a lane adds an alias.

Stdlib only. The output is deterministic, with no timestamps, so --check compares text: authored order is kept where
it means something (rungs bottom up, the vocabulary by the rung that first reads it), names are sorted elsewhere.
"""

from __future__ import annotations

import argparse
import ast
import importlib
import inspect
import posixpath
import re
import sys
import textwrap
from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path, PurePosixPath

ROOT = Path(__file__).resolve().parents[1]
# WHY this checkout's src first: a worktree documents its own ladders, never an editable install of another checkout.
sys.path.insert(0, str(ROOT / "src"))

from robot_models import references as references_module
# WHY robot_drivers (docs/peps/0014): the part outsides moved there; a type page still shows its type's outside, so the
# docs build (never the package) needs robot_drivers installed beside robot_models.
from robot_drivers.by_type import CONTRACT_BY_TYPE
from robot_models.ladder import (
    DEPLOYMENT_ROLES,
    LEARNED_LEVEL,
    RESIDUAL_LEVEL,
    TOP_PHYSICS_LEVEL,
    WEAR_LAWS,
    Alias,
    Found,
    Ladder,
    Reference,
    Rung,
    discover,
)

GENERATOR = PurePosixPath("tools/make_type_docs.py")
REGENERATE = "python tools/make_type_docs.py"
PACKAGE = Path(inspect.getsourcefile(discover)).resolve().parent  # src/robot_models, as imported above
PACKAGE_OUT = PurePosixPath("src/robot_models")                     # the same folder, relative to the repo root
INDEX = PurePosixPath("docs/TYPES.md")
PEP = PurePosixPath("docs/peps/0004-model-ladders-by-type.md")
# WHY written out here: the stack line is the package docstring's and the repo README's (PEP 0004 "Layering"); the
# index repeats it so a reader who lands on docs/TYPES.md sees where the types sit.
STACK_PROSE = ("robot_msgs ← robot_models ← robot_parts ← robot_descriptions, with sim2real on top (each package "
               "builds on the one to its left)")
NONE = "—"

# WHY explicit text colours on every class: GitHub draws mermaid on a dark page in dark mode, and a light fill with
# the dark theme's light text would be unreadable; each class sets its own fill, stroke and text colour. The docs site
# (Material) overrides a classDef's text colour, so docs/stylesheets/extra.css turns its diagram text dark in slate.
MERMAID_CLASSES = {
    "physics": "fill:#e8f1fb,stroke:#2f6aa3,color:#10243a",
    "wear": "fill:#e8f1fb,stroke:#2f6aa3,color:#10243a,stroke-dasharray:6 3",
    "residual": "fill:#fdf0dc,stroke:#b06a00,color:#3a2400",
    "learned": "fill:#f1e6fb,stroke:#7a3db3,color:#2a1040",
    "other": "fill:#f2f2f2,stroke:#8a8a8a,color:#222222",
    "frame": "fill:#fafafa,stroke:#8a8a8a,color:#222222,stroke-dasharray:3 3",
}
LABEL_WIDTH = 24  # characters per line of a rung's title inside its mermaid box
# WHY spelled out here (PEP 0004's Rung table, the `level` row, and Rung.level in ladder.py): a public reader of the
# index meets "M3" before any ladder, and robotparts' layers mean nothing without them.
ACTUATOR_LAYERS = ("the ideal model", "the datasheet", "Coulomb and viscous friction", "state-dependent friction",
                   "the drivetrain", "electrics and heat")


@dataclass(frozen=True)
class Project:
    """A project or tool the ladders' notes name without saying what it is: one line under docs/TYPES.md."""

    name: str
    url: str
    mentioned: str  # a regular expression, case-insensitive: the README text that names it
    what: str

    @property
    def html_id(self) -> str:
        return "name-" + re.sub(r"[^a-z0-9]+", "-", self.name.lower()).strip("-")


# WHY a fixed list, by name: the ladders' notes cite where a rung or an alias came from ("sim2real's servo M4", "the
# rack twin", "robotparts' M1"), and a public reader has no other page that says what those are. Each README links
# the entries its own text names.
PROJECTS = (
    Project(name="Cad2Robot", url="https://cad2robot.com", mentioned=r"cad2robot",
            what=("a pipeline from a robot's CAD to a MuJoCo simulation. Its exporter's motor and servo fields are "
                  "aliases here.")),
    Project(name="MuJoCo", url="https://mujoco.org", mentioned=r"mujoco",
            what=("the physics engine. Some models here are its own, as written (the servo's M5.dcmotor is its DC "
                  "motor), "
                  "and most packed names are that model's parameter arrays.")),
    Project(name="robotparts", url="https://robotparts.dev", mentioned=r"robotparts|the registry|user-part",
            what=(f"an open catalogue of robot parts. Its actuator models' layers are the physics rungs "
                  f"M0 to M{TOP_PHYSICS_LEVEL} here, its eight actuator models moved here as the servo's code "
                  "(actuators/rungs/), and its registry keys (\"the registry\") and old user-part keys are "
                  "canonical names or aliases.")),
    Project(name="sim2real", url="https://github.com/zacharyyamaoka/sim2real", mentioned=r"sim2real",
            what=("the outer API on top of this stack: twins and their calibration. Its type cards were the first "
                  "source of most ladders here, and its twin names are aliases.")),
    Project(name="the rack twin", url="", mentioned=r"rack twin",
            what=("a fitted model of one lab test rack, kept with robotparts' lab tools and never published. Only "
                  "its structure is used here: its terms and equations, never its fitted values.")),
)
PROJECTS_BY_NAME = {project.name: project for project in PROJECTS}


# --- markdown text ---------------------------------------------------------------------------------------------------

# WHY escape rather than strip (truthful rendering): a stored character shows as itself, never as markdown syntax.
_PROSE_ESCAPES = str.maketrans({
    "\\": "\\\\", "|": "\\|", "*": "\\*", "`": "\\`", "[": "\\[", "]": "\\]", "~": "\\~", "$": "\\$",
    "&": "&amp;", "<": "&lt;",
})
# WHY only an underscore at a word's edge: GitHub never reads one inside a word (coulomb_friction) as emphasis.
_EDGE_UNDERSCORE = re.compile(r"(?<!\w)_|_(?!\w)")


def one_line(text: str) -> str:
    return text.replace("\r\n", " ").replace("\n", " ")


def prose(text: str) -> str:
    """Stored text for a line or a table cell, shown as written: markdown's own characters escaped, on one line."""
    return _EDGE_UNDERSCORE.sub(r"\\_", one_line(text).translate(_PROSE_ESCAPES))


def code(text: str, table: bool = True) -> str:
    """Text as an inline code span; inside a table a pipe is written \\| (GFM splits cells before it reads code)."""
    text = one_line(text)
    if table:
        text = text.replace("|", "\\|")
    longest = max((len(run) for run in re.findall(r"`+", text)), default=0)
    fence = "`" * (longest + 1)
    pad = " " if text.startswith("`") or text.endswith("`") else ""
    return f"{fence}{pad}{text}{pad}{fence}"


def names(items: Iterable[str]) -> str:
    listed = [code(item) for item in items]
    return ", ".join(listed) if listed else NONE


def table(header: tuple[str, ...], rows: list[tuple[str, ...]], right: tuple[int, ...] = ()) -> list[str]:
    align = ["---:" if index in right else "---" for index in range(len(header))]
    lines = ["| " + " | ".join(header) + " |", "| " + " | ".join(align) + " |"]
    lines += ["| " + " | ".join(cell or " " for cell in row) + " |" for row in rows]
    return lines


def link(text: str, target: str) -> str:
    # WHY percent-encode parentheses: a DOI such as 10.1016/S0947-3580(98)70113-X would otherwise end the link early
    # in a renderer that does not balance them.
    return f"[{text}]({target.replace('(', '%28').replace(')', '%29').replace(' ', '%20')})"


def relative(source: PurePosixPath, target: PurePosixPath) -> str:
    """A link from the generated file `source` to `target`, both relative to the repo root."""
    return posixpath.relpath(target.as_posix(), source.parent.as_posix())


def anchor(html_id: str) -> str:
    return f'<a id="{html_id}"></a>'


def rung_anchor(rung: Rung) -> str:
    # WHY from the fields, never the key's text (sim2real CONTRACT "never parse a rung key"): level and name.
    return f"rung-m{rung.level}-{rung.name}"


def parameter_anchor(name: str) -> str:
    return f"param-{name}"


# --- references ------------------------------------------------------------------------------------------------------


def _module_labels() -> dict[Reference, str]:
    """{work: its name in robot_models.references}: the label a ladder.py cites it by (ARMSTRONG_1994)."""
    labels: dict[Reference, str] = {}
    for name in sorted(vars(references_module)):
        value = getattr(references_module, name)
        if isinstance(value, Reference):
            labels.setdefault(value, name)
    return labels


MODULE_LABELS = _module_labels()


def _fallback_label(reference: Reference) -> str:
    """A label for a work a ladder builds inline, not from robot_models.references: FIRSTAUTHOR_YEAR."""
    authors = reference.title.split("(")[0].strip()
    first = re.split(r"[,\s]", authors)[0] if authors else "WORK"
    year = re.search(r"\((\d{4})\)", reference.title)
    return re.sub(r"\W+", "_", f"{first}_{year.group(1) if year else ''}").strip("_").upper() or "WORK"


@dataclass(frozen=True)
class Cited:
    label: str
    reference: Reference
    by: tuple[Rung, ...]

    @property
    def html_id(self) -> str:
        return "ref-" + re.sub(r"[^a-z0-9_-]+", "-", self.label.lower())


def cited_works(rungs: tuple[Rung, ...]) -> dict[Reference, Cited]:
    """Every work the rungs cite, labelled as robot_models.references names it, with the rungs that cite it."""
    citing: dict[Reference, list[Rung]] = {}
    for rung in rungs:
        for reference in rung.references:
            citing.setdefault(reference, [])
            if rung not in citing[reference]:
                citing[reference].append(rung)
    labels: dict[Reference, str] = {}
    used: set[str] = set()
    for reference in citing:
        if reference in MODULE_LABELS:
            labels[reference] = MODULE_LABELS[reference]
            used.add(labels[reference])
    for reference in sorted((work for work in citing if work not in labels), key=lambda work: work.title):
        label, count = _fallback_label(reference), 1
        while label in used or label in MODULE_LABELS.values():
            count += 1
            label = f"{_fallback_label(reference)}_{count}"
        labels[reference] = label
        used.add(label)
    return {reference: Cited(label=labels[reference], reference=reference, by=tuple(by))
            for reference, by in citing.items()}


def reference_line(cited: Cited) -> str:
    reference = cited.reference
    parts = [f"{anchor(cited.html_id)}**{cited.label}**: {prose(reference.title)}"]
    if reference.doi:
        parts.append(link(f"doi:{prose(reference.doi)}", reference.url or f"https://doi.org/{reference.doi}"))
    elif reference.url:
        parts.append(link(prose(reference.url), reference.url))
    else:
        parts.append("no stable URL or DOI")
    if reference.kind != "paper":
        parts.append(f"({prose(reference.kind)})")
    line = " ".join(parts)
    if reference.note:
        line += f". What the model uses: {prose(reference.note)}"
    by = ", ".join(link(code(rung.key, table=False), f"#{rung_anchor(rung)}") for rung in cited.by)
    return f"- {line}. Cited by {by}."


# --- one ladder ------------------------------------------------------------------------------------------------------


def bottom_up(ladder: Ladder) -> tuple[Rung, ...]:
    """The rungs from M0 up; within a level, in the order the ladder lists them (its branches stay together)."""
    order = {rung.key: index for index, rung in enumerate(ladder.rungs)}
    return tuple(sorted(ladder.rungs, key=lambda rung: (rung.level, order[rung.key])))


def node_id(rung: Rung, other_type: str = "") -> str:
    # WHY: a mermaid node id cannot hold a dot, so M3.stribeck is drawn as M3_stribeck; another type's rung is
    # T_<type>__M1_delay_loop, which can never collide with this ladder's own ids (they all start with M and a digit),
    # and the leading capital keeps an id clear of mermaid's "end" and its o/x edge endings.
    own = f"M{rung.level}_{rung.name}"
    return f"T_{other_type}__{own}" if other_type else own


def mermaid_text(text: str) -> str:
    """Text for inside a quoted mermaid label: mermaid's entity codes for the characters its parser reads."""
    return text.replace("#", "#35;").replace('"', "#quot;").replace("<", "#lt;").replace(">", "#gt;")


def node_label(rung: Rung) -> str:
    lines = [rung.key, *textwrap.wrap(rung.title, width=LABEL_WIDTH, break_long_words=False,
                                      break_on_hyphens=False)]
    return "<br/>".join(mermaid_text(line) for line in lines)


def node(rung: Rung, other_type: str = "") -> str:
    label = node_label(rung)
    identifier = node_id(rung, other_type)
    if other_type or rung.kind == "physics":
        return f'{identifier}["{label}"]'
    if rung.kind == "residual":
        return f'{identifier}{{{{"{label}"}}}}'
    return f'{identifier}(["{label}"])'


def node_class(rung: Rung) -> str:
    if rung.kind == "physics":
        return "wear" if rung.wears else "physics"
    return rung.kind


def mermaid(ladder: Ladder, found: dict[str, Found]) -> tuple[list[str], list[str]]:
    """The rung tree as a mermaid flowchart (M0 at the bottom), and the legend lines for what it draws."""
    rungs = bottom_up(ladder)
    lines = ["```mermaid", "flowchart BT"]
    lines += [f"  {node(rung)}" for rung in rungs]
    lines += [f"  {node_id(ladder.rung(rung.base))} --> {node_id(rung)}" for rung in rungs if rung.base is not None]
    classes: dict[str, list[str]] = {}
    for rung in rungs:
        classes.setdefault(node_class(rung), []).append(node_id(rung))
    composed: dict[str, list[Rung]] = {}
    edges: list[str] = []
    for rung in rungs:
        for other_type, key in rung.composes:
            other = found[other_type].ladder.rung(key)
            if other not in composed.setdefault(other_type, []):
                composed[other_type].append(other)
            edges.append(f"  {node_id(other, other_type)} -.->|composed into| {node_id(rung)}")
    for other_type in sorted(composed):
        lines.append(f'  subgraph S_{other_type} ["{mermaid_text(other_type)} (another type)"]')
        lines += [f"    {node(other, other_type)}" for other in bottom_up_of(composed[other_type])]
        lines.append("  end")
        classes.setdefault("other", []).extend(node_id(other, other_type)
                                               for other in bottom_up_of(composed[other_type]))
        # WHY the frame gets a class too: in the site's dark scheme its title is drawn in dark text (see
        # docs/stylesheets/extra.css), so the frame needs a pale fill of its own to stay readable.
        classes.setdefault("frame", []).append(f"S_{other_type}")
    lines += edges
    learned = [rung for rung in rungs if rung.kind == "learned"]
    below = [rung for rung in rungs if rung.kind != "learned"]
    for rung in learned:
        # WHY an invisible link: a learned net extends no model (base=None), so mermaid would rank it beside M0; the
        # link draws nothing and places it above the rungs it would replace.
        lines.append(f"  {node_id(below[-1])} ~~~ {node_id(rung)}")
    for name, style in MERMAID_CLASSES.items():
        if name in classes:
            lines.append(f"  classDef {name} {style}")
    for name in MERMAID_CLASSES:
        if name in classes:
            lines.append(f"  class {','.join(classes[name])} {name}")
    lines.append("```")
    legend = [("Read it bottom up: each solid arrow runs from a model's base to the model that extends it, and a model "
               "needs everything below it on its own chain (its fallback). Models on the same rung (the same M "
               "number) are variants of each other.")]
    shapes = ["Blue box: a physics model"]
    if "wear" in classes:
        shapes.append("dashed blue box: a wear variant (a parameter that grows with use)")
    if "residual" in classes:
        shapes.append(f"amber hexagon: the grey-box residual (M{RESIDUAL_LEVEL}) on a physics model")
    if "learned" in classes:
        shapes.append(f"purple rounded box: the learned net (M{LEARNED_LEVEL}), which extends no model")
    if "other" in classes:
        shapes.append("grey box in a frame: another type's model, its dashed arrow into the model that composes it")
    legend.append("; ".join(shapes) + ".")
    return lines, legend


def bottom_up_of(rungs: list[Rung]) -> list[Rung]:
    return sorted(rungs, key=lambda rung: (rung.level, rung.name))


def datasheet_optional(ladder: Ladder, rung: Rung) -> bool:
    """True when the rung's optional names are exactly the typed fields its base does not hold (M1.datasheet)."""
    if ladder.datasheet is None or not rung.optional:
        return False
    held_below = set(ladder.holds(rung.base)) if rung.base else set()
    return set(rung.optional) == set(ladder.datasheet.typed_fields()) - held_below


def parameter_count(ladder: Ladder, rung: Rung) -> str:
    """How many named parameters the model reads (`Ladder.holds`: needed, then read when stated), as a table cell.

    WHY named only for a net (Zach, 2026-12-10: "add the columns that shows the number of paramteres"): no ladder
    states a residual's or a learned net's weight count, so the cell says the weights are not counted rather than
    guess a size.
    """
    needed = len(ladder.parameters(rung.key))
    stated = len(ladder.optional(rung.key))
    parts = []
    if stated:
        parts.append(f"{needed:,} needed + {stated:,} when stated")
    if rung.kind == "residual":
        parts.append("plus the residual's weights, not counted")
    if rung.kind == "learned":
        parts.append("named; the net's weights are not counted")
    count = f"{needed + stated:,}"
    return f"{count} ({'; '.join(parts)})" if parts else count


def rung_rows(ladder: Ladder, found: dict[str, Found], out: PurePosixPath, readme_of: dict[str, PurePosixPath],
              cited: dict[Reference, Cited], runs: dict[str, str] | None = None) -> list[tuple[str, ...]]:
    rows = []
    for rung in bottom_up(ladder):
        title = prose(rung.title)
        if rung.note:
            title += f"<br>*{prose(rung.note)}*"
        if rung.wears:
            worn = ", ".join(code(wear.parameter) for wear in rung.wears)
            title += f"<br>wears {worn}: see {link('Wear', '#wear')}"
        for other_type, key in rung.composes:
            other = found[other_type].ladder.rung(key)
            target = relative(out, readme_of[other_type]) + f"#{rung_anchor(other)}"
            title += f"<br>composes {link(f'{code(other_type)} {code(key)}', target)}"
        base = link(code(rung.base), f"#{rung_anchor(ladder.rung(rung.base))}") if rung.base else NONE
        if datasheet_optional(ladder, rung):
            # WHY one phrase, not 33 names: the full list is one click away, each name's row under Vocabulary says
            # it is first read here (truthful rendering: shorten with a pointer, never drop silently).
            optional = (f"every {code(ladder.datasheet.__name__)} typed field its base does not hold: "
                        f"{len(rung.optional)} names, each listed under {link('Vocabulary', '#vocabulary')}")
        else:
            optional = names(rung.optional)
        code_cell = NONE
        if rung.code:
            folder = PACKAGE / rung.code
            target = PACKAGE_OUT / rung.code
            if (folder / "README.md").is_file():
                code_cell = link(code(rung.code), relative(out, target / "README.md"))
            elif folder.is_dir():
                code_cell = link(code(rung.code), relative(out, target))
            else:
                code_cell = code(rung.code)
        works = ", ".join(link(cited[work].label, f"#{cited[work].html_id}") for work in rung.references) or NONE
        row = (anchor(rung_anchor(rung)) + code(rung.key), title, parameter_count(ladder, rung), base,
               names(rung.adds), optional, code_cell,
               code(rung.equation) if rung.equation.strip() else NONE, works)
        if runs is not None:
            row += (runs.get(rung.key, "no"),)
        rows.append(row)
    return rows


def first_readers(ladder: Ladder) -> dict[str, tuple[Rung, bool, Rung | None]]:
    """{name: (the lowest rung that reads it, whether it only reads it when stated there, the lowest that needs it)}."""
    found: dict[str, tuple[Rung, bool, Rung | None]] = {}
    for rung in bottom_up(ladder):
        for name in rung.adds:
            first, stated, needed = found.get(name, (rung, False, None))
            found[name] = (first, stated, needed or rung)
        for name in rung.optional:
            if name not in found:
                found[name] = (rung, True, None)
    return found


def vocabulary_rows(ladder: Ladder) -> list[tuple[str, ...]]:
    readers = first_readers(ladder)
    position = {rung.key: index for index, rung in enumerate(bottom_up(ladder))}
    authored = {parameter.name: index for index, parameter in enumerate(ladder.vocabulary)}
    rows = []
    for parameter in sorted(ladder.vocabulary, key=lambda item: (
            position[readers[item.name][0].key] if item.name in readers else len(position), authored[item.name])):
        definition = prose(parameter.definition)
        if parameter.note:
            definition += f"<br>*{prose(parameter.note)}*"
        first_read = NONE
        if parameter.name in readers:
            first, stated, needed = readers[parameter.name]
            first_read = link(code(first.key), f"#{rung_anchor(first)}")
            if stated:
                first_read += " (when stated)"
                if needed is not None:
                    first_read += f"; needed from {link(code(needed.key), '#' + rung_anchor(needed))}"
        rows.append((anchor(parameter_anchor(parameter.name)) + code(parameter.name),
                     prose(parameter.unit) if parameter.unit else NONE, prose(parameter.shape), definition,
                     first_read))
    return rows


def canonical_link(name: str) -> str:
    return link(code(name), f"#{parameter_anchor(name)}")


def alias_unit(ladder: Ladder, alias: Alias) -> str:
    """The unit an alias's values are in: its own, else the canonical parameter's, spelled out and marked."""
    if alias.unit:
        return prose(alias.unit)
    # WHY spelled out and never the em dash: under Vocabulary the em dash means dimensionless, and a reader skimming
    # `mass_kg | —` takes it for dimensionless too. Alias.unit "" is the contract's "the canonical parameter's own SI
    # unit", so the cell shows that unit with "(canonical)": what is stored, with nothing lost.
    canonical_unit = ladder.parameter(alias.canonical).unit
    return f"{prose(canonical_unit) if canonical_unit else 'dimensionless'} *(canonical)*"


def by_name(items, key=lambda item: item.name):
    return sorted(items, key=lambda item: (key(item).casefold(), key(item)))


def readme(item: Found, found: dict[str, Found], readme_of: dict[str, PurePosixPath],
           runs: dict[str, str] | None = None) -> str:
    """A type folder's README.md; with `runs` ({rung key: cell}), the docs site's copy, whose rung table gains a
    "runs code" column (the folder README never carries it, so it stays byte-identical)."""
    ladder = item.ladder
    out = readme_of[ladder.type]
    module = importlib.import_module(item.module)
    cited = cited_works(bottom_up(ladder))
    lines = [
        (f"> **Generated file.** Written by {link(code(GENERATOR.as_posix(), False), relative(out, GENERATOR))} "
         f"from this folder's {link(code('ladder.py', False), 'ladder.py')}: edit the ladder, not this file, then "
         f"run {code(REGENERATE, False)} from the repository root."),
        "",
        f"# {prose(ladder.type)}",
        "",
        prose(ladder.title),
        "",
    ]
    facts = [f"**{len(ladder.rungs)} models** on {len({rung.level for rung in ladder.rungs})} rungs",
             # WHY "across its models" beside "(N fields)" for the datasheet class: two different counts, named so
             # they cannot be confused (verifier 2026-12-10: bldc_motor read 35 here and 28 in the all-types table).
             f"{len(ladder.vocabulary)} parameters across its models", f"{len(ladder.aliases)} aliases",
             f"{len(ladder.packed)} packed names", f"{len(ladder.deployment)} deployment-only names",
             f"folder {code(item.folder + '/', False)}"]
    if ladder.datasheet is not None:
        source = Path(inspect.getsourcefile(ladder.datasheet)).resolve()
        name = code(ladder.datasheet.__name__, False)
        if source.is_relative_to(PACKAGE):
            name = link(name, relative(out, PACKAGE_OUT / source.relative_to(PACKAGE).as_posix()))
        fields = stock_parameter_count(ladder)
        facts.append(f"datasheet class {name} ({fields} fields), whose typed fields model "
                     f"{code('M1.datasheet', False)} states")
    lines += [" · ".join(facts) + ".", ""]
    lookup = code('ladders()["' + ladder.type + '"]', False)
    lines.append(f"In code: {lookup} from "
                 f"{link(code('robot_models.ladder', False), relative(out, PACKAGE_OUT / 'ladder.py'))}. "
                 f"Every type: {link('docs/TYPES.md', relative(out, INDEX))}. "
                 f"Spec: {link('PEP 0004', relative(out, PEP))}.")
    inside = [other for other in sorted(found.values(), key=lambda other: other.folder)
              if other.folder.startswith(item.folder + "/")]
    if inside:
        listed = ", ".join(link(code(other.ladder.type, False), relative(out, readme_of[other.ladder.type]))
                           for other in inside)
        lines.append(f"Types in the folders below this one: {listed}.")
    names_line_at = len(lines)
    lines.append("")
    if ladder.note:
        lines += [prose(ladder.note), ""]
    about, left_out = _about(module.__doc__ or "")
    if about:
        source = f"From the docstring of {link(code('ladder.py', False), 'ladder.py')}"
        if left_out:
            source += (f", less {left_out} on the order that file reads in (this page shows the ladder, then the "
                       "models, then the names)")
        lines += ["## About", "", source + ":", "", about, ""]
    diagram, legend = mermaid(ladder, found)
    lines += ["## The ladder", "", *diagram, "", " ".join(legend), ""]
    lines += ["## Models", "",
              ("Bottom up, one row per model; models on the same rung are variants of each other. *Parameters* is how "
               "many named parameters the model reads, everything its base reads included. *Needs* is what the model "
               "cannot run without, new over its base; *reads when stated* is what it uses when a source states it. "
               "A model needs everything its base needs."), ""]
    header = ("model", "title", "parameters", "base", "needs (adds)", "reads when stated (optional)", "code",
              "equation", "references")
    if runs is not None:
        lines += [("*Runs code*: whether robot_models has code that runs this model's equation today, and where. "
                   "\"no\" means the model is data (its names, equation and references) that a twin or a fit "
                   "implements elsewhere."), ""]
        header += ("runs code",)
    lines += table(header, rung_rows(ladder, found, out, readme_of, cited, runs), right=(2,))
    lines.append("")
    wear_rows = []
    for rung in bottom_up(ladder):
        for wear in rung.wears:
            wear_rows.append((link(code(rung.key), f"#{rung_anchor(rung)}"), canonical_link(wear.parameter),
                              f"{prose(wear.usage)} ({prose(wear.usage_unit)})",
                              f"{prose(wear.law)}: {code(WEAR_LAWS[wear.law])}", canonical_link(wear.rate)))
    if wear_rows:
        lines += ["## Wear", "", "Which parameter grows with use, with what, by which law, at which rate.", ""]
        lines += table(("model", "parameter that wears", "grows with", "law", "rate"), wear_rows)
        lines.append("")
    lines += ["## Vocabulary", "",
              (f"Every parameter the ladder holds, by the model that first reads it. {NONE} as a unit: dimensionless "
               "(a ratio or a count)."), ""]
    lines += table(("parameter", "SI unit", "shape", "definition", "first read on"), vocabulary_rows(ladder))
    lines.append("")
    lines += ["## Aliases", "",
              ("Other names a source uses for one of these parameters. A note says how it differs when it is not the "
               "same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after "
               "it marks an alias stored with no unit of its own, which robot_models reads as the canonical "
               "parameter's SI unit, shown here spelled out. A note can still qualify that unit."), ""]
    if ladder.aliases:
        rows = [(code(alias.name), canonical_link(alias.canonical), alias_unit(ladder, alias), prose(alias.note))
                for alias in by_name(ladder.aliases)]
        lines += table(("alias", "canonical", "unit", "note"), rows)
    else:
        lines.append("None.")
    lines.append("")
    lines += ["## Packed names", "",
              "Names for one array that carries several of these parameters; never read as one parameter.", ""]
    if ladder.packed:
        rows = [(code(packed.name), ", ".join(canonical_link(name) for name in packed.holds),
                 "its full entry order" if packed.ordered else "at least these; entry order not stated",
                 prose(packed.note)) for packed in by_name(ladder.packed)]
        lines += table(("packed name", "carries", "order", "note"), rows)
    else:
        lines.append("None.")
    lines.append("")
    lines += ["## Deployment-only names", "",
              "Names some model reads that are not the type's own: a deployment sets them, or the mount gives them.",
              ""]
    if ladder.deployment:
        for role in sorted({other.role for other in ladder.deployment}):
            lines.append(f"- *{prose(role)}*: {prose(DEPLOYMENT_ROLES[role])}.")
        lines.append("")
        rows = [(code(other.name), prose(other.role), prose(other.why)) for other in by_name(ladder.deployment)]
        lines += table(("name", "role", "where it belongs"), rows)
    else:
        lines.append("None.")
    lines.append("")
    references_link = link(code("robot_models.references", False), relative(out, PACKAGE_OUT / "references.py"))
    lines += ["## References", "", f"The works the models cite, by their names in {references_link}.", ""]
    for work in sorted(cited.values(), key=lambda work: work.label):
        lines.append(reference_line(work))
    if not cited:
        lines.append("None.")
    body = "\n".join(lines[names_line_at:])
    named = [project for project in PROJECTS if re.search(project.mentioned, body, re.IGNORECASE)]
    if named:
        listed = ", ".join(link(prose(project.name), relative(out, INDEX) + f"#{project.html_id}") for project in named)
        lines.insert(names_line_at, f"Projects the notes below name, and what they are: {listed}.")
    return "\n".join(lines).rstrip("\n") + "\n"


# WHY drop a reading-order paragraph ("Read top to bottom: the vocabulary, ... then the rungs"): it describes the .py
# file's layout, and quoted under a README laid out differently it contradicts the page beneath it.
_READING_ORDER = re.compile(r"Read\b[^.:]*\b(top|bottom)\b")


def _about(docstring: str) -> tuple[str, str]:
    """The ladder module's docstring for the README, and what was left out of it ("" when nothing was).

    Left out: the first paragraph (the one line the README's title already shows) and any paragraph that tells a
    reader of ladder.py what order that file is in. Everything else is quoted as written.
    """
    paragraphs = re.split(r"\n\s*\n", inspect.cleandoc(docstring).strip("\n"))[1:]
    kept = [paragraph for paragraph in paragraphs if not _READING_ORDER.match(paragraph)]
    dropped = len(paragraphs) - len(kept)
    left_out = "" if not dropped else "a paragraph" if dropped == 1 else f"{dropped} paragraphs"
    return "\n\n".join(paragraph.strip("\n") for paragraph in kept), left_out


# --- the index -------------------------------------------------------------------------------------------------------


def naming_convention(pep_link: str, robotparts_link: str) -> str:
    """The naming paragraph every index page carries: a model key, its rung, and variants."""
    # WHY variants spelled out (Zach, 2026-12-10: "You are also missing the variant of rungs in the naming
    # convention"): several models share one rung, and the old text only said M{level}.{name} and mentioned wear.
    return (f"A model key is {code('M{rung}.{name}', False)}. The rung (level) says how much physics it carries: the "
            f"physics rungs M0 to M{TOP_PHYSICS_LEVEL} are the actuator layers of {robotparts_link}, where the "
            "numbering started: "
            + ", ".join(f"M{level} {layer}" for level, layer in enumerate(ACTUATOR_LAYERS))
            + ". Every other type climbs its own physics over the same rungs, from its simplest model at M0 (the "
            f"ideal or nominal one). M{RESIDUAL_LEVEL} is always the grey-box residual and M{LEARNED_LEVEL} always "
            "the learned net. Several models can share a rung: they are variants of each other (e.g. "
            f"{code('M2.ceiling_heat', False)} and {code('M2.wear', False)}; {code('M5.dcmotor', False)}, "
            f"{code('M5.envelope', False)}, {code('M5.wear', False)}); a variant named {code('wear', False)} grows a "
            "parameter with use. Each model extends one base and needs everything its base needs. In code a model is "
            f"a {code('Rung', False)} record, looked up with {code('ladder.rung(key)', False)}. Spec: {pep_link}.")


def stock_parameter_count(ladder: Ladder) -> int:
    """The fields of the type's stock dataclass: its datasheet class, or its ladder's vocabulary when it has none."""
    import dataclasses  # noqa: PLC0415

    if ladder.datasheet is not None:
        return len(dataclasses.fields(ladder.datasheet))
    return len(ladder.vocabulary)


# WHY the sidebar's order, read from mkdocs.yml's nav (verifier 2026-12-10: the all-types table listed the types by
# folder while the sidebar beside it ran servo, motor, drive, gearbox...): one order for the table, the home page and
# the sidebar. A nav entry is "- <Title>: reference/types/<type>.md"; the redirects' "types/x.md: ..." lines are not.
_NAV_TYPE = re.compile(r"^\s*-\s[^:\n]+:\s*reference/types/(\w+)\.md\s*$", re.MULTILINE)


def in_nav_order(found: dict[str, Found]) -> list[Found]:
    """The types in the order mkdocs.yml's Reference nav lists them; any type the nav lacks follows, by folder."""
    config = ROOT / "mkdocs.yml"
    listed = _NAV_TYPE.findall(config.read_text(encoding="utf-8")) if config.is_file() else []
    position = {name: index for index, name in enumerate(dict.fromkeys(listed))}
    return sorted(found.values(), key=lambda item: (position.get(item.ladder.type, len(position)), item.folder))


def models_by_rung(ladder: Ladder, target: str) -> str:
    """Every model key, one line per rung, variants side by side, each linked to its row (or heading) in `target`."""
    lines: dict[int, list[str]] = {}
    for rung in bottom_up(ladder):
        lines.setdefault(rung.level, []).append(link(code(rung.key), f"{target}#{rung_anchor(rung)}"))
    # WHY " <br>" with a space: a key must not run into the next one when a reader strips the tags.
    return " <br>".join(" · ".join(keys) for _, keys in sorted(lines.items()))


def index(found: dict[str, Found], readme_of: dict[str, PurePosixPath]) -> str:
    out = INDEX
    items = in_nav_order(found)
    total = sum(len(item.ladder.rungs) for item in items)
    lines = [
        (f"> **Generated file.** Written by {link(code(GENERATOR.as_posix(), False), relative(out, GENERATOR))} "
         f"from each type folder's {code('ladder.py', False)}: edit the ladders, not this file, then run "
         f"{code(REGENERATE, False)} from the repository root."),
        "",
        f"# The {len(items)} types",
        "",
        (f"Every part type robot_models models, {total} models in all. Each type is a ladder of models in a folder of "
         f"its own under {link(code(PACKAGE_OUT.as_posix() + '/', False), relative(out, PACKAGE_OUT))}, and each "
         "folder's README.md shows its ladder, its models with their parameter counts, equations and references, its "
         "vocabulary, aliases and the names that belong to a deployment instead."),
        "",
        # WHY a sentence, not a ```text block: the one-line stack overflowed and clipped at phone and desktop width
        # (verifier 2026-12-10); prose wraps.
        f"Where it sits: {STACK_PROSE}.",
        "",
        # WHY two columns with two names (verifier 2026-12-10: bldc_motor read 35 "parameters" on its page and 28
        # here): the stock dataclass's fields and every parameter any model reads are different counts.
        ("*parameters (all models)*: every parameter the type's models read, its whole vocabulary, including the "
         "names a fit adds. *dataclass fields*: how many fields the type's stock dataclass (its datasheet class, "
         f"named under the type) has, the part a datasheet fills ({NONE} when the type has no datasheet class yet). "
         "*models*: how many models its ladder holds. *model keys by rung*: every model, one line per rung (M0 to "
         "M7), variants side by side. Rows follow the sidebar's order."),
        "",
    ]
    rows = []
    for item in items:
        ladder = item.ladder
        target = readme_of[ladder.type]
        datasheet = "*no datasheet class*"
        if ladder.datasheet is not None:
            source = Path(inspect.getsourcefile(ladder.datasheet)).resolve()
            datasheet = code(ladder.datasheet.__name__)
            if source.is_relative_to(PACKAGE):
                datasheet = link(datasheet, relative(out, PACKAGE_OUT / source.relative_to(PACKAGE).as_posix()))
        # WHY the datasheet class and the one-line description inside the type cell, not columns of their own: at
        # desktop width six columns clipped the class ("Integra…") and squeezed the model keys onto three lines
        # per rung (verifier 2026-12-10).
        rows.append((
            link(code(ladder.type), relative(out, target)) + " <br>" + datasheet + " <br>" + prose(ladder.title),
            str(len(ladder.vocabulary)),
            str(stock_parameter_count(ladder)) if ladder.datasheet is not None else NONE,
            str(len(ladder.rungs)),
            models_by_rung(ladder, relative(out, target)),
        ))
    rows.append((f"**{len(items)} types**", "", "", f"**{total}**", ""))
    lines += table(("type, datasheet class, what it is", "parameters (all models)", "dataclass fields", "models",
                    "model keys by rung"), rows, right=(1, 2, 3))
    lines += ["", "## The folder tree", ""]
    type_of = {item.folder: item.ladder.type for item in items}
    folders = sorted({PurePosixPath(*PurePosixPath(folder).parts[:depth])
                      for folder in type_of for depth in range(1, len(PurePosixPath(folder).parts) + 1)},
                     key=lambda folder: folder.parts)
    for folder in folders:
        indent = "  " * (len(folder.parts) - 1)
        entry = code(folder.name + "/", False)
        if folder.as_posix() in type_of:
            type_name = type_of[folder.as_posix()]
            entry = f"{link(entry, relative(out, readme_of[type_name]))}: {code(type_name, False)}"
        lines.append(f"{indent}- {entry}")
    compositions = []
    for item in items:
        for rung in bottom_up(item.ladder):
            for other_type, key in rung.composes:
                other = found[other_type].ladder.rung(key)
                here = relative(out, readme_of[item.ladder.type]) + f"#{rung_anchor(rung)}"
                there = relative(out, readme_of[other_type]) + f"#{rung_anchor(other)}"
                compositions.append(f"- {link(code(item.ladder.type, False) + ' ' + code(rung.key, False), here)} "
                                    f"composes {link(code(other_type, False) + ' ' + code(key, False), there)}")
    lines += ["", "## Across types", ""]
    lines += compositions or ["No model composes another type's."]
    lines += [
        "",
        "## Reading a model key",
        "",
        naming_convention(link("PEP 0004", relative(out, PEP)),
                          link("robotparts", "#" + PROJECTS_BY_NAME["robotparts"].html_id)),
        "",
        "## Projects the notes name",
        "",
        "The ladders' notes say where a model or a name came from. These are the projects they name.",
        "",
    ]
    for project in PROJECTS:
        name = f"**{prose(project.name)}**"
        if project.url:
            name += f" ({link(prose(project.url.removeprefix('https://')), project.url)})"
        lines.append(f"- {anchor(project.html_id)}{name}: {prose(project.what)}")
    return "\n".join(lines).rstrip("\n") + "\n"


# --- the docs site ---------------------------------------------------------------------------------------------------
#
# WHY a second set of files, written only with --site (2026-12-10, the docs site): the site's pages live under docs/
# (MkDocs reads only that folder), so every link the README text carries is rewritten for where the page is served,
# and a type's page adds what a folder README does not (the stock dataclass, the outside, the generic part, the
# runs-code column). tests/test_type_docs.py judges the folder READMEs and docs/TYPES.md; tests/test_docs_site_layout.py
# judges these pages.
#
# WHY the Diátaxis paths (Zach, 2026-12-10: "update docs to follow our standard layout of daxias", package_template's
# layout): the all-types table and the type pages are Reference, so they live under docs/reference/; the old
# docs/overview.md and docs/types/ are gone (the README is the GitHub front page; the site's Tutorial and Explanation
# are written by hand).
#
# WHY a type page reads Parameters, Models, Outside, Generic as H1 sections and no tabs (Zach, 2026-12-10: "lead
# essential with waht the stock dataclass clook slike ... Its like the paramters and then the models that use thoose
# paramters.. and thoose models are organized into rungs. thats the inside view and then the outside view is like best
# shown I think as a block diagram with the input and output ports"): tabs hid three of four views and gave the page
# no table of contents.

SITE_INDEX = PurePosixPath("docs/index.md")
SITE_REFERENCE = PurePosixPath("docs/reference/index.md")
SITE_TYPES = PurePosixPath("docs/reference/types")
# The pages this generator used to write, removed by --site so a stale copy never lingers beside the new layout.
SITE_RETIRED = (PurePosixPath("docs/overview.md"), PurePosixPath("docs/types"))
README = PurePosixPath("README.md")
MKDOCS = PurePosixPath("mkdocs.yml")
REGENERATE_SITE = "python tools/make_type_docs.py --site"
GITHUB = "https://github.com/zacharyyamaoka/robot_models"
SITE_URL = "https://zacharyyamaoka.github.io/robot_models/"
DRIVERS_GITHUB = "https://github.com/zacharyyamaoka/robot_drivers"

# WHY imported, not kept here (docs/peps/0009-which-types-have-an-outside.md, decision 5): the type -> contract map
# lives once in robot_drivers.by_type, held to PEP 0009's table by tests/test_contract_by_type.py. A type
# missing from it has no outside: a passive part or one inside another, described by its inside and generic part only.
CONTRACT_OF = {part_type: contract.key for part_type, contract in CONTRACT_BY_TYPE.items()}


_RUNG_KEY = re.compile(r"\bM\d+\.[a-z_]+")


def _models_module_rungs(item: Found, module: str = "models.py",
                         note: str = "the forward model and its fit") -> dict[str, tuple[str, str]]:
    """{rung key: (where, note)} read from `<type folder>/models.py`: the rungs it runs, and the public names that run
    them.

    WHY the first line of a public docstring: each models.py opens every public function and class with the rung key it
    runs ("M1.noise_latency: ..."), the docstring rule of the 1.0 lanes; a key named further down is a cross reference
    ("M2.wear is not here", "the drive term M4.stretch writes"), not a claim that the rung runs. Read with `ast`, so the
    docs build imports nothing it documents.
    """
    path = PACKAGE_OUT / item.folder / module
    if not (ROOT / path).is_file():
        return {}
    keys = {rung.key for rung in item.ladder.rungs}
    names_of: dict[str, list[str]] = {}
    for node in ast.parse((ROOT / path).read_text(encoding="utf-8")).body:
        if not isinstance(node, (ast.FunctionDef, ast.ClassDef)) or node.name.startswith("_"):
            continue
        first_line = (ast.get_docstring(node) or "").split("\n", 1)[0]
        for key in dict.fromkeys(_RUNG_KEY.findall(first_line)):
            if key in keys:
                names_of.setdefault(key, []).append(node.name)
    where = f"{item.folder}/{module}"
    return {key: (where, f"{note}: " + ", ".join(f"`{name}`" for name in names_of[key]))
            for key in (rung.key for rung in item.ladder.rungs) if key in names_of}


def _runnable(found: dict[str, Found]) -> dict[str, dict[str, tuple[str, str]]]:
    """{type: {rung key: (where, note)}}: the rungs robot_models has code that runs, the code's file, and a note.

    WHY a small explicit map plus detection: a rung's `code` field names a folder of robotparts' rung definitions,
    which hold the equation but are run by joint_models.py for the servo only; the gearbox, camera renderer and cable run
    their rungs in plain modules that no ladder names. The servo's list is read from the code (joint_models.STEPPABLE)
    and each type's `models.py` (the 1.0 forward models + hidden-truth fits, docs/peps/0009) is read by
    `_models_module_rungs`; the rest is written here, and `site_files` fails if a key or a file named here stops
    existing. An explicit entry wins over a detected one (the camera's M0/M1 point at the renderer they share).
    """
    from robot_models.actuators.servo.joint_models import STEPPABLE  # noqa: PLC0415  WHY: only the site needs it

    servo = {key: ("actuators/servo/joint_models.py", "a steppable joint (`model.joint_model()`)") for key in STEPPABLE}
    # WHY the servo's fits ride on its joint_models entry: the servo steps in joint_models.py and fits in fit.py (no
    # models.py), and a rung row has one code link, so the fit is named in the note beside the steppable joint.
    if "integrated_servo" in found:
        for key, (where, fit_note) in _models_module_rungs(found["integrated_servo"], "fit.py", "its fit").items():
            if key in servo:
                servo[key] = (servo[key][0], f"{servo[key][1]}; {fit_note} in `{where}`")
    servo["M5.dcmotor"] = ("mujoco_world.py", "MuJoCo's own DC motor, as a joint of a `MujocoWorld` (the mujoco extra)")
    explicit = {
        "integrated_servo": servo,
        "gearbox": {"M4.drivetrain": ("actuators/servo/gearbox/backlash.py",
                                      "the backlash and compliance model, forward and inverse")},
        "camera": {
            "M0.pinhole": ("sensors/camera_model.py", "`PinholeCameraModel.render`"),
            "M1.distortion": ("sensors/camera_model.py", "Brown-Conrady distortion in `render`"),
        },
        "cable": {
            "M1.resistance": ("electrical/cable/cable.py", "`Cable.voltage_drop`, `Cable.ampacity`"),
            "M2.inductance": ("electrical/cable/cable.py", "`Cable.loop_inductance`"),
            "M2.heat": ("electrical/cable/cable.py",
                        "partly: the inputs; the heating runs in robot_thermal_performance.wire_thermal"),
        },
    }
    runnable: dict[str, dict[str, tuple[str, str]]] = {}
    for name, item in sorted(found.items()):
        rungs = {**_models_module_rungs(item), **explicit.get(name, {})}
        if rungs:
            runnable[name] = rungs
    for name, rungs in explicit.items():
        runnable.setdefault(name, rungs)
    return runnable


def drivers_github(path: PurePosixPath) -> str:
    """A file of robot_drivers on GitHub (the part outsides live there since docs/peps/0014)."""
    return f"{DRIVERS_GITHUB}/blob/main/{path.as_posix()}"


def github(path: PurePosixPath, fragment: str = "") -> str:
    kind = "blob" if (ROOT / path).is_file() else "tree"
    return f"{GITHUB}/{kind}/main/{path.as_posix()}{fragment}"


_LINK = re.compile(r"\]\(([^)\s]+)\)")


def site_links(text: str, source: PurePosixPath, out: PurePosixPath, page_of: dict[PurePosixPath, PurePosixPath]) -> str:
    """`text`, written for `source`, with every relative link pointed where it lands on the site from `out`: a page the
    site serves (a type README -> its type page), else the file on GitHub. Web and in-page links are kept."""

    def move(match: re.Match) -> str:
        target = match.group(1)
        if target.startswith(("#", "http://", "https://", "mailto:")):
            return match.group(0)
        path, hashmark, fragment = target.partition("#")
        fragment = hashmark + fragment
        resolved = PurePosixPath(posixpath.normpath(posixpath.join(source.parent.as_posix(), path)))
        if resolved in page_of:
            return f"]({relative(out, page_of[resolved])}{fragment})"
        if resolved.parts[:2] == ("docs", "peps") and resolved.suffix == ".md":
            return f"]({relative(out, resolved)}{fragment})"
        return f"]({github(resolved, fragment)})"

    return _LINK.sub(move, text)


_CODE_SPAN = re.compile(r"(?<!`)(`+)(?!`)(.+?)(?<!`)\1(?!`)")


def site_tables(text: str) -> str:
    """Table rows with a code span holding an escaped pipe, the span written as HTML.

    WHY: GitHub reads `a \\| b` in a table cell as the code `a | b`, but Python-Markdown (MkDocs) keeps the backslash
    inside the code, so `Array | None` would show as `Array \\| None`. As <code> with &#124; it shows as stored on both.
    """
    import html  # noqa: PLC0415

    def span(match: re.Match) -> str:
        content = match.group(2)
        if "\\|" not in content:
            return match.group(0)
        content = content.replace("\\|", "|")
        if len(content) > 2 and content.startswith(" ") and content.endswith(" "):
            content = content[1:-1]
        return "<code>" + html.escape(content, quote=False).replace("|", "&#124;") + "</code>"

    return "\n".join(_CODE_SPAN.sub(span, line) if line.lstrip().startswith("|") else line
                     for line in text.split("\n"))


def site_banner(out: PurePosixPath, source: str) -> str:
    return (f"> **Generated page.** Written by {link(code(GENERATOR.as_posix(), False), github(GENERATOR))} from "
            f"{source}: edit that, not this page, then run {code(REGENERATE_SITE, False)} from the repository root.")


def type_name(annotation: object) -> str:
    if isinstance(annotation, str):
        return annotation
    if isinstance(annotation, type):
        return annotation.__name__
    return str(annotation).replace("typing.", "")


def nested_dataclasses(annotation: object) -> list[type]:
    import dataclasses  # noqa: PLC0415
    import typing  # noqa: PLC0415

    if isinstance(annotation, type) and dataclasses.is_dataclass(annotation):
        return [annotation]
    found = []
    for argument in typing.get_args(annotation):
        found += nested_dataclasses(argument)
    return found


def message_tables(root: type, heading: str, seen: set[type], level: int = 3) -> list[str]:
    """`root`'s fields as a table, then every dataclass a field holds that `seen` has not shown yet (it is updated)."""
    import dataclasses  # noqa: PLC0415
    import typing  # noqa: PLC0415

    lines: list[str] = []
    queue = [root]
    while queue:
        cls = queue.pop(0)
        if cls in seen and cls is not root:
            continue
        seen.add(cls)
        try:
            hints = typing.get_type_hints(cls)
        except Exception:  # noqa: BLE001  WHY: an unresolvable hint still shows as written; only nesting is lost
            hints = {}
        rows = []
        for item in dataclasses.fields(cls):
            if item.default is not dataclasses.MISSING:
                default = code(repr(item.default))
            elif item.default_factory is not dataclasses.MISSING:
                default = code(f"{getattr(item.default_factory, '__name__', 'factory')}()")
            else:
                default = "required"
            rows.append((code(item.name), code(type_name(item.type)), default))
            queue += [nested for nested in nested_dataclasses(hints.get(item.name)) if nested not in seen]
        qualified = f"{cls.__module__}.{cls.__qualname__}"
        title = f"{heading}{code(cls.__qualname__, False)}" if cls is root else f"{code(cls.__qualname__, False)}, inside it"
        doc = inspect.getdoc(cls) or ""
        # WHY one_line and not prose: a message docstring is written in markdown (`name[i]`), so it renders as written
        summary = one_line(doc.split("\n\n")[0]).replace("<", "&lt;") if doc and not doc.startswith(cls.__name__ + "(") else ""
        lines += [f"{'#' * level} {title}", ""]
        if cls is root:
            lines += [f"{code(qualified, False)}.", ""]
        if summary:
            lines += [summary, ""]
        lines += table(("field", "type", "default"), rows) if rows else ["No fields."]
        lines.append("")
    return lines


def panel_detail(panel: object) -> str:
    import dataclasses  # noqa: PLC0415

    parts = []
    for item in dataclasses.fields(panel):
        if item.name in ("title", "source", "side_effect"):
            continue
        value = getattr(panel, item.name)
        if isinstance(value, tuple) and all(hasattr(field_, "path") for field_ in value):
            if value:
                listed = ", ".join(code(field_.path) + (f" ({prose(field_.unit)})" if field_.unit else "")
                                   for field_ in value)
                parts.append(f"{item.name}: {listed}")
            else:
                parts.append(f"{item.name}: every field of the {prose(panel.source)} type")
        elif hasattr(value, "sections"):
            sections = ", ".join(prose(section.title) for section in value.sections)
            parts.append(f"{item.name}: a sub-page {prose(repr(value.title))} ({sections})")
        else:
            parts.append(f"{item.name}: {code(repr(value))}")
    return "; ".join(parts) or NONE


# WHY a reason per type, written here (PEP 0009 decisions 3-4, the comment on TYPES_WITHOUT_OUTSIDE): the page says
# in one line why no driver talks to the type; a type added to TYPES_WITHOUT_OUTSIDE without a reason fails the build.
NO_OUTSIDE_WHY = {
    "aruco_marker": "a marker is seen through a camera's outside; no driver talks to the marker itself",
    "cable": "a cable carries other parts' signals and power; no driver talks to the cable",
    "bldc_motor": "a motor sits inside an integrated_servo, whose driver is the one talked to",
    "gearbox": "a gearbox sits inside an integrated_servo, whose driver is the one talked to",
    "foc_controller": "a drive board sits inside an integrated_servo, whose driver is the one talked to",
    "rigid_body_chain": ("an arm is a robot description assembled from parts, owned by robot_descriptions and "
                         "sim2real; its joints' servos have the outsides"),
}

# WHY a line per contract on who answers it (Zach, 2026-12-10: "there's no mention of the drivers ... A generic driver
# is what you need so that you can use it even without like a specific manufacturer's driver. Yeah, very important"):
# the stock generic driver of robot_drivers.generic where one exists (docs/peps/0012), else the Ideal part
# that still steps its models directly (PEP 0012 "Not done"). Checked against the modules at build time.
GENERIC_DRIVER_OF = {"servo": "GenericServo", "camera/rgb": "GenericCamera", "camera/rgbd": "GenericCamera"}
STEPS_DIRECTLY = "by stepping its models directly"
IDEAL_PART_OF = {
    "camera/hyperspectral": ("IdealCamera", "as the generic camera driver plus a made-up spectral cube"),
    "gripper": ("IdealGripper", STEPS_DIRECTLY),
    "conveyor": ("IdealConveyor", STEPS_DIRECTLY),
    "encoder": ("IdealEncoder", STEPS_DIRECTLY),
}


def drivers_line(contract, out: PurePosixPath) -> str:
    """One line: which drivers answer this contract, the stock generic one first."""
    from robot_drivers import generic, ideal  # noqa: PLC0415

    pep_0012 = link("PEP 0012", relative(out, PurePosixPath(
        "docs/peps/0012-every-part-type-has-one-stock-generic-driver.md")))
    vendors = f"vendor drivers ({code('driver_<maker>', False)} packages) answer the same contract"
    source = PurePosixPath("src/robot_drivers/generic.py")
    name = GENERIC_DRIVER_OF.get(contract.key)
    if name is not None:
        cls = getattr(generic, name)  # raises when the class is renamed: the page must not name a driver that is gone
        kinds = getattr(cls, "KINDS", None)
        if kinds is not None and contract.key.split("/")[-1] not in kinds:
            raise ValueError(f"{name} makes {kinds}, not {contract.key}: fix GENERIC_DRIVER_OF")
        return (f"**Drivers.** The stock generic driver {link(code(name, False), drivers_github(source))} answers "
                f"{code(contract.key, False)} over any model, with a textbook firmware and no vendor ({pep_0012}); "
                f"{vendors}, the generic driver with the vendor's firmware copied in.")
    ideal_name, how = IDEAL_PART_OF.get(contract.key, (None, ""))
    if ideal_name is None:
        raise KeyError(f"{contract.key}: name its generic driver or ideal part in GENERIC_DRIVER_OF / IDEAL_PART_OF")
    getattr(ideal, ideal_name)
    ideal_source = PurePosixPath("src/robot_drivers/ideal.py")
    return (f"**Drivers.** No stock generic driver for {code(contract.key, False)} yet ({pep_0012}): "
            f"{link(code(ideal_name, False), drivers_github(ideal_source))} answers it {how}; "
            f"{vendors}.")


PORT_CLASSES = {
    "part": "fill:#e8f1fb,stroke:#2f6aa3,stroke-width:2px,color:#10243a",
    "port_in": "fill:#fdf0dc,stroke:#b06a00,color:#3a2400",
    "port_out": "fill:#e6f4ea,stroke:#2e7d32,color:#0d2e12",
}


def port_diagram(type_: str, contract) -> list[str]:
    """The part as a box, its input ports on the left and output ports on the right, each edge labelled with its type."""
    import typing  # noqa: PLC0415

    from robot_models.interfaces.core import Part  # noqa: PLC0415

    shared = typing.get_type_hints(Part.diagnostics)["return"]
    inputs = []
    if contract.command_type is not None:
        inputs.append(("command_in", "command(command)", contract.command_type.__name__))
    inputs.append(("configure_in", "configure(changes)", contract.settings_type.__name__))
    if contract.utilities:
        inputs.append(("run_in", "run(name)", " · ".join(contract.utilities)))
    outputs = [("read_out", "read()", contract.read_type.__name__),
               ("settings_out", "settings()", contract.settings_type.__name__)]
    if "camera_info" in contract.calls:
        info = typing.get_type_hints(contract.protocol.camera_info)["return"]
        outputs.append(("camera_info_out", "camera_info()", info.__name__))
    outputs += [("status_out", "status()", "str: lifecycle mode"),
                ("diagnostics_out", "diagnostics()", shared.__name__)]
    if contract.utilities:
        outputs.append(("run_out", "run(name) result", "UtilityResult"))
    part_label = f"{mermaid_text(type_)}<br/>driver contract: {mermaid_text(contract.key)}"
    lines = ["```mermaid", "flowchart LR", f'  part["{part_label}"]']
    for node_, call, kind in inputs:
        lines.append(f'  {node_}(["{mermaid_text(call)}"]) -->|"{mermaid_text(kind)}"| part')
    for node_, call, kind in outputs:
        lines.append(f'  part -->|"{mermaid_text(kind)}"| {node_}(["{mermaid_text(call)}"])')
    for name, style in PORT_CLASSES.items():
        lines.append(f"  classDef {name} {style}")
    lines.append("  class part part")
    lines.append(f"  class {','.join(node_ for node_, _, _ in inputs)} port_in")
    lines.append(f"  class {','.join(node_ for node_, _, _ in outputs)} port_out")
    lines.append("```")
    return lines


def outside_section(type_: str, out: PurePosixPath) -> list[str]:
    """The Outside section of a type page: the block diagram of its ports, then a section per port kind."""
    import typing  # noqa: PLC0415

    from robot_msgs.std.diagnostic_record import MODES  # noqa: PLC0415

    from robot_drivers import CONTRACTS  # noqa: PLC0415
    from robot_models.interfaces.core import Part, UtilityResult  # noqa: PLC0415

    pep_0005 = link("PEP 0005", relative(out, PurePosixPath("docs/peps/0005-part-outsides.md")))
    pep_0009 = link("PEP 0009", relative(out, PurePosixPath("docs/peps/0009-which-types-have-an-outside.md")))
    key = CONTRACT_OF.get(type_)
    if key is None:
        if type_ not in NO_OUTSIDE_WHY:
            raise KeyError(f"{type_} has no outside: add the reason to NO_OUTSIDE_WHY (PEP 0009)")
        # WHY link only types with a page here: robot_drivers' outsides include types robot_models has no ladder for
        # ("light", a switched part), and a link to a missing page fails `mkdocs build --strict`.
        has_page = {other for other in CONTRACT_OF if (ROOT / SITE_TYPES / f"{other}.md").is_file()}
        others = ", ".join(link(code(other, False), f"{other}.md") if other in has_page else code(other, False)
                           for other in sorted(CONTRACT_OF))
        return [(f"{code(type_, False)} **has no outside**: {prose(NO_OUTSIDE_WHY[type_])} ({pep_0009}). So it has "
                 f"parameters, models and a generic part only. The part types with an outside: {others}."), ""]
    contract = CONTRACTS[key]
    module = importlib.import_module(contract.protocol.__module__)
    source = PurePosixPath("src") / (module.__name__.replace(".", "/") + ".py")
    status_type = typing.get_type_hints(Part.status)["return"]
    diagnostics_type = typing.get_type_hints(Part.diagnostics)["return"]
    lines = [
        (f"What a driver of this type ({code(type_, False)}) offers the rest of the robot: the contract "
         f"{code(contract.key, False)}, "
         f"{code('robot_drivers.' + contract.protocol.__name__, False)} (defined in "
         f"{link(code('robot_drivers/' + source.as_posix(), False), drivers_github(source))}), read from the code's {code('Contract', False)} "
         f"record. Input ports on the left, output ports on the right, each labelled with the robot_msgs type it "
         f"carries. Spec: {pep_0005}."),
        "",
        *port_diagram(type_, contract),
        "",
        f"Calls: {', '.join(code(call, False) for call in contract.calls)}.",
        "",
        drivers_line(contract, out),
        "",
    ]
    seen: set[type] = set()
    if contract.command_type is not None:
        command_type = code(contract.command_type.__name__, False)
        lines += ["## Command (in)", "", f"{code('command(command)', False)} takes {command_type}.", ""]
        lines += message_tables(contract.command_type, "", seen)
    else:
        lines += ["## Command (in)", "", "None: a sensor takes settings, never a command.", ""]
    read_type = code(contract.read_type.__name__, False)
    lines += ["## State (out)", "", f"{code('read()', False)} returns {read_type}.", ""]
    lines += message_tables(contract.read_type, "", seen)
    lines += ["## Settings (in and out)", "",
              (f"{code('configure(changes)', False)} applies and {code('settings()', False)} returns "
               f"{code(contract.settings_type.__name__, False)}, the type's config. A settings field of None means "
               "\"not supported here\" when read, \"leave as is\" when applied; `configure` returns what reads back."),
              ""]
    lines += message_tables(contract.settings_type, "", seen)
    if "camera_info" in contract.calls:
        info = typing.get_type_hints(contract.protocol.camera_info)["return"]
        info_type = code(info.__name__, False)
        lines += ["## Camera info (out)", "", f"{code('camera_info()', False)} returns {info_type}.", ""]
        lines += message_tables(info, "", seen)
    modes = ", ".join(code(mode, False) for mode in MODES)
    lines += [
        "## Status (out)",
        "",
        (f"{code('status()', False)} returns a {code(status_type.__name__, False)}: the part's lifecycle mode, one "
         f"of robot_msgs' {code('MODES', False)}: {modes}. Every part answers it "
         f"({code('robot_models.interfaces.core.Part', False)}). No status beyond the mode is declared in this type's "
         "contract yet."),
        "",
        "## Diagnostics (out)",
        "",
        (f"{code('diagnostics()', False)} returns a {code(diagnostics_type.__name__, False)}: one evaluation of the "
         f"part's health, its {code('path', False)} the part's name. Every part answers it "
         f"({code('robot_models.interfaces.core.Part', False)}). No diagnostics beyond this record are declared in "
         "this type's contract yet."),
        "",
    ]
    lines += message_tables(diagnostics_type, "", seen)
    utilities = {utility.name: utility for utility in getattr(module, "UTILITIES", ())}
    missing = [name for name in contract.utilities if name not in utilities]
    if missing:
        raise ValueError(f"{contract.key}: utilities {missing} have no Utility in {module.__name__}.UTILITIES")
    lines += ["## Utilities", "",
              ("One-shot operations the part's own driver performs. `utilities()` lists them; `run(name, "
               f"dry_run=False)` runs one and returns a {code(UtilityResult.__name__, False)}."), ""]
    if contract.utilities:
        lines += table(("name", "title", "what it does", "side effect"),
                       [(code(name), prose(utilities[name].title), prose(utilities[name].summary),
                         code(utilities[name].side_effect)) for name in contract.utilities])
        lines.append("")
    else:
        lines += ["None declared in this type's contract yet.", ""]
    lines += message_tables(UtilityResult, "", seen)
    lines += ["## Page", ""]
    if contract.page is None:
        lines += ["This contract describes no page yet.", ""]
        return lines
    pep_0007 = link("PEP 0007", relative(out, PurePosixPath("docs/peps/0007-page-described-as-data.md")))
    lines += [(f"What a viewer shows for every part of this type, as data ({code('Contract.page', False)}, "
               f"{pep_0007}). Page {prose(repr(contract.page.title))}, {len(contract.page.sections)} sections."), ""]
    for section in contract.page.sections:
        lines += [f"### {prose(section.title)}", ""]
        lines += table(("panel", "title", "reads", "side effect", "shows"),
                       [(code(type(panel).__name__), prose(panel.title), prose(panel.source), code(panel.side_effect),
                         panel_detail(panel)) for panel in section.panels])
        lines.append("")
    return lines


def _example_value(default) -> object | None:
    value = default.value
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not default.has_range:
        return None
    for candidate in (value * 2, value / 2):
        candidate = float(f"{candidate:.3g}")
        if candidate != value and default.contains(candidate):
            return int(candidate) if isinstance(value, int) and candidate == int(candidate) else candidate
    if default.low is not None and default.high is not None:
        candidate = float(f"{(default.low + default.high) / 2:.3g}")
        return candidate if candidate != value else None
    return None


def generic_example(type_: str) -> tuple[str, str]:
    """A runnable `generic("<type>", ...)` example and what it prints, by running it in a fresh interpreter."""
    import subprocess  # noqa: PLC0415

    from robot_models.generic import defaults  # noqa: PLC0415

    table_ = defaults(type_)
    chosen = next(((name, _example_value(default)) for name, default in table_.items()
                   if _example_value(default) is not None), None)
    other = next(name for name in table_ if chosen is None or name != chosen[0])
    setting = f", {chosen[0]}={chosen[1]!r}" if chosen else ""
    lines = [
        "from robot_models.generic import generic",
        "",
        f'part = generic("{type_}"{setting})',
        "print(part)",
    ]
    if chosen:
        lines += ["", f"print(part.{chosen[0]})", f'print(part.source("{chosen[0]}"))']
    lines += ["", f'print(part.source("{other}"))']
    snippet = "\n".join(lines) + "\n"
    # WHY a fresh interpreter (the readable-Python rule: shown code runs exactly as shown): nothing pre-imported, and
    # this checkout's src on the path, as the generator itself imports it.
    environment = {"PATH": "/usr/bin:/bin", "PYTHONPATH": str(ROOT / "src"), "PYTHONDONTWRITEBYTECODE": "1"}
    result = subprocess.run([sys.executable, "-c", snippet], capture_output=True, text=True, check=False,
                            cwd=ROOT, env=environment)
    if result.returncode != 0:
        raise RuntimeError(f"the generic example for {type_} failed:\n{snippet}\n{result.stderr}")
    return snippet, result.stdout


def generic_tab(type_: str, ladder: Ladder) -> list[str]:
    from robot_models.generic import BASES, defaults  # noqa: PLC0415

    units = {parameter.name: parameter.unit for parameter in ladder.vocabulary}
    labels = MODULE_LABELS
    rows = []
    for name, default in defaults(type_).items():
        if default.has_range:
            low = NONE if default.low is None else repr(default.low)
            high = NONE if default.high is None else repr(default.high)
            span = f"[{low}, {high}]"
            range_basis = f"{prose(default.range_basis)}: {prose(default.range_why or default.why)}"
        else:
            span, range_basis = NONE, NONE
        work = default.reference
        cite = NONE if work is None else prose(labels.get(work, _fallback_label(work)))
        rows.append((link(code(name), f"#{parameter_anchor(name)}"),
                     prose(units.get(name, "")) if units.get(name) else NONE, code(repr(default.value)),
                     f"{prose(default.basis)}: {prose(default.why)}", code(span) if span != NONE else NONE,
                     range_basis, cite))
    snippet, output = generic_example(type_)
    lines = [
        (f"The generic part: a {code(type_, False)} with a default for every parameter, and a reasonable range for "
         f"most, each with its basis (its parameters; the generic driver that runs a part is under "
         f"{link('Outside', '#outside')}). Read from {code('robot_models.generic.defaults(' + repr(type_) + ')', False)} "
         f"(source: {link(code(f'generic/by_type/{type_}.py', False), github(PACKAGE_OUT / 'generic' / 'by_type' / f'{type_}.py'))}). "
         f"Spec: {link('PEP 0006', relative(SITE_TYPES / 'x.md', PurePosixPath('docs/peps/0006-generic-parts.md')))}."),
        "",
        "Bases:",
        "",
    ]
    lines += [f"- **{name}**: {prose(meaning)}" for name, meaning in BASES.items()]
    lines += ["", "## Example", "", "```python", *snippet.rstrip("\n").splitlines(), "```", "", "Prints:", "",
              "```text", *output.rstrip("\n").splitlines(), "```", "", "## Defaults and ranges", "",
              "Values in the parameter's SI unit. A value outside its range raises `OutsideRange` unless "
              "`allow_outside=True`.", ""]
    lines += table(("parameter", "SI unit", "default", "basis: why", "range", "range basis: why", "reference"), rows)
    lines.append("")
    return lines


# --- Source tabs: the pretty view first, the real code one click away ------------------------------------------------

# WHY tabs, and the real lines (Zach, 2026-12-10: "lets do the tabs and where appropriate and helpful you can also add
# source link on the rows"; options in reports/source-views-2026-12-10.html): each block shows its rendered form and,
# in a linked "Source" tab, the exact lines of the file it was read from, pulled at build time by pymdownx.snippets
# (path:first:last), never a re-typed copy. The old block rewrote Field(TORQUE, ...) as "= None  # [N·m]", a third
# form that was neither. Headings never go inside a tab (Material's table of contents cannot see them).
def tabs(*panels: tuple[str, list[str]]) -> list[str]:
    """pymdownx.tabbed panels: `=== "Title"`, then the panel's lines indented four spaces."""
    lines: list[str] = []
    for title, body in panels:
        lines += [f'=== "{title}"', ""]
        lines += [f"    {line}" if line.strip() else "" for line in body]
        lines.append("")
    return lines


def snippet(path: PurePosixPath, first: int, last: int) -> list[str]:
    """A python block holding lines first..last of `path` (repo-relative), included at build time."""
    return [f'```python title="{path.as_posix()}" linenums="{first}"', f'--8<-- "{path.as_posix()}:{first}:{last}"',
            "```"]


def repo_path(file: str | Path) -> PurePosixPath:
    """A source file of the package as the repo spells it (src/robot_models/...)."""
    return PACKAGE_OUT / Path(file).resolve().relative_to(PACKAGE).as_posix()


def _call_name(node: ast.Call) -> str:
    func = node.func
    return func.id if isinstance(func, ast.Name) else func.attr if isinstance(func, ast.Attribute) else ""


def _constant(node: ast.Call, keyword: str, position: int | None = None) -> object:
    for item in node.keywords:
        if item.arg == keyword and isinstance(item.value, ast.Constant):
            return item.value.value
    if position is not None and len(node.args) > position and isinstance(node.args[position], ast.Constant):
        return node.args[position].value
    return None


_CALLS: dict[Path, list[ast.Call]] = {}


def calls_in(file: Path, name: str) -> list[ast.Call]:
    """Every call to `name` in the file, e.g. Rung(...) or Parameter(...), with its line span."""
    if file not in _CALLS:
        _CALLS[file] = [node for node in ast.walk(ast.parse(file.read_text())) if isinstance(node, ast.Call)]
    return [node for node in _CALLS[file] if _call_name(node) == name]


def module_file(module: str) -> Path:
    return Path(importlib.import_module(module).__file__).resolve()


def rung_lines(module: str, rung: Rung) -> tuple[PurePosixPath, int, int] | None:
    """Where the model is written: its Rung(level=..., name=...) call in the ladder module."""
    file = module_file(module)
    for node in calls_in(file, "Rung"):
        if _constant(node, "level") == rung.level and _constant(node, "name") == rung.name:
            return repo_path(file), node.lineno, node.end_lineno
    return None


def parameter_lines(module: str) -> dict[str, int]:
    """{parameter name: line of its Parameter(...) call} in the ladder module."""
    file = module_file(module)
    found_: dict[str, int] = {}
    for node in calls_in(file, "Parameter"):
        name = _constant(node, "name", 0)
        if isinstance(name, str):
            found_.setdefault(name, node.lineno)
    return found_


def dataclass_lines(cls: type) -> tuple[PurePosixPath, int, int, dict[str, int]]:
    """The class's file, its first and last line, and {field: line}."""
    source, first = inspect.getsourcelines(cls)
    fields_ = {}
    for offset, line in enumerate(source):
        field_ = re.match(r"^\s{4}(\w+)\s*:", line)
        if field_:
            fields_.setdefault(field_.group(1), first + offset)
    return repo_path(inspect.getsourcefile(cls)), first, first + len(source) - 1, fields_


def field_classes(cls: type) -> list[type]:
    """The dataclasses in cls's chain that declare fields of their own, base first (PartParameters excluded)."""
    import dataclasses  # noqa: PLC0415

    chain = [base for base in reversed(cls.__mro__)
             if dataclasses.is_dataclass(base) and base.__dict__.get("__annotations__")
             and base.__name__ != "PartParameters"]
    return chain or [cls]


def parameters_source(ladder: Ladder, module: str) -> list[str]:
    """The Source tab of # Parameters: the datasheet class, or the ladder's Parameter(...) definitions."""
    if ladder.datasheet is not None:
        # WHY every class in the chain, the type's own first: a subclass (IntegratedServo extends BldcMotor) declares
        # only its own fields, so its source alone would hide most of what the table lists.
        blocks: list[str] = []
        for cls in reversed(field_classes(ladder.datasheet)):
            path, first, last, _ = dataclass_lines(cls)
            blocks += [*snippet(path, first, last), ""]
        return blocks[:-1]
    file = module_file(module)
    spans = [(node.lineno, node.end_lineno) for node in calls_in(file, "Parameter")]
    if not spans:
        return stock_dataclass(ladder)
    return snippet(repo_path(file), min(start for start, _ in spans), max(end for _, end in spans))


def source_links(ladder: Ladder, module: str) -> dict[str, str]:
    """{parameter name: a link to the line that defines it}: its dataclass field, else its Parameter(...) call."""
    links: dict[str, str] = {}
    if ladder.datasheet is not None:
        for cls in field_classes(ladder.datasheet):  # base first, so a subclass's own line wins
            path, _, _, fields_ = dataclass_lines(cls)
            links.update({name: link(f"L{line}", github(path, f"#L{line}")) for name, line in fields_.items()})
    path = repo_path(module_file(module))
    for name, line in parameter_lines(module).items():
        links.setdefault(name, link(f"L{line}", github(path, f"#L{line}")))
    return links


# --- a type page's Parameters and Models sections ---------------------------------------------------------------------

# WHY 76: at 110 (and at 88) the stock dataclass's field comments overflowed a 1400px viewport (verifier 2026-12-10).
CODE_WIDTH = 76  # characters per line of the stock dataclass block
# WHY Python spellings of the ladder's shapes: a type with no datasheet class shows its vocabulary "the same way" as
# one with a class, as annotated names a Python reader already knows.
SHAPE_TYPES = {"scalar": "float", "integer": "int", "text": "str", "pair": "tuple[float, float]",
               "list": "list[float]", "map": "dict[str, float]", "pose": "Pose", "per joint": "list[float]",
               "per link": "list[float]"}


def _commented(statement: str, comment: str, indent: str) -> list[str]:
    """`statement  # comment`, the comment wrapped onto `#` lines under it when the line would be too long."""
    first = f"{statement}  # "
    width = max(CODE_WIDTH - len(first), 20)
    wrapped = textwrap.wrap(comment, width=width, break_long_words=False, break_on_hyphens=False) or [""]
    lines = [first + wrapped[0]]
    lines += [f"{indent}#   {line}" for line in textwrap.wrap(" ".join(wrapped[1:]), width=CODE_WIDTH - len(indent) - 4,
                                                             break_long_words=False, break_on_hyphens=False)]
    return lines


def _section_comments(cls: type) -> dict[str, str]:
    """{field name: the `# --- section ---` comment above it in the class's source}."""
    sections_: dict[str, str] = {}
    current = ""
    for line in inspect.getsource(cls).splitlines():
        heading = re.match(r"^\s*# --- (.+?) ---", line)
        if heading:
            current = heading.group(1)
            continue
        field_ = re.match(r"^\s{4}(\w+)\s*:", line)
        if field_ and current:
            sections_.setdefault(field_.group(1), current)
    return sections_


def _unit_label(unit: str) -> str:
    return f"[{unit}]" if unit else "[-]"


def stock_dataclass(ladder: Ladder) -> list[str]:
    """The type's stock dataclass as Python: its datasheet class's fields (name: type = default  # [SI unit] meaning),
    or, for a type with no datasheet class, its ladder's vocabulary written the same way."""
    import dataclasses  # noqa: PLC0415

    from robot_models.ladder import si_unit  # noqa: PLC0415

    lines = ["```python"]
    if ladder.datasheet is None:
        lines += [f"# {ladder.type} has no datasheet class yet: its parameters are its ladder's vocabulary,",
                  f'# robot_models.ladder.ladders()["{ladder.type}"].vocabulary, one line each:',
                  "# name: Python type  # [SI unit] meaning",
                  ""]
        for parameter in ladder.vocabulary:
            meaning = parameter.definition
            if parameter.shape in ("per joint", "per link", "pose"):
                meaning = f"({parameter.shape}) {meaning}"
            lines += _commented(f"{parameter.name}: {SHAPE_TYPES[parameter.shape]}",
                                f"{_unit_label(parameter.unit)} {meaning}", "")
        return [*lines, "```"]
    cls = ladder.datasheet
    bases = ", ".join(base.__name__ for base in cls.__bases__)
    doc = one_line((inspect.getdoc(cls) or "").split("\n\n")[0])
    lines += ["@dataclass(frozen=True)", f"class {cls.__name__}({bases}):"]
    doc_lines = textwrap.wrap(doc, width=CODE_WIDTH - 7, break_long_words=False) or [""]
    if len(doc_lines) == 1:
        lines.append(f'    """{doc_lines[0]}"""')
    else:
        lines += [f'    """{doc_lines[0]}', *[f"    {line}" for line in doc_lines[1:]], '    """']
    section_of = _section_comments(cls)
    current = None
    for field_ in dataclasses.fields(cls):
        section = section_of.get(field_.name, "")
        if section != current:
            current = section
            lines += ["", f"    # --- {section} ---"] if section else [""]
        spec = field_.metadata.get("parameter")
        if field_.default is not dataclasses.MISSING:
            default = f" = {field_.default!r}"
        elif field_.default_factory is not dataclasses.MISSING:
            default = f" = {getattr(field_.default_factory, '__name__', 'factory')}()"
        else:
            default = ""
        unit = si_unit(spec.units) if spec is not None else ""
        meaning = spec.definition if spec is not None else ""
        lines += _commented(f"    {field_.name}: {type_name(field_.type)}{default}", f"{_unit_label(unit)} {meaning}",
                            "    ")
    return [*lines, "```"]


def readme_sections(text: str) -> dict[str, list[str]]:
    """{H2 heading: its lines} of a generated README, so a page can reuse a section as the README writes it."""
    found: dict[str, list[str]] = {}
    current = None
    for line in text.split("\n"):
        if line.startswith("## "):
            current = line[3:].strip()
            found[current] = []
        elif current is not None:
            found[current].append(line)
    return {heading: _trimmed(lines) for heading, lines in found.items()}


def _trimmed(lines: list[str]) -> list[str]:
    while lines and not lines[0].strip():
        lines = lines[1:]
    while lines and not lines[-1].strip():
        lines = lines[:-1]
    return lines


def read_by(ladder: Ladder, name: str) -> str:
    """The models that read `name`: those that need it, then those that read it when a source states it."""
    needed = [rung for rung in bottom_up(ladder) if name in ladder.parameters(rung.key)]
    stated = [rung for rung in bottom_up(ladder) if name in ladder.optional(rung.key)]
    listed = ", ".join(link(code(rung.key), f"#{rung_anchor(rung)}") for rung in needed)
    if stated:
        when = ", ".join(link(code(rung.key), f"#{rung_anchor(rung)}") for rung in stated)
        listed = f"{listed}; when stated: {when}" if listed else f"when stated: {when}"
    return listed or f"{NONE} (no model reads it yet)"


def site_vocabulary(ladder: Ladder, module: str) -> list[str]:
    sources = source_links(ladder, module)
    readers = first_readers(ladder)
    position = {rung.key: index for index, rung in enumerate(bottom_up(ladder))}
    authored = {parameter.name: index for index, parameter in enumerate(ladder.vocabulary)}
    rows = []
    for parameter in sorted(ladder.vocabulary, key=lambda item: (
            position[readers[item.name][0].key] if item.name in readers else len(position), authored[item.name])):
        meaning = prose(parameter.definition)
        if parameter.note:
            meaning += f"<br>*{prose(parameter.note)}*"
        rows.append((anchor(parameter_anchor(parameter.name)) + code(parameter.name),
                     prose(parameter.unit) if parameter.unit else NONE, prose(parameter.shape), meaning,
                     read_by(ladder, parameter.name), sources.get(parameter.name, NONE)))
    return table(("name", "SI unit", "shape", "meaning", "read by models", "source"), rows)


def reference_text(cited: Cited) -> str:
    reference = cited.reference
    parts = [f"**{cited.label}**: {prose(reference.title)}"]
    if reference.doi:
        parts.append(link(f"doi:{prose(reference.doi)}", reference.url or f"https://doi.org/{reference.doi}"))
    elif reference.url:
        parts.append(link(prose(reference.url), reference.url))
    else:
        parts.append("no stable URL or DOI")
    if reference.kind != "paper":
        parts.append(f"({prose(reference.kind)})")
    text = " ".join(parts)
    if reference.note:
        text += f". What the model uses: {prose(reference.note)}"
    return text


def model_heading(rung: Rung) -> str:
    # WHY an explicit id (attr_list): links into a model (#rung-m3-stribeck) predate these headings, from READMEs,
    # the all-types table and other sites; the id is a stable URL, so it keeps its old spelling.
    return f"## {rung.key} — {prose(rung.title)} {{ #{rung_anchor(rung)} }}"


def model_sections(item: Found, found: dict[str, Found], readme_of: dict[str, PurePosixPath],
                   runs: dict[str, str]) -> list[str]:
    """One H2 per model, bottom up: its equation, names, base and fallback, parameter count, code and references."""
    ladder = item.ladder
    out = readme_of[ladder.type]
    cited = cited_works(bottom_up(ladder))
    lines: list[str] = []
    for rung in bottom_up(ladder):
        lines += [model_heading(rung), ""]
        if rung.note:
            lines += [f"*{prose(rung.note)}*", ""]
        variants = [other for other in bottom_up(ladder) if other.level == rung.level and other is not rung]
        if variants:
            listed = ", ".join(link(code(other.key, False), f"#{rung_anchor(other)}") for other in variants)
            lines += [f"Variants on rung M{rung.level}: {listed}.", ""]
        panels = []
        if rung.equation.strip():
            panels.append(("Equation", ["```text", *textwrap.wrap(one_line(rung.equation), width=CODE_WIDTH,
                                                                   break_long_words=False, break_on_hyphens=False),
                                        "```"]))
        where = rung_lines(item.module, rung)
        if where is not None:
            panels.append(("Source", snippet(*where)))
        if len(panels) > 1:
            lines += tabs(*panels)
        elif panels:
            lines += [*panels[0][1], ""]
        if rung.base:
            base = link(code(rung.base, False), f"#{rung_anchor(ladder.rung(rung.base))}")
        elif rung.kind == "learned":
            base = "none: a learned net extends no model"
        else:
            base = "none: the root of the ladder"
        chain = " → ".join(link(code(key, False), f"#{rung_anchor(ladder.rung(key))}")
                           for key in ladder.fallback(rung.key))
        if datasheet_optional(ladder, rung):
            optional = (f"every {code(ladder.datasheet.__name__, False)} field its base does not hold "
                        f"({len(rung.optional)} names; see {link('Parameters', '#parameters')})")
        else:
            optional = names(rung.optional)
        facts = [
            f"- **Parameters**: {parameter_count(ladder, rung)}",
            f"- **Needs (new over its base)**: {names(rung.adds)}",
            f"- **Reads when stated**: {optional}",
            f"- **Base**: {base}",
            f"- **Fallback chain**: {chain}",
        ]
        for other_type, key in rung.composes:
            other = found[other_type].ladder.rung(key)
            target = relative(out, readme_of[other_type]) + f"#{rung_anchor(other)}"
            facts.append(f"- **Composes**: {link(f'{code(other_type, False)} {code(key, False)}', target)}")
        for wear in rung.wears:
            facts.append(f"- **Wears**: {code(wear.parameter, False)} grows with {prose(wear.usage)} "
                         f"({prose(wear.usage_unit)}), {prose(wear.law)} law {code(WEAR_LAWS[wear.law], False)}, "
                         f"at rate {code(wear.rate, False)}")
        if rung.code:
            folder = PACKAGE / rung.code
            target = PACKAGE_OUT / rung.code
            where = target / "README.md" if (folder / "README.md").is_file() else target
            facts.append(f"- **Code folder**: {link(code(rung.code, False), relative(out, where))}")
        as_data = "no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere"
        facts.append(f"- **Runs code**: {runs.get(rung.key, as_data)}")
        lines += facts
        if rung.references:
            lines += ["- **References**:"]
            lines += [f"    - {reference_text(cited[work])}" for work in rung.references]
        lines.append("")
    return lines


def models_summary(ladder: Ladder, runs_short: dict[str, str]) -> list[str]:
    rows = []
    for rung in bottom_up(ladder):
        adds = names(rung.adds)
        if rung.optional:
            adds += f" (+{len(rung.optional)} when stated)"
        rows.append((f"M{rung.level}", f"{link(code(rung.key), f'#{rung_anchor(rung)}')} {prose(rung.title)}",
                     parameter_count(ladder, rung), adds, runs_short.get(rung.key, "no")))
    return table(("rung", "model", "parameters", "adds", "runs code"), rows, right=(2,))


def type_page(item: Found, found: dict[str, Found], readme_of: dict[str, PurePosixPath],
              page_of: dict[PurePosixPath, PurePosixPath], runnable: dict[str, dict[str, tuple[str, str]]]) -> str:
    """A type's reference page: # Parameters (the stock dataclass first), # Models (the ladder, a table of every model,
    an H2 per model), # Outside (the block diagram and its ports), # Generic (defaults and ranges)."""
    ladder = item.ladder
    out = SITE_TYPES / f"{ladder.type}.md"
    source = readme_of[ladder.type]
    runs, runs_short = {}, {}
    for key, (where, note) in runnable.get(ladder.type, {}).items():
        ladder.rung(key)  # raises on a key the ladder no longer has
        path = PACKAGE_OUT / where
        if not (ROOT / path).is_file():
            raise FileNotFoundError(f"{ladder.type} {key}: runnable code {path} does not exist")
        status, _, rest = note.partition(": ") if note.startswith("partly: ") else ("yes", "", note)
        runs[key] = f"**{status}**: {link(code(where), github(path))}, {rest}"
        runs_short[key] = f"**{status}**: {link(code(PurePosixPath(where).name), github(path))}"
    readme_text = readme(item, found, readme_of)
    parts = readme_sections(readme_text)
    head = readme_text.split("\n## ", 1)[0].split("\n")
    title_at = next(index for index, line in enumerate(head) if line.startswith("# "))
    intro = head[title_at + 1:]
    # WHY the docstring itself, not the README's About section: that section opens with its own "From the docstring
    # of ladder.py:" line, and under the page's "About this ladder" lead-in it read twice (verifier 2026-12-10).
    about, _ = _about(importlib.import_module(item.module).__doc__ or "")
    module_about = about.split("\n") if about else []
    folder = PACKAGE_OUT / item.folder

    # Written as if from the README's place, so site_links points every relative link where the page is served.
    # WHY a lead paragraph and then "# Parameters" first (Zach, 2026-12-10: "lead essential with waht the stock
    # dataclass clook slike"): the old "## At a glance" H2 was there only because Material's table of contents keeps
    # just the first H1's children; the front matter's toc_all_h1 tells docs/overrides/partials/toc.html to show all.
    inside = [f"**{code(ladder.type, False)}**: " + "\n".join(_trimmed(intro)), ""]
    inside += ["# Parameters", ""]
    if ladder.datasheet is not None:
        cls_source = Path(inspect.getsourcefile(ladder.datasheet)).resolve()
        target = PACKAGE_OUT / cls_source.relative_to(PACKAGE).as_posix()
        where = f"{code(ladder.datasheet.__module__ + '.' + ladder.datasheet.__name__, False)}"
        inside += [(f"The stock dataclass: {where}, one SI number per field, None when a part's datasheet states none. "
                    f"Its fields are what model {code('M1.datasheet', False)} reads when stated. The Source tab "
                    f"shows {link(code(target.as_posix(), False), relative(source, target))} as written."), ""]
    else:
        inside += [(f"{code(ladder.type, False)} has no datasheet class yet, so its stock parameters are its ladder's "
                    f"vocabulary. The Source tab shows its definitions in "
                    f"{link(code((folder / 'ladder.py').as_posix(), False), 'ladder.py')} as written."), ""]
    table_tab = [(f"Every parameter the ladder holds, by the model that first reads it, with every model that reads "
                  f"it, and the line that defines it. {NONE} as a unit: dimensionless (a ratio or a count)."), "",
                 *site_vocabulary(ladder, item.module)]
    inside += tabs(("Table", table_tab), ("Source", parameters_source(ladder, item.module)))
    for heading in ("Aliases", "Packed names", "Deployment-only names"):
        inside += [f"## {heading}", "", *parts[heading], ""]
    inside += ["# Models", ""]
    inside += [("A model key is `M{rung}.{name}`: the rung (M0 to M7) says how much physics it carries, and models on "
                "the same rung are variants of each other. Every model reads the parameters of everything below it on "
                "its chain."), ""]
    inside += [*parts["The ladder"], ""]
    inside += [*models_summary(ladder, runs_short), ""]
    if module_about:
        inside += ["**About this ladder**, from the docstring of its " + link(code("ladder.py", False), "ladder.py")
                   + ":", "", *module_about, ""]
    inside += model_sections(item, found, readme_of, runs)
    text = site_links("\n".join(inside), source, out, page_of)
    all_types = relative(out, SITE_REFERENCE)
    text = text.replace(f"[docs/TYPES.md]({all_types})", f"[all types]({all_types})")
    page = ["---", f"title: {ladder.type}", "toc_all_h1: true", "---", "",
            site_banner(out, f"this type's {link(code('ladder.py', False), github(folder / 'ladder.py'))}, its "
                             f"datasheet class, its contract and its generic defaults"), "",
            text.rstrip("\n"), "",
            "# Outside", "", *outside_section(ladder.type, out),
            "# Generic", "", *generic_tab(ladder.type, ladder)]
    return "\n".join(page).rstrip("\n") + "\n"


HERO_CLASSES = {
    "parameters": "fill:#e8f1fb,stroke:#2f6aa3,color:#10243a",
    "models": "fill:#f1e6fb,stroke:#7a3db3,color:#2a1040",
    "outside": "fill:#e6f4ea,stroke:#2e7d32,color:#0d2e12",
    "generic": "fill:#fdf0dc,stroke:#b06a00,color:#3a2400",
}


# WHY this sentence first, word for word (the architecture session, 2026-12-10; Zach: "what the robot models basically
# do is, well, they standardize stuff across different types of parts ... there's no ... mention of the drivers"): the
# README leads with the same line.
DEFINITION = ("robot_models standardises each type of robot part: what it looks like from the outside (its contract) "
              "and how it behaves physically (its models), so any driver — the stock generic one, a vendor's, real or "
              "simulated — plugs in between, and every part of a type looks the same.")
# WHY included, not drawn here: the burger diagram is written once, by hand, in docs/explanation/system.md between
# the "burger" snippet markers; pymdownx.snippets pastes that section into this page at build time. The path is
# relative to the snippets base_path mkdocs.yml sets: "docs" (as it does) or the repo root.
BURGER_SOURCE = PurePosixPath("docs/explanation/system.md")


def burger_snippet() -> str:
    config = ROOT / "mkdocs.yml"
    text = config.read_text(encoding="utf-8") if config.is_file() else ""
    from_docs = re.search(r"base_path:\s*\[?\s*['\"]?docs['\"]?\s*\]?\s*$", text, re.MULTILINE)
    path = BURGER_SOURCE.relative_to("docs") if from_docs else BURGER_SOURCE
    return f'--8<-- "{path.as_posix()}:burger"'


def home(found: dict[str, Found]) -> str:
    """The site's home page: what robot_models is, the burger, one diagram of a type's views, where to go next."""
    items = in_nav_order(found)
    total = sum(len(item.ladder.rungs) for item in items)
    lines = [
        site_banner(SITE_INDEX, "each type folder's `ladder.py`"), "",
        "# robot_models", "",
        f"**{DEFINITION}**", "",
        "## Where it sits", "",
        burger_snippet(), "",
        "## One type, three views", "",
        (f"Generic physical models of robot part *types* (no maker, no SKU): {len(items)} types, {total} models. "
         "Every type is described three ways: its **parameters** (the stock dataclass a datasheet fills), its "
         "**models** (equations that read those parameters, from the ideal model up, grouped into rungs M0 to M7), "
         "and its **outside** (the ports a driver of it offers, each carrying a robot_msgs type). A **generic** part "
         "gives every parameter a default and a range; the generic **driver** is what runs a part behind its outside "
         "when no maker's driver does."), "",
        '<div class="hero" markdown>', "",
        "```mermaid",
        "flowchart LR",
        '  generic(["Generic part<br/>a default and a range<br/>for every parameter"])',
        '  parameters["Parameters<br/>the stock dataclass<br/>one SI field per datasheet value"]',
        '  models["Models<br/>M0 ideal ... M7 learned<br/>grouped into rungs;<br/>variants share a rung"]',
        ('  outside["Outside<br/>input ports: command, configure<br/>output ports: read, settings,<br/>'
         'status, diagnostics"]'),
        "  generic -->|fills| parameters",
        "  parameters -->|read by| models",
        "  models -->|predict what a driver reads| outside",
        *[f"  classDef {name} {style}" for name, style in HERO_CLASSES.items()],
        *[f"  class {name} {name}" for name in HERO_CLASSES],
        "```", "",
        "</div>", "",
        "## Where to go", "",
        f"- **{link('Tutorial', 'tutorial/index.md')}**: pick a generic servo, step two of its models and fit "
        "a hidden truth back.",
        f"- **{link('Reference: all types', 'reference/index.md')}**: every type with its parameter count and every "
        "model key, by rung.",
        f"- **{link('Explanation: the domain model', 'explanation/domain-model.md')}**: how parameters, models and the "
        "outside fit together, and what a variant is.",
        f"- **{link('Explanation: the system', 'explanation/system.md')}**: the contracts, the drivers (generic and "
        "vendor) and the models, layer by layer.",
        "",
        "## The types", "",
    ]
    page_path = {item.ladder.type: (SITE_TYPES / f"{item.ladder.type}.md").relative_to("docs").as_posix()
                 for item in items}
    lines += [f"- {link(code(item.ladder.type, False), page_path[item.ladder.type])}: "
              f"{prose(item.ladder.title)} {len(item.ladder.rungs)} models." for item in items]
    return "\n".join(lines).rstrip("\n") + "\n"


def site_files(found: dict[str, Found], readme_of: dict[str, PurePosixPath]) -> dict[PurePosixPath, str]:
    """{path: text} for the docs site: the home page, the all-types table (Reference) and a page per type."""
    page_of = {readme_of[name]: SITE_TYPES / f"{name}.md" for name in found}
    page_of[INDEX] = SITE_REFERENCE
    runnable = _runnable(found)
    unknown = sorted(set(runnable) - set(found))
    if unknown:
        raise KeyError(f"runnable code named for types that do not exist: {unknown}")
    files: dict[PurePosixPath, str] = {SITE_INDEX: home(found)}
    reference = site_links(index(found, readme_of), INDEX, SITE_REFERENCE, page_of).split("\n")
    title_at = next(index_ for index_, line in enumerate(reference) if line.startswith("# "))
    files[SITE_REFERENCE] = "\n".join([site_banner(SITE_REFERENCE, "each type folder's `ladder.py`"), "",
                                       *reference[title_at:]]).rstrip("\n") + "\n"
    for name, item in sorted(found.items()):
        files[SITE_TYPES / f"{name}.md"] = type_page(item, found, readme_of, page_of, runnable)
    return {path: site_tables(text) for path, text in files.items()}


def nav_problems(files: dict[PurePosixPath, str], root: Path) -> list[str]:
    """The site pages mkdocs.yml's nav does not list (each must be reachable from the sidebar)."""
    config = root / MKDOCS
    if not config.is_file():
        return [f"missing: {MKDOCS}"]
    text = config.read_text(encoding="utf-8")
    return [f"not in {MKDOCS} nav: {path.relative_to('docs').as_posix()}" for path in files
            if path.relative_to("docs").as_posix() not in text]


# --- the files -------------------------------------------------------------------------------------------------------

def generated() -> dict[PurePosixPath, str]:
    """{path relative to the repo root: its text} for every generated file."""
    found = discover()
    readme_of = {name: PACKAGE_OUT / item.folder / "README.md" for name, item in found.items()}
    files = {readme_of[name]: readme(item, found, readme_of) for name, item in sorted(found.items())}
    files[INDEX] = index(found, readme_of)
    return files


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true",
                        help="name each stale or missing generated file and exit 1; write nothing")
    parser.add_argument("--out", type=Path, default=ROOT,
                        help="the tree the generated files live in (default: this repository)")
    parser.add_argument("--site", action="store_true",
                        help="the docs site's pages instead (docs/index.md, docs/reference/index.md, "
                             "docs/reference/types/*.md); removes the retired docs/overview.md and docs/types/")
    args = parser.parse_args(argv)
    stale = []
    if args.site:
        found = discover()
        readme_of = {name: PACKAGE_OUT / item.folder / "README.md" for name, item in found.items()}
        files = site_files(found, readme_of)
        stale += nav_problems(files, ROOT)
        for retired in SITE_RETIRED:
            target = args.out / retired
            if not target.exists():
                continue
            if args.check:
                stale.append(f"retired: {retired.as_posix()}")
                continue
            # WHY removed here, not left to a person: a stale page beside the new layout would be served and linked.
            if target.is_dir():
                for path in sorted(target.rglob("*"), reverse=True):
                    path.rmdir() if path.is_dir() else path.unlink()
                target.rmdir()
            else:
                target.unlink()
            print(f"removed {retired.as_posix()}")
    else:
        files = generated()
    for path, text in files.items():
        target = args.out / path
        current = target.read_text(encoding="utf-8") if target.is_file() else None
        if current == text:
            continue
        if args.check:
            stale.append(f"{'stale' if current is not None else 'missing'}: {path.as_posix()}")
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text, encoding="utf-8", newline="\n")
        print(f"wrote {path.as_posix()}")
    if stale:
        print("\n".join(stale))
        print(f"regenerate: {REGENERATE_SITE if args.site else REGENERATE}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
