"""robot_models reads parts, parts never import models -- and robot_models never imports robotparts either.

WHY (Zach, 2026-12-10): a part's datasheet is assembled in robotparts; robot_models binds it with
`<Type>.from_part(datasheet, mapping=None)`, duck-typed, so robot_models' core stays stdlib-only and below nothing.
FROZEN RULER: committed before the migration was dispatched; the migration must not edit it.
"""
import ast
import pathlib

SRC = pathlib.Path(__file__).resolve().parents[1] / "src" / "robot_models"


def test_robot_models_never_imports_robotparts():
    offenders = []
    for path in SRC.rglob("*.py"):
        for node in ast.walk(ast.parse(path.read_text(), filename=str(path))):
            names = [a.name for a in node.names] if isinstance(node, ast.Import) else (
                [node.module] if isinstance(node, ast.ImportFrom) and node.module else [])
            if any(n == "robotparts" or n.startswith("robotparts.") for n in names):
                offenders.append(str(path.relative_to(SRC)))
    assert offenders == []
