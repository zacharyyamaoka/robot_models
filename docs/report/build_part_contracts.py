"""Build reports/part-contracts-2026-11-29.html: PEP 0005's part outsides, their code and the conformance matrix.

    cd ~/robot_models && env -u VIRTUAL_ENV .venv/bin/python docs/report/build_part_contracts.py

Reads the matrix from hardware_interface_agent's run E004-part-contracts (probes/part_contracts.py wrote it) and runs the
"API at a glance" here, statement by statement, so every output on the page is real.
"""

from __future__ import annotations

import ast
import contextlib
import html
import inspect
import io
import json
import subprocess
from pathlib import Path

from pygments import highlight
from pygments.formatters import HtmlFormatter
from pygments.lexers import PythonLexer

ROOT = Path(__file__).resolve().parents[2]
EVIDENCE = Path.home() / "hardware_interface_agent/runs/E004-part-contracts/evidence.json"
OUT = ROOT / "reports/part-contracts-2026-11-29.html"

GLANCE = '''\
import numpy as np
from robot_msgs.control import ServoCommand
from robot_msgs.sensor import CameraSettings
from robot_models.interfaces import IdealCamera, IdealServo, ServoSettings

servo = IdealServo("hinge")
servo.read().position
servo.command(ServoCommand(name=("hinge",), position=np.array([0.01])))
servo.read().position
servo.configure(ServoSettings(max_effort=2.0))
servo.run("identify").values
[u.title for u in servo.utilities()]

camera = IdealCamera("front", "rgbd")
type(camera.read()).__name__
camera.configure(CameraSettings(exposure_time=0.002)).exposure_time
hasattr(camera, "command")
camera.status()
'''


def run_glance() -> list[tuple[str, str]]:
    """(statement, its output) pairs: each top-level statement run in order, an expression's value shown."""
    namespace: dict = {}
    pairs = []
    tree = ast.parse(GLANCE)
    lines = GLANCE.splitlines()
    body = list(tree.body)
    imports = [n for n in body if isinstance(n, (ast.Import, ast.ImportFrom))]
    for node in body:
        if node in imports[1:]:
            continue  # WHY: the imports read as one block, as a reader writes them
        last = imports[-1] if node is imports[0] else node
        source = "\n".join(lines[node.lineno - 1:last.end_lineno])
        if node is imports[0]:
            exec(compile(ast.Module(imports, []), "<glance>", "exec"), namespace)  # noqa: S102
            pairs.append((source, ""))
            continue
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            if isinstance(node, ast.Expr):
                value = eval(compile(ast.Expression(node.value), "<glance>", "eval"), namespace)  # noqa: S307
                shown = "" if value is None else repr(value)
            else:
                exec(compile(ast.Module([node], []), "<glance>", "exec"), namespace)  # noqa: S102
                shown = ""
        pairs.append((source, (out.getvalue() + shown).strip()))
    return pairs


def code(source: str) -> str:
    return highlight(source, PythonLexer(), HtmlFormatter(nowrap=True))


def excerpt(obj) -> str:
    return code(inspect.getsource(obj))


def matrix(evidence: dict) -> tuple[str, str, dict]:
    results = evidence["results"]
    names = next(([o["check"] for o in row["outcomes"]] for row in results.values() if "outcomes" in row), [])
    marks = {"pass": ("✓", "pass"), "fail": ("✗", "fail"), "n/a": ("·", "na")}
    head = "".join(f"<th class='rot'><span>{html.escape(n)}</span></th>" for n in names)
    rows, failures = [], []
    totals = {"impls": 0, "green": 0}
    for label, row in results.items():
        got = {o["check"]: o for o in row.get("outcomes", [])}
        cells = []
        for n in names:
            o = got.get(n)
            mark, cls = marks[o["result"]] if o else ("?", "fail")
            title = html.escape(o["detail"]) if o and o["detail"] else ""
            cells.append(f"<td class='{cls}' title='{title}'>{mark}</td>")
        applicable = [o for o in got.values() if o["result"] != "n/a"]
        passed = sum(o["result"] == "pass" for o in applicable)
        totals["impls"] += 1
        totals["green"] += passed == len(applicable)
        rows.append(f"<tr><td class='impl'>{html.escape(label)}</td><td><code>{html.escape(row['contract'])}</code></td>"
                    f"{''.join(cells)}<td class='score'>{passed}/{len(applicable)}</td></tr>")
        failures += [f"<li><b>{html.escape(label)}</b> <code>{o['check']}</code>: {html.escape(o['detail'])}</li>"
                     for o in applicable if o["result"] == "fail"]
    table = (f"<table class='matrix'><thead><tr><th>implementation</th><th>contract</th>{head}<th>pass</th></tr></thead>"
             f"<tbody>{''.join(rows)}</tbody></table>")
    return table, "".join(failures), totals


def sha(repo: Path) -> str:
    return subprocess.run(["git", "-C", str(repo), "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip()


def build() -> Path:
    from robot_models.interfaces import Camera, Servo, ServoSettings, Utility
    from robot_models.interfaces.adapters import HardwareInterfaceServo
    from robot_models.interfaces.camera import SpectralFrame
    from robot_models.interfaces.conformance import check_configure_refuses, check_reset

    evidence = json.loads(EVIDENCE.read_text(encoding="utf-8"))
    table, failures, totals = matrix(evidence)
    glance = "".join(f"<pre class='code'>{code(src)}</pre>" + (f"<pre class='out'>{html.escape(out)}</pre>" if out else "")
                     for src, out in run_glance())
    style = HtmlFormatter().get_style_defs(".code")
    shas = evidence.get("stock", {})
    page = f"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>Part outsides</title>
<style>
:root {{ --bg:#fff; --fg:#1d1d1f; --muted:#666; --line:#e3e3e6; --pass:#1f7a3a; --fail:#b3261e; --code:#f6f6f8; }}
@media (prefers-color-scheme: dark) {{ :root {{ --bg:#16161a; --fg:#ececf0; --muted:#9a9aa3; --line:#2c2c33; --pass:#5fd38a;
  --fail:#ff7a70; --code:#1f1f25; }} }}
body {{ background:var(--bg); color:var(--fg); font:15px/1.55 -apple-system, system-ui, sans-serif; margin:0; }}
main {{ max-width:1180px; margin:0 auto; padding:24px 16px 64px; }}
h1 {{ font-size:24px; margin:0 0 6px; }} h2 {{ margin-top:36px; border-bottom:1px solid var(--line); padding-bottom:4px; }}
.verdict {{ font-size:17px; }} .muted {{ color:var(--muted); }}
pre {{ background:var(--code); padding:10px 12px; border-radius:6px; overflow-x:auto; font-size:13px; margin:6px 0; }}
pre.out {{ color:var(--muted); background:transparent; border-left:3px solid var(--line); margin-top:-4px; }}
code {{ font-size:13px; }}
.scroll {{ overflow-x:auto; }}
table {{ border-collapse:collapse; font-size:13px; }} td, th {{ border-bottom:1px solid var(--line); padding:4px 6px; }}
table.matrix td {{ text-align:center; }} table.matrix td.impl {{ text-align:left; white-space:nowrap; }}
th.rot {{ height:150px; vertical-align:bottom; }} th.rot span {{ writing-mode:vertical-rl; transform:rotate(180deg); }}
td.pass {{ color:var(--pass); }} td.fail {{ color:var(--fail); font-weight:700; }} td.na {{ color:var(--muted); }}
td.score {{ font-weight:600; }}
table.types td {{ vertical-align:top; }}
{style}
@media (prefers-color-scheme: dark) {{ .code {{ filter:invert(0.88) hue-rotate(180deg); }} }}
</style></head><body><main>
<h1>One outside per part type</h1>
<p class="muted">robot_models PEP 0005 · Hardware Interface track P4 · 2026-11-29 · Claude Code (claude-opus-5-5)</p>
<p class="verdict"><b>Every part type now has one pure outside, and {totals['green']} of {totals['impls']} off-device
implementations pass their type's whole conformance suite</b>; the {totals['impls'] - totals['green']} that do not are real gaps
in the implementations (no settings, a fiducial camera, no lens model), listed below. On robot_models <code>main</code>
(stock at run time: {', '.join(f'{k} <code>{v}</code>' for k, v in shas.items())}).</p>

<h2>API at a glance</h2>
<p>Run as shown in a fresh interpreter; each output is the real one.</p>
{glance}

<h2>The five contracts</h2>
<table class="types"><tr><th>type</th><th>read()</th><th>command()</th><th>settings</th><th>utilities</th></tr>
<tr><td>servo</td><td>ServoState (one joint)</td><td>ServoCommand</td><td>ServoSettings: max_effort, max_velocity, watchdog_timeout</td><td>check_comms, reset, identify (wiggle)</td></tr>
<tr><td>camera: rgb / rgbd / hyperspectral</td><td>Image / RgbdFrame / SpectralFrame, + camera_info() → CameraInfo</td><td>none</td><td>robot_msgs CameraSettings</td><td>check_comms, reset, identify (snapshot)</td></tr>
<tr><td>gripper</td><td>JointState (width m, force N)</td><td>GripperCommand</td><td>GripperSettings: max_effort, speed</td><td>check_comms, reset, identify (twitch)</td></tr>
<tr><td>conveyor</td><td>JointState (travel m, speed m/s)</td><td>ServoCommand (velocity, NaN position)</td><td>ConveyorSettings: max_speed, acceleration</td><td>check_comms, reset, identify (jog)</td></tr>
<tr><td>encoder</td><td>JointState (angle rad)</td><td>none</td><td>EncoderSettings: zero_offset, filter_bandwidth</td><td>check_comms, reset</td></tr></table>
<p>Every part also answers <code>status()</code>, <code>diagnostics()</code>, <code>utilities()</code>,
<code>run(name, dry_run=False)</code> and <code>close()</code>. Settings fields are None for "not supported" (read) and
"leave as is" (configure).</p>

<h2>Code</h2>
<p>The servo outside (<code>src/robot_models/interfaces/servo.py</code>):</p>
<pre class="code">{excerpt(ServoSettings)}</pre><pre class="code">{excerpt(Servo)}</pre>
<p>One camera outside; only the frame type differs (<code>camera.py</code>):</p>
<pre class="code">{excerpt(Camera)}</pre>
<pre class="code">{code('CAMERA_FRAMES = {"rgb": Image, "rgbd": RgbdFrame, "hyperspectral": SpectralFrame}')}</pre>
<pre class="code">{excerpt(SpectralFrame)}</pre>
<p>The utility descriptor, RobotDx's vocabulary (<code>core.py</code>):</p>
<pre class="code">{excerpt(Utility)}</pre>
<p>Two of the 17 conformance checks (<code>conformance.py</code>):</p>
<pre class="code">{excerpt(check_reset)}</pre><pre class="code">{excerpt(check_configure_refuses)}</pre>
<p>Every sim2real backend reaches the servo outside through one adapter (<code>adapters.py</code>):</p>
<pre class="code">{excerpt(HardwareInterfaceServo)}</pre>

<h2>Conformance matrix</h2>
<p>✓ pass · ✗ fail · · not applicable (a sensor takes no command; an encoder has no identify). Hover a cell for its
reason. Run E004-part-contracts, <code>hardware_interface_agent/probes/part_contracts.py</code>; each group in the venv
that imports it. The robot_models rows are the in-repo cases of <code>tests/test_part_conformance.py</code>.</p>
<div class="scroll">{table}</div>
<h3>Every failure</h3><ul>{failures}</ul>

<h2>Decided for you</h2>
<ul>
<li><b>Contracts live in <code>robot_models.interfaces</code></b>, not inside the type folders: the three cameras share one module and the folders stay PEP 0004's ladders. Undo: move the modules.</li>
<li><b>No identify on an encoder</b> (RobotDx: "a driver whose device has no harmless way to show itself does not register identify"), against the brief's list. Undo: add a <code>Utility</code> to <code>encoder.UTILITIES</code>.</li>
<li><b>A servo is one joint</b>; an arm is P1's tree of servos.</li>
<li><b><code>RgbdFrame</code> and <code>SpectralFrame</code> are defined in robot_models</b> until robot_msgs takes them; a gripper's and a belt's state reuse <code>JointState</code>, a belt's command reuses <code>ServoCommand</code>.</li>
<li><b><code>reset</code> returns live settings to the stored ones</b>, as a board reboot does; the suite checks it.</li>
<li><b>No options on <code>run()</code></b> yet, to keep the contract small.</li>
</ul>

<h2>What is missing</h2>
<ul>
<li>sim2real <code>KinematicConfig</code>, <code>ClawTwinConfig</code> and like_keras's example backends declare no servo setting: <code>settings</code> fails (and so configure / reset have nothing to act on).</li>
<li>sim2real's camera twin is a fiducial detector: its frame is a <code>FiducialArray</code>, not an <code>Image</code>.</li>
<li>hyper_rgb's line-scan twins have no lens model, so no <code>CameraInfo</code>.</li>
<li>Multi-joint twins (UR5e, five-bar, full arm) are not rows: a servo is one joint, and a per-joint view of a shared plant is P1's job.</li>
<li>No real implementation was run (by design: no device opened).</li>
</ul>
<p class="muted">Built by <code>docs/report/build_part_contracts.py</code> at robot_models <code>{sha(ROOT)}</code>.</p>
</main></body></html>
"""
    OUT.write_text(page, encoding="utf-8")
    return OUT


if __name__ == "__main__":
    print(build())
