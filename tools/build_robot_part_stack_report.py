"""Build the robot part stack diagram twice from one spec: an Obsidian canvas for Zach's vault and a self-contained HTML
report (inline SVG) in this repo's reports/.

    python3 /home/bam/robot_models/tools/build_robot_part_stack_report.py

WHY one spec for both (2026-12-10): the canvas and the report must never disagree about a box, its status or its
file:line, so both are generated from NODES / EDGES below. Statuses were read from the code on 2026-12-10.
"""

from __future__ import annotations

import html
import json
import math
from pathlib import Path

CANVAS = Path("/home/bam/zach_brain/Projects/BAM Robotics/Notes/Robot Part Stack — System Diagram (2026-12-10).canvas")
REPORT = Path("/home/bam/robot_models/reports/robot-part-stack-2026-12-10.html")

# package -> (label, colour). WHY hex, not Obsidian presets: red is kept for problems only (calm-UI rule).
PACKAGES = {
    "deployment": ("deployment level (like_keras Deployment)", "#1f9e9e"),
    "robot_msgs": ("robot_msgs", "#64748b"),
    "sim2real": ("sim2real", "#9a6b3f"),
    "io_diagnostics": ("io-diagnostics (RobotDx)", "#c0567d"),
    "robot_components": ("robot_components", "#b59a1c"),
    "robot_drivers": ("robot_drivers (new, being built)", "#7c5cc4"),
    "driver_moteus": ("driver_moteus", "#d9782b"),
    "robot_models": ("robot_models (inside)", "#2b84c6"),
    "robotparts": ("robotparts (pure data)", "#2f9d5d"),
}
STATUS = {"built": "BUILT", "partial": "PARTIAL", "missing": "NOT BUILT", "concept": "OWNED HERE", "leak": "LEAK"}

W, H = 230, 115  # node size
COL = [40 + i * 320 for i in range(5)]  # five columns, 90 px gaps so a horizontal edge's verb fits between boxes
ROW = {"dep1": 80, "dep2": 230, "rc1": 420, "rc2": 570, "dm": 760, "rm": 950, "rp": 1140}
VIEW_W, VIEW_H = 1600, 1300

# id, package, (column, row), title, his name (or ""), status, lines, cite, ladder level
SPEC = [
    # --- deployment level: owns what parts share ------------------------------------------------------------------
    ("attach", "deployment", (0, "dep1"), "serve / attach_hardware", "", "built",
     ["the remote hardware interface: a", "script or RobotDx attaches"], "like_keras/part.py:553 · :661", ""),
    ("shared", "deployment", (1, "dep1"), "Deployment: shared things", "", "concept",
     ["one MujocoWorld · the CAN bus", "clock · data recorder · threads"], "like_keras/deployment.py:160", ""),
    ("lkpart", "deployment", (0, "dep2"), "part_component() (old path)", "", "partial",
     ["generated 7-port wrapper; stays", "until robot_components replaces it"], "like_keras/part.py:273", ""),
    ("hw", "deployment", (1, "dep2"), "HardwareInterface", "his part.to_hardware_interface()", "partial",
     ["hardware(rd, parts) -> PartTree:", "every part's component, ONE robot"], "like_keras/part.py:456 · :309", ""),
    ("rmhi", "robot_msgs", (2, "dep1"), "HardwareInterface (joints)", "", "built",
     ["joint-named read()/write() over ONE", "backend, per HardwareDeployment"],
     "robot_msgs/control/hardware_interface.py:120", ""),
    ("devaddr", "robot_msgs", (2, "dep2"), "DeviceAddress", "", "built",
     ["Usb | Can | Serial | Ethernet ...", "what plug-in detection hands over"],
     "robot_msgs/control/device_address.py:237", ""),
    ("dx", "io_diagnostics", (3, "dep2"), "RobotDx", "", "partial",
     ["plugins open the port themselves;", "no registry; Command tab on a lane"],
     "io-diagnostics/plugins.d/moteus_servo.toml", "D4"),
    ("s2rback", "sim2real", (4, "dep1"), "Rack backends", "", "leak",
     ["reach CAN 11 WITHOUT driver_moteus,", "so no D1/D2 ruler covers them"],
     "sim2real/hardware/mujoco.py:160 · real.py:127", ""),
    ("s2rtwin", "sim2real", (4, "dep2"), "RobotTwin.calibrate()", "", "built",
     ["fits THIS copy's parameters", "(instance data, not part data)"], "sim2real/twin.py:802", ""),
    # --- components and the outside contracts ---------------------------------------------------------------------
    ("rcrobot", "robot_components", (0, "rc1"), "RobotComponent: the cell", "", "built",
     ["ports, status transition(), control", "input, diagnostics every 1 s"],
     "robot_components/robot.py:87 · status.py:52", ""),
    ("rcservo", "robot_components", (1, "rc1"), "ServoComponent(driver=)", "his RobotComponent", "built",
     ["ONE per part; reaches the driver", "only through ServoDriver"], "robot_components/servo.py:28", "D3"),
    ("rcproto", "robot_components", (0, "rc2"), "ServoDriver / CameraDriver", "", "partial",
     ["a SECOND copy of the SERVO contract", "(minus diagnostics)"],
     "robot_components/driver_protocols.py:61", ""),
    ("rdcomp", "robot_drivers", (2, "rc1"), "component(driver)", "", "partial",
     ["driver -> robot_components class", "of its type (else the lk wrapper)"],
     "robot_drivers/component.py:47 (in progress)", ""),
    ("rdreg", "robot_drivers", (3, "rc1"), "registry: part -> driver", "home of part.component()", "missing",
     ["each driver declares the part ids /", "types it drives (entry point)"], "proposed", ""),
    ("rdladder", "robot_drivers", (4, "rc1"), "ladder D0-D4 + DriverRulers", "", "partial",
     ["one ruler set per contract; each", "driver names a DriverSpec"],
     "robot_drivers/ladder.py:37 · driver_rulers.py", ""),
    ("rdcontract", "robot_drivers", (2, "rc2"), "SERVO · CAMERA_RGBD", "his RobotDriver", "partial",
     ["the outside contract: a Protocol a", "driver satisfies, not a layer"],
     "robot_models/interfaces/servo.py:28 · :45", ""),
    ("rdgeneric", "robot_drivers", (3, "rc2"), "GenericServo", "", "built",
     ["the stock driver over any model", "(not moteus' base class today)"],
     "robot_models/interfaces/generic.py:268", ""),
    # --- driver_moteus --------------------------------------------------------------------------------------------
    ("dmcfg", "driver_moteus", (0, "dm"), "MoteusConfig.from_servo()", "his set_cfg_from_part", "built",
     ["limits from the composed servo;", "gains passed in (a tuning result)"], "driver_moteus/config.py:72", ""),
    ("dmpart", "driver_moteus", (1, "dm"), "MoteusServoPart(backend=)", "his MoteusDriver", "built",
     ["implements SERVO; backend twin|real", "(real is read-only today)"], "driver_moteus/part.py:108 · :442", ""),
    ("dmcodec", "driver_moteus", (2, "dm"), "messages.py", "", "built",
     ["ServoCommand <-> MoteusCommand", "MoteusFeedback -> ServoState"], "driver_moteus/messages.py:83 · :115", "D1"),
    ("dmtwin", "driver_moteus", (3, "dm"), "FirmwareTwin", "", "built",
     ["the board's firmware, copied: conf", "table, modes, limits, faults"], "driver_moteus/firmware_twin.py:305", "D2"),
    ("dmsdk", "driver_moteus", (4, "dm"), "moteus SDK -> fdcanusb", "", "built",
     ["the vendor path (real backend),", "under a query-only transport"], "driver_moteus/part.py:227", "D0"),
    # --- robot_models: the inside ---------------------------------------------------------------------------------
    ("rmmodel", "robot_models", (0, "rm"), "Model rungs .from_part()", "his RobotModel", "built",
     ["BldcMotor / Gearbox / FocController", ".from_part(datasheet, mapping)"], "robot_models/model_family.py:94 · :244", ""),
    ("rmcompose", "robot_models", (1, "rm"), "compose_servo(m, g, d)", "", "built",
     ["three catalog parts -> one", "IntegratedServo: what a driver runs"],
     "robot_models/actuators/servo/compose.py:115", ""),
    ("rmjoint", "robot_models", (2, "rm"), "standard joint model", "", "built",
     ["RigidJointModel (twin default) or", "a servo rung's .joint_model()"], "robot_models/joint_model.py:43 · :149", ""),
    ("rminner", "robot_models", (3, "rm"), "JOINT_MODEL · CAMERA_MODEL", "", "built",
     ["the inner contract: the twin pushes", "on physics through it, nothing else"],
     "robot_models/interfaces/joint_model.py:178", ""),
    ("rmworld", "robot_models", (4, "rm"), "MujocoWorld", "", "built",
     ["ONE world per deployment;", ".joint(name) feeds each servo twin"],
     "robot_models/mujoco_world.py:61 · :88", ""),
    # --- robotparts: pure data (read right to left: raw -> part) --------------------------------------------------
    ("rppart", "robotparts", (0, "rp"), "RobotPart(id, datasheet=)", "", "built",
     ["pure data: datasheet, ports, views,", "measured. No factories on it"], "robotparts/types.py:646 · :680", ""),
    ("rpcombine", "robotparts", (1, "rp"), "Datasheet.combine()", "", "built",
     ["prefer / pick / why -> datasheet", "of record; disagreements kept"],
     "robotparts/datasheet/datasheet.py:121", ""),
    ("rpextract", "robotparts", (2, "rp"), "extract per source", "", "partial",
     ["sources/<name>.py beside the raw", "file; moteus transcribed by hand"],
     ".../sources/moteus_hardware_specs.py", ""),
    ("rpraw", "robotparts", (3, "rp"), "raw sources", "", "built",
     ["sources/<name>.html .step .webp", "each pinned by sha256"], "user/parts/.../mjbots-moteus-r4-11/sources/", ""),
    ("rpinst", "robotparts", (4, "rp"), "this copy's facts", "not on RobotPart", "missing",
     ["CAN id, adapter, gains, homing,", "calibration: deployment folder"],
     "today: RobotConfig / HardwareFolder", ""),
]
NODES = [(nid, pkg, COL[c], ROW[r], *rest) for nid, pkg, (c, r), *rest in SPEC]


def groups():
    """One group per package: the bounding box of its boxes, padded (so a moved box never escapes its group)."""
    out = []
    for pkg in PACKAGES:
        mine = [n for n in NODES if n[1] == pkg]
        if not mine:
            continue
        x0 = min(n[2] for n in mine) - 18
        y0 = min(n[3] for n in mine) - 32
        x1 = max(n[2] for n in mine) + W + 18
        y1 = max(n[3] for n in mine) + H + 14
        out.append((f"g_{pkg}", pkg, x0, y0, x1 - x0, y1 - y0))
    return out


GROUPS = groups()

# from, to, verb, style: solid | proposed | problem
EDGES = [
    ("rpraw", "rpextract", "extract", "solid"),
    ("rpextract", "rpcombine", "combine", "solid"),
    ("rpcombine", "rppart", "slots into", "solid"),
    ("rppart", "rmmodel", "from_part builds", "solid"),
    ("rmmodel", "rmcompose", "composes", "solid"),
    ("rmcompose", "rmjoint", "builds", "solid"),
    ("rmcompose", "dmcfg", "builds config", "solid"),
    ("rmjoint", "rminner", "implements", "solid"),
    ("rmworld", "rminner", "implements", "solid"),
    ("dmtwin", "rminner", "runs on", "solid"),
    ("dmcfg", "dmpart", "configures", "solid"),
    ("dmpart", "dmcodec", "uses", "solid"),
    ("dmcodec", "dmtwin", "twin", "solid"),
    ("dmtwin", "dmsdk", "copies", "solid"),
    ("dmpart", "rdcontract", "implements", "solid"),
    ("rdgeneric", "rdcontract", "implements", "solid"),
    ("rcservo", "dmpart", "wraps", "solid"),
    ("rcservo", "rcrobot", "is a", "solid"),
    ("rdcomp", "rcservo", "builds", "solid"),
    ("rdreg", "rdcomp", "calls", "proposed"),
    ("devaddr", "rdreg", "maps to part", "proposed"),
    ("hw", "rcservo", "holds one per part", "solid"),
    ("hw", "lkpart", "holds (today)", "solid"),
    ("shared", "hw", "owns", "solid"),
    ("attach", "shared", "serves", "solid"),
    ("rmhi", "hw", "becomes a view", "proposed"),
    ("s2rback", "rmhi", "backs", "problem"),
    ("s2rtwin", "s2rback", "parameters", "solid"),
    ("dx", "devaddr", "detects", "solid"),
]

LADDER = [
    ("D0", "vendor only", "the maker's SDK alone", "moteus SDK -> fdcanusb (driver_moteus/part.py:227)",
     "the device", "skipped off-device (driver's own gated example)"),
    ("D1", "our driver", "robot_msgs <-> vendor types, lossless", "messages.py (driver_moteus/messages.py:83)",
     "the round trip", "robot_drivers/ladder.py: round_trip_mismatches (in progress)"),
    ("D2", "firmware twin", "recorded real session replays: accept / reject / clamp identical",
     "FirmwareTwin (firmware_twin.py:305) on the standard model via JOINT_MODEL", "the device's recorded replies",
     "DriverRulers replay + model_is_standard (built in robot_models, moving)"),
    ("D3", "like_keras component", "driver inside its type's component", "ServoComponent (robot_components/servo.py:28)",
     "the component's ports", "robot_drivers component.check_component (in progress)"),
    ("D4", "RobotDx", "plug in -> type -> registry -> component; every tab fills, Command included",
     "RobotDx through attach_hardware (deployment level)", "io-diagnostics' host",
     "not built: plugins still open the port directly"),
]


def lines_of(node):
    _, pkg, x, y, title, his, status, lines, cite, level = node
    return title, his, status, lines, cite, level


# ------------------------------------------------------------------------------------------------- canvas

CANVAS_SCALE = 1.6


def canvas() -> dict:
    s = CANVAS_SCALE
    nodes = []
    for gid, pkg, x, y, w, h in GROUPS:
        label, colour = PACKAGES[pkg]
        nodes.append({"id": gid, "type": "group", "x": round(x * s), "y": round(y * s), "width": round(w * s),
                      "height": round(h * s), "label": label, "color": colour})
    for node in NODES:
        nid, pkg, x, y = node[:4]
        title, his, status, lines, cite, level = lines_of(node)
        badge = f" · **{level}**" if level else ""
        text = f"**{title}**{badge}\n\n`{STATUS[status]}`"
        if his:
            text += f" · *{his}*"
        text += "\n\n" + " ".join(lines) + f"\n\n`{cite}`"
        nodes.append({"id": nid, "type": "text", "x": round(x * s), "y": round(y * s), "width": round(W * s),
                      "height": round(H * s) + 20, "text": text, "color": PACKAGES[pkg][1]})
    edges = []
    for i, (a, b, verb, style) in enumerate(EDGES):
        fs, ts = sides(a, b)
        edge = {"id": f"e{i:02d}", "fromNode": a, "toNode": b, "fromSide": fs, "toSide": ts, "label": verb,
                "toEnd": "arrow"}
        if style == "problem":
            edge["color"] = "1"
        elif style == "proposed":
            edge["label"] = verb + " (proposed)"
        edges.append(edge)
    title = {"id": "title", "type": "text", "x": 0, "y": -260, "width": round(1460 * s), "height": 200,
             "text": "# Robot part stack — 2026-12-10\nData flows UP: raw sources -> RobotPart -> models -> driver -> "
                     "component -> the deployment's hardware interface. A part stops at `part.component(backend=)`; "
                     "the hardware interface is one level up because it owns the shared world, bus, clock and "
                     "recorder (Zach, 2026-12-10). Report: `/home/bam/robot_models/reports/robot-part-stack-2026-12-10.html`"}
    return {"nodes": [title] + nodes, "edges": edges}


def box(nid):
    for node in NODES:
        if node[0] == nid:
            return node[2], node[3], W, H
    raise KeyError(nid)


EDGE_SIDES = {("rmhi", "hw"): ("left", "right")}


def sides(a, b):
    if (a, b) in EDGE_SIDES:
        return EDGE_SIDES[(a, b)]
    ax, ay, aw, ah = box(a)
    bx, by, bw, bh = box(b)
    dx = (bx + bw / 2) - (ax + aw / 2)
    dy = (by + bh / 2) - (ay + ah / 2)
    if abs(dy) > 60:
        return ("top", "bottom") if dy < 0 else ("bottom", "top")
    return ("right", "left") if dx > 0 else ("left", "right")


# ------------------------------------------------------------------------------------------------- svg


def anchor(nid, side, offset=0.0):
    x, y, w, h = box(nid)
    return {"top": (x + w / 2 + offset, y), "bottom": (x + w / 2 + offset, y + h),
            "left": (x, y + h / 2), "right": (x + w, y + h / 2)}[side]


def svg() -> str:
    out = [f'<svg viewBox="0 0 {VIEW_W} {VIEW_H}" xmlns="http://www.w3.org/2000/svg" role="img" '
           'aria-label="Robot part stack system diagram" font-family="Inter, system-ui, sans-serif">',
           '<defs>'
           '<marker id="arr" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
           '<path d="M0,0 L10,5 L0,10 z" class="ah"/></marker>'
           '<marker id="arrp" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
           '<path d="M0,0 L10,5 L0,10 z" class="ahp"/></marker></defs>']
    for gid, pkg, x, y, w, h in GROUPS:
        label, colour = PACKAGES[pkg]
        out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" fill="{colour}" fill-opacity="0.07" '
                   f'stroke="{colour}" stroke-opacity="0.55" stroke-width="1.2"/>')
        out.append(f'<text x="{x + 12}" y="{y + 20}" class="glabel" fill="{colour}">{html.escape(label)}</text>')
    edge_svg, label_svg = [], []
    for a, b, verb, style in EDGES:
        fs, ts = sides(a, b)
        x1, y1 = anchor(a, fs)
        x2, y2 = anchor(b, ts)
        cls = {"solid": "edge", "proposed": "edge proposed", "problem": "edge problem"}[style]
        marker = "arrp" if style == "problem" else "arr"
        if fs in ("top", "bottom"):
            my = (y1 + y2) / 2
            path = f"M{x1:.0f},{y1:.0f} C{x1:.0f},{my:.0f} {x2:.0f},{my:.0f} {x2:.0f},{y2:.0f}"
            lx, ly = (x1 + x2) / 2, my + 4
            vertical = True
        else:
            mx = (x1 + x2) / 2
            path = f"M{x1:.0f},{y1:.0f} C{mx:.0f},{y1:.0f} {mx:.0f},{y2:.0f} {x2:.0f},{y2:.0f}"
            vertical = False
            lx, ly = mx, (y1 + y2) / 2 - 11  # WHY above the line: the verb sits in the 90 px gap, never on a box
        edge_svg.append(f'<path d="{path}" class="{cls}" marker-end="url(#{marker})"/>')
        tw = 6.0 * len(verb) + 10
        nudge_x, nudge_y = {("rppart", "rmmodel"): (0, -9)}.get((a, b), (0, 0))
        lx, ly = lx + nudge_x, ly + nudge_y
        if vertical:
            lx += tw / 2 + 6  # WHY beside the line, not on it: the arrow stays readable
        lcls = "elabel problem" if style == "problem" else "elabel"
        label_svg.append(f'<rect x="{lx - tw / 2:.0f}" y="{ly - 11:.0f}" width="{tw:.0f}" height="15" rx="4" class="lbg"/>'
                         f'<text x="{lx:.0f}" y="{ly:.0f}" text-anchor="middle" class="{lcls}">{html.escape(verb)}</text>')
    out += edge_svg
    for node in NODES:
        nid, pkg, x, y = node[:4]
        title, his, status, lines, cite, level = lines_of(node)
        colour = PACKAGES[pkg][1]
        dash = ' stroke-dasharray="5 4"' if status == "missing" else ""
        out.append(f'<g id="n-{nid}"><rect x="{x}" y="{y}" width="{W}" height="{H}" rx="8" class="node" '
                   f'stroke="{colour}" stroke-width="1.6"{dash}/>')
        out.append(f'<rect x="{x}" y="{y}" width="5" height="{H}" rx="2" fill="{colour}"/>')
        out.append(f'<text x="{x + 13}" y="{y + 20}" class="ntitle">{html.escape(title)}</text>')
        st = STATUS[status]
        sw = 6.6 * len(st) + 14
        out.append(f'<rect x="{x + 13}" y="{y + 28}" width="{sw:.0f}" height="15" rx="7" class="st st-{status}"/>'
                   f'<text x="{x + 13 + sw / 2:.0f}" y="{y + 39}" text-anchor="middle" class="sttext st-{status}-t">{st}</text>')
        if his:
            out.append(f'<text x="{x + 20 + sw:.0f}" y="{y + 39}" class="his">{html.escape(his)}</text>')
        for i, line in enumerate(lines):
            out.append(f'<text x="{x + 13}" y="{y + 62 + i * 15}" class="nbody">{html.escape(line)}</text>')
        # WHY an ellipsis, never a silent clip: the full file:line is the tooltip and the status table's code column
        shown = cite if len(cite) <= 36 else cite[:35] + "…"
        out.append(f'<text x="{x + 13}" y="{y + H - 9}" class="cite"><title>{html.escape(cite)}</title>'
                   f'{html.escape(shown)}</text>')
        if level:
            out.append(f'<rect x="{x + W - 40}" y="{y + 7}" width="32" height="20" rx="10" class="dbadge"/>'
                       f'<text x="{x + W - 24}" y="{y + 21}" text-anchor="middle" class="dtext">{level}</text>')
        out.append("</g>")
    out += label_svg
    out.append("</svg>")
    return "\n".join(out)


# ------------------------------------------------------------------------------------------------- html

SHARPEN = [
    ("<b>There is no <code>RobotDriver</code> layer.</b> Your chain RobotModel → MoteusDriver → RobotDriver → "
     "RobotComponent reads as four boxes, but in code \"RobotDriver\" is the <i>contract</i> (SERVO, a Protocol) that "
     "<code>MoteusServoPart</code> satisfies. Draw it as a socket the driver plugs into, not a box it passes through. "
     "Real chain: <b>model → MoteusServoPart ⊨ SERVO → ServoComponent</b>."),
    ("<b>The part stops at <code>part.component(backend=real|twin)</code> (your call today).</b> The hardware "
     "interface is per deployment: <code>like_keras.part.hardware(rd, parts)</code> already says it is \"the hardware "
     "interface of rd as a System of part components\", and robot_msgs' docstring quotes you on 11-28: \"a "
     "HardwareInterface to a Particular Deployment\". So the shared MuJoCo world, CAN bus, clock and recorder hang off "
     "the deployment, never off a part."),
    ("<b><code>part.component()</code> can't be a method on <code>RobotPart</code>.</b> robotparts is pure data, and "
     "the rule is that the arrows only point up (driver_moteus never imports robotparts; robot_models duck-types it). A method "
     "would make robotparts import every driver. Put it in robot_drivers as a <b>registry</b>: each driver package "
     "declares the part ids and types it drives. The same registry is what RobotDx D4 needs (DeviceAddress → part → "
     "driver → component). One lookup serves both."),
    ("<b>A catalog part isn't what gets a component. An assembly is.</b> The moteus r4.11 can't build a twin by itself: "
     "the twin needs <code>compose_servo(motor, gearbox, drive)</code>. So the thing with a driver is the servo "
     "assembly (three RobotParts), and its driver is chosen by its drive."),
    ("<b>Type data and this-copy data are different.</b> RobotPart is the model number: datasheet, bench measurements. "
     "CAN id, adapter serial, PID gains (a TuneGains result), homed offsets and the calibrated parameters "
     "(<code>RobotTwin.calibrate()</code>) belong to one copy, so they live in the deployment folder "
     "(<code>RobotConfig</code> / <code>HardwareFolder</code> today). \"The part knows its measurements\" holds for "
     "the type only."),
    ("<b>Three things exist twice. Each should be one:</b> (1) the outside contract: robot_models' <code>Servo</code> and "
     "robot_components' <code>ServoDriver</code>. robot_components should import it from robot_drivers. (2) the component: "
     "like_keras' generated <code>part_component</code> and <code>ServoComponent</code>. (3) the hardware interface: "
     "robot_msgs' joint table over sim2real backends, and the like_keras PartTree. The joint table should become a "
     "joint-named <i>view</i> of the PartTree."),
    ("<b>The sim2real rack backends are the main leak.</b> <code>RackBoardBackend</code> / <code>RackTwinBackend</code> "
     "reach CAN 11 without driver_moteus, so they skip the D1/D2 rulers. While they exist, a green ladder doesn't "
     "cover the path the rig actually runs. Retiring them into \"PartTree on backend X\" is what makes the ladder mean "
     "something."),
]

OPEN = [
    ("Which hardware interface survives at the deployment level?",
     "The like_keras PartTree is the object. robot_msgs' <code>HardwareInterface</code> stays as its joint-named view, so "
     "scripts keep <code>hw.read()/hw.write()</code>. Default if you don't pick: this."),
    ("Is the unit that gets a component an assembly (servo = motor + gearbox + drive) or a single catalog part?",
     "Assembly, with its driver chosen by its drive part. Default: assembly."),
    ("Where does the part → driver binding live?",
     "A registry in robot_drivers that each driver package fills (decentralized self-description), not RobotPart. Default: that."),
]


def status_rows() -> str:
    rows = []
    for node in NODES:
        nid, pkg = node[:2]
        title, his, status, lines, cite, level = lines_of(node)
        colour = PACKAGES[pkg][1]
        rows.append(f'<tr><td><span class="dot" style="background:{colour}"></span>{html.escape(PACKAGES[pkg][0].split(" (")[0])}</td>'
                    f'<td><b>{html.escape(title)}</b>{"<br><span class=his2>" + html.escape(his) + "</span>" if his else ""}</td>'
                    f'<td><span class="pill st-{status}">{STATUS[status]}</span></td>'
                    f'<td>{html.escape(" ".join(lines))}</td><td><code>{html.escape(cite)}</code></td>'
                    f'<td>{level}</td></tr>')
    return "\n".join(rows)


def ladder_rows() -> str:
    return "\n".join(f"<tr><td><b>{k}</b></td><td>{html.escape(t)}</td><td>{html.escape(w)}</td><td>{html.escape(where)}</td>"
                     f"<td>{html.escape(o)}</td><td>{html.escape(r)}</td></tr>" for k, t, w, where, o, r in LADDER)


CSS = """
:root{--bg:#fbfaf7;--fg:#1d2430;--muted:#5b6575;--card:#ffffff;--line:#8a93a3;--rule:#e3e0d8;
--ok:#2f8f57;--ok-bg:#dff2e6;--part:#a46a00;--part-bg:#fbeccb;--miss:#5b6575;--miss-bg:#e7e9ee;--con:#1f7f7f;--con-bg:#d8f0ef;--bad:#c23b3b}
@media (prefers-color-scheme: dark){:root:not([data-theme="light"]){--bg:#14171c;--fg:#e6e9ef;--muted:#9aa4b2;--card:#1d222a;
--line:#7d8796;--rule:#2c323c;--ok:#6fd39a;--ok-bg:#183626;--part:#f0bd5a;--part-bg:#3b2e12;--miss:#b4bcc8;--miss-bg:#2b313a;--con:#6fd1cf;--con-bg:#123433;--bad:#ff7b7b}}
:root[data-theme="dark"]{--bg:#14171c;--fg:#e6e9ef;--muted:#9aa4b2;--card:#1d222a;--line:#7d8796;--rule:#2c323c;--ok:#6fd39a;--ok-bg:#183626;
--part:#f0bd5a;--part-bg:#3b2e12;--miss:#b4bcc8;--miss-bg:#2b313a;--con:#6fd1cf;--con-bg:#123433;--bad:#ff7b7b}
body{background:var(--bg);color:var(--fg);font:15px/1.55 Inter,system-ui,sans-serif;margin:0;padding:24px 16px}
main{max-width:1180px;margin:0 auto} h1{font-size:26px;margin:0 0 6px} h2{font-size:19px;margin:34px 0 10px;border-bottom:1px solid var(--rule);padding-bottom:4px}
.verdict{font-size:16px;background:var(--card);border:1px solid var(--rule);border-radius:10px;padding:14px 16px}
.fig{background:var(--card);border:1px solid var(--rule);border-radius:10px;padding:8px;overflow-x:auto}
.fig svg{width:100%;min-width:900px;height:auto;display:block}
.node{fill:var(--card)} .ntitle{font-size:13.5px;font-weight:650;fill:var(--fg)} .nbody{font-size:11.5px;fill:var(--fg)}
.cite{font-size:10px;fill:var(--muted);font-family:ui-monospace,Menlo,monospace} .his{font-size:10.5px;font-style:italic;fill:var(--muted)}
.glabel{font-size:12.5px;font-weight:700;letter-spacing:.02em}
.edge{fill:none;stroke:var(--line);stroke-width:1.3} .edge.proposed{stroke-dasharray:6 4} .edge.problem{stroke:var(--bad);stroke-width:1.8}
.ah{fill:var(--line)} .ahp{fill:var(--bad)} .lbg{fill:var(--bg);opacity:.92} .elabel{font-size:10.5px;fill:var(--muted)} .elabel.problem{fill:var(--bad);font-weight:600}
.st{stroke:none} .sttext{font-size:9px;font-weight:700;letter-spacing:.04em}
.st-built{fill:var(--ok-bg)} .st-built-t{fill:var(--ok)} .st-partial{fill:var(--part-bg)} .st-partial-t{fill:var(--part)}
.st-leak{fill:var(--bad)} .st-leak-t{fill:var(--bg)} .st-missing{fill:var(--miss-bg)} .st-missing-t{fill:var(--miss)} .st-concept{fill:var(--con-bg)} .st-concept-t{fill:var(--con)}
.dbadge{fill:var(--fg)} .dtext{fill:var(--bg);font-size:11px;font-weight:700}
table{border-collapse:collapse;width:100%;font-size:13px} th,td{border-bottom:1px solid var(--rule);padding:6px 8px;text-align:left;vertical-align:top}
th{color:var(--muted);font-weight:600} code{font-size:12px} .tbl{overflow-x:auto}
.pill{display:inline-block;padding:1px 8px;border-radius:9px;font-size:11px;font-weight:700}
.pill.st-built{background:var(--ok-bg);color:var(--ok)} .pill.st-partial{background:var(--part-bg);color:var(--part)}

.pill.st-leak{background:var(--bad);color:var(--bg)} .pill.st-missing{background:var(--miss-bg);color:var(--miss)} .pill.st-concept{background:var(--con-bg);color:var(--con)}
.dot{display:inline-block;width:9px;height:9px;border-radius:5px;margin-right:6px} .his2{color:var(--muted);font-style:italic;font-size:12px}
ol li,ul li{margin:6px 0} .legend{font-size:13px;color:var(--muted);margin:8px 2px}
"""


def report() -> str:
    sharpen = "\n".join(f"<li>{s}</li>" for s in SHARPEN)
    opens = "\n".join(f"<li><b>{q}</b><br>{r}</li>" for q, r in OPEN)
    return f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot Part Stack</title><style>{CSS}</style></head><body><main>
<h1>Robot part stack: RobotPart → model → driver → component → deployment</h1>
<p class="legend">2026-12-10 · read from the main checkouts of robotparts, robot_models, driver_moteus, robot_components,
like_keras, robot_msgs, sim2real and io-diagnostics; robot_drivers as it is being built · canvas twin:
<code>Projects/BAM Robotics/Notes/Robot Part Stack — System Diagram (2026-12-10).canvas</code></p>
<div class="verdict"><b>Most of the chain is built and runs today in sim</b> (datasheet → model → MoteusServoPart on its
firmware twin → component, per robotparts <code>docs/explanation/part-to-component.md</code>). The missing pieces are the
<b>part → driver registry</b> (the home of <code>part.component(backend=)</code> and of RobotDx's plug-in launch), and
<b>one</b> deployment-level hardware interface in place of today's two. The hardware interface sits above the components,
because it owns the shared world, bus, clock and recorder.</div>

<h2>The diagram</h2>
<p class="legend">Data flows <b>up</b>. Boxes are coloured by package. Black badges are where each D-level is judged.
Dashed arrow = proposed, red = a problem today, dashed box = not built. <i>Italic</i> = your name where it differs from the code.</p>
<div class="fig">{svg()}</div>

<h2>What I'd change in your frame</h2>
<ol>{sharpen}</ol>

<h2>Where each D-level sits</h2>
<div class="tbl"><table><tr><th>level</th><th>what</th><th>passes when</th><th>on the stack</th><th>oracle</th><th>ruler today</th></tr>
{ladder_rows()}</table></div>

<h2>Every box: built / partial / not built</h2>
<div class="tbl"><table><tr><th>package</th><th>box</th><th>status</th><th>what it is</th><th>code</th><th>D</th></tr>
{status_rows()}</table></div>

<h2>Your call</h2>
<ul>{opens}</ul>
<p class="legend">Already decided today, drawn as such: no <code>part.to_hardware_interface()</code>, the part stops at
<code>part.component(backend=)</code>; robot_drivers owns the outside contracts, rulers, generic driver and component
wrapper; every driver has a firmware twin on the standard robot_models model; ladder D0 → D4.</p>
<p class="legend">Built by <code>/home/bam/robot_models/tools/build_robot_part_stack_report.py</code> (one spec → this page and the canvas).</p>
</main></body></html>"""


def main() -> None:
    REPORT.parent.mkdir(parents=True, exist_ok=True)
    REPORT.write_text(report(), encoding="utf-8")
    CANVAS.write_text(json.dumps(canvas(), indent=2, ensure_ascii=False), encoding="utf-8")
    ids = [n["id"] for n in canvas()["nodes"]] + [e["id"] for e in canvas()["edges"]]
    assert len(ids) == len(set(ids)), "duplicate canvas ids"
    print(REPORT, CANVAS, sep="\n")


if __name__ == "__main__":
    main()
