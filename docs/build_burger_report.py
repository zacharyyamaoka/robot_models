"""Build the 2026-12-10 "burger" architecture report: robot_models contract -> driver -> real | firmware twin -> model.

    cd ~/bam_ws/src/core/robot_models && python3 docs/build_burger_report.py

Writes reports/media/robot-models-burger-2026-12-10.html (self-contained: figures inlined from the drivers' own galleries).
"""

from __future__ import annotations

import base64
import html
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "reports" / "media" / "robot-models-burger-2026-12-10.html"  # WHY media/: inlined figures, >256 KB
HOME = Path.home()

FIGURES = [
    ("driver_moteus: two firmware twins on ONE MuJoCo arm, wrapped as like_keras components in one PartTree. The elbow's "
     "board is stopped (0 N·m) and still swings: the shoulder's torque reaches it through the shared world.",
     HOME / "driver_moteus/docs/gallery/images/mkd_glr_plot_04_like_keras_arm_001.png"),
    ("driver_moteus: the firmware twin's own position loop over robot_models' rigid joint, through like_keras.",
     HOME / "driver_moteus/docs/gallery/images/mkd_glr_plot_03_like_keras_component_001.png"),
    ("driver_realsense: exposure 25 → 10 ms through the like_keras component's configure port. Colour drops, depth "
     "stays at 500 mm: the camera's own software changes the data, and the twin keeps that.",
     HOME / "driver_realsense/docs/gallery/images/mkd_glr_plot_02_like_keras_component_001.png"),
    ("driver_realsense: the twin's colour and depth of the sort cell (MuJoCo scene from robot_models).",
     HOME / "driver_realsense/docs/gallery/images/mkd_glr_plot_01_twin_quickstart_001.png"),
    ("driver_obsbot: the twin refuses and snaps like the camera: pan clamps at ±130°, tilt steps by 2°.",
     HOME / "driver_obsbot/docs/gallery/images/mkd_glr_plot_01_basics_001.png"),
    ("driver_obsbot: the OBSBOT part as a like_keras component (read + configure through its ports).",
     HOME / "driver_obsbot/docs/gallery/images/mkd_glr_plot_02_like_keras_component_001.png"),
]

BURGER = """
<svg viewBox="0 0 760 560" role="img" aria-label="The burger: outside contract, driver, real or firmware twin, inner
contract, physics model">
  <style>
    .box{fill:var(--card);stroke:var(--line);stroke-width:1.5}
    .bun{fill:var(--bun);stroke:var(--line);stroke-width:1.5}
    .meat{fill:var(--meat);stroke:var(--line);stroke-width:1.5}
    .t{font:600 15px system-ui;fill:var(--ink)} .s{font:13px system-ui;fill:var(--muted)}
    .a{stroke:var(--ink);stroke-width:1.5;marker-end:url(#arrow)}
  </style>
  <defs><marker id="arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto">
    <path d="M0,0 L10,5 L0,10 z" fill="var(--ink)"/></marker></defs>
  <rect class="box" x="230" y="10" width="300" height="44" rx="8"/>
  <text class="t" x="380" y="37" text-anchor="middle">your code · like_keras · RobotDx</text>
  <line class="a" x1="380" y1="54" x2="380" y2="80"/>
  <rect class="bun" x="40" y="82" width="680" height="70" rx="30"/>
  <text class="t" x="380" y="110" text-anchor="middle">robot_models OUTSIDE contract (PEP 0005)</text>
  <text class="s" x="380" y="132" text-anchor="middle">SERVO: ServoCommand → ServoState · CAMERA_RGBD: CameraSettings → RgbdFrame</text>
  <line class="a" x1="380" y1="152" x2="380" y2="176"/>
  <rect class="meat" x="40" y="178" width="680" height="56" rx="10"/>
  <text class="t" x="380" y="203" text-anchor="middle">driver package: one API (driver_moteus · driver_realsense · driver_obsbot)</text>
  <text class="s" x="380" y="223" text-anchor="middle">robot_msgs ↔ vendor types; part.py answers the outside contract</text>
  <line class="a" x1="230" y1="234" x2="200" y2="262"/><line class="a" x1="530" y1="234" x2="560" y2="262"/>
  <rect class="box" x="40" y="264" width="320" height="64" rx="8"/>
  <text class="t" x="200" y="290" text-anchor="middle">real device</text>
  <text class="s" x="200" y="310" text-anchor="middle">moteus SDK · pyrealsense2 · V4L2</text>
  <rect class="box" x="400" y="264" width="320" height="64" rx="8"/>
  <text class="t" x="560" y="290" text-anchor="middle">firmware twin (copies software)</text>
  <text class="s" x="560" y="310" text-anchor="middle">conf table · position loop · AE · ISP · faults</text>
  <text class="s" x="200" y="352" text-anchor="middle">its physics is the actual world</text>
  <line class="a" x1="560" y1="328" x2="560" y2="372"/>
  <rect class="bun" x="380" y="374" width="360" height="70" rx="30"/>
  <text class="t" x="560" y="402" text-anchor="middle">robot_models INNER contract (PEP 0011)</text>
  <text class="s" x="560" y="424" text-anchor="middle">JOINT_MODEL: JointCommand(effort) → JointState</text>
  <text class="s" x="560" y="440" text-anchor="middle">CAMERA_MODEL: CameraCommand → RgbdFrame</text>
  <line class="a" x1="560" y1="444" x2="560" y2="468"/>
  <rect class="box" x="380" y="470" width="360" height="74" rx="8"/>
  <text class="t" x="560" y="495" text-anchor="middle">robot_models model (approximates physics)</text>
  <text class="s" x="560" y="515" text-anchor="middle">RigidJointModel · servo rungs · one MuJoCo world per arm</text>
  <text class="s" x="560" y="533" text-anchor="middle">PinholeCameraModel + IdealScene | MujocoScene</text>
</svg>
"""


def image(path: Path) -> str:
    data = base64.b64encode(path.read_bytes()).decode()
    return f'<img src="data:image/png;base64,{data}" alt="{html.escape(path.name)}">'


def table(header: list[str], rows: list[list[str]]) -> str:
    head = "".join(f"<th>{cell}</th>" for cell in header)
    body = "".join("<tr>" + "".join(f"<td>{cell}</td>" for cell in row) + "</tr>" for row in rows)
    return f"<table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table>"


LANDED = table(
    ["repo", "where", "what", "tests"],
    [
        ["robot_models 0.8.1", "main @ 22750a1 (CI green)",
         "Plant → Model; steppable servo rungs; one MuJoCo world per arm; PinholeCameraModel + Scene; DriverSpec + "
         "DriverRulers; inner contracts JOINT_MODEL / CAMERA_MODEL; headless-safe OpenGL", "1406 passed, 8 skipped"],
        ["robot_msgs 0.32.0", "main @ 55da777", "sensor.CameraCommand (settings + pose)", "suite green on our change"],
        ["driver_moteus", "main @ 873f8a8+ (CI green)",
         "FirmwareTwin(model=); rung + shared-world tests; two parts on one arm through like_keras; inner JOINT_MODEL; "
         "shared rulers", "786 passed, 36 skipped"],
        ["driver_realsense", "main @ 5fbc476 (CI green)",
         "model= + scene=; RealSenseCameraPart (CAMERA_RGBD); private bam_ws dependency dropped; ISP ~2× cheaper, "
         "byte-identical; inner CAMERA_MODEL", "473 passed, 51 skipped"],
        ["driver_obsbot", "main @ 8e96c8d (CI green)",
         "model= + scene=; picture follows the gimbal; gimbal through JOINT_MODEL, optics through CAMERA_MODEL",
         "302 passed, 45 skipped"],
        ["package_template", "main @ ce236f3 (public)",
         "the driver kind: servo | camera_rgbd, firmware twin + model plug, robot_models rulers, D0-D4 ladder, gallery "
         "figure, strict docs test", "9 passed"],
    ],
)

SEAM_COST = table(
    ["model", "float step (µs/tick)", "part.step fast path", "command + read (messages)"],
    [["rigid joint", "0.56", "0.68", "8.98"], ["servo rung M2", "1.02", "1.05", "9.38"],
     ["MuJoCo hinge", "4.58", "4.78", "14.04"], ["camera 640×480", "1415", "—", "2594"]],
)

SECTIONS = f"""
<h1>The burger is built: contract → driver → real | firmware twin → contract → model</h1>
<p class="verdict"><b>Your architecture runs end to end in all three drivers, both seams are robot_msgs contracts, and
everything is on <code>main</code>, pushed, CI green.</b> The qualification: driver_realsense's 30 fps wall-clock
tests pass at normal load and fail when the machine is at load 60+ (it was 50–160 most of today).</p>

<h2>The picture</h2>
<div class="fig">{BURGER}</div>
<p>Rule (PEP 0008): <i>a twin copies software, a model approximates physics.</i> The real device has no bottom bun: its
physics is the actual world. Your 16:00 ask, the inner seam as "standard robot_msgs and like another control", is
PEP 0011: the twin speaks <code>JointCommand(effort)</code> / <code>JointState</code> and
<code>CameraCommand</code> / <code>RgbdFrame</code> to the model, so swapping rigid ↔ servo rung ↔ MuJoCo joint is
one argument.</p>

<h2>What landed</h2>
{LANDED}

<h2>Proof, from the real runs</h2>
<div class="grid">{''.join(f'<figure>{image(path)}<figcaption>{html.escape(caption)}</figcaption></figure>'
                          for caption, path in FIGURES if path.exists())}</div>

<h2>Later the same day</h2>
<ul>
<li><b>Generic driver</b> (PEP 0012, robot_models <code>9a84575</code>): <code>GenericServo</code> /
<code>GenericCamera</code> are an ideal firmware (PD + feedforward, max_effort / max_velocity / watchdog, trip reported
as data) between the outside contract and any model. <code>IdealServo</code> / <code>IdealCamera</code> are now it over
M0, numbers unchanged. A vendor driver is this driver with the vendor's firmware copied in.</li>
<li><b>Your contract pick, built</b> (PEP 0013 step 2): the inner seam is a plain callable, stepped or free-running.
robot_msgs <code>c55e861</code> (0.34.0) adds <code>JointPhysics</code> and deprecates <code>CameraCommand</code>;
robot_models <code>241e248</code> (0.9.0) derives JOINT_MODEL / CAMERA_MODEL from the signatures, ships
<code>SteppedCamera</code>, and the generic driver takes any callable through one adapter; all three twins push through
the signatures and driver_obsbot's <code>GimbalJoints</code> is gone (pan, tilt = two plain joint models + a kinematics
function). Gaps the verifiers found were closed with red-first tests (moteus <code>a1c640e</code> / <code>f9b777c</code>,
obsbot <code>36157f3</code>, realsense <code>f54a7c6</code> / <code>cf15727</code>).</li>
<li><b>Messages got cheaper</b> (robot_msgs <code>a4bc6c3</code>, 0.33.0): single-joint <code>JointState</code> 6.9 →
2.1 µs (3.3×), Servo* ~2×, identical behaviour proven by a 305-case fixture recorded from 0.32.0. The cost was the
read-only-array bookkeeping, not the message.</li>
<li><b>Milestone 2 asks</b> (driver_moteus <code>b420c3c</code>): a limp command is the board's stop on the twin too;
moteus limit codes 96–105 no longer read as faults (and no longer stop the real part); true faults still do.</li>
<li><b>Cheaper camera render, byte-identical</b> (robot_models <code>b3d28c4</code> 0.9.1 / <code>0dc1732</code> 0.9.2,
driver_realsense <code>7019f4e</code>): independently checked — 0 of 1200 arrays differ old vs new over 6 scene setups ×
10 settings with a spinning carousel exercising the cached static ray cast; parity/contract/twin tests unedited. The
calibrated-mount ray cast costs ~3× less CPU (≈100 → 34 ms/frame); the GPU-path tests gain only 5–10 % because in the
device-free sandbox they run Mesa's software renderer. The 30 fps wall-clock tests pass at ambient load 40–54 but fail
at ~60 on old and new code alike: at that oversubscription no per-frame trick fits 33 ms, so making the noise
non-identical (the other option) would not fix it and was not done.</li>
</ul>

<h2>Inner seam cost (decided with numbers)</h2>
<p>Building messages costs ~8.5 µs per joint tick: 1% of a core at 1 kHz, but half the budget for six joints at 10 kHz.
So the inner part <i>is</i> the contract and also a float fast path on the same clock (<code>part.step</code>, same
result). Cameras use the messages directly (~4% of a 30 fps frame). Load average ~25 during the run.</p>
{SEAM_COST}

<h2>Decided for you (each one revert away)</h2>
<ul>
<li>The frozen driver-kind test now requires <code>model.py</code>, not <code>plant.py</code> — package_template
<code>d49479d</code>.</li>
<li>MuJoCo camera renders through OpenGL when it can (depth ~1e-7 m instead of exact) — set
<code>backend="raycast"</code> in <code>MujocoScene</code> to undo.</li>
<li>Inner seam = contract + float fast path in one object (PEP 0011), rather than messages-only.</li>
<li>realsense streams a scaled readout for a same-aspect calibration instead of refusing — revert its
<code>optics()</code> change.</li>
<li>realsense draws ISP noise on a helper thread (capture thread ~8 ms) — <code>git revert 70856c0</code> in
driver_realsense.</li>
<li>robot_models CI installs robot_msgs from its public git main, because PyPI only has robot-msgs 0.3.2; the test job
had been red since <code>b770899</code>.</li>
<li>The three driver docs sites briefly lived on Cloudflare behind Access; at your ask the Robot Drivers session made
the repos public on GitHub Pages, and I deleted the three Workers and their secrets.</li>
</ul>

<h2>Bugs found on the way (fixed, with a test each)</h2>
<ul>
<li>MuJoCo ≥3.17 refused every hinge joint (enum membership) — robot_models 0.7.0.</li>
<li>A MuJoCo camera look was one physics step stale — 0.7.0.</li>
<li><code>IdealCamera</code> rendered 250× too dark after the refactor (tests compared the model with itself) — 0.6.0.</li>
<li><code>MujocoScene(auto)</code> aborted the whole process on a headless box (GLFW, no DISPLAY) — 0.8.1, caught by CI.</li>
<li>fdcanusb data-bitrate key is <code>can.fd_bitrate</code> (pendulum session, on the real adapter).</li>
</ul>

<h2>Left</h2>
<ul>
<li>driver_realsense: the 30 fps wall-clock tests fail at load 60+ — the ISP's byte-identical noise draws are ~10 ms of
the frame. Next lever: robot_models' float64 exposure response, or relaxing byte-identity for noise (your call on
the ruler).</li>
<li>Shaded MuJoCo colour (the scene returns unlit albedo) and robot description → MJCF: not started.</li>
<li>A multi-joint <code>JointCommand</code> across the inner seam (one part per joint today).</li>
<li>Nothing has run on real hardware from this lane; the pendulum session ran the real CAN 11 servo and fdcanusb through
the like_keras component.</li>
</ul>

<h2>Needs you</h2>
<ul><li>Publishing robot-msgs / robot-models-lib to PyPI is a release (a tag push), so I left it: until then everything
resolves from git, which works.</li></ul>
"""

PAGE = f"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Robot models burger</title>
<style>
:root{{--bg:#fbfaf7;--ink:#1d1d1f;--muted:#5b5b60;--line:#8a8a90;--card:#ffffff;--bun:#f3e1b6;--meat:#e9b9a6;
--accent:#2457c5}}
@media (prefers-color-scheme:dark){{:root{{--bg:#151517;--ink:#ececef;--muted:#a3a3aa;--line:#77777e;--card:#222226;
--bun:#5b4a22;--meat:#5c3226;--accent:#8fb1ff}}}}
body{{background:var(--bg);color:var(--ink);font:16px/1.55 system-ui;max-width:1080px;margin:0 auto;padding:24px 16px}}
h1{{font-size:26px}} h2{{margin-top:36px;font-size:20px}} code{{font-size:14px}}
.verdict{{border-left:4px solid var(--accent);padding:8px 14px;background:var(--card)}}
.fig svg{{width:100%;max-width:760px;display:block;margin:auto}}
table{{border-collapse:collapse;width:100%;font-size:14px}} th,td{{border-bottom:1px solid var(--line);padding:6px 8px;
text-align:left;vertical-align:top}}
.grid{{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:18px}}
figure{{margin:0;background:var(--card);padding:10px;border-radius:8px}} figure img{{width:100%;background:#fff}}
figcaption{{font-size:13px;color:var(--muted);margin-top:6px}}
</style></head><body>{SECTIONS}</body></html>"""

if __name__ == "__main__":
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(PAGE, encoding="utf-8")
    print(OUT, f"{OUT.stat().st_size / 1e6:.2f} MB")
