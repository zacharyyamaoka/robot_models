# robot_models

robot_models standardises each type of robot part: what it looks like from the outside (its contract) and how it
behaves physically (its models), so any driver — the stock generic one, a vendor's, real or simulated — plugs in
between, and every part of a type looks the same.

**Docs:** https://zacharyyamaoka.github.io/robot_models/ — [Tutorial](https://zacharyyamaoka.github.io/robot_models/tutorial/) · [How-to](https://zacharyyamaoka.github.io/robot_models/how-to/) · [Reference](https://zacharyyamaoka.github.io/robot_models/reference/) (every type's parameters, models and outside) · [Explanation](https://zacharyyamaoka.github.io/robot_models/explanation/).

## Where it sits: the burger

robot_models makes the buns (the outside contract on top, the inner contract and the models underneath) and ships one
filling, the generic driver. Your code only ever sees the top contract and a model only ever sees the bottom one, so any
driver plugs in between ([system](docs/explanation/system.md)):

```mermaid
flowchart TB
  code["1 · your code<br/>like_keras · RobotDx"]
  outside["2 · OUTSIDE contract, one per type (robot_models, PEP 0005)<br/>SERVO: ServoCommand in, ServoState out<br/>CAMERA_RGBD: CameraSettings in, RgbdFrame out"]
  generic["3 · the stock GENERIC driver (robot_models, PEP 0012)<br/>GenericServo · GenericCamera<br/>a textbook firmware, no vendor"]
  vendor["3 · a vendor driver<br/>driver_moteus · driver_realsense · driver_obsbot<br/>the generic driver with the vendor's firmware copied in"]
  real["4 · the real device<br/>its physics is the actual world"]
  twin["4 · its firmware twin<br/>a copy of the device's software"]
  inner["5 · INNER contract (robot_models, PEP 0011)<br/>JOINT_MODEL: JointCommand (effort) in, JointState out<br/>CAMERA_MODEL: CameraSettings + Pose in, RgbdFrame out"]
  model["6 · a robot_models model<br/>RigidJointModel · servo models · a MuJoCo world<br/>PinholeCameraModel + IdealScene or MujocoScene"]
  code --> outside
  outside --> generic
  outside --> vendor
  vendor -->|"real"| real
  vendor -->|"simulated"| twin
  generic --> inner
  twin --> inner
  inner --> model
  classDef here fill:#e8f1fb,stroke:#2f6aa3,color:#10243a,stroke-width:2px
  classDef driver fill:#fff4e0,stroke:#b7791f,color:#3a2a10
  classDef world fill:#f2f2f2,stroke:#8a8a8a,color:#222222
  class outside,inner,model,generic here
  class vendor,twin driver
  class code,real world
```

- **The outside contract** (PEP 0005): per part type, the message a caller reads, the command it sends, its settings,
  status, diagnostics and utilities. Every servo looks like `SERVO`, whoever made it.
- **A driver** answers that contract. The **generic driver** (`robot_drivers.generic`: `GenericServo`,
  `GenericCamera`) ships here: a textbook firmware (a PD loop, a settings table, a watchdog; an exposure table and a
  developer for cameras), so a part runs without any manufacturer's driver. A **vendor driver** (driver_moteus,
  driver_realsense, driver_obsbot) is that same driver with the vendor's firmware copied in, talking to the real device
  or to its **firmware twin**.
- **The inner contract** (PEP 0011): what a firmware pushes on. A joint takes effort and returns its state; a camera
  takes an exposure and a pose and returns a frame. Swapping the physics under a driver is one argument.
- **A model** approximates the physics; a twin copies software. "A twin copies software, a model approximates physics"
  ([PEP 0008](docs/peps/0008-a-twin-copies-software-a-model-approximates-physics.md)).

The generic driver over a model, with no vendor anywhere:

```python
import numpy as np
from robot_msgs.control import ServoCommand

from robot_drivers.generic import GenericServo
from robot_models.interfaces.joint_model import joint_model_part
from robot_models.joint_model import RigidJointModel

physics = RigidJointModel(inertia_kg_m2=0.01)
model = joint_model_part(physics, name="hinge", period_s=0.001)   # the inner contract, JOINT_MODEL
servo = GenericServo("hinge", model=model)                          # the outside contract, SERVO

go_to = ServoCommand(name=("hinge",), position=np.array([0.5]))
for _ in range(1000):                                               # one command per 1 ms board period
    servo.command(go_to)

print(round(float(servo.read().position[0]), 3))                    # 0.5
```

## Where it sits among the packages

```
robot_msgs ← robot_models ← robot_parts ← robot_descriptions,   with sim2real on top
```

- [robot_msgs](https://github.com/zacharyyamaoka/robot_msgs): the message types both contracts are made of.
- [sim2real](https://github.com/zacharyyamaoka/sim2real): the outer API (twins, calibration) over the stack.
- robot_parts (robotparts, private): the part catalogue, whose parts point at these types and models.
- Type data only: parameter names, SI units, definitions, equations. Never a value measured on one unit.

## Usage

```python
from robot_models.ladder import ladders, needs

servo = ladders()["integrated_servo"]
servo.parameters("M3.stribeck")     # what the model needs, inherited names included:
# ('output_inertia', 'gear_ratio', 'coulomb_friction', 'viscous_friction', 'breakaway_torque', 'stribeck_velocity')
servo.holds("M3.stribeck")          # ... plus what it reads when a source states it
servo.fallback("M3.lugre")          # the chain it falls back down:
# ('M3.lugre', 'M3.stribeck', 'M2.coulomb_viscous', 'M1.datasheet', 'M0.ideal')
servo.canonical("frictionloss_nm")  # 'coulomb_friction': any other name resolves to the type's own
servo.unpack("thermal_r_c")         # ('thermal_resistance', 'thermal_time_constant'): a packed array
servo.rung("M3.stribeck").equation  # 'tau_r = (coulomb_friction + (breakaway_torque − coulomb_friction)·exp(...)'
needs(ladders(), "integrated_servo", "M4.drivetrain")  # {type: names}, the composed driver's included
```

- A model key is `M{rung}.{name}`. The rung (level) says how much physics it carries: M0 ideal, M1 datasheet,
  M2 Coulomb + viscous, M3 state-dependent friction, M4 drivetrain, M5 electrics and heat, M6 grey-box residual,
  M7 learned net. Several models can share a rung: they are variants (e.g. `M2.ceiling_heat` and `M2.wear`;
  `M5.dcmotor`, `M5.envelope`, `M5.wear`); a variant named `wear` grows a parameter with use.
- Each ladder is a tree of explicit bases; a model needs everything its base needs. (In code a model is a `Rung`:
  `servo.rung("M3.stribeck")`.)
- Every other name for a quantity is an `Alias` (with a note when it is not the same quantity one for one) or a
  `Packed` array; what a deployment sets (gains, caps) is `DeploymentOnly`, never on a model.
- Spec: [PEP 0004](docs/peps/0004-model-ladders-by-type.md).

## The 13 types (88 models)

| type | folder (`src/robot_models/…`) | models | what it is |
|---|---|---:|---|
| `integrated_servo` | `actuators/servo/` | 14 | A joint in one housing: motor, drive, reducer or none, encoder |
| `bldc_motor` | `actuators/servo/bldc/` | 9 | A brushless motor alone, at its shaft |
| `gearbox` | `actuators/servo/gearbox/` | 8 | A gear stage between a motor and its load |
| `foc_controller` | `actuators/servo/foc_controller/` | 6 | A field-oriented-control motor drive board |
| `encoder` | `sensors/encoder/` | 4 | An angle sensor on a shaft |
| `camera` | `sensors/camera/` | 6 | A frame camera's colour image: projection, distortion, exposure |
| `depth_camera` | `sensors/rgbd/` | 5 | A stereo depth camera: depth on top of a colour stream |
| `hyperspectral_camera` | `sensors/hyperspectral_camera/` | 5 | A line-scan spectral camera over a belt |
| `rigid_body_chain` | `arms/rigid_body_chain/` | 10 | A chain of rigid links and joints, open or closed: an arm, a wrist, a five-bar |
| `gripper` | `end_effectors/gripper/` | 6 | An end effector that grasps, on a chain's flange |
| `conveyor` | `conveyors/conveyor/` | 7 | A belt driven through a drum |
| `aruco_marker` | `markers/aruco_marker/` | 4 | A printed sheet carrying ArUco markers rigidly |
| `cable` | `electrical/cable/` | 4 | Insulated copper conductors: power, motor phases, CAN FD, USB 2.0, Ethernet; resistance, loop inductance, heating |

Each folder holds one `ladder.py`; `ladders()` finds them by walking the package (no registry). The integrated servo's
eight model folders (`actuators/rungs/<model>/`: `model.json`, a README, and Python + JavaScript code where the model
has its own) are byte-pinned, so a downstream copy can be checked against them.

## Generic parts

A part of every type with values you set, for asking what-if questions before a real part is chosen
([PEP 0006](docs/peps/0006-generic-parts.md)):

```python
from robot_models.generic import fill, generic

servo = generic("integrated_servo", peak_torque=40.0, max_output_speed=3.0)
print(servo)
# GenericPart(integrated_servo: 52 values, set by you: peak_torque=40.0, max_output_speed=3.0)

belt = generic("conveyor", belt_length=3.0, belt_width=0.6, max_belt_speed=0.4)
print(belt.part_id, belt.realness)
# generic/conveyor generic

filled = fill("integrated_servo", "M2.coulomb_viscous", {"gear_ratio": 6.0, "output_inertia": 0.002}, part="some-part")
print(filled.generic[:3], filled.reached)
# ('coulomb_friction', 'viscous_friction', 'peak_torque') M1.datasheet
```

- Every parameter has a default and, where it makes sense, a range, each with its basis: `physical`, `typical` (cited)
  or `chosen`. Never a maker's or a measured value. A value outside its range raises `OutsideRange` unless
  `allow_outside=True`.
- `fill()` tops a real part up from its type's generic part and names every generic value; `reached` is how far down
  the model's fallback chain the real values alone would run.

## Cables

`Cable` runs the cable ladder's models; one constructor per kind (`power_pair`, `motor_phase`, `can_fd_pair`,
`thermistor_pair`, `usb2`, `ethernet_100base_tx`). Every constant is cited beside it in `electrical/cable/gauge.py`
and `signal_limits.py`; conductor heating over a current profile is robot_thermal_performance's `wire_thermal`.

```python
from robot_models.electrical.cable import can_fd_pair, power_pair

feed = power_pair("arm feed", awg=18, length=2.0, insulation_thickness=0.4e-3, insulation_temperature_rating=80.0)
print(round(feed.voltage_drop(10.0, temperature=60.0), 3), "V")   # 0.97 V round the pair at 10 A
print(round(feed.loop_inductance() * 1e6, 2), "µH")              # 1.14 µH: 1 A/µs steps spike 1.14 V
print(feed.ampacity(), "A")                                       # 16.0 A: free air, no bundling derate

bus = can_fd_pair("arm bus", awg=24, length=3.0, insulation_thickness=0.25e-3, insulation_temperature_rating=80.0)
print(bus.max_length(1e6), "m")                                   # 40.0 m at a 1 Mbit/s arbitration rate
```

## Models: the physics under a driver

The bottom of the burger. A driver's firmware (the generic driver's, or a vendor's firmware twin) pushes on a
**model**, an approximation of the physics. Vendor twins live in their driver packages; the generic driver and the
models live here. A joint is torque in, motion out:

```python
from robot_models import IntegratedServo

stribeck = IntegratedServo.m3.stribeck(output_inertia=0.02, gear_ratio=10.0, coulomb_friction=0.1,
                                       viscous_friction=0.03, breakaway_torque=0.25, stribeck_velocity=0.05)
joint = stribeck.joint_model(gravity_nm=0.0)   # a ServoJointModel

joint.step(0.2, 0.001)                         # under breakaway: it sticks
print(joint.velocity_rad_s)                    # 0.0

joint.step(0.5, 0.001)                         # past breakaway: it moves
print(round(joint.velocity_rad_s, 4))          # 0.0125
```

A part resets its joint in place, without copying it:

```python
from robot_models.joint_model import RigidJointModel

joint = RigidJointModel(inertia_kg_m2=0.02, position_rad=0.3)
start = joint.snapshot()                       # a JointSnapshot: position, velocity, internal state

joint.step(0.4, 0.01)
print(round(joint.position_rad, 4))            # 0.302

joint.restore(start)
print(joint.position_rad)                      # 0.3
```

- `robot_models.joint_model`: the `JointModel` protocol (`position_rad`, `velocity_rad_s`, `step(torque_nm, dt_s)`)
  and `RigidJointModel` (`robot_models.joint_plant.RigidJointPlant` is its deprecated old name). Every model here is
  a `ResettableJointModel` (`snapshot()`, `restore(snapshot)`); `snapshot_joint(model)` / `restore_joint(model, s)`
  also take a bare `JointModel` (position and velocity only).
- `robot_models.actuators.servo.joint_models`: every servo model with reference physics steps (M0 to M4.ripple).
- `robot_models.mujoco_world` (the `mujoco` extra, mujoco 3.11 or later): one arm is one `MujocoWorld`;
  `world.joint("elbow")` is a `JointModel`, and the world steps once per tick, after every joint has applied its
  torque. A joint is shared by reference (`copy.deepcopy` returns the same handle) and `restore` moves only its own dof.
- `robot_models.sensors.camera_model`: `PinholeCameraModel.render(scene, settings)` gives ideal pixels and depth;
  `model.scaled_to(width, height)` is the same lens at another readout size. The scene is `IdealScene` (a test card
  fixed in the world: turning the camera moves the picture, the home pose gives the classic ramp) or
  `mujoco_world.MujocoScene(world, camera_name)` (the same world, always current after a step). `MujocoScene` draws
  with OpenGL when it can (`MUJOCO_GL=egl`; 640 x 480 in ~2.6 ms on a GPU) and ray casts otherwise (~11 ms, no GL);
  `backend="raycast"` / `"opengl"` forces one, `scene.last_backend` says which ran.
- `robot_drivers.driver_spec.DriverSpec` + `robot_drivers.driver_rulers.DriverRulers`: a driver
  fills one record and inherits the shared rulers (twin conformance, recorded sessions replay identically, a doctored
  recording fails, a twin that ignores commands fails).
- `robot_drivers.generic`: the stock generic driver. `GenericServo(name, model=...)` answers SERVO over any
  JOINT_MODEL part (`PdLoop` by default, `IdealLoop(inertia)` for the ideal drive; max_effort, max_velocity and a
  watchdog as its settings table); `GenericCamera(name, model=..., kind="rgbd")` answers CAMERA_RGB / CAMERA_RGBD over
  any CAMERA_MODEL part. `IdealServo` / `IdealCamera` are this driver over the M0 models
  ([PEP 0012](docs/peps/0012-every-part-type-has-one-stock-generic-driver.md)).

### The inner seam: twin to model is a contract too

Zach, 2026-12-10: "just like there is the contract between the outside world and the model there is a contract between
the driver and the physics model. That allows us to just switch in and out the model and the driver doesn't care". So a
model sits behind a robot_msgs `Contract`, as a part's outside does ([PEP 0011](docs/peps/0011-the-inner-seam-between-a-firmware-twin-and.md)):

| | outside (`SERVO`, `CAMERA_RGBD`) | inside (`JOINT_MODEL`, `CAMERA_MODEL`) |
|---|---|---|
| joint read / command | `ServoState` / `ServoCommand` | `JointState` / `JointCommand`, mode `"effort"` only |
| joint settings | `ServoSettings` (the board's) | robot_msgs `JointPhysics` (inertia, damping, Coulomb, gravity, armature) |
| camera read / command | `RgbdFrame` / none | `RgbdFrame` (float colour, metric depth) / `CameraSettings` + `Pose` (two ports) |
| camera settings | `CameraSettings` | `CameraInfo` (the optics) |

```python
from robot_msgs.control import JointCommand

from robot_models.interfaces.joint_model import joint_model_part
from robot_models.joint_model import RigidJointModel

part = joint_model_part(RigidJointModel(), name="hinge", period_s=0.001)

for _ in range(100):
    part.command(JointCommand(joint="hinge", mode="effort", feedforward_effort=0.2))

state = part.read()
print(round(state.position[0], 4), round(state.velocity[0], 4), state.effort[0])   # 0.101 2.0 0.2
```

Swap the model, keep the twin: `joint_model_part(joint_model_of("M2.coulomb_viscous", parameters=...))` or
`joint_model_part(world.joint("elbow"))` answer the same command with the same message. Only effort crosses: a position
or velocity loop is firmware, so another mode is refused. In a twin's tick loop the same part is also the float
`JointModel` (`part.step(torque_nm, part.period_s)`, `part.position_rad`): ~0.7 µs a tick against ~9 µs for a
`JointCommand` + `JointState` (tools/bench_inner_seam.py), so drivers step the float path and read the message where
they record. A driver declares its inner seam with `DriverSpec(..., inner=lambda: joint_model_part(...))`, and
`DriverRulers` runs the conformance suite there too.

**0.9.2: a fixed camera's ray cast keeps what the static geoms show.** `MujocoScene`'s ray cast (the backend with no OpenGL) casts the static geoms (bodies welded to the world) once while the camera, their poses and the model are unchanged, and each frame re-casts only the rays whose pixel box can reach a moving geom's bounding sphere, keeping the nearer hit (the lower geom id on a tie, as `mj_multiRay` does). driver_realsense's mounted sort cell, 640x480: ~37 -> ~6 ms CPU a frame over all threads. `tests/test_ray_cast_split.py` holds it to one whole `mj_multiRay`, byte for byte, through every way the kept cast could go stale.

**0.9.1: the camera model renders with fewer frame-sized passes, byte for byte the same.** A MuJoCo scene's look is an `IndexedSceneView` (each geom's albedo + which geom each pixel sees), so `render` applies the response to the palette and looks up once; `render(..., dtype=np.float32)` rounds the float64 response once instead of storing a float64 frame, and `SteppedCamera` uses it. Main-thread CPU of a 640x480 `SteppedCamera` frame over the sort cell: ray cast 2.7 -> 1.7 ms, OpenGL 4.7 -> 3.4 ms (best of 40, interleaved). `tests/test_camera_render_parity.py` holds every output to the 0.9.0 code's bytes.

**0.9.0: an inner contract is a typed function signature** ([PEP 0013](docs/peps/0013-a-contract-is-a-typed-function-signature-contract.md),
step 2). `JOINT_MODEL` and `CAMERA_MODEL` are now read off `signatures.joint_model` and `signatures.camera_model`; the
joint's physics settings are robot_msgs `JointPhysics` (`JointModelSettings` is a deprecated alias); the camera model is
commanded with two ports, `part.command(CameraSettings(...), pose)` (a `CameraCommand` bundle still works, with a
`DeprecationWarning`). A generic driver pushes on any model with the signature: a part, a stepped callable or a
free-running one, one adapter (`InnerModel.of`) picked by what the model is:

```python
import numpy as np
from robot_msgs.control import JointPhysics, ServoCommand

from robot_drivers.generic import GenericServo
from robot_models.interfaces.signatures import SteppedRigidJoint

joint = SteppedRigidJoint(physics=JointPhysics(inertia_kg_m2=0.01), name="hinge")
servo = GenericServo("hinge", model=joint)

for _ in range(2000):
    servo.command(ServoCommand(name=("hinge",), position=np.array([0.5])))

print(round(float(servo.read().position[0]), 3))   # 0.5
```

`FreeRunning(joint, dt_s=0.001)` gives the same joint on its own clock (`write` / `read`); `SteppedCamera(optics=...,
scene=...)` is the camera's stepped model. `conformance.ModelCase` + `run_model_case` check a stepped model with
`conforms` and its physics, and a free-running one by `write` / `read`.

## Runnable models by type

Every type a driver talks to ([PEP 0009](docs/peps/0009-which-types-have-an-outside.md)) runs its models on rungs M0
to M2: a frozen parameters dataclass per model, a pure forward function, and a fit that recovers the parameters. Each fit is
held by a hidden-truth ruler: draw parameters from `generic("<type>")`, simulate, fit, compare
(`tests/test_models_<type>.py`).

- `integrated_servo`: `robot_models.actuators.servo.joint_models` (M0 to M4.ripple, steppable joints)
- `camera`: `robot_models.sensors.camera.models` (M0.pinhole, M1.distortion, M2.exposure_latency)
- `depth_camera`: `robot_models.sensors.rgbd.models` (M0.stereo, M1.disparity_noise, M2.depth_bias)
- `hyperspectral_camera`: `robot_models.sensors.hyperspectral_camera.models` (M0.bands, M1.band_widths,
  M2.smile_keystone)
- `encoder`: `robot_models.sensors.encoder.models` (M0.quantiser, M1.noise_latency, M2.eccentricity)
- `gripper`: `robot_models.end_effectors.gripper.models` (M0.tcp, M1.width_map, M2.contact)
- `conveyor`: `robot_models.conveyors.conveyor.models` (M0.ideal, M2.coulomb_viscous, M3.stribeck; its ladder has
  no M1)
- `robot_models.parity`: one command tape through two backends (analytical vs mujoco) on their highest shared model,
  within a tolerance

```python
import numpy as np
from robot_models.sensors.encoder.models import NoiseLatencyParameters, fit_noise_latency, read_noise_latency


def true_angle(time_s):
    return 6.0 * time_s + 0.3 * np.sin(20.0 * time_s)


sensor = NoiseLatencyParameters(counts_per_rev=4096, noise_sigma=0.003, latency=0.001)
time_s = np.arange(40_000) * 1e-4
reported = read_noise_latency(sensor, true_angle, time_s, np.random.default_rng(0))
fitted = fit_noise_latency(time_s, true_angle(time_s), reported)
print(round(fitted.noise_sigma, 4), round(fitted.latency * 1e3, 2), "ms")   # 0.003 1.0 ms
```

## Other modules

- `robot_models.actuators.servo`: the servo type tree (`IntegratedServo`, `BldcMotor`, `Gearbox`), each type's
  parameters in SI, the fields each ladder's M1 states. `<Type>.from_part(datasheet, mapping=None)`
  (`robot_models.part_parameters`, stdlib only) binds a part's datasheet into them, and is the first place a model
  type meets a part: it checks each field's unit, kind and sign (`<Type>.missing(datasheet)` lists what a part lacks).
  The datasheet itself, assembled from one Python file per raw source, is robotparts' free-form
  `robotparts.datasheet.Datasheet` (`.specs`, {key: Spec}, each Spec carrying its source) since 2026-12-10
  (robotparts PEP 0012, revised the same day; it was `robot_models.datasheet`, [PEP 0003](docs/peps/0003-typed-datasheets-from-sources.md)). robot_models
  never imports robotparts: `from_part` is duck-typed.
- `robot_models.homing`: the homing stop core: stops, the backlash ladder, stall evidence, the pure fit, the bench's
  five metrics ([PEP 0001](docs/peps/0001-homing-stop-core.md), [PEP 0002](docs/peps/0002-homing-bench.md)).
  numpy + robot_msgs only; exact mesh contact (`homing.contact`, `homing.cad_bundle`) is the `contact` extra.
- `robot_models.interfaces`: the INNER seams (`JOINT_MODEL`, `CAMERA_MODEL`, the typed `signatures`) and the shared
  contract vocabulary (`core`, `base`). **The outsides moved to robot_drivers** ([PEP 0014](docs/peps/0014-the-outside-moved-to-robot-drivers.md)); the old names here are deprecated aliases. Before that: one outside per part type (servo, camera rgb/rgbd/hyperspectral, gripper, conveyor,
  encoder, compute — the host computer itself, read only — and the computer's own parts, each a part type of its own:
  cpu, memory, gpu, fan, disk, network_interface in `interfaces.computer_parts`): `read()`, `command()` for actuators, `status()` / `diagnostics()`, a typed settings dataclass through
  `settings()` / `configure()`, and RobotDx's utilities (`check_comms`, `reset`, `identify`), with a conformance suite
  per type ([PEP 0005](docs/peps/0005-part-outsides.md)). numpy + robot_msgs only, pure and synchronous.
  Each contract also carries its page as data (`SERVO.page`; vocabulary in `interfaces.page`, the pages in
  `interfaces.pages`): sections of panels (values, plots, image streams, a link to the joint, settings and
  command forms) naming the contract's message fields, which `page_problems(contract)` checks exist. Viewers (RobotDx,
  a Rerun blueprint, Foxglove) each render that one description ([PEP 0007](docs/peps/0007-page-described-as-data.md)).
- The ladder core (`robot_models.ladder`) and the citable works (`robot_models.references`) are stdlib only.

## Install

```bash
pip install robot-models-lib
uv add robot-models-lib
```

- The PyPI name is robot-models-lib (PyPI refuses robot-models as too close to an existing robotmodels); you still `import robot_models`.
- robot-msgs 0.29.0 or later comes with it. The ladders and the part types import neither robot_msgs nor numpy.
- Mesh contact for homing: add the extra, `robot-models-lib[contact]`.
- A shared MuJoCo world and its camera scene: `robot-models-lib[mujoco]`.
- Python 3.11 to 3.14.

## Tests

From a clone (`--no-sources` because `[tool.uv.sources]` names the author's local robot_msgs checkout):

```bash
uv run --isolated --no-sources --extra test python -m pytest -q --ignore=tests/test_fit_ruler.py --ignore=tests/test_stop_ruler.py
```

- That is what CI runs (`.github/workflows/test.yml`, Python 3.11–3.14).
- `tests/test_fit_ruler.py` and `tests/test_stop_ruler.py` read CAD bundles from a local, unpublished cache
  (`ROBOT_MODELS_CAD_BUNDLES`, default `~/.cache/cad2robot-build/bundles`); with that cache, drop the two `--ignore`s.
- `PYTHONDONTWRITEBYTECODE=1` keeps `__pycache__/` out of the model folders, which robotparts vendors byte for byte.
- The test extra takes the newest mujoco (the lock holds 4.1.0), so an API change upstream shows up here first; the
  floor is checked with `--with mujoco==3.11.0`. The OpenGL tests skip without a GL context; `MUJOCO_GL=egl` runs them
  (on Mesa's software EGL where there is no GPU). Frame times: `uv run --extra test python tools/bench_mujoco_scene.py`;
  the test card (`IdealScene`, home vs turned, CPU and wall ms): `uv run --extra test python tools/bench_ideal_scene.py`.

## Design records

[docs/peps/](docs/peps/), each a decision with its undo:

- [0001](docs/peps/0001-homing-stop-core.md): the homing stop core lives in robot_models
- [0002](docs/peps/0002-homing-bench.md): the homing bench's pure parts: five metrics, two seams
- [0003](docs/peps/0003-typed-datasheets-from-sources.md): typed datasheets, resolved from one Python file per source
  (the machinery moved to robotparts on 2026-12-10, its PEP 0012, and became free form there the same day; the typed
  fields are robot_models' parameter types, bound with `from_part`)
- [0004](docs/peps/0004-model-ladders-by-type.md): model ladders by type: one vocabulary per type, models as a tree of
  bases
- [0005](docs/peps/0005-part-outsides.md): one outside per part type: streams, standard channels, settings, utilities
- [0006](docs/peps/0006-generic-parts.md): generic parts: a parametric part of every type, the one a robot can always
  fall back to
- [0007](docs/peps/0007-page-described-as-data.md): each contract describes its page as data; viewers draw it; the
  host computer gets a read-only COMPUTE contract
- [0008](docs/peps/0008-a-twin-copies-software-a-model-approximates-physics.md): a twin copies software, a model
  approximates physics: steppable joint models, one shared MuJoCo world, camera model + scene, DriverSpec rulers
- [0009](docs/peps/0009-which-types-have-an-outside.md): a type gets an outside only where a driver talks to it;
  1.0 = runnable M0-M2 + a hidden-truth ruler for each of them
- [0010](docs/peps/0010-a-computer-s-sub-parts-are-parts.md): a computer's sub-parts are parts, each with its own contract
  and page; COMPUTE keeps only the machine itself; the `Children` panel is gone (supersedes 0007 §6-7)
- [0011](docs/peps/0011-the-inner-seam-between-a-firmware-twin-and.md): the inner seam (twin to model) is a robot_msgs
  Contract, `JOINT_MODEL` and `CAMERA_MODEL`; the joint part is also the float model, the twin loop's fast path
- [0012](docs/peps/0012-every-part-type-has-one-stock-generic-driver.md): every part type has one stock generic driver
  (`GenericServo`, `GenericCamera`) between the two contracts; the Ideal parts are that driver over the M0 models

## License

MIT, see [LICENSE](LICENSE).
