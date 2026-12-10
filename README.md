# robot_models

Generic physical models of robot part **types** (no maker, no SKU): each type is a ladder of models from ideal to
learned, and every rung states its parameters, its equation and its references.

**Docs:** https://zacharyyamaoka.github.io/robot_models/ (every type's outside, inside and generic part).

```
robot_msgs ← robot_models ← robot_parts ← robot_descriptions,   with sim2real on top
```

- [robot_msgs](https://github.com/zacharyyamaoka/robot_msgs): the message types this package builds on.
- [sim2real](https://github.com/zacharyyamaoka/sim2real): the outer API (twins, calibration) over the stack.
- robot_parts (robotparts, private): the part catalogue, whose parts point at these types and rungs.
- Type data only: parameter names, SI units, definitions, equations. Never a value measured on one unit.

## Usage

```python
from robot_models.ladder import ladders, needs

servo = ladders()["integrated_servo"]
servo.parameters("M3.stribeck")     # what the rung needs, inherited names included:
# ('output_inertia', 'gear_ratio', 'coulomb_friction', 'viscous_friction', 'breakaway_torque', 'stribeck_velocity')
servo.holds("M3.stribeck")          # ... plus what it reads when a source states it
servo.fallback("M3.lugre")          # the chain it falls back down:
# ('M3.lugre', 'M3.stribeck', 'M2.coulomb_viscous', 'M1.datasheet', 'M0.ideal')
servo.canonical("frictionloss_nm")  # 'coulomb_friction': any other name resolves to the type's own
servo.unpack("thermal_r_c")         # ('thermal_resistance', 'thermal_time_constant'): a packed array
servo.rung("M3.stribeck").equation  # 'tau_r = (coulomb_friction + (breakaway_torque − coulomb_friction)·exp(...)'
needs(ladders(), "integrated_servo", "M4.drivetrain")  # {type: names}, the composed driver's included
```

- A rung key is `M{level}.{name}`: M0 ideal, M1 datasheet, M2 Coulomb + viscous, M3 state-dependent friction,
  M4 drivetrain, M5 electrics and heat, M6 grey-box residual, M7 learned net; `.wear` variants grow a parameter with use.
- Each ladder is a tree of explicit bases; a rung needs everything its base needs.
- Every other name for a quantity is an `Alias` (with a note when it is not the same quantity one for one) or a
  `Packed` array; what a deployment sets (gains, caps) is `DeploymentOnly`, never on a rung.
- Spec: [PEP 0004](docs/peps/0004-model-ladders-by-type.md).

## The 13 types (88 rungs)

| type | folder (`src/robot_models/…`) | rungs | what it is |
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
eight rung folders (`actuators/rungs/<rung>/`: `model.json`, a README, and Python + JavaScript code where the rung has
its own) are byte-pinned, so a downstream copy can be checked against them.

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
  the rung's fallback chain the real values alone would run.

## Cables

`Cable` runs the cable ladder's rungs; one constructor per kind (`power_pair`, `motor_phase`, `can_fd_pair`,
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

## Twins and models: the physics under a driver

A driver's **firmware twin** (a copy of the code that runs on the device) pushes on a **model** (an approximation of
the physics): "a twin copies software, a model approximates physics" ([PEP 0008](docs/peps/0008-a-twin-copies-software-a-model-approximates-physics.md)).
Twins live in driver packages; the models live here. A joint is torque in, motion out:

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
- `robot_models.actuators.servo.joint_models`: every servo rung with reference physics steps (M0 to M4.ripple).
- `robot_models.mujoco_world` (the `mujoco` extra, mujoco 3.11 or later): one arm is one `MujocoWorld`;
  `world.joint("elbow")` is a `JointModel`, and the world steps once per tick, after every joint has applied its
  torque. A joint is shared by reference (`copy.deepcopy` returns the same handle) and `restore` moves only its own dof.
- `robot_models.sensors.camera_model`: `PinholeCameraModel.render(scene, settings)` gives ideal pixels and depth;
  `model.scaled_to(width, height)` is the same lens at another readout size. The scene is `IdealScene` (a test card
  fixed in the world: turning the camera moves the picture, the home pose gives the classic ramp) or
  `mujoco_world.MujocoScene(world, camera_name)` (the same world, always current after a step). `MujocoScene` draws
  with OpenGL when it can (`MUJOCO_GL=egl`; 640 x 480 in ~2.6 ms on a GPU) and ray casts otherwise (~11 ms, no GL);
  `backend="raycast"` / `"opengl"` forces one, `scene.last_backend` says which ran.
- `robot_models.interfaces.driver_spec.DriverSpec` + `robot_models.interfaces.driver_rulers.DriverRulers`: a driver
  fills one record and inherits the shared rulers (twin conformance, recorded sessions replay identically, a doctored
  recording fails, a twin that ignores commands fails).

### The inner seam: twin to model is a contract too

Zach, 2026-12-10: "just like there is the contract between the outside world and the model there is a contract between
the driver and the physics model. That allows us to just switch in and out the model and the driver doesn't care". So a
model sits behind a robot_msgs `Contract`, as a part's outside does ([PEP 0011](docs/peps/0011-the-inner-seam-between-a-firmware-twin-and.md)):

| | outside (`SERVO`, `CAMERA_RGBD`) | inside (`JOINT_MODEL`, `CAMERA_MODEL`) |
|---|---|---|
| joint read / command | `ServoState` / `ServoCommand` | `JointState` / `JointCommand`, mode `"effort"` only |
| joint settings | `ServoSettings` (the board's) | `JointModelSettings` (inertia, damping, Coulomb, gravity, armature) |
| camera read / command | `RgbdFrame` / none | `RgbdFrame` (float colour, metric depth) / `CameraCommand` (exposure + pose) |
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

## Runnable models by type

Every type a driver talks to ([PEP 0009](docs/peps/0009-which-types-have-an-outside.md)) runs its rungs M0 to M2:
a frozen parameters dataclass per rung, a pure forward function, and a fit that recovers the parameters. Each fit is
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
- `robot_models.parity`: one command tape through two backends (analytical vs mujoco) on their highest shared rung,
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
- `robot_models.interfaces`: one outside per part type (servo, camera rgb/rgbd/hyperspectral, gripper, conveyor,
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
- `PYTHONDONTWRITEBYTECODE=1` keeps `__pycache__/` out of the rung folders, which robotparts vendors byte for byte.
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
- [0004](docs/peps/0004-model-ladders-by-type.md): model ladders by type: one vocabulary per type, rungs as a tree of
  bases
- [0005](docs/peps/0005-part-outsides.md): one outside per part type: streams, standard channels, settings, utilities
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

## License

MIT, see [LICENSE](LICENSE).
