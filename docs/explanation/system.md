# System

robot_models standardises each type of robot part: what it looks like from the outside (its contract) and how it
behaves physically (its models), so any driver — the stock generic one, a vendor's, real or simulated — plugs in
between, and every part of a type looks the same.

## The burger

robot_models makes the buns (the outside contract on top, the inner contract and the models underneath) and ships one
filling, the generic driver. Your code sees only the top contract and a model sees only the bottom one, so swapping the
driver, or the physics under it, is one argument.

<!-- --8<-- [start:burger] -->
```mermaid
flowchart TB
  code["1 · your code<br/>like_keras · RobotDx"]
  outside["2 · OUTSIDE contract, one per type (PEP 0005)<br/>SERVO: ServoCommand in, ServoState out<br/>CAMERA_RGBD: CameraSettings in, RgbdFrame out"]
  generic["3 · the stock GENERIC driver (PEP 0012)<br/>GenericServo · GenericCamera<br/>a textbook firmware, no vendor"]
  vendor["3 · a vendor driver<br/>driver_moteus · driver_realsense · driver_obsbot<br/>the generic driver with the vendor's firmware copied in"]
  real["4 · the real device<br/>its physics is the actual world"]
  twin["4 · its firmware twin<br/>a copy of the device's software"]
  inner["5 · INNER contract (PEP 0011)<br/>JOINT_MODEL: JointCommand (effort) in, JointState out<br/>CAMERA_MODEL: CameraSettings + Pose in, RgbdFrame out"]
  model["6 · a robot_models model (PEP 0008)<br/>RigidJointModel · servo models · a MuJoCo world<br/>PinholeCameraModel + IdealScene or MujocoScene"]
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

Blue is in robot_models; amber lives in a vendor's driver package; grey is yours, or the world.
<!-- --8<-- [end:burger] -->

### 1 · Your code

like_keras components, RobotDx, a script. It talks to a servo as a `SERVO` and to a depth camera as a `CAMERA_RGBD`,
never to a moteus board or a RealSense: which driver answers, and whether it is real or simulated, is not its business.

### 2 · The outside contract

One per part type a driver talks to ([PEP 0005](../peps/0005-part-outsides.md),
[PEP 0009](../peps/0009-which-types-have-an-outside.md)): the message `read()` returns, the command `command()` takes,
the settings dataclass, `status()`, `diagnostics()` and the utilities (`check_comms`, `reset`, `identify`). It is a
robot_msgs `Contract` in `robot_models.interfaces`, with a conformance suite; every type page draws it as a block
diagram. See [Contract](contract.md).

### 3 · A driver

The filling: it answers the outside contract and runs a firmware.

- **The generic driver** ships here, one per type ([PEP 0012](../peps/0012-every-part-type-has-one-stock-generic-driver.md)):
  `robot_models.interfaces.generic.GenericServo` (a PD position + velocity loop with feedforward, a settings table of
  max effort, max velocity and a watchdog) and `GenericCamera` (an exposure and gain table, and a developer that turns
  the model's linear colour into rgb8). It is what you run when there is no manufacturer's driver, or no
  manufacturer yet. `IdealServo` and `IdealCamera` are this driver over the M0 models.
- **A vendor driver** is its own package: driver_moteus, driver_realsense, driver_obsbot. Each is the generic driver
  with the vendor's firmware copied in: its settings keys, clamps, mode machine and faults. It talks robot_msgs on the
  outside and the vendor's types (moteus SDK, pyrealsense2, V4L2) on the inside.

Both are held by the same rulers: `robot_models.interfaces.driver_spec.DriverSpec` +
`robot_models.interfaces.driver_rulers.DriverRulers` run the conformance suite on the outside and on the inner seam.

### 4 · The real device, or its firmware twin

A vendor driver talks either to the real device, whose physics is the actual world, or to a **firmware twin**: a copy
of the device's software (its configuration table, its position loop, auto exposure, the ISP, its faults) that runs on
your computer. The rule ([PEP 0008](../peps/0008-a-twin-copies-software-a-model-approximates-physics.md)): **a twin
copies software, a model approximates physics.** The generic driver's firmware is its own twin: there is no device to
copy, so the textbook loop is the firmware.

### 5 · The inner contract

What a firmware pushes on ([PEP 0011](../peps/0011-the-inner-seam-between-a-firmware-twin-and.md)), a robot_msgs
`Contract` like the outside:

- `JOINT_MODEL`: `JointCommand` with mode `"effort"` in, `JointState` out. Only effort crosses: a position or velocity
  loop is firmware, so it lives above this line.
- `CAMERA_MODEL`: `CameraSettings` (an exposure) and a `Pose`, two ports, in, `RgbdFrame` (linear float colour, metric depth) out.

`joint_model_part(...)` and `camera_model_part(...)` put any model behind it. A joint part is also the float
`JointModel` (`part.step(torque_nm, dt_s)`), the fast path a twin's 1 kHz loop steps; the message is read where it
records.

### 6 · A model

An approximation of the physics: `RigidJointModel`, the servo ladder's models (`IntegratedServo.m3.stribeck(...)`),
one joint of a shared `MujocoWorld`, `PinholeCameraModel` looking at an `IdealScene` or a `MujocoScene`. Every type's
models form a ladder from ideal (M0) to learned; see [Domain model](domain-model.md) and the
[Reference](../reference/index.md).

### All six, in code

The generic driver over a rigid joint, through the inner contract; no vendor anywhere:

```python
import numpy as np
from robot_msgs.control import ServoCommand

from robot_models.interfaces.generic import GenericServo
from robot_models.interfaces.joint_model import joint_model_part
from robot_models.joint_model import RigidJointModel

physics = RigidJointModel(inertia_kg_m2=0.01)                     # 6 · a model
model = joint_model_part(physics, name="hinge", period_s=0.001)   # 5 · behind JOINT_MODEL
servo = GenericServo("hinge", model=model)                        # 3 · the generic driver, answering SERVO (2)

go_to = ServoCommand(name=("hinge",), position=np.array([0.5]))   # 1 · your code
for _ in range(1000):                                             # one command per 1 ms board period
    servo.command(go_to)

state = servo.read()
print(round(float(state.position[0]), 3))
# 0.5

print(servo.diagnostics().level)
# ok
```

Swap layer 6 and nothing above it changes: `joint_model_part(IntegratedServo.m3.stribeck(...).joint_model(), ...)`,
or `joint_model_part(world.joint("elbow"))` for one joint of a MuJoCo arm. Swap layer 3 for driver_moteus and your code
does not change either.

## Among the other packages

```mermaid
flowchart LR
  msgs["robot_msgs<br/>message types"]
  models["robot_models<br/>contracts · generic drivers · models"]
  drivers["driver_moteus · driver_realsense · driver_obsbot<br/>vendor drivers + firmware twins"]
  parts["robot_parts<br/>catalogue of real parts"]
  descriptions["robot_descriptions<br/>whole robots"]
  sim2real["sim2real<br/>twins · calibration"]
  msgs --> models --> parts --> descriptions
  models --> drivers
  models --> sim2real
  descriptions --> sim2real
  classDef here fill:#e8f1fb,stroke:#2f6aa3,color:#10243a,stroke-width:2px
  classDef other fill:#f2f2f2,stroke:#8a8a8a,color:#222222
  class models here
  class msgs,drivers,parts,descriptions,sim2real other
```

An arrow points from a package to the one built on it. robot_models depends on robot_msgs and numpy only; it never
imports robot_parts or any driver package (a test holds the first).

## What is inside

| piece | module | what it does |
| --- | --- | --- |
| outside contracts | `robot_models.interfaces` | each driven type's contract: read, command, settings, status, diagnostics, utilities |
| generic drivers | `robot_models.interfaces.generic` (`GenericServo`, `GenericCamera`) | the stock driver per type: a textbook firmware between the two contracts |
| inner contracts | `robot_models.interfaces.joint_model`, `robot_models.interfaces.camera_model` | `JOINT_MODEL` and `CAMERA_MODEL`: what a firmware pushes on |
| driver rulers | `robot_models.interfaces.driver_spec`, `robot_models.interfaces.driver_rulers` | one record a driver fills; the shared conformance suite it inherits |
| the ladders | `robot_models.ladder`, each type's `ladder.py` | each type's parameters (vocabulary) and its models, as data |
| stock dataclasses | `robot_models.actuators.servo` (`IntegratedServo`, `BldcMotor`, `Gearbox`, `FocController`) | a type's parameters in SI, bound from a datasheet with `from_part` |
| generic parts | `robot_models.generic` | a default and a range for every parameter of every type |
| runnable models | each type's `models.py`, `actuators/servo/joint_models.py`, `sensors/camera_model.py` | a forward function per model, and a fit that recovers its parameters |
| backends | `robot_models.mujoco_world`, `robot_models.parity` | the same model in MuJoCo, and a ruler that holds two backends to agree |
