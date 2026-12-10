# Contract

robot_models defines two contracts per driven part type, and a driver sits between them
([system](system.md#the-burger)):

- the **outside contract**: what your code sees. One per type (`SERVO`, `CAMERA_RGBD`, ...), the same whoever made the
  part. Decisions: [PEP 0005](../peps/0005-part-outsides.md) (one outside per type) and
  [PEP 0009](../peps/0009-which-types-have-an-outside.md) (which types have one).
- the **inner contract**: what a driver's firmware pushes on. `JOINT_MODEL` and `CAMERA_MODEL`, so any model plugs in
  under any driver ([PEP 0011](../peps/0011-the-inner-seam-between-a-firmware-twin-and.md)).

Anything not written here or in the type's page may change.

## Who answers them

| | answers the outside | pushes on the inner |
| --- | --- | --- |
| the generic driver, here ([PEP 0012](../peps/0012-every-part-type-has-one-stock-generic-driver.md)) | `GenericServo` (SERVO), `GenericCamera` (CAMERA_RGB, CAMERA_RGBD) | its own textbook firmware: a PD loop, a settings table, a watchdog; an exposure table and a developer |
| the ideal parts, here | `IdealServo`, `IdealCamera`: the generic driver over the M0 models | the same firmware, ideal loop |
| a vendor driver, its own package | driver_moteus (SERVO), driver_realsense (CAMERA_RGBD), driver_obsbot (CAMERA_RGB + a gimbal) | its firmware twin, a copy of the device's software; or nothing, when it talks to the real device |

A part with no manufacturer's driver runs today: give `GenericServo` or `GenericCamera` a model
([how-to](../how-to/use-the-generic-driver.md)). Every driver of a type is held to the same checks by
`robot_models.interfaces.driver_rulers.DriverRulers`, on both contracts.

# The outside contract

## In

- `command(message)`: actuators only. A sensor takes no command; it is set up through `configure`.
- `configure(changes)`: a settings dataclass; the fields that are not `None` are applied, and the settings as they read
  back are returned. `None` means "leave as is".
- `run(name, dry_run=False)`: one utility, by name.

## Out

- `read()`: the type's robot_msgs message (a `ServoState`, an `Image`, a `JointState`, ...).
- `settings()`: the settings dataclass as it reads now; `None` in a field means "not supported here".
- `status()`: the lifecycle mode, one of robot_msgs' `MODES` (`initialization`, `operational`, `maintenance`,
  `software_update`, `offline`).
- `diagnostics()`: a robot_msgs `DiagnosticRecord`: a level (`unknown`, `ok`, `warn`, `error`), a stable machine code
  and a one-sentence message, keyed by the part's name.
- `utilities()`: the one-shot operations the driver offers (`check_comms`, `reset`, `identify`, ...), each with its
  side-effect class (`query`, `interrupts`, `changes`, `moves`).
- `camera_info()`: cameras only, the intrinsics.

## The types with an outside

Read from `robot_models.interfaces.by_type.CONTRACT_BY_TYPE`; each type page draws its ports as a block diagram.

| type | command (in) | read (out) | settings | utilities |
| --- | --- | --- | --- | --- |
| [`integrated_servo`](../reference/types/integrated_servo.md) | `ServoCommand` | `ServoState` | `ServoSettings` | check_comms, reset, identify |
| [`conveyor`](../reference/types/conveyor.md) | `ServoCommand` | `JointState` | `ConveyorSettings` | check_comms, reset, identify |
| [`gripper`](../reference/types/gripper.md) | `GripperCommand` | `JointState` | `GripperSettings` | check_comms, reset, identify |
| [`camera`](../reference/types/camera.md) | — | `Image` | `CameraSettings` | check_comms, reset, identify |
| [`depth_camera`](../reference/types/depth_camera.md) | — | `RgbdFrame` | `CameraSettings` | check_comms, reset, identify |
| [`hyperspectral_camera`](../reference/types/hyperspectral_camera.md) | — | `SpectralFrame` | `CameraSettings` | check_comms, reset, identify |
| [`encoder`](../reference/types/encoder.md) | — | `JointState` | `EncoderSettings` | check_comms, reset |

Every one of them answers `status()` and `diagnostics()` the same way; no type declares a status or diagnostics message
of its own yet.

## The types without one

`bldc_motor`, `gearbox` and `foc_controller` sit inside an integrated servo, whose driver is the one talked to; `cable`
and `aruco_marker` carry power or a pattern, not signals a driver reads; `rigid_body_chain` (an arm) is a robot
description assembled from parts, owned by robot_descriptions and sim2real. They have models, not an outside.

## Refuses (and says why)

- `configure` with the wrong settings type raises `TypeError`, naming the type it takes.
- `run` with a utility the part does not offer raises `KeyError`, listing the ones it does.
- `read` on a closed part raises `RuntimeError`.

## How it is held

`robot_models.interfaces.driver_rulers` (`DriverRulers`) runs the conformance suite against any driver of a type, and
its firmware twin, so every driver of that type passes the same checks
([PEP 0008](../peps/0008-a-twin-copies-software-a-model-approximates-physics.md)).

# The inner contract

The seam between a driver's firmware and the physics under it is a robot_msgs `Contract` too. Zach, 2026-12-10: "just
like there is the contract between the outside world and the model there is a contract between the driver and the
physics model. That allows us to just switch in and out the model and the driver doesn't care".

| | outside (`SERVO`, `CAMERA_RGBD`) | inner (`JOINT_MODEL`, `CAMERA_MODEL`) |
| --- | --- | --- |
| joint read / command | `ServoState` / `ServoCommand` | `JointState` / `JointCommand`, mode `"effort"` only |
| joint settings | `ServoSettings` (the board's) | robot_msgs `JointPhysics` (inertia, damping, Coulomb, gravity, armature) |
| camera read / command | `RgbdFrame` / none | `RgbdFrame` (float colour, metric depth) / `CameraSettings` + `Pose` (two ports) |
| camera settings | `CameraSettings` | `CameraInfo` (the optics) |

- `robot_models.interfaces.joint_model.joint_model_part(model, name=..., period_s=...)` puts any joint model behind
  `JOINT_MODEL`: `RigidJointModel`, a servo ladder model's `joint_model()`, one joint of a `MujocoWorld`.
- `robot_models.interfaces.camera_model.camera_model_part(lens, scene, name=...)` puts a `PinholeCameraModel` and a
  scene (`IdealScene`, `MujocoScene`) behind `CAMERA_MODEL`.
- Only effort crosses the joint seam: a position or velocity loop is firmware, so another mode is refused.
- A camera's colour is linear float: quantising, gamma and the ISP are firmware, above the seam.
- A joint part is also the float `JointModel` (`part.step(torque_nm, dt_s)`), the fast path a 1 kHz firmware loop
  steps; the message is read where it records.
