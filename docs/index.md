> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from each type folder's `ladder.py`: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

# The 13 types

robot_models is a Python package of generic physical models of robot part *types* (no maker, no SKU). New here? Start with the [Overview](overview.md). Each type below has a page with three tabs: its outside (the contract a driver implements), its inside (the model ladder) and its generic part.

Every part type robot_models models, 88 rungs in all. Each type is a ladder of models in a folder of its own under [`src/robot_models/`](https://github.com/zacharyyamaoka/robot_models/tree/main/src/robot_models), and each folder's README.md shows its rung tree, its rungs with their equations and references, its vocabulary, aliases and the names that belong to a deployment instead.

```text
robot_msgs ← robot_models ← robot_parts ← robot_descriptions,   with sim2real on top
```

| type | what it is | folder | rungs | top physics rung(s) | residual, learned | datasheet class |
| --- | --- | --- | ---: | --- | --- | --- |
| [`integrated_servo`](types/integrated_servo.md) | A joint in one housing: a motor, its drive, a reducer or none, and an encoder. | [`actuators/servo/`](https://github.com/zacharyyamaoka/robot_models/tree/main/src/robot_models/actuators/servo) | 14 | [`M5.dcmotor`](types/integrated_servo.md#rung-m5-dcmotor), [`M5.envelope`](types/integrated_servo.md#rung-m5-envelope), [`M5.wear`](types/integrated_servo.md#rung-m5-wear) | [`M6.residual`](types/integrated_servo.md#rung-m6-residual), [`M7.learned`](types/integrated_servo.md#rung-m7-learned) | [`IntegratedServo`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/integrated_servo.py) |
| [`bldc_motor`](types/bldc_motor.md) | A brushless motor alone, at its shaft. | [`actuators/servo/bldc/`](https://github.com/zacharyyamaoka/robot_models/tree/main/src/robot_models/actuators/servo/bldc) | 9 | [`M5.dcmotor`](types/bldc_motor.md#rung-m5-dcmotor), [`M5.wear`](types/bldc_motor.md#rung-m5-wear) | [`M6.residual`](types/bldc_motor.md#rung-m6-residual), [`M7.learned`](types/bldc_motor.md#rung-m7-learned) | [`BldcMotor`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py) |
| [`foc_controller`](types/foc_controller.md) | A field-oriented-control motor drive board. | [`actuators/servo/foc_controller/`](https://github.com/zacharyyamaoka/robot_models/tree/main/src/robot_models/actuators/servo/foc_controller) | 6 | [`M2.ceiling_heat`](types/foc_controller.md#rung-m2-ceiling_heat), [`M2.wear`](types/foc_controller.md#rung-m2-wear) | [`M6.residual`](types/foc_controller.md#rung-m6-residual), [`M7.learned`](types/foc_controller.md#rung-m7-learned) | — |
| [`gearbox`](types/gearbox.md) | A gear stage between a motor and its load. | [`actuators/servo/gearbox/`](https://github.com/zacharyyamaoka/robot_models/tree/main/src/robot_models/actuators/servo/gearbox) | 8 | [`M4.drivetrain`](types/gearbox.md#rung-m4-drivetrain), [`M4.wear`](types/gearbox.md#rung-m4-wear) | [`M6.residual`](types/gearbox.md#rung-m6-residual), [`M7.learned`](types/gearbox.md#rung-m7-learned) | [`Gearbox`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/gearbox.py) |
| [`rigid_body_chain`](types/rigid_body_chain.md) | A chain of rigid links and joints, open or closed: a whole arm, a sub-assembly, a wrist, a five-bar. | [`arms/rigid_body_chain/`](https://github.com/zacharyyamaoka/robot_models/tree/main/src/robot_models/arms/rigid_body_chain) | 10 | [`M3.compliance`](types/rigid_body_chain.md#rung-m3-compliance), [`M3.wear`](types/rigid_body_chain.md#rung-m3-wear) | [`M6.residual`](types/rigid_body_chain.md#rung-m6-residual), [`M6.inertial_residual`](types/rigid_body_chain.md#rung-m6-inertial_residual), [`M7.learned`](types/rigid_body_chain.md#rung-m7-learned) | — |
| [`conveyor`](types/conveyor.md) | A belt driven through a drum. | [`conveyors/conveyor/`](https://github.com/zacharyyamaoka/robot_models/tree/main/src/robot_models/conveyors/conveyor) | 7 | [`M4.stretch`](types/conveyor.md#rung-m4-stretch), [`M4.wear`](types/conveyor.md#rung-m4-wear) | [`M6.residual`](types/conveyor.md#rung-m6-residual), [`M7.learned`](types/conveyor.md#rung-m7-learned) | — |
| [`cable`](types/cable.md) | A cable: one or more insulated conductors carrying power, motor phases or a signal. | [`electrical/cable/`](https://github.com/zacharyyamaoka/robot_models/tree/main/src/robot_models/electrical/cable) | 4 | [`M2.inductance`](types/cable.md#rung-m2-inductance), [`M2.heat`](types/cable.md#rung-m2-heat) | — | — |
| [`gripper`](types/gripper.md) | An end effector that grasps, on a chain's flange. | [`end_effectors/gripper/`](https://github.com/zacharyyamaoka/robot_models/tree/main/src/robot_models/end_effectors/gripper) | 6 | [`M2.contact`](types/gripper.md#rung-m2-contact), [`M2.wear`](types/gripper.md#rung-m2-wear) | [`M6.residual`](types/gripper.md#rung-m6-residual), [`M7.learned`](types/gripper.md#rung-m7-learned) | — |
| [`aruco_marker`](types/aruco_marker.md) | A printed sheet carrying one or more ArUco markers rigidly. | [`markers/aruco_marker/`](https://github.com/zacharyyamaoka/robot_models/tree/main/src/robot_models/markers/aruco_marker) | 4 | [`M3.curl`](types/aruco_marker.md#rung-m3-curl) | — | — |
| [`camera`](types/camera.md) | A frame camera's colour image: projection, distortion, exposure. | [`sensors/camera/`](https://github.com/zacharyyamaoka/robot_models/tree/main/src/robot_models/sensors/camera) | 6 | [`M3.rolling_shutter`](types/camera.md#rung-m3-rolling_shutter), [`M3.wear`](types/camera.md#rung-m3-wear) | [`M6.residual`](types/camera.md#rung-m6-residual) | — |
| [`encoder`](types/encoder.md) | An angle sensor on a shaft, such as a drive's rotor encoder. | [`sensors/encoder/`](https://github.com/zacharyyamaoka/robot_models/tree/main/src/robot_models/sensors/encoder) | 4 | [`M2.eccentricity`](types/encoder.md#rung-m2-eccentricity), [`M2.wear`](types/encoder.md#rung-m2-wear) | — | — |
| [`hyperspectral_camera`](types/hyperspectral_camera.md) | A line-scan spectral camera over a belt. | [`sensors/hyperspectral_camera/`](https://github.com/zacharyyamaoka/robot_models/tree/main/src/robot_models/sensors/hyperspectral_camera) | 5 | [`M3.pushbroom`](types/hyperspectral_camera.md#rung-m3-pushbroom), [`M3.wear`](types/hyperspectral_camera.md#rung-m3-wear) | — | — |
| [`depth_camera`](types/depth_camera.md) | A stereo depth camera: depth on top of a colour stream. | [`sensors/rgbd/`](https://github.com/zacharyyamaoka/robot_models/tree/main/src/robot_models/sensors/rgbd) | 5 | [`M2.depth_bias`](types/depth_camera.md#rung-m2-depth_bias), [`M2.wear`](types/depth_camera.md#rung-m2-wear) | [`M6.residual`](types/depth_camera.md#rung-m6-residual) | — |
| **13 types** |   |   | **88** |   |   |   |

## The folder tree

- `actuators/`
  - [`servo/`](types/integrated_servo.md): `integrated_servo`
    - [`bldc/`](types/bldc_motor.md): `bldc_motor`
    - [`foc_controller/`](types/foc_controller.md): `foc_controller`
    - [`gearbox/`](types/gearbox.md): `gearbox`
- `arms/`
  - [`rigid_body_chain/`](types/rigid_body_chain.md): `rigid_body_chain`
- `conveyors/`
  - [`conveyor/`](types/conveyor.md): `conveyor`
- `electrical/`
  - [`cable/`](types/cable.md): `cable`
- `end_effectors/`
  - [`gripper/`](types/gripper.md): `gripper`
- `markers/`
  - [`aruco_marker/`](types/aruco_marker.md): `aruco_marker`
- `sensors/`
  - [`camera/`](types/camera.md): `camera`
  - [`encoder/`](types/encoder.md): `encoder`
  - [`hyperspectral_camera/`](types/hyperspectral_camera.md): `hyperspectral_camera`
  - [`rgbd/`](types/depth_camera.md): `depth_camera`

## Across types

- [`integrated_servo` `M4.drivetrain`](types/integrated_servo.md#rung-m4-drivetrain) composes [`foc_controller` `M1.delay_loop`](types/foc_controller.md#rung-m1-delay_loop)
- [`integrated_servo` `M5.envelope`](types/integrated_servo.md#rung-m5-envelope) composes [`foc_controller` `M2.ceiling_heat`](types/foc_controller.md#rung-m2-ceiling_heat)

## Reading a rung key

A rung key is `M{level}.{name}`. The physics levels M0 to M5 are the actuator layers of [robotparts](#name-robotparts), where the numbering started: M0 the ideal model, M1 the datasheet, M2 Coulomb and viscous friction, M3 state-dependent friction, M4 the drivetrain, M5 electrics and heat. Every other type climbs its own physics over the same levels, from its simplest model at M0 (the ideal or nominal one). M6 is always the grey-box residual and M7 always the learned net; a rung named `wear` grows a parameter with use. Each rung extends one base and needs everything its base needs. Spec: [PEP 0004](peps/0004-model-ladders-by-type.md).

## Projects the notes name

The ladders' notes say where a rung or a name came from. These are the projects they name.

- <a id="name-cad2robot"></a>**Cad2Robot** ([cad2robot.com](https://cad2robot.com)): a pipeline from a robot's CAD to a MuJoCo simulation. Its exporter's motor and servo fields are aliases here.
- <a id="name-mujoco"></a>**MuJoCo** ([mujoco.org](https://mujoco.org)): the physics engine. Some rungs use its models as written (the servo's M5.dcmotor is its DC motor), and most packed names are that model's parameter arrays.
- <a id="name-robotparts"></a>**robotparts** ([robotparts.dev](https://robotparts.dev)): an open catalogue of robot parts. Its actuator models' layers are the physics levels M0 to M5 here, its eight actuator rungs moved here as the servo's code (actuators/rungs/), and its registry keys ("the registry") and old user-part keys are canonical names or aliases.
- <a id="name-sim2real"></a>**sim2real** ([github.com/zacharyyamaoka/sim2real](https://github.com/zacharyyamaoka/sim2real)): the outer API on top of this stack: twins and their calibration. Its type cards were the first source of most ladders here, and its twin names are aliases.
- <a id="name-the-rack-twin"></a>**the rack twin**: a fitted model of one lab test rack, kept with robotparts' lab tools and never published. Only its structure is used here: its terms and equations, never its fitted values.
