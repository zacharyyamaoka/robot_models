> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from each type folder's `ladder.py`: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

# The 13 types

Every part type robot_models models, 88 models in all. Each type is a ladder of models in a folder of its own under [`src/robot_models/`](https://github.com/zacharyyamaoka/robot_models/tree/main/src/robot_models), and each folder's README.md shows its ladder, its models with their parameter counts, equations and references, its vocabulary, aliases and the names that belong to a deployment instead.

Where it sits: robot_msgs ← robot_models ← robot_parts ← robot_descriptions, with sim2real on top (each package builds on the one to its left).

*parameters (all models)*: every parameter the type's models read, its whole vocabulary, including the names a fit adds. *dataclass fields*: how many fields the type's stock dataclass (its datasheet class, named under the type) has, the part a datasheet fills (— when the type has no datasheet class yet). *models*: how many models its ladder holds. *model keys by rung*: every model, one line per rung (M0 to M7), variants side by side. Rows follow the sidebar's order.

| type, datasheet class, what it is | parameters (all models) | dataclass fields | models | model keys by rung |
| --- | ---: | ---: | ---: | --- |
| [`integrated_servo`](types/integrated_servo.md) <br>[`IntegratedServo`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/integrated_servo.py) <br>A joint in one housing: a motor, its drive, a reducer or none, and an encoder. | 52 | 35 | 14 | [`M0.ideal`](types/integrated_servo.md#rung-m0-ideal) <br>[`M1.datasheet`](types/integrated_servo.md#rung-m1-datasheet) <br>[`M2.coulomb_viscous`](types/integrated_servo.md#rung-m2-coulomb_viscous) <br>[`M3.stribeck`](types/integrated_servo.md#rung-m3-stribeck) · [`M3.load`](types/integrated_servo.md#rung-m3-load) · [`M3.lugre`](types/integrated_servo.md#rung-m3-lugre) · [`M3.weakening_capture`](types/integrated_servo.md#rung-m3-weakening_capture) <br>[`M4.ripple`](types/integrated_servo.md#rung-m4-ripple) · [`M4.drivetrain`](types/integrated_servo.md#rung-m4-drivetrain) <br>[`M5.dcmotor`](types/integrated_servo.md#rung-m5-dcmotor) · [`M5.envelope`](types/integrated_servo.md#rung-m5-envelope) · [`M5.wear`](types/integrated_servo.md#rung-m5-wear) <br>[`M6.residual`](types/integrated_servo.md#rung-m6-residual) <br>[`M7.learned`](types/integrated_servo.md#rung-m7-learned) |
| [`bldc_motor`](types/bldc_motor.md) <br>[`BldcMotor`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py) <br>A brushless motor alone, at its shaft. | 35 | 28 | 9 | [`M0.ideal`](types/bldc_motor.md#rung-m0-ideal) <br>[`M1.datasheet`](types/bldc_motor.md#rung-m1-datasheet) <br>[`M2.coulomb_viscous`](types/bldc_motor.md#rung-m2-coulomb_viscous) <br>[`M3.stribeck`](types/bldc_motor.md#rung-m3-stribeck) <br>[`M4.ripple`](types/bldc_motor.md#rung-m4-ripple) <br>[`M5.dcmotor`](types/bldc_motor.md#rung-m5-dcmotor) · [`M5.wear`](types/bldc_motor.md#rung-m5-wear) <br>[`M6.residual`](types/bldc_motor.md#rung-m6-residual) <br>[`M7.learned`](types/bldc_motor.md#rung-m7-learned) |
| [`foc_controller`](types/foc_controller.md) <br>*no datasheet class* <br>A field-oriented-control motor drive board. | 7 | — | 6 | [`M0.ideal`](types/foc_controller.md#rung-m0-ideal) <br>[`M1.delay_loop`](types/foc_controller.md#rung-m1-delay_loop) <br>[`M2.ceiling_heat`](types/foc_controller.md#rung-m2-ceiling_heat) · [`M2.wear`](types/foc_controller.md#rung-m2-wear) <br>[`M6.residual`](types/foc_controller.md#rung-m6-residual) <br>[`M7.learned`](types/foc_controller.md#rung-m7-learned) |
| [`gearbox`](types/gearbox.md) <br>[`Gearbox`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/gearbox.py) <br>A gear stage between a motor and its load. | 17 | 11 | 8 | [`M0.ideal`](types/gearbox.md#rung-m0-ideal) <br>[`M1.datasheet`](types/gearbox.md#rung-m1-datasheet) <br>[`M2.coulomb_viscous`](types/gearbox.md#rung-m2-coulomb_viscous) <br>[`M3.load`](types/gearbox.md#rung-m3-load) <br>[`M4.drivetrain`](types/gearbox.md#rung-m4-drivetrain) · [`M4.wear`](types/gearbox.md#rung-m4-wear) <br>[`M6.residual`](types/gearbox.md#rung-m6-residual) <br>[`M7.learned`](types/gearbox.md#rung-m7-learned) |
| [`conveyor`](types/conveyor.md) <br>*no datasheet class* <br>A belt driven through a drum. | 14 | — | 7 | [`M0.ideal`](types/conveyor.md#rung-m0-ideal) <br>[`M2.coulomb_viscous`](types/conveyor.md#rung-m2-coulomb_viscous) <br>[`M3.stribeck`](types/conveyor.md#rung-m3-stribeck) <br>[`M4.stretch`](types/conveyor.md#rung-m4-stretch) · [`M4.wear`](types/conveyor.md#rung-m4-wear) <br>[`M6.residual`](types/conveyor.md#rung-m6-residual) <br>[`M7.learned`](types/conveyor.md#rung-m7-learned) |
| [`gripper`](types/gripper.md) <br>*no datasheet class* <br>An end effector that grasps, on a chain's flange. | 5 | — | 6 | [`M0.tcp`](types/gripper.md#rung-m0-tcp) <br>[`M1.width_map`](types/gripper.md#rung-m1-width_map) <br>[`M2.contact`](types/gripper.md#rung-m2-contact) · [`M2.wear`](types/gripper.md#rung-m2-wear) <br>[`M6.residual`](types/gripper.md#rung-m6-residual) <br>[`M7.learned`](types/gripper.md#rung-m7-learned) |
| [`rigid_body_chain`](types/rigid_body_chain.md) <br>*no datasheet class* <br>A chain of rigid links and joints, open or closed: a whole arm, a sub-assembly, a wrist, a five-bar. | 9 | — | 10 | [`M0.nominal`](types/rigid_body_chain.md#rung-m0-nominal) <br>[`M1.zero_offsets`](types/rigid_body_chain.md#rung-m1-zero_offsets) <br>[`M2.geometric`](types/rigid_body_chain.md#rung-m2-geometric) · [`M2.inertial`](types/rigid_body_chain.md#rung-m2-inertial) · [`M2.wear`](types/rigid_body_chain.md#rung-m2-wear) <br>[`M3.compliance`](types/rigid_body_chain.md#rung-m3-compliance) · [`M3.wear`](types/rigid_body_chain.md#rung-m3-wear) <br>[`M6.residual`](types/rigid_body_chain.md#rung-m6-residual) · [`M6.inertial_residual`](types/rigid_body_chain.md#rung-m6-inertial_residual) <br>[`M7.learned`](types/rigid_body_chain.md#rung-m7-learned) |
| [`camera`](types/camera.md) <br>*no datasheet class* <br>A frame camera's colour image: projection, distortion, exposure. | 8 | — | 6 | [`M0.pinhole`](types/camera.md#rung-m0-pinhole) <br>[`M1.distortion`](types/camera.md#rung-m1-distortion) <br>[`M2.exposure_latency`](types/camera.md#rung-m2-exposure_latency) <br>[`M3.rolling_shutter`](types/camera.md#rung-m3-rolling_shutter) · [`M3.wear`](types/camera.md#rung-m3-wear) <br>[`M6.residual`](types/camera.md#rung-m6-residual) |
| [`depth_camera`](types/depth_camera.md) <br>*no datasheet class* <br>A stereo depth camera: depth on top of a colour stream. | 7 | — | 5 | [`M0.stereo`](types/depth_camera.md#rung-m0-stereo) <br>[`M1.disparity_noise`](types/depth_camera.md#rung-m1-disparity_noise) <br>[`M2.depth_bias`](types/depth_camera.md#rung-m2-depth_bias) · [`M2.wear`](types/depth_camera.md#rung-m2-wear) <br>[`M6.residual`](types/depth_camera.md#rung-m6-residual) |
| [`hyperspectral_camera`](types/hyperspectral_camera.md) <br>*no datasheet class* <br>A line-scan spectral camera over a belt. | 7 | — | 5 | [`M0.bands`](types/hyperspectral_camera.md#rung-m0-bands) <br>[`M1.band_widths`](types/hyperspectral_camera.md#rung-m1-band_widths) <br>[`M2.smile_keystone`](types/hyperspectral_camera.md#rung-m2-smile_keystone) <br>[`M3.pushbroom`](types/hyperspectral_camera.md#rung-m3-pushbroom) · [`M3.wear`](types/hyperspectral_camera.md#rung-m3-wear) |
| [`encoder`](types/encoder.md) <br>*no datasheet class* <br>An angle sensor on a shaft, such as a drive's rotor encoder. | 5 | — | 4 | [`M0.quantiser`](types/encoder.md#rung-m0-quantiser) <br>[`M1.noise_latency`](types/encoder.md#rung-m1-noise_latency) <br>[`M2.eccentricity`](types/encoder.md#rung-m2-eccentricity) · [`M2.wear`](types/encoder.md#rung-m2-wear) |
| [`cable`](types/cable.md) <br>*no datasheet class* <br>A cable: one or more insulated conductors carrying power, motor phases or a signal. | 11 | — | 4 | [`M0.ideal`](types/cable.md#rung-m0-ideal) <br>[`M1.resistance`](types/cable.md#rung-m1-resistance) <br>[`M2.inductance`](types/cable.md#rung-m2-inductance) · [`M2.heat`](types/cable.md#rung-m2-heat) |
| [`aruco_marker`](types/aruco_marker.md) <br>*no datasheet class* <br>A printed sheet carrying one or more ArUco markers rigidly. | 8 | — | 4 | [`M0.nominal`](types/aruco_marker.md#rung-m0-nominal) <br>[`M1.as_built`](types/aruco_marker.md#rung-m1-as_built) <br>[`M2.print_scale`](types/aruco_marker.md#rung-m2-print_scale) <br>[`M3.curl`](types/aruco_marker.md#rung-m3-curl) |
| **13 types** |   |   | **88** |   |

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

## Reading a model key

A model key is `M{rung}.{name}`. The rung (level) says how much physics it carries: the physics rungs M0 to M5 are the actuator layers of [robotparts](#name-robotparts), where the numbering started: M0 the ideal model, M1 the datasheet, M2 Coulomb and viscous friction, M3 state-dependent friction, M4 the drivetrain, M5 electrics and heat. Every other type climbs its own physics over the same rungs, from its simplest model at M0 (the ideal or nominal one). M6 is always the grey-box residual and M7 always the learned net. Several models can share a rung: they are variants of each other (e.g. `M2.ceiling_heat` and `M2.wear`; `M5.dcmotor`, `M5.envelope`, `M5.wear`); a variant named `wear` grows a parameter with use. Each model extends one base and needs everything its base needs. In code a model is a `Rung` record, looked up with `ladder.rung(key)`. Spec: [PEP 0004](../peps/0004-model-ladders-by-type.md).

## Projects the notes name

The ladders' notes say where a model or a name came from. These are the projects they name.

- <a id="name-cad2robot"></a>**Cad2Robot** ([cad2robot.com](https://cad2robot.com)): a pipeline from a robot's CAD to a MuJoCo simulation. Its exporter's motor and servo fields are aliases here.
- <a id="name-mujoco"></a>**MuJoCo** ([mujoco.org](https://mujoco.org)): the physics engine. Some models here are its own, as written (the servo's M5.dcmotor is its DC motor), and most packed names are that model's parameter arrays.
- <a id="name-robotparts"></a>**robotparts** ([robotparts.dev](https://robotparts.dev)): an open catalogue of robot parts. Its actuator models' layers are the physics rungs M0 to M5 here, its eight actuator models moved here as the servo's code (actuators/rungs/), and its registry keys ("the registry") and old user-part keys are canonical names or aliases.
- <a id="name-sim2real"></a>**sim2real** ([github.com/zacharyyamaoka/sim2real](https://github.com/zacharyyamaoka/sim2real)): the outer API on top of this stack: twins and their calibration. Its type cards were the first source of most ladders here, and its twin names are aliases.
- <a id="name-the-rack-twin"></a>**the rack twin**: a fitted model of one lab test rack, kept with robotparts' lab tools and never published. Only its structure is used here: its terms and equations, never its fitted values.
