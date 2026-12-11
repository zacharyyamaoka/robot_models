---
title: integrated_servo
toc_all_h1: true
---

> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py), its datasheet class, its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

**`integrated_servo`**: A joint in one housing: a motor, its drive, a reducer or none, and an encoder.

**14 models** on 8 rungs · 52 parameters across its models · 44 aliases · 7 packed names · 6 deployment-only names · folder `actuators/servo/` · datasheet class [`IntegratedServo`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/integrated_servo.py) (35 fields), whose typed fields model `M1.datasheet` states.

In code: `ladders()["integrated_servo"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../../peps/0004-model-ladders-by-type.md).
Types in the folders below this one: [`bldc_motor`](bldc_motor.md), [`foc_controller`](foc_controller.md), [`gearbox`](gearbox.md).
Projects the notes below name, and what they are: [Cad2Robot](../index.md#name-cad2robot), [MuJoCo](../index.md#name-mujoco), [robotparts](../index.md#name-robotparts), [sim2real](../index.md#name-sim2real), [the rack twin](../index.md#name-the-rack-twin).

# Parameters

The stock dataclass: `robot_models.actuators.servo.integrated_servo.IntegratedServo`, one SI number per field, None when a part's datasheet states none. Its fields are what model `M1.datasheet` reads when stated. The Source tab shows [`src/robot_models/actuators/servo/integrated_servo.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/integrated_servo.py) as written.

=== "Table"

    Every parameter the ladder holds, by the model that first reads it, with every model that reads it, and the line that defines it. — as a unit: dimensionless (a ratio or a count).

    | name | SI unit | shape | meaning | read by models | source |
    | --- | --- | --- | --- | --- | --- |
    | <a id="param-gear_ratio"></a>`gear_ratio` | — | scalar | Rotor turns per output turn, > 0: 10 for a 10:1 reducer. | [`M0.ideal`](#rung-m0-ideal), [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L26](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/integrated_servo.py#L26) |
    | <a id="param-output_inertia"></a>`output_inertia` | kg·m² | scalar | The part's own inertia about its axis, referred to the output (MuJoCo's armature). | [`M0.ideal`](#rung-m0-ideal), [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L32](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/integrated_servo.py#L32) |
    | <a id="param-peak_torque"></a>`peak_torque` | N·m | scalar | Peak (stall, max) torque at the output. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L42](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L42) |
    | <a id="param-rated_torque"></a>`rated_torque` | N·m | scalar | Continuous (rated) torque at the output. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L43](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L43) |
    | <a id="param-max_output_speed"></a>`max_output_speed` | rad/s | scalar | No-load (maximum) speed at the output. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L44](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L44) |
    | <a id="param-rated_speed"></a>`rated_speed` | rad/s | scalar | Speed at rated torque, at the output. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L45](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L45) |
    | <a id="param-rated_power"></a>`rated_power` | W | scalar | Continuous MECHANICAL output power, rated torque × rated speed; an electrical input power is not this. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L46](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L46) |
    | <a id="param-nominal_voltage"></a>`nominal_voltage` | V | scalar | Nominal supply voltage. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L50](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L50) |
    | <a id="param-voltage_min"></a>`voltage_min` | V | scalar | Lowest supply voltage the part is rated for. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L51](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L51) |
    | <a id="param-voltage_max"></a>`voltage_max` | V | scalar | Highest supply voltage the part is rated for. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L52](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L52) |
    | <a id="param-rated_phase_current"></a>`rated_phase_current` | A | scalar | Continuous phase current at rated torque (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L53](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L53) |
    | <a id="param-max_phase_current"></a>`max_phase_current` | A | scalar | Peak phase current, at peak torque (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L55](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L55) |
    | <a id="param-kv"></a>`kv` | rad/(s·V) | scalar | Velocity constant: no-load ROTOR speed per volt (line-to-line peak back-EMF). A geared part's source may state it at the output: say at='output'. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L57](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L57) |
    | <a id="param-kt"></a>`kt` | N·m/A | scalar | Torque constant: ROTOR torque per ampere of phase-current amplitude. A geared part's source may state it at the output: say at='output'. | [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual); when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain) | [L60](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L60) |
    | <a id="param-back_emf_constant"></a>`back_emf_constant` | V·s/rad | scalar | Line-to-line back-EMF per speed (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L62](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L62) |
    | <a id="param-resistance_line_to_line"></a>`resistance_line_to_line` | Ω | scalar | Winding resistance between two leads (line to line); a page's 'phase to phase' is this. | [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual); when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain) | [L64](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L64) |
    | <a id="param-inductance_line_to_line"></a>`inductance_line_to_line` | H | scalar | Winding inductance between two leads (line to line). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L66](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L66) |
    | <a id="param-pole_pairs"></a>`pole_pairs` | — | integer | Magnetic pole pairs. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L68](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L68) |
    | <a id="param-encoder_lines"></a>`encoder_lines` | — | integer | Encoder lines (pulses) per rotor turn (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L69](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L69) |
    | <a id="param-encoder_bits"></a>`encoder_bits` | — | integer | Encoder resolution in bits per rotor turn (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L71](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L71) |
    | <a id="param-mass"></a>`mass` | kg | scalar | Mass as sold, without optional accessories. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L75](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L75) |
    | <a id="param-rotor_inertia"></a>`rotor_inertia` | kg·m² | scalar | The rotor's moment of inertia on the INPUT (rotor) side. Read as output-side it is off by gear_ratio²; a source stating the reflected value says at='output'. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L76](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L76) |
    | <a id="param-coulomb_friction"></a>`coulomb_friction` | N·m | scalar | Coulomb friction torque at the output. | [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual); when stated: [`M1.datasheet`](#rung-m1-datasheet) | [L79](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L79) |
    | <a id="param-viscous_friction"></a>`viscous_friction` | N·m·s/rad | scalar | Viscous friction coefficient at the output. | [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual); when stated: [`M1.datasheet`](#rung-m1-datasheet) | [L80](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L80) |
    | <a id="param-torque_ripple"></a>`torque_ripple` | N·m | scalar | Amplitude of a rotor-periodic torque harmonic at the output (cogging); the note says which harmonic. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L81](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L81) |
    | <a id="param-outer_diameter"></a>`outer_diameter` | m | scalar | Largest diameter of a round housing. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L83](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L83) |
    | <a id="param-axial_length"></a>`axial_length` | m | scalar | Overall length of a round housing along its axis. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L84](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L84) |
    | <a id="param-flange_size"></a>`flange_size` | m | scalar | Square flange edge (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L85](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L85) |
    | <a id="param-body_length"></a>`body_length` | m | scalar | Body length behind the flange, without the shaft (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L86](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L86) |
    | <a id="param-shaft_diameter"></a>`shaft_diameter` | m | scalar | Output shaft diameter (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L88](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L88) |
    | <a id="param-backlash"></a>`backlash` | rad | scalar | Backlash at the output. | [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual); when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor) | [L27](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/integrated_servo.py#L27) |
    | <a id="param-efficiency"></a>`efficiency` | — | scalar | Reducer efficiency, power out over power in, at the source's operating point. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L28](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/integrated_servo.py#L28) |
    | <a id="param-gearbox_input_inertia"></a>`gearbox_input_inertia` | kg·m² | scalar | The reducer's inertia referred to its input shaft. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L30](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/integrated_servo.py#L30) |
    | <a id="param-max_axial_load"></a>`max_axial_load` | N | scalar | Largest axial load on the output (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L34](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/integrated_servo.py#L34) |
    | <a id="param-max_radial_load"></a>`max_radial_load` | N | scalar | Largest radial load on the output (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L35](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/integrated_servo.py#L35) |
    | <a id="param-breakaway_torque"></a>`breakaway_torque` | N·m | scalar | Static friction at the output: the torque that starts it moving from rest, the top of the Stribeck curve. | [`M3.stribeck`](#rung-m3-stribeck), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L59](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L59) |
    | <a id="param-stribeck_velocity"></a>`stribeck_velocity` | rad/s | scalar | Output speed over which friction falls from breakaway_torque to coulomb_friction. | [`M3.stribeck`](#rung-m3-stribeck), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L65](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L65) |
    | <a id="param-stribeck_exponent"></a>`stribeck_exponent` | — | scalar | Shape exponent of the Stribeck curve, how sharply friction falls with speed; 2 when absent. | when stated: [`M3.stribeck`](#rung-m3-stribeck), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L70](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L70) |
    | <a id="param-friction_load_coefficient"></a>`friction_load_coefficient` | — | scalar | Extra output friction per N·m of load torque the part transmits: Fc + μ·abs(τ_load). | [`M3.load`](#rung-m3-load) | [L75](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L75) |
    | <a id="param-sigma0"></a>`sigma0` | N·m/rad | scalar | LuGre bristle stiffness: output torque per radian of bristle deflection. | [`M3.lugre`](#rung-m3-lugre), [`M5.dcmotor`](#rung-m5-dcmotor) | [L80](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L80) |
    | <a id="param-sigma1"></a>`sigma1` | N·m·s/rad | scalar | LuGre bristle damping: output torque per rad/s of bristle deflection rate. | [`M3.lugre`](#rung-m3-lugre), [`M5.dcmotor`](#rung-m5-dcmotor) | [L85](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L85) |
    | <a id="param-friction_weakening"></a>`friction_weakening` | N·m·s/rad | scalar | How fast the static friction level falls with output speed, up to friction_weakening_limit. | [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L90](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L90) |
    | <a id="param-friction_weakening_limit"></a>`friction_weakening_limit` | rad/s | scalar | The output speed up to which the friction level keeps weakening. | [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L96](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L96) |
    | <a id="param-friction_capture"></a>`friction_capture` | N·m | scalar | The friction level that holds a slowed output until it has stayed slow for friction_capture_dwell. | [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L101](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L101) |
    | <a id="param-friction_capture_speed"></a>`friction_capture_speed` | rad/s | scalar | Below this output speed a joint counts as slow for capture. | [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L107](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L107) |
    | <a id="param-friction_capture_dwell"></a>`friction_capture_dwell` | s | scalar | How long a joint must stay slow before the static level returns. | [`M3.weakening_capture`](#rung-m3-weakening_capture), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L112](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L112) |
    | <a id="param-harmonics"></a>`harmonics` | N·m | list | Rotor-periodic torque harmonics at the output, a list of (rotor_harmonic, amplitude, phase): cogging and commutation ripple. | [`M4.ripple`](#rung-m4-ripple), [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual); when stated: [`M5.dcmotor`](#rung-m5-dcmotor) | [L121](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L121) |
    | <a id="param-torsional_stiffness"></a>`torsional_stiffness` | N·m/rad | scalar | Drivetrain stiffness at the output with the rotor held: output torque per radian of twist. | [`M4.drivetrain`](#rung-m4-drivetrain), [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L128](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L128) |
    | <a id="param-thermal_resistance"></a>`thermal_resistance` | K/W | scalar | Winding-to-ambient thermal resistance: winding temperature rise per watt of copper loss. | [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual); when stated: [`M5.dcmotor`](#rung-m5-dcmotor) | [L137](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L137) |
    | <a id="param-thermal_time_constant"></a>`thermal_time_constant` | s | scalar | Time constant of the winding temperature's first-order rise. | [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual); when stated: [`M5.dcmotor`](#rung-m5-dcmotor) | [L142](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L142) |
    | <a id="param-friction_growth"></a>`friction_growth` | N·m/h | scalar | How fast the friction level grows per deployment hour (seals, grease, bearings); on a Stribeck curve breakaway and Coulomb grow together. | [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L151](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L151) |
    | <a id="param-backlash_wear"></a>`backlash_wear` | rad/(N·m·rev) | scalar | How fast backlash opens per torque-weighted output revolution (Archard). | [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L157](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py#L157) |

=== "Source"

    ```python title="src/robot_models/actuators/servo/integrated_servo.py" linenums="22"
    --8<-- "src/robot_models/actuators/servo/integrated_servo.py:22:35"
    ```

    ```python title="src/robot_models/actuators/servo/bldc/bldc_motor.py" linenums="37"
    --8<-- "src/robot_models/actuators/servo/bldc/bldc_motor.py:37:88"
    ```

## Aliases

Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

| alias | canonical | unit | note |
| --- | --- | --- | --- |
| `armature_kg_m2` | [`output_inertia`](#param-output_inertia) | kg·m² *(canonical)* | As mounted: the whole axis' inertia at the output, the part's own plus what it drives; output_inertia is the part alone. |
| `backlash_arcmin` | [`backlash`](#param-backlash) | arcmin |   |
| `backlash_rad` | [`backlash`](#param-backlash) | rad *(canonical)* |   |
| `backlash_wear_rad_per_nm_rev` | [`backlash_wear`](#param-backlash_wear) | rad/(N·m·rev) *(canonical)* |   |
| `damping_nm_s_rad` | [`viscous_friction`](#param-viscous_friction) | N·m·s/rad *(canonical)* |   |
| `encoder_counts` | [`encoder_lines`](#param-encoder_lines) | dimensionless *(canonical)* | Counts per turn: 4 × lines on a quadrature encoder. |
| `friction_capture_dwell_s` | [`friction_capture_dwell`](#param-friction_capture_dwell) | s *(canonical)* |   |
| `friction_capture_nm` | [`friction_capture`](#param-friction_capture) | N·m *(canonical)* |   |
| `friction_capture_speed_rad_s` | [`friction_capture_speed`](#param-friction_capture_speed) | rad/s *(canonical)* |   |
| `friction_growth_nm_per_h` | [`friction_growth`](#param-friction_growth) | N·m/h *(canonical)* | It grows the rack twin's frictionloss, the static level: breakaway_torque and coulomb_friction together. |
| `friction_stribeck_drop_nm` | [`breakaway_torque`](#param-breakaway_torque) | N·m *(canonical)* | A difference, not a level: breakaway_torque − coulomb_friction. |
| `friction_stribeck_speed_rad_s` | [`stribeck_velocity`](#param-stribeck_velocity) | rad/s *(canonical)* | The twin's Stribeck exponent is fixed at 2. |
| `friction_weakening_limit_rad_s` | [`friction_weakening_limit`](#param-friction_weakening_limit) | rad/s *(canonical)* |   |
| `friction_weakening_nm_s_rad` | [`friction_weakening`](#param-friction_weakening) | N·m·s/rad *(canonical)* |   |
| `frictionloss_nm` | [`coulomb_friction`](#param-coulomb_friction) | N·m *(canonical)* | The rack twin's frictionloss is the static level: with no Stribeck term it is coulomb_friction; with one it is breakaway_torque, and coulomb_friction = frictionloss − friction_stribeck_drop. |
| `gear_stiffness_nm_rad` | [`torsional_stiffness`](#param-torsional_stiffness) | N·m/rad *(canonical)* | Fitted on a mounted unit: it includes the mount's compliance. |
| `kt_out_nm_a` | [`kt`](#param-kt) | N·m/A *(canonical)* | Output side: kt_out = kt × gear_ratio. |
| `length_mm` | [`axial_length`](#param-axial_length) | mm |   |
| `mass_kg` | [`mass`](#param-mass) | kg *(canonical)* |   |
| `max_effort_nm` | [`peak_torque`](#param-peak_torque) | N·m *(canonical)* | Cad2Robot's servo field: the effort limit it exports. |
| `max_speed` | [`max_output_speed`](#param-max_output_speed) | rad/s *(canonical)* | Old user-part key: may be a mechanical limit rather than the no-load speed. |
| `max_velocity_rad_s` | [`max_output_speed`](#param-max_output_speed) | rad/s *(canonical)* | Cad2Robot's servo field: the velocity limit it exports. |
| `noload_speed` | [`max_output_speed`](#param-max_output_speed) | rad/s *(canonical)* | Old user-part key: its unit is the part file's; check it before converting. |
| `noload_speed_rpm` | [`max_output_speed`](#param-max_output_speed) | rpm |   |
| `od_mm` | [`outer_diameter`](#param-outer_diameter) | mm |   |
| `peak_current_a` | [`max_phase_current`](#param-max_phase_current) | A *(canonical)* |   |
| `peak_phase_current` | [`max_phase_current`](#param-max_phase_current) | A *(canonical)* | The registry's driver key: what the integrated drive can deliver; the motor alone may take more. |
| `peak_torque_nm` | [`peak_torque`](#param-peak_torque) | N·m *(canonical)* |   |
| `phase_inductance` | [`inductance_line_to_line`](#param-inductance_line_to_line) | H *(canonical)* | Old user-part key: per phase is half of line to line on a wye winding. |
| `phase_inductance_h` | [`inductance_line_to_line`](#param-inductance_line_to_line) | H | Per phase (Cad2Robot's motor): half of line to line on a wye winding. |
| `phase_resistance` | [`resistance_line_to_line`](#param-resistance_line_to_line) | Ω *(canonical)* | Old user-part key: a 'phase to phase' value is line to line; a per-phase value is half of it on a wye winding. |
| `phase_resistance_ohm` | [`resistance_line_to_line`](#param-resistance_line_to_line) | Ω | Per phase (sim2real's servo, Cad2Robot's motor): line to line is twice it on a wye winding. |
| `rated_current_a` | [`rated_phase_current`](#param-rated_phase_current) | A *(canonical)* |   |
| `rated_power_w` | [`rated_power`](#param-rated_power) | W *(canonical)* |   |
| `rated_speed_rpm` | [`rated_speed`](#param-rated_speed) | rpm |   |
| `rated_torque_nm` | [`rated_torque`](#param-rated_torque) | N·m *(canonical)* |   |
| `resistance` | [`resistance_line_to_line`](#param-resistance_line_to_line) | Ω | M5.dcmotor's winding resistance as MuJoCo takes it, per phase as sim2real reads it (phase_resistance_ohm): line to line is twice it on a wye winding. |
| `ripple_harmonics` | [`harmonics`](#param-harmonics) | N·m *(canonical)* |   |
| `ripple_rotor_per_output` | [`gear_ratio`](#param-gear_ratio) | dimensionless *(canonical)* | The ripple's rotor turns per output turn: the gear ratio as the twin's ripple reads it. |
| `rotor_inertia_kg_m2` | [`rotor_inertia`](#param-rotor_inertia) | kg·m² *(canonical)* |   |
| `sigma2` | [`viscous_friction`](#param-viscous_friction) | N·m·s/rad *(canonical)* | LuGre's own symbol (M3.lugre) for the same viscous coefficient. |
| `torque_coefficient` | [`kt`](#param-kt) | N·m/A *(canonical)* | Catalogue part key: check RMS against peak amperes (kt is per peak ampere). |
| `torque_constant` | [`kt`](#param-kt) | N·m/A *(canonical)* | Old user-part key: a geared part's source may state it at the output (kt × gear_ratio). |
| `voltage_v` | [`nominal_voltage`](#param-nominal_voltage) | V *(canonical)* |   |

## Packed names

Names for one array that carries several of these parameters; never read as one parameter.

| packed name | carries | order | note |
| --- | --- | --- | --- |
| `cogging` | [`harmonics`](#param-harmonics) | at least these; entry order not stated | M5.dcmotor's MuJoCo array (unit mujoco), 3 numbers: one cogging harmonic (harmonic, amplitude, phase) in MuJoCo's order, unverified here. |
| `inductance` | [`inductance_line_to_line`](#param-inductance_line_to_line) | at least these; entry order not stated | M5.dcmotor's MuJoCo array (unit mujoco), 2 numbers; per phase or line to line is MuJoCo's convention, unverified here. |
| `lugre` | [`sigma0`](#param-sigma0), [`sigma1`](#param-sigma1) | at least these; entry order not stated | M5.dcmotor's MuJoCo array (unit mujoco), 5 numbers: the M3.lugre terms in MuJoCo's order, unverified here. |
| `motorconst` | [`kt`](#param-kt) | at least these; entry order not stated | M5.dcmotor's MuJoCo array (unit mujoco), 2 numbers: sim2real reads the torque constant from it at the OUTPUT (kt × gear_ratio, unless the actuator's gear carries the ratio); the other entry is MuJoCo's, unverified here. |
| `nominal` | [`nominal_voltage`](#param-nominal_voltage) | at least these; entry order not stated | M5.dcmotor's MuJoCo array (unit mujoco), 3 numbers of nominal ratings; the other entries are MuJoCo's, unverified here. |
| `thermal` | [`thermal_resistance`](#param-thermal_resistance), [`thermal_time_constant`](#param-thermal_time_constant) | at least these; entry order not stated | M5.dcmotor's MuJoCo array (unit mujoco), 6 numbers; the rest and the order are MuJoCo's, unverified here. |
| `thermal_r_c` | [`thermal_resistance`](#param-thermal_resistance), [`thermal_time_constant`](#param-thermal_time_constant) | its full entry order | The rack twin's (K/W, s) pair. Its thermal model fits a Foster network of one or two poles; with two, thermal_resistance = ΣR_k and no single time constant holds. |

## Deployment-only names

Names some model reads that are not the type's own: a deployment sets them, or the mount gives them.

- *assembly*: a property of where the part is mounted (the station's gravity, a base frame): the description's.
- *config*: a setting a deployment writes (a gain, a cap, a rate): read from its config, never fitted to the type.

| name | role | where it belongs |
| --- | --- | --- |
| `controller` | config | M5.dcmotor's MuJoCo controller array: the drive's control settings. |
| `gravity_nm` | assembly | The station's gravity torque on the joint: the description's. |
| `kd_nm_s_rad` | config | The drive's velocity gain: the deployment's config. |
| `kp_nm_rad` | config | The drive's position gain: the deployment's config. |
| `max_current_a` | config | The drive's current limit: the deployment's config. |
| `saturation` | config | M5.dcmotor's MuJoCo saturation array: the drive's ceilings. |

# Models

A model key is `M{rung}.{name}`: the rung (M0 to M7) says how much physics it carries, and models on the same rung are variants of each other. Every model reads the parameters of everything below it on its chain.

```mermaid
flowchart BT
  M0_ideal["M0.ideal<br/>The ideal actuator: the<br/>stated inertia and<br/>ratio, no losses"]
  M1_datasheet["M1.datasheet<br/>The datasheet: the<br/>stated values, nothing<br/>fitted"]
  M2_coulomb_viscous["M2.coulomb_viscous<br/>Coulomb and viscous<br/>friction, fitted"]
  M3_stribeck["M3.stribeck<br/>Stribeck friction:<br/>breakaway falling to<br/>Coulomb with speed"]
  M3_load["M3.load<br/>Friction that grows with<br/>the transmitted load"]
  M3_lugre["M3.lugre<br/>LuGre dynamic friction"]
  M3_weakening_capture["M3.weakening_capture<br/>Stribeck with weakening<br/>and a capture level at<br/>rest"]
  M4_ripple["M4.ripple<br/>Rotor ripple on Coulomb<br/>and viscous friction"]
  M4_drivetrain["M4.drivetrain<br/>The drivetrain: ripple,<br/>backlash and compliance<br/>on the full friction<br/>model"]
  M5_dcmotor["M5.dcmotor<br/>MuJoCo's DC motor:<br/>electrics, heat, cogging<br/>and LuGre friction"]
  M5_envelope["M5.envelope<br/>The drive's ceiling, the<br/>motor's electrics and<br/>heat on the drivetrain"]
  M5_wear["M5.wear<br/>Wear: friction grows<br/>with hours, backlash<br/>opens with load"]
  M6_residual{{"M6.residual<br/>Grey-box residual on<br/>M5.wear"}}
  M7_learned(["M7.learned<br/>Black-box network"])
  M0_ideal --> M1_datasheet
  M1_datasheet --> M2_coulomb_viscous
  M2_coulomb_viscous --> M3_stribeck
  M2_coulomb_viscous --> M3_load
  M3_stribeck --> M3_lugre
  M3_stribeck --> M3_weakening_capture
  M2_coulomb_viscous --> M4_ripple
  M3_weakening_capture --> M4_drivetrain
  M3_lugre --> M5_dcmotor
  M4_drivetrain --> M5_envelope
  M5_envelope --> M5_wear
  M5_wear --> M6_residual
  subgraph S_foc_controller ["foc_controller (another type)"]
    T_foc_controller__M1_delay_loop["M1.delay_loop<br/>Transport delay, a<br/>first-order current loop<br/>and its torque scale"]
    T_foc_controller__M2_ceiling_heat["M2.ceiling_heat<br/>Voltage ceiling and<br/>board heating"]
  end
  T_foc_controller__M1_delay_loop -.->|composed into| M4_drivetrain
  T_foc_controller__M2_ceiling_heat -.->|composed into| M5_envelope
  M6_residual ~~~ M7_learned
  classDef physics fill:#e8f1fb,stroke:#2f6aa3,color:#10243a
  classDef wear fill:#e8f1fb,stroke:#2f6aa3,color:#10243a,stroke-dasharray:6 3
  classDef residual fill:#fdf0dc,stroke:#b06a00,color:#3a2400
  classDef learned fill:#f1e6fb,stroke:#7a3db3,color:#2a1040
  classDef other fill:#f2f2f2,stroke:#8a8a8a,color:#222222
  classDef frame fill:#fafafa,stroke:#8a8a8a,color:#222222,stroke-dasharray:3 3
  class M0_ideal,M1_datasheet,M2_coulomb_viscous,M3_stribeck,M3_load,M3_lugre,M3_weakening_capture,M4_ripple,M4_drivetrain,M5_dcmotor,M5_envelope physics
  class M5_wear wear
  class M6_residual residual
  class M7_learned learned
  class T_foc_controller__M1_delay_loop,T_foc_controller__M2_ceiling_heat other
  class S_foc_controller frame
```

Read it bottom up: each solid arrow runs from a model's base to the model that extends it, and a model needs everything below it on its own chain (its fallback). Models on the same rung (the same M number) are variants of each other. Blue box: a physics model; dashed blue box: a wear variant (a parameter that grows with use); amber hexagon: the grey-box residual (M6) on a physics model; purple rounded box: the learned net (M7), which extends no model; grey box in a frame: another type's model, its dashed arrow into the model that composes it.

| rung | model | parameters | adds | runs code |
| --- | --- | ---: | --- | --- |
| M0 | [`M0.ideal`](#rung-m0-ideal) The ideal actuator: the stated inertia and ratio, no losses | 2 | `output_inertia`, `gear_ratio` | **yes**: [`joint_models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/joint_models.py) |
| M1 | [`M1.datasheet`](#rung-m1-datasheet) The datasheet: the stated values, nothing fitted | 35 (2 needed + 33 when stated) | — (+33 when stated) | **yes**: [`joint_models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/joint_models.py) |
| M2 | [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) Coulomb and viscous friction, fitted | 35 (4 needed + 31 when stated) | `coulomb_friction`, `viscous_friction` | **yes**: [`joint_models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/joint_models.py) |
| M3 | [`M3.stribeck`](#rung-m3-stribeck) Stribeck friction: breakaway falling to Coulomb with speed | 38 (6 needed + 32 when stated) | `breakaway_torque`, `stribeck_velocity` (+1 when stated) | **yes**: [`joint_models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/joint_models.py) |
| M3 | [`M3.load`](#rung-m3-load) Friction that grows with the transmitted load | 36 (5 needed + 31 when stated) | `friction_load_coefficient` | **yes**: [`joint_models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/joint_models.py) |
| M3 | [`M3.lugre`](#rung-m3-lugre) LuGre dynamic friction | 40 (8 needed + 32 when stated) | `sigma0`, `sigma1` | **yes**: [`joint_models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/joint_models.py) |
| M3 | [`M3.weakening_capture`](#rung-m3-weakening_capture) Stribeck with weakening and a capture level at rest | 43 (11 needed + 32 when stated) | `friction_weakening`, `friction_weakening_limit`, `friction_capture`, `friction_capture_speed`, `friction_capture_dwell` | no |
| M4 | [`M4.ripple`](#rung-m4-ripple) Rotor ripple on Coulomb and viscous friction | 36 (5 needed + 31 when stated) | `harmonics` | **yes**: [`joint_models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/joint_models.py) |
| M4 | [`M4.drivetrain`](#rung-m4-drivetrain) The drivetrain: ripple, backlash and compliance on the full friction model | 45 (14 needed + 31 when stated) | `harmonics`, `backlash`, `torsional_stiffness` | no |
| M5 | [`M5.dcmotor`](#rung-m5-dcmotor) MuJoCo's DC motor: electrics, heat, cogging and LuGre friction | 43 (10 needed + 33 when stated) | `kt`, `resistance_line_to_line` (+3 when stated) | **yes**: [`mujoco_world.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/mujoco_world.py) |
| M5 | [`M5.envelope`](#rung-m5-envelope) The drive's ceiling, the motor's electrics and heat on the drivetrain | 47 (18 needed + 29 when stated) | `kt`, `resistance_line_to_line`, `thermal_resistance`, `thermal_time_constant` | no |
| M5 | [`M5.wear`](#rung-m5-wear) Wear: friction grows with hours, backlash opens with load | 49 (20 needed + 29 when stated) | `friction_growth`, `backlash_wear` | no |
| M6 | [`M6.residual`](#rung-m6-residual) Grey-box residual on M5.wear | 49 (20 needed + 29 when stated; plus the residual's weights, not counted) | — | no |
| M7 | [`M7.learned`](#rung-m7-learned) Black-box network | 0 (named; the net's weights are not counted) | — | no |

**About this ladder**, from the docstring of its [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/ladder.py):

Spec: PEP 0004 §5.2 and §6.1 (docs/peps/0004-model-ladders-by-type.md).

The ladder climbs the way a joint's torque model grows:

- M0 and M1 state the part (its inertia and ratio, then every datasheet field) and fit nothing.
- M2 to M3 are friction, from Coulomb and viscous through Stribeck, load, LuGre, and weakening with a capture level.
- M4 adds the drivetrain, rotor ripple, backlash and compliance, and composes the drive's own delay loop.
- M5 is the electrics and heat (MuJoCo's DC motor, and the drive's ceiling) and the wear that grows with use.
- M6 is a learned residual on the wear model and M7 a black-box network.

Torques, speeds and inertias are at the OUTPUT, after the reducer, as `IntegratedServo`'s parameters hold them; kt,
kv and rotor_inertia stay on the rotor. Every name below is a canonical one: sim2real's twin names, the registry's
keys and the exporter's fields are aliases (a unit never appears in a canonical name), and MuJoCo's arrays are packed
names. What a deployment sets (gains, current limit) is `deployment`, never a model's parameter.

Stepping (PEP 0008): a firmware twin pushes on a joint, torque in and motion out. `model.joint_model()` puts a model's
resisting torque on its own inertia (`robot_models.actuators.servo.joint_models`); M0.ideal, M1.datasheet,
M2.coulomb_viscous, M3.stribeck, M3.load, M3.lugre and M4.ripple step. M5.dcmotor cannot step here: it is MuJoCo's own
electrics with no reference physics, so it runs as a joint of a `robot_models.mujoco_world.MujocoWorld`.
M3.weakening_capture, M4.drivetrain, M5.envelope, M5.wear, M6 and M7 declare their equations but carry no reference
physics in this package, so they raise `NotSteppable` rather than fake a step.

## M0.ideal — The ideal actuator: the stated inertia and ratio, no losses { #rung-m0-ideal }

=== "Equation"

    ```text
    tau_r = 0; armature = output_inertia
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/ladder.py" linenums="181"
    --8<-- "src/robot_models/actuators/servo/ladder.py:181:190"
    ```

- **Parameters**: 2
- **Needs (new over its base)**: `output_inertia`, `gear_ratio`
- **Reads when stated**: —
- **Base**: none: the root of the ladder
- **Fallback chain**: [`M0.ideal`](#rung-m0-ideal)
- **Code folder**: [`actuators/rungs/ideal`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/rungs/ideal/README.md)
- **Runs code**: **yes**: [`actuators/servo/joint_models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/joint_models.py), a steppable joint (`model.joint_model()`); its fit: `fit_ideal` in `actuators/servo/fit.py`
- **References**:
    - **SICILIANO_2009**: Siciliano, Sciavicco, Villani, Oriolo (2009). Robotics: Modelling, Planning and Control. Springer. [doi:10.1007/978-1-84628-642-1](https://doi.org/10.1007/978-1-84628-642-1) (book). What the model uses: rigid-body joint dynamics and reflected inertia
    - **MUJOCO_ARMATURE**: MuJoCo (2026). XML reference: joint armature. [https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-joint-armature](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-joint-armature) (doc). What the model uses: the rotor's inertia reflected through the gear, as the simulator takes it

## M1.datasheet — The datasheet: the stated values, nothing fitted { #rung-m1-datasheet }

*States every IntegratedServo field and needs none beyond M0 (robotparts' M1: required false).*

=== "Equation"

    ```text
    tau_r = coulomb_friction·sign(v) + viscous_friction·v when stated; armature
    = output_inertia, or gear_ratio²·(rotor_inertia + gearbox_input_inertia)
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/ladder.py" linenums="191"
    --8<-- "src/robot_models/actuators/servo/ladder.py:191:202"
    ```

- **Parameters**: 35 (2 needed + 33 when stated)
- **Needs (new over its base)**: —
- **Reads when stated**: every `IntegratedServo` field its base does not hold (33 names; see [Parameters](#parameters))
- **Base**: [`M0.ideal`](#rung-m0-ideal)
- **Fallback chain**: [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Code folder**: [`actuators/rungs/datasheet`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/rungs/datasheet/README.md)
- **Runs code**: **yes**: [`actuators/servo/joint_models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/joint_models.py), a steppable joint (`model.joint_model()`); its fit: `fit_datasheet` in `actuators/servo/fit.py`
- **References**:
    - **ARMSTRONG_1994**: Armstrong-Hélouvry, Dupont, Canudas de Wit (1994). A survey of models, analysis tools and compensation methods for the control of machines with friction. Automatica. [doi:10.1016/0005-1098(94)90209-7](https://doi.org/10.1016/0005-1098%2894%2990209-7). What the model uses: Coulomb, viscous and Stribeck friction
    - **MUJOCO_ARMATURE**: MuJoCo (2026). XML reference: joint armature. [https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-joint-armature](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-joint-armature) (doc). What the model uses: the rotor's inertia reflected through the gear, as the simulator takes it

## M2.coulomb_viscous — Coulomb and viscous friction, fitted { #rung-m2-coulomb_viscous }

=== "Equation"

    ```text
    tau_r = coulomb_friction·sign(v) + viscous_friction·v
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/ladder.py" linenums="203"
    --8<-- "src/robot_models/actuators/servo/ladder.py:203:212"
    ```

- **Parameters**: 35 (4 needed + 31 when stated)
- **Needs (new over its base)**: `coulomb_friction`, `viscous_friction`
- **Reads when stated**: —
- **Base**: [`M1.datasheet`](#rung-m1-datasheet)
- **Fallback chain**: [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Code folder**: [`actuators/rungs/coulomb_viscous`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/rungs/coulomb_viscous/README.md)
- **Runs code**: **yes**: [`actuators/servo/joint_models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/joint_models.py), a steppable joint (`model.joint_model()`); its fit: `fit_coulomb_viscous` in `actuators/servo/fit.py`
- **References**:
    - **ARMSTRONG_1994**: Armstrong-Hélouvry, Dupont, Canudas de Wit (1994). A survey of models, analysis tools and compensation methods for the control of machines with friction. Automatica. [doi:10.1016/0005-1098(94)90209-7](https://doi.org/10.1016/0005-1098%2894%2990209-7). What the model uses: Coulomb, viscous and Stribeck friction
    - **OLSSON_1998**: Olsson, Åström, Canudas de Wit, Gäfvert, Lischinsky (1998). Friction models and friction compensation. European Journal of Control. [doi:10.1016/S0947-3580(98)70113-X](https://doi.org/10.1016/S0947-3580%2898%2970113-X). What the model uses: static friction models from Coulomb + viscous to Stribeck

## M3.stribeck — Stribeck friction: breakaway falling to Coulomb with speed { #rung-m3-stribeck }

Variants on rung M3: [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture).

=== "Equation"

    ```text
    tau_r = (coulomb_friction + (breakaway_torque −
    coulomb_friction)·exp(−(|v|/stribeck_velocity)^stribeck_exponent))·sign(v) +
    viscous_friction·v
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/ladder.py" linenums="213"
    --8<-- "src/robot_models/actuators/servo/ladder.py:213:224"
    ```

- **Parameters**: 38 (6 needed + 32 when stated)
- **Needs (new over its base)**: `breakaway_torque`, `stribeck_velocity`
- **Reads when stated**: `stribeck_exponent`
- **Base**: [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous)
- **Fallback chain**: [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Code folder**: [`actuators/rungs/stribeck`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/rungs/stribeck/README.md)
- **Runs code**: **yes**: [`actuators/servo/joint_models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/joint_models.py), a steppable joint (`model.joint_model()`); its fit: `fit_stribeck` in `actuators/servo/fit.py`
- **References**:
    - **ARMSTRONG_1994**: Armstrong-Hélouvry, Dupont, Canudas de Wit (1994). A survey of models, analysis tools and compensation methods for the control of machines with friction. Automatica. [doi:10.1016/0005-1098(94)90209-7](https://doi.org/10.1016/0005-1098%2894%2990209-7). What the model uses: Coulomb, viscous and Stribeck friction
    - **OLSSON_1998**: Olsson, Åström, Canudas de Wit, Gäfvert, Lischinsky (1998). Friction models and friction compensation. European Journal of Control. [doi:10.1016/S0947-3580(98)70113-X](https://doi.org/10.1016/S0947-3580%2898%2970113-X). What the model uses: static friction models from Coulomb + viscous to Stribeck

## M3.load — Friction that grows with the transmitted load { #rung-m3-load }

Variants on rung M3: [`M3.stribeck`](#rung-m3-stribeck), [`M3.lugre`](#rung-m3-lugre), [`M3.weakening_capture`](#rung-m3-weakening_capture).

=== "Equation"

    ```text
    tau_r = (coulomb_friction + friction_load_coefficient·|tau_load|)·sign(v) +
    viscous_friction·v
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/ladder.py" linenums="225"
    --8<-- "src/robot_models/actuators/servo/ladder.py:225:235"
    ```

- **Parameters**: 36 (5 needed + 31 when stated)
- **Needs (new over its base)**: `friction_load_coefficient`
- **Reads when stated**: —
- **Base**: [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous)
- **Fallback chain**: [`M3.load`](#rung-m3-load) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Code folder**: [`actuators/rungs/load`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/rungs/load/README.md)
- **Runs code**: **yes**: [`actuators/servo/joint_models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/joint_models.py), a steppable joint (`model.joint_model()`)
- **References**:
    - **KIRCANSKI_1997**: Kircanski, Goldenberg (1997). An experimental study of nonlinear stiffness, hysteresis, and friction effects in robot joints with harmonic drives and torque sensors. The International Journal of Robotics Research. [doi:10.1177/027836499701600207](https://doi.org/10.1177/027836499701600207). What the model uses: load-dependent friction and torsional stiffness measured in a joint
    - **OLSSON_1998**: Olsson, Åström, Canudas de Wit, Gäfvert, Lischinsky (1998). Friction models and friction compensation. European Journal of Control. [doi:10.1016/S0947-3580(98)70113-X](https://doi.org/10.1016/S0947-3580%2898%2970113-X). What the model uses: static friction models from Coulomb + viscous to Stribeck

## M3.lugre — LuGre dynamic friction { #rung-m3-lugre }

Variants on rung M3: [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.weakening_capture`](#rung-m3-weakening_capture).

=== "Equation"

    ```text
    dz/dt = v − sigma0·|v|·z/g(v), g(v) the Stribeck level of M3.stribeck; tau_r
    = sigma0·z + sigma1·dz/dt + viscous_friction·v (LuGre's sigma2)
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/ladder.py" linenums="236"
    --8<-- "src/robot_models/actuators/servo/ladder.py:236:247"
    ```

- **Parameters**: 40 (8 needed + 32 when stated)
- **Needs (new over its base)**: `sigma0`, `sigma1`
- **Reads when stated**: —
- **Base**: [`M3.stribeck`](#rung-m3-stribeck)
- **Fallback chain**: [`M3.lugre`](#rung-m3-lugre) → [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Code folder**: [`actuators/rungs/lugre`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/rungs/lugre/README.md)
- **Runs code**: **yes**: [`actuators/servo/joint_models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/joint_models.py), a steppable joint (`model.joint_model()`)
- **References**:
    - **CANUDAS_1995**: Canudas de Wit, Olsson, Åström, Lischinsky (1995). A new model for control of systems with friction. IEEE Transactions on Automatic Control. [doi:10.1109/9.376053](https://doi.org/10.1109/9.376053). What the model uses: LuGre: the dynamic friction model robotparts' M3.lugre is

## M3.weakening_capture — Stribeck with weakening and a capture level at rest { #rung-m3-weakening_capture }

*sim2real's servo M3, the rack twin's friction: its structure only, the twin is never published.*

Variants on rung M3: [`M3.stribeck`](#rung-m3-stribeck), [`M3.load`](#rung-m3-load), [`M3.lugre`](#rung-m3-lugre).

=== "Equation"

    ```text
    level(v) = breakaway_torque − friction_weakening·min(|v|,
    friction_weakening_limit) − (breakaway_torque − coulomb_friction)·(1 −
    exp(−(|v|/stribeck_velocity)²)); friction_capture holds below
    friction_capture_speed until friction_capture_dwell has passed
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/ladder.py" linenums="248"
    --8<-- "src/robot_models/actuators/servo/ladder.py:248:269"
    ```

- **Parameters**: 43 (11 needed + 32 when stated)
- **Needs (new over its base)**: `friction_weakening`, `friction_weakening_limit`, `friction_capture`, `friction_capture_speed`, `friction_capture_dwell`
- **Reads when stated**: —
- **Base**: [`M3.stribeck`](#rung-m3-stribeck)
- **Fallback chain**: [`M3.weakening_capture`](#rung-m3-weakening_capture) → [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **ARMSTRONG_1994**: Armstrong-Hélouvry, Dupont, Canudas de Wit (1994). A survey of models, analysis tools and compensation methods for the control of machines with friction. Automatica. [doi:10.1016/0005-1098(94)90209-7](https://doi.org/10.1016/0005-1098%2894%2990209-7). What the model uses: Coulomb, viscous and Stribeck friction
    - **CANUDAS_1995**: Canudas de Wit, Olsson, Åström, Lischinsky (1995). A new model for control of systems with friction. IEEE Transactions on Automatic Control. [doi:10.1109/9.376053](https://doi.org/10.1109/9.376053). What the model uses: LuGre: the dynamic friction model robotparts' M3.lugre is

## M4.ripple — Rotor ripple on Coulomb and viscous friction { #rung-m4-ripple }

Variants on rung M4: [`M4.drivetrain`](#rung-m4-drivetrain).

=== "Equation"

    ```text
    tau_r = Σ_k amplitude_k·sin(rotor_harmonic_k·gear_ratio·θ + phase_k) +
    coulomb_friction·sign(v) + viscous_friction·v
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/ladder.py" linenums="270"
    --8<-- "src/robot_models/actuators/servo/ladder.py:270:280"
    ```

- **Parameters**: 36 (5 needed + 31 when stated)
- **Needs (new over its base)**: `harmonics`
- **Reads when stated**: —
- **Base**: [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous)
- **Fallback chain**: [`M4.ripple`](#rung-m4-ripple) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Code folder**: [`actuators/rungs/ripple`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/rungs/ripple/README.md)
- **Runs code**: **yes**: [`actuators/servo/joint_models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/joint_models.py), a steppable joint (`model.joint_model()`)
- **References**:
    - **JAHNS_1996**: Jahns, Soong (1996). Pulsating torque minimization techniques for permanent magnet AC motor drives—a review. IEEE Transactions on Industrial Electronics. [doi:10.1109/41.491356](https://doi.org/10.1109/41.491356). What the model uses: cogging and commutation ripple as rotor harmonics

## M4.drivetrain — The drivetrain: ripple, backlash and compliance on the full friction model { #rung-m4-drivetrain }

*sim2real's servo M4, the rack twin (today's model), less its heat: that is M5.envelope's.*

Variants on rung M4: [`M4.ripple`](#rung-m4-ripple).

=== "Equation"

    ```text
    output_inertia·q̈ = tau_drive − tau_r; tau_r = level(v)·sign(v) +
    viscous_friction·v + the harmonics; the output across a backlash gap and
    torsional_stiffness; tau_drive from foc_controller M1.delay_loop
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/ladder.py" linenums="281"
    --8<-- "src/robot_models/actuators/servo/ladder.py:281:293"
    ```

- **Parameters**: 45 (14 needed + 31 when stated)
- **Needs (new over its base)**: `harmonics`, `backlash`, `torsional_stiffness`
- **Reads when stated**: —
- **Base**: [`M3.weakening_capture`](#rung-m3-weakening_capture)
- **Fallback chain**: [`M4.drivetrain`](#rung-m4-drivetrain) → [`M3.weakening_capture`](#rung-m3-weakening_capture) → [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Composes**: [`foc_controller` `M1.delay_loop`](foc_controller.md#rung-m1-delay_loop)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **JAHNS_1996**: Jahns, Soong (1996). Pulsating torque minimization techniques for permanent magnet AC motor drives—a review. IEEE Transactions on Industrial Electronics. [doi:10.1109/41.491356](https://doi.org/10.1109/41.491356). What the model uses: cogging and commutation ripple as rotor harmonics
    - **NORDIN_2002**: Nordin, Gutman (2002). Controlling mechanical systems with backlash—a survey. Automatica. [doi:10.1016/S0005-1098(02)00047-X](https://doi.org/10.1016/S0005-1098%2802%2900047-X). What the model uses: dead-zone backlash between motor and load
    - **TUTTLE_1996**: Tuttle, Seering (1996). A nonlinear model of a harmonic drive gear transmission. IEEE Transactions on Robotics and Automation. [doi:10.1109/70.499819](https://doi.org/10.1109/70.499819). What the model uses: a gear's compliance, friction and kinematic error
    - **KRISHNAN_2010**: Krishnan (2010). Permanent Magnet Synchronous and Brushless DC Motor Drives. CRC Press. [doi:10.1201/9781420014235](https://doi.org/10.1201/9781420014235) (book). What the model uses: field-oriented current loops of PM drives

## M5.dcmotor — MuJoCo's DC motor: electrics, heat, cogging and LuGre friction { #rung-m5-dcmotor }

*robotparts' model: its terms are MuJoCo's arrays (the packed names); motorconst and resistance required, the rest optional, as its model.json marks them.*

Variants on rung M5: [`M5.envelope`](#rung-m5-envelope), [`M5.wear`](#rung-m5-wear).

=== "Equation"

    ```text
    MuJoCo's own: mjDYN_DCMOTOR (electrical dynamics), mjGAIN_DCMOTOR (K or
    K/R), mjBIAS_DCMOTOR (back-EMF, cogging, LuGre friction)
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/ladder.py" linenums="294"
    --8<-- "src/robot_models/actuators/servo/ladder.py:294:307"
    ```

- **Parameters**: 43 (10 needed + 33 when stated)
- **Needs (new over its base)**: `kt`, `resistance_line_to_line`
- **Reads when stated**: `harmonics`, `thermal_resistance`, `thermal_time_constant`
- **Base**: [`M3.lugre`](#rung-m3-lugre)
- **Fallback chain**: [`M5.dcmotor`](#rung-m5-dcmotor) → [`M3.lugre`](#rung-m3-lugre) → [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Code folder**: [`actuators/rungs/dcmotor`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/rungs/dcmotor/README.md)
- **Runs code**: **yes**: [`mujoco_world.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/mujoco_world.py), MuJoCo's own DC motor, as a joint of a `MujocoWorld` (the mujoco extra)
- **References**:
    - **KRAUSE_2013**: Krause, Wasynczuk, Sudhoff, Pekarek (2013). Analysis of Electric Machinery and Drive Systems, 3rd ed. Wiley-IEEE Press. [doi:10.1002/9781118524336](https://doi.org/10.1002/9781118524336) (book). What the model uses: the PM machine's electrical model: R, L, back-EMF, the voltage ceiling
    - **MUJOCO_DCMOTOR**: MuJoCo (2026). XML reference: the dcmotor actuator. [https://mujoco.readthedocs.io/en/stable/XMLreference.html#actuator-dcmotor](https://mujoco.readthedocs.io/en/stable/XMLreference.html#actuator-dcmotor) (doc). What the model uses: robotparts' M5.dcmotor: electrics, heat, cogging and LuGre as MuJoCo takes them

## M5.envelope — The drive's ceiling, the motor's electrics and heat on the drivetrain { #rung-m5-envelope }

*sim2real's servo M5 (the envelope ladder): the rack twin plus the drive's ceiling and the motor's electrics; the heat the twin carries at its M4 sits here, robotparts' layer 5.*

Variants on rung M5: [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear).

=== "Equation"

    ```text
    kt_out = kt·gear_ratio, R = resistance_line_to_line/2 per phase: motoring
    torque ≤ kt_out·(voltage_available − |v|·kt_out/1.5)/R; any torque ≤
    kt_out·I_max (the deployment's current cap); winding rise ΔT over ambient:
    thermal_time_constant·dΔT/dt = thermal_resistance·1.5·i²R − ΔT (the three
    phases' copper loss, i the phase-current amplitude)
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/ladder.py" linenums="308"
    --8<-- "src/robot_models/actuators/servo/ladder.py:308:325"
    ```

- **Parameters**: 47 (18 needed + 29 when stated)
- **Needs (new over its base)**: `kt`, `resistance_line_to_line`, `thermal_resistance`, `thermal_time_constant`
- **Reads when stated**: —
- **Base**: [`M4.drivetrain`](#rung-m4-drivetrain)
- **Fallback chain**: [`M5.envelope`](#rung-m5-envelope) → [`M4.drivetrain`](#rung-m4-drivetrain) → [`M3.weakening_capture`](#rung-m3-weakening_capture) → [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Composes**: [`foc_controller` `M2.ceiling_heat`](foc_controller.md#rung-m2-ceiling_heat)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **KRAUSE_2013**: Krause, Wasynczuk, Sudhoff, Pekarek (2013). Analysis of Electric Machinery and Drive Systems, 3rd ed. Wiley-IEEE Press. [doi:10.1002/9781118524336](https://doi.org/10.1002/9781118524336) (book). What the model uses: the PM machine's electrical model: R, L, back-EMF, the voltage ceiling
    - **KRISHNAN_2010**: Krishnan (2010). Permanent Magnet Synchronous and Brushless DC Motor Drives. CRC Press. [doi:10.1201/9781420014235](https://doi.org/10.1201/9781420014235) (book). What the model uses: field-oriented current loops of PM drives
    - **MUJOCO_DCMOTOR**: MuJoCo (2026). XML reference: the dcmotor actuator. [https://mujoco.readthedocs.io/en/stable/XMLreference.html#actuator-dcmotor](https://mujoco.readthedocs.io/en/stable/XMLreference.html#actuator-dcmotor) (doc). What the model uses: robotparts' M5.dcmotor: electrics, heat, cogging and LuGre as MuJoCo takes them

## M5.wear — Wear: friction grows with hours, backlash opens with load { #rung-m5-wear }

Variants on rung M5: [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.envelope`](#rung-m5-envelope).

=== "Equation"

    ```text
    backlash(u) = backlash + backlash_wear·Σ|τ|·Δrev; breakaway_torque and
    coulomb_friction both grow by friction_growth·h (the Stribeck drop stays)
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/ladder.py" linenums="326"
    --8<-- "src/robot_models/actuators/servo/ladder.py:326:343"
    ```

- **Parameters**: 49 (20 needed + 29 when stated)
- **Needs (new over its base)**: `friction_growth`, `backlash_wear`
- **Reads when stated**: —
- **Base**: [`M5.envelope`](#rung-m5-envelope)
- **Fallback chain**: [`M5.wear`](#rung-m5-wear) → [`M5.envelope`](#rung-m5-envelope) → [`M4.drivetrain`](#rung-m4-drivetrain) → [`M3.weakening_capture`](#rung-m3-weakening_capture) → [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Wears**: `breakaway_torque` grows with deployment hours (h), linear law `p(u) = p0 + k·u`, at rate `friction_growth`
- **Wears**: `coulomb_friction` grows with deployment hours (h), linear law `p(u) = p0 + k·u`, at rate `friction_growth`
- **Wears**: `backlash` grows with torque-weighted output revolutions (N·m·rev), archard law `p(u) = p0 + k·Σ(load·distance): wear grows with the load carried times the distance slid`, at rate `backlash_wear`
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **ARCHARD_1953**: Archard (1953). Contact and rubbing of flat surfaces. Journal of Applied Physics. [doi:10.1063/1.1721448](https://doi.org/10.1063/1.1721448). What the model uses: wear volume grows with the load carried times the distance slid
    - **FLODIN_1997**: Flodin, Andersson (1997). Simulation of mild wear in spur gears. Wear. [doi:10.1016/S0043-1648(96)07467-4](https://doi.org/10.1016/S0043-1648%2896%2907467-4). What the model uses: Archard's law on gear teeth: the flank wear that opens backlash
    - **LU_MEEKER_1993**: Lu, Meeker (1993). Using degradation measures to estimate a time-to-failure distribution. Technometrics. [doi:10.1080/00401706.1993.10485038](https://doi.org/10.1080/00401706.1993.10485038). What the model uses: a degradation path in usage, linear the simplest, crossing a failure threshold

## M6.residual — Grey-box residual on M5.wear { #rung-m6-residual }

=== "Equation"

    ```text
    M5.wear + an MLP residual torque from 3 samples of position error, velocity
    and torque command
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/ladder.py" linenums="344"
    --8<-- "src/robot_models/actuators/servo/ladder.py:344:353"
    ```

- **Parameters**: 49 (20 needed + 29 when stated; plus the residual's weights, not counted)
- **Needs (new over its base)**: —
- **Reads when stated**: —
- **Base**: [`M5.wear`](#rung-m5-wear)
- **Fallback chain**: [`M6.residual`](#rung-m6-residual) → [`M5.wear`](#rung-m5-wear) → [`M5.envelope`](#rung-m5-envelope) → [`M4.drivetrain`](#rung-m4-drivetrain) → [`M3.weakening_capture`](#rung-m3-weakening_capture) → [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **NGUYEN_TUONG_2010**: Nguyen-Tuong, Peters (2010). Using model knowledge for learning inverse dynamics. IEEE International Conference on Robotics and Automation. [doi:10.1109/ROBOT.2010.5509858](https://doi.org/10.1109/ROBOT.2010.5509858). What the model uses: a physics model plus a learned residual
    - **ZENG_2020**: Zeng, Song, Lee, Rodriguez, Funkhouser (2020). TossingBot: learning to throw arbitrary objects with residual physics. IEEE Transactions on Robotics. [doi:10.1109/TRO.2020.2988642](https://doi.org/10.1109/TRO.2020.2988642). What the model uses: residual physics: learn what the physics estimate misses
    - **KOVALEV_2026**: Kovalev, Chaikovskaia, Davydenko, Gorbachev et al. (2026). Trajectory-based actuator identification via differentiable simulation. arXiv:2604.10351. [https://arxiv.org/abs/2604.10351](https://arxiv.org/abs/2604.10351) (preprint). What the model uses: a structured servo fit vs an MLP vs a residual model on held-out position error

## M7.learned — Black-box network { #rung-m7-learned }

=== "Equation"

    ```text
    an MLP over 3 samples of position error and velocity → output torque
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/ladder.py" linenums="354"
    --8<-- "src/robot_models/actuators/servo/ladder.py:354:362"
    ```

- **Parameters**: 0 (named; the net's weights are not counted)
- **Needs (new over its base)**: —
- **Reads when stated**: —
- **Base**: none: a learned net extends no model
- **Fallback chain**: [`M7.learned`](#rung-m7-learned)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **HWANGBO_2019**: Hwangbo, Lee, Dosovitskiy, Bellicoso, Tsounis, Koltun, Hutter (2019). Learning agile and dynamic motor skills for legged robots. Science Robotics. [doi:10.1126/scirobotics.aau5872](https://doi.org/10.1126/scirobotics.aau5872). What the model uses: ANYmal's actuator net: an MLP over position error and velocity at t, t − 10 ms, t − 20 ms, 3 × 32 softsign (arXiv:1901.08652)
    - **HWANGBO_2019_ARXIV**: Hwangbo, Lee, Dosovitskiy, Bellicoso, Tsounis, Koltun, Hutter (2019). Learning agile and dynamic motor skills for legged robots. arXiv:1901.08652. [https://arxiv.org/abs/1901.08652](https://arxiv.org/abs/1901.08652) (preprint). What the model uses: the open version
    - **ZHU_2025**: Zhu, Tanaka, Rafeedi, Hong (2025). Cycloidal quasi-direct drive actuator designs with learning-based torque estimation for legged robotics. arXiv:2410.16591. [https://arxiv.org/abs/2410.16591](https://arxiv.org/abs/2410.16591) (preprint). What the model uses: a longer history (a 30-step GRU) when ripple or backlash matter

# Outside

What a driver of this type (`integrated_servo`) offers the rest of the robot: the contract `servo`, `robot_models.interfaces.Servo` (defined in [`src/robot_models/interfaces/servo.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/servo.py)), read from the code's `Contract` record. Input ports on the left, output ports on the right, each labelled with the robot_msgs type it carries. Spec: [PEP 0005](../../peps/0005-part-outsides.md).

```mermaid
flowchart LR
  part["integrated_servo<br/>driver contract: servo"]
  command_in(["command(command)"]) -->|"ServoCommand"| part
  configure_in(["configure(changes)"]) -->|"ServoSettings"| part
  run_in(["run(name)"]) -->|"check_comms · reset · identify"| part
  part -->|"ServoState"| read_out(["read()"])
  part -->|"ServoSettings"| settings_out(["settings()"])
  part -->|"str: lifecycle mode"| status_out(["status()"])
  part -->|"DiagnosticRecord"| diagnostics_out(["diagnostics()"])
  part -->|"UtilityResult"| run_out(["run(name) result"])
  classDef part fill:#e8f1fb,stroke:#2f6aa3,stroke-width:2px,color:#10243a
  classDef port_in fill:#fdf0dc,stroke:#b06a00,color:#3a2400
  classDef port_out fill:#e6f4ea,stroke:#2e7d32,color:#0d2e12
  class part part
  class command_in,configure_in,run_in port_in
  class read_out,settings_out,status_out,diagnostics_out,run_out port_out
```

Calls: `read`, `status`, `diagnostics`, `settings`, `configure`, `utilities`, `run`, `close`, `command`.

**Drivers.** The stock generic driver [`GenericServo`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/generic.py) answers `servo` over any model, with a textbook firmware and no vendor ([PEP 0012](../../peps/0012-every-part-type-has-one-stock-generic-driver.md)); vendor drivers (`driver_<maker>` packages) answer the same contract, the generic driver with the vendor's firmware copied in.

## Command (in)

`command(command)` takes `ServoCommand`.

### `ServoCommand`

`robot_msgs.control.servo_command.ServoCommand`.

Targets for servo `name[i]`, in SI.

| field | type | default |
| --- | --- | --- |
| `name` | `tuple[str, ...]` | required |
| `position` | `Array` | required |
| `velocity` | <code>Array &#124; None</code> | `None` |
| `feedforward_effort` | <code>Array &#124; None</code> | `None` |
| `stiffness` | <code>Array &#124; None</code> | `None` |
| `damping` | <code>Array &#124; None</code> | `None` |
| `max_effort` | <code>Array &#124; None</code> | `None` |
| `state_stamp` | <code>float &#124; None</code> | `None` |
| `state_seq` | <code>int &#124; None</code> | `None` |
| `header` | `Header` | `default_header()` |
| `mode` | <code>tuple[str, ...] &#124; None</code> | `None` |
| `d_axis_current` | <code>Array &#124; None</code> | `None` |

### `Header`, inside it

`stamp` is seconds since the Unix epoch (or since sim start); `frame_id` names the frame.

| field | type | default |
| --- | --- | --- |
| `stamp` | `float` | `0.0` |
| `frame_id` | `str` | `''` |
| `meta` | `Mapping[str, str]` | `FrozenDict()` |

## State (out)

`read()` returns `ServoState`.

### `ServoState`

`robot_msgs.control.servo_state.ServoState`.

`position[i]` (rad or m), `velocity[i]`, `effort[i]` (N·m or N) belong to servo `name[i]`.

| field | type | default |
| --- | --- | --- |
| `name` | `tuple[str, ...]` | required |
| `position` | `Array` | required |
| `velocity` | <code>Array &#124; None</code> | `None` |
| `effort` | <code>Array &#124; None</code> | `None` |
| `temperature` | <code>Array &#124; None</code> | `None` |
| `voltage` | <code>Array &#124; None</code> | `None` |
| `fault` | <code>Array &#124; None</code> | `None` |
| `seq` | `int` | `0` |
| `header` | `Header` | `default_header()` |
| `truth` | <code>GroundTruth &#124; None</code> | `None` |

### `GroundTruth`, inside it

The simulator's truth for joints `name[i]` at `header.stamp` (s), the instant its sample was taken.

| field | type | default |
| --- | --- | --- |
| `name` | `tuple[str, ...]` | required |
| `position` | `Array` | required |
| `velocity` | <code>Array &#124; None</code> | `None` |
| `effort` | <code>Array &#124; None</code> | `None` |
| `stop_effort` | <code>Array &#124; None</code> | `None` |
| `source` | `str` | `''` |
| `meta` | `Mapping[str, float]` | `dict()` |
| `header` | `Header` | `default_header()` |

## Settings (in and out)

`configure(changes)` applies and `settings()` returns `ServoSettings`, the type's config. A settings field of None means "not supported here" when read, "leave as is" when applied; `configure` returns what reads back.

### `ServoSettings`

`robot_msgs.control.servo_settings.ServoSettings`.

Settings in effect on one servo from `header.stamp` on, `header.frame_id` the joint (or empty). SI; every field is `None` when not supported (a read) or to leave it as is (a configure).

| field | type | default |
| --- | --- | --- |
| `max_effort` | <code>float &#124; None</code> | `None` |
| `max_velocity` | <code>float &#124; None</code> | `None` |
| `watchdog_timeout` | <code>float &#124; None</code> | `None` |
| `header` | `Header` | `default_header()` |

## Status (out)

`status()` returns a `str`: the part's lifecycle mode, one of robot_msgs' `MODES`: `initialization`, `operational`, `maintenance`, `software_update`, `offline`. Every part answers it (`robot_models.interfaces.core.Part`). No status beyond the mode is declared in this type's contract yet.

## Diagnostics (out)

`diagnostics()` returns a `DiagnosticRecord`: one evaluation of the part's health, its `path` the part's name. Every part answers it (`robot_models.interfaces.core.Part`). No diagnostics beyond this record are declared in this type's contract yet.

### `DiagnosticRecord`

`robot_msgs.std.diagnostic_record.DiagnosticRecord`.

One evaluation of one component's health, sent periodically.

| field | type | default |
| --- | --- | --- |
| `header` | `Header` | required |
| `path` | `str` | required |
| `level` | `str` | `'unknown'` |
| `code` | `str` | `''` |
| `message` | `str` | `''` |
| `mode` | `str` | `'initialization'` |
| `expected_period_s` | `float` | `1.0` |
| `uptime_s` | `float` | `0.0` |
| `stale_inputs` | `tuple[str, ...]` | `()` |

## Utilities

One-shot operations the part's own driver performs. `utilities()` lists them; `run(name, dry_run=False)` runs one and returns a `UtilityResult`.

| name | title | what it does | side effect |
| --- | --- | --- | --- |
| `check_comms` | Check communication | read it once and report the joint that answered and how fast | `query` |
| `reset` | Reset… | restart it: live settings return to the stored ones, the joint stops | `interrupts` |
| `identify` | Identify (wiggle) | a slow +-5 deg wiggle about where it is, three cycles at \~1 Hz, then hold where it started | `moves` |

### `UtilityResult`

`robot_models.interfaces.core.UtilityResult`.

What one `run` did: `ok`, a sentence for a person, whether it was a `dry_run` (nothing done), and plain `values`.

| field | type | default |
| --- | --- | --- |
| `name` | `str` | required |
| `ok` | `bool` | required |
| `message` | `str` | `''` |
| `dry_run` | `bool` | `False` |
| `values` | <code>Mapping[str, float &#124; int &#124; str &#124; bool]</code> | `dict()` |

## Page

What a viewer shows for every part of this type, as data (`Contract.page`, [PEP 0007](../../peps/0007-page-described-as-data.md)). Page 'Servo', 3 sections.

### State

| panel | title | reads | side effect | shows |
| --- | --- | --- | --- | --- |
| `Link` | Joint | state | `query` | field: `'name'`; to: `'joint'` |
| `Plot` | Motion | state | `query` | fields: `position` (rad), `velocity` (rad/s) |
| `Plot` | Effort | state | `query` | fields: `effort` (N.m) |
| `Plot` | Health | state | `query` | fields: `temperature` (degC), `voltage` (V) |
| `Values` | Now | state | `query` | fields: `position` (rad), `velocity` (rad/s), `effort` (N.m), `temperature` (degC), `voltage` (V), `fault`, `seq`, `header.stamp` (s) |

### Command

| panel | title | reads | side effect | shows |
| --- | --- | --- | --- | --- |
| `CommandForm` | Send a command | command | `moves` | fields: every field of the command type |

### Settings

| panel | title | reads | side effect | shows |
| --- | --- | --- | --- | --- |
| `SettingsForm` | Settings | settings | `changes` | fields: every field of the settings type |

# Generic

The generic part: a `integrated_servo` with a default for every parameter, and a reasonable range for most, each with its basis (its parameters; the generic driver that runs a part is under [Outside](#outside)). Read from `robot_models.generic.defaults('integrated_servo')` (source: [`generic/by_type/integrated_servo.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/integrated_servo.py)). Spec: [PEP 0006](../../peps/0006-generic-parts.md).

Bases:

- **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
- **typical**: a typical value or range a cited work reports
- **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

## Example

```python
from robot_models.generic import generic

part = generic("integrated_servo", peak_torque=40.0)
print(part)

print(part.peak_torque)
print(part.source("peak_torque"))

print(part.source("rated_torque"))
```

Prints:

```text
GenericPart(integrated_servo: 52 values, set by you: peak_torque=40.0)
40.0
generic integrated_servo: set by the caller
generic integrated_servo: default (chosen: about a third of peak, a common continuous-to-peak ratio)
```

## Defaults and ranges

Values in the parameter's SI unit. A value outside its range raises `OutsideRange` unless `allow_outside=True`.

| parameter | SI unit | default | basis: why | range | range basis: why | reference |
| --- | --- | --- | --- | --- | --- | --- |
| [`peak_torque`](#param-peak_torque) | N·m | `20.0` | chosen: a mid-size prototype joint (24 V, 10:1, 20 N·m peak) | `[0.01, 2000.0]` | chosen: hobby servo to large cobot joint | — |
| [`rated_torque`](#param-rated_torque) | N·m | `7.0` | chosen: about a third of peak, a common continuous-to-peak ratio | `[0.005, 1000.0]` | chosen: about a third of peak, a common continuous-to-peak ratio | — |
| [`max_output_speed`](#param-max_output_speed) | rad/s | `20.0` | chosen: rotor at 200 rad/s through 10:1 | `[0.1, 500.0]` | chosen: rotor at 200 rad/s through 10:1 | — |
| [`rated_speed`](#param-rated_speed) | rad/s | `15.0` | chosen: three quarters of no-load speed | `[0.05, 500.0]` | chosen: three quarters of no-load speed | — |
| [`rated_power`](#param-rated_power) | W | `105.0` | chosen: rated_torque × rated_speed | `[0.1, 20000.0]` | chosen: rated_torque × rated_speed | — |
| [`nominal_voltage`](#param-nominal_voltage) | V | `24.0` | chosen: a common low-voltage bus | `[3.0, 600.0]` | chosen: a common low-voltage bus | — |
| [`voltage_min`](#param-voltage_min) | V | `12.0` | chosen: half the nominal bus | `[1.0, 600.0]` | chosen: half the nominal bus | — |
| [`voltage_max`](#param-voltage_max) | V | `48.0` | chosen: twice the nominal bus | `[3.0, 1000.0]` | chosen: twice the nominal bus | — |
| [`rated_phase_current`](#param-rated_phase_current) | A | `7.8` | chosen: rated rotor torque 0.78 N·m over kt 0.1 N·m/A | `[0.01, 500.0]` | chosen: rated rotor torque 0.78 N·m over kt 0.1 N·m/A | — |
| [`max_phase_current`](#param-max_phase_current) | A | `22.0` | chosen: peak rotor torque 2.2 N·m over kt 0.1 N·m/A | `[0.01, 1000.0]` | chosen: peak rotor torque 2.2 N·m over kt 0.1 N·m/A | — |
| [`kv`](#param-kv) | rad/(s·V) | `8.3` | chosen: 200 rad/s rotor no-load over 24 V | `[0.1, 1000.0]` | chosen: 200 rad/s rotor no-load over 24 V | — |
| [`kt`](#param-kt) | N·m/A | `0.1` | chosen: a low-kv outrunner of this size | `[0.001, 10.0]` | chosen: a low-kv outrunner of this size | — |
| [`back_emf_constant`](#param-back_emf_constant) | V·s/rad | `0.12` | chosen: 1 / kv | `[0.001, 10.0]` | chosen: 1 / kv | — |
| [`resistance_line_to_line`](#param-resistance_line_to_line) | Ω | `0.3` | chosen: a low-kv winding of this size | `[0.001, 100.0]` | chosen: a low-kv winding of this size | — |
| [`inductance_line_to_line`](#param-inductance_line_to_line) | H | `0.0001` | chosen: a low-kv winding of this size | `[1e-07, 1.0]` | chosen: a low-kv winding of this size | — |
| [`pole_pairs`](#param-pole_pairs) | — | `14` | chosen: a common outrunner pole count | `[1, 50]` | chosen: a common outrunner pole count | — |
| [`encoder_lines`](#param-encoder_lines) | — | `4096` | chosen: a common optical or magnetic resolution | `[1, 16777216]` | chosen: a common optical or magnetic resolution | — |
| [`encoder_bits`](#param-encoder_bits) | — | `14` | chosen: a common magnetic encoder resolution | `[1, 32]` | chosen: a common magnetic encoder resolution | — |
| [`mass`](#param-mass) | kg | `0.6` | chosen: a housing of this size | `[0.005, 100.0]` | chosen: a housing of this size | — |
| [`rotor_inertia`](#param-rotor_inertia) | kg·m² | `6e-05` | chosen: an 80 mm outrunner rotor | `[1e-08, 1.0]` | chosen: an 80 mm outrunner rotor | — |
| [`coulomb_friction`](#param-coulomb_friction) | N·m | `0.15` | chosen: under 1 % of peak torque at the output | `[0.0, 100.0]` | physical: friction is never negative | — |
| [`viscous_friction`](#param-viscous_friction) | N·m·s/rad | `0.02` | chosen: a light-geared joint | `[0.0, 100.0]` | physical: viscous friction is never negative | — |
| [`torque_ripple`](#param-torque_ripple) | N·m | `0.02` | chosen: 0.1 % of peak torque | `[0.0, 100.0]` | physical: an amplitude is never negative | — |
| [`outer_diameter`](#param-outer_diameter) | m | `0.09` | chosen: a housing of this size | `[0.005, 1.0]` | chosen: a housing of this size | — |
| [`axial_length`](#param-axial_length) | m | `0.05` | chosen: a housing of this size | `[0.005, 1.0]` | chosen: a housing of this size | — |
| [`flange_size`](#param-flange_size) | m | `0.08` | chosen: a housing of this size | `[0.005, 1.0]` | chosen: a housing of this size | — |
| [`body_length`](#param-body_length) | m | `0.05` | chosen: a housing of this size | `[0.005, 1.0]` | chosen: a housing of this size | — |
| [`shaft_diameter`](#param-shaft_diameter) | m | `0.012` | chosen: a housing of this size | `[0.001, 0.2]` | chosen: a housing of this size | — |
| [`gear_ratio`](#param-gear_ratio) | — | `10.0` | chosen: a quasi-direct-drive reducer | `[1.0, 500.0]` | physical: 1 is direct drive; above a few hundred no joint reducer is built | — |
| [`backlash`](#param-backlash) | rad | `0.002` | chosen: about 0.1 degree, a planetary stage | `[0.0, 0.1]` | physical: backlash is never negative | — |
| [`efficiency`](#param-efficiency) | — | `0.9` | chosen: a single planetary stage | `[0.05, 1.0]` | physical: power out never exceeds power in | — |
| [`gearbox_input_inertia`](#param-gearbox_input_inertia) | kg·m² | `5e-06` | chosen: a small planetary stage at its input | `[0.0, 0.1]` | chosen: a small planetary stage at its input | — |
| [`output_inertia`](#param-output_inertia) | kg·m² | `0.0065` | chosen: (rotor_inertia + gearbox_input_inertia) × 10² | `[1e-07, 100.0]` | chosen: (rotor_inertia + gearbox_input_inertia) × 10² | — |
| [`max_axial_load`](#param-max_axial_load) | N | `500.0` | chosen: a housing of this size | `[1.0, 100000.0]` | chosen: a housing of this size | — |
| [`max_radial_load`](#param-max_radial_load) | N | `1000.0` | chosen: a housing of this size | `[1.0, 100000.0]` | chosen: a housing of this size | — |
| [`breakaway_torque`](#param-breakaway_torque) | N·m | `0.2` | chosen: a third above coulomb_friction | `[0.0, 100.0]` | physical: friction is never negative | — |
| [`stribeck_velocity`](#param-stribeck_velocity) | rad/s | `0.05` | chosen: a few degrees per second | `[1e-05, 10.0]` | chosen: a few degrees per second | ARMSTRONG_1994 |
| [`stribeck_exponent`](#param-stribeck_exponent) | — | `2.0` | chosen: the Gaussian Stribeck shape | `[0.5, 3.0]` | typical: the shapes friction surveys fit | ARMSTRONG_1994 |
| [`friction_load_coefficient`](#param-friction_load_coefficient) | — | `0.02` | chosen: 2 % more friction per N·m carried | `[0.0, 1.0]` | chosen: 2 % more friction per N·m carried | — |
| [`sigma0`](#param-sigma0) | N·m/rad | `1000.0` | chosen: a stiff bristle: 0.2 mrad of presliding at breakaway | `[1.0, 10000000.0]` | chosen: a stiff bristle: 0.2 mrad of presliding at breakaway | CANUDAS_1995 |
| [`sigma1`](#param-sigma1) | N·m·s/rad | `5.0` | chosen: about critical damping, 2·√(sigma0 · output_inertia) | `[0.0, 10000.0]` | chosen: about critical damping, 2·√(sigma0 · output_inertia) | CANUDAS_1995 |
| [`friction_weakening`](#param-friction_weakening) | N·m·s/rad | `0.05` | chosen: a gentle fall of the static level with speed | `[0.0, 10.0]` | chosen: a gentle fall of the static level with speed | — |
| [`friction_weakening_limit`](#param-friction_weakening_limit) | rad/s | `0.5` | chosen: the fall stops by half a radian per second | `[0.0, 50.0]` | chosen: the fall stops by half a radian per second | — |
| [`friction_capture`](#param-friction_capture) | N·m | `0.2` | chosen: the breakaway level | `[0.0, 100.0]` | chosen: the breakaway level | — |
| [`friction_capture_speed`](#param-friction_capture_speed) | rad/s | `0.01` | chosen: slower than half a degree per second counts as stopped | `[0.0, 1.0]` | chosen: slower than half a degree per second counts as stopped | — |
| [`friction_capture_dwell`](#param-friction_capture_dwell) | s | `0.1` | chosen: a tenth of a second at rest | `[0.0, 10.0]` | chosen: a tenth of a second at rest | — |
| [`harmonics`](#param-harmonics) | N·m | `()` | chosen: no cogging harmonics: a smooth ideal motor; add (rotor_harmonic, amplitude, phase) | — | — | — |
| [`torsional_stiffness`](#param-torsional_stiffness) | N·m/rad | `3000.0` | chosen: a planetary joint of this size | `[1.0, 10000000.0]` | chosen: a planetary joint of this size | — |
| [`thermal_resistance`](#param-thermal_resistance) | K/W | `2.0` | chosen: winding to ambient, a housing of this size | `[0.01, 100.0]` | chosen: winding to ambient, a housing of this size | — |
| [`thermal_time_constant`](#param-thermal_time_constant) | s | `600.0` | chosen: ten minutes to settle | `[1.0, 100000.0]` | chosen: ten minutes to settle | — |
| [`friction_growth`](#param-friction_growth) | N·m/h | `0.0` | chosen: no wear unless you set it (N·m per hour) | `[0.0, —]` | physical: a wear rate here only grows the parameter | — |
| [`backlash_wear`](#param-backlash_wear) | rad/(N·m·rev) | `0.0` | chosen: no wear unless you set it (rad per N·m·rev) | `[0.0, —]` | physical: a wear rate here only grows the parameter | — |
