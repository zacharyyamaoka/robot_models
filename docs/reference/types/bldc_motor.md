---
title: bldc_motor
toc_all_h1: true
---

> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/ladder.py), its datasheet class, its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

**`bldc_motor`**: A brushless motor alone, at its shaft.

**9 models** on 8 rungs · 35 parameters across its models · 27 aliases · 1 packed names · 0 deployment-only names · folder `actuators/servo/bldc/` · datasheet class [`BldcMotor`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py) (28 fields), whose typed fields model `M1.datasheet` states.

In code: `ladders()["bldc_motor"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../../peps/0004-model-ladders-by-type.md).
Projects the notes below name, and what they are: [Cad2Robot](../index.md#name-cad2robot), [MuJoCo](../index.md#name-mujoco), [robotparts](../index.md#name-robotparts), [sim2real](../index.md#name-sim2real).

# Parameters

The stock dataclass: `robot_models.actuators.servo.bldc.bldc_motor.BldcMotor`, one SI number per field, None when a part's datasheet states none. Its fields are what model `M1.datasheet` reads when stated. The Source tab shows [`src/robot_models/actuators/servo/bldc/bldc_motor.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py) as written.

=== "Table"

    Every parameter the ladder holds, by the model that first reads it, with every model that reads it, and the line that defines it. — as a unit: dimensionless (a ratio or a count).

    | name | SI unit | shape | meaning | read by models | source |
    | --- | --- | --- | --- | --- | --- |
    | <a id="param-kt"></a>`kt` | N·m/A | scalar | Torque constant: ROTOR torque per ampere of phase-current amplitude. A geared part's source may state it at the output: say at='output'. | [`M0.ideal`](#rung-m0-ideal), [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L60](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L60) |
    | <a id="param-rotor_inertia"></a>`rotor_inertia` | kg·m² | scalar | The rotor's moment of inertia on the INPUT (rotor) side. Read as output-side it is off by gear_ratio²; a source stating the reflected value says at='output'. | [`M0.ideal`](#rung-m0-ideal), [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L76](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L76) |
    | <a id="param-peak_torque"></a>`peak_torque` | N·m | scalar | Peak (stall, max) torque at the output. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L42](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L42) |
    | <a id="param-rated_torque"></a>`rated_torque` | N·m | scalar | Continuous (rated) torque at the output. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L43](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L43) |
    | <a id="param-max_output_speed"></a>`max_output_speed` | rad/s | scalar | No-load (maximum) speed at the output. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L44](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L44) |
    | <a id="param-rated_speed"></a>`rated_speed` | rad/s | scalar | Speed at rated torque, at the output. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L45](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L45) |
    | <a id="param-rated_power"></a>`rated_power` | W | scalar | Continuous MECHANICAL output power, rated torque × rated speed; an electrical input power is not this. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L46](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L46) |
    | <a id="param-nominal_voltage"></a>`nominal_voltage` | V | scalar | Nominal supply voltage. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L50](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L50) |
    | <a id="param-voltage_min"></a>`voltage_min` | V | scalar | Lowest supply voltage the part is rated for. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L51](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L51) |
    | <a id="param-voltage_max"></a>`voltage_max` | V | scalar | Highest supply voltage the part is rated for. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L52](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L52) |
    | <a id="param-rated_phase_current"></a>`rated_phase_current` | A | scalar | Continuous phase current at rated torque (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L53](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L53) |
    | <a id="param-max_phase_current"></a>`max_phase_current` | A | scalar | Peak phase current, at peak torque (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L55](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L55) |
    | <a id="param-kv"></a>`kv` | rad/(s·V) | scalar | Velocity constant: no-load ROTOR speed per volt (line-to-line peak back-EMF). A geared part's source may state it at the output: say at='output'. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L57](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L57) |
    | <a id="param-back_emf_constant"></a>`back_emf_constant` | V·s/rad | scalar | Line-to-line back-EMF per speed (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L62](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L62) |
    | <a id="param-pole_pairs"></a>`pole_pairs` | — | integer | Magnetic pole pairs. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L68](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L68) |
    | <a id="param-encoder_lines"></a>`encoder_lines` | — | integer | Encoder lines (pulses) per rotor turn (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L69](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L69) |
    | <a id="param-encoder_bits"></a>`encoder_bits` | — | integer | Encoder resolution in bits per rotor turn (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L71](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L71) |
    | <a id="param-mass"></a>`mass` | kg | scalar | Mass as sold, without optional accessories. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L75](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L75) |
    | <a id="param-torque_ripple"></a>`torque_ripple` | N·m | scalar | Amplitude of a rotor-periodic torque harmonic at the output (cogging); the note says which harmonic. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L81](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L81) |
    | <a id="param-outer_diameter"></a>`outer_diameter` | m | scalar | Largest diameter of a round housing. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L83](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L83) |
    | <a id="param-axial_length"></a>`axial_length` | m | scalar | Overall length of a round housing along its axis. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L84](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L84) |
    | <a id="param-flange_size"></a>`flange_size` | m | scalar | Square flange edge (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L85](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L85) |
    | <a id="param-body_length"></a>`body_length` | m | scalar | Body length behind the flange, without the shaft (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L86](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L86) |
    | <a id="param-shaft_diameter"></a>`shaft_diameter` | m | scalar | Output shaft diameter (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L88](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L88) |
    | <a id="param-coulomb_friction"></a>`coulomb_friction` | N·m | scalar | Coulomb friction torque at the output. | [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual); when stated: [`M1.datasheet`](#rung-m1-datasheet) | [L79](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L79) |
    | <a id="param-viscous_friction"></a>`viscous_friction` | N·m·s/rad | scalar | Viscous friction coefficient at the output. | [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual); when stated: [`M1.datasheet`](#rung-m1-datasheet) | [L80](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L80) |
    | <a id="param-resistance_line_to_line"></a>`resistance_line_to_line` | Ω | scalar | Winding resistance between two leads (line to line); a page's 'phase to phase' is this. | [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual); when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple) | [L64](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L64) |
    | <a id="param-inductance_line_to_line"></a>`inductance_line_to_line` | H | scalar | Winding inductance between two leads (line to line). | [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual); when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple) | [L66](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py#L66) |
    | <a id="param-breakaway_torque"></a>`breakaway_torque` | N·m | scalar | Static friction at the output: the torque that starts it moving from rest, the top of the Stribeck curve. | [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L37](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/ladder.py#L37) |
    | <a id="param-stribeck_velocity"></a>`stribeck_velocity` | rad/s | scalar | Output speed over which friction falls from breakaway_torque to coulomb_friction. | [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L42](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/ladder.py#L42) |
    | <a id="param-stribeck_exponent"></a>`stribeck_exponent` | — | scalar | Shape exponent of the Stribeck curve, how sharply friction falls with speed; 2 when absent. | when stated: [`M3.stribeck`](#rung-m3-stribeck), [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L46](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/ladder.py#L46) |
    | <a id="param-harmonics"></a>`harmonics` | N·m | list | Rotor-periodic torque harmonics at the output, a list of (rotor_harmonic, amplitude, phase): cogging and commutation ripple. | [`M4.ripple`](#rung-m4-ripple), [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L53](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/ladder.py#L53) |
    | <a id="param-thermal_resistance"></a>`thermal_resistance` | K/W | scalar | Winding-to-ambient thermal resistance: winding temperature rise per watt of copper loss. | [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L62](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/ladder.py#L62) |
    | <a id="param-thermal_time_constant"></a>`thermal_time_constant` | s | scalar | Time constant of the winding temperature's first-order rise. | [`M5.dcmotor`](#rung-m5-dcmotor), [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L66](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/ladder.py#L66) |
    | <a id="param-friction_growth"></a>`friction_growth` | N·m/h | scalar | How fast the friction level grows per deployment hour (seals, grease, bearings); on a Stribeck curve breakaway and Coulomb grow together. | [`M5.wear`](#rung-m5-wear), [`M6.residual`](#rung-m6-residual) | [L73](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/ladder.py#L73) |

=== "Source"

    ```python title="src/robot_models/actuators/servo/bldc/bldc_motor.py" linenums="37"
    --8<-- "src/robot_models/actuators/servo/bldc/bldc_motor.py:37:88"
    ```

## Aliases

Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

| alias | canonical | unit | note |
| --- | --- | --- | --- |
| `bearing_friction_growth_nm_per_h` | [`friction_growth`](#param-friction_growth) | N·m/h *(canonical)* |   |
| `bearing_friction_nm` | [`coulomb_friction`](#param-coulomb_friction) | N·m *(canonical)* | A bare motor's Coulomb friction is its bearings'. |
| `cogging` | [`torque_ripple`](#param-torque_ripple) | N·m *(canonical)* | sim2real's motor card: one cogging amplitude; its harmonic is not stated. |
| `encoder_counts` | [`encoder_lines`](#param-encoder_lines) | dimensionless *(canonical)* | Counts per turn: 4 × lines on a quadrature encoder. |
| `inductance` | [`inductance_line_to_line`](#param-inductance_line_to_line) | H | sim2real's motor card: the convention as for resistance. |
| `length_mm` | [`axial_length`](#param-axial_length) | mm |   |
| `mass_kg` | [`mass`](#param-mass) | kg *(canonical)* |   |
| `max_speed` | [`max_output_speed`](#param-max_output_speed) | rad/s *(canonical)* | Old user-part key: may be a mechanical limit rather than the no-load speed. |
| `motorconst` | [`kt`](#param-kt) | N·m/A *(canonical)* | sim2real's motor card: the scalar kt, rotor side (robotparts' dcmotor packs an array under this name). |
| `noload_speed` | [`max_output_speed`](#param-max_output_speed) | rad/s *(canonical)* | Old user-part key: its unit is the part file's; check it before converting. |
| `noload_speed_rpm` | [`max_output_speed`](#param-max_output_speed) | rpm |   |
| `od_mm` | [`outer_diameter`](#param-outer_diameter) | mm |   |
| `peak_current_a` | [`max_phase_current`](#param-max_phase_current) | A *(canonical)* |   |
| `peak_torque_nm` | [`peak_torque`](#param-peak_torque) | N·m *(canonical)* |   |
| `phase_inductance` | [`inductance_line_to_line`](#param-inductance_line_to_line) | H *(canonical)* | Old user-part key: per phase is half of line to line on a wye winding. |
| `phase_inductance_h` | [`inductance_line_to_line`](#param-inductance_line_to_line) | H | Per phase (Cad2Robot's motor): half of line to line on a wye winding. |
| `phase_resistance` | [`resistance_line_to_line`](#param-resistance_line_to_line) | Ω *(canonical)* | Old user-part key: a 'phase to phase' value is line to line; a per-phase value is half of it on a wye winding. |
| `phase_resistance_ohm` | [`resistance_line_to_line`](#param-resistance_line_to_line) | Ω | Per phase (sim2real's servo, Cad2Robot's motor): line to line is twice it on a wye winding. |
| `rated_current_a` | [`rated_phase_current`](#param-rated_phase_current) | A *(canonical)* |   |
| `rated_power_w` | [`rated_power`](#param-rated_power) | W *(canonical)* |   |
| `rated_speed_rpm` | [`rated_speed`](#param-rated_speed) | rpm |   |
| `rated_torque_nm` | [`rated_torque`](#param-rated_torque) | N·m *(canonical)* |   |
| `resistance` | [`resistance_line_to_line`](#param-resistance_line_to_line) | Ω | sim2real's motor card, after robotparts' dcmotor: per phase or line to line is not stated; check it before converting. |
| `rotor_inertia_kg_m2` | [`rotor_inertia`](#param-rotor_inertia) | kg·m² *(canonical)* |   |
| `torque_coefficient` | [`kt`](#param-kt) | N·m/A *(canonical)* | Catalogue part key: check RMS against peak amperes (kt is per peak ampere). |
| `torque_constant` | [`kt`](#param-kt) | N·m/A *(canonical)* | Old user-part key: a geared part's source may state it at the output (kt × gear_ratio). |
| `voltage_v` | [`nominal_voltage`](#param-nominal_voltage) | V *(canonical)* |   |

## Packed names

Names for one array that carries several of these parameters; never read as one parameter.

| packed name | carries | order | note |
| --- | --- | --- | --- |
| `thermal` | [`thermal_resistance`](#param-thermal_resistance), [`thermal_time_constant`](#param-thermal_time_constant) | its full entry order | sim2real's motor card: (K/W, s). |

## Deployment-only names

Names some model reads that are not the type's own: a deployment sets them, or the mount gives them.

None.

# Models

A model key is `M{rung}.{name}`: the rung (M0 to M7) says how much physics it carries, and models on the same rung are variants of each other. Every model reads the parameters of everything below it on its chain.

```mermaid
flowchart BT
  M0_ideal["M0.ideal<br/>An ideal torque source:<br/>kt·i on the rotor<br/>inertia"]
  M1_datasheet["M1.datasheet<br/>The datasheet: the<br/>stated values, nothing<br/>fitted"]
  M2_coulomb_viscous["M2.coulomb_viscous<br/>Coulomb and viscous<br/>bearing friction"]
  M3_stribeck["M3.stribeck<br/>Stribeck friction:<br/>breakaway falling to<br/>Coulomb with shaft speed"]
  M4_ripple["M4.ripple<br/>Cogging: rotor-periodic<br/>ripple"]
  M5_dcmotor["M5.dcmotor<br/>DC motor electrics and<br/>heat"]
  M5_wear["M5.wear<br/>Bearing friction that<br/>grows with hours"]
  M6_residual{{"M6.residual<br/>Grey-box residual on<br/>M5.wear"}}
  M7_learned(["M7.learned<br/>Black-box network"])
  M0_ideal --> M1_datasheet
  M1_datasheet --> M2_coulomb_viscous
  M2_coulomb_viscous --> M3_stribeck
  M3_stribeck --> M4_ripple
  M4_ripple --> M5_dcmotor
  M5_dcmotor --> M5_wear
  M5_wear --> M6_residual
  M6_residual ~~~ M7_learned
  classDef physics fill:#e8f1fb,stroke:#2f6aa3,color:#10243a
  classDef wear fill:#e8f1fb,stroke:#2f6aa3,color:#10243a,stroke-dasharray:6 3
  classDef residual fill:#fdf0dc,stroke:#b06a00,color:#3a2400
  classDef learned fill:#f1e6fb,stroke:#7a3db3,color:#2a1040
  class M0_ideal,M1_datasheet,M2_coulomb_viscous,M3_stribeck,M4_ripple,M5_dcmotor physics
  class M5_wear wear
  class M6_residual residual
  class M7_learned learned
```

Read it bottom up: each solid arrow runs from a model's base to the model that extends it, and a model needs everything below it on its own chain (its fallback). Models on the same rung (the same M number) are variants of each other. Blue box: a physics model; dashed blue box: a wear variant (a parameter that grows with use); amber hexagon: the grey-box residual (M6) on a physics model; purple rounded box: the learned net (M7), which extends no model.

| rung | model | parameters | adds | runs code |
| --- | --- | ---: | --- | --- |
| M0 | [`M0.ideal`](#rung-m0-ideal) An ideal torque source: kt·i on the rotor inertia | 2 | `kt`, `rotor_inertia` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/models.py) |
| M1 | [`M1.datasheet`](#rung-m1-datasheet) The datasheet: the stated values, nothing fitted | 28 (2 needed + 26 when stated) | — (+26 when stated) | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/models.py) |
| M2 | [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) Coulomb and viscous bearing friction | 28 (4 needed + 24 when stated) | `coulomb_friction`, `viscous_friction` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/models.py) |
| M3 | [`M3.stribeck`](#rung-m3-stribeck) Stribeck friction: breakaway falling to Coulomb with shaft speed | 31 (6 needed + 25 when stated) | `breakaway_torque`, `stribeck_velocity` (+1 when stated) | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/models.py) |
| M4 | [`M4.ripple`](#rung-m4-ripple) Cogging: rotor-periodic ripple | 32 (7 needed + 25 when stated) | `harmonics` | no |
| M5 | [`M5.dcmotor`](#rung-m5-dcmotor) DC motor electrics and heat | 34 (11 needed + 23 when stated) | `resistance_line_to_line`, `inductance_line_to_line`, `thermal_resistance`, `thermal_time_constant` | no |
| M5 | [`M5.wear`](#rung-m5-wear) Bearing friction that grows with hours | 35 (12 needed + 23 when stated) | `friction_growth` | no |
| M6 | [`M6.residual`](#rung-m6-residual) Grey-box residual on M5.wear | 35 (12 needed + 23 when stated; plus the residual's weights, not counted) | — | no |
| M7 | [`M7.learned`](#rung-m7-learned) Black-box network | 0 (named; the net's weights are not counted) | — | no |

**About this ladder**, from the docstring of its [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/ladder.py):

Model M1.datasheet states every `BldcMotor` field; the fitted models above it are sim2real's `motor` card, moved
here, with a Stribeck model (M3: breakaway falling to Coulomb with shaft speed) between its bearing friction (M2) and its
cogging (M4). A bare motor has no reducer, so the output the ladder speaks of is the rotor itself, its shaft, and robotparts'
actuator models (M0 to M5) read as 1:1 actuators on it.

Spec: PEP 0004 §5.3 and §6.2.

## M0.ideal — An ideal torque source: kt·i on the rotor inertia { #rung-m0-ideal }

*robotparts' M0.ideal read as a 1:1 actuator, whose output is the rotor.*

=== "Equation"

    ```text
    τ = kt·i; rotor_inertia·ω̇ = τ − τ_load
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/bldc/ladder.py" linenums="95"
    --8<-- "src/robot_models/actuators/servo/bldc/ladder.py:95:103"
    ```

- **Parameters**: 2
- **Needs (new over its base)**: `kt`, `rotor_inertia`
- **Reads when stated**: —
- **Base**: none: the root of the ladder
- **Fallback chain**: [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: **yes**: [`actuators/servo/bldc/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/models.py), the forward model and its fit: `IdealMotor`, `shaft_torque`, `current_for_torque`, `back_emf`
- **References**:
    - **SICILIANO_2009**: Siciliano, Sciavicco, Villani, Oriolo (2009). Robotics: Modelling, Planning and Control. Springer. [doi:10.1007/978-1-84628-642-1](https://doi.org/10.1007/978-1-84628-642-1) (book). What the model uses: rigid-body joint dynamics and reflected inertia
    - **KRAUSE_2013**: Krause, Wasynczuk, Sudhoff, Pekarek (2013). Analysis of Electric Machinery and Drive Systems, 3rd ed. Wiley-IEEE Press. [doi:10.1002/9781118524336](https://doi.org/10.1002/9781118524336) (book). What the model uses: the PM machine's electrical model: R, L, back-EMF, the voltage ceiling

## M1.datasheet — The datasheet: the stated values, nothing fitted { #rung-m1-datasheet }

=== "Equation"

    ```text
    τ = kt·i on rotor_inertia, less coulomb_friction·sign(ω) +
    viscous_friction·ω when stated
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/bldc/ladder.py" linenums="104"
    --8<-- "src/robot_models/actuators/servo/bldc/ladder.py:104:111"
    ```

- **Parameters**: 28 (2 needed + 26 when stated)
- **Needs (new over its base)**: —
- **Reads when stated**: every `BldcMotor` field its base does not hold (26 names; see [Parameters](#parameters))
- **Base**: [`M0.ideal`](#rung-m0-ideal)
- **Fallback chain**: [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: **yes**: [`actuators/servo/bldc/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/models.py), the forward model and its fit: `DatasheetMotor`, `friction_torque`, `shaft_torque`, `current_for_torque`
- **References**:
    - **KRAUSE_2013**: Krause, Wasynczuk, Sudhoff, Pekarek (2013). Analysis of Electric Machinery and Drive Systems, 3rd ed. Wiley-IEEE Press. [doi:10.1002/9781118524336](https://doi.org/10.1002/9781118524336) (book). What the model uses: the PM machine's electrical model: R, L, back-EMF, the voltage ceiling
    - **ARMSTRONG_1994**: Armstrong-Hélouvry, Dupont, Canudas de Wit (1994). A survey of models, analysis tools and compensation methods for the control of machines with friction. Automatica. [doi:10.1016/0005-1098(94)90209-7](https://doi.org/10.1016/0005-1098%2894%2990209-7). What the model uses: Coulomb, viscous and Stribeck friction

## M2.coulomb_viscous — Coulomb and viscous bearing friction { #rung-m2-coulomb_viscous }

*the actuator's M2 on a bare motor: robotparts' actuator models cover its category, and its coverage ruler asks a BLDC motor's M2 for both.*

=== "Equation"

    ```text
    τ_r = coulomb_friction·sign(ω) + viscous_friction·ω
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/bldc/ladder.py" linenums="112"
    --8<-- "src/robot_models/actuators/servo/bldc/ladder.py:112:121"
    ```

- **Parameters**: 28 (4 needed + 24 when stated)
- **Needs (new over its base)**: `coulomb_friction`, `viscous_friction`
- **Reads when stated**: —
- **Base**: [`M1.datasheet`](#rung-m1-datasheet)
- **Fallback chain**: [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: **yes**: [`actuators/servo/bldc/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/models.py), the forward model and its fit: `CoulombViscousMotor`, `friction_torque`, `shaft_torque`, `current_for_torque`
- **References**:
    - **ARMSTRONG_1994**: Armstrong-Hélouvry, Dupont, Canudas de Wit (1994). A survey of models, analysis tools and compensation methods for the control of machines with friction. Automatica. [doi:10.1016/0005-1098(94)90209-7](https://doi.org/10.1016/0005-1098%2894%2990209-7). What the model uses: Coulomb, viscous and Stribeck friction
    - **OLSSON_1998**: Olsson, Åström, Canudas de Wit, Gäfvert, Lischinsky (1998). Friction models and friction compensation. European Journal of Control. [doi:10.1016/S0947-3580(98)70113-X](https://doi.org/10.1016/S0947-3580%2898%2970113-X). What the model uses: static friction models from Coulomb + viscous to Stribeck

## M3.stribeck — Stribeck friction: breakaway falling to Coulomb with shaft speed { #rung-m3-stribeck }

*the actuator's M3.stribeck on a bare motor, whose output is the shaft: robotparts' coverage ruler asks a BLDC motor's M3 for both.*

=== "Equation"

    ```text
    τ_r = (coulomb_friction + (breakaway_torque −
    coulomb_friction)·exp(−(|ω|/stribeck_velocity)^stribeck_exponent))·sign(ω) +
    viscous_friction·ω
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/bldc/ladder.py" linenums="125"
    --8<-- "src/robot_models/actuators/servo/bldc/ladder.py:125:136"
    ```

- **Parameters**: 31 (6 needed + 25 when stated)
- **Needs (new over its base)**: `breakaway_torque`, `stribeck_velocity`
- **Reads when stated**: `stribeck_exponent`
- **Base**: [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous)
- **Fallback chain**: [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: **yes**: [`actuators/servo/bldc/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/models.py), the forward model and its fit: `StribeckMotor`, `friction_torque`, `shaft_torque`, `current_for_torque`
- **References**:
    - **ARMSTRONG_1994**: Armstrong-Hélouvry, Dupont, Canudas de Wit (1994). A survey of models, analysis tools and compensation methods for the control of machines with friction. Automatica. [doi:10.1016/0005-1098(94)90209-7](https://doi.org/10.1016/0005-1098%2894%2990209-7). What the model uses: Coulomb, viscous and Stribeck friction
    - **OLSSON_1998**: Olsson, Åström, Canudas de Wit, Gäfvert, Lischinsky (1998). Friction models and friction compensation. European Journal of Control. [doi:10.1016/S0947-3580(98)70113-X](https://doi.org/10.1016/S0947-3580%2898%2970113-X). What the model uses: static friction models from Coulomb + viscous to Stribeck

## M4.ripple — Cogging: rotor-periodic ripple { #rung-m4-ripple }

*sim2real's motor M4; a datasheet's torque_ripple states one amplitude of it.*

=== "Equation"

    ```text
    τ = kt·i − Σ_k amplitude_k·sin(k·θ + phase_k)
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/bldc/ladder.py" linenums="137"
    --8<-- "src/robot_models/actuators/servo/bldc/ladder.py:137:145"
    ```

- **Parameters**: 32 (7 needed + 25 when stated)
- **Needs (new over its base)**: `harmonics`
- **Reads when stated**: —
- **Base**: [`M3.stribeck`](#rung-m3-stribeck)
- **Fallback chain**: [`M4.ripple`](#rung-m4-ripple) → [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **JAHNS_1996**: Jahns, Soong (1996). Pulsating torque minimization techniques for permanent magnet AC motor drives—a review. IEEE Transactions on Industrial Electronics. [doi:10.1109/41.491356](https://doi.org/10.1109/41.491356). What the model uses: cogging and commutation ripple as rotor harmonics

## M5.dcmotor — DC motor electrics and heat { #rung-m5-dcmotor }

*sim2real's motor M5 (today's model): the actuator's M5 on a bare motor, without LuGre friction.*

Variants on rung M5: [`M5.wear`](#rung-m5-wear).

=== "Equation"

    ```text
    τ = kt·i, i the phase-current amplitude; per phase on a wye winding: V =
    (resistance_line_to_line/2)·i + (inductance_line_to_line/2)·di/dt +
    (kt/1.5)·ω, the per-phase EMF amplitude; thermal_time_constant·dΔT/dt =
    thermal_resistance·(3/4)·resistance_line_to_line·i² − ΔT, ΔT the winding's
    rise over ambient (the three phases' copper loss)
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/bldc/ladder.py" linenums="146"
    --8<-- "src/robot_models/actuators/servo/bldc/ladder.py:146:164"
    ```

- **Parameters**: 34 (11 needed + 23 when stated)
- **Needs (new over its base)**: `resistance_line_to_line`, `inductance_line_to_line`, `thermal_resistance`, `thermal_time_constant`
- **Reads when stated**: —
- **Base**: [`M4.ripple`](#rung-m4-ripple)
- **Fallback chain**: [`M5.dcmotor`](#rung-m5-dcmotor) → [`M4.ripple`](#rung-m4-ripple) → [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **KRAUSE_2013**: Krause, Wasynczuk, Sudhoff, Pekarek (2013). Analysis of Electric Machinery and Drive Systems, 3rd ed. Wiley-IEEE Press. [doi:10.1002/9781118524336](https://doi.org/10.1002/9781118524336) (book). What the model uses: the PM machine's electrical model: R, L, back-EMF, the voltage ceiling
    - **KRISHNAN_2010**: Krishnan (2010). Permanent Magnet Synchronous and Brushless DC Motor Drives. CRC Press. [doi:10.1201/9781420014235](https://doi.org/10.1201/9781420014235) (book). What the model uses: field-oriented current loops of PM drives
    - **MUJOCO_DCMOTOR**: MuJoCo (2026). XML reference: the dcmotor actuator. [https://mujoco.readthedocs.io/en/stable/XMLreference.html#actuator-dcmotor](https://mujoco.readthedocs.io/en/stable/XMLreference.html#actuator-dcmotor) (doc). What the model uses: robotparts' M5.dcmotor: electrics, heat, cogging and LuGre as MuJoCo takes them

## M5.wear — Bearing friction that grows with hours { #rung-m5-wear }

Variants on rung M5: [`M5.dcmotor`](#rung-m5-dcmotor).

=== "Equation"

    ```text
    breakaway_torque and coulomb_friction both grow by friction_growth·h (the
    Stribeck drop stays)
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/bldc/ladder.py" linenums="165"
    --8<-- "src/robot_models/actuators/servo/bldc/ladder.py:165:181"
    ```

- **Parameters**: 35 (12 needed + 23 when stated)
- **Needs (new over its base)**: `friction_growth`
- **Reads when stated**: —
- **Base**: [`M5.dcmotor`](#rung-m5-dcmotor)
- **Fallback chain**: [`M5.wear`](#rung-m5-wear) → [`M5.dcmotor`](#rung-m5-dcmotor) → [`M4.ripple`](#rung-m4-ripple) → [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Wears**: `breakaway_torque` grows with deployment hours (h), linear law `p(u) = p0 + k·u`, at rate `friction_growth`
- **Wears**: `coulomb_friction` grows with deployment hours (h), linear law `p(u) = p0 + k·u`, at rate `friction_growth`
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **LU_MEEKER_1993**: Lu, Meeker (1993). Using degradation measures to estimate a time-to-failure distribution. Technometrics. [doi:10.1080/00401706.1993.10485038](https://doi.org/10.1080/00401706.1993.10485038). What the model uses: a degradation path in usage, linear the simplest, crossing a failure threshold
    - **ARMSTRONG_1994**: Armstrong-Hélouvry, Dupont, Canudas de Wit (1994). A survey of models, analysis tools and compensation methods for the control of machines with friction. Automatica. [doi:10.1016/0005-1098(94)90209-7](https://doi.org/10.1016/0005-1098%2894%2990209-7). What the model uses: Coulomb, viscous and Stribeck friction

## M6.residual — Grey-box residual on M5.wear { #rung-m6-residual }

=== "Equation"

    ```text
    M5.wear + an MLP residual shaft torque from 3 samples of q-axis current,
    rotor speed and winding temperature
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/bldc/ladder.py" linenums="182"
    --8<-- "src/robot_models/actuators/servo/bldc/ladder.py:182:189"
    ```

- **Parameters**: 35 (12 needed + 23 when stated; plus the residual's weights, not counted)
- **Needs (new over its base)**: —
- **Reads when stated**: —
- **Base**: [`M5.wear`](#rung-m5-wear)
- **Fallback chain**: [`M6.residual`](#rung-m6-residual) → [`M5.wear`](#rung-m5-wear) → [`M5.dcmotor`](#rung-m5-dcmotor) → [`M4.ripple`](#rung-m4-ripple) → [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **NGUYEN_TUONG_2010**: Nguyen-Tuong, Peters (2010). Using model knowledge for learning inverse dynamics. IEEE International Conference on Robotics and Automation. [doi:10.1109/ROBOT.2010.5509858](https://doi.org/10.1109/ROBOT.2010.5509858). What the model uses: a physics model plus a learned residual
    - **ZENG_2020**: Zeng, Song, Lee, Rodriguez, Funkhouser (2020). TossingBot: learning to throw arbitrary objects with residual physics. IEEE Transactions on Robotics. [doi:10.1109/TRO.2020.2988642](https://doi.org/10.1109/TRO.2020.2988642). What the model uses: residual physics: learn what the physics estimate misses

## M7.learned — Black-box network { #rung-m7-learned }

=== "Equation"

    ```text
    an MLP over 3 samples of q-axis current command and rotor speed → shaft
    torque
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/bldc/ladder.py" linenums="190"
    --8<-- "src/robot_models/actuators/servo/bldc/ladder.py:190:196"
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

# Outside

`bldc_motor` **has no outside**: a motor sits inside an integrated_servo, whose driver is the one talked to ([PEP 0009](../../peps/0009-which-types-have-an-outside.md)). So it has parameters, models and a generic part only. The part types with an outside: [`camera`](camera.md), [`conveyor`](conveyor.md), [`depth_camera`](depth_camera.md), [`encoder`](encoder.md), [`gripper`](gripper.md), [`hyperspectral_camera`](hyperspectral_camera.md), [`integrated_servo`](integrated_servo.md), [`light`](light.md).

# Generic

The generic part: a `bldc_motor` with a default for every parameter, and a reasonable range for most, each with its basis (its parameters; the generic driver that runs a part is under [Outside](#outside)). Read from `robot_models.generic.defaults('bldc_motor')` (source: [`generic/by_type/bldc_motor.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/bldc_motor.py)). Spec: [PEP 0006](../../peps/0006-generic-parts.md).

Bases:

- **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
- **typical**: a typical value or range a cited work reports
- **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

## Example

```python
from robot_models.generic import generic

part = generic("bldc_motor", kt=0.2)
print(part)

print(part.kt)
print(part.source("kt"))

print(part.source("rotor_inertia"))
```

Prints:

```text
GenericPart(bldc_motor: 35 values, set by you: kt=0.2)
0.2
generic bldc_motor: set by the caller
generic bldc_motor: default (chosen: an 80 mm low-kv outrunner)
```

## Defaults and ranges

Values in the parameter's SI unit. A value outside its range raises `OutsideRange` unless `allow_outside=True`.

| parameter | SI unit | default | basis: why | range | range basis: why | reference |
| --- | --- | --- | --- | --- | --- | --- |
| [`kt`](#param-kt) | N·m/A | `0.1` | chosen: an 80 mm low-kv outrunner | `[0.001, 10.0]` | chosen: an 80 mm low-kv outrunner | — |
| [`rotor_inertia`](#param-rotor_inertia) | kg·m² | `6e-05` | chosen: an 80 mm low-kv outrunner | `[1e-08, 1.0]` | chosen: an 80 mm low-kv outrunner | — |
| [`peak_torque`](#param-peak_torque) | N·m | `2.2` | chosen: kt × max_phase_current | `[0.001, 500.0]` | chosen: kt × max_phase_current | — |
| [`rated_torque`](#param-rated_torque) | N·m | `0.78` | chosen: kt × rated_phase_current | `[0.0005, 300.0]` | chosen: kt × rated_phase_current | — |
| [`max_output_speed`](#param-max_output_speed) | rad/s | `200.0` | chosen: kv × nominal_voltage | `[1.0, 10000.0]` | chosen: kv × nominal_voltage | — |
| [`rated_speed`](#param-rated_speed) | rad/s | `150.0` | chosen: three quarters of no-load speed | `[0.5, 10000.0]` | chosen: three quarters of no-load speed | — |
| [`rated_power`](#param-rated_power) | W | `117.0` | chosen: rated_torque × rated_speed | `[0.1, 50000.0]` | chosen: rated_torque × rated_speed | — |
| [`nominal_voltage`](#param-nominal_voltage) | V | `24.0` | chosen: a common low-voltage bus | `[3.0, 600.0]` | chosen: a common low-voltage bus | — |
| [`voltage_min`](#param-voltage_min) | V | `12.0` | chosen: half the nominal bus | `[1.0, 600.0]` | chosen: half the nominal bus | — |
| [`voltage_max`](#param-voltage_max) | V | `48.0` | chosen: twice the nominal bus | `[3.0, 1000.0]` | chosen: twice the nominal bus | — |
| [`rated_phase_current`](#param-rated_phase_current) | A | `7.8` | chosen: a continuous current for this size | `[0.01, 500.0]` | chosen: a continuous current for this size | — |
| [`max_phase_current`](#param-max_phase_current) | A | `22.0` | chosen: a peak current for this size | `[0.01, 1000.0]` | chosen: a peak current for this size | — |
| [`kv`](#param-kv) | rad/(s·V) | `8.3` | chosen: 200 rad/s over 24 V | `[0.1, 1000.0]` | chosen: 200 rad/s over 24 V | — |
| [`back_emf_constant`](#param-back_emf_constant) | V·s/rad | `0.12` | chosen: 1 / kv | `[0.001, 10.0]` | chosen: 1 / kv | — |
| [`pole_pairs`](#param-pole_pairs) | — | `14` | chosen: a common outrunner pole count | `[1, 50]` | chosen: a common outrunner pole count | — |
| [`encoder_lines`](#param-encoder_lines) | — | `4096` | chosen: a common resolution | `[1, 16777216]` | chosen: a common resolution | — |
| [`encoder_bits`](#param-encoder_bits) | — | `14` | chosen: a common magnetic encoder resolution | `[1, 32]` | chosen: a common magnetic encoder resolution | — |
| [`mass`](#param-mass) | kg | `0.35` | chosen: an 80 mm low-kv outrunner | `[0.005, 50.0]` | chosen: an 80 mm low-kv outrunner | — |
| [`torque_ripple`](#param-torque_ripple) | N·m | `0.002` | chosen: 0.1 % of peak torque | `[0.0, 50.0]` | physical: an amplitude is never negative | — |
| [`outer_diameter`](#param-outer_diameter) | m | `0.08` | chosen: an 80 mm low-kv outrunner | `[0.005, 1.0]` | chosen: an 80 mm low-kv outrunner | — |
| [`axial_length`](#param-axial_length) | m | `0.03` | chosen: an 80 mm low-kv outrunner | `[0.005, 1.0]` | chosen: an 80 mm low-kv outrunner | — |
| [`flange_size`](#param-flange_size) | m | `0.08` | chosen: an 80 mm low-kv outrunner | `[0.005, 1.0]` | chosen: an 80 mm low-kv outrunner | — |
| [`body_length`](#param-body_length) | m | `0.03` | chosen: an 80 mm low-kv outrunner | `[0.005, 1.0]` | chosen: an 80 mm low-kv outrunner | — |
| [`shaft_diameter`](#param-shaft_diameter) | m | `0.008` | chosen: an 80 mm low-kv outrunner | `[0.001, 0.1]` | chosen: an 80 mm low-kv outrunner | — |
| [`coulomb_friction`](#param-coulomb_friction) | N·m | `0.01` | chosen: bearing drag, under 1 % of peak | `[0.0, 10.0]` | physical: friction is never negative | — |
| [`viscous_friction`](#param-viscous_friction) | N·m·s/rad | `2e-05` | chosen: bearing and eddy drag | `[0.0, 1.0]` | physical: viscous friction is never negative | — |
| [`breakaway_torque`](#param-breakaway_torque) | N·m | `0.013` | chosen: a third above coulomb_friction | `[0.0, 10.0]` | physical: friction is never negative | — |
| [`stribeck_velocity`](#param-stribeck_velocity) | rad/s | `0.5` | chosen: the rotor-side speed of the servo's 0.05 rad/s | `[0.0001, 100.0]` | chosen: the rotor-side speed of the servo's 0.05 rad/s | ARMSTRONG_1994 |
| [`stribeck_exponent`](#param-stribeck_exponent) | — | `2.0` | chosen: the Gaussian Stribeck shape | `[0.5, 3.0]` | typical: the shapes friction surveys fit | ARMSTRONG_1994 |
| [`harmonics`](#param-harmonics) | N·m | `()` | chosen: no cogging harmonics: a smooth ideal motor; add (rotor_harmonic, amplitude, phase) | — | — | — |
| [`resistance_line_to_line`](#param-resistance_line_to_line) | Ω | `0.3` | chosen: an 80 mm low-kv outrunner | `[0.001, 100.0]` | chosen: an 80 mm low-kv outrunner | — |
| [`inductance_line_to_line`](#param-inductance_line_to_line) | H | `0.0001` | chosen: an 80 mm low-kv outrunner | `[1e-07, 1.0]` | chosen: an 80 mm low-kv outrunner | — |
| [`thermal_resistance`](#param-thermal_resistance) | K/W | `2.0` | chosen: winding to ambient | `[0.01, 100.0]` | chosen: winding to ambient | — |
| [`thermal_time_constant`](#param-thermal_time_constant) | s | `600.0` | chosen: ten minutes to settle | `[1.0, 100000.0]` | chosen: ten minutes to settle | — |
| [`friction_growth`](#param-friction_growth) | N·m/h | `0.0` | chosen: no wear unless you set it (N·m per hour) | `[0.0, —]` | physical: a wear rate here only grows the parameter | — |
