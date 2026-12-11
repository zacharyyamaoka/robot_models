---
title: gearbox
toc_all_h1: true
---

> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/ladder.py), its datasheet class, its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

**`gearbox`**: A gear stage between a motor and its load.

**8 models** on 7 rungs · 17 parameters across its models · 10 aliases · 0 packed names · 0 deployment-only names · folder `actuators/servo/gearbox/` · datasheet class [`Gearbox`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/gearbox.py) (11 fields), whose typed fields model `M1.datasheet` states.

In code: `ladders()["gearbox"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../../peps/0004-model-ladders-by-type.md).
Projects the notes below name, and what they are: [MuJoCo](../index.md#name-mujoco), [robotparts](../index.md#name-robotparts), [sim2real](../index.md#name-sim2real).

# Parameters

The stock dataclass: `robot_models.actuators.servo.gearbox.gearbox.Gearbox`, one SI number per field, None when a part's datasheet states none. Its fields are what model `M1.datasheet` reads when stated. The Source tab shows [`src/robot_models/actuators/servo/gearbox/gearbox.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/gearbox.py) as written.

=== "Table"

    Every parameter the ladder holds, by the model that first reads it, with every model that reads it, and the line that defines it. — as a unit: dimensionless (a ratio or a count).

    | name | SI unit | shape | meaning | read by models | source |
    | --- | --- | --- | --- | --- | --- |
    | <a id="param-gear_ratio"></a>`gear_ratio` | — | scalar | Input turns per output turn, > 0. | [`M0.ideal`](#rung-m0-ideal), [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.load`](#rung-m3-load), [`M4.drivetrain`](#rung-m4-drivetrain), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L20](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/gearbox.py#L20) |
    | <a id="param-gearbox_input_inertia"></a>`gearbox_input_inertia` | kg·m² | scalar | Inertia referred to the input shaft. | [`M0.ideal`](#rung-m0-ideal), [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.load`](#rung-m3-load), [`M4.drivetrain`](#rung-m4-drivetrain), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L26](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/gearbox.py#L26) |
    | <a id="param-rated_torque"></a>`rated_torque` | N·m | scalar | Continuous torque at the output. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.load`](#rung-m3-load), [`M4.drivetrain`](#rung-m4-drivetrain), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L21](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/gearbox.py#L21) |
    | <a id="param-peak_torque"></a>`peak_torque` | N·m | scalar | Peak torque at the output. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.load`](#rung-m3-load), [`M4.drivetrain`](#rung-m4-drivetrain), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L22](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/gearbox.py#L22) |
    | <a id="param-backlash"></a>`backlash` | rad | scalar | Backlash at the output. | [`M4.drivetrain`](#rung-m4-drivetrain), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual); when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.load`](#rung-m3-load) | [L23](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/gearbox.py#L23) |
    | <a id="param-efficiency"></a>`efficiency` | — | scalar | Power out over power in, at the source's operating point. | [`M3.load`](#rung-m3-load), [`M4.drivetrain`](#rung-m4-drivetrain), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual); when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) | [L24](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/gearbox.py#L24) |
    | <a id="param-mass"></a>`mass` | kg | scalar | Mass as sold. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.load`](#rung-m3-load), [`M4.drivetrain`](#rung-m4-drivetrain), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L27](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/gearbox.py#L27) |
    | <a id="param-outer_diameter"></a>`outer_diameter` | m | scalar | Largest diameter of a round housing. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.load`](#rung-m3-load), [`M4.drivetrain`](#rung-m4-drivetrain), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L28](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/gearbox.py#L28) |
    | <a id="param-axial_length"></a>`axial_length` | m | scalar | Overall length along the axis. | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.load`](#rung-m3-load), [`M4.drivetrain`](#rung-m4-drivetrain), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L29](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/gearbox.py#L29) |
    | <a id="param-max_axial_load"></a>`max_axial_load` | N | scalar | Largest axial load on the output (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.load`](#rung-m3-load), [`M4.drivetrain`](#rung-m4-drivetrain), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L30](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/gearbox.py#L30) |
    | <a id="param-max_radial_load"></a>`max_radial_load` | N | scalar | Largest radial load on the output (catalogue name). | when stated: [`M1.datasheet`](#rung-m1-datasheet), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.load`](#rung-m3-load), [`M4.drivetrain`](#rung-m4-drivetrain), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L31](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/gearbox.py#L31) |
    | <a id="param-coulomb_friction"></a>`coulomb_friction` | N·m | scalar | Coulomb friction torque at the output: the constant torque that opposes motion. | [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.load`](#rung-m3-load), [`M4.drivetrain`](#rung-m4-drivetrain), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L28](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/ladder.py#L28) |
    | <a id="param-viscous_friction"></a>`viscous_friction` | N·m·s/rad | scalar | Viscous friction coefficient at the output. | [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.load`](#rung-m3-load), [`M4.drivetrain`](#rung-m4-drivetrain), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L33](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/ladder.py#L33) |
    | <a id="param-friction_load_coefficient"></a>`friction_load_coefficient` | — | scalar | Extra output friction per N·m of load torque the part transmits: Fc + μ·abs(τ_load). | when stated: [`M3.load`](#rung-m3-load), [`M4.drivetrain`](#rung-m4-drivetrain), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L42](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/ladder.py#L42) |
    | <a id="param-output_friction_fraction"></a>`output_friction_fraction` | — | scalar | The share of the reducer's friction that acts on its output side. | [`M3.load`](#rung-m3-load), [`M4.drivetrain`](#rung-m4-drivetrain), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L47](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/ladder.py#L47) |
    | <a id="param-torsional_stiffness"></a>`torsional_stiffness` | N·m/rad | scalar | Drivetrain stiffness at the output with the rotor held: output torque per radian of twist. | [`M4.drivetrain`](#rung-m4-drivetrain), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L56](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/ladder.py#L56) |
    | <a id="param-backlash_wear"></a>`backlash_wear` | rad/(N·m·rev) | scalar | How fast backlash opens per torque-weighted output revolution (Archard). | [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L65](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/ladder.py#L65) |

=== "Source"

    ```python title="src/robot_models/actuators/servo/gearbox/gearbox.py" linenums="16"
    --8<-- "src/robot_models/actuators/servo/gearbox/gearbox.py:16:31"
    ```

## Aliases

Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

| alias | canonical | unit | note |
| --- | --- | --- | --- |
| `backlash_arcmin` | [`backlash`](#param-backlash) | arcmin |   |
| `backlash_rad` | [`backlash`](#param-backlash) | rad *(canonical)* |   |
| `backlash_wear_rad_per_nm_rev` | [`backlash_wear`](#param-backlash_wear) | rad/(N·m·rev) *(canonical)* |   |
| `gear_stiffness_nm_rad` | [`torsional_stiffness`](#param-torsional_stiffness) | N·m/rad *(canonical)* | Fitted on a mounted unit: it includes the mount's compliance. |
| `length_mm` | [`axial_length`](#param-axial_length) | mm |   |
| `mass_kg` | [`mass`](#param-mass) | kg *(canonical)* |   |
| `mesh_efficiency_eta` | [`efficiency`](#param-efficiency) | dimensionless *(canonical)* | The twin's constant η in τ_out = η·N·τ_in; a datasheet's efficiency is at its stated operating point; μ = (1 − η)/η driving forward. |
| `od_mm` | [`outer_diameter`](#param-outer_diameter) | mm |   |
| `peak_torque_nm` | [`peak_torque`](#param-peak_torque) | N·m *(canonical)* |   |
| `rated_torque_nm` | [`rated_torque`](#param-rated_torque) | N·m *(canonical)* |   |

## Packed names

Names for one array that carries several of these parameters; never read as one parameter.

None.

## Deployment-only names

Names some model reads that are not the type's own: a deployment sets them, or the mount gives them.

None.

# Models

A model key is `M{rung}.{name}`: the rung (M0 to M7) says how much physics it carries, and models on the same rung are variants of each other. Every model reads the parameters of everything below it on its chain.

```mermaid
flowchart BT
  M0_ideal["M0.ideal<br/>An ideal ratio and its<br/>reflected inertia"]
  M1_datasheet["M1.datasheet<br/>The datasheet: the<br/>stated values, nothing<br/>fitted"]
  M2_coulomb_viscous["M2.coulomb_viscous<br/>Coulomb and viscous<br/>friction at the output"]
  M3_load["M3.load<br/>Mesh friction that grows<br/>with the transmitted<br/>load"]
  M4_drivetrain["M4.drivetrain<br/>Backlash and torsional<br/>stiffness"]
  M4_wear["M4.wear<br/>Backlash that opens with<br/>use (Archard)"]
  M6_residual{{"M6.residual<br/>Grey-box residual on<br/>M4.wear"}}
  M7_learned(["M7.learned<br/>Black-box network"])
  M0_ideal --> M1_datasheet
  M1_datasheet --> M2_coulomb_viscous
  M2_coulomb_viscous --> M3_load
  M3_load --> M4_drivetrain
  M4_drivetrain --> M4_wear
  M4_wear --> M6_residual
  M6_residual ~~~ M7_learned
  classDef physics fill:#e8f1fb,stroke:#2f6aa3,color:#10243a
  classDef wear fill:#e8f1fb,stroke:#2f6aa3,color:#10243a,stroke-dasharray:6 3
  classDef residual fill:#fdf0dc,stroke:#b06a00,color:#3a2400
  classDef learned fill:#f1e6fb,stroke:#7a3db3,color:#2a1040
  class M0_ideal,M1_datasheet,M2_coulomb_viscous,M3_load,M4_drivetrain physics
  class M4_wear wear
  class M6_residual residual
  class M7_learned learned
```

Read it bottom up: each solid arrow runs from a model's base to the model that extends it, and a model needs everything below it on its own chain (its fallback). Models on the same rung (the same M number) are variants of each other. Blue box: a physics model; dashed blue box: a wear variant (a parameter that grows with use); amber hexagon: the grey-box residual (M6) on a physics model; purple rounded box: the learned net (M7), which extends no model.

| rung | model | parameters | adds | runs code |
| --- | --- | ---: | --- | --- |
| M0 | [`M0.ideal`](#rung-m0-ideal) An ideal ratio and its reflected inertia | 2 | `gear_ratio`, `gearbox_input_inertia` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/models.py) |
| M1 | [`M1.datasheet`](#rung-m1-datasheet) The datasheet: the stated values, nothing fitted | 11 (2 needed + 9 when stated) | — (+9 when stated) | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/models.py) |
| M2 | [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) Coulomb and viscous friction at the output | 13 (4 needed + 9 when stated) | `coulomb_friction`, `viscous_friction` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/models.py) |
| M3 | [`M3.load`](#rung-m3-load) Mesh friction that grows with the transmitted load | 15 (6 needed + 9 when stated) | `efficiency`, `output_friction_fraction` (+1 when stated) | no |
| M4 | [`M4.drivetrain`](#rung-m4-drivetrain) Backlash and torsional stiffness | 16 (8 needed + 8 when stated) | `backlash`, `torsional_stiffness` | **yes**: [`backlash.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/backlash.py) |
| M4 | [`M4.wear`](#rung-m4-wear) Backlash that opens with use (Archard) | 17 (9 needed + 8 when stated) | `backlash_wear` | no |
| M6 | [`M6.residual`](#rung-m6-residual) Grey-box residual on M4.wear | 17 (9 needed + 8 when stated; plus the residual's weights, not counted) | — | no |
| M7 | [`M7.learned`](#rung-m7-learned) Black-box network | 0 (named; the net's weights are not counted) | — | no |

**About this ladder**, from the docstring of its [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/ladder.py):

The ladder climbs from the ideal ratio (M0) through the datasheet's stated values (M1), no-load friction (M2),
friction that grows with the transmitted load (M3) and backlash with torsional stiffness (M4), to backlash that opens
with use (M4.wear), a grey-box residual (M6) and a black-box network (M7).

Its vocabulary is the `Gearbox` datasheet's typed fields (which M1 states) plus the names a fit adds on the models
above. A gearbox has no packed names and no deployment-only names: its parameters are all its own.

Spec: PEP 0004 §5.4 and §6.3.

## M0.ideal — An ideal ratio and its reflected inertia { #rung-m0-ideal }

*the actuator's M0.ideal for a reducer.*

=== "Equation"

    ```text
    q_out = q_in/gear_ratio; reflected inertia =
    gear_ratio²·gearbox_input_inertia
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/gearbox/ladder.py" linenums="83"
    --8<-- "src/robot_models/actuators/servo/gearbox/ladder.py:83:92"
    ```

- **Parameters**: 2
- **Needs (new over its base)**: `gear_ratio`, `gearbox_input_inertia`
- **Reads when stated**: —
- **Base**: none: the root of the ladder
- **Fallback chain**: [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: **yes**: [`actuators/servo/gearbox/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/models.py), the forward model and its fit: `IdealGearbox`, `output_speed`, `reflected_inertia`, `gearbox_torque`, `input_torque_for`
- **References**:
    - **SICILIANO_2009**: Siciliano, Sciavicco, Villani, Oriolo (2009). Robotics: Modelling, Planning and Control. Springer. [doi:10.1007/978-1-84628-642-1](https://doi.org/10.1007/978-1-84628-642-1) (book). What the model uses: rigid-body joint dynamics and reflected inertia
    - **MUJOCO_ARMATURE**: MuJoCo (2026). XML reference: joint armature. [https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-joint-armature](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-joint-armature) (doc). What the model uses: the rotor's inertia reflected through the gear, as the simulator takes it

## M1.datasheet — The datasheet: the stated values, nothing fitted { #rung-m1-datasheet }

=== "Equation"

    ```text
    the ideal ratio, with τ_out = efficiency·gear_ratio·τ_in when efficiency is
    stated
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/gearbox/ladder.py" linenums="93"
    --8<-- "src/robot_models/actuators/servo/gearbox/ladder.py:93:105"
    ```

- **Parameters**: 11 (2 needed + 9 when stated)
- **Needs (new over its base)**: —
- **Reads when stated**: every `Gearbox` field its base does not hold (9 names; see [Parameters](#parameters))
- **Base**: [`M0.ideal`](#rung-m0-ideal)
- **Fallback chain**: [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: **yes**: [`actuators/servo/gearbox/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/models.py), the forward model and its fit: `DatasheetGearbox`, `output_speed`, `gearbox_torque`, `input_torque_for`
- **References**:
    - **SICILIANO_2009**: Siciliano, Sciavicco, Villani, Oriolo (2009). Robotics: Modelling, Planning and Control. Springer. [doi:10.1007/978-1-84628-642-1](https://doi.org/10.1007/978-1-84628-642-1) (book). What the model uses: rigid-body joint dynamics and reflected inertia

## M2.coulomb_viscous — Coulomb and viscous friction at the output { #rung-m2-coulomb_viscous }

*the actuator's M2 on a reducer, its no-load running torque: robotparts' load model requires both, and its coverage ruler asks a gearbox's M2 for coulomb_friction.*

=== "Equation"

    ```text
    τ_r = coulomb_friction·sign(v) + viscous_friction·v at the output
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/gearbox/ladder.py" linenums="106"
    --8<-- "src/robot_models/actuators/servo/gearbox/ladder.py:106:116"
    ```

- **Parameters**: 13 (4 needed + 9 when stated)
- **Needs (new over its base)**: `coulomb_friction`, `viscous_friction`
- **Reads when stated**: —
- **Base**: [`M1.datasheet`](#rung-m1-datasheet)
- **Fallback chain**: [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: **yes**: [`actuators/servo/gearbox/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/models.py), the forward model and its fit: `CoulombViscousGearbox`, `output_speed`, `gearbox_torque`, `input_torque_for`
- **References**:
    - **ARMSTRONG_1994**: Armstrong-Hélouvry, Dupont, Canudas de Wit (1994). A survey of models, analysis tools and compensation methods for the control of machines with friction. Automatica. [doi:10.1016/0005-1098(94)90209-7](https://doi.org/10.1016/0005-1098%2894%2990209-7). What the model uses: Coulomb, viscous and Stribeck friction
    - **OLSSON_1998**: Olsson, Åström, Canudas de Wit, Gäfvert, Lischinsky (1998). Friction models and friction compensation. European Journal of Control. [doi:10.1016/S0947-3580(98)70113-X](https://doi.org/10.1016/S0947-3580%2898%2970113-X). What the model uses: static friction models from Coulomb + viscous to Stribeck

## M3.load — Mesh friction that grows with the transmitted load { #rung-m3-load }

*sim2real's gearbox M3. efficiency (η) is needed; friction_load_coefficient (μ) is read only when a source states μ, and then the two agree: driving forward μ = (1 − η)/η.*

=== "Equation"

    ```text
    τ_out = efficiency·gear_ratio·τ_in; output_friction_fraction of the friction
    acts on the output side
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/gearbox/ladder.py" linenums="117"
    --8<-- "src/robot_models/actuators/servo/gearbox/ladder.py:117:133"
    ```

- **Parameters**: 15 (6 needed + 9 when stated)
- **Needs (new over its base)**: `efficiency`, `output_friction_fraction`
- **Reads when stated**: `friction_load_coefficient`
- **Base**: [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous)
- **Fallback chain**: [`M3.load`](#rung-m3-load) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **KIRCANSKI_1997**: Kircanski, Goldenberg (1997). An experimental study of nonlinear stiffness, hysteresis, and friction effects in robot joints with harmonic drives and torque sensors. The International Journal of Robotics Research. [doi:10.1177/027836499701600207](https://doi.org/10.1177/027836499701600207). What the model uses: load-dependent friction and torsional stiffness measured in a joint
    - **OLSSON_1998**: Olsson, Åström, Canudas de Wit, Gäfvert, Lischinsky (1998). Friction models and friction compensation. European Journal of Control. [doi:10.1016/S0947-3580(98)70113-X](https://doi.org/10.1016/S0947-3580%2898%2970113-X). What the model uses: static friction models from Coulomb + viscous to Stribeck

## M4.drivetrain — Backlash and torsional stiffness { #rung-m4-drivetrain }

Variants on rung M4: [`M4.wear`](#rung-m4-wear).

=== "Equation"

    ```text
    q_out = q_in/gear_ratio + lash(τ, backlash) + τ/torsional_stiffness
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/gearbox/ladder.py" linenums="134"
    --8<-- "src/robot_models/actuators/servo/gearbox/ladder.py:134:142"
    ```

- **Parameters**: 16 (8 needed + 8 when stated)
- **Needs (new over its base)**: `backlash`, `torsional_stiffness`
- **Reads when stated**: —
- **Base**: [`M3.load`](#rung-m3-load)
- **Fallback chain**: [`M4.drivetrain`](#rung-m4-drivetrain) → [`M3.load`](#rung-m3-load) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: **yes**: [`actuators/servo/gearbox/backlash.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/gearbox/backlash.py), the backlash and compliance model, forward and inverse
- **References**:
    - **KIRCANSKI_1997**: Kircanski, Goldenberg (1997). An experimental study of nonlinear stiffness, hysteresis, and friction effects in robot joints with harmonic drives and torque sensors. The International Journal of Robotics Research. [doi:10.1177/027836499701600207](https://doi.org/10.1177/027836499701600207). What the model uses: load-dependent friction and torsional stiffness measured in a joint
    - **NORDIN_2002**: Nordin, Gutman (2002). Controlling mechanical systems with backlash—a survey. Automatica. [doi:10.1016/S0005-1098(02)00047-X](https://doi.org/10.1016/S0005-1098%2802%2900047-X). What the model uses: dead-zone backlash between motor and load
    - **TUTTLE_1996**: Tuttle, Seering (1996). A nonlinear model of a harmonic drive gear transmission. IEEE Transactions on Robotics and Automation. [doi:10.1109/70.499819](https://doi.org/10.1109/70.499819). What the model uses: a gear's compliance, friction and kinematic error

## M4.wear — Backlash that opens with use (Archard) { #rung-m4-wear }

Variants on rung M4: [`M4.drivetrain`](#rung-m4-drivetrain).

=== "Equation"

    ```text
    backlash(u) = backlash + backlash_wear·Σ|τ|·Δrev, over the output
    revolutions Δrev
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/gearbox/ladder.py" linenums="143"
    --8<-- "src/robot_models/actuators/servo/gearbox/ladder.py:143:160"
    ```

- **Parameters**: 17 (9 needed + 8 when stated)
- **Needs (new over its base)**: `backlash_wear`
- **Reads when stated**: —
- **Base**: [`M4.drivetrain`](#rung-m4-drivetrain)
- **Fallback chain**: [`M4.wear`](#rung-m4-wear) → [`M4.drivetrain`](#rung-m4-drivetrain) → [`M3.load`](#rung-m3-load) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Wears**: `backlash` grows with torque-weighted output revolutions (N·m·rev), archard law `p(u) = p0 + k·Σ(load·distance): wear grows with the load carried times the distance slid`, at rate `backlash_wear`
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **ARCHARD_1953**: Archard (1953). Contact and rubbing of flat surfaces. Journal of Applied Physics. [doi:10.1063/1.1721448](https://doi.org/10.1063/1.1721448). What the model uses: wear volume grows with the load carried times the distance slid
    - **FLODIN_1997**: Flodin, Andersson (1997). Simulation of mild wear in spur gears. Wear. [doi:10.1016/S0043-1648(96)07467-4](https://doi.org/10.1016/S0043-1648%2896%2907467-4). What the model uses: Archard's law on gear teeth: the flank wear that opens backlash

## M6.residual — Grey-box residual on M4.wear { #rung-m6-residual }

=== "Equation"

    ```text
    M4.wear + an MLP residual transmission error from 3 samples of input angle,
    output torque and input speed
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/gearbox/ladder.py" linenums="161"
    --8<-- "src/robot_models/actuators/servo/gearbox/ladder.py:161:170"
    ```

- **Parameters**: 17 (9 needed + 8 when stated; plus the residual's weights, not counted)
- **Needs (new over its base)**: —
- **Reads when stated**: —
- **Base**: [`M4.wear`](#rung-m4-wear)
- **Fallback chain**: [`M6.residual`](#rung-m6-residual) → [`M4.wear`](#rung-m4-wear) → [`M4.drivetrain`](#rung-m4-drivetrain) → [`M3.load`](#rung-m3-load) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M1.datasheet`](#rung-m1-datasheet) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **NGUYEN_TUONG_2010**: Nguyen-Tuong, Peters (2010). Using model knowledge for learning inverse dynamics. IEEE International Conference on Robotics and Automation. [doi:10.1109/ROBOT.2010.5509858](https://doi.org/10.1109/ROBOT.2010.5509858). What the model uses: a physics model plus a learned residual
    - **ZENG_2020**: Zeng, Song, Lee, Rodriguez, Funkhouser (2020). TossingBot: learning to throw arbitrary objects with residual physics. IEEE Transactions on Robotics. [doi:10.1109/TRO.2020.2988642](https://doi.org/10.1109/TRO.2020.2988642). What the model uses: residual physics: learn what the physics estimate misses

## M7.learned — Black-box network { #rung-m7-learned }

=== "Equation"

    ```text
    an MLP over 5 samples of input angle, input speed and output torque → output
    angle error
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/gearbox/ladder.py" linenums="171"
    --8<-- "src/robot_models/actuators/servo/gearbox/ladder.py:171:180"
    ```

- **Parameters**: 0 (named; the net's weights are not counted)
- **Needs (new over its base)**: —
- **Reads when stated**: —
- **Base**: none: a learned net extends no model
- **Fallback chain**: [`M7.learned`](#rung-m7-learned)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **HWANGBO_2019**: Hwangbo, Lee, Dosovitskiy, Bellicoso, Tsounis, Koltun, Hutter (2019). Learning agile and dynamic motor skills for legged robots. Science Robotics. [doi:10.1126/scirobotics.aau5872](https://doi.org/10.1126/scirobotics.aau5872). What the model uses: ANYmal's actuator net: an MLP over position error and velocity at t, t − 10 ms, t − 20 ms, 3 × 32 softsign (arXiv:1901.08652)
    - **ZHU_2025**: Zhu, Tanaka, Rafeedi, Hong (2025). Cycloidal quasi-direct drive actuator designs with learning-based torque estimation for legged robotics. arXiv:2410.16591. [https://arxiv.org/abs/2410.16591](https://arxiv.org/abs/2410.16591) (preprint). What the model uses: a longer history (a 30-step GRU) when ripple or backlash matter

# Outside

`gearbox` **has no outside**: a gearbox sits inside an integrated_servo, whose driver is the one talked to ([PEP 0009](../../peps/0009-which-types-have-an-outside.md)). So it has parameters, models and a generic part only. The part types with an outside: [`camera`](camera.md), [`conveyor`](conveyor.md), [`depth_camera`](depth_camera.md), [`encoder`](encoder.md), [`gripper`](gripper.md), [`hyperspectral_camera`](hyperspectral_camera.md), [`integrated_servo`](integrated_servo.md), [`light`](light.md).

# Generic

The generic part: a `gearbox` with a default for every parameter, and a reasonable range for most, each with its basis (its parameters; the generic driver that runs a part is under [Outside](#outside)). Read from `robot_models.generic.defaults('gearbox')` (source: [`generic/by_type/gearbox.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/gearbox.py)). Spec: [PEP 0006](../../peps/0006-generic-parts.md).

Bases:

- **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
- **typical**: a typical value or range a cited work reports
- **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

## Example

```python
from robot_models.generic import generic

part = generic("gearbox", gear_ratio=20.0)
print(part)

print(part.gear_ratio)
print(part.source("gear_ratio"))

print(part.source("rated_torque"))
```

Prints:

```text
GenericPart(gearbox: 17 values, set by you: gear_ratio=20.0)
20.0
generic gearbox: set by the caller
generic gearbox: default (chosen: a single planetary stage of this size)
```

## Defaults and ranges

Values in the parameter's SI unit. A value outside its range raises `OutsideRange` unless `allow_outside=True`.

| parameter | SI unit | default | basis: why | range | range basis: why | reference |
| --- | --- | --- | --- | --- | --- | --- |
| [`gear_ratio`](#param-gear_ratio) | — | `10.0` | chosen: a quasi-direct-drive ratio | `[1.0, 500.0]` | physical: 1 is no reduction; above a few hundred no joint reducer is built | — |
| [`rated_torque`](#param-rated_torque) | N·m | `7.0` | chosen: a single planetary stage of this size | `[0.005, 1000.0]` | chosen: a single planetary stage of this size | — |
| [`peak_torque`](#param-peak_torque) | N·m | `20.0` | chosen: a single planetary stage of this size | `[0.01, 2000.0]` | chosen: a single planetary stage of this size | — |
| [`backlash`](#param-backlash) | rad | `0.002` | chosen: about 0.1 degree | `[0.0, 0.1]` | physical: backlash is never negative | — |
| [`efficiency`](#param-efficiency) | — | `0.9` | chosen: a single planetary stage of this size | `[0.05, 1.0]` | physical: power out never exceeds power in | — |
| [`gearbox_input_inertia`](#param-gearbox_input_inertia) | kg·m² | `5e-06` | chosen: a single planetary stage of this size | `[0.0, 0.1]` | chosen: a single planetary stage of this size | — |
| [`mass`](#param-mass) | kg | `0.25` | chosen: a single planetary stage of this size | `[0.005, 100.0]` | chosen: a single planetary stage of this size | — |
| [`outer_diameter`](#param-outer_diameter) | m | `0.08` | chosen: a single planetary stage of this size | `[0.005, 1.0]` | chosen: a single planetary stage of this size | — |
| [`axial_length`](#param-axial_length) | m | `0.03` | chosen: a single planetary stage of this size | `[0.005, 1.0]` | chosen: a single planetary stage of this size | — |
| [`max_axial_load`](#param-max_axial_load) | N | `500.0` | chosen: a single planetary stage of this size | `[1.0, 100000.0]` | chosen: a single planetary stage of this size | — |
| [`max_radial_load`](#param-max_radial_load) | N | `1000.0` | chosen: a single planetary stage of this size | `[1.0, 100000.0]` | chosen: a single planetary stage of this size | — |
| [`coulomb_friction`](#param-coulomb_friction) | N·m | `0.1` | chosen: under 1 % of peak at the output | `[0.0, 100.0]` | physical: friction is never negative | — |
| [`viscous_friction`](#param-viscous_friction) | N·m·s/rad | `0.01` | chosen: a single planetary stage of this size | `[0.0, 100.0]` | physical: viscous friction is never negative | — |
| [`friction_load_coefficient`](#param-friction_load_coefficient) | — | `0.02` | chosen: 2 % more friction per N·m carried | `[0.0, 1.0]` | chosen: 2 % more friction per N·m carried | — |
| [`output_friction_fraction`](#param-output_friction_fraction) | — | `0.5` | chosen: half on each side, for want of a reason to split it | `[0.0, 1.0]` | physical: a share of the whole | — |
| [`torsional_stiffness`](#param-torsional_stiffness) | N·m/rad | `3000.0` | chosen: a single planetary stage of this size | `[1.0, 10000000.0]` | chosen: a single planetary stage of this size | — |
| [`backlash_wear`](#param-backlash_wear) | rad/(N·m·rev) | `0.0` | chosen: no wear unless you set it (rad per N·m·rev) | `[0.0, —]` | physical: a wear rate here only grows the parameter | — |
