---
title: conveyor
toc_all_h1: true
---

> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py), its datasheet class, its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

**`conveyor`**: A belt driven through a drum.

**7 models** on 6 rungs · 14 parameters across its models · 11 aliases · 0 packed names · 2 deployment-only names · folder `conveyors/conveyor/`.

In code: `ladders()["conveyor"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../../peps/0004-model-ladders-by-type.md).
Projects the notes below name, and what they are: [sim2real](../index.md#name-sim2real).

# Parameters

`conveyor` has no datasheet class yet, so its stock parameters are its ladder's vocabulary. The Source tab shows its definitions in [`src/robot_models/conveyors/conveyor/ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py) as written.

=== "Table"

    Every parameter the ladder holds, by the model that first reads it, with every model that reads it, and the line that defines it. — as a unit: dimensionless (a ratio or a count).

    | name | SI unit | shape | meaning | read by models | source |
    | --- | --- | --- | --- | --- | --- |
    | <a id="param-drum_radius"></a>`drum_radius` | m | scalar | Radius of the drive drum the belt wraps. | [`M0.ideal`](#rung-m0-ideal), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.stretch`](#rung-m4-stretch), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L21](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py#L21) |
    | <a id="param-gear_ratio"></a>`gear_ratio` | — | scalar | Motor turns per drum turn. | [`M0.ideal`](#rung-m0-ideal), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.stretch`](#rung-m4-stretch), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L25](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py#L25) |
    | <a id="param-belt_length"></a>`belt_length` | m | scalar | Length of the belt's carrying run, drum centre to drum centre. | when stated: [`M0.ideal`](#rung-m0-ideal), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.stretch`](#rung-m4-stretch), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L30](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py#L30) |
    | <a id="param-belt_width"></a>`belt_width` | m | scalar | Width of the belt. | when stated: [`M0.ideal`](#rung-m0-ideal), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.stretch`](#rung-m4-stretch), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L34](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py#L34) |
    | <a id="param-max_belt_speed"></a>`max_belt_speed` | m/s | scalar | The highest belt speed the conveyor is rated or set to run at. | when stated: [`M0.ideal`](#rung-m0-ideal), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.stretch`](#rung-m4-stretch), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L38](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py#L38) |
    | <a id="param-moving_mass"></a>`moving_mass` | kg | scalar | The moving mass referred to the belt: belt, drum and reflected rotor. | [`M0.ideal`](#rung-m0-ideal), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.stretch`](#rung-m4-stretch), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L42](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py#L42) |
    | <a id="param-coulomb_friction"></a>`coulomb_friction` | N | scalar | Coulomb friction force on the belt: the constant force that opposes its motion. | [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.stretch`](#rung-m4-stretch), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L47](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py#L47) |
    | <a id="param-viscous_friction"></a>`viscous_friction` | N·s/m | scalar | Viscous friction coefficient on the belt. | [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck), [`M4.stretch`](#rung-m4-stretch), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L51](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py#L51) |
    | <a id="param-breakaway_force"></a>`breakaway_force` | N | scalar | Static friction on the belt: the force that starts it moving from rest. | [`M3.stribeck`](#rung-m3-stribeck), [`M4.stretch`](#rung-m4-stretch), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L56](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py#L56) |
    | <a id="param-stribeck_velocity"></a>`stribeck_velocity` | m/s | scalar | Belt speed over which friction falls from breakaway_force to coulomb_friction. | [`M3.stribeck`](#rung-m3-stribeck), [`M4.stretch`](#rung-m4-stretch), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L60](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py#L60) |
    | <a id="param-stretch_stiffness"></a>`stretch_stiffness` | N/m | scalar | The belt's stiffness along its length, between drum and load. | [`M4.stretch`](#rung-m4-stretch), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L65](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py#L65) |
    | <a id="param-stretch_damping"></a>`stretch_damping` | N·s/m | scalar | Damping of the belt's stretch between drum and load. | [`M4.stretch`](#rung-m4-stretch), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L69](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py#L69) |
    | <a id="param-drum_mass"></a>`drum_mass` | kg | scalar | The drive side's mass referred to the belt, read from M4: the drum and the reflected rotor; moving_mass less drum_mass moves with the load. | [`M4.stretch`](#rung-m4-stretch), [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L73](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py#L73) |
    | <a id="param-friction_growth"></a>`friction_growth` | N/km | scalar | How fast the friction level grows per kilometre of belt travel (idlers and slider bed wearing); breakaway_force and coulomb_friction grow together. | [`M4.wear`](#rung-m4-wear), [`M6.residual`](#rung-m6-residual) | [L79](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py#L79) |

=== "Source"

    ```python title="src/robot_models/conveyors/conveyor/ladder.py" linenums="21"
    --8<-- "src/robot_models/conveyors/conveyor/ladder.py:21:83"
    ```

## Aliases

Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

| alias | canonical | unit | note |
| --- | --- | --- | --- |
| `belt_length_m` | [`belt_length`](#param-belt_length) | m *(canonical)* |   |
| `belt_width_m` | [`belt_width`](#param-belt_width) | m *(canonical)* |   |
| `coulomb_growth_n_per_km` | [`friction_growth`](#param-friction_growth) | N/km *(canonical)* |   |
| `coulomb_n` | [`coulomb_friction`](#param-coulomb_friction) | N *(canonical)* |   |
| `drum_radius_m` | [`drum_radius`](#param-drum_radius) | m *(canonical)* |   |
| `drum_radius_mm` | [`drum_radius`](#param-drum_radius) | mm |   |
| `moving_mass_kg` | [`moving_mass`](#param-moving_mass) | kg *(canonical)* |   |
| `static_n` | [`breakaway_force`](#param-breakaway_force) | N *(canonical)* |   |
| `stretch_damping_n_s_m` | [`stretch_damping`](#param-stretch_damping) | N·s/m *(canonical)* |   |
| `stretch_stiffness_n_m` | [`stretch_stiffness`](#param-stretch_stiffness) | N/m *(canonical)* |   |
| `viscous_n_s_m` | [`viscous_friction`](#param-viscous_friction) | N·s/m *(canonical)* |   |

## Packed names

Names for one array that carries several of these parameters; never read as one parameter.

None.

## Deployment-only names

Names some model reads that are not the type's own: a deployment sets them, or the mount gives them.

- *assembly*: a property of where the part is mounted (the station's gravity, a base frame): the description's.
- *config*: a setting a deployment writes (a gain, a cap, a rate): read from its config, never fitted to the type.

| name | role | where it belongs |
| --- | --- | --- |
| `encoder_counts_per_m` | config | Derived from the encoder, the ratio and the drum radius. |
| `load_mass_kg` | assembly | The parcels on the belt: the deployment's. |

# Models

A model key is `M{rung}.{name}`: the rung (M0 to M7) says how much physics it carries, and models on the same rung are variants of each other. Every model reads the parameters of everything below it on its chain.

```mermaid
flowchart BT
  M0_ideal["M0.ideal<br/>An ideal belt:<br/>kinematics and a rigid<br/>mass"]
  M2_coulomb_viscous["M2.coulomb_viscous<br/>Coulomb and viscous<br/>friction on the belt"]
  M3_stribeck["M3.stribeck<br/>Static friction<br/>(Stribeck)"]
  M4_stretch["M4.stretch<br/>Belt stretch: drum and<br/>load as two masses"]
  M4_wear["M4.wear<br/>Friction that grows with<br/>belt distance"]
  M6_residual{{"M6.residual<br/>Grey-box residual on<br/>M4.wear"}}
  M7_learned(["M7.learned<br/>Black-box network"])
  M0_ideal --> M2_coulomb_viscous
  M2_coulomb_viscous --> M3_stribeck
  M3_stribeck --> M4_stretch
  M4_stretch --> M4_wear
  M4_wear --> M6_residual
  M6_residual ~~~ M7_learned
  classDef physics fill:#e8f1fb,stroke:#2f6aa3,color:#10243a
  classDef wear fill:#e8f1fb,stroke:#2f6aa3,color:#10243a,stroke-dasharray:6 3
  classDef residual fill:#fdf0dc,stroke:#b06a00,color:#3a2400
  classDef learned fill:#f1e6fb,stroke:#7a3db3,color:#2a1040
  class M0_ideal,M2_coulomb_viscous,M3_stribeck,M4_stretch physics
  class M4_wear wear
  class M6_residual residual
  class M7_learned learned
```

Read it bottom up: each solid arrow runs from a model's base to the model that extends it, and a model needs everything below it on its own chain (its fallback). Models on the same rung (the same M number) are variants of each other. Blue box: a physics model; dashed blue box: a wear variant (a parameter that grows with use); amber hexagon: the grey-box residual (M6) on a physics model; purple rounded box: the learned net (M7), which extends no model.

| rung | model | parameters | adds | runs code |
| --- | --- | ---: | --- | --- |
| M0 | [`M0.ideal`](#rung-m0-ideal) An ideal belt: kinematics and a rigid mass | 6 (3 needed + 3 when stated) | `drum_radius`, `gear_ratio`, `moving_mass` (+3 when stated) | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/models.py) |
| M2 | [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) Coulomb and viscous friction on the belt | 8 (5 needed + 3 when stated) | `coulomb_friction`, `viscous_friction` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/models.py) |
| M3 | [`M3.stribeck`](#rung-m3-stribeck) Static friction (Stribeck) | 10 (7 needed + 3 when stated) | `breakaway_force`, `stribeck_velocity` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/models.py) |
| M4 | [`M4.stretch`](#rung-m4-stretch) Belt stretch: drum and load as two masses | 13 (10 needed + 3 when stated) | `stretch_stiffness`, `stretch_damping`, `drum_mass` | no |
| M4 | [`M4.wear`](#rung-m4-wear) Friction that grows with belt distance | 14 (11 needed + 3 when stated) | `friction_growth` | no |
| M6 | [`M6.residual`](#rung-m6-residual) Grey-box residual on M4.wear | 14 (11 needed + 3 when stated; plus the residual's weights, not counted) | — | no |
| M7 | [`M7.learned`](#rung-m7-learned) Black-box network | 0 (named; the net's weights are not counted) | — | no |

**About this ladder**, from the docstring of its [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py):

The ladder climbs from an ideal belt (the drum's turns become belt travel, a rigid mass moves under a force) through
friction on the belt, the belt's stretch between drum and load (where the moving mass splits into the drive side's and
the load side's), and friction that grows with the belt's distance, to a grey-box residual and a black-box network. Its
models are numbered by the actuator's layers (sim2real's decision, the same M2 and M3 friction models, here as forces on
the belt); there is no M1 because the type has no Datasheet class yet.

Spec: PEP 0004 §5.12 and §6.11.

## M0.ideal — An ideal belt: kinematics and a rigid mass { #rung-m0-ideal }

*numbered by the actuator's layers (sim2real's decision); no M1: no Datasheet class yet.*

=== "Equation"

    ```text
    x = θ_motor·drum_radius/gear_ratio; (moving_mass + load)·ẍ = F
    ```

=== "Source"

    ```python title="src/robot_models/conveyors/conveyor/ladder.py" linenums="93"
    --8<-- "src/robot_models/conveyors/conveyor/ladder.py:93:107"
    ```

- **Parameters**: 6 (3 needed + 3 when stated)
- **Needs (new over its base)**: `drum_radius`, `gear_ratio`, `moving_mass`
- **Reads when stated**: `belt_length`, `belt_width`, `max_belt_speed`
- **Base**: none: the root of the ladder
- **Fallback chain**: [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: **yes**: [`conveyors/conveyor/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/models.py), the forward model and its fit: `IdealConveyor`, `CoulombViscousConveyor`, `belt_position`, `motor_angle`, `drive_force`, `static_friction_level`, `step_conveyor`, `simulate`, `fit_ideal`
- **References**:
    - **ZHANG_XIA_2011**: Zhang, Xia (2011). Modeling and energy efficiency optimization of belt conveyors. Applied Energy. [doi:10.1016/j.apenergy.2011.03.015](https://doi.org/10.1016/j.apenergy.2011.03.015). What the model uses: a belt conveyor's resistances and drive power

## M2.coulomb_viscous — Coulomb and viscous friction on the belt { #rung-m2-coulomb_viscous }

=== "Equation"

    ```text
    F_f = coulomb_friction·sign(ẋ) + viscous_friction·ẋ
    ```

=== "Source"

    ```python title="src/robot_models/conveyors/conveyor/ladder.py" linenums="108"
    --8<-- "src/robot_models/conveyors/conveyor/ladder.py:108:116"
    ```

- **Parameters**: 8 (5 needed + 3 when stated)
- **Needs (new over its base)**: `coulomb_friction`, `viscous_friction`
- **Reads when stated**: —
- **Base**: [`M0.ideal`](#rung-m0-ideal)
- **Fallback chain**: [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: **yes**: [`conveyors/conveyor/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/models.py), the forward model and its fit: `CoulombViscousConveyor`, `StribeckConveyor`, `fit_coulomb_viscous`
- **References**:
    - **ARMSTRONG_1994**: Armstrong-Hélouvry, Dupont, Canudas de Wit (1994). A survey of models, analysis tools and compensation methods for the control of machines with friction. Automatica. [doi:10.1016/0005-1098(94)90209-7](https://doi.org/10.1016/0005-1098%2894%2990209-7). What the model uses: Coulomb, viscous and Stribeck friction
    - **ZHANG_XIA_2011**: Zhang, Xia (2011). Modeling and energy efficiency optimization of belt conveyors. Applied Energy. [doi:10.1016/j.apenergy.2011.03.015](https://doi.org/10.1016/j.apenergy.2011.03.015). What the model uses: a belt conveyor's resistances and drive power

## M3.stribeck — Static friction (Stribeck) { #rung-m3-stribeck }

*the actuator's M3.stribeck as forces on the belt.*

=== "Equation"

    ```text
    F_f = (coulomb_friction + (breakaway_force −
    coulomb_friction)·exp(−(|ẋ|/stribeck_velocity)²))·sign(ẋ) +
    viscous_friction·ẋ
    ```

=== "Source"

    ```python title="src/robot_models/conveyors/conveyor/ladder.py" linenums="117"
    --8<-- "src/robot_models/conveyors/conveyor/ladder.py:117:131"
    ```

- **Parameters**: 10 (7 needed + 3 when stated)
- **Needs (new over its base)**: `breakaway_force`, `stribeck_velocity`
- **Reads when stated**: —
- **Base**: [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous)
- **Fallback chain**: [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: **yes**: [`conveyors/conveyor/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/models.py), the forward model and its fit: `StribeckConveyor`, `fit_stribeck`
- **References**:
    - **ARMSTRONG_1994**: Armstrong-Hélouvry, Dupont, Canudas de Wit (1994). A survey of models, analysis tools and compensation methods for the control of machines with friction. Automatica. [doi:10.1016/0005-1098(94)90209-7](https://doi.org/10.1016/0005-1098%2894%2990209-7). What the model uses: Coulomb, viscous and Stribeck friction

## M4.stretch — Belt stretch: drum and load as two masses { #rung-m4-stretch }

*M4 splits moving_mass: drum_mass on the drive side of the stretch, the rest moves with the load.*

Variants on rung M4: [`M4.wear`](#rung-m4-wear).

=== "Equation"

    ```text
    drum: drum_mass·ẍ_d = gear_ratio·τ/drum_radius − stretch_stiffness·(x_d −
    x_l) − stretch_damping·(ẋ_d − ẋ_l); load: (moving_mass − drum_mass +
    load)·ẍ_l = the same stretch force − F_f
    ```

=== "Source"

    ```python title="src/robot_models/conveyors/conveyor/ladder.py" linenums="132"
    --8<-- "src/robot_models/conveyors/conveyor/ladder.py:132:145"
    ```

- **Parameters**: 13 (10 needed + 3 when stated)
- **Needs (new over its base)**: `stretch_stiffness`, `stretch_damping`, `drum_mass`
- **Reads when stated**: —
- **Base**: [`M3.stribeck`](#rung-m3-stribeck)
- **Fallback chain**: [`M4.stretch`](#rung-m4-stretch) → [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **SPONG_1987**: Spong (1987). Modeling and control of elastic joint robots. Journal of Dynamic Systems, Measurement, and Control. [doi:10.1115/1.3143860](https://doi.org/10.1115/1.3143860). What the model uses: joint compliance as a spring between motor and link
    - **HE_2017**: He, Pang, Lodewijks (2017). Green operations of belt conveyors by means of speed control. Applied Energy. [doi:10.1016/j.apenergy.2016.12.017](https://doi.org/10.1016/j.apenergy.2016.12.017). What the model uses: a belt conveyor's dynamics under speed changes

## M4.wear — Friction that grows with belt distance { #rung-m4-wear }

Variants on rung M4: [`M4.stretch`](#rung-m4-stretch).

=== "Equation"

    ```text
    breakaway_force and coulomb_friction both grow by friction_growth·s (the
    Stribeck drop stays)
    ```

=== "Source"

    ```python title="src/robot_models/conveyors/conveyor/ladder.py" linenums="146"
    --8<-- "src/robot_models/conveyors/conveyor/ladder.py:146:163"
    ```

- **Parameters**: 14 (11 needed + 3 when stated)
- **Needs (new over its base)**: `friction_growth`
- **Reads when stated**: —
- **Base**: [`M4.stretch`](#rung-m4-stretch)
- **Fallback chain**: [`M4.wear`](#rung-m4-wear) → [`M4.stretch`](#rung-m4-stretch) → [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M0.ideal`](#rung-m0-ideal)
- **Wears**: `breakaway_force` grows with belt distance (km), linear law `p(u) = p0 + k·u`, at rate `friction_growth`
- **Wears**: `coulomb_friction` grows with belt distance (km), linear law `p(u) = p0 + k·u`, at rate `friction_growth`
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **LU_MEEKER_1993**: Lu, Meeker (1993). Using degradation measures to estimate a time-to-failure distribution. Technometrics. [doi:10.1080/00401706.1993.10485038](https://doi.org/10.1080/00401706.1993.10485038). What the model uses: a degradation path in usage, linear the simplest, crossing a failure threshold
    - **ZHANG_XIA_2011**: Zhang, Xia (2011). Modeling and energy efficiency optimization of belt conveyors. Applied Energy. [doi:10.1016/j.apenergy.2011.03.015](https://doi.org/10.1016/j.apenergy.2011.03.015). What the model uses: a belt conveyor's resistances and drive power

## M6.residual — Grey-box residual on M4.wear { #rung-m6-residual }

=== "Equation"

    ```text
    M4.wear + an MLP residual drive force from 3 samples of belt speed error,
    belt speed and motor current
    ```

=== "Source"

    ```python title="src/robot_models/conveyors/conveyor/ladder.py" linenums="164"
    --8<-- "src/robot_models/conveyors/conveyor/ladder.py:164:173"
    ```

- **Parameters**: 14 (11 needed + 3 when stated; plus the residual's weights, not counted)
- **Needs (new over its base)**: —
- **Reads when stated**: —
- **Base**: [`M4.wear`](#rung-m4-wear)
- **Fallback chain**: [`M6.residual`](#rung-m6-residual) → [`M4.wear`](#rung-m4-wear) → [`M4.stretch`](#rung-m4-stretch) → [`M3.stribeck`](#rung-m3-stribeck) → [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **NGUYEN_TUONG_2010**: Nguyen-Tuong, Peters (2010). Using model knowledge for learning inverse dynamics. IEEE International Conference on Robotics and Automation. [doi:10.1109/ROBOT.2010.5509858](https://doi.org/10.1109/ROBOT.2010.5509858). What the model uses: a physics model plus a learned residual
    - **ZENG_2020**: Zeng, Song, Lee, Rodriguez, Funkhouser (2020). TossingBot: learning to throw arbitrary objects with residual physics. IEEE Transactions on Robotics. [doi:10.1109/TRO.2020.2988642](https://doi.org/10.1109/TRO.2020.2988642). What the model uses: residual physics: learn what the physics estimate misses

## M7.learned — Black-box network { #rung-m7-learned }

=== "Equation"

    ```text
    an MLP over 3 samples of position error and belt speed → drive force
    ```

=== "Source"

    ```python title="src/robot_models/conveyors/conveyor/ladder.py" linenums="174"
    --8<-- "src/robot_models/conveyors/conveyor/ladder.py:174:182"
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

What a driver of this type (`conveyor`) offers the rest of the robot: the contract `conveyor`, `robot_models.interfaces.Conveyor` (defined in [`src/robot_models/interfaces/conveyor.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/conveyor.py)), read from the code's `Contract` record. Input ports on the left, output ports on the right, each labelled with the robot_msgs type it carries. Spec: [PEP 0005](../../peps/0005-part-outsides.md).

```mermaid
flowchart LR
  part["conveyor<br/>driver contract: conveyor"]
  command_in(["command(command)"]) -->|"ServoCommand"| part
  configure_in(["configure(changes)"]) -->|"ConveyorSettings"| part
  run_in(["run(name)"]) -->|"check_comms · reset · identify"| part
  part -->|"JointState"| read_out(["read()"])
  part -->|"ConveyorSettings"| settings_out(["settings()"])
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

**Drivers.** No stock generic driver for `conveyor` yet ([PEP 0012](../../peps/0012-every-part-type-has-one-stock-generic-driver.md)): [`IdealConveyor`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/ideal.py) answers it by stepping its models directly; vendor drivers (`driver_<maker>` packages) answer the same contract.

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

`read()` returns `JointState`.

### `JointState`

`robot_msgs.sensor.joint_state.JointState`.

`position[i]` (rad or m), `velocity[i]` and `effort[i]` belong to joint `name[i]`.

| field | type | default |
| --- | --- | --- |
| `name` | `tuple[str, ...]` | required |
| `position` | `Array` | required |
| `velocity` | <code>Array &#124; None</code> | `None` |
| `effort` | <code>Array &#124; None</code> | `None` |
| `header` | `Header` | `default_header()` |

## Settings (in and out)

`configure(changes)` applies and `settings()` returns `ConveyorSettings`, the type's config. A settings field of None means "not supported here" when read, "leave as is" when applied; `configure` returns what reads back.

### `ConveyorSettings`

`robot_models.interfaces.conveyor.ConveyorSettings`.

- `max_speed`: m/s, the belt never runs faster whatever a command asks. - `acceleration`: m/s^2, how fast the belt changes speed.

| field | type | default |
| --- | --- | --- |
| `max_speed` | <code>float &#124; None</code> | `None` |
| `acceleration` | <code>float &#124; None</code> | `None` |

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
| `check_comms` | Check communication | read the belt once and report how fast it answered | `query` |
| `reset` | Reset… | restart the drive: the belt stops, live settings return to the stored ones | `interrupts` |
| `identify` | Identify (jog) | run the belt slowly forward for one second, then stop | `moves` |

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

This contract describes no page yet.

# Generic

The generic part: a `conveyor` with a default for every parameter, and a reasonable range for most, each with its basis (its parameters; the generic driver that runs a part is under [Outside](#outside)). Read from `robot_models.generic.defaults('conveyor')` (source: [`generic/by_type/conveyor.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/conveyor.py)). Spec: [PEP 0006](../../peps/0006-generic-parts.md).

Bases:

- **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
- **typical**: a typical value or range a cited work reports
- **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

## Example

```python
from robot_models.generic import generic

part = generic("conveyor", drum_radius=0.1)
print(part)

print(part.drum_radius)
print(part.source("drum_radius"))

print(part.source("gear_ratio"))
```

Prints:

```text
GenericPart(conveyor: 14 values, set by you: drum_radius=0.1)
0.1
generic conveyor: set by the caller
generic conveyor: default (chosen: a gearmotor drive)
```

## Defaults and ranges

Values in the parameter's SI unit. A value outside its range raises `OutsideRange` unless `allow_outside=True`.

| parameter | SI unit | default | basis: why | range | range basis: why | reference |
| --- | --- | --- | --- | --- | --- | --- |
| [`drum_radius`](#param-drum_radius) | m | `0.05` | chosen: a 100 mm drive drum | `[0.005, 0.5]` | chosen: a 100 mm drive drum | — |
| [`gear_ratio`](#param-gear_ratio) | — | `20.0` | chosen: a gearmotor drive | `[1.0, 500.0]` | physical: 1 is direct drive; above a few hundred no belt drive is built | — |
| [`belt_length`](#param-belt_length) | m | `2.0` | chosen: a short sorting-cell belt | `[0.2, 100.0]` | chosen: a short sorting-cell belt | — |
| [`belt_width`](#param-belt_width) | m | `0.5` | chosen: a sorting-cell belt | `[0.05, 3.0]` | chosen: a sorting-cell belt | — |
| [`max_belt_speed`](#param-max_belt_speed) | m/s | `0.5` | chosen: a sorting-cell speed | `[0.01, 5.0]` | chosen: a sorting-cell speed | — |
| [`moving_mass`](#param-moving_mass) | kg | `10.0` | chosen: belt, drum and reflected rotor of a 2 m belt | `[0.1, 5000.0]` | chosen: belt, drum and reflected rotor of a 2 m belt | — |
| [`coulomb_friction`](#param-coulomb_friction) | N | `20.0` | chosen: slider-bed drag of a light belt | `[0.0, 100000.0]` | physical: friction is never negative | ZHANG_XIA_2011 |
| [`viscous_friction`](#param-viscous_friction) | N·s/m | `10.0` | chosen: idler drag | `[0.0, 100000.0]` | physical: viscous friction is never negative | — |
| [`breakaway_force`](#param-breakaway_force) | N | `30.0` | chosen: half again the Coulomb level | `[0.0, 100000.0]` | physical: friction is never negative | — |
| [`stribeck_velocity`](#param-stribeck_velocity) | m/s | `0.01` | chosen: a centimetre per second | `[1e-05, 1.0]` | chosen: a centimetre per second | ARMSTRONG_1994 |
| [`stretch_stiffness`](#param-stretch_stiffness) | N/m | `50000.0` | chosen: a fabric belt of this length | `[10.0, 100000000.0]` | chosen: a fabric belt of this length | — |
| [`stretch_damping`](#param-stretch_damping) | N·s/m | `500.0` | chosen: a fabric belt | `[0.0, 1000000.0]` | chosen: a fabric belt | — |
| [`drum_mass`](#param-drum_mass) | kg | `2.0` | chosen: the drive side of moving_mass | `[0.01, 1000.0]` | chosen: the drive side of moving_mass | — |
| [`friction_growth`](#param-friction_growth) | N/km | `0.0` | chosen: no wear unless you set it (N per km) | `[0.0, —]` | physical: a wear rate here only grows the parameter | — |
