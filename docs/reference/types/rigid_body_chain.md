---
title: rigid_body_chain
toc_all_h1: true
---

> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/arms/rigid_body_chain/ladder.py), its datasheet class, its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

**`rigid_body_chain`**: A chain of rigid links and joints, open or closed: a whole arm, a sub-assembly, a wrist, a five-bar.

**10 models** on 6 rungs · 9 parameters across its models · 5 aliases · 0 packed names · 2 deployment-only names · folder `arms/rigid_body_chain/`.

In code: `ladders()["rigid_body_chain"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../../peps/0004-model-ladders-by-type.md).
Projects the notes below name, and what they are: [sim2real](../index.md#name-sim2real).

# Parameters

`rigid_body_chain` has no datasheet class yet, so its stock parameters are its ladder's vocabulary. The Source tab shows its definitions in [`src/robot_models/arms/rigid_body_chain/ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/arms/rigid_body_chain/ladder.py) as written.

=== "Table"

    Every parameter the ladder holds, by the model that first reads it, with every model that reads it, and the line that defines it. — as a unit: dimensionless (a ratio or a count).

    | name | SI unit | shape | meaning | read by models | source |
    | --- | --- | --- | --- | --- | --- |
    | <a id="param-link_geometry"></a>`link_geometry` | m, rad | per joint | The chain's nominal joint axes and link frames, as a URDF, a DH table or a CAD export states them. | [`M0.nominal`](#rung-m0-nominal), [`M1.zero_offsets`](#rung-m1-zero_offsets), [`M2.geometric`](#rung-m2-geometric), [`M2.inertial`](#rung-m2-inertial), [`M2.wear`](#rung-m2-wear), [`M3.compliance`](#rung-m3-compliance), [`M3.wear`](#rung-m3-wear), [`M6.residual`](#rung-m6-residual), [`M6.inertial_residual`](#rung-m6-inertial_residual) | [L27](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/arms/rigid_body_chain/ladder.py#L27) |
    | <a id="param-joint_position_limits"></a>`joint_position_limits` | rad | per joint | Each joint's (lower, upper) position limit: where its hard stops or travel end. | when stated: [`M0.nominal`](#rung-m0-nominal), [`M1.zero_offsets`](#rung-m1-zero_offsets), [`M2.geometric`](#rung-m2-geometric), [`M2.inertial`](#rung-m2-inertial), [`M2.wear`](#rung-m2-wear), [`M3.compliance`](#rung-m3-compliance), [`M3.wear`](#rung-m3-wear), [`M6.residual`](#rung-m6-residual), [`M6.inertial_residual`](#rung-m6-inertial_residual) | [L35](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/arms/rigid_body_chain/ladder.py#L35) |
    | <a id="param-joint_zero_offsets"></a>`joint_zero_offsets` | rad | per joint | Each joint's offset between its encoder zero and its kinematic zero. | [`M1.zero_offsets`](#rung-m1-zero_offsets), [`M2.geometric`](#rung-m2-geometric), [`M2.inertial`](#rung-m2-inertial), [`M2.wear`](#rung-m2-wear), [`M3.compliance`](#rung-m3-compliance), [`M3.wear`](#rung-m3-wear), [`M6.residual`](#rung-m6-residual), [`M6.inertial_residual`](#rung-m6-inertial_residual) | [L42](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/arms/rigid_body_chain/ladder.py#L42) |
    | <a id="param-dh_errors"></a>`dh_errors` | m, rad | per joint | Errors of the chain's DH parameters from their nominal values. | [`M2.geometric`](#rung-m2-geometric), [`M3.compliance`](#rung-m3-compliance), [`M3.wear`](#rung-m3-wear), [`M6.residual`](#rung-m6-residual) | [L49](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/arms/rigid_body_chain/ladder.py#L49) |
    | <a id="param-link_inertials"></a>`link_inertials` | kg, m, kg·m² | per link | Each link's mass, centre of mass and inertia tensor. | [`M2.inertial`](#rung-m2-inertial), [`M2.wear`](#rung-m2-wear), [`M3.compliance`](#rung-m3-compliance), [`M3.wear`](#rung-m3-wear), [`M6.residual`](#rung-m6-residual), [`M6.inertial_residual`](#rung-m6-inertial_residual) | [L56](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/arms/rigid_body_chain/ladder.py#L56) |
    | <a id="param-closure_tolerance"></a>`closure_tolerance` | m | scalar | How far a closed chain's loop may stay open at its closure joint. | [`M2.inertial`](#rung-m2-inertial), [`M2.wear`](#rung-m2-wear), [`M6.inertial_residual`](#rung-m6-inertial_residual) | [L62](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/arms/rigid_body_chain/ladder.py#L62) |
    | <a id="param-joint_zero_drift"></a>`joint_zero_drift` | rad/√h | scalar | How fast the joint zero offsets drift with the square root of vibration hours. | [`M2.wear`](#rung-m2-wear), [`M6.inertial_residual`](#rung-m6-inertial_residual) | [L68](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/arms/rigid_body_chain/ladder.py#L68) |
    | <a id="param-joint_compliance"></a>`joint_compliance` | rad/(N·m) | per joint | Each joint's deflection per N·m it carries. | [`M3.compliance`](#rung-m3-compliance), [`M3.wear`](#rung-m3-wear), [`M6.residual`](#rung-m6-residual) | [L74](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/arms/rigid_body_chain/ladder.py#L74) |
    | <a id="param-compliance_wear"></a>`compliance_wear` | rad/(N·m)/(N·m·rev) | scalar | How fast joint_compliance grows per torque-weighted joint revolution (Archard). | [`M3.wear`](#rung-m3-wear), [`M6.residual`](#rung-m6-residual) | [L81](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/arms/rigid_body_chain/ladder.py#L81) |

=== "Source"

    ```python title="src/robot_models/arms/rigid_body_chain/ladder.py" linenums="27"
    --8<-- "src/robot_models/arms/rigid_body_chain/ladder.py:27:85"
    ```

## Aliases

Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

| alias | canonical | unit | note |
| --- | --- | --- | --- |
| `compliance_wear_per_nm_rev` | [`compliance_wear`](#param-compliance_wear) | rad/(N·m)/(N·m·rev) *(canonical)* |   |
| `joint_offset_drift_rad_per_sqrt_h` | [`joint_zero_drift`](#param-joint_zero_drift) | rad/√h *(canonical)* |   |
| `joint_offsets` | [`joint_zero_offsets`](#param-joint_zero_offsets) | rad *(canonical)* |   |
| `joint_zero_drift_rad_per_sqrt_h` | [`joint_zero_drift`](#param-joint_zero_drift) | rad/√h *(canonical)* |   |
| `link_lengths` | [`link_geometry`](#param-link_geometry) | m, rad *(canonical)* | Lengths only: the geometry also carries the joint axes. |

## Packed names

Names for one array that carries several of these parameters; never read as one parameter.

None.

## Deployment-only names

Names some model reads that are not the type's own: a deployment sets them, or the mount gives them.

- *assembly*: a property of where the part is mounted (the station's gravity, a base frame): the description's.

| name | role | where it belongs |
| --- | --- | --- |
| `base_frame` | assembly | Where the chain stands in its cell: the description's. |
| `tool_frame` | assembly | The tool mounted on its flange: the description's. |

# Models

A model key is `M{rung}.{name}`: the rung (M0 to M7) says how much physics it carries, and models on the same rung are variants of each other. Every model reads the parameters of everything below it on its chain.

```mermaid
flowchart BT
  M0_nominal["M0.nominal<br/>Nominal kinematics"]
  M1_zero_offsets["M1.zero_offsets<br/>Joint zero offsets"]
  M2_geometric["M2.geometric<br/>Geometric (DH) errors"]
  M2_inertial["M2.inertial<br/>Link inertials and loop<br/>closure"]
  M2_wear["M2.wear<br/>Joint zeros that drift<br/>over vibration hours"]
  M3_compliance["M3.compliance<br/>Joint compliance and<br/>link inertials"]
  M3_wear["M3.wear<br/>Joint compliance that<br/>grows with use (Archard)"]
  M6_residual{{"M6.residual<br/>Grey-box residual on<br/>M3.wear"}}
  M6_inertial_residual{{"M6.inertial_residual<br/>Grey-box residual on<br/>M2.wear"}}
  M7_learned(["M7.learned<br/>Black-box network"])
  M0_nominal --> M1_zero_offsets
  M1_zero_offsets --> M2_geometric
  M1_zero_offsets --> M2_inertial
  M2_inertial --> M2_wear
  M2_geometric --> M3_compliance
  M3_compliance --> M3_wear
  M3_wear --> M6_residual
  M2_wear --> M6_inertial_residual
  M6_inertial_residual ~~~ M7_learned
  classDef physics fill:#e8f1fb,stroke:#2f6aa3,color:#10243a
  classDef wear fill:#e8f1fb,stroke:#2f6aa3,color:#10243a,stroke-dasharray:6 3
  classDef residual fill:#fdf0dc,stroke:#b06a00,color:#3a2400
  classDef learned fill:#f1e6fb,stroke:#7a3db3,color:#2a1040
  class M0_nominal,M1_zero_offsets,M2_geometric,M2_inertial,M3_compliance physics
  class M2_wear,M3_wear wear
  class M6_residual,M6_inertial_residual residual
  class M7_learned learned
```

Read it bottom up: each solid arrow runs from a model's base to the model that extends it, and a model needs everything below it on its own chain (its fallback). Models on the same rung (the same M number) are variants of each other. Blue box: a physics model; dashed blue box: a wear variant (a parameter that grows with use); amber hexagon: the grey-box residual (M6) on a physics model; purple rounded box: the learned net (M7), which extends no model.

| rung | model | parameters | adds | runs code |
| --- | --- | ---: | --- | --- |
| M0 | [`M0.nominal`](#rung-m0-nominal) Nominal kinematics | 2 (1 needed + 1 when stated) | `link_geometry` (+1 when stated) | no |
| M1 | [`M1.zero_offsets`](#rung-m1-zero_offsets) Joint zero offsets | 3 (2 needed + 1 when stated) | `joint_zero_offsets` | no |
| M2 | [`M2.geometric`](#rung-m2-geometric) Geometric (DH) errors | 4 (3 needed + 1 when stated) | `dh_errors` | no |
| M2 | [`M2.inertial`](#rung-m2-inertial) Link inertials and loop closure | 5 (4 needed + 1 when stated) | `link_inertials`, `closure_tolerance` | no |
| M2 | [`M2.wear`](#rung-m2-wear) Joint zeros that drift over vibration hours | 6 (5 needed + 1 when stated) | `joint_zero_drift` | no |
| M3 | [`M3.compliance`](#rung-m3-compliance) Joint compliance and link inertials | 6 (5 needed + 1 when stated) | `joint_compliance`, `link_inertials` | no |
| M3 | [`M3.wear`](#rung-m3-wear) Joint compliance that grows with use (Archard) | 7 (6 needed + 1 when stated) | `compliance_wear` | no |
| M6 | [`M6.residual`](#rung-m6-residual) Grey-box residual on M3.wear | 7 (6 needed + 1 when stated; plus the residual's weights, not counted) | — | no |
| M6 | [`M6.inertial_residual`](#rung-m6-inertial_residual) Grey-box residual on M2.wear | 6 (5 needed + 1 when stated; plus the residual's weights, not counted) | — | no |
| M7 | [`M7.learned`](#rung-m7-learned) Black-box network | 0 (named; the net's weights are not counted) | — | no |

**About this ladder**, from the docstring of its [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/arms/rigid_body_chain/ladder.py):

Spec: PEP 0004 §5.10 and §6.9.

An arm is not a type of its own: a whole arm is a rigid_body_chain whose joints are their own types (an integrated
servo, a gearbox, an encoder), so one ladder serves an arm, a sub-assembly, a wrist and a closed five-bar (PEP 0004 §0).

The ladder forks after M1.zero_offsets into two branches that both fall back on it:

- the kinematic branch (a whole arm): M2.geometric (DH errors), M3.compliance, M3.wear, then the residual M6.residual;
- the dynamic branch (a sub-assembly, a closed chain): M2.inertial, M2.wear, then the residual M6.inertial_residual.

## M0.nominal — Nominal kinematics { #rung-m0-nominal }

=== "Equation"

    ```text
    tool = FK(q; link_geometry)
    ```

=== "Source"

    ```python title="src/robot_models/arms/rigid_body_chain/ladder.py" linenums="95"
    --8<-- "src/robot_models/arms/rigid_body_chain/ladder.py:95:106"
    ```

- **Parameters**: 2 (1 needed + 1 when stated)
- **Needs (new over its base)**: `link_geometry`
- **Reads when stated**: `joint_position_limits`
- **Base**: none: the root of the ladder
- **Fallback chain**: [`M0.nominal`](#rung-m0-nominal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **SICILIANO_2009**: Siciliano, Sciavicco, Villani, Oriolo (2009). Robotics: Modelling, Planning and Control. Springer. [doi:10.1007/978-1-84628-642-1](https://doi.org/10.1007/978-1-84628-642-1) (book). What the model uses: rigid-body joint dynamics and reflected inertia
    - **DH_1955**: Denavit, Hartenberg (1955). A kinematic notation for lower-pair mechanisms based on matrices. Journal of Applied Mechanics. [doi:10.1115/1.4011045](https://doi.org/10.1115/1.4011045). What the model uses: the DH parameters of a serial chain

## M1.zero_offsets — Joint zero offsets { #rung-m1-zero_offsets }

=== "Equation"

    ```text
    tool = FK(q + joint_zero_offsets; link_geometry)
    ```

=== "Source"

    ```python title="src/robot_models/arms/rigid_body_chain/ladder.py" linenums="107"
    --8<-- "src/robot_models/arms/rigid_body_chain/ladder.py:107:115"
    ```

- **Parameters**: 3 (2 needed + 1 when stated)
- **Needs (new over its base)**: `joint_zero_offsets`
- **Reads when stated**: —
- **Base**: [`M0.nominal`](#rung-m0-nominal)
- **Fallback chain**: [`M1.zero_offsets`](#rung-m1-zero_offsets) → [`M0.nominal`](#rung-m0-nominal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **HOLLERBACH_WAMPLER_1996**: Hollerbach, Wampler (1996). The calibration index and taxonomy for robot kinematic calibration methods. The International Journal of Robotics Research. [doi:10.1177/027836499601500604](https://doi.org/10.1177/027836499601500604). What the model uses: open- and closed-loop kinematic calibration

## M2.geometric — Geometric (DH) errors { #rung-m2-geometric }

*sim2real's arm M2: the kinematic branch of an open chain.*

Variants on rung M2: [`M2.inertial`](#rung-m2-inertial), [`M2.wear`](#rung-m2-wear).

=== "Equation"

    ```text
    tool = FK(q + joint_zero_offsets; link_geometry + dh_errors)
    ```

=== "Source"

    ```python title="src/robot_models/arms/rigid_body_chain/ladder.py" linenums="117"
    --8<-- "src/robot_models/arms/rigid_body_chain/ladder.py:117:126"
    ```

- **Parameters**: 4 (3 needed + 1 when stated)
- **Needs (new over its base)**: `dh_errors`
- **Reads when stated**: —
- **Base**: [`M1.zero_offsets`](#rung-m1-zero_offsets)
- **Fallback chain**: [`M2.geometric`](#rung-m2-geometric) → [`M1.zero_offsets`](#rung-m1-zero_offsets) → [`M0.nominal`](#rung-m0-nominal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **HAYATI_1983**: Hayati (1983). Robot arm geometric link parameter estimation. The 22nd IEEE Conference on Decision and Control. [doi:10.1109/CDC.1983.269783](https://doi.org/10.1109/CDC.1983.269783). What the model uses: modified DH for parallel axes, the form kinematic calibration fits
    - **OKAMURA_1996**: Okamura, Park (1996). Kinematic calibration using the product of exponentials formula. Robotica. [doi:10.1017/S0263574700019810](https://doi.org/10.1017/S0263574700019810). What the model uses: a singularity-free calibration parameterisation
    - **HOLLERBACH_2016**: Hollerbach, Khalil, Gautier (2016). Model identification. In Springer Handbook of Robotics, 2nd ed. Springer. [doi:10.1007/978-3-319-32552-1_6](https://doi.org/10.1007/978-3-319-32552-1_6) (chapter). What the model uses: kinematic calibration and inertial identification, one chapter

## M2.inertial — Link inertials and loop closure { #rung-m2-inertial }

*sim2real's arm sub-assembly M2: the dynamic branch, which needs no DH errors.*

Variants on rung M2: [`M2.geometric`](#rung-m2-geometric), [`M2.wear`](#rung-m2-wear).

=== "Equation"

    ```text
    tool = FK(q + joint_zero_offsets; link_geometry); dynamics from
    link_inertials with each joint's own type; a closed loop may stay open by
    closure_tolerance
    ```

=== "Source"

    ```python title="src/robot_models/arms/rigid_body_chain/ladder.py" linenums="130"
    --8<-- "src/robot_models/arms/rigid_body_chain/ladder.py:130:141"
    ```

- **Parameters**: 5 (4 needed + 1 when stated)
- **Needs (new over its base)**: `link_inertials`, `closure_tolerance`
- **Reads when stated**: —
- **Base**: [`M1.zero_offsets`](#rung-m1-zero_offsets)
- **Fallback chain**: [`M2.inertial`](#rung-m2-inertial) → [`M1.zero_offsets`](#rung-m1-zero_offsets) → [`M0.nominal`](#rung-m0-nominal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **ATKESON_1986**: Atkeson, An, Hollerbach (1986). Estimation of inertial parameters of manipulator loads and links. The International Journal of Robotics Research. [doi:10.1177/027836498600500306](https://doi.org/10.1177/027836498600500306). What the model uses: link and load inertials by least squares
    - **GAUTIER_1990**: Gautier, Khalil (1990). Direct calculation of minimum set of inertial parameters of serial robots. IEEE Transactions on Robotics and Automation. [doi:10.1109/70.56655](https://doi.org/10.1109/70.56655). What the model uses: the base inertial parameters an arm can identify
    - **SWEVERS_1997**: Swevers, Ganseman, Tükel, De Schutter, Van Brussel (1997). Optimal robot excitation and identification. IEEE Transactions on Robotics and Automation. [doi:10.1109/70.631234](https://doi.org/10.1109/70.631234). What the model uses: periodic excitation trajectories for dynamic identification

## M2.wear — Joint zeros that drift over vibration hours { #rung-m2-wear }

Variants on rung M2: [`M2.geometric`](#rung-m2-geometric), [`M2.inertial`](#rung-m2-inertial).

=== "Equation"

    ```text
    joint_zero_offsets(h) = joint_zero_offsets + joint_zero_drift·√h
    ```

=== "Source"

    ```python title="src/robot_models/arms/rigid_body_chain/ladder.py" linenums="142"
    --8<-- "src/robot_models/arms/rigid_body_chain/ladder.py:142:154"
    ```

- **Parameters**: 6 (5 needed + 1 when stated)
- **Needs (new over its base)**: `joint_zero_drift`
- **Reads when stated**: —
- **Base**: [`M2.inertial`](#rung-m2-inertial)
- **Fallback chain**: [`M2.wear`](#rung-m2-wear) → [`M2.inertial`](#rung-m2-inertial) → [`M1.zero_offsets`](#rung-m1-zero_offsets) → [`M0.nominal`](#rung-m0-nominal)
- **Wears**: `joint_zero_offsets` grows with vibration hours (h), sqrt law `p(u) = p0 + k·√u`, at rate `joint_zero_drift`
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **JUNKER_1969**: Junker (1969). New criteria for self-loosening of fasteners under vibration. SAE Technical Paper. [doi:10.4271/690055](https://doi.org/10.4271/690055). What the model uses: a mount loosening under transverse vibration
    - **WHITMORE_1995**: Whitmore (1995). Estimating degradation by a Wiener diffusion process subject to measurement error. Lifetime Data Analysis. [doi:10.1007/BF00985762](https://doi.org/10.1007/BF00985762). What the model uses: diffusive drift: its expected size grows as the square root of time

## M3.compliance — Joint compliance and link inertials { #rung-m3-compliance }

Variants on rung M3: [`M3.wear`](#rung-m3-wear).

=== "Equation"

    ```text
    tool = FK(q + joint_zero_offsets + joint_compliance·τ; link_geometry +
    dh_errors); τ from link_inertials, each joint its own type
    ```

=== "Source"

    ```python title="src/robot_models/arms/rigid_body_chain/ladder.py" linenums="156"
    --8<-- "src/robot_models/arms/rigid_body_chain/ladder.py:156:165"
    ```

- **Parameters**: 6 (5 needed + 1 when stated)
- **Needs (new over its base)**: `joint_compliance`, `link_inertials`
- **Reads when stated**: —
- **Base**: [`M2.geometric`](#rung-m2-geometric)
- **Fallback chain**: [`M3.compliance`](#rung-m3-compliance) → [`M2.geometric`](#rung-m2-geometric) → [`M1.zero_offsets`](#rung-m1-zero_offsets) → [`M0.nominal`](#rung-m0-nominal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **SPONG_1987**: Spong (1987). Modeling and control of elastic joint robots. Journal of Dynamic Systems, Measurement, and Control. [doi:10.1115/1.3143860](https://doi.org/10.1115/1.3143860). What the model uses: joint compliance as a spring between motor and link
    - **ATKESON_1986**: Atkeson, An, Hollerbach (1986). Estimation of inertial parameters of manipulator loads and links. The International Journal of Robotics Research. [doi:10.1177/027836498600500306](https://doi.org/10.1177/027836498600500306). What the model uses: link and load inertials by least squares
    - **GAUTIER_1990**: Gautier, Khalil (1990). Direct calculation of minimum set of inertial parameters of serial robots. IEEE Transactions on Robotics and Automation. [doi:10.1109/70.56655](https://doi.org/10.1109/70.56655). What the model uses: the base inertial parameters an arm can identify
    - **SWEVERS_1997**: Swevers, Ganseman, Tükel, De Schutter, Van Brussel (1997). Optimal robot excitation and identification. IEEE Transactions on Robotics and Automation. [doi:10.1109/70.631234](https://doi.org/10.1109/70.631234). What the model uses: periodic excitation trajectories for dynamic identification

## M3.wear — Joint compliance that grows with use (Archard) { #rung-m3-wear }

Variants on rung M3: [`M3.compliance`](#rung-m3-compliance).

=== "Equation"

    ```text
    joint_compliance(u) = joint_compliance + compliance_wear·Σ|τ|·Δrev
    ```

=== "Source"

    ```python title="src/robot_models/arms/rigid_body_chain/ladder.py" linenums="166"
    --8<-- "src/robot_models/arms/rigid_body_chain/ladder.py:166:178"
    ```

- **Parameters**: 7 (6 needed + 1 when stated)
- **Needs (new over its base)**: `compliance_wear`
- **Reads when stated**: —
- **Base**: [`M3.compliance`](#rung-m3-compliance)
- **Fallback chain**: [`M3.wear`](#rung-m3-wear) → [`M3.compliance`](#rung-m3-compliance) → [`M2.geometric`](#rung-m2-geometric) → [`M1.zero_offsets`](#rung-m1-zero_offsets) → [`M0.nominal`](#rung-m0-nominal)
- **Wears**: `joint_compliance` grows with torque-weighted joint revolutions (N·m·rev), archard law `p(u) = p0 + k·Σ(load·distance): wear grows with the load carried times the distance slid`, at rate `compliance_wear`
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **ARCHARD_1953**: Archard (1953). Contact and rubbing of flat surfaces. Journal of Applied Physics. [doi:10.1063/1.1721448](https://doi.org/10.1063/1.1721448). What the model uses: wear volume grows with the load carried times the distance slid
    - **FLODIN_1997**: Flodin, Andersson (1997). Simulation of mild wear in spur gears. Wear. [doi:10.1016/S0043-1648(96)07467-4](https://doi.org/10.1016/S0043-1648%2896%2907467-4). What the model uses: Archard's law on gear teeth: the flank wear that opens backlash

## M6.residual — Grey-box residual on M3.wear { #rung-m6-residual }

Variants on rung M6: [`M6.inertial_residual`](#rung-m6-inertial_residual).

=== "Equation"

    ```text
    M3.wear + an MLP residual of joint torques from 3 samples of each joint's
    error, speed and torque, added to M3.compliance's τ, so it moves the tool
    through the compliance
    ```

=== "Source"

    ```python title="src/robot_models/arms/rigid_body_chain/ladder.py" linenums="180"
    --8<-- "src/robot_models/arms/rigid_body_chain/ladder.py:180:191"
    ```

- **Parameters**: 7 (6 needed + 1 when stated; plus the residual's weights, not counted)
- **Needs (new over its base)**: —
- **Reads when stated**: —
- **Base**: [`M3.wear`](#rung-m3-wear)
- **Fallback chain**: [`M6.residual`](#rung-m6-residual) → [`M3.wear`](#rung-m3-wear) → [`M3.compliance`](#rung-m3-compliance) → [`M2.geometric`](#rung-m2-geometric) → [`M1.zero_offsets`](#rung-m1-zero_offsets) → [`M0.nominal`](#rung-m0-nominal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **NGUYEN_TUONG_2010**: Nguyen-Tuong, Peters (2010). Using model knowledge for learning inverse dynamics. IEEE International Conference on Robotics and Automation. [doi:10.1109/ROBOT.2010.5509858](https://doi.org/10.1109/ROBOT.2010.5509858). What the model uses: a physics model plus a learned residual
    - **ZENG_2020**: Zeng, Song, Lee, Rodriguez, Funkhouser (2020). TossingBot: learning to throw arbitrary objects with residual physics. IEEE Transactions on Robotics. [doi:10.1109/TRO.2020.2988642](https://doi.org/10.1109/TRO.2020.2988642). What the model uses: residual physics: learn what the physics estimate misses

## M6.inertial_residual — Grey-box residual on M2.wear { #rung-m6-inertial_residual }

*the residual of the dynamic branch (sim2real's arm sub-assembly M6).*

Variants on rung M6: [`M6.residual`](#rung-m6-residual).

=== "Equation"

    ```text
    M2.wear + an MLP residual of joint torques from 3 samples of each joint's
    error, speed and torque
    ```

=== "Source"

    ```python title="src/robot_models/arms/rigid_body_chain/ladder.py" linenums="192"
    --8<-- "src/robot_models/arms/rigid_body_chain/ladder.py:192:201"
    ```

- **Parameters**: 6 (5 needed + 1 when stated; plus the residual's weights, not counted)
- **Needs (new over its base)**: —
- **Reads when stated**: —
- **Base**: [`M2.wear`](#rung-m2-wear)
- **Fallback chain**: [`M6.inertial_residual`](#rung-m6-inertial_residual) → [`M2.wear`](#rung-m2-wear) → [`M2.inertial`](#rung-m2-inertial) → [`M1.zero_offsets`](#rung-m1-zero_offsets) → [`M0.nominal`](#rung-m0-nominal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **NGUYEN_TUONG_2010**: Nguyen-Tuong, Peters (2010). Using model knowledge for learning inverse dynamics. IEEE International Conference on Robotics and Automation. [doi:10.1109/ROBOT.2010.5509858](https://doi.org/10.1109/ROBOT.2010.5509858). What the model uses: a physics model plus a learned residual
    - **ZENG_2020**: Zeng, Song, Lee, Rodriguez, Funkhouser (2020). TossingBot: learning to throw arbitrary objects with residual physics. IEEE Transactions on Robotics. [doi:10.1109/TRO.2020.2988642](https://doi.org/10.1109/TRO.2020.2988642). What the model uses: residual physics: learn what the physics estimate misses

## M7.learned — Black-box network { #rung-m7-learned }

=== "Equation"

    ```text
    an MLP over 3 samples of each joint's error and speed → joint torques
    ```

=== "Source"

    ```python title="src/robot_models/arms/rigid_body_chain/ladder.py" linenums="202"
    --8<-- "src/robot_models/arms/rigid_body_chain/ladder.py:202:210"
    ```

- **Parameters**: 0 (named; the net's weights are not counted)
- **Needs (new over its base)**: —
- **Reads when stated**: —
- **Base**: none: a learned net extends no model
- **Fallback chain**: [`M7.learned`](#rung-m7-learned)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **HWANGBO_2019**: Hwangbo, Lee, Dosovitskiy, Bellicoso, Tsounis, Koltun, Hutter (2019). Learning agile and dynamic motor skills for legged robots. Science Robotics. [doi:10.1126/scirobotics.aau5872](https://doi.org/10.1126/scirobotics.aau5872). What the model uses: ANYmal's actuator net: an MLP over position error and velocity at t, t − 10 ms, t − 20 ms, 3 × 32 softsign (arXiv:1901.08652)

# Outside

`rigid_body_chain` **has no outside**: an arm is a robot description assembled from parts, owned by robot_descriptions and sim2real; its joints' servos have the outsides ([PEP 0009](../../peps/0009-which-types-have-an-outside.md)). So it has parameters, models and a generic part only. The part types with an outside: [`camera`](camera.md), [`conveyor`](conveyor.md), [`depth_camera`](depth_camera.md), [`encoder`](encoder.md), [`gripper`](gripper.md), [`hyperspectral_camera`](hyperspectral_camera.md), [`integrated_servo`](integrated_servo.md), `light`.

# Generic

The generic part: a `rigid_body_chain` with a default for every parameter, and a reasonable range for most, each with its basis (its parameters; the generic driver that runs a part is under [Outside](#outside)). Read from `robot_models.generic.defaults('rigid_body_chain')` (source: [`generic/by_type/rigid_body_chain.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/rigid_body_chain.py)). Spec: [PEP 0006](../../peps/0006-generic-parts.md).

Bases:

- **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
- **typical**: a typical value or range a cited work reports
- **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

## Example

```python
from robot_models.generic import generic

part = generic("rigid_body_chain", closure_tolerance=0.0002)
print(part)

print(part.closure_tolerance)
print(part.source("closure_tolerance"))

print(part.source("link_geometry"))
```

Prints:

```text
GenericPart(rigid_body_chain: 9 values, set by you: closure_tolerance=0.0002)
0.0002
generic rigid_body_chain: set by the caller
generic rigid_body_chain: default (chosen: a six-joint collaborative-arm shape, 0.85 m reach (DH rows a, d, alpha, theta_offset))
```

## Defaults and ranges

Values in the parameter's SI unit. A value outside its range raises `OutsideRange` unless `allow_outside=True`.

| parameter | SI unit | default | basis: why | range | range basis: why | reference |
| --- | --- | --- | --- | --- | --- | --- |
| [`link_geometry`](#param-link_geometry) | m, rad | `((0.0, 0.16, 1.5707963267948966, 0.0), (-0.425, 0.0, 0.0, 0.0), (-0.39, 0.0, 0.0, 0.0), (0.0, 0.13, 1.5707963267948966, 0.0), (0.0, 0.1, -1.5707963267948966, 0.0), (0.0, 0.1, 0.0, 0.0))` | chosen: a six-joint collaborative-arm shape, 0.85 m reach (DH rows a, d, alpha, theta_offset) | — | — | SICILIANO_2009 |
| [`joint_position_limits`](#param-joint_position_limits) | rad | `((-6.283185307179586, 6.283185307179586), (-6.283185307179586, 6.283185307179586), (-6.283185307179586, 6.283185307179586), (-6.283185307179586, 6.283185307179586), (-6.283185307179586, 6.283185307179586), (-6.283185307179586, 6.283185307179586))` | chosen: a full turn either way on every joint | `[-12.566370614359172, 12.566370614359172]` | chosen: two turns either way: past that, set allow_outside | — |
| [`joint_zero_offsets`](#param-joint_zero_offsets) | rad | `(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)` | chosen: encoder zero is kinematic zero | `[-3.141592653589793, 3.141592653589793]` | physical: an offset is an angle within one turn | — |
| [`dh_errors`](#param-dh_errors) | m, rad | `((0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0))` | chosen: the nominal geometry exactly | — | — | — |
| [`link_inertials`](#param-link_inertials) | kg, m, kg·m² | `((4.0, (0.0, -0.02, 0.0), (0.01, 0.01, 0.007)), (8.0, (0.21, 0.0, 0.11), (0.13, 0.13, 0.015)), (2.5, (0.19, 0.0, 0.03), (0.035, 0.035, 0.004)), (1.2, (0.0, -0.01, 0.0), (0.002, 0.002, 0.002)), (1.2, (0.0, 0.01, 0.0), (0.002, 0.002, 0.002)), (0.3, (0.0, 0.0, -0.02), (0.0002, 0.0002, 0.0002)))` | chosen: masses of a 5 kg payload class arm, simple centres and inertias | — | — | — |
| [`closure_tolerance`](#param-closure_tolerance) | m | `0.0001` | chosen: a tenth of a millimetre | `[0.0, 0.01]` | chosen: a tenth of a millimetre | — |
| [`joint_zero_drift`](#param-joint_zero_drift) | rad/√h | `0.0` | chosen: no wear unless you set it (rad per √h) | `[0.0, —]` | physical: a wear rate here only grows the parameter | — |
| [`joint_compliance`](#param-joint_compliance) | rad/(N·m) | `(0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001)` | chosen: stiff joints: 0.1 mrad per N·m carried | `[0.0, 0.1]` | chosen: stiff joints: 0.1 mrad per N·m carried | — |
| [`compliance_wear`](#param-compliance_wear) | rad/(N·m)/(N·m·rev) | `0.0` | chosen: no wear unless you set it (per N·m·rev) | `[0.0, —]` | physical: a wear rate here only grows the parameter | — |
