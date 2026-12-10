> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py), its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

# conveyor

A belt driven through a drum.

**7 rungs** · 14 parameters · 11 aliases · 0 packed names · 2 deployment-only names · folder `conveyors/conveyor/`.

In code: `ladders()["conveyor"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../peps/0004-model-ladders-by-type.md).
Projects the notes below name, and what they are: [sim2real](../index.md#name-sim2real).

Three views of one type. **Outside**: the contract a driver of it implements. **Inside**: its model ladder, from the ideal model up. **Generic**: a parametric part with a default and a range for every parameter.

=== "Outside"

    The contract every `conveyor` driver implements: `conveyor`, `robot_models.interfaces.Conveyor` (defined in [`src/robot_models/interfaces/conveyor.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/conveyor.py)). Read from the code's `Contract` record. Spec: [PEP 0005](../peps/0005-part-outsides.md).

    ### Calls

    `read`, `status`, `diagnostics`, `settings`, `configure`, `utilities`, `run`, `close`, `command`.

    ### Messages

    `read()` returns the **state**, `command()` takes the **command**, `settings()` / `configure()` the **settings**. A settings field of None means "not supported here" when read, "leave as is" when applied.

    #### State, `read()` returns `robot_msgs.sensor.joint_state.JointState`

    `position[i]` (rad or m), `velocity[i]` and `effort[i]` belong to joint `name[i]`.

    | field | type | default |
    | --- | --- | --- |
    | `name` | `tuple[str, ...]` | required |
    | `position` | `Array` | required |
    | `velocity` | <code>Array &#124; None</code> | `None` |
    | `effort` | <code>Array &#124; None</code> | `None` |
    | `header` | `Header` | `Header()` |

    #### `Header`, inside it

    `stamp` is seconds since the Unix epoch (or since sim start); `frame_id` names the frame.

    | field | type | default |
    | --- | --- | --- |
    | `stamp` | `float` | `0.0` |
    | `frame_id` | `str` | `''` |
    | `meta` | `Mapping[str, str]` | `FrozenDict()` |

    #### Command, `command()` takes `robot_msgs.control.servo_command.ServoCommand`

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
    | `header` | `Header` | `Header()` |
    | `mode` | <code>tuple[str, ...] &#124; None</code> | `None` |
    | `d_axis_current` | <code>Array &#124; None</code> | `None` |

    #### Settings `robot_models.interfaces.conveyor.ConveyorSettings`

    - `max_speed`: m/s, the belt never runs faster whatever a command asks. - `acceleration`: m/s^2, how fast the belt changes speed.

    | field | type | default |
    | --- | --- | --- |
    | `max_speed` | <code>float &#124; None</code> | `None` |
    | `acceleration` | <code>float &#124; None</code> | `None` |

    ### Utilities

    One-shot operations the part's own driver performs, by `run(name)`.

    | name | title | what it does | side effect |
    | --- | --- | --- | --- |
    | `check_comms` | Check communication | read the belt once and report how fast it answered | `query` |
    | `reset` | Reset… | restart the drive: the belt stops, live settings return to the stored ones | `interrupts` |
    | `identify` | Identify (jog) | run the belt slowly forward for one second, then stop | `moves` |

    ### Page

    This contract describes no page yet.


=== "Inside"

    ### About

    From the docstring of [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/ladder.py):

    The ladder climbs from an ideal belt (the drum's turns become belt travel, a rigid mass moves under a force) through
    friction on the belt, the belt's stretch between drum and load (where the moving mass splits into the drive side's and
    the load side's), and friction that grows with the belt's distance, to a grey-box residual and a black-box network. Its
    rungs are numbered by the actuator's layers (sim2real's decision, the same M2 and M3 friction rungs, here as forces on
    the belt); there is no M1 because the type has no Datasheet class yet.

    Spec: PEP 0004 §5.12 and §6.11.

    ### The ladder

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

    Read it bottom up: each solid arrow runs from a rung's base to the rung that extends it, and a rung needs everything below it on its own chain (its fallback). Blue box: a physics rung; dashed blue box: a wear rung (a parameter that grows with use); amber hexagon: the grey-box residual (M6) on a physics rung; purple rounded box: the learned net (M7), which extends no model.

    ### Rungs

    Bottom up. *Needs* is what the rung's model cannot run without, new over its base; *reads when stated* is what it uses when a source states it. A rung needs everything its base needs.

    *Runs code*: whether robot_models has code that runs this rung's equation today, and where. "no" means the rung is a model as data (its names, equation and references) that a twin or a fit implements elsewhere.

    | rung | title | base | needs (adds) | reads when stated (optional) | code | equation | references | runs code |
    | --- | --- | --- | --- | --- | --- | --- | --- | --- |
    | <a id="rung-m0-ideal"></a>`M0.ideal` | An ideal belt: kinematics and a rigid mass<br>*numbered by the actuator's layers (sim2real's decision); no M1: no Datasheet class yet.* | — | `drum_radius`, `gear_ratio`, `moving_mass` | `belt_length`, `belt_width`, `max_belt_speed` | — | `x = θ_motor·drum_radius/gear_ratio; (moving_mass + load)·ẍ = F` | [ZHANG_XIA_2011](#ref-zhang_xia_2011) | **yes**: [`conveyors/conveyor/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/models.py), the forward model and its fit: `IdealConveyor`, `CoulombViscousConveyor`, `belt_position`, `motor_angle`, `drive_force`, `static_friction_level`, `step_conveyor`, `simulate`, `fit_ideal` |
    | <a id="rung-m2-coulomb_viscous"></a>`M2.coulomb_viscous` | Coulomb and viscous friction on the belt | [`M0.ideal`](#rung-m0-ideal) | `coulomb_friction`, `viscous_friction` | — | — | `F_f = coulomb_friction·sign(ẋ) + viscous_friction·ẋ` | [ARMSTRONG_1994](#ref-armstrong_1994), [ZHANG_XIA_2011](#ref-zhang_xia_2011) | **yes**: [`conveyors/conveyor/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/models.py), the forward model and its fit: `CoulombViscousConveyor`, `StribeckConveyor`, `fit_coulomb_viscous` |
    | <a id="rung-m3-stribeck"></a>`M3.stribeck` | Static friction (Stribeck)<br>*the actuator's M3.stribeck as forces on the belt.* | [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) | `breakaway_force`, `stribeck_velocity` | — | — | <code>F_f = (coulomb_friction + (breakaway_force − coulomb_friction)·exp(−(&#124;ẋ&#124;/stribeck_velocity)²))·sign(ẋ) + viscous_friction·ẋ</code> | [ARMSTRONG_1994](#ref-armstrong_1994) | **yes**: [`conveyors/conveyor/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/conveyors/conveyor/models.py), the forward model and its fit: `StribeckConveyor`, `fit_stribeck` |
    | <a id="rung-m4-stretch"></a>`M4.stretch` | Belt stretch: drum and load as two masses<br>*M4 splits moving_mass: drum_mass on the drive side of the stretch, the rest moves with the load.* | [`M3.stribeck`](#rung-m3-stribeck) | `stretch_stiffness`, `stretch_damping`, `drum_mass` | — | — | `drum: drum_mass·ẍ_d = gear_ratio·τ/drum_radius − stretch_stiffness·(x_d − x_l) − stretch_damping·(ẋ_d − ẋ_l); load: (moving_mass − drum_mass + load)·ẍ_l = the same stretch force − F_f` | [SPONG_1987](#ref-spong_1987), [HE_2017](#ref-he_2017) | no |
    | <a id="rung-m4-wear"></a>`M4.wear` | Friction that grows with belt distance<br>wears `breakaway_force`, `coulomb_friction`: see [Wear](#wear) | [`M4.stretch`](#rung-m4-stretch) | `friction_growth` | — | — | `breakaway_force and coulomb_friction both grow by friction_growth·s (the Stribeck drop stays)` | [LU_MEEKER_1993](#ref-lu_meeker_1993), [ZHANG_XIA_2011](#ref-zhang_xia_2011) | no |
    | <a id="rung-m6-residual"></a>`M6.residual` | Grey-box residual on M4.wear | [`M4.wear`](#rung-m4-wear) | — | — | — | `M4.wear + an MLP residual drive force from 3 samples of belt speed error, belt speed and motor current` | [NGUYEN_TUONG_2010](#ref-nguyen_tuong_2010), [ZENG_2020](#ref-zeng_2020) | no |
    | <a id="rung-m7-learned"></a>`M7.learned` | Black-box network | — | — | — | — | `an MLP over 3 samples of position error and belt speed → drive force` | [HWANGBO_2019](#ref-hwangbo_2019), [HWANGBO_2019_ARXIV](#ref-hwangbo_2019_arxiv) | no |

    ### Wear

    Which parameter grows with use, with what, by which law, at which rate.

    | rung | parameter that wears | grows with | law | rate |
    | --- | --- | --- | --- | --- |
    | [`M4.wear`](#rung-m4-wear) | [`breakaway_force`](#param-breakaway_force) | belt distance (km) | linear: `p(u) = p0 + k·u` | [`friction_growth`](#param-friction_growth) |
    | [`M4.wear`](#rung-m4-wear) | [`coulomb_friction`](#param-coulomb_friction) | belt distance (km) | linear: `p(u) = p0 + k·u` | [`friction_growth`](#param-friction_growth) |

    ### Vocabulary

    Every parameter the ladder holds, by the rung that first reads it. — as a unit: dimensionless (a ratio or a count).

    | parameter | SI unit | shape | definition | first read on |
    | --- | --- | --- | --- | --- |
    | <a id="param-drum_radius"></a>`drum_radius` | m | scalar | Radius of the drive drum the belt wraps. | [`M0.ideal`](#rung-m0-ideal) |
    | <a id="param-gear_ratio"></a>`gear_ratio` | — | scalar | Motor turns per drum turn. | [`M0.ideal`](#rung-m0-ideal) |
    | <a id="param-belt_length"></a>`belt_length` | m | scalar | Length of the belt's carrying run, drum centre to drum centre. | [`M0.ideal`](#rung-m0-ideal) (when stated) |
    | <a id="param-belt_width"></a>`belt_width` | m | scalar | Width of the belt. | [`M0.ideal`](#rung-m0-ideal) (when stated) |
    | <a id="param-max_belt_speed"></a>`max_belt_speed` | m/s | scalar | The highest belt speed the conveyor is rated or set to run at. | [`M0.ideal`](#rung-m0-ideal) (when stated) |
    | <a id="param-moving_mass"></a>`moving_mass` | kg | scalar | The moving mass referred to the belt: belt, drum and reflected rotor. | [`M0.ideal`](#rung-m0-ideal) |
    | <a id="param-coulomb_friction"></a>`coulomb_friction` | N | scalar | Coulomb friction force on the belt: the constant force that opposes its motion. | [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) |
    | <a id="param-viscous_friction"></a>`viscous_friction` | N·s/m | scalar | Viscous friction coefficient on the belt. | [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous) |
    | <a id="param-breakaway_force"></a>`breakaway_force` | N | scalar | Static friction on the belt: the force that starts it moving from rest. | [`M3.stribeck`](#rung-m3-stribeck) |
    | <a id="param-stribeck_velocity"></a>`stribeck_velocity` | m/s | scalar | Belt speed over which friction falls from breakaway_force to coulomb_friction. | [`M3.stribeck`](#rung-m3-stribeck) |
    | <a id="param-stretch_stiffness"></a>`stretch_stiffness` | N/m | scalar | The belt's stiffness along its length, between drum and load. | [`M4.stretch`](#rung-m4-stretch) |
    | <a id="param-stretch_damping"></a>`stretch_damping` | N·s/m | scalar | Damping of the belt's stretch between drum and load. | [`M4.stretch`](#rung-m4-stretch) |
    | <a id="param-drum_mass"></a>`drum_mass` | kg | scalar | The drive side's mass referred to the belt, read from M4: the drum and the reflected rotor; moving_mass less drum_mass moves with the load. | [`M4.stretch`](#rung-m4-stretch) |
    | <a id="param-friction_growth"></a>`friction_growth` | N/km | scalar | How fast the friction level grows per kilometre of belt travel (idlers and slider bed wearing); breakaway_force and coulomb_friction grow together. | [`M4.wear`](#rung-m4-wear) |

    ### Aliases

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

    ### Packed names

    Names for one array that carries several of these parameters; never read as one parameter.

    None.

    ### Deployment-only names

    Names some model reads that are not the type's own: a deployment sets them, or the mount gives them.

    - *assembly*: a property of where the part is mounted (the station's gravity, a base frame): the description's.
    - *config*: a setting a deployment writes (a gain, a cap, a rate): read from its config, never fitted to the type.

    | name | role | where it belongs |
    | --- | --- | --- |
    | `encoder_counts_per_m` | config | Derived from the encoder, the ratio and the drum radius. |
    | `load_mass_kg` | assembly | The parcels on the belt: the deployment's. |

    ### References

    The works the rungs cite, by their names in [`robot_models.references`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/references.py).

    - <a id="ref-armstrong_1994"></a>**ARMSTRONG_1994**: Armstrong-Hélouvry, Dupont, Canudas de Wit (1994). A survey of models, analysis tools and compensation methods for the control of machines with friction. Automatica. [doi:10.1016/0005-1098(94)90209-7](https://doi.org/10.1016/0005-1098%2894%2990209-7). What the rung uses: Coulomb, viscous and Stribeck friction. Cited by [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M3.stribeck`](#rung-m3-stribeck).
    - <a id="ref-he_2017"></a>**HE_2017**: He, Pang, Lodewijks (2017). Green operations of belt conveyors by means of speed control. Applied Energy. [doi:10.1016/j.apenergy.2016.12.017](https://doi.org/10.1016/j.apenergy.2016.12.017). What the rung uses: a belt conveyor's dynamics under speed changes. Cited by [`M4.stretch`](#rung-m4-stretch).
    - <a id="ref-hwangbo_2019"></a>**HWANGBO_2019**: Hwangbo, Lee, Dosovitskiy, Bellicoso, Tsounis, Koltun, Hutter (2019). Learning agile and dynamic motor skills for legged robots. Science Robotics. [doi:10.1126/scirobotics.aau5872](https://doi.org/10.1126/scirobotics.aau5872). What the rung uses: ANYmal's actuator net: an MLP over position error and velocity at t, t − 10 ms, t − 20 ms, 3 × 32 softsign (arXiv:1901.08652). Cited by [`M7.learned`](#rung-m7-learned).
    - <a id="ref-hwangbo_2019_arxiv"></a>**HWANGBO_2019_ARXIV**: Hwangbo, Lee, Dosovitskiy, Bellicoso, Tsounis, Koltun, Hutter (2019). Learning agile and dynamic motor skills for legged robots. arXiv:1901.08652. [https://arxiv.org/abs/1901.08652](https://arxiv.org/abs/1901.08652) (preprint). What the rung uses: the open version. Cited by [`M7.learned`](#rung-m7-learned).
    - <a id="ref-lu_meeker_1993"></a>**LU_MEEKER_1993**: Lu, Meeker (1993). Using degradation measures to estimate a time-to-failure distribution. Technometrics. [doi:10.1080/00401706.1993.10485038](https://doi.org/10.1080/00401706.1993.10485038). What the rung uses: a degradation path in usage, linear the simplest, crossing a failure threshold. Cited by [`M4.wear`](#rung-m4-wear).
    - <a id="ref-nguyen_tuong_2010"></a>**NGUYEN_TUONG_2010**: Nguyen-Tuong, Peters (2010). Using model knowledge for learning inverse dynamics. IEEE International Conference on Robotics and Automation. [doi:10.1109/ROBOT.2010.5509858](https://doi.org/10.1109/ROBOT.2010.5509858). What the rung uses: a physics model plus a learned residual. Cited by [`M6.residual`](#rung-m6-residual).
    - <a id="ref-spong_1987"></a>**SPONG_1987**: Spong (1987). Modeling and control of elastic joint robots. Journal of Dynamic Systems, Measurement, and Control. [doi:10.1115/1.3143860](https://doi.org/10.1115/1.3143860). What the rung uses: joint compliance as a spring between motor and link. Cited by [`M4.stretch`](#rung-m4-stretch).
    - <a id="ref-zeng_2020"></a>**ZENG_2020**: Zeng, Song, Lee, Rodriguez, Funkhouser (2020). TossingBot: learning to throw arbitrary objects with residual physics. IEEE Transactions on Robotics. [doi:10.1109/TRO.2020.2988642](https://doi.org/10.1109/TRO.2020.2988642). What the rung uses: residual physics: learn what the physics estimate misses. Cited by [`M6.residual`](#rung-m6-residual).
    - <a id="ref-zhang_xia_2011"></a>**ZHANG_XIA_2011**: Zhang, Xia (2011). Modeling and energy efficiency optimization of belt conveyors. Applied Energy. [doi:10.1016/j.apenergy.2011.03.015](https://doi.org/10.1016/j.apenergy.2011.03.015). What the rung uses: a belt conveyor's resistances and drive power. Cited by [`M0.ideal`](#rung-m0-ideal), [`M2.coulomb_viscous`](#rung-m2-coulomb_viscous), [`M4.wear`](#rung-m4-wear).

=== "Generic"

    The generic part: a `conveyor` with a default for every parameter, and a reasonable range for most, each with its basis. Read from `robot_models.generic.defaults('conveyor')` (source: [`generic/by_type/conveyor.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/conveyor.py)). Spec: [PEP 0006](../peps/0006-generic-parts.md).

    Bases:

    - **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
    - **typical**: a typical value or range a cited work reports
    - **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

    ### Example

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

    ### Defaults and ranges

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
