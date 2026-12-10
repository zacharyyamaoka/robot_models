> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/ladder.py), its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

# gripper

An end effector that grasps, on a chain's flange.

**6 rungs** · 5 parameters · 1 aliases · 0 packed names · 0 deployment-only names · folder `end_effectors/gripper/`.

In code: `ladders()["gripper"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../peps/0004-model-ladders-by-type.md).
Projects the notes below name, and what they are: [MuJoCo](../index.md#name-mujoco).

Three views of one type. **Outside**: the contract a driver of it implements. **Inside**: its model ladder, from the ideal model up. **Generic**: a parametric part with a default and a range for every parameter.

=== "Outside"

    The contract every `gripper` driver implements: `gripper`, `robot_models.interfaces.Gripper` (defined in [`src/robot_models/interfaces/gripper.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/gripper.py)). Read from the code's `Contract` record. Spec: [PEP 0005](../peps/0005-part-outsides.md).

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

    #### Command, `command()` takes `robot_msgs.control.hw_sequence.GripperCommand`

    Block until the gripper applies the requested aperture (m) and effort cap (N).

    | field | type | default |
    | --- | --- | --- |
    | `width` | `float` | required |
    | `max_effort` | `float` | required |

    #### Settings `robot_models.interfaces.gripper.GripperSettings`

    - `max_effort`: N, the grip force cap the gripper never exceeds whatever a command asks. - `speed`: m/s, how fast the jaws open and close.

    | field | type | default |
    | --- | --- | --- |
    | `max_effort` | <code>float &#124; None</code> | `None` |
    | `speed` | <code>float &#124; None</code> | `None` |

    ### Utilities

    One-shot operations the part's own driver performs, by `run(name)`.

    | name | title | what it does | side effect |
    | --- | --- | --- | --- |
    | `check_comms` | Check communication | read its width once and report how fast it answered | `query` |
    | `reset` | Reset… | restart it: live settings return to the stored ones, the jaws stop | `interrupts` |
    | `identify` | Identify (twitch) | open the jaws a few millimetres and back | `moves` |

    ### Page

    This contract describes no page yet.


=== "Inside"

    ### About

    From the docstring of [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/ladder.py):

    Spec: PEP 0004 §5.11 and §6.10.

    The climb: M0 places a rigid tool at the tool centre point; M1 maps the width command to the finger opening; M2 adds
    the grip force and the contact friction that holds an object; M2.wear lets that friction change with grasp cycles. M6
    and M7 are the learned rungs every type has.

    ### The ladder

    ```mermaid
    flowchart BT
      M0_tcp["M0.tcp<br/>A rigid gripper at the<br/>tool centre point"]
      M1_width_map["M1.width_map<br/>Finger width map"]
      M2_contact["M2.contact<br/>Grip force and contact<br/>friction"]
      M2_wear["M2.wear<br/>Finger pads that glaze<br/>with grasps"]
      M6_residual{{"M6.residual<br/>Grey-box residual on<br/>M2.wear"}}
      M7_learned(["M7.learned<br/>Black-box network"])
      M0_tcp --> M1_width_map
      M1_width_map --> M2_contact
      M2_contact --> M2_wear
      M2_wear --> M6_residual
      M6_residual ~~~ M7_learned
      classDef physics fill:#e8f1fb,stroke:#2f6aa3,color:#10243a
      classDef wear fill:#e8f1fb,stroke:#2f6aa3,color:#10243a,stroke-dasharray:6 3
      classDef residual fill:#fdf0dc,stroke:#b06a00,color:#3a2400
      classDef learned fill:#f1e6fb,stroke:#7a3db3,color:#2a1040
      class M0_tcp,M1_width_map,M2_contact physics
      class M2_wear wear
      class M6_residual residual
      class M7_learned learned
    ```

    Read it bottom up: each solid arrow runs from a rung's base to the rung that extends it, and a rung needs everything below it on its own chain (its fallback). Blue box: a physics rung; dashed blue box: a wear rung (a parameter that grows with use); amber hexagon: the grey-box residual (M6) on a physics rung; purple rounded box: the learned net (M7), which extends no model.

    ### Rungs

    Bottom up. *Needs* is what the rung's model cannot run without, new over its base; *reads when stated* is what it uses when a source states it. A rung needs everything its base needs.

    *Runs code*: whether robot_models has code that runs this rung's equation today, and where. "no" means the rung is a model as data (its names, equation and references) that a twin or a fit implements elsewhere.

    | rung | title | base | needs (adds) | reads when stated (optional) | code | equation | references | runs code |
    | --- | --- | --- | --- | --- | --- | --- | --- | --- |
    | <a id="rung-m0-tcp"></a>`M0.tcp` | A rigid gripper at the tool centre point | — | `tcp_offset` | — | — | `tool = flange · tcp_offset` | [SICILIANO_2009](#ref-siciliano_2009) | **yes**: [`end_effectors/gripper/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/models.py), the forward model and its fit: `TcpParameters`, `WidthMapParameters`, `tool_pose`, `fit_tcp` |
    | <a id="rung-m1-width_map"></a>`M1.width_map` | Finger width map | [`M0.tcp`](#rung-m0-tcp) | `finger_width_map` | — | — | `width = finger_width_map(command)` | [PRATTICHIZZO_2016](#ref-prattichizzo_2016) | **yes**: [`end_effectors/gripper/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/models.py), the forward model and its fit: `WidthMapParameters`, `ContactParameters`, `finger_width`, `fit_width_map` |
    | <a id="rung-m2-contact"></a>`M2.contact` | Grip force and contact friction | [`M1.width_map`](#rung-m1-width_map) | `grip_force_map`, `contact_friction` | — | — | <code>force = grip_force_map(command, width), each pad's normal force; the object holds while, at each contact, &#124;tangential&#124; ≤ contact_friction·force (two pads hold about twice one pad's)</code> | [PRATTICHIZZO_2016](#ref-prattichizzo_2016), [MUJOCO_CONTACT](#ref-mujoco_contact) | **yes**: [`end_effectors/gripper/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/models.py), the forward model and its fit: `ContactParameters`, `pad_force`, `max_holding_load`, `holds`, `fit_contact` |
    | <a id="rung-m2-wear"></a>`M2.wear` | Finger pads that glaze with grasps<br>wears `contact_friction`: see [Wear](#wear) | [`M2.contact`](#rung-m2-contact) | `contact_friction_change` | — | — | `contact_friction(n) = contact_friction + contact_friction_change·n, n the grasp cycles so far` | [ARCHARD_1953](#ref-archard_1953), [LU_MEEKER_1993](#ref-lu_meeker_1993) | no |
    | <a id="rung-m6-residual"></a>`M6.residual` | Grey-box residual on M2.wear | [`M2.wear`](#rung-m2-wear) | — | — | — | `M2.wear + an MLP residual width from 3 samples of width command, measured width and finger current` | [NGUYEN_TUONG_2010](#ref-nguyen_tuong_2010) | no |
    | <a id="rung-m7-learned"></a>`M7.learned` | Black-box network | — | — | — | — | `an MLP over 5 samples of width command, width and finger current → finger force` | [HWANGBO_2019](#ref-hwangbo_2019) | no |

    ### Wear

    Which parameter grows with use, with what, by which law, at which rate.

    | rung | parameter that wears | grows with | law | rate |
    | --- | --- | --- | --- | --- |
    | [`M2.wear`](#rung-m2-wear) | [`contact_friction`](#param-contact_friction) | grasp cycles (cycle) | linear: `p(u) = p0 + k·u` | [`contact_friction_change`](#param-contact_friction_change) |

    ### Vocabulary

    Every parameter the ladder holds, by the rung that first reads it. — as a unit: dimensionless (a ratio or a count).

    | parameter | SI unit | shape | definition | first read on |
    | --- | --- | --- | --- | --- |
    | <a id="param-tcp_offset"></a>`tcp_offset` | m | pose | The tool centre point's offset from the flange the gripper mounts on. | [`M0.tcp`](#rung-m0-tcp) |
    | <a id="param-finger_width_map"></a>`finger_width_map` | m | map | Finger opening as a function of the width command. | [`M1.width_map`](#rung-m1-width_map) |
    | <a id="param-grip_force_map"></a>`grip_force_map` | N | map | The normal force each finger pad presses the object with, as a function of the command and the width: what a gauge squeezed between two jaws reads. A datasheet's gripping force summed over the jaws is twice it on a two-jaw gripper. | [`M2.contact`](#rung-m2-contact) |
    | <a id="param-contact_friction"></a>`contact_friction` | — | scalar | Coefficient of friction between the finger pads and the object. | [`M2.contact`](#rung-m2-contact) |
    | <a id="param-contact_friction_change"></a>`contact_friction_change` | 1/cycle | scalar | How much contact_friction changes per grasp cycle (pad wear and glazing). | [`M2.wear`](#rung-m2-wear) |

    ### Aliases

    Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

    | alias | canonical | unit | note |
    | --- | --- | --- | --- |
    | `contact_friction_change_per_cycle` | [`contact_friction_change`](#param-contact_friction_change) | 1/cycle *(canonical)* |   |

    ### Packed names

    Names for one array that carries several of these parameters; never read as one parameter.

    None.

    ### Deployment-only names

    Names some model reads that are not the type's own: a deployment sets them, or the mount gives them.

    None.

    ### References

    The works the rungs cite, by their names in [`robot_models.references`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/references.py).

    - <a id="ref-archard_1953"></a>**ARCHARD_1953**: Archard (1953). Contact and rubbing of flat surfaces. Journal of Applied Physics. [doi:10.1063/1.1721448](https://doi.org/10.1063/1.1721448). What the rung uses: wear volume grows with the load carried times the distance slid. Cited by [`M2.wear`](#rung-m2-wear).
    - <a id="ref-hwangbo_2019"></a>**HWANGBO_2019**: Hwangbo, Lee, Dosovitskiy, Bellicoso, Tsounis, Koltun, Hutter (2019). Learning agile and dynamic motor skills for legged robots. Science Robotics. [doi:10.1126/scirobotics.aau5872](https://doi.org/10.1126/scirobotics.aau5872). What the rung uses: ANYmal's actuator net: an MLP over position error and velocity at t, t − 10 ms, t − 20 ms, 3 × 32 softsign (arXiv:1901.08652). Cited by [`M7.learned`](#rung-m7-learned).
    - <a id="ref-lu_meeker_1993"></a>**LU_MEEKER_1993**: Lu, Meeker (1993). Using degradation measures to estimate a time-to-failure distribution. Technometrics. [doi:10.1080/00401706.1993.10485038](https://doi.org/10.1080/00401706.1993.10485038). What the rung uses: a degradation path in usage, linear the simplest, crossing a failure threshold. Cited by [`M2.wear`](#rung-m2-wear).
    - <a id="ref-mujoco_contact"></a>**MUJOCO_CONTACT**: MuJoCo (2026). Computation: the contact model. [https://mujoco.readthedocs.io/en/stable/computation/index.html](https://mujoco.readthedocs.io/en/stable/computation/index.html) (doc). What the rung uses: soft contact with friction cones, what the twin's grasp runs on. Cited by [`M2.contact`](#rung-m2-contact).
    - <a id="ref-nguyen_tuong_2010"></a>**NGUYEN_TUONG_2010**: Nguyen-Tuong, Peters (2010). Using model knowledge for learning inverse dynamics. IEEE International Conference on Robotics and Automation. [doi:10.1109/ROBOT.2010.5509858](https://doi.org/10.1109/ROBOT.2010.5509858). What the rung uses: a physics model plus a learned residual. Cited by [`M6.residual`](#rung-m6-residual).
    - <a id="ref-prattichizzo_2016"></a>**PRATTICHIZZO_2016**: Prattichizzo, Trinkle (2016). Grasping. In Springer Handbook of Robotics, 2nd ed. Springer. [doi:10.1007/978-3-319-32552-1_38](https://doi.org/10.1007/978-3-319-32552-1_38) (chapter). What the rung uses: contact, friction cones and grasp force. Cited by [`M1.width_map`](#rung-m1-width_map), [`M2.contact`](#rung-m2-contact).
    - <a id="ref-siciliano_2009"></a>**SICILIANO_2009**: Siciliano, Sciavicco, Villani, Oriolo (2009). Robotics: Modelling, Planning and Control. Springer. [doi:10.1007/978-1-84628-642-1](https://doi.org/10.1007/978-1-84628-642-1) (book). What the rung uses: rigid-body joint dynamics and reflected inertia. Cited by [`M0.tcp`](#rung-m0-tcp).

=== "Generic"

    The generic part: a `gripper` with a default for every parameter, and a reasonable range for most, each with its basis. Read from `robot_models.generic.defaults('gripper')` (source: [`generic/by_type/gripper.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/gripper.py)). Spec: [PEP 0006](../peps/0006-generic-parts.md).

    Bases:

    - **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
    - **typical**: a typical value or range a cited work reports
    - **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

    ### Example

    ```python
    from robot_models.generic import generic

    part = generic("gripper", contact_friction=1.6)
    print(part)

    print(part.contact_friction)
    print(part.source("contact_friction"))

    print(part.source("tcp_offset"))
    ```

    Prints:

    ```text
    GenericPart(gripper: 5 values, set by you: contact_friction=1.6)
    1.6
    generic gripper: set by the caller
    generic gripper: default (chosen: 150 mm along the flange axis)
    ```

    ### Defaults and ranges

    Values in the parameter's SI unit. A value outside its range raises `OutsideRange` unless `allow_outside=True`.

    | parameter | SI unit | default | basis: why | range | range basis: why | reference |
    | --- | --- | --- | --- | --- | --- | --- |
    | [`tcp_offset`](#param-tcp_offset) | m | `((0.0, 0.0, 0.15), (0.0, 0.0, 0.0))` | chosen: 150 mm along the flange axis | — | — | — |
    | [`finger_width_map`](#param-finger_width_map) | m | `{0.0: 0.085, 1.0: 0.0}` | chosen: command 0 open at 85 mm, 1 closed, linear between | `[0.0, 1.0]` | chosen: command 0 open at 85 mm, 1 closed, linear between | — |
    | [`grip_force_map`](#param-grip_force_map) | N | `{0.0: 0.0, 1.0: 50.0}` | chosen: 50 N per pad at full command, linear | `[0.0, 2000.0]` | chosen: 50 N per pad at full command, linear | — |
    | [`contact_friction`](#param-contact_friction) | — | `0.8` | chosen: rubber pads on dry packaging | `[0.05, 2.0]` | chosen: rubber pads on dry packaging | — |
    | [`contact_friction_change`](#param-contact_friction_change) | 1/cycle | `0.0` | chosen: no wear unless you set it (per grasp cycle) | `[0.0, —]` | physical: a wear rate here only grows the parameter | — |
