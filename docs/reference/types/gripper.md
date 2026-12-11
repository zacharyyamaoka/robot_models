---
title: gripper
toc_all_h1: true
---

> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/ladder.py), its datasheet class, its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

**`gripper`**: An end effector that grasps, on a chain's flange.

**6 models** on 5 rungs · 5 parameters across its models · 1 aliases · 0 packed names · 0 deployment-only names · folder `end_effectors/gripper/`.

In code: `ladders()["gripper"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../../peps/0004-model-ladders-by-type.md).
Projects the notes below name, and what they are: [MuJoCo](../index.md#name-mujoco).

# Parameters

`gripper` has no datasheet class yet, so its stock parameters are its ladder's vocabulary. The Source tab shows its definitions in [`src/robot_models/end_effectors/gripper/ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/ladder.py) as written.

=== "Table"

    Every parameter the ladder holds, by the model that first reads it, with every model that reads it, and the line that defines it. — as a unit: dimensionless (a ratio or a count).

    | name | SI unit | shape | meaning | read by models | source |
    | --- | --- | --- | --- | --- | --- |
    | <a id="param-tcp_offset"></a>`tcp_offset` | m | pose | The tool centre point's offset from the flange the gripper mounts on. | [`M0.tcp`](#rung-m0-tcp), [`M1.width_map`](#rung-m1-width_map), [`M2.contact`](#rung-m2-contact), [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L27](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/ladder.py#L27) |
    | <a id="param-finger_width_map"></a>`finger_width_map` | m | map | Finger opening as a function of the width command. | [`M1.width_map`](#rung-m1-width_map), [`M2.contact`](#rung-m2-contact), [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L34](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/ladder.py#L34) |
    | <a id="param-grip_force_map"></a>`grip_force_map` | N | map | The normal force each finger pad presses the object with, as a function of the command and the width: what a gauge squeezed between two jaws reads. A datasheet's gripping force summed over the jaws is twice it on a two-jaw gripper. | [`M2.contact`](#rung-m2-contact), [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L44](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/ladder.py#L44) |
    | <a id="param-contact_friction"></a>`contact_friction` | — | scalar | Coefficient of friction between the finger pads and the object. | [`M2.contact`](#rung-m2-contact), [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L52](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/ladder.py#L52) |
    | <a id="param-contact_friction_change"></a>`contact_friction_change` | 1/cycle | scalar | How much contact_friction changes per grasp cycle (pad wear and glazing). | [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L58](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/ladder.py#L58) |

=== "Source"

    ```python title="src/robot_models/end_effectors/gripper/ladder.py" linenums="27"
    --8<-- "src/robot_models/end_effectors/gripper/ladder.py:27:62"
    ```

## Aliases

Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

| alias | canonical | unit | note |
| --- | --- | --- | --- |
| `contact_friction_change_per_cycle` | [`contact_friction_change`](#param-contact_friction_change) | 1/cycle *(canonical)* |   |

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

Read it bottom up: each solid arrow runs from a model's base to the model that extends it, and a model needs everything below it on its own chain (its fallback). Models on the same rung (the same M number) are variants of each other. Blue box: a physics model; dashed blue box: a wear variant (a parameter that grows with use); amber hexagon: the grey-box residual (M6) on a physics model; purple rounded box: the learned net (M7), which extends no model.

| rung | model | parameters | adds | runs code |
| --- | --- | ---: | --- | --- |
| M0 | [`M0.tcp`](#rung-m0-tcp) A rigid gripper at the tool centre point | 1 | `tcp_offset` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/models.py) |
| M1 | [`M1.width_map`](#rung-m1-width_map) Finger width map | 2 | `finger_width_map` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/models.py) |
| M2 | [`M2.contact`](#rung-m2-contact) Grip force and contact friction | 4 | `grip_force_map`, `contact_friction` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/models.py) |
| M2 | [`M2.wear`](#rung-m2-wear) Finger pads that glaze with grasps | 5 | `contact_friction_change` | no |
| M6 | [`M6.residual`](#rung-m6-residual) Grey-box residual on M2.wear | 5 (plus the residual's weights, not counted) | — | no |
| M7 | [`M7.learned`](#rung-m7-learned) Black-box network | 0 (named; the net's weights are not counted) | — | no |

**About this ladder**, from the docstring of its [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/ladder.py):

Spec: PEP 0004 §5.11 and §6.10.

The climb: M0 places a rigid tool at the tool centre point; M1 maps the width command to the finger opening; M2 adds
the grip force and the contact friction that holds an object; M2.wear lets that friction change with grasp cycles. M6
and M7 are the learned models every type has.

## M0.tcp — A rigid gripper at the tool centre point { #rung-m0-tcp }

=== "Equation"

    ```text
    tool = flange · tcp_offset
    ```

=== "Source"

    ```python title="src/robot_models/end_effectors/gripper/ladder.py" linenums="68"
    --8<-- "src/robot_models/end_effectors/gripper/ladder.py:68:76"
    ```

- **Parameters**: 1
- **Needs (new over its base)**: `tcp_offset`
- **Reads when stated**: —
- **Base**: none: the root of the ladder
- **Fallback chain**: [`M0.tcp`](#rung-m0-tcp)
- **Runs code**: **yes**: [`end_effectors/gripper/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/models.py), the forward model and its fit: `TcpParameters`, `WidthMapParameters`, `tool_pose`, `fit_tcp`
- **References**:
    - **SICILIANO_2009**: Siciliano, Sciavicco, Villani, Oriolo (2009). Robotics: Modelling, Planning and Control. Springer. [doi:10.1007/978-1-84628-642-1](https://doi.org/10.1007/978-1-84628-642-1) (book). What the model uses: rigid-body joint dynamics and reflected inertia

## M1.width_map — Finger width map { #rung-m1-width_map }

=== "Equation"

    ```text
    width = finger_width_map(command)
    ```

=== "Source"

    ```python title="src/robot_models/end_effectors/gripper/ladder.py" linenums="77"
    --8<-- "src/robot_models/end_effectors/gripper/ladder.py:77:85"
    ```

- **Parameters**: 2
- **Needs (new over its base)**: `finger_width_map`
- **Reads when stated**: —
- **Base**: [`M0.tcp`](#rung-m0-tcp)
- **Fallback chain**: [`M1.width_map`](#rung-m1-width_map) → [`M0.tcp`](#rung-m0-tcp)
- **Runs code**: **yes**: [`end_effectors/gripper/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/models.py), the forward model and its fit: `WidthMapParameters`, `ContactParameters`, `finger_width`, `fit_width_map`
- **References**:
    - **PRATTICHIZZO_2016**: Prattichizzo, Trinkle (2016). Grasping. In Springer Handbook of Robotics, 2nd ed. Springer. [doi:10.1007/978-3-319-32552-1_38](https://doi.org/10.1007/978-3-319-32552-1_38) (chapter). What the model uses: contact, friction cones and grasp force

## M2.contact — Grip force and contact friction { #rung-m2-contact }

Variants on rung M2: [`M2.wear`](#rung-m2-wear).

=== "Equation"

    ```text
    force = grip_force_map(command, width), each pad's normal force; the object
    holds while, at each contact, |tangential| ≤ contact_friction·force (two
    pads hold about twice one pad's)
    ```

=== "Source"

    ```python title="src/robot_models/end_effectors/gripper/ladder.py" linenums="86"
    --8<-- "src/robot_models/end_effectors/gripper/ladder.py:86:98"
    ```

- **Parameters**: 4
- **Needs (new over its base)**: `grip_force_map`, `contact_friction`
- **Reads when stated**: —
- **Base**: [`M1.width_map`](#rung-m1-width_map)
- **Fallback chain**: [`M2.contact`](#rung-m2-contact) → [`M1.width_map`](#rung-m1-width_map) → [`M0.tcp`](#rung-m0-tcp)
- **Runs code**: **yes**: [`end_effectors/gripper/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/end_effectors/gripper/models.py), the forward model and its fit: `ContactParameters`, `pad_force`, `max_holding_load`, `holds`, `fit_contact`
- **References**:
    - **PRATTICHIZZO_2016**: Prattichizzo, Trinkle (2016). Grasping. In Springer Handbook of Robotics, 2nd ed. Springer. [doi:10.1007/978-3-319-32552-1_38](https://doi.org/10.1007/978-3-319-32552-1_38) (chapter). What the model uses: contact, friction cones and grasp force
    - **MUJOCO_CONTACT**: MuJoCo (2026). Computation: the contact model. [https://mujoco.readthedocs.io/en/stable/computation/index.html](https://mujoco.readthedocs.io/en/stable/computation/index.html) (doc). What the model uses: soft contact with friction cones, what the twin's grasp runs on

## M2.wear — Finger pads that glaze with grasps { #rung-m2-wear }

Variants on rung M2: [`M2.contact`](#rung-m2-contact).

=== "Equation"

    ```text
    contact_friction(n) = contact_friction + contact_friction_change·n, n the
    grasp cycles so far
    ```

=== "Source"

    ```python title="src/robot_models/end_effectors/gripper/ladder.py" linenums="99"
    --8<-- "src/robot_models/end_effectors/gripper/ladder.py:99:116"
    ```

- **Parameters**: 5
- **Needs (new over its base)**: `contact_friction_change`
- **Reads when stated**: —
- **Base**: [`M2.contact`](#rung-m2-contact)
- **Fallback chain**: [`M2.wear`](#rung-m2-wear) → [`M2.contact`](#rung-m2-contact) → [`M1.width_map`](#rung-m1-width_map) → [`M0.tcp`](#rung-m0-tcp)
- **Wears**: `contact_friction` grows with grasp cycles (cycle), linear law `p(u) = p0 + k·u`, at rate `contact_friction_change`
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **ARCHARD_1953**: Archard (1953). Contact and rubbing of flat surfaces. Journal of Applied Physics. [doi:10.1063/1.1721448](https://doi.org/10.1063/1.1721448). What the model uses: wear volume grows with the load carried times the distance slid
    - **LU_MEEKER_1993**: Lu, Meeker (1993). Using degradation measures to estimate a time-to-failure distribution. Technometrics. [doi:10.1080/00401706.1993.10485038](https://doi.org/10.1080/00401706.1993.10485038). What the model uses: a degradation path in usage, linear the simplest, crossing a failure threshold

## M6.residual — Grey-box residual on M2.wear { #rung-m6-residual }

=== "Equation"

    ```text
    M2.wear + an MLP residual width from 3 samples of width command, measured
    width and finger current
    ```

=== "Source"

    ```python title="src/robot_models/end_effectors/gripper/ladder.py" linenums="117"
    --8<-- "src/robot_models/end_effectors/gripper/ladder.py:117:126"
    ```

- **Parameters**: 5 (plus the residual's weights, not counted)
- **Needs (new over its base)**: —
- **Reads when stated**: —
- **Base**: [`M2.wear`](#rung-m2-wear)
- **Fallback chain**: [`M6.residual`](#rung-m6-residual) → [`M2.wear`](#rung-m2-wear) → [`M2.contact`](#rung-m2-contact) → [`M1.width_map`](#rung-m1-width_map) → [`M0.tcp`](#rung-m0-tcp)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **NGUYEN_TUONG_2010**: Nguyen-Tuong, Peters (2010). Using model knowledge for learning inverse dynamics. IEEE International Conference on Robotics and Automation. [doi:10.1109/ROBOT.2010.5509858](https://doi.org/10.1109/ROBOT.2010.5509858). What the model uses: a physics model plus a learned residual

## M7.learned — Black-box network { #rung-m7-learned }

=== "Equation"

    ```text
    an MLP over 5 samples of width command, width and finger current → finger
    force
    ```

=== "Source"

    ```python title="src/robot_models/end_effectors/gripper/ladder.py" linenums="127"
    --8<-- "src/robot_models/end_effectors/gripper/ladder.py:127:135"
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

What a driver of this type (`gripper`) offers the rest of the robot: the contract `gripper`, `robot_models.interfaces.Gripper` (defined in [`src/robot_models/interfaces/gripper.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/gripper.py)), read from the code's `Contract` record. Input ports on the left, output ports on the right, each labelled with the robot_msgs type it carries. Spec: [PEP 0005](../../peps/0005-part-outsides.md).

```mermaid
flowchart LR
  part["gripper<br/>driver contract: gripper"]
  command_in(["command(command)"]) -->|"GripperCommand"| part
  configure_in(["configure(changes)"]) -->|"GripperSettings"| part
  run_in(["run(name)"]) -->|"check_comms · reset · identify"| part
  part -->|"JointState"| read_out(["read()"])
  part -->|"GripperSettings"| settings_out(["settings()"])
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

**Drivers.** No stock generic driver for `gripper` yet ([PEP 0012](../../peps/0012-every-part-type-has-one-stock-generic-driver.md)): [`IdealGripper`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/ideal.py) answers it by stepping its models directly; vendor drivers (`driver_<maker>` packages) answer the same contract.

## Command (in)

`command(command)` takes `GripperCommand`.

### `GripperCommand`

`robot_msgs.control.hw_sequence.GripperCommand`.

Block until the gripper applies the requested aperture (m) and effort cap (N).

| field | type | default |
| --- | --- | --- |
| `width` | `float` | required |
| `max_effort` | `float` | required |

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

### `Header`, inside it

`stamp` is seconds since the Unix epoch (or since sim start); `frame_id` names the frame.

| field | type | default |
| --- | --- | --- |
| `stamp` | `float` | `0.0` |
| `frame_id` | `str` | `''` |
| `meta` | `Mapping[str, str]` | `FrozenDict()` |

## Settings (in and out)

`configure(changes)` applies and `settings()` returns `GripperSettings`, the type's config. A settings field of None means "not supported here" when read, "leave as is" when applied; `configure` returns what reads back.

### `GripperSettings`

`robot_models.interfaces.gripper.GripperSettings`.

- `max_effort`: N, the grip force cap the gripper never exceeds whatever a command asks. - `speed`: m/s, how fast the jaws open and close.

| field | type | default |
| --- | --- | --- |
| `max_effort` | <code>float &#124; None</code> | `None` |
| `speed` | <code>float &#124; None</code> | `None` |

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
| `check_comms` | Check communication | read its width once and report how fast it answered | `query` |
| `reset` | Reset… | restart it: live settings return to the stored ones, the jaws stop | `interrupts` |
| `identify` | Identify (twitch) | open the jaws a few millimetres and back | `moves` |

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

The generic part: a `gripper` with a default for every parameter, and a reasonable range for most, each with its basis (its parameters; the generic driver that runs a part is under [Outside](#outside)). Read from `robot_models.generic.defaults('gripper')` (source: [`generic/by_type/gripper.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/gripper.py)). Spec: [PEP 0006](../../peps/0006-generic-parts.md).

Bases:

- **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
- **typical**: a typical value or range a cited work reports
- **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

## Example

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

## Defaults and ranges

Values in the parameter's SI unit. A value outside its range raises `OutsideRange` unless `allow_outside=True`.

| parameter | SI unit | default | basis: why | range | range basis: why | reference |
| --- | --- | --- | --- | --- | --- | --- |
| [`tcp_offset`](#param-tcp_offset) | m | `((0.0, 0.0, 0.15), (0.0, 0.0, 0.0))` | chosen: 150 mm along the flange axis | — | — | — |
| [`finger_width_map`](#param-finger_width_map) | m | `{0.0: 0.085, 1.0: 0.0}` | chosen: command 0 open at 85 mm, 1 closed, linear between | `[0.0, 1.0]` | chosen: command 0 open at 85 mm, 1 closed, linear between | — |
| [`grip_force_map`](#param-grip_force_map) | N | `{0.0: 0.0, 1.0: 50.0}` | chosen: 50 N per pad at full command, linear | `[0.0, 2000.0]` | chosen: 50 N per pad at full command, linear | — |
| [`contact_friction`](#param-contact_friction) | — | `0.8` | chosen: rubber pads on dry packaging | `[0.05, 2.0]` | chosen: rubber pads on dry packaging | — |
| [`contact_friction_change`](#param-contact_friction_change) | 1/cycle | `0.0` | chosen: no wear unless you set it (per grasp cycle) | `[0.0, —]` | physical: a wear rate here only grows the parameter | — |
