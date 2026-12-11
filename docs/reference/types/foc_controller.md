---
title: foc_controller
toc_all_h1: true
---

> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/foc_controller/ladder.py), its datasheet class, its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

**`foc_controller`**: A field-oriented-control motor drive board.

**6 models** on 5 rungs · 7 parameters across its models · 4 aliases · 1 packed names · 3 deployment-only names · folder `actuators/servo/foc_controller/`.

In code: `ladders()["foc_controller"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../../peps/0004-model-ladders-by-type.md).
Projects the notes below name, and what they are: [robotparts](../index.md#name-robotparts), [sim2real](../index.md#name-sim2real).

# Parameters

`foc_controller` has no datasheet class yet, so its stock parameters are its ladder's vocabulary. The Source tab shows its definitions in [`src/robot_models/actuators/servo/foc_controller/ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/foc_controller/ladder.py) as written.

=== "Table"

    Every parameter the ladder holds, by the model that first reads it, with every model that reads it, and the line that defines it. — as a unit: dimensionless (a ratio or a count).

    | name | SI unit | shape | meaning | read by models | source |
    | --- | --- | --- | --- | --- | --- |
    | <a id="param-command_latency"></a>`command_latency` | s | scalar | Time from a command reaching the drive to its first response: the transport delay before the current loop. | [`M1.delay_loop`](#rung-m1-delay_loop), [`M2.ceiling_heat`](#rung-m2-ceiling_heat), [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L21](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/foc_controller/ladder.py#L21) |
    | <a id="param-current_loop_bandwidth"></a>`current_loop_bandwidth` | Hz | scalar | The drive's closed-loop current (torque) bandwidth: the corner of its first-order current loop. | [`M1.delay_loop`](#rung-m1-delay_loop), [`M2.ceiling_heat`](#rung-m2-ceiling_heat), [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L28](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/foc_controller/ladder.py#L28) |
    | <a id="param-torque_scale"></a>`torque_scale` | — | scalar | Torque the drive delivers over the torque it was commanded: its torque-constant calibration error. | [`M1.delay_loop`](#rung-m1-delay_loop), [`M2.ceiling_heat`](#rung-m2-ceiling_heat), [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L34](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/foc_controller/ladder.py#L34) |
    | <a id="param-voltage_available"></a>`voltage_available` | V | scalar | The largest phase voltage the drive can apply: its bus voltage times its modulation limit. | [`M2.ceiling_heat`](#rung-m2-ceiling_heat), [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L42](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/foc_controller/ladder.py#L42) |
    | <a id="param-board_thermal_resistance"></a>`board_thermal_resistance` | K/W | scalar | The board's temperature rise per watt it dissipates. | [`M2.ceiling_heat`](#rung-m2-ceiling_heat), [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L48](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/foc_controller/ladder.py#L48) |
    | <a id="param-board_thermal_time_constant"></a>`board_thermal_time_constant` | s | scalar | Time constant of the board temperature's first-order rise. | [`M2.ceiling_heat`](#rung-m2-ceiling_heat), [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L54](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/foc_controller/ladder.py#L54) |
    | <a id="param-board_thermal_growth"></a>`board_thermal_growth` | K/W/h | scalar | How fast board_thermal_resistance grows per deployment hour (its cooling ageing). | [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L62](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/foc_controller/ladder.py#L62) |

=== "Source"

    ```python title="src/robot_models/actuators/servo/foc_controller/ladder.py" linenums="21"
    --8<-- "src/robot_models/actuators/servo/foc_controller/ladder.py:21:67"
    ```

## Aliases

Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

| alias | canonical | unit | note |
| --- | --- | --- | --- |
| `board_thermal_growth_per_h` | [`board_thermal_growth`](#param-board_thermal_growth) | K/W/h *(canonical)* |   |
| `command_delay_s` | [`command_latency`](#param-command_latency) | s *(canonical)* | The twin's transport delay; the registry's command_latency is measured host to first response over a named bus. |
| `current_loop_hz` | [`current_loop_bandwidth`](#param-current_loop_bandwidth) | Hz *(canonical)* | The twin's first-order loop corner, which is its −3 dB bandwidth. |
| `voltage_available_v` | [`voltage_available`](#param-voltage_available) | V *(canonical)* |   |

## Packed names

Names for one array that carries several of these parameters; never read as one parameter.

| packed name | carries | order | note |
| --- | --- | --- | --- |
| `board_thermal` | [`board_thermal_resistance`](#param-board_thermal_resistance), [`board_thermal_time_constant`](#param-board_thermal_time_constant) | its full entry order | sim2real's driver card: (K/W, s). |

## Deployment-only names

Names some model reads that are not the type's own: a deployment sets them, or the mount gives them.

- *config*: a setting a deployment writes (a gain, a cap, a rate): read from its config, never fitted to the type.

| name | role | where it belongs |
| --- | --- | --- |
| `max_voltage_factor` | config | The firmware's modulation-limit setting: the deployment's config. |
| `telemetry_rate_hz` | config | The host loop's rate: the deployment's config. |
| `torque_cap_nm` | config | The runner's torque cap: the deployment's config. |

# Models

A model key is `M{rung}.{name}`: the rung (M0 to M7) says how much physics it carries, and models on the same rung are variants of each other. Every model reads the parameters of everything below it on its chain.

```mermaid
flowchart BT
  M0_ideal["M0.ideal<br/>An ideal drive: the<br/>commanded current"]
  M1_delay_loop["M1.delay_loop<br/>Transport delay, a<br/>first-order current loop<br/>and its torque scale"]
  M2_ceiling_heat["M2.ceiling_heat<br/>Voltage ceiling and<br/>board heating"]
  M2_wear["M2.wear<br/>Board cooling that ages<br/>with hours"]
  M6_residual{{"M6.residual<br/>Grey-box residual on<br/>M2.wear"}}
  M7_learned(["M7.learned<br/>Black-box network"])
  M0_ideal --> M1_delay_loop
  M1_delay_loop --> M2_ceiling_heat
  M2_ceiling_heat --> M2_wear
  M2_wear --> M6_residual
  M6_residual ~~~ M7_learned
  classDef physics fill:#e8f1fb,stroke:#2f6aa3,color:#10243a
  classDef wear fill:#e8f1fb,stroke:#2f6aa3,color:#10243a,stroke-dasharray:6 3
  classDef residual fill:#fdf0dc,stroke:#b06a00,color:#3a2400
  classDef learned fill:#f1e6fb,stroke:#7a3db3,color:#2a1040
  class M0_ideal,M1_delay_loop,M2_ceiling_heat physics
  class M2_wear wear
  class M6_residual residual
  class M7_learned learned
```

Read it bottom up: each solid arrow runs from a model's base to the model that extends it, and a model needs everything below it on its own chain (its fallback). Models on the same rung (the same M number) are variants of each other. Blue box: a physics model; dashed blue box: a wear variant (a parameter that grows with use); amber hexagon: the grey-box residual (M6) on a physics model; purple rounded box: the learned net (M7), which extends no model.

| rung | model | parameters | adds | runs code |
| --- | --- | ---: | --- | --- |
| M0 | [`M0.ideal`](#rung-m0-ideal) An ideal drive: the commanded current | 0 | — | no |
| M1 | [`M1.delay_loop`](#rung-m1-delay_loop) Transport delay, a first-order current loop and its torque scale | 3 | `command_latency`, `current_loop_bandwidth`, `torque_scale` | no |
| M2 | [`M2.ceiling_heat`](#rung-m2-ceiling_heat) Voltage ceiling and board heating | 6 | `voltage_available`, `board_thermal_resistance`, `board_thermal_time_constant` | no |
| M2 | [`M2.wear`](#rung-m2-wear) Board cooling that ages with hours | 7 | `board_thermal_growth` | no |
| M6 | [`M6.residual`](#rung-m6-residual) Grey-box residual on M2.wear | 7 (plus the residual's weights, not counted) | — | no |
| M7 | [`M7.learned`](#rung-m7-learned) Black-box network | 0 (named; the net's weights are not counted) | — | no |

**About this ladder**, from the docstring of its [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/foc_controller/ladder.py):

    from robot_models.actuators.servo.foc_controller.ladder import LADDER
    LADDER.parameters("M2.ceiling_heat")   # what the voltage-ceiling and heating model needs, M1's names included

Models: M0 the commanded current as is, M1 the transport delay and first-order current loop, M2 the voltage ceiling and
the board's heating (and M2.wear, the board's cooling ageing with hours), M6 the grey-box residual, M7 the learned net.
A deployment's own settings (torque cap, host loop rate, modulation-limit setting) are not a model's parameters: see
`deployment`.

Spec: PEP 0004 §5.5 and §6.4. Sources: sim2real's `driver` card (its models, parameters and equations).

## M0.ideal — An ideal drive: the commanded current { #rung-m0-ideal }

=== "Equation"

    ```text
    i_q = i_cmd (a deployment's torque cap clamps it)
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/foc_controller/ladder.py" linenums="82"
    --8<-- "src/robot_models/actuators/servo/foc_controller/ladder.py:82:91"
    ```

- **Parameters**: 0
- **Needs (new over its base)**: —
- **Reads when stated**: —
- **Base**: none: the root of the ladder
- **Fallback chain**: [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **KRISHNAN_2010**: Krishnan (2010). Permanent Magnet Synchronous and Brushless DC Motor Drives. CRC Press. [doi:10.1201/9781420014235](https://doi.org/10.1201/9781420014235) (book). What the model uses: field-oriented current loops of PM drives

## M1.delay_loop — Transport delay, a first-order current loop and its torque scale { #rung-m1-delay_loop }

=== "Equation"

    ```text
    i_q = torque_scale·LPF(current_loop_bandwidth)[i_cmd(t − command_latency)]
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/foc_controller/ladder.py" linenums="92"
    --8<-- "src/robot_models/actuators/servo/foc_controller/ladder.py:92:100"
    ```

- **Parameters**: 3
- **Needs (new over its base)**: `command_latency`, `current_loop_bandwidth`, `torque_scale`
- **Reads when stated**: —
- **Base**: [`M0.ideal`](#rung-m0-ideal)
- **Fallback chain**: [`M1.delay_loop`](#rung-m1-delay_loop) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **KRISHNAN_2010**: Krishnan (2010). Permanent Magnet Synchronous and Brushless DC Motor Drives. CRC Press. [doi:10.1201/9781420014235](https://doi.org/10.1201/9781420014235) (book). What the model uses: field-oriented current loops of PM drives

## M2.ceiling_heat — Voltage ceiling and board heating { #rung-m2-ceiling_heat }

Variants on rung M2: [`M2.wear`](#rung-m2-wear).

=== "Equation"

    ```text
    M1.delay_loop clamped to the voltage ceiling (voltage_available −
    ω·kt/1.5)/R of the motor it drives; board_thermal_time_constant·dΔT/dt =
    board_thermal_resistance·P_loss − ΔT, ΔT the board's rise over ambient
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/foc_controller/ladder.py" linenums="101"
    --8<-- "src/robot_models/actuators/servo/foc_controller/ladder.py:101:115"
    ```

- **Parameters**: 6
- **Needs (new over its base)**: `voltage_available`, `board_thermal_resistance`, `board_thermal_time_constant`
- **Reads when stated**: —
- **Base**: [`M1.delay_loop`](#rung-m1-delay_loop)
- **Fallback chain**: [`M2.ceiling_heat`](#rung-m2-ceiling_heat) → [`M1.delay_loop`](#rung-m1-delay_loop) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **KRAUSE_2013**: Krause, Wasynczuk, Sudhoff, Pekarek (2013). Analysis of Electric Machinery and Drive Systems, 3rd ed. Wiley-IEEE Press. [doi:10.1002/9781118524336](https://doi.org/10.1002/9781118524336) (book). What the model uses: the PM machine's electrical model: R, L, back-EMF, the voltage ceiling
    - **KRISHNAN_2010**: Krishnan (2010). Permanent Magnet Synchronous and Brushless DC Motor Drives. CRC Press. [doi:10.1201/9781420014235](https://doi.org/10.1201/9781420014235) (book). What the model uses: field-oriented current loops of PM drives

## M2.wear — Board cooling that ages with hours { #rung-m2-wear }

Variants on rung M2: [`M2.ceiling_heat`](#rung-m2-ceiling_heat).

=== "Equation"

    ```text
    board_thermal_resistance(h) = board_thermal_resistance +
    board_thermal_growth·h
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/foc_controller/ladder.py" linenums="116"
    --8<-- "src/robot_models/actuators/servo/foc_controller/ladder.py:116:133"
    ```

- **Parameters**: 7
- **Needs (new over its base)**: `board_thermal_growth`
- **Reads when stated**: —
- **Base**: [`M2.ceiling_heat`](#rung-m2-ceiling_heat)
- **Fallback chain**: [`M2.wear`](#rung-m2-wear) → [`M2.ceiling_heat`](#rung-m2-ceiling_heat) → [`M1.delay_loop`](#rung-m1-delay_loop) → [`M0.ideal`](#rung-m0-ideal)
- **Wears**: `board_thermal_resistance` grows with deployment hours (h), linear law `p(u) = p0 + k·u`, at rate `board_thermal_growth`
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **LU_MEEKER_1993**: Lu, Meeker (1993). Using degradation measures to estimate a time-to-failure distribution. Technometrics. [doi:10.1080/00401706.1993.10485038](https://doi.org/10.1080/00401706.1993.10485038). What the model uses: a degradation path in usage, linear the simplest, crossing a failure threshold
    - **MEEKER_1998**: Meeker, Escobar, Lu (1998). Accelerated degradation tests: modeling and analysis. Technometrics. [doi:10.1080/00401706.1998.10485191](https://doi.org/10.1080/00401706.1998.10485191). What the model uses: degradation paths fitted and extrapolated to a threshold

## M6.residual — Grey-box residual on M2.wear { #rung-m6-residual }

=== "Equation"

    ```text
    M2.wear + an MLP residual q-current from 3 samples of current command, rotor
    speed and bus voltage
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/foc_controller/ladder.py" linenums="134"
    --8<-- "src/robot_models/actuators/servo/foc_controller/ladder.py:134:142"
    ```

- **Parameters**: 7 (plus the residual's weights, not counted)
- **Needs (new over its base)**: —
- **Reads when stated**: —
- **Base**: [`M2.wear`](#rung-m2-wear)
- **Fallback chain**: [`M6.residual`](#rung-m6-residual) → [`M2.wear`](#rung-m2-wear) → [`M2.ceiling_heat`](#rung-m2-ceiling_heat) → [`M1.delay_loop`](#rung-m1-delay_loop) → [`M0.ideal`](#rung-m0-ideal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **NGUYEN_TUONG_2010**: Nguyen-Tuong, Peters (2010). Using model knowledge for learning inverse dynamics. IEEE International Conference on Robotics and Automation. [doi:10.1109/ROBOT.2010.5509858](https://doi.org/10.1109/ROBOT.2010.5509858). What the model uses: a physics model plus a learned residual

## M7.learned — Black-box network { #rung-m7-learned }

=== "Equation"

    ```text
    an MLP over 3 samples of current command, rotor speed, bus voltage and board
    temperature → q-current
    ```

=== "Source"

    ```python title="src/robot_models/actuators/servo/foc_controller/ladder.py" linenums="143"
    --8<-- "src/robot_models/actuators/servo/foc_controller/ladder.py:143:152"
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

`foc_controller` **has no outside**: a drive board sits inside an integrated_servo, whose driver is the one talked to ([PEP 0009](../../peps/0009-which-types-have-an-outside.md)). So it has parameters, models and a generic part only. The part types with an outside: [`camera`](camera.md), [`conveyor`](conveyor.md), [`depth_camera`](depth_camera.md), [`encoder`](encoder.md), [`gripper`](gripper.md), [`hyperspectral_camera`](hyperspectral_camera.md), [`integrated_servo`](integrated_servo.md), `light`.

# Generic

The generic part: a `foc_controller` with a default for every parameter, and a reasonable range for most, each with its basis (its parameters; the generic driver that runs a part is under [Outside](#outside)). Read from `robot_models.generic.defaults('foc_controller')` (source: [`generic/by_type/foc_controller.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/foc_controller.py)). Spec: [PEP 0006](../../peps/0006-generic-parts.md).

Bases:

- **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
- **typical**: a typical value or range a cited work reports
- **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

## Example

```python
from robot_models.generic import generic

part = generic("foc_controller", command_latency=0.002)
print(part)

print(part.command_latency)
print(part.source("command_latency"))

print(part.source("current_loop_bandwidth"))
```

Prints:

```text
GenericPart(foc_controller: 7 values, set by you: command_latency=0.002)
0.002
generic foc_controller: set by the caller
generic foc_controller: default (chosen: a common FOC current-loop bandwidth)
```

## Defaults and ranges

Values in the parameter's SI unit. A value outside its range raises `OutsideRange` unless `allow_outside=True`.

| parameter | SI unit | default | basis: why | range | range basis: why | reference |
| --- | --- | --- | --- | --- | --- | --- |
| [`command_latency`](#param-command_latency) | s | `0.001` | chosen: one 1 kHz control cycle | `[0.0, 0.1]` | physical: a delay is never negative | — |
| [`current_loop_bandwidth`](#param-current_loop_bandwidth) | Hz | `1000.0` | chosen: a common FOC current-loop bandwidth | `[10.0, 50000.0]` | chosen: a common FOC current-loop bandwidth | — |
| [`torque_scale`](#param-torque_scale) | — | `1.0` | chosen: the drive delivers what it is told | `[0.3, 1.5]` | chosen: a drive more than 50 % off its command is broken, not miscalibrated | — |
| [`voltage_available`](#param-voltage_available) | V | `13.9` | chosen: 24 V bus × 1/√3, space-vector modulation's phase limit | `[0.5, 1000.0]` | chosen: 24 V bus × 1/√3, space-vector modulation's phase limit | — |
| [`board_thermal_resistance`](#param-board_thermal_resistance) | K/W | `5.0` | chosen: a small board in still air | `[0.01, 200.0]` | chosen: a small board in still air | — |
| [`board_thermal_time_constant`](#param-board_thermal_time_constant) | s | `120.0` | chosen: two minutes to settle | `[1.0, 100000.0]` | chosen: two minutes to settle | — |
| [`board_thermal_growth`](#param-board_thermal_growth) | K/W/h | `0.0` | chosen: no wear unless you set it (K/W per hour) | `[0.0, —]` | physical: a wear rate here only grows the parameter | — |
