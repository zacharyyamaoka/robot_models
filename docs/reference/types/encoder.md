---
title: encoder
toc_all_h1: true
---

> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/ladder.py), its datasheet class, its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

**`encoder`**: An angle sensor on a shaft, such as a drive's rotor encoder.

**4 models** on 3 rungs · 5 parameters across its models · 6 aliases · 0 packed names · 0 deployment-only names · folder `sensors/encoder/`.

In code: `ladders()["encoder"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../../peps/0004-model-ladders-by-type.md).

# Parameters

`encoder` has no datasheet class yet, so its stock parameters are its ladder's vocabulary. The Source tab shows its definitions in [`src/robot_models/sensors/encoder/ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/ladder.py) as written.

=== "Table"

    Every parameter the ladder holds, by the model that first reads it, with every model that reads it, and the line that defines it. — as a unit: dimensionless (a ratio or a count).

    | name | SI unit | shape | meaning | read by models | source |
    | --- | --- | --- | --- | --- | --- |
    | <a id="param-counts_per_rev"></a>`counts_per_rev` | 1/rev | integer | Distinct readings per revolution of the shaft it reads: its quantisation. | [`M0.quantiser`](#rung-m0-quantiser), [`M1.noise_latency`](#rung-m1-noise_latency), [`M2.eccentricity`](#rung-m2-eccentricity), [`M2.wear`](#rung-m2-wear) | [L18](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/ladder.py#L18) |
    | <a id="param-noise_sigma"></a>`noise_sigma` | rad | scalar | Standard deviation of the reading's noise at standstill. | [`M1.noise_latency`](#rung-m1-noise_latency), [`M2.eccentricity`](#rung-m2-eccentricity), [`M2.wear`](#rung-m2-wear) | [L25](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/ladder.py#L25) |
    | <a id="param-latency"></a>`latency` | s | scalar | Delay from the shaft's angle to the reading that reports it. | [`M1.noise_latency`](#rung-m1-noise_latency), [`M2.eccentricity`](#rung-m2-eccentricity), [`M2.wear`](#rung-m2-wear) | [L31](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/ladder.py#L31) |
    | <a id="param-eccentricity_harmonics"></a>`eccentricity_harmonics` | rad | list | Angle error periodic in the shaft angle (an eccentric magnet or disc), a list of (harmonic, amplitude, phase). | [`M2.eccentricity`](#rung-m2-eccentricity), [`M2.wear`](#rung-m2-wear) | [L38](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/ladder.py#L38) |
    | <a id="param-eccentricity_growth"></a>`eccentricity_growth` | rad/√h | scalar | How fast the eccentricity grows with the square root of vibration hours (a loosening mount). | [`M2.wear`](#rung-m2-wear) | [L46](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/ladder.py#L46) |

=== "Source"

    ```python title="src/robot_models/sensors/encoder/ladder.py" linenums="18"
    --8<-- "src/robot_models/sensors/encoder/ladder.py:18:52"
    ```

## Aliases

Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

| alias | canonical | unit | note |
| --- | --- | --- | --- |
| `eccentricity_growth_mrad_per_sqrt_h` | [`eccentricity_growth`](#param-eccentricity_growth) | mrad/√h |   |
| `encoder_bits` | [`counts_per_rev`](#param-counts_per_rev) | 1/rev *(canonical)* | Bits: 2^bits counts per revolution. |
| `encoder_counts` | [`counts_per_rev`](#param-counts_per_rev) | 1/rev *(canonical)* |   |
| `encoder_counts_per_rev` | [`counts_per_rev`](#param-counts_per_rev) | 1/rev *(canonical)* |   |
| `encoder_lines` | [`counts_per_rev`](#param-counts_per_rev) | 1/rev *(canonical)* | Lines: a quadrature encoder counts 4 × lines per revolution. |
| `latency_s` | [`latency`](#param-latency) | s *(canonical)* |   |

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
  M0_quantiser["M0.quantiser<br/>An ideal quantiser"]
  M1_noise_latency["M1.noise_latency<br/>Noise and latency"]
  M2_eccentricity["M2.eccentricity<br/>Eccentricity harmonics"]
  M2_wear["M2.wear<br/>A mount that loosens<br/>over vibration hours"]
  M0_quantiser --> M1_noise_latency
  M1_noise_latency --> M2_eccentricity
  M2_eccentricity --> M2_wear
  classDef physics fill:#e8f1fb,stroke:#2f6aa3,color:#10243a
  classDef wear fill:#e8f1fb,stroke:#2f6aa3,color:#10243a,stroke-dasharray:6 3
  class M0_quantiser,M1_noise_latency,M2_eccentricity physics
  class M2_wear wear
```

Read it bottom up: each solid arrow runs from a model's base to the model that extends it, and a model needs everything below it on its own chain (its fallback). Models on the same rung (the same M number) are variants of each other. Blue box: a physics model; dashed blue box: a wear variant (a parameter that grows with use).

| rung | model | parameters | adds | runs code |
| --- | --- | ---: | --- | --- |
| M0 | [`M0.quantiser`](#rung-m0-quantiser) An ideal quantiser | 1 | `counts_per_rev` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/models.py) |
| M1 | [`M1.noise_latency`](#rung-m1-noise_latency) Noise and latency | 3 | `noise_sigma`, `latency` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/models.py) |
| M2 | [`M2.eccentricity`](#rung-m2-eccentricity) Eccentricity harmonics | 4 | `eccentricity_harmonics` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/models.py) |
| M2 | [`M2.wear`](#rung-m2-wear) A mount that loosens over vibration hours | 5 | `eccentricity_growth` | no |

**About this ladder**, from the docstring of its [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/ladder.py):

The reading is the shaft's angle, quantised to counts_per_rev (M0), with noise and a delay (M1), plus an angle error
that repeats with the shaft angle (M2.eccentricity), which grows over vibration hours as the mount loosens (M2.wear).

Spec: PEP 0004 §5.6 and §6.5.

## M0.quantiser — An ideal quantiser { #rung-m0-quantiser }

=== "Equation"

    ```text
    q_reported = round(q/lsb)·lsb, lsb = 2π/counts_per_rev
    ```

=== "Source"

    ```python title="src/robot_models/sensors/encoder/ladder.py" linenums="58"
    --8<-- "src/robot_models/sensors/encoder/ladder.py:58:66"
    ```

- **Parameters**: 1
- **Needs (new over its base)**: `counts_per_rev`
- **Reads when stated**: —
- **Base**: none: the root of the ladder
- **Fallback chain**: [`M0.quantiser`](#rung-m0-quantiser)
- **Runs code**: **yes**: [`sensors/encoder/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/models.py), the forward model and its fit: `QuantiserParameters`, `resolution_rad`, `quantise`, `fit_counts_per_rev`, `fit_quantiser`
- **References**:
    - **WIDROW_2008**: Widrow, Kollár (2008). Quantization Noise. Cambridge University Press. [doi:10.1017/CBO9780511754661](https://doi.org/10.1017/CBO9780511754661) (book). What the model uses: an encoder as a quantiser

## M1.noise_latency — Noise and latency { #rung-m1-noise_latency }

=== "Equation"

    ```text
    q_reported(t) = round((q(t − latency) + n)/lsb)·lsb, n ~ N(0, noise_sigma²)
    ```

=== "Source"

    ```python title="src/robot_models/sensors/encoder/ladder.py" linenums="67"
    --8<-- "src/robot_models/sensors/encoder/ladder.py:67:75"
    ```

- **Parameters**: 3
- **Needs (new over its base)**: `noise_sigma`, `latency`
- **Reads when stated**: —
- **Base**: [`M0.quantiser`](#rung-m0-quantiser)
- **Fallback chain**: [`M1.noise_latency`](#rung-m1-noise_latency) → [`M0.quantiser`](#rung-m0-quantiser)
- **Runs code**: **yes**: [`sensors/encoder/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/models.py), the forward model and its fit: `NoiseLatencyParameters`, `read_noise_latency`, `fit_noise_latency`
- **References**:
    - **MERRY_2010**: Merry, van de Molengraft, Steinbuch (2010). Velocity and acceleration estimation for optical incremental encoders. Mechatronics. [doi:10.1016/j.mechatronics.2009.06.010](https://doi.org/10.1016/j.mechatronics.2009.06.010). What the model uses: encoder noise, quantisation and delay in velocity

## M2.eccentricity — Eccentricity harmonics { #rung-m2-eccentricity }

Variants on rung M2: [`M2.wear`](#rung-m2-wear).

=== "Equation"

    ```text
    q_reported = round((q + e(q) + n)/lsb)·lsb, delayed; e(q) the eccentricity
    harmonics
    ```

=== "Source"

    ```python title="src/robot_models/sensors/encoder/ladder.py" linenums="76"
    --8<-- "src/robot_models/sensors/encoder/ladder.py:76:84"
    ```

- **Parameters**: 4
- **Needs (new over its base)**: `eccentricity_harmonics`
- **Reads when stated**: —
- **Base**: [`M1.noise_latency`](#rung-m1-noise_latency)
- **Fallback chain**: [`M2.eccentricity`](#rung-m2-eccentricity) → [`M1.noise_latency`](#rung-m1-noise_latency) → [`M0.quantiser`](#rung-m0-quantiser)
- **Runs code**: **yes**: [`sensors/encoder/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/models.py), the forward model and its fit: `EccentricityParameters`, `eccentricity_error`, `read_eccentricity`, `fit_eccentricity`
- **References**:
    - **ZHAO_2024**: Zhao, Wan, Liang (2024). Automatic compensation system for eccentricity error of absolute optical encoder. Review of Scientific Instruments. [doi:10.1063/5.0211297](https://doi.org/10.1063/5.0211297). What the model uses: eccentricity as once-per-turn harmonics

## M2.wear — A mount that loosens over vibration hours { #rung-m2-wear }

Variants on rung M2: [`M2.eccentricity`](#rung-m2-eccentricity).

=== "Equation"

    ```text
    amplitude_k(h) = amplitude_k + eccentricity_growth·√h for each eccentricity
    harmonic (its harmonic and phase stay)
    ```

=== "Source"

    ```python title="src/robot_models/sensors/encoder/ladder.py" linenums="85"
    --8<-- "src/robot_models/sensors/encoder/ladder.py:85:106"
    ```

- **Parameters**: 5
- **Needs (new over its base)**: `eccentricity_growth`
- **Reads when stated**: —
- **Base**: [`M2.eccentricity`](#rung-m2-eccentricity)
- **Fallback chain**: [`M2.wear`](#rung-m2-wear) → [`M2.eccentricity`](#rung-m2-eccentricity) → [`M1.noise_latency`](#rung-m1-noise_latency) → [`M0.quantiser`](#rung-m0-quantiser)
- **Wears**: `eccentricity_harmonics` grows with vibration hours (h), sqrt law `p(u) = p0 + k·√u`, at rate `eccentricity_growth`
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **JUNKER_1969**: Junker (1969). New criteria for self-loosening of fasteners under vibration. SAE Technical Paper. [doi:10.4271/690055](https://doi.org/10.4271/690055). What the model uses: a mount loosening under transverse vibration
    - **WHITMORE_1995**: Whitmore (1995). Estimating degradation by a Wiener diffusion process subject to measurement error. Lifetime Data Analysis. [doi:10.1007/BF00985762](https://doi.org/10.1007/BF00985762). What the model uses: diffusive drift: its expected size grows as the square root of time

# Outside

What a driver of this type (`encoder`) offers the rest of the robot: the contract `encoder`, `robot_models.interfaces.Encoder` (defined in [`src/robot_models/interfaces/encoder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/encoder.py)), read from the code's `Contract` record. Input ports on the left, output ports on the right, each labelled with the robot_msgs type it carries. Spec: [PEP 0005](../../peps/0005-part-outsides.md).

```mermaid
flowchart LR
  part["encoder<br/>driver contract: encoder"]
  configure_in(["configure(changes)"]) -->|"EncoderSettings"| part
  run_in(["run(name)"]) -->|"check_comms · reset"| part
  part -->|"JointState"| read_out(["read()"])
  part -->|"EncoderSettings"| settings_out(["settings()"])
  part -->|"str: lifecycle mode"| status_out(["status()"])
  part -->|"DiagnosticRecord"| diagnostics_out(["diagnostics()"])
  part -->|"UtilityResult"| run_out(["run(name) result"])
  classDef part fill:#e8f1fb,stroke:#2f6aa3,stroke-width:2px,color:#10243a
  classDef port_in fill:#fdf0dc,stroke:#b06a00,color:#3a2400
  classDef port_out fill:#e6f4ea,stroke:#2e7d32,color:#0d2e12
  class part part
  class configure_in,run_in port_in
  class read_out,settings_out,status_out,diagnostics_out,run_out port_out
```

Calls: `read`, `status`, `diagnostics`, `settings`, `configure`, `utilities`, `run`, `close`.

**Drivers.** No stock generic driver for `encoder` yet ([PEP 0012](../../peps/0012-every-part-type-has-one-stock-generic-driver.md)): [`IdealEncoder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/ideal.py) answers it by stepping its models directly; vendor drivers (`driver_<maker>` packages) answer the same contract.

## Command (in)

None: a sensor takes settings, never a command.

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

`configure(changes)` applies and `settings()` returns `EncoderSettings`, the type's config. A settings field of None means "not supported here" when read, "leave as is" when applied; `configure` returns what reads back.

### `EncoderSettings`

`robot_models.interfaces.encoder.EncoderSettings`.

- `zero_offset`: rad, subtracted from the shaft angle (the reading is angle - zero_offset). - `filter_bandwidth`: Hz, the low-pass on the velocity it reports.

| field | type | default |
| --- | --- | --- |
| `zero_offset` | <code>float &#124; None</code> | `None` |
| `filter_bandwidth` | <code>float &#124; None</code> | `None` |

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
| `check_comms` | Check communication | read the angle once and report how fast it answered | `query` |
| `reset` | Reset… | restart it: live settings return to the stored ones | `interrupts` |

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

The generic part: a `encoder` with a default for every parameter, and a reasonable range for most, each with its basis (its parameters; the generic driver that runs a part is under [Outside](#outside)). Read from `robot_models.generic.defaults('encoder')` (source: [`generic/by_type/encoder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/encoder.py)). Spec: [PEP 0006](../../peps/0006-generic-parts.md).

Bases:

- **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
- **typical**: a typical value or range a cited work reports
- **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

## Example

```python
from robot_models.generic import generic

part = generic("encoder", counts_per_rev=32800)
print(part)

print(part.counts_per_rev)
print(part.source("counts_per_rev"))

print(part.source("noise_sigma"))
```

Prints:

```text
GenericPart(encoder: 5 values, set by you: counts_per_rev=32800)
32800
generic encoder: set by the caller
generic encoder: default (chosen: about one count of 14 bits)
```

## Defaults and ranges

Values in the parameter's SI unit. A value outside its range raises `OutsideRange` unless `allow_outside=True`.

| parameter | SI unit | default | basis: why | range | range basis: why | reference |
| --- | --- | --- | --- | --- | --- | --- |
| [`counts_per_rev`](#param-counts_per_rev) | 1/rev | `16384` | chosen: 14 bits, a common magnetic encoder | `[2, 4294967296]` | chosen: 14 bits, a common magnetic encoder | — |
| [`noise_sigma`](#param-noise_sigma) | rad | `0.0002` | chosen: about one count of 14 bits | `[0.0, 0.1]` | physical: a standard deviation is never negative | — |
| [`latency`](#param-latency) | s | `0.0001` | chosen: a tenth of a millisecond | `[0.0, 0.1]` | physical: a delay is never negative | — |
| [`eccentricity_harmonics`](#param-eccentricity_harmonics) | rad | `()` | chosen: a perfectly centred magnet; add (harmonic, amplitude, phase) | — | — | — |
| [`eccentricity_growth`](#param-eccentricity_growth) | rad/√h | `0.0` | chosen: no wear unless you set it (rad per √h) | `[0.0, —]` | physical: a wear rate here only grows the parameter | — |
