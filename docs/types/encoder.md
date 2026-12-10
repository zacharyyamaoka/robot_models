> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/ladder.py), its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

# encoder

An angle sensor on a shaft, such as a drive's rotor encoder.

**4 rungs** · 5 parameters · 6 aliases · 0 packed names · 0 deployment-only names · folder `sensors/encoder/`.

In code: `ladders()["encoder"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../peps/0004-model-ladders-by-type.md).

Three views of one type. **Outside**: the contract a driver of it implements. **Inside**: its model ladder, from the ideal model up. **Generic**: a parametric part with a default and a range for every parameter.

=== "Outside"

    The contract every `encoder` driver implements: `encoder`, `robot_models.interfaces.Encoder` (defined in [`src/robot_models/interfaces/encoder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/encoder.py)). Read from the code's `Contract` record. Spec: [PEP 0005](../peps/0005-part-outsides.md).

    ### Calls

    `read`, `status`, `diagnostics`, `settings`, `configure`, `utilities`, `run`, `close`.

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

    #### Command

    None: a sensor takes settings, never a command.

    #### Settings `robot_models.interfaces.encoder.EncoderSettings`

    - `zero_offset`: rad, subtracted from the shaft angle (the reading is angle - zero_offset). - `filter_bandwidth`: Hz, the low-pass on the velocity it reports.

    | field | type | default |
    | --- | --- | --- |
    | `zero_offset` | <code>float &#124; None</code> | `None` |
    | `filter_bandwidth` | <code>float &#124; None</code> | `None` |

    ### Utilities

    One-shot operations the part's own driver performs, by `run(name)`.

    | name | title | what it does | side effect |
    | --- | --- | --- | --- |
    | `check_comms` | Check communication | read the angle once and report how fast it answered | `query` |
    | `reset` | Reset… | restart it: live settings return to the stored ones | `interrupts` |

    ### Page

    This contract describes no page yet.


=== "Inside"

    ### About

    From the docstring of [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/ladder.py):

    The reading is the shaft's angle, quantised to counts_per_rev (M0), with noise and a delay (M1), plus an angle error
    that repeats with the shaft angle (M2.eccentricity), which grows over vibration hours as the mount loosens (M2.wear).

    Spec: PEP 0004 §5.6 and §6.5.

    ### The ladder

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

    Read it bottom up: each solid arrow runs from a rung's base to the rung that extends it, and a rung needs everything below it on its own chain (its fallback). Blue box: a physics rung; dashed blue box: a wear rung (a parameter that grows with use).

    ### Rungs

    Bottom up. *Needs* is what the rung's model cannot run without, new over its base; *reads when stated* is what it uses when a source states it. A rung needs everything its base needs.

    *Runs code*: whether robot_models has code that runs this rung's equation today, and where. "no" means the rung is a model as data (its names, equation and references) that a twin or a fit implements elsewhere.

    | rung | title | base | needs (adds) | reads when stated (optional) | code | equation | references | runs code |
    | --- | --- | --- | --- | --- | --- | --- | --- | --- |
    | <a id="rung-m0-quantiser"></a>`M0.quantiser` | An ideal quantiser | — | `counts_per_rev` | — | — | `q_reported = round(q/lsb)·lsb, lsb = 2π/counts_per_rev` | [WIDROW_2008](#ref-widrow_2008) | **yes**: [`sensors/encoder/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/models.py), the forward model and its fit: `QuantiserParameters`, `resolution_rad`, `quantise`, `fit_counts_per_rev`, `fit_quantiser` |
    | <a id="rung-m1-noise_latency"></a>`M1.noise_latency` | Noise and latency | [`M0.quantiser`](#rung-m0-quantiser) | `noise_sigma`, `latency` | — | — | `q_reported(t) = round((q(t − latency) + n)/lsb)·lsb, n ~ N(0, noise_sigma²)` | [MERRY_2010](#ref-merry_2010) | **yes**: [`sensors/encoder/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/models.py), the forward model and its fit: `NoiseLatencyParameters`, `read_noise_latency`, `fit_noise_latency` |
    | <a id="rung-m2-eccentricity"></a>`M2.eccentricity` | Eccentricity harmonics | [`M1.noise_latency`](#rung-m1-noise_latency) | `eccentricity_harmonics` | — | — | `q_reported = round((q + e(q) + n)/lsb)·lsb, delayed; e(q) the eccentricity harmonics` | [ZHAO_2024](#ref-zhao_2024) | **yes**: [`sensors/encoder/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/encoder/models.py), the forward model and its fit: `EccentricityParameters`, `eccentricity_error`, `read_eccentricity`, `fit_eccentricity` |
    | <a id="rung-m2-wear"></a>`M2.wear` | A mount that loosens over vibration hours<br>wears `eccentricity_harmonics`: see [Wear](#wear) | [`M2.eccentricity`](#rung-m2-eccentricity) | `eccentricity_growth` | — | — | `amplitude_k(h) = amplitude_k + eccentricity_growth·√h for each eccentricity harmonic (its harmonic and phase stay)` | [JUNKER_1969](#ref-junker_1969), [WHITMORE_1995](#ref-whitmore_1995) | no |

    ### Wear

    Which parameter grows with use, with what, by which law, at which rate.

    | rung | parameter that wears | grows with | law | rate |
    | --- | --- | --- | --- | --- |
    | [`M2.wear`](#rung-m2-wear) | [`eccentricity_harmonics`](#param-eccentricity_harmonics) | vibration hours (h) | sqrt: `p(u) = p0 + k·√u` | [`eccentricity_growth`](#param-eccentricity_growth) |

    ### Vocabulary

    Every parameter the ladder holds, by the rung that first reads it. — as a unit: dimensionless (a ratio or a count).

    | parameter | SI unit | shape | definition | first read on |
    | --- | --- | --- | --- | --- |
    | <a id="param-counts_per_rev"></a>`counts_per_rev` | 1/rev | integer | Distinct readings per revolution of the shaft it reads: its quantisation. | [`M0.quantiser`](#rung-m0-quantiser) |
    | <a id="param-noise_sigma"></a>`noise_sigma` | rad | scalar | Standard deviation of the reading's noise at standstill. | [`M1.noise_latency`](#rung-m1-noise_latency) |
    | <a id="param-latency"></a>`latency` | s | scalar | Delay from the shaft's angle to the reading that reports it. | [`M1.noise_latency`](#rung-m1-noise_latency) |
    | <a id="param-eccentricity_harmonics"></a>`eccentricity_harmonics` | rad | list | Angle error periodic in the shaft angle (an eccentric magnet or disc), a list of (harmonic, amplitude, phase). | [`M2.eccentricity`](#rung-m2-eccentricity) |
    | <a id="param-eccentricity_growth"></a>`eccentricity_growth` | rad/√h | scalar | How fast the eccentricity grows with the square root of vibration hours (a loosening mount). | [`M2.wear`](#rung-m2-wear) |

    ### Aliases

    Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

    | alias | canonical | unit | note |
    | --- | --- | --- | --- |
    | `eccentricity_growth_mrad_per_sqrt_h` | [`eccentricity_growth`](#param-eccentricity_growth) | mrad/√h |   |
    | `encoder_bits` | [`counts_per_rev`](#param-counts_per_rev) | 1/rev *(canonical)* | Bits: 2^bits counts per revolution. |
    | `encoder_counts` | [`counts_per_rev`](#param-counts_per_rev) | 1/rev *(canonical)* |   |
    | `encoder_counts_per_rev` | [`counts_per_rev`](#param-counts_per_rev) | 1/rev *(canonical)* |   |
    | `encoder_lines` | [`counts_per_rev`](#param-counts_per_rev) | 1/rev *(canonical)* | Lines: a quadrature encoder counts 4 × lines per revolution. |
    | `latency_s` | [`latency`](#param-latency) | s *(canonical)* |   |

    ### Packed names

    Names for one array that carries several of these parameters; never read as one parameter.

    None.

    ### Deployment-only names

    Names some model reads that are not the type's own: a deployment sets them, or the mount gives them.

    None.

    ### References

    The works the rungs cite, by their names in [`robot_models.references`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/references.py).

    - <a id="ref-junker_1969"></a>**JUNKER_1969**: Junker (1969). New criteria for self-loosening of fasteners under vibration. SAE Technical Paper. [doi:10.4271/690055](https://doi.org/10.4271/690055). What the rung uses: a mount loosening under transverse vibration. Cited by [`M2.wear`](#rung-m2-wear).
    - <a id="ref-merry_2010"></a>**MERRY_2010**: Merry, van de Molengraft, Steinbuch (2010). Velocity and acceleration estimation for optical incremental encoders. Mechatronics. [doi:10.1016/j.mechatronics.2009.06.010](https://doi.org/10.1016/j.mechatronics.2009.06.010). What the rung uses: encoder noise, quantisation and delay in velocity. Cited by [`M1.noise_latency`](#rung-m1-noise_latency).
    - <a id="ref-whitmore_1995"></a>**WHITMORE_1995**: Whitmore (1995). Estimating degradation by a Wiener diffusion process subject to measurement error. Lifetime Data Analysis. [doi:10.1007/BF00985762](https://doi.org/10.1007/BF00985762). What the rung uses: diffusive drift: its expected size grows as the square root of time. Cited by [`M2.wear`](#rung-m2-wear).
    - <a id="ref-widrow_2008"></a>**WIDROW_2008**: Widrow, Kollár (2008). Quantization Noise. Cambridge University Press. [doi:10.1017/CBO9780511754661](https://doi.org/10.1017/CBO9780511754661) (book). What the rung uses: an encoder as a quantiser. Cited by [`M0.quantiser`](#rung-m0-quantiser).
    - <a id="ref-zhao_2024"></a>**ZHAO_2024**: Zhao, Wan, Liang (2024). Automatic compensation system for eccentricity error of absolute optical encoder. Review of Scientific Instruments. [doi:10.1063/5.0211297](https://doi.org/10.1063/5.0211297). What the rung uses: eccentricity as once-per-turn harmonics. Cited by [`M2.eccentricity`](#rung-m2-eccentricity).

=== "Generic"

    The generic part: a `encoder` with a default for every parameter, and a reasonable range for most, each with its basis. Read from `robot_models.generic.defaults('encoder')` (source: [`generic/by_type/encoder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/encoder.py)). Spec: [PEP 0006](../peps/0006-generic-parts.md).

    Bases:

    - **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
    - **typical**: a typical value or range a cited work reports
    - **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

    ### Example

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

    ### Defaults and ranges

    Values in the parameter's SI unit. A value outside its range raises `OutsideRange` unless `allow_outside=True`.

    | parameter | SI unit | default | basis: why | range | range basis: why | reference |
    | --- | --- | --- | --- | --- | --- | --- |
    | [`counts_per_rev`](#param-counts_per_rev) | 1/rev | `16384` | chosen: 14 bits, a common magnetic encoder | `[2, 4294967296]` | chosen: 14 bits, a common magnetic encoder | — |
    | [`noise_sigma`](#param-noise_sigma) | rad | `0.0002` | chosen: about one count of 14 bits | `[0.0, 0.1]` | physical: a standard deviation is never negative | — |
    | [`latency`](#param-latency) | s | `0.0001` | chosen: a tenth of a millisecond | `[0.0, 0.1]` | physical: a delay is never negative | — |
    | [`eccentricity_harmonics`](#param-eccentricity_harmonics) | rad | `()` | chosen: a perfectly centred magnet; add (harmonic, amplitude, phase) | — | — | — |
    | [`eccentricity_growth`](#param-eccentricity_growth) | rad/√h | `0.0` | chosen: no wear unless you set it (rad per √h) | `[0.0, —]` | physical: a wear rate here only grows the parameter | — |
