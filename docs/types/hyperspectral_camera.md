> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/ladder.py), its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

# hyperspectral_camera

A line-scan spectral camera over a belt.

**5 rungs** · 7 parameters · 1 aliases · 1 packed names · 0 deployment-only names · folder `sensors/hyperspectral_camera/`.

In code: `ladders()["hyperspectral_camera"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../peps/0004-model-ladders-by-type.md).
Projects the notes below name, and what they are: [sim2real](../index.md#name-sim2real).

Three views of one type. **Outside**: the contract a driver of it implements. **Inside**: its model ladder, from the ideal model up. **Generic**: a parametric part with a default and a range for every parameter.

=== "Outside"

    The contract every `hyperspectral_camera` driver implements: `camera/hyperspectral`, `robot_models.interfaces.Camera` (defined in [`src/robot_models/interfaces/camera.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/camera.py)). Read from the code's `Contract` record. Spec: [PEP 0005](../peps/0005-part-outsides.md).

    ### Calls

    `read`, `status`, `diagnostics`, `settings`, `configure`, `utilities`, `run`, `close`, `camera_info`.

    ### Messages

    `read()` returns the **state**, `command()` takes the **command**, `settings()` / `configure()` the **settings**. A settings field of None means "not supported here" when read, "leave as is" when applied.

    #### State, `read()` returns `robot_models.interfaces.camera.SpectralFrame`

    A spectral cube: `data` is (lines, pixels, bands), `wavelengths` the band centres in m (SI), increasing.

    | field | type | default |
    | --- | --- | --- |
    | `data` | `np.ndarray` | required |
    | `wavelengths` | `np.ndarray` | required |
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

    #### Settings `robot_msgs.sensor.camera_settings.CameraSettings`

    Settings in effect for the frames stamped from `header.stamp` on, `header.frame_id` the camera. Every field is `None` when not set or not known.

    | field | type | default |
    | --- | --- | --- |
    | `exposure_time` | <code>float &#124; None</code> | `None` |
    | `gain` | <code>float &#124; None</code> | `None` |
    | `white_balance` | <code>float &#124; None</code> | `None` |
    | `gamma` | <code>float &#124; None</code> | `None` |
    | `auto_exposure` | <code>bool &#124; None</code> | `None` |
    | `auto_white_balance` | <code>bool &#124; None</code> | `None` |
    | `focus` | <code>float &#124; None</code> | `None` |
    | `frame_rate` | <code>float &#124; None</code> | `None` |
    | `header` | `Header` | `Header()` |

    ### Utilities

    One-shot operations the part's own driver performs, by `run(name)`.

    | name | title | what it does | side effect |
    | --- | --- | --- | --- |
    | `check_comms` | Check communication | take one frame and report its size and how fast it came | `query` |
    | `reset` | Reset… | restart the camera: the stream drops and comes back at the stored settings | `interrupts` |
    | `identify` | Identify (snapshot) | take one frame and report what it shows | `interrupts` |

    ### Page

    What a viewer shows for every part of this type, as data (`Contract.page`, [PEP 0007](../peps/0007-page-described-as-data.md)). Page 'Camera', 3 sections.

    #### Stream

    | panel | title | reads | side effect | shows |
    | --- | --- | --- | --- | --- |
    | `Stream` | Cube | state | `query` | field: `''`; show: `'spectral'` |
    | `Values` | Bands | state | `query` | fields: `wavelengths` (m) |

    #### Frame

    | panel | title | reads | side effect | shows |
    | --- | --- | --- | --- | --- |
    | `Values` | Frame | state | `query` | fields: `header.stamp` (s), `header.frame_id` |

    #### Settings

    | panel | title | reads | side effect | shows |
    | --- | --- | --- | --- | --- |
    | `SettingsForm` | Settings | settings | `changes` | fields: every field of the settings type |


=== "Inside"

    ### About

    From the docstring of [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/ladder.py):

    Each frame is one line of the belt, split into spectral bands; the belt's motion sweeps the lines into a cube. The
    ladder starts at the bands and the references that turn counts into reflectance, then adds the optics' distortion, the
    sweep geometry, and the white reference's drift over deployment hours.

    Spec: PEP 0004 §5.9 and §6.8.

    ### The ladder

    ```mermaid
    flowchart BT
      M0_bands["M0.bands<br/>Ideal spectral bands"]
      M1_band_widths["M1.band_widths<br/>Band widths"]
      M2_smile_keystone["M2.smile_keystone<br/>Smile and keystone"]
      M3_pushbroom["M3.pushbroom<br/>Pushbroom line geometry"]
      M3_wear["M3.wear<br/>A white reference that<br/>drifts with hours"]
      M0_bands --> M1_band_widths
      M1_band_widths --> M2_smile_keystone
      M2_smile_keystone --> M3_pushbroom
      M3_pushbroom --> M3_wear
      classDef physics fill:#e8f1fb,stroke:#2f6aa3,color:#10243a
      classDef wear fill:#e8f1fb,stroke:#2f6aa3,color:#10243a,stroke-dasharray:6 3
      class M0_bands,M1_band_widths,M2_smile_keystone,M3_pushbroom physics
      class M3_wear wear
    ```

    Read it bottom up: each solid arrow runs from a rung's base to the rung that extends it, and a rung needs everything below it on its own chain (its fallback). Blue box: a physics rung; dashed blue box: a wear rung (a parameter that grows with use).

    ### Rungs

    Bottom up. *Needs* is what the rung's model cannot run without, new over its base; *reads when stated* is what it uses when a source states it. A rung needs everything its base needs.

    *Runs code*: whether robot_models has code that runs this rung's equation today, and where. "no" means the rung is a model as data (its names, equation and references) that a twin or a fit implements elsewhere.

    | rung | title | base | needs (adds) | reads when stated (optional) | code | equation | references | runs code |
    | --- | --- | --- | --- | --- | --- | --- | --- | --- |
    | <a id="rung-m0-bands"></a>`M0.bands` | Ideal spectral bands | — | `band_centres`, `dark_reference`, `white_reference` | — | — | `R(λ) = (DN − dark_reference)/(white_reference − dark_reference), at each band's band_centres` | [BURGER_2011](#ref-burger_2011) | **yes**: [`sensors/hyperspectral_camera/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/models.py), the forward model and its fit: `Bands`, `BandWidths`, `reflectance`, `observe_bands`, `fit_bands` |
    | <a id="rung-m1-band_widths"></a>`M1.band_widths` | Band widths | [`M0.bands`](#rung-m0-bands) | `band_fwhm` | — | — | `each band a Gaussian of its band_fwhm about its band_centres` | [BURGER_2011](#ref-burger_2011), [KRUSE_1993](#ref-kruse_1993) | **yes**: [`sensors/hyperspectral_camera/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/models.py), the forward model and its fit: `BandWidths`, `SmileKeystone`, `band_response`, `observe_band_widths`, `fit_band_widths`, `fit_smile_keystone` |
    | <a id="rung-m2-smile_keystone"></a>`M2.smile_keystone` | Smile and keystone | [`M1.band_widths`](#rung-m1-band_widths) | `smile_keystone_map` | — | — | `the cube resampled through smile_keystone_map, then R(λ) per band` | [MOUROULIS_2000](#ref-mouroulis_2000) | **yes**: [`sensors/hyperspectral_camera/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/models.py), the forward model and its fit: `SmileKeystone`, `observe_smile_keystone`, `fit_smile_keystone` |
    | <a id="rung-m3-pushbroom"></a>`M3.pushbroom` | Pushbroom line geometry | [`M2.smile_keystone`](#rung-m2-smile_keystone) | `line_geometry` | — | — | `a line camera swept by the belt: line k sees the belt at k·(belt distance per line)` | [GUPTA_1997](#ref-gupta_1997) | no |
    | <a id="rung-m3-wear"></a>`M3.wear` | A white reference that drifts with hours<br>wears `white_reference`: see [Wear](#wear) | [`M3.pushbroom`](#rung-m3-pushbroom) | `reference_drift` | — | — | `white_reference(h) = white_reference + reference_drift·h; dark_reference stays` | [LU_MEEKER_1993](#ref-lu_meeker_1993) | no |

    ### Wear

    Which parameter grows with use, with what, by which law, at which rate.

    | rung | parameter that wears | grows with | law | rate |
    | --- | --- | --- | --- | --- |
    | [`M3.wear`](#rung-m3-wear) | [`white_reference`](#param-white_reference) | deployment hours (h) | linear: `p(u) = p0 + k·u` | [`reference_drift`](#param-reference_drift) |

    ### Vocabulary

    Every parameter the ladder holds, by the rung that first reads it. — as a unit: dimensionless (a ratio or a count).

    | parameter | SI unit | shape | definition | first read on |
    | --- | --- | --- | --- | --- |
    | <a id="param-band_centres"></a>`band_centres` | m | list | Centre wavelength of each spectral band. | [`M0.bands`](#rung-m0-bands) |
    | <a id="param-dark_reference"></a>`dark_reference` | DN | map | The dark reference frame (shutter closed): each pixel's and band's counts at zero light. | [`M0.bands`](#rung-m0-bands) |
    | <a id="param-white_reference"></a>`white_reference` | DN | map | The white reference frame: each pixel's and band's counts over a white tile of known reflectance. | [`M0.bands`](#rung-m0-bands) |
    | <a id="param-band_fwhm"></a>`band_fwhm` | m | list | Full width at half maximum of each band's spectral response. | [`M1.band_widths`](#rung-m1-band_widths) |
    | <a id="param-smile_keystone_map"></a>`smile_keystone_map` | px | map | The spectral (smile) and spatial (keystone) distortion map the cube is resampled with. | [`M2.smile_keystone`](#rung-m2-smile_keystone) |
    | <a id="param-line_geometry"></a>`line_geometry` | m, rad | pair | The scan line's pose, and the belt distance per line. | [`M3.pushbroom`](#rung-m3-pushbroom) |
    | <a id="param-reference_drift"></a>`reference_drift` | DN/h | scalar | How fast the white reference's DN drifts per deployment hour (lamp ageing). The dark reference drifts the other way (dark current) and is not modelled by this rate. | [`M3.wear`](#rung-m3-wear) |

    ### Aliases

    Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

    | alias | canonical | unit | note |
    | --- | --- | --- | --- |
    | `reference_drift_per_h` | [`reference_drift`](#param-reference_drift) | DN/h *(canonical)* |   |

    ### Packed names

    Names for one array that carries several of these parameters; never read as one parameter.

    | packed name | carries | order | note |
    | --- | --- | --- | --- |
    | `dark_white_refs` | [`dark_reference`](#param-dark_reference), [`white_reference`](#param-white_reference) | its full entry order | sim2real's camera_hsi card: (dark, white) as its name reads, both in DN. |

    ### Deployment-only names

    Names some model reads that are not the type's own: a deployment sets them, or the mount gives them.

    None.

    ### References

    The works the rungs cite, by their names in [`robot_models.references`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/references.py).

    - <a id="ref-burger_2011"></a>**BURGER_2011**: Burger, Gowen (2011). Data handling in hyperspectral image analysis. Chemometrics and Intelligent Laboratory Systems. [doi:10.1016/j.chemolab.2011.04.001](https://doi.org/10.1016/j.chemolab.2011.04.001). What the rung uses: dark and white reference reflectance calibration. Cited by [`M0.bands`](#rung-m0-bands), [`M1.band_widths`](#rung-m1-band_widths).
    - <a id="ref-gupta_1997"></a>**GUPTA_1997**: Gupta, Hartley (1997). Linear pushbroom cameras. IEEE Transactions on Pattern Analysis and Machine Intelligence. [doi:10.1109/34.615446](https://doi.org/10.1109/34.615446). What the rung uses: the line-scan (pushbroom) camera's geometry. Cited by [`M3.pushbroom`](#rung-m3-pushbroom).
    - <a id="ref-kruse_1993"></a>**KRUSE_1993**: Kruse, Lefkoff, Boardman, Heidebrecht, Shapiro, Barloon, Goetz (1993). The spectral image processing system (SIPS)—interactive visualization and analysis of imaging spectrometer data. Remote Sensing of Environment. [doi:10.1016/0034-4257(93)90013-N](https://doi.org/10.1016/0034-4257%2893%2990013-N). What the rung uses: the spectral angle. Cited by [`M1.band_widths`](#rung-m1-band_widths).
    - <a id="ref-lu_meeker_1993"></a>**LU_MEEKER_1993**: Lu, Meeker (1993). Using degradation measures to estimate a time-to-failure distribution. Technometrics. [doi:10.1080/00401706.1993.10485038](https://doi.org/10.1080/00401706.1993.10485038). What the rung uses: a degradation path in usage, linear the simplest, crossing a failure threshold. Cited by [`M3.wear`](#rung-m3-wear).
    - <a id="ref-mouroulis_2000"></a>**MOUROULIS_2000**: Mouroulis, Green, Chrien (2000). Design of pushbroom imaging spectrometers for optimum recovery of spectroscopic and spatial information. Applied Optics. [doi:10.1364/AO.39.002210](https://doi.org/10.1364/AO.39.002210). What the rung uses: smile and keystone. Cited by [`M2.smile_keystone`](#rung-m2-smile_keystone).

=== "Generic"

    The generic part: a `hyperspectral_camera` with a default for every parameter, and a reasonable range for most, each with its basis. Read from `robot_models.generic.defaults('hyperspectral_camera')` (source: [`generic/by_type/hyperspectral_camera.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/hyperspectral_camera.py)). Spec: [PEP 0006](../peps/0006-generic-parts.md).

    Bases:

    - **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
    - **typical**: a typical value or range a cited work reports
    - **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

    ### Example

    ```python
    from robot_models.generic import generic

    part = generic("hyperspectral_camera")
    print(part)

    print(part.source("band_centres"))
    ```

    Prints:

    ```text
    GenericPart(hyperspectral_camera: 7 values, all defaults)
    generic hyperspectral_camera: default (chosen: seven bands across the visible and near infrared)
    ```

    ### Defaults and ranges

    Values in the parameter's SI unit. A value outside its range raises `OutsideRange` unless `allow_outside=True`.

    | parameter | SI unit | default | basis: why | range | range basis: why | reference |
    | --- | --- | --- | --- | --- | --- | --- |
    | [`band_centres`](#param-band_centres) | m | `(4e-07, 5e-07, 6e-07, 7e-07, 8e-07, 9e-07, 1e-06)` | chosen: seven bands across the visible and near infrared | `[2e-07, 3e-06]` | chosen: seven bands across the visible and near infrared | — |
    | [`dark_reference`](#param-dark_reference) | DN | `{'every pixel and band': 0.0}` | chosen: no dark counts | `[0.0, —]` | physical: counts are never negative | — |
    | [`white_reference`](#param-white_reference) | DN | `{'every pixel and band': 4000.0}` | chosen: a 12-bit sensor near full scale | `[0.0, —]` | physical: counts are never negative | — |
    | [`band_fwhm`](#param-band_fwhm) | m | `(1e-08, 1e-08, 1e-08, 1e-08, 1e-08, 1e-08, 1e-08)` | chosen: 10 nm wide bands | `[1e-10, 5e-07]` | chosen: 10 nm wide bands | — |
    | [`smile_keystone_map`](#param-smile_keystone_map) | px | `{'every pixel and band': 0.0}` | chosen: no smile, no keystone | — | — | — |
    | [`line_geometry`](#param-line_geometry) | m, rad | `(((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)), 0.001)` | chosen: the scan line at its frame; 1 mm of belt per line | — | — | — |
    | [`reference_drift`](#param-reference_drift) | DN/h | `0.0` | chosen: no wear unless you set it (DN per hour) | `[0.0, —]` | physical: a wear rate here only grows the parameter | — |
