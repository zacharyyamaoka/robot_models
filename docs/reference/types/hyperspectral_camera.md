---
title: hyperspectral_camera
toc_all_h1: true
---

> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/ladder.py), its datasheet class, its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

**`hyperspectral_camera`**: A line-scan spectral camera over a belt.

**5 models** on 4 rungs · 7 parameters across its models · 1 aliases · 1 packed names · 0 deployment-only names · folder `sensors/hyperspectral_camera/`.

In code: `ladders()["hyperspectral_camera"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../../peps/0004-model-ladders-by-type.md).
Projects the notes below name, and what they are: [sim2real](../index.md#name-sim2real).

# Parameters

`hyperspectral_camera` has no datasheet class yet, so its stock parameters are its ladder's vocabulary. The Source tab shows its definitions in [`src/robot_models/sensors/hyperspectral_camera/ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/ladder.py) as written.

=== "Table"

    Every parameter the ladder holds, by the model that first reads it, with every model that reads it, and the line that defines it. — as a unit: dimensionless (a ratio or a count).

    | name | SI unit | shape | meaning | read by models | source |
    | --- | --- | --- | --- | --- | --- |
    | <a id="param-band_centres"></a>`band_centres` | m | list | Centre wavelength of each spectral band. | [`M0.bands`](#rung-m0-bands), [`M1.band_widths`](#rung-m1-band_widths), [`M2.smile_keystone`](#rung-m2-smile_keystone), [`M3.pushbroom`](#rung-m3-pushbroom), [`M3.wear`](#rung-m3-wear) | [L19](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/ladder.py#L19) |
    | <a id="param-dark_reference"></a>`dark_reference` | DN | map | The dark reference frame (shutter closed): each pixel's and band's counts at zero light. | [`M0.bands`](#rung-m0-bands), [`M1.band_widths`](#rung-m1-band_widths), [`M2.smile_keystone`](#rung-m2-smile_keystone), [`M3.pushbroom`](#rung-m3-pushbroom), [`M3.wear`](#rung-m3-wear) | [L27](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/ladder.py#L27) |
    | <a id="param-white_reference"></a>`white_reference` | DN | map | The white reference frame: each pixel's and band's counts over a white tile of known reflectance. | [`M0.bands`](#rung-m0-bands), [`M1.band_widths`](#rung-m1-band_widths), [`M2.smile_keystone`](#rung-m2-smile_keystone), [`M3.pushbroom`](#rung-m3-pushbroom), [`M3.wear`](#rung-m3-wear) | [L33](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/ladder.py#L33) |
    | <a id="param-band_fwhm"></a>`band_fwhm` | m | list | Full width at half maximum of each band's spectral response. | [`M1.band_widths`](#rung-m1-band_widths), [`M2.smile_keystone`](#rung-m2-smile_keystone), [`M3.pushbroom`](#rung-m3-pushbroom), [`M3.wear`](#rung-m3-wear) | [L40](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/ladder.py#L40) |
    | <a id="param-smile_keystone_map"></a>`smile_keystone_map` | px | map | The spectral (smile) and spatial (keystone) distortion map the cube is resampled with. | [`M2.smile_keystone`](#rung-m2-smile_keystone), [`M3.pushbroom`](#rung-m3-pushbroom), [`M3.wear`](#rung-m3-wear) | [L47](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/ladder.py#L47) |
    | <a id="param-line_geometry"></a>`line_geometry` | m, rad | pair | The scan line's pose, and the belt distance per line. | [`M3.pushbroom`](#rung-m3-pushbroom), [`M3.wear`](#rung-m3-wear) | [L54](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/ladder.py#L54) |
    | <a id="param-reference_drift"></a>`reference_drift` | DN/h | scalar | How fast the white reference's DN drifts per deployment hour (lamp ageing). The dark reference drifts the other way (dark current) and is not modelled by this rate. | [`M3.wear`](#rung-m3-wear) | [L61](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/ladder.py#L61) |

=== "Source"

    ```python title="src/robot_models/sensors/hyperspectral_camera/ladder.py" linenums="19"
    --8<-- "src/robot_models/sensors/hyperspectral_camera/ladder.py:19:66"
    ```

## Aliases

Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

| alias | canonical | unit | note |
| --- | --- | --- | --- |
| `reference_drift_per_h` | [`reference_drift`](#param-reference_drift) | DN/h *(canonical)* |   |

## Packed names

Names for one array that carries several of these parameters; never read as one parameter.

| packed name | carries | order | note |
| --- | --- | --- | --- |
| `dark_white_refs` | [`dark_reference`](#param-dark_reference), [`white_reference`](#param-white_reference) | its full entry order | sim2real's camera_hsi card: (dark, white) as its name reads, both in DN. |

## Deployment-only names

Names some model reads that are not the type's own: a deployment sets them, or the mount gives them.

None.

# Models

A model key is `M{rung}.{name}`: the rung (M0 to M7) says how much physics it carries, and models on the same rung are variants of each other. Every model reads the parameters of everything below it on its chain.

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

Read it bottom up: each solid arrow runs from a model's base to the model that extends it, and a model needs everything below it on its own chain (its fallback). Models on the same rung (the same M number) are variants of each other. Blue box: a physics model; dashed blue box: a wear variant (a parameter that grows with use).

| rung | model | parameters | adds | runs code |
| --- | --- | ---: | --- | --- |
| M0 | [`M0.bands`](#rung-m0-bands) Ideal spectral bands | 3 | `band_centres`, `dark_reference`, `white_reference` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/models.py) |
| M1 | [`M1.band_widths`](#rung-m1-band_widths) Band widths | 4 | `band_fwhm` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/models.py) |
| M2 | [`M2.smile_keystone`](#rung-m2-smile_keystone) Smile and keystone | 5 | `smile_keystone_map` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/models.py) |
| M3 | [`M3.pushbroom`](#rung-m3-pushbroom) Pushbroom line geometry | 6 | `line_geometry` | no |
| M3 | [`M3.wear`](#rung-m3-wear) A white reference that drifts with hours | 7 | `reference_drift` | no |

**About this ladder**, from the docstring of its [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/ladder.py):

Each frame is one line of the belt, split into spectral bands; the belt's motion sweeps the lines into a cube. The
ladder starts at the bands and the references that turn counts into reflectance, then adds the optics' distortion, the
sweep geometry, and the white reference's drift over deployment hours.

Spec: PEP 0004 §5.9 and §6.8.

## M0.bands — Ideal spectral bands { #rung-m0-bands }

=== "Equation"

    ```text
    R(λ) = (DN − dark_reference)/(white_reference − dark_reference), at each
    band's band_centres
    ```

=== "Source"

    ```python title="src/robot_models/sensors/hyperspectral_camera/ladder.py" linenums="72"
    --8<-- "src/robot_models/sensors/hyperspectral_camera/ladder.py:72:80"
    ```

- **Parameters**: 3
- **Needs (new over its base)**: `band_centres`, `dark_reference`, `white_reference`
- **Reads when stated**: —
- **Base**: none: the root of the ladder
- **Fallback chain**: [`M0.bands`](#rung-m0-bands)
- **Runs code**: **yes**: [`sensors/hyperspectral_camera/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/models.py), the forward model and its fit: `Bands`, `BandWidths`, `reflectance`, `observe_bands`, `fit_bands`
- **References**:
    - **BURGER_2011**: Burger, Gowen (2011). Data handling in hyperspectral image analysis. Chemometrics and Intelligent Laboratory Systems. [doi:10.1016/j.chemolab.2011.04.001](https://doi.org/10.1016/j.chemolab.2011.04.001). What the model uses: dark and white reference reflectance calibration

## M1.band_widths — Band widths { #rung-m1-band_widths }

=== "Equation"

    ```text
    each band a Gaussian of its band_fwhm about its band_centres
    ```

=== "Source"

    ```python title="src/robot_models/sensors/hyperspectral_camera/ladder.py" linenums="81"
    --8<-- "src/robot_models/sensors/hyperspectral_camera/ladder.py:81:89"
    ```

- **Parameters**: 4
- **Needs (new over its base)**: `band_fwhm`
- **Reads when stated**: —
- **Base**: [`M0.bands`](#rung-m0-bands)
- **Fallback chain**: [`M1.band_widths`](#rung-m1-band_widths) → [`M0.bands`](#rung-m0-bands)
- **Runs code**: **yes**: [`sensors/hyperspectral_camera/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/models.py), the forward model and its fit: `BandWidths`, `SmileKeystone`, `band_response`, `observe_band_widths`, `fit_band_widths`, `fit_smile_keystone`
- **References**:
    - **BURGER_2011**: Burger, Gowen (2011). Data handling in hyperspectral image analysis. Chemometrics and Intelligent Laboratory Systems. [doi:10.1016/j.chemolab.2011.04.001](https://doi.org/10.1016/j.chemolab.2011.04.001). What the model uses: dark and white reference reflectance calibration
    - **KRUSE_1993**: Kruse, Lefkoff, Boardman, Heidebrecht, Shapiro, Barloon, Goetz (1993). The spectral image processing system (SIPS)—interactive visualization and analysis of imaging spectrometer data. Remote Sensing of Environment. [doi:10.1016/0034-4257(93)90013-N](https://doi.org/10.1016/0034-4257%2893%2990013-N). What the model uses: the spectral angle

## M2.smile_keystone — Smile and keystone { #rung-m2-smile_keystone }

=== "Equation"

    ```text
    the cube resampled through smile_keystone_map, then R(λ) per band
    ```

=== "Source"

    ```python title="src/robot_models/sensors/hyperspectral_camera/ladder.py" linenums="90"
    --8<-- "src/robot_models/sensors/hyperspectral_camera/ladder.py:90:100"
    ```

- **Parameters**: 5
- **Needs (new over its base)**: `smile_keystone_map`
- **Reads when stated**: —
- **Base**: [`M1.band_widths`](#rung-m1-band_widths)
- **Fallback chain**: [`M2.smile_keystone`](#rung-m2-smile_keystone) → [`M1.band_widths`](#rung-m1-band_widths) → [`M0.bands`](#rung-m0-bands)
- **Runs code**: **yes**: [`sensors/hyperspectral_camera/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/hyperspectral_camera/models.py), the forward model and its fit: `SmileKeystone`, `observe_smile_keystone`, `fit_smile_keystone`
- **References**:
    - **MOUROULIS_2000**: Mouroulis, Green, Chrien (2000). Design of pushbroom imaging spectrometers for optimum recovery of spectroscopic and spatial information. Applied Optics. [doi:10.1364/AO.39.002210](https://doi.org/10.1364/AO.39.002210). What the model uses: smile and keystone

## M3.pushbroom — Pushbroom line geometry { #rung-m3-pushbroom }

Variants on rung M3: [`M3.wear`](#rung-m3-wear).

=== "Equation"

    ```text
    a line camera swept by the belt: line k sees the belt at k·(belt distance
    per line)
    ```

=== "Source"

    ```python title="src/robot_models/sensors/hyperspectral_camera/ladder.py" linenums="101"
    --8<-- "src/robot_models/sensors/hyperspectral_camera/ladder.py:101:109"
    ```

- **Parameters**: 6
- **Needs (new over its base)**: `line_geometry`
- **Reads when stated**: —
- **Base**: [`M2.smile_keystone`](#rung-m2-smile_keystone)
- **Fallback chain**: [`M3.pushbroom`](#rung-m3-pushbroom) → [`M2.smile_keystone`](#rung-m2-smile_keystone) → [`M1.band_widths`](#rung-m1-band_widths) → [`M0.bands`](#rung-m0-bands)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **GUPTA_1997**: Gupta, Hartley (1997). Linear pushbroom cameras. IEEE Transactions on Pattern Analysis and Machine Intelligence. [doi:10.1109/34.615446](https://doi.org/10.1109/34.615446). What the model uses: the line-scan (pushbroom) camera's geometry

## M3.wear — A white reference that drifts with hours { #rung-m3-wear }

Variants on rung M3: [`M3.pushbroom`](#rung-m3-pushbroom).

=== "Equation"

    ```text
    white_reference(h) = white_reference + reference_drift·h; dark_reference
    stays
    ```

=== "Source"

    ```python title="src/robot_models/sensors/hyperspectral_camera/ladder.py" linenums="110"
    --8<-- "src/robot_models/sensors/hyperspectral_camera/ladder.py:110:130"
    ```

- **Parameters**: 7
- **Needs (new over its base)**: `reference_drift`
- **Reads when stated**: —
- **Base**: [`M3.pushbroom`](#rung-m3-pushbroom)
- **Fallback chain**: [`M3.wear`](#rung-m3-wear) → [`M3.pushbroom`](#rung-m3-pushbroom) → [`M2.smile_keystone`](#rung-m2-smile_keystone) → [`M1.band_widths`](#rung-m1-band_widths) → [`M0.bands`](#rung-m0-bands)
- **Wears**: `white_reference` grows with deployment hours (h), linear law `p(u) = p0 + k·u`, at rate `reference_drift`
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **LU_MEEKER_1993**: Lu, Meeker (1993). Using degradation measures to estimate a time-to-failure distribution. Technometrics. [doi:10.1080/00401706.1993.10485038](https://doi.org/10.1080/00401706.1993.10485038). What the model uses: a degradation path in usage, linear the simplest, crossing a failure threshold

# Outside

What a driver of this type (`hyperspectral_camera`) offers the rest of the robot: the contract `camera/hyperspectral`, `robot_models.interfaces.Camera` (defined in [`src/robot_models/interfaces/camera.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/camera.py)), read from the code's `Contract` record. Input ports on the left, output ports on the right, each labelled with the robot_msgs type it carries. Spec: [PEP 0005](../../peps/0005-part-outsides.md).

```mermaid
flowchart LR
  part["hyperspectral_camera<br/>driver contract: camera/hyperspectral"]
  configure_in(["configure(changes)"]) -->|"CameraSettings"| part
  run_in(["run(name)"]) -->|"check_comms · reset · identify"| part
  part -->|"SpectralFrame"| read_out(["read()"])
  part -->|"CameraSettings"| settings_out(["settings()"])
  part -->|"CameraInfo"| camera_info_out(["camera_info()"])
  part -->|"str: lifecycle mode"| status_out(["status()"])
  part -->|"DiagnosticRecord"| diagnostics_out(["diagnostics()"])
  part -->|"UtilityResult"| run_out(["run(name) result"])
  classDef part fill:#e8f1fb,stroke:#2f6aa3,stroke-width:2px,color:#10243a
  classDef port_in fill:#fdf0dc,stroke:#b06a00,color:#3a2400
  classDef port_out fill:#e6f4ea,stroke:#2e7d32,color:#0d2e12
  class part part
  class configure_in,run_in port_in
  class read_out,settings_out,camera_info_out,status_out,diagnostics_out,run_out port_out
```

Calls: `read`, `status`, `diagnostics`, `settings`, `configure`, `utilities`, `run`, `close`, `camera_info`.

**Drivers.** No stock generic driver for `camera/hyperspectral` yet ([PEP 0012](../../peps/0012-every-part-type-has-one-stock-generic-driver.md)): [`IdealCamera`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/ideal.py) answers it as the generic camera driver plus a made-up spectral cube; vendor drivers (`driver_<maker>` packages) answer the same contract.

## Command (in)

None: a sensor takes settings, never a command.

## State (out)

`read()` returns `SpectralFrame`.

### `SpectralFrame`

`robot_models.interfaces.camera.SpectralFrame`.

A spectral cube: `data` is (lines, pixels, bands), `wavelengths` the band centres in m (SI), increasing.

| field | type | default |
| --- | --- | --- |
| `data` | `np.ndarray` | required |
| `wavelengths` | `np.ndarray` | required |
| `header` | `Header` | `Header()` |

### `Header`, inside it

`stamp` is seconds since the Unix epoch (or since sim start); `frame_id` names the frame.

| field | type | default |
| --- | --- | --- |
| `stamp` | `float` | `0.0` |
| `frame_id` | `str` | `''` |
| `meta` | `Mapping[str, str]` | `FrozenDict()` |

## Settings (in and out)

`configure(changes)` applies and `settings()` returns `CameraSettings`, the type's config. A settings field of None means "not supported here" when read, "leave as is" when applied; `configure` returns what reads back.

### `CameraSettings`

`robot_msgs.sensor.camera_settings.CameraSettings`.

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
| `header` | `Header` | `default_header()` |

## Camera info (out)

`camera_info()` returns `CameraInfo`.

### `CameraInfo`

`robot_msgs.sensor.camera_info.CameraInfo`.

Image size, camera matrix `k`, distortion `d`, rectification `r`, projection `p`.

| field | type | default |
| --- | --- | --- |
| `width` | `int` | required |
| `height` | `int` | required |
| `k` | `Array` | required |
| `d` | `Array` | `<lambda>()` |
| `distortion_model` | `str` | `'plumb_bob'` |
| `r` | `Array` | `<lambda>()` |
| `p` | <code>Array &#124; None</code> | `None` |
| `header` | `Header` | `default_header()` |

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
| `check_comms` | Check communication | take one frame and report its size and how fast it came | `query` |
| `reset` | Reset… | restart the camera: the stream drops and comes back at the stored settings | `interrupts` |
| `identify` | Identify (snapshot) | take one frame and report what it shows | `interrupts` |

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

What a viewer shows for every part of this type, as data (`Contract.page`, [PEP 0007](../../peps/0007-page-described-as-data.md)). Page 'Camera', 3 sections.

### Stream

| panel | title | reads | side effect | shows |
| --- | --- | --- | --- | --- |
| `Stream` | Cube | state | `query` | field: `''`; show: `'spectral'` |
| `Values` | Bands | state | `query` | fields: `wavelengths` (m) |

### Frame

| panel | title | reads | side effect | shows |
| --- | --- | --- | --- | --- |
| `Values` | Frame | state | `query` | fields: `header.stamp` (s), `header.frame_id` |

### Settings

| panel | title | reads | side effect | shows |
| --- | --- | --- | --- | --- |
| `SettingsForm` | Settings | settings | `changes` | fields: every field of the settings type |

# Generic

The generic part: a `hyperspectral_camera` with a default for every parameter, and a reasonable range for most, each with its basis (its parameters; the generic driver that runs a part is under [Outside](#outside)). Read from `robot_models.generic.defaults('hyperspectral_camera')` (source: [`generic/by_type/hyperspectral_camera.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/hyperspectral_camera.py)). Spec: [PEP 0006](../../peps/0006-generic-parts.md).

Bases:

- **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
- **typical**: a typical value or range a cited work reports
- **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

## Example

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

## Defaults and ranges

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
