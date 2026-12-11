---
title: depth_camera
toc_all_h1: true
---

> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/ladder.py), its datasheet class, its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

**`depth_camera`**: A stereo depth camera: depth on top of a colour stream.

**5 models** on 4 rungs · 7 parameters across its models · 2 aliases · 0 packed names · 0 deployment-only names · folder `sensors/rgbd/`.

In code: `ladders()["depth_camera"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../../peps/0004-model-ladders-by-type.md).
Projects the notes below name, and what they are: [sim2real](../index.md#name-sim2real).

# Parameters

`depth_camera` has no datasheet class yet, so its stock parameters are its ladder's vocabulary. The Source tab shows its definitions in [`src/robot_models/sensors/rgbd/ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/ladder.py) as written.

=== "Table"

    Every parameter the ladder holds, by the model that first reads it, with every model that reads it, and the line that defines it. — as a unit: dimensionless (a ratio or a count).

    | name | SI unit | shape | meaning | read by models | source |
    | --- | --- | --- | --- | --- | --- |
    | <a id="param-stereo_focal_length"></a>`stereo_focal_length` | px | scalar | The stereo imagers' rectified focal length (on a typical unit the IR pair): the f of triangulation, not the colour camera's. | [`M0.stereo`](#rung-m0-stereo), [`M1.disparity_noise`](#rung-m1-disparity_noise), [`M2.depth_bias`](#rung-m2-depth_bias), [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L23](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/ladder.py#L23) |
    | <a id="param-baseline"></a>`baseline` | m | scalar | Distance between the stereo pair's optical centres. | [`M0.stereo`](#rung-m0-stereo), [`M1.disparity_noise`](#rung-m1-disparity_noise), [`M2.depth_bias`](#rung-m2-depth_bias), [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L28](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/ladder.py#L28) |
    | <a id="param-depth_scale"></a>`depth_scale` | m | scalar | Metres per unit of the depth image. | [`M0.stereo`](#rung-m0-stereo), [`M1.disparity_noise`](#rung-m1-disparity_noise), [`M2.depth_bias`](#rung-m2-depth_bias), [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L32](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/ladder.py#L32) |
    | <a id="param-depth_to_color"></a>`depth_to_color` | m, rad | pose | The depth frame's pose in the colour camera's frame. | [`M0.stereo`](#rung-m0-stereo), [`M1.disparity_noise`](#rung-m1-disparity_noise), [`M2.depth_bias`](#rung-m2-depth_bias), [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L36](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/ladder.py#L36) |
    | <a id="param-subpixel_sigma"></a>`subpixel_sigma` | px | scalar | Standard deviation of the disparity: the stereo matcher's subpixel noise. | [`M1.disparity_noise`](#rung-m1-disparity_noise), [`M2.depth_bias`](#rung-m2-depth_bias), [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L42](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/ladder.py#L42) |
    | <a id="param-depth_bias_coeffs"></a>`depth_bias_coeffs` | m | list | Coefficients of a depth bias that grows with depth and varies across the image. | [`M2.depth_bias`](#rung-m2-depth_bias), [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L48](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/ladder.py#L48) |
    | <a id="param-depth_to_color_drift"></a>`depth_to_color_drift` | m/√h | scalar | How fast depth_to_color's translation drifts with the square root of vibration hours; no source states a rotation rate. | [`M2.wear`](#rung-m2-wear), [`M6.residual`](#rung-m6-residual) | [L54](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/ladder.py#L54) |

=== "Source"

    ```python title="src/robot_models/sensors/rgbd/ladder.py" linenums="23"
    --8<-- "src/robot_models/sensors/rgbd/ladder.py:23:58"
    ```

## Aliases

Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

| alias | canonical | unit | note |
| --- | --- | --- | --- |
| `baseline_m` | [`baseline`](#param-baseline) | m *(canonical)* |   |
| `depth_to_color_drift_mm_per_sqrt_h` | [`depth_to_color_drift`](#param-depth_to_color_drift) | mm/√h |   |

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
  M0_stereo["M0.stereo<br/>Ideal stereo"]
  M1_disparity_noise["M1.disparity_noise<br/>Disparity noise"]
  M2_depth_bias["M2.depth_bias<br/>Depth bias"]
  M2_wear["M2.wear<br/>A depth-to-colour mount<br/>that loosens over<br/>vibration hours"]
  M6_residual{{"M6.residual<br/>Grey-box residual on<br/>M2.wear"}}
  M0_stereo --> M1_disparity_noise
  M1_disparity_noise --> M2_depth_bias
  M2_depth_bias --> M2_wear
  M2_wear --> M6_residual
  classDef physics fill:#e8f1fb,stroke:#2f6aa3,color:#10243a
  classDef wear fill:#e8f1fb,stroke:#2f6aa3,color:#10243a,stroke-dasharray:6 3
  classDef residual fill:#fdf0dc,stroke:#b06a00,color:#3a2400
  class M0_stereo,M1_disparity_noise,M2_depth_bias physics
  class M2_wear wear
  class M6_residual residual
```

Read it bottom up: each solid arrow runs from a model's base to the model that extends it, and a model needs everything below it on its own chain (its fallback). Models on the same rung (the same M number) are variants of each other. Blue box: a physics model; dashed blue box: a wear variant (a parameter that grows with use); amber hexagon: the grey-box residual (M6) on a physics model.

| rung | model | parameters | adds | runs code |
| --- | --- | ---: | --- | --- |
| M0 | [`M0.stereo`](#rung-m0-stereo) Ideal stereo | 4 | `stereo_focal_length`, `baseline`, `depth_scale`, `depth_to_color` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/models.py) |
| M1 | [`M1.disparity_noise`](#rung-m1-disparity_noise) Disparity noise | 5 | `subpixel_sigma` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/models.py) |
| M2 | [`M2.depth_bias`](#rung-m2-depth_bias) Depth bias | 6 | `depth_bias_coeffs` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/models.py) |
| M2 | [`M2.wear`](#rung-m2-wear) A depth-to-colour mount that loosens over vibration hours | 7 | `depth_to_color_drift` | no |
| M6 | [`M6.residual`](#rung-m6-residual) Grey-box residual on M2.wear | 7 (plus the residual's weights, not counted) | — | no |

**About this ladder**, from the docstring of its [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/ladder.py):

Spec: PEP 0004 §5.8 and §6.7.

    z = stereo_focal_length·baseline/d                     # M0: depth from the disparity d, in pixels
    σ_z = z²·subpixel_sigma/(stereo_focal_length·baseline)  # M1: the matcher's subpixel noise, growing with z²
    z_true = z + b(u, v, z)                                 # M2: a bias that grows with depth, varying over the image

The colour stream itself is the camera type's (`sensors/camera`), so this ladder lists only what depth adds. Depth is
triangulated with `stereo_focal_length`, the stereo imagers' rectified focal length in pixels (on a typical unit, the IR
pair): it is the f of triangulation, not the colour camera's, which only receives depth after the `depth_to_color`
transform. sim2real's `camera_rgbd` card maps one to one onto all five models (PEP 0004's rung map).

## M0.stereo — Ideal stereo { #rung-m0-stereo }

=== "Equation"

    ```text
    z = stereo_focal_length·baseline/d, d the disparity, scaled by depth_scale
    ```

=== "Source"

    ```python title="src/robot_models/sensors/rgbd/ladder.py" linenums="62"
    --8<-- "src/robot_models/sensors/rgbd/ladder.py:62:67"
    ```

- **Parameters**: 4
- **Needs (new over its base)**: `stereo_focal_length`, `baseline`, `depth_scale`, `depth_to_color`
- **Reads when stated**: —
- **Base**: none: the root of the ladder
- **Fallback chain**: [`M0.stereo`](#rung-m0-stereo)
- **Runs code**: **yes**: [`sensors/rgbd/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/models.py), the forward model and its fit: `StereoDepth`, `disparity_from_depth`, `depth_from_disparity`, `stereo_depth`, `fit_stereo`, `fit_disparity_noise`
- **References**:
    - **KHOSHELHAM_2012**: Khoshelham, Elberink (2012). Accuracy and resolution of Kinect depth data for indoor mapping applications. Sensors. [doi:10.3390/s120201437](https://doi.org/10.3390/s120201437). What the model uses: depth from disparity and its error growing with z²

## M1.disparity_noise — Disparity noise { #rung-m1-disparity_noise }

=== "Equation"

    ```text
    σ_z = z²·subpixel_sigma/(stereo_focal_length·baseline)
    ```

=== "Source"

    ```python title="src/robot_models/sensors/rgbd/ladder.py" linenums="68"
    --8<-- "src/robot_models/sensors/rgbd/ladder.py:68:73"
    ```

- **Parameters**: 5
- **Needs (new over its base)**: `subpixel_sigma`
- **Reads when stated**: —
- **Base**: [`M0.stereo`](#rung-m0-stereo)
- **Fallback chain**: [`M1.disparity_noise`](#rung-m1-disparity_noise) → [`M0.stereo`](#rung-m0-stereo)
- **Runs code**: **yes**: [`sensors/rgbd/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/models.py), the forward model and its fit: `DisparityNoise`, `depth_sigma_m`, `noisy_depth`, `fit_disparity_noise`, `fit_depth_bias_report`
- **References**:
    - **KHOSHELHAM_2012**: Khoshelham, Elberink (2012). Accuracy and resolution of Kinect depth data for indoor mapping applications. Sensors. [doi:10.3390/s120201437](https://doi.org/10.3390/s120201437). What the model uses: depth from disparity and its error growing with z²

## M2.depth_bias — Depth bias { #rung-m2-depth_bias }

Variants on rung M2: [`M2.wear`](#rung-m2-wear).

=== "Equation"

    ```text
    z_true = z + b(u, v, z), b from depth_bias_coeffs
    ```

=== "Source"

    ```python title="src/robot_models/sensors/rgbd/ladder.py" linenums="74"
    --8<-- "src/robot_models/sensors/rgbd/ladder.py:74:79"
    ```

- **Parameters**: 6
- **Needs (new over its base)**: `depth_bias_coeffs`
- **Reads when stated**: —
- **Base**: [`M1.disparity_noise`](#rung-m1-disparity_noise)
- **Fallback chain**: [`M2.depth_bias`](#rung-m2-depth_bias) → [`M1.disparity_noise`](#rung-m1-disparity_noise) → [`M0.stereo`](#rung-m0-stereo)
- **Runs code**: **yes**: [`sensors/rgbd/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/models.py), the forward model and its fit: `DepthBias`, `DepthBiasFit`, `depth_bias_m`, `biased_depth`, `fit_depth_bias_report`, `fit_depth_bias`
- **References**:
    - **HERRERA_2012**: Herrera C., Kannala, Heikkilä (2012). Joint depth and color camera calibration with distortion correction. IEEE Transactions on Pattern Analysis and Machine Intelligence. [doi:10.1109/TPAMI.2012.125](https://doi.org/10.1109/TPAMI.2012.125). What the model uses: depth bias as a spatially varying disparity distortion

## M2.wear — A depth-to-colour mount that loosens over vibration hours { #rung-m2-wear }

Variants on rung M2: [`M2.depth_bias`](#rung-m2-depth_bias).

=== "Equation"

    ```text
    translation offset(h) = e + depth_to_color_drift·√h, e the depth_to_color
    translation
    ```

=== "Source"

    ```python title="src/robot_models/sensors/rgbd/ladder.py" linenums="80"
    --8<-- "src/robot_models/sensors/rgbd/ladder.py:80:89"
    ```

- **Parameters**: 7
- **Needs (new over its base)**: `depth_to_color_drift`
- **Reads when stated**: —
- **Base**: [`M2.depth_bias`](#rung-m2-depth_bias)
- **Fallback chain**: [`M2.wear`](#rung-m2-wear) → [`M2.depth_bias`](#rung-m2-depth_bias) → [`M1.disparity_noise`](#rung-m1-disparity_noise) → [`M0.stereo`](#rung-m0-stereo)
- **Wears**: `depth_to_color` grows with vibration hours (h), sqrt law `p(u) = p0 + k·√u`, at rate `depth_to_color_drift`
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **JUNKER_1969**: Junker (1969). New criteria for self-loosening of fasteners under vibration. SAE Technical Paper. [doi:10.4271/690055](https://doi.org/10.4271/690055). What the model uses: a mount loosening under transverse vibration
    - **WHITMORE_1995**: Whitmore (1995). Estimating degradation by a Wiener diffusion process subject to measurement error. Lifetime Data Analysis. [doi:10.1007/BF00985762](https://doi.org/10.1007/BF00985762). What the model uses: diffusive drift: its expected size grows as the square root of time

## M6.residual — Grey-box residual on M2.wear { #rung-m6-residual }

=== "Equation"

    ```text
    M2.wear + a B-spline grid of depth corrections over (u, v, measured depth)
    ```

=== "Source"

    ```python title="src/robot_models/sensors/rgbd/ladder.py" linenums="90"
    --8<-- "src/robot_models/sensors/rgbd/ladder.py:90:94"
    ```

- **Parameters**: 7 (plus the residual's weights, not counted)
- **Needs (new over its base)**: —
- **Reads when stated**: —
- **Base**: [`M2.wear`](#rung-m2-wear)
- **Fallback chain**: [`M6.residual`](#rung-m6-residual) → [`M2.wear`](#rung-m2-wear) → [`M2.depth_bias`](#rung-m2-depth_bias) → [`M1.disparity_noise`](#rung-m1-disparity_noise) → [`M0.stereo`](#rung-m0-stereo)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **SCHOPS_2020**: Schöps, Larsson, Pollefeys, Sattler (2020). Why having 10,000 parameters in your camera model is better than twelve. IEEE/CVF Conference on Computer Vision and Pattern Recognition. [doi:10.1109/CVPR42600.2020.00261](https://doi.org/10.1109/CVPR42600.2020.00261). What the model uses: a dense B-spline generic camera model above the parametric one
    - **HERRERA_2012**: Herrera C., Kannala, Heikkilä (2012). Joint depth and color camera calibration with distortion correction. IEEE Transactions on Pattern Analysis and Machine Intelligence. [doi:10.1109/TPAMI.2012.125](https://doi.org/10.1109/TPAMI.2012.125). What the model uses: depth bias as a spatially varying disparity distortion

# Outside

What a driver of this type (`depth_camera`) offers the rest of the robot: the contract `camera/rgbd`, `robot_models.interfaces.Camera` (defined in [`src/robot_models/interfaces/camera.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/camera.py)), read from the code's `Contract` record. Input ports on the left, output ports on the right, each labelled with the robot_msgs type it carries. Spec: [PEP 0005](../../peps/0005-part-outsides.md).

```mermaid
flowchart LR
  part["depth_camera<br/>driver contract: camera/rgbd"]
  configure_in(["configure(changes)"]) -->|"CameraSettings"| part
  run_in(["run(name)"]) -->|"check_comms · reset · identify"| part
  part -->|"RgbdFrame"| read_out(["read()"])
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

**Drivers.** The stock generic driver [`GenericCamera`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/generic.py) answers `camera/rgbd` over any model, with a textbook firmware and no vendor ([PEP 0012](../../peps/0012-every-part-type-has-one-stock-generic-driver.md)); vendor drivers (`driver_<maker>` packages) answer the same contract, the generic driver with the vendor's firmware copied in.

## Command (in)

None: a sensor takes settings, never a command.

## State (out)

`read()` returns `RgbdFrame`.

### `RgbdFrame`

`robot_msgs.sensor.rgbd_frame.RgbdFrame`.

A colour image and the depth image registered to it, taken together. `depth` is 16UC1 (mm) or 32FC1 (m), as ROS.

| field | type | default |
| --- | --- | --- |
| `color` | `Image` | required |
| `depth` | `Image` | required |
| `header` | `Header` | `default_header()` |

### `Image`, inside it

`data` is (H, W) or (H, W, C) in the dtype `encoding` names; the dtype is kept as is.

| field | type | default |
| --- | --- | --- |
| `data` | `Array` | required |
| `encoding` | `str` | required |
| `header` | `Header` | `default_header()` |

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
| `Stream` | Colour | state | `query` | field: `'color'`; show: `'image'` |
| `Stream` | Depth | state | `query` | field: `'depth'`; show: `'depth'` |
| `Values` | Encoding | state | `query` | fields: `color.encoding`, `depth.encoding` |

### Frame

| panel | title | reads | side effect | shows |
| --- | --- | --- | --- | --- |
| `Values` | Frame | state | `query` | fields: `header.stamp` (s), `header.frame_id` |

### Settings

| panel | title | reads | side effect | shows |
| --- | --- | --- | --- | --- |
| `SettingsForm` | Settings | settings | `changes` | fields: every field of the settings type |

# Generic

The generic part: a `depth_camera` with a default for every parameter, and a reasonable range for most, each with its basis (its parameters; the generic driver that runs a part is under [Outside](#outside)). Read from `robot_models.generic.defaults('depth_camera')` (source: [`generic/by_type/depth_camera.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/depth_camera.py)). Spec: [PEP 0006](../../peps/0006-generic-parts.md).

Bases:

- **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
- **typical**: a typical value or range a cited work reports
- **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

## Example

```python
from robot_models.generic import generic

part = generic("depth_camera", stereo_focal_length=800.0)
print(part)

print(part.stereo_focal_length)
print(part.source("stereo_focal_length"))

print(part.source("baseline"))
```

Prints:

```text
GenericPart(depth_camera: 7 values, set by you: stereo_focal_length=800.0)
800.0
generic depth_camera: set by the caller
generic depth_camera: default (chosen: a compact stereo pair)
```

## Defaults and ranges

Values in the parameter's SI unit. A value outside its range raises `OutsideRange` unless `allow_outside=True`.

| parameter | SI unit | default | basis: why | range | range basis: why | reference |
| --- | --- | --- | --- | --- | --- | --- |
| [`stereo_focal_length`](#param-stereo_focal_length) | px | `400.0` | chosen: a wide stereo pair at 640 px | `[10.0, 100000.0]` | chosen: a wide stereo pair at 640 px | — |
| [`baseline`](#param-baseline) | m | `0.05` | chosen: a compact stereo pair | `[0.005, 1.0]` | chosen: a compact stereo pair | — |
| [`depth_scale`](#param-depth_scale) | m | `0.001` | chosen: one depth unit is a millimetre | `[1e-06, 1.0]` | chosen: one depth unit is a millimetre | — |
| [`depth_to_color`](#param-depth_to_color) | m, rad | `((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))` | chosen: depth and colour share one frame | — | — | — |
| [`subpixel_sigma`](#param-subpixel_sigma) | px | `0.08` | chosen: a good stereo matcher's disparity noise | `[0.0, 2.0]` | physical: a standard deviation is never negative | KHOSHELHAM_2012 |
| [`depth_bias_coeffs`](#param-depth_bias_coeffs) | m | `(0.0,)` | chosen: no depth bias | — | — | — |
| [`depth_to_color_drift`](#param-depth_to_color_drift) | m/√h | `0.0` | chosen: no wear unless you set it (m per √h) | `[0.0, —]` | physical: a wear rate here only grows the parameter | — |
