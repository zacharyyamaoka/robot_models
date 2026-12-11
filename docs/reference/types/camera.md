---
title: camera
toc_all_h1: true
---

> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera/ladder.py), its datasheet class, its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

**`camera`**: A frame camera's colour image: projection, distortion, exposure.

**6 models** on 5 rungs · 8 parameters across its models · 5 aliases · 0 packed names · 0 deployment-only names · folder `sensors/camera/`.

In code: `ladders()["camera"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../../peps/0004-model-ladders-by-type.md).

# Parameters

`camera` has no datasheet class yet, so its stock parameters are its ladder's vocabulary. The Source tab shows its definitions in [`src/robot_models/sensors/camera/ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera/ladder.py) as written.

=== "Table"

    Every parameter the ladder holds, by the model that first reads it, with every model that reads it, and the line that defines it. — as a unit: dimensionless (a ratio or a count).

    | name | SI unit | shape | meaning | read by models | source |
    | --- | --- | --- | --- | --- | --- |
    | <a id="param-fx_fy"></a>`fx_fy` | px | pair | Focal lengths in pixels, (fx, fy). | [`M0.pinhole`](#rung-m0-pinhole), [`M1.distortion`](#rung-m1-distortion), [`M2.exposure_latency`](#rung-m2-exposure_latency), [`M3.rolling_shutter`](#rung-m3-rolling_shutter), [`M3.wear`](#rung-m3-wear), [`M6.residual`](#rung-m6-residual) | [L22](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera/ladder.py#L22) |
    | <a id="param-cx_cy"></a>`cx_cy` | px | pair | Principal point in pixels, (cx, cy). | [`M0.pinhole`](#rung-m0-pinhole), [`M1.distortion`](#rung-m1-distortion), [`M2.exposure_latency`](#rung-m2-exposure_latency), [`M3.rolling_shutter`](#rung-m3-rolling_shutter), [`M3.wear`](#rung-m3-wear), [`M6.residual`](#rung-m6-residual) | [L23](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera/ladder.py#L23) |
    | <a id="param-extrinsics"></a>`extrinsics` | m, rad | pose | The camera's pose in the frame it is calibrated against. | [`M0.pinhole`](#rung-m0-pinhole), [`M1.distortion`](#rung-m1-distortion), [`M2.exposure_latency`](#rung-m2-exposure_latency), [`M3.rolling_shutter`](#rung-m3-rolling_shutter), [`M3.wear`](#rung-m3-wear), [`M6.residual`](#rung-m6-residual) | [L24](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera/ladder.py#L24) |
    | <a id="param-distortion"></a>`distortion` | — | list | Brown-Conrady lens distortion coefficients, radial and tangential. | [`M1.distortion`](#rung-m1-distortion), [`M2.exposure_latency`](#rung-m2-exposure_latency), [`M3.rolling_shutter`](#rung-m3-rolling_shutter), [`M3.wear`](#rung-m3-wear), [`M6.residual`](#rung-m6-residual) | [L28](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera/ladder.py#L28) |
    | <a id="param-exposure_response"></a>`exposure_response` | DN/(lx·s) | scalar | Pixel value per unit of light exposure: the sensor's response. | [`M2.exposure_latency`](#rung-m2-exposure_latency), [`M3.rolling_shutter`](#rung-m3-rolling_shutter), [`M3.wear`](#rung-m3-wear), [`M6.residual`](#rung-m6-residual) | [L32](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera/ladder.py#L32) |
    | <a id="param-latency"></a>`latency` | s | scalar | Delay from exposure to the frame's arrival. | [`M2.exposure_latency`](#rung-m2-exposure_latency), [`M3.rolling_shutter`](#rung-m3-rolling_shutter), [`M3.wear`](#rung-m3-wear), [`M6.residual`](#rung-m6-residual) | [L34](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera/ladder.py#L34) |
    | <a id="param-line_delay"></a>`line_delay` | s | scalar | Rolling shutter: the time between the exposures of successive rows. | [`M3.rolling_shutter`](#rung-m3-rolling_shutter), [`M3.wear`](#rung-m3-wear), [`M6.residual`](#rung-m6-residual) | [L37](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera/ladder.py#L37) |
    | <a id="param-extrinsic_drift"></a>`extrinsic_drift` | m/√h | scalar | How fast the extrinsics' translation drifts with the square root of vibration hours (a loosening mount); no source states a rotation rate. | [`M3.wear`](#rung-m3-wear), [`M6.residual`](#rung-m6-residual) | [L42](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera/ladder.py#L42) |

=== "Source"

    ```python title="src/robot_models/sensors/camera/ladder.py" linenums="22"
    --8<-- "src/robot_models/sensors/camera/ladder.py:22:44"
    ```

## Aliases

Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

| alias | canonical | unit | note |
| --- | --- | --- | --- |
| `camera_latency_ms` | [`latency`](#param-latency) | ms |   |
| `camera_latency_s` | [`latency`](#param-latency) | s *(canonical)* |   |
| `extrinsic_drift_mm_per_sqrt_h` | [`extrinsic_drift`](#param-extrinsic_drift) | mm/√h |   |
| `latency_s` | [`latency`](#param-latency) | s *(canonical)* |   |
| `line_delay_s` | [`line_delay`](#param-line_delay) | s *(canonical)* |   |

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
  M0_pinhole["M0.pinhole<br/>Pinhole projection"]
  M1_distortion["M1.distortion<br/>Brown-Conrady distortion"]
  M2_exposure_latency["M2.exposure_latency<br/>Exposure response and<br/>latency"]
  M3_rolling_shutter["M3.rolling_shutter<br/>Rolling shutter: a line<br/>delay"]
  M3_wear["M3.wear<br/>A mount that loosens<br/>over vibration hours"]
  M6_residual{{"M6.residual<br/>Grey-box residual on<br/>M3.wear"}}
  M0_pinhole --> M1_distortion
  M1_distortion --> M2_exposure_latency
  M2_exposure_latency --> M3_rolling_shutter
  M3_rolling_shutter --> M3_wear
  M3_wear --> M6_residual
  classDef physics fill:#e8f1fb,stroke:#2f6aa3,color:#10243a
  classDef wear fill:#e8f1fb,stroke:#2f6aa3,color:#10243a,stroke-dasharray:6 3
  classDef residual fill:#fdf0dc,stroke:#b06a00,color:#3a2400
  class M0_pinhole,M1_distortion,M2_exposure_latency,M3_rolling_shutter physics
  class M3_wear wear
  class M6_residual residual
```

Read it bottom up: each solid arrow runs from a model's base to the model that extends it, and a model needs everything below it on its own chain (its fallback). Models on the same rung (the same M number) are variants of each other. Blue box: a physics model; dashed blue box: a wear variant (a parameter that grows with use); amber hexagon: the grey-box residual (M6) on a physics model.

| rung | model | parameters | adds | runs code |
| --- | --- | ---: | --- | --- |
| M0 | [`M0.pinhole`](#rung-m0-pinhole) Pinhole projection | 3 | `fx_fy`, `cx_cy`, `extrinsics` | **yes**: [`camera_model.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera_model.py) |
| M1 | [`M1.distortion`](#rung-m1-distortion) Brown-Conrady distortion | 4 | `distortion` | **yes**: [`camera_model.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera_model.py) |
| M2 | [`M2.exposure_latency`](#rung-m2-exposure_latency) Exposure response and latency | 6 | `exposure_response`, `latency` | **yes**: [`models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera/models.py) |
| M3 | [`M3.rolling_shutter`](#rung-m3-rolling_shutter) Rolling shutter: a line delay | 7 | `line_delay` | no |
| M3 | [`M3.wear`](#rung-m3-wear) A mount that loosens over vibration hours | 8 | `extrinsic_drift` | no |
| M6 | [`M6.residual`](#rung-m6-residual) Grey-box residual on M3.wear | 8 (plus the residual's weights, not counted) | — | no |

**About this ladder**, from the docstring of its [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera/ladder.py):

Spec: PEP 0004 §5.7 and §6.6.

The ladder climbs from the ideal pinhole (M0) through the lens (M1), the sensor's light response and the frame's delay
(M2), a rolling shutter (M3) and a mount that loosens with vibration (M3.wear), to a grey-box correction of every
pixel's ray (M6). There is no black-box model: every model stays a geometric pixel-to-ray model that a calibration
target can measure, and a learned image-to-image black box gives no rays to check.

## M0.pinhole — Pinhole projection { #rung-m0-pinhole }

=== "Equation"

    ```text
    p = K [R | t] X, K from fx_fy and cx_cy, [R | t] the extrinsics
    ```

=== "Source"

    ```python title="src/robot_models/sensors/camera/ladder.py" linenums="50"
    --8<-- "src/robot_models/sensors/camera/ladder.py:50:55"
    ```

- **Parameters**: 3
- **Needs (new over its base)**: `fx_fy`, `cx_cy`, `extrinsics`
- **Reads when stated**: —
- **Base**: none: the root of the ladder
- **Fallback chain**: [`M0.pinhole`](#rung-m0-pinhole)
- **Runs code**: **yes**: [`sensors/camera_model.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera_model.py), `PinholeCameraModel.render`
- **References**:
    - **ZHANG_2000**: Zhang (2000). A flexible new technique for camera calibration. IEEE Transactions on Pattern Analysis and Machine Intelligence. [doi:10.1109/34.888718](https://doi.org/10.1109/34.888718). What the model uses: pinhole intrinsics from a planar target in several poses

## M1.distortion — Brown-Conrady distortion { #rung-m1-distortion }

=== "Equation"

    ```text
    radial (k1, k2, k3) and tangential (p1, p2) distortion of the projected
    point
    ```

=== "Source"

    ```python title="src/robot_models/sensors/camera/ladder.py" linenums="56"
    --8<-- "src/robot_models/sensors/camera/ladder.py:56:61"
    ```

- **Parameters**: 4
- **Needs (new over its base)**: `distortion`
- **Reads when stated**: —
- **Base**: [`M0.pinhole`](#rung-m0-pinhole)
- **Fallback chain**: [`M1.distortion`](#rung-m1-distortion) → [`M0.pinhole`](#rung-m0-pinhole)
- **Runs code**: **yes**: [`sensors/camera_model.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera_model.py), Brown-Conrady distortion in `render`
- **References**:
    - **ZHANG_2000**: Zhang (2000). A flexible new technique for camera calibration. IEEE Transactions on Pattern Analysis and Machine Intelligence. [doi:10.1109/34.888718](https://doi.org/10.1109/34.888718). What the model uses: pinhole intrinsics from a planar target in several poses
    - **BROWN_1966**: Brown (1966). Decentering distortion of lenses. Photogrammetric Engineering. no stable URL or DOI. What the model uses: the radial and tangential (Brown-Conrady) distortion model; no stable URL
    - **HEIKKILA_1997**: Heikkilä, Silvén (1997). A four-step camera calibration procedure with implicit image correction. IEEE Conference on Computer Vision and Pattern Recognition. [doi:10.1109/CVPR.1997.609468](https://doi.org/10.1109/CVPR.1997.609468). What the model uses: pinhole + radial and tangential distortion fitted together

## M2.exposure_latency — Exposure response and latency { #rung-m2-exposure_latency }

=== "Equation"

    ```text
    DN = exposure_response·illuminance·exposure time; the frame arrives latency
    after exposure
    ```

=== "Source"

    ```python title="src/robot_models/sensors/camera/ladder.py" linenums="62"
    --8<-- "src/robot_models/sensors/camera/ladder.py:62:67"
    ```

- **Parameters**: 6
- **Needs (new over its base)**: `exposure_response`, `latency`
- **Reads when stated**: —
- **Base**: [`M1.distortion`](#rung-m1-distortion)
- **Fallback chain**: [`M2.exposure_latency`](#rung-m2-exposure_latency) → [`M1.distortion`](#rung-m1-distortion) → [`M0.pinhole`](#rung-m0-pinhole)
- **Runs code**: **yes**: [`sensors/camera/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera/models.py), the forward model and its fit: `ExposureLatencyParameters`, `Frame`, `exposure_latency_frame`, `fit_exposure_latency`
- **References**:
    - **ZHANG_2000**: Zhang (2000). A flexible new technique for camera calibration. IEEE Transactions on Pattern Analysis and Machine Intelligence. [doi:10.1109/34.888718](https://doi.org/10.1109/34.888718). What the model uses: pinhole intrinsics from a planar target in several poses

## M3.rolling_shutter — Rolling shutter: a line delay { #rung-m3-rolling_shutter }

Variants on rung M3: [`M3.wear`](#rung-m3-wear).

=== "Equation"

    ```text
    row v exposed at t0 + v·line_delay
    ```

=== "Source"

    ```python title="src/robot_models/sensors/camera/ladder.py" linenums="68"
    --8<-- "src/robot_models/sensors/camera/ladder.py:68:73"
    ```

- **Parameters**: 7
- **Needs (new over its base)**: `line_delay`
- **Reads when stated**: —
- **Base**: [`M2.exposure_latency`](#rung-m2-exposure_latency)
- **Fallback chain**: [`M3.rolling_shutter`](#rung-m3-rolling_shutter) → [`M2.exposure_latency`](#rung-m2-exposure_latency) → [`M1.distortion`](#rung-m1-distortion) → [`M0.pinhole`](#rung-m0-pinhole)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **OTH_2013**: Oth, Furgale, Kneip, Siegwart (2013). Rolling shutter camera calibration. IEEE Conference on Computer Vision and Pattern Recognition. [doi:10.1109/CVPR.2013.179](https://doi.org/10.1109/CVPR.2013.179). What the model uses: the line delay of a rolling shutter, calibrated
    - **MEINGAST_2005**: Meingast, Geyer, Sastry (2005). Geometric models of rolling-shutter cameras. arXiv:cs/0503076. [https://arxiv.org/abs/cs/0503076](https://arxiv.org/abs/cs/0503076) (preprint). What the model uses: each row exposed at its own time

## M3.wear — A mount that loosens over vibration hours { #rung-m3-wear }

Variants on rung M3: [`M3.rolling_shutter`](#rung-m3-rolling_shutter).

=== "Equation"

    ```text
    translation offset(h) = e + extrinsic_drift·√h
    ```

=== "Source"

    ```python title="src/robot_models/sensors/camera/ladder.py" linenums="74"
    --8<-- "src/robot_models/sensors/camera/ladder.py:74:81"
    ```

- **Parameters**: 8
- **Needs (new over its base)**: `extrinsic_drift`
- **Reads when stated**: —
- **Base**: [`M3.rolling_shutter`](#rung-m3-rolling_shutter)
- **Fallback chain**: [`M3.wear`](#rung-m3-wear) → [`M3.rolling_shutter`](#rung-m3-rolling_shutter) → [`M2.exposure_latency`](#rung-m2-exposure_latency) → [`M1.distortion`](#rung-m1-distortion) → [`M0.pinhole`](#rung-m0-pinhole)
- **Wears**: `extrinsics` grows with vibration hours (h), sqrt law `p(u) = p0 + k·√u`, at rate `extrinsic_drift`
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **JUNKER_1969**: Junker (1969). New criteria for self-loosening of fasteners under vibration. SAE Technical Paper. [doi:10.4271/690055](https://doi.org/10.4271/690055). What the model uses: a mount loosening under transverse vibration
    - **WHITMORE_1995**: Whitmore (1995). Estimating degradation by a Wiener diffusion process subject to measurement error. Lifetime Data Analysis. [doi:10.1007/BF00985762](https://doi.org/10.1007/BF00985762). What the model uses: diffusive drift: its expected size grows as the square root of time

## M6.residual — Grey-box residual on M3.wear { #rung-m6-residual }

=== "Equation"

    ```text
    M3.wear + a B-spline grid of ray offsets over the pixel (u, v)
    ```

=== "Source"

    ```python title="src/robot_models/sensors/camera/ladder.py" linenums="82"
    --8<-- "src/robot_models/sensors/camera/ladder.py:82:89"
    ```

- **Parameters**: 8 (plus the residual's weights, not counted)
- **Needs (new over its base)**: —
- **Reads when stated**: —
- **Base**: [`M3.wear`](#rung-m3-wear)
- **Fallback chain**: [`M6.residual`](#rung-m6-residual) → [`M3.wear`](#rung-m3-wear) → [`M3.rolling_shutter`](#rung-m3-rolling_shutter) → [`M2.exposure_latency`](#rung-m2-exposure_latency) → [`M1.distortion`](#rung-m1-distortion) → [`M0.pinhole`](#rung-m0-pinhole)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **SCHOPS_2020**: Schöps, Larsson, Pollefeys, Sattler (2020). Why having 10,000 parameters in your camera model is better than twelve. IEEE/CVF Conference on Computer Vision and Pattern Recognition. [doi:10.1109/CVPR42600.2020.00261](https://doi.org/10.1109/CVPR42600.2020.00261). What the model uses: a dense B-spline generic camera model above the parametric one

# Outside

What a driver of this type (`camera`) offers the rest of the robot: the contract `camera/rgb`, `robot_models.interfaces.Camera` (defined in [`src/robot_models/interfaces/camera.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/camera.py)), read from the code's `Contract` record. Input ports on the left, output ports on the right, each labelled with the robot_msgs type it carries. Spec: [PEP 0005](../../peps/0005-part-outsides.md).

```mermaid
flowchart LR
  part["camera<br/>driver contract: camera/rgb"]
  configure_in(["configure(changes)"]) -->|"CameraSettings"| part
  run_in(["run(name)"]) -->|"check_comms · reset · identify"| part
  part -->|"Image"| read_out(["read()"])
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

**Drivers.** The stock generic driver [`GenericCamera`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/generic.py) answers `camera/rgb` over any model, with a textbook firmware and no vendor ([PEP 0012](../../peps/0012-every-part-type-has-one-stock-generic-driver.md)); vendor drivers (`driver_<maker>` packages) answer the same contract, the generic driver with the vendor's firmware copied in.

## Command (in)

None: a sensor takes settings, never a command.

## State (out)

`read()` returns `Image`.

### `Image`

`robot_msgs.sensor.image.Image`.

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
| `Stream` | Image | state | `query` | field: `''`; show: `'image'` |
| `Values` | Encoding | state | `query` | fields: `encoding` |

### Frame

| panel | title | reads | side effect | shows |
| --- | --- | --- | --- | --- |
| `Values` | Frame | state | `query` | fields: `header.stamp` (s), `header.frame_id` |

### Settings

| panel | title | reads | side effect | shows |
| --- | --- | --- | --- | --- |
| `SettingsForm` | Settings | settings | `changes` | fields: every field of the settings type |

# Generic

The generic part: a `camera` with a default for every parameter, and a reasonable range for most, each with its basis (its parameters; the generic driver that runs a part is under [Outside](#outside)). Read from `robot_models.generic.defaults('camera')` (source: [`generic/by_type/camera.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/camera.py)). Spec: [PEP 0006](../../peps/0006-generic-parts.md).

Bases:

- **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
- **typical**: a typical value or range a cited work reports
- **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

## Example

```python
from robot_models.generic import generic

part = generic("camera", exposure_response=100.0)
print(part)

print(part.exposure_response)
print(part.source("exposure_response"))

print(part.source("fx_fy"))
```

Prints:

```text
GenericPart(camera: 8 values, set by you: exposure_response=100.0)
100.0
generic camera: set by the caller
generic camera: default (chosen: a 56-degree horizontal view on 640 px, square pixels)
```

## Defaults and ranges

Values in the parameter's SI unit. A value outside its range raises `OutsideRange` unless `allow_outside=True`.

| parameter | SI unit | default | basis: why | range | range basis: why | reference |
| --- | --- | --- | --- | --- | --- | --- |
| [`fx_fy`](#param-fx_fy) | px | `(600.0, 600.0)` | chosen: a 56-degree horizontal view on 640 px, square pixels | `[10.0, 100000.0]` | chosen: a 56-degree horizontal view on 640 px, square pixels | ZHANG_2000 |
| [`cx_cy`](#param-cx_cy) | px | `(320.0, 240.0)` | chosen: the centre of a 640 × 480 image | `[0.0, 100000.0]` | chosen: the centre of a 640 × 480 image | — |
| [`extrinsics`](#param-extrinsics) | m, rad | `((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))` | chosen: at the frame it is calibrated against; place it in the description | — | — | — |
| [`distortion`](#param-distortion) | — | `(0.0, 0.0, 0.0, 0.0, 0.0)` | chosen: an undistorted pinhole (k1, k2, p1, p2, k3) | `[-2.0, 2.0]` | chosen: an undistorted pinhole (k1, k2, p1, p2, k3) | BROWN_1966 |
| [`exposure_response`](#param-exposure_response) | DN/(lx·s) | `50.0` | chosen: mid-grey from a few lux-seconds | `[0.0, 1000000.0]` | chosen: mid-grey from a few lux-seconds | — |
| [`latency`](#param-latency) | s | `0.05` | chosen: a USB camera's frame delay | `[0.0, 1.0]` | physical: a delay is never negative | — |
| [`line_delay`](#param-line_delay) | s | `0.0` | chosen: a global shutter: every row at once | `[0.0, 0.001]` | chosen: a global shutter: every row at once | — |
| [`extrinsic_drift`](#param-extrinsic_drift) | m/√h | `0.0` | chosen: no wear unless you set it (m per √h) | `[0.0, —]` | physical: a wear rate here only grows the parameter | — |
