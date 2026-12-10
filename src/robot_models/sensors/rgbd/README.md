> **Generated file.** Written by [`tools/make_type_docs.py`](../../../../tools/make_type_docs.py) from this folder's [`ladder.py`](ladder.py): edit the ladder, not this file, then run `python tools/make_type_docs.py` from the repository root.

# depth_camera

A stereo depth camera: depth on top of a colour stream.

**5 models** on 4 rungs · 7 parameters across its models · 2 aliases · 0 packed names · 0 deployment-only names · folder `sensors/rgbd/`.

In code: `ladders()["depth_camera"]` from [`robot_models.ladder`](../../ladder.py). Every type: [docs/TYPES.md](../../../../docs/TYPES.md). Spec: [PEP 0004](../../../../docs/peps/0004-model-ladders-by-type.md).
Projects the notes below name, and what they are: [sim2real](../../../../docs/TYPES.md#name-sim2real).

## About

From the docstring of [`ladder.py`](ladder.py):

Spec: PEP 0004 §5.8 and §6.7.

    z = stereo_focal_length·baseline/d                     # M0: depth from the disparity d, in pixels
    σ_z = z²·subpixel_sigma/(stereo_focal_length·baseline)  # M1: the matcher's subpixel noise, growing with z²
    z_true = z + b(u, v, z)                                 # M2: a bias that grows with depth, varying over the image

The colour stream itself is the camera type's (`sensors/camera`), so this ladder lists only what depth adds. Depth is
triangulated with `stereo_focal_length`, the stereo imagers' rectified focal length in pixels (on a typical unit, the IR
pair): it is the f of triangulation, not the colour camera's, which only receives depth after the `depth_to_color`
transform. sim2real's `camera_rgbd` card maps one to one onto all five models (PEP 0004's rung map).

## The ladder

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

## Models

Bottom up, one row per model; models on the same rung are variants of each other. *Parameters* is how many named parameters the model reads, everything its base reads included. *Needs* is what the model cannot run without, new over its base; *reads when stated* is what it uses when a source states it. A model needs everything its base needs.

| model | title | parameters | base | needs (adds) | reads when stated (optional) | code | equation | references |
| --- | --- | ---: | --- | --- | --- | --- | --- | --- |
| <a id="rung-m0-stereo"></a>`M0.stereo` | Ideal stereo | 4 | — | `stereo_focal_length`, `baseline`, `depth_scale`, `depth_to_color` | — | — | `z = stereo_focal_length·baseline/d, d the disparity, scaled by depth_scale` | [KHOSHELHAM_2012](#ref-khoshelham_2012) |
| <a id="rung-m1-disparity_noise"></a>`M1.disparity_noise` | Disparity noise | 5 | [`M0.stereo`](#rung-m0-stereo) | `subpixel_sigma` | — | — | `σ_z = z²·subpixel_sigma/(stereo_focal_length·baseline)` | [KHOSHELHAM_2012](#ref-khoshelham_2012) |
| <a id="rung-m2-depth_bias"></a>`M2.depth_bias` | Depth bias | 6 | [`M1.disparity_noise`](#rung-m1-disparity_noise) | `depth_bias_coeffs` | — | — | `z_true = z + b(u, v, z), b from depth_bias_coeffs` | [HERRERA_2012](#ref-herrera_2012) |
| <a id="rung-m2-wear"></a>`M2.wear` | A depth-to-colour mount that loosens over vibration hours<br>wears `depth_to_color`: see [Wear](#wear) | 7 | [`M2.depth_bias`](#rung-m2-depth_bias) | `depth_to_color_drift` | — | — | `translation offset(h) = e + depth_to_color_drift·√h, e the depth_to_color translation` | [JUNKER_1969](#ref-junker_1969), [WHITMORE_1995](#ref-whitmore_1995) |
| <a id="rung-m6-residual"></a>`M6.residual` | Grey-box residual on M2.wear | 7 (plus the residual's weights, not counted) | [`M2.wear`](#rung-m2-wear) | — | — | — | `M2.wear + a B-spline grid of depth corrections over (u, v, measured depth)` | [SCHOPS_2020](#ref-schops_2020), [HERRERA_2012](#ref-herrera_2012) |

## Wear

Which parameter grows with use, with what, by which law, at which rate.

| model | parameter that wears | grows with | law | rate |
| --- | --- | --- | --- | --- |
| [`M2.wear`](#rung-m2-wear) | [`depth_to_color`](#param-depth_to_color) | vibration hours (h) | sqrt: `p(u) = p0 + k·√u` | [`depth_to_color_drift`](#param-depth_to_color_drift) |

## Vocabulary

Every parameter the ladder holds, by the model that first reads it. — as a unit: dimensionless (a ratio or a count).

| parameter | SI unit | shape | definition | first read on |
| --- | --- | --- | --- | --- |
| <a id="param-stereo_focal_length"></a>`stereo_focal_length` | px | scalar | The stereo imagers' rectified focal length (on a typical unit the IR pair): the f of triangulation, not the colour camera's. | [`M0.stereo`](#rung-m0-stereo) |
| <a id="param-baseline"></a>`baseline` | m | scalar | Distance between the stereo pair's optical centres. | [`M0.stereo`](#rung-m0-stereo) |
| <a id="param-depth_scale"></a>`depth_scale` | m | scalar | Metres per unit of the depth image. | [`M0.stereo`](#rung-m0-stereo) |
| <a id="param-depth_to_color"></a>`depth_to_color` | m, rad | pose | The depth frame's pose in the colour camera's frame. | [`M0.stereo`](#rung-m0-stereo) |
| <a id="param-subpixel_sigma"></a>`subpixel_sigma` | px | scalar | Standard deviation of the disparity: the stereo matcher's subpixel noise. | [`M1.disparity_noise`](#rung-m1-disparity_noise) |
| <a id="param-depth_bias_coeffs"></a>`depth_bias_coeffs` | m | list | Coefficients of a depth bias that grows with depth and varies across the image. | [`M2.depth_bias`](#rung-m2-depth_bias) |
| <a id="param-depth_to_color_drift"></a>`depth_to_color_drift` | m/√h | scalar | How fast depth_to_color's translation drifts with the square root of vibration hours; no source states a rotation rate. | [`M2.wear`](#rung-m2-wear) |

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

## References

The works the models cite, by their names in [`robot_models.references`](../../references.py).

- <a id="ref-herrera_2012"></a>**HERRERA_2012**: Herrera C., Kannala, Heikkilä (2012). Joint depth and color camera calibration with distortion correction. IEEE Transactions on Pattern Analysis and Machine Intelligence. [doi:10.1109/TPAMI.2012.125](https://doi.org/10.1109/TPAMI.2012.125). What the model uses: depth bias as a spatially varying disparity distortion. Cited by [`M2.depth_bias`](#rung-m2-depth_bias), [`M6.residual`](#rung-m6-residual).
- <a id="ref-junker_1969"></a>**JUNKER_1969**: Junker (1969). New criteria for self-loosening of fasteners under vibration. SAE Technical Paper. [doi:10.4271/690055](https://doi.org/10.4271/690055). What the model uses: a mount loosening under transverse vibration. Cited by [`M2.wear`](#rung-m2-wear).
- <a id="ref-khoshelham_2012"></a>**KHOSHELHAM_2012**: Khoshelham, Elberink (2012). Accuracy and resolution of Kinect depth data for indoor mapping applications. Sensors. [doi:10.3390/s120201437](https://doi.org/10.3390/s120201437). What the model uses: depth from disparity and its error growing with z². Cited by [`M0.stereo`](#rung-m0-stereo), [`M1.disparity_noise`](#rung-m1-disparity_noise).
- <a id="ref-schops_2020"></a>**SCHOPS_2020**: Schöps, Larsson, Pollefeys, Sattler (2020). Why having 10,000 parameters in your camera model is better than twelve. IEEE/CVF Conference on Computer Vision and Pattern Recognition. [doi:10.1109/CVPR42600.2020.00261](https://doi.org/10.1109/CVPR42600.2020.00261). What the model uses: a dense B-spline generic camera model above the parametric one. Cited by [`M6.residual`](#rung-m6-residual).
- <a id="ref-whitmore_1995"></a>**WHITMORE_1995**: Whitmore (1995). Estimating degradation by a Wiener diffusion process subject to measurement error. Lifetime Data Analysis. [doi:10.1007/BF00985762](https://doi.org/10.1007/BF00985762). What the model uses: diffusive drift: its expected size grows as the square root of time. Cited by [`M2.wear`](#rung-m2-wear).
