> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/ladder.py), its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

# depth_camera

A stereo depth camera: depth on top of a colour stream.

**5 rungs** · 7 parameters · 2 aliases · 0 packed names · 0 deployment-only names · folder `sensors/rgbd/`.

In code: `ladders()["depth_camera"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../peps/0004-model-ladders-by-type.md).
Projects the notes below name, and what they are: [sim2real](../index.md#name-sim2real).

Three views of one type. **Outside**: the contract a driver of it implements. **Inside**: its model ladder, from the ideal model up. **Generic**: a parametric part with a default and a range for every parameter.

=== "Outside"

    The contract every `depth_camera` driver implements: `camera/rgbd`, `robot_models.interfaces.Camera` (defined in [`src/robot_models/interfaces/camera.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/camera.py)). Read from the code's `Contract` record. Spec: [PEP 0005](../peps/0005-part-outsides.md).

    ### Calls

    `read`, `status`, `diagnostics`, `settings`, `configure`, `utilities`, `run`, `close`, `camera_info`.

    ### Messages

    `read()` returns the **state**, `command()` takes the **command**, `settings()` / `configure()` the **settings**. A settings field of None means "not supported here" when read, "leave as is" when applied.

    #### State, `read()` returns `robot_msgs.sensor.rgbd_frame.RgbdFrame`

    A colour image and the depth image registered to it, taken together. `depth` is 16UC1 (mm) or 32FC1 (m), as ROS.

    | field | type | default |
    | --- | --- | --- |
    | `color` | `Image` | required |
    | `depth` | `Image` | required |
    | `header` | `Header` | `Header()` |

    #### `Image`, inside it

    `data` is (H, W) or (H, W, C) in the dtype `encoding` names; the dtype is kept as is.

    | field | type | default |
    | --- | --- | --- |
    | `data` | `Array` | required |
    | `encoding` | `str` | required |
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
    | `Stream` | Colour | state | `query` | field: `'color'`; show: `'image'` |
    | `Stream` | Depth | state | `query` | field: `'depth'`; show: `'depth'` |
    | `Values` | Encoding | state | `query` | fields: `color.encoding`, `depth.encoding` |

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

    From the docstring of [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/ladder.py):

    Spec: PEP 0004 §5.8 and §6.7.

        z = stereo_focal_length·baseline/d                     # M0: depth from the disparity d, in pixels
        σ_z = z²·subpixel_sigma/(stereo_focal_length·baseline)  # M1: the matcher's subpixel noise, growing with z²
        z_true = z + b(u, v, z)                                 # M2: a bias that grows with depth, varying over the image

    The colour stream itself is the camera type's (`sensors/camera`), so this ladder lists only what depth adds. Depth is
    triangulated with `stereo_focal_length`, the stereo imagers' rectified focal length in pixels (on a typical unit, the IR
    pair): it is the f of triangulation, not the colour camera's, which only receives depth after the `depth_to_color`
    transform. sim2real's `camera_rgbd` card maps one to one onto all five rungs (PEP 0004's rung map).

    ### The ladder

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

    Read it bottom up: each solid arrow runs from a rung's base to the rung that extends it, and a rung needs everything below it on its own chain (its fallback). Blue box: a physics rung; dashed blue box: a wear rung (a parameter that grows with use); amber hexagon: the grey-box residual (M6) on a physics rung.

    ### Rungs

    Bottom up. *Needs* is what the rung's model cannot run without, new over its base; *reads when stated* is what it uses when a source states it. A rung needs everything its base needs.

    *Runs code*: whether robot_models has code that runs this rung's equation today, and where. "no" means the rung is a model as data (its names, equation and references) that a twin or a fit implements elsewhere.

    | rung | title | base | needs (adds) | reads when stated (optional) | code | equation | references | runs code |
    | --- | --- | --- | --- | --- | --- | --- | --- | --- |
    | <a id="rung-m0-stereo"></a>`M0.stereo` | Ideal stereo | — | `stereo_focal_length`, `baseline`, `depth_scale`, `depth_to_color` | — | — | `z = stereo_focal_length·baseline/d, d the disparity, scaled by depth_scale` | [KHOSHELHAM_2012](#ref-khoshelham_2012) | **yes**: [`sensors/rgbd/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/models.py), the forward model and its fit: `StereoDepth`, `disparity_from_depth`, `depth_from_disparity`, `stereo_depth`, `fit_stereo`, `fit_disparity_noise` |
    | <a id="rung-m1-disparity_noise"></a>`M1.disparity_noise` | Disparity noise | [`M0.stereo`](#rung-m0-stereo) | `subpixel_sigma` | — | — | `σ_z = z²·subpixel_sigma/(stereo_focal_length·baseline)` | [KHOSHELHAM_2012](#ref-khoshelham_2012) | **yes**: [`sensors/rgbd/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/models.py), the forward model and its fit: `DisparityNoise`, `depth_sigma_m`, `noisy_depth`, `fit_disparity_noise`, `fit_depth_bias_report` |
    | <a id="rung-m2-depth_bias"></a>`M2.depth_bias` | Depth bias | [`M1.disparity_noise`](#rung-m1-disparity_noise) | `depth_bias_coeffs` | — | — | `z_true = z + b(u, v, z), b from depth_bias_coeffs` | [HERRERA_2012](#ref-herrera_2012) | **yes**: [`sensors/rgbd/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/rgbd/models.py), the forward model and its fit: `DepthBias`, `DepthBiasFit`, `depth_bias_m`, `biased_depth`, `fit_depth_bias_report`, `fit_depth_bias` |
    | <a id="rung-m2-wear"></a>`M2.wear` | A depth-to-colour mount that loosens over vibration hours<br>wears `depth_to_color`: see [Wear](#wear) | [`M2.depth_bias`](#rung-m2-depth_bias) | `depth_to_color_drift` | — | — | `translation offset(h) = e + depth_to_color_drift·√h, e the depth_to_color translation` | [JUNKER_1969](#ref-junker_1969), [WHITMORE_1995](#ref-whitmore_1995) | no |
    | <a id="rung-m6-residual"></a>`M6.residual` | Grey-box residual on M2.wear | [`M2.wear`](#rung-m2-wear) | — | — | — | `M2.wear + a B-spline grid of depth corrections over (u, v, measured depth)` | [SCHOPS_2020](#ref-schops_2020), [HERRERA_2012](#ref-herrera_2012) | no |

    ### Wear

    Which parameter grows with use, with what, by which law, at which rate.

    | rung | parameter that wears | grows with | law | rate |
    | --- | --- | --- | --- | --- |
    | [`M2.wear`](#rung-m2-wear) | [`depth_to_color`](#param-depth_to_color) | vibration hours (h) | sqrt: `p(u) = p0 + k·√u` | [`depth_to_color_drift`](#param-depth_to_color_drift) |

    ### Vocabulary

    Every parameter the ladder holds, by the rung that first reads it. — as a unit: dimensionless (a ratio or a count).

    | parameter | SI unit | shape | definition | first read on |
    | --- | --- | --- | --- | --- |
    | <a id="param-stereo_focal_length"></a>`stereo_focal_length` | px | scalar | The stereo imagers' rectified focal length (on a typical unit the IR pair): the f of triangulation, not the colour camera's. | [`M0.stereo`](#rung-m0-stereo) |
    | <a id="param-baseline"></a>`baseline` | m | scalar | Distance between the stereo pair's optical centres. | [`M0.stereo`](#rung-m0-stereo) |
    | <a id="param-depth_scale"></a>`depth_scale` | m | scalar | Metres per unit of the depth image. | [`M0.stereo`](#rung-m0-stereo) |
    | <a id="param-depth_to_color"></a>`depth_to_color` | m, rad | pose | The depth frame's pose in the colour camera's frame. | [`M0.stereo`](#rung-m0-stereo) |
    | <a id="param-subpixel_sigma"></a>`subpixel_sigma` | px | scalar | Standard deviation of the disparity: the stereo matcher's subpixel noise. | [`M1.disparity_noise`](#rung-m1-disparity_noise) |
    | <a id="param-depth_bias_coeffs"></a>`depth_bias_coeffs` | m | list | Coefficients of a depth bias that grows with depth and varies across the image. | [`M2.depth_bias`](#rung-m2-depth_bias) |
    | <a id="param-depth_to_color_drift"></a>`depth_to_color_drift` | m/√h | scalar | How fast depth_to_color's translation drifts with the square root of vibration hours; no source states a rotation rate. | [`M2.wear`](#rung-m2-wear) |

    ### Aliases

    Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

    | alias | canonical | unit | note |
    | --- | --- | --- | --- |
    | `baseline_m` | [`baseline`](#param-baseline) | m *(canonical)* |   |
    | `depth_to_color_drift_mm_per_sqrt_h` | [`depth_to_color_drift`](#param-depth_to_color_drift) | mm/√h |   |

    ### Packed names

    Names for one array that carries several of these parameters; never read as one parameter.

    None.

    ### Deployment-only names

    Names some model reads that are not the type's own: a deployment sets them, or the mount gives them.

    None.

    ### References

    The works the rungs cite, by their names in [`robot_models.references`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/references.py).

    - <a id="ref-herrera_2012"></a>**HERRERA_2012**: Herrera C., Kannala, Heikkilä (2012). Joint depth and color camera calibration with distortion correction. IEEE Transactions on Pattern Analysis and Machine Intelligence. [doi:10.1109/TPAMI.2012.125](https://doi.org/10.1109/TPAMI.2012.125). What the rung uses: depth bias as a spatially varying disparity distortion. Cited by [`M2.depth_bias`](#rung-m2-depth_bias), [`M6.residual`](#rung-m6-residual).
    - <a id="ref-junker_1969"></a>**JUNKER_1969**: Junker (1969). New criteria for self-loosening of fasteners under vibration. SAE Technical Paper. [doi:10.4271/690055](https://doi.org/10.4271/690055). What the rung uses: a mount loosening under transverse vibration. Cited by [`M2.wear`](#rung-m2-wear).
    - <a id="ref-khoshelham_2012"></a>**KHOSHELHAM_2012**: Khoshelham, Elberink (2012). Accuracy and resolution of Kinect depth data for indoor mapping applications. Sensors. [doi:10.3390/s120201437](https://doi.org/10.3390/s120201437). What the rung uses: depth from disparity and its error growing with z². Cited by [`M0.stereo`](#rung-m0-stereo), [`M1.disparity_noise`](#rung-m1-disparity_noise).
    - <a id="ref-schops_2020"></a>**SCHOPS_2020**: Schöps, Larsson, Pollefeys, Sattler (2020). Why having 10,000 parameters in your camera model is better than twelve. IEEE/CVF Conference on Computer Vision and Pattern Recognition. [doi:10.1109/CVPR42600.2020.00261](https://doi.org/10.1109/CVPR42600.2020.00261). What the rung uses: a dense B-spline generic camera model above the parametric one. Cited by [`M6.residual`](#rung-m6-residual).
    - <a id="ref-whitmore_1995"></a>**WHITMORE_1995**: Whitmore (1995). Estimating degradation by a Wiener diffusion process subject to measurement error. Lifetime Data Analysis. [doi:10.1007/BF00985762](https://doi.org/10.1007/BF00985762). What the rung uses: diffusive drift: its expected size grows as the square root of time. Cited by [`M2.wear`](#rung-m2-wear).

=== "Generic"

    The generic part: a `depth_camera` with a default for every parameter, and a reasonable range for most, each with its basis. Read from `robot_models.generic.defaults('depth_camera')` (source: [`generic/by_type/depth_camera.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/depth_camera.py)). Spec: [PEP 0006](../peps/0006-generic-parts.md).

    Bases:

    - **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
    - **typical**: a typical value or range a cited work reports
    - **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

    ### Example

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

    ### Defaults and ranges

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
