> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera/ladder.py), its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

# camera

A frame camera's colour image: projection, distortion, exposure.

**6 rungs** · 8 parameters · 5 aliases · 0 packed names · 0 deployment-only names · folder `sensors/camera/`.

In code: `ladders()["camera"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../peps/0004-model-ladders-by-type.md).

Three views of one type. **Outside**: the contract a driver of it implements. **Inside**: its model ladder, from the ideal model up. **Generic**: a parametric part with a default and a range for every parameter.

=== "Outside"

    The contract every `camera` driver implements: `camera/rgb`, `robot_models.interfaces.Camera` (defined in [`src/robot_models/interfaces/camera.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/interfaces/camera.py)). Read from the code's `Contract` record. Spec: [PEP 0005](../peps/0005-part-outsides.md).

    ### Calls

    `read`, `status`, `diagnostics`, `settings`, `configure`, `utilities`, `run`, `close`, `camera_info`.

    ### Messages

    `read()` returns the **state**, `command()` takes the **command**, `settings()` / `configure()` the **settings**. A settings field of None means "not supported here" when read, "leave as is" when applied.

    #### State, `read()` returns `robot_msgs.sensor.image.Image`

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
    | `Stream` | Image | state | `query` | field: `''`; show: `'image'` |
    | `Values` | Encoding | state | `query` | fields: `encoding` |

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

    From the docstring of [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera/ladder.py), less a paragraph on the order that file reads in (this page shows the ladder, then the rungs, then the names):

    Spec: PEP 0004 §5.7 and §6.6.

    The ladder climbs from the ideal pinhole (M0) through the lens (M1), the sensor's light response and the frame's delay
    (M2), a rolling shutter (M3) and a mount that loosens with vibration (M3.wear), to a grey-box correction of every
    pixel's ray (M6). There is no black-box rung: every rung stays a geometric pixel-to-ray model that a calibration target
    can measure, and a learned image-to-image black box gives no rays to check.

    ### The ladder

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

    Read it bottom up: each solid arrow runs from a rung's base to the rung that extends it, and a rung needs everything below it on its own chain (its fallback). Blue box: a physics rung; dashed blue box: a wear rung (a parameter that grows with use); amber hexagon: the grey-box residual (M6) on a physics rung.

    ### Rungs

    Bottom up. *Needs* is what the rung's model cannot run without, new over its base; *reads when stated* is what it uses when a source states it. A rung needs everything its base needs.

    *Runs code*: whether robot_models has code that runs this rung's equation today, and where. "no" means the rung is a model as data (its names, equation and references) that a twin or a fit implements elsewhere.

    | rung | title | base | needs (adds) | reads when stated (optional) | code | equation | references | runs code |
    | --- | --- | --- | --- | --- | --- | --- | --- | --- |
    | <a id="rung-m0-pinhole"></a>`M0.pinhole` | Pinhole projection | — | `fx_fy`, `cx_cy`, `extrinsics` | — | — | <code>p = K [R &#124; t] X, K from fx_fy and cx_cy, [R &#124; t] the extrinsics</code> | [ZHANG_2000](#ref-zhang_2000) | **yes**: [`sensors/camera_model.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera_model.py), `PinholeCameraModel.render` |
    | <a id="rung-m1-distortion"></a>`M1.distortion` | Brown-Conrady distortion | [`M0.pinhole`](#rung-m0-pinhole) | `distortion` | — | — | `radial (k1, k2, k3) and tangential (p1, p2) distortion of the projected point` | [ZHANG_2000](#ref-zhang_2000), [BROWN_1966](#ref-brown_1966), [HEIKKILA_1997](#ref-heikkila_1997) | **yes**: [`sensors/camera_model.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera_model.py), Brown-Conrady distortion in `render` |
    | <a id="rung-m2-exposure_latency"></a>`M2.exposure_latency` | Exposure response and latency | [`M1.distortion`](#rung-m1-distortion) | `exposure_response`, `latency` | — | — | `DN = exposure_response·illuminance·exposure time; the frame arrives latency after exposure` | [ZHANG_2000](#ref-zhang_2000) | **yes**: [`sensors/camera/models.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/sensors/camera/models.py), the forward model and its fit: `ExposureLatencyParameters`, `Frame`, `exposure_latency_frame`, `fit_exposure_latency` |
    | <a id="rung-m3-rolling_shutter"></a>`M3.rolling_shutter` | Rolling shutter: a line delay | [`M2.exposure_latency`](#rung-m2-exposure_latency) | `line_delay` | — | — | `row v exposed at t0 + v·line_delay` | [OTH_2013](#ref-oth_2013), [MEINGAST_2005](#ref-meingast_2005) | no |
    | <a id="rung-m3-wear"></a>`M3.wear` | A mount that loosens over vibration hours<br>wears `extrinsics`: see [Wear](#wear) | [`M3.rolling_shutter`](#rung-m3-rolling_shutter) | `extrinsic_drift` | — | — | `translation offset(h) = e + extrinsic_drift·√h` | [JUNKER_1969](#ref-junker_1969), [WHITMORE_1995](#ref-whitmore_1995) | no |
    | <a id="rung-m6-residual"></a>`M6.residual` | Grey-box residual on M3.wear | [`M3.wear`](#rung-m3-wear) | — | — | — | `M3.wear + a B-spline grid of ray offsets over the pixel (u, v)` | [SCHOPS_2020](#ref-schops_2020) | no |

    ### Wear

    Which parameter grows with use, with what, by which law, at which rate.

    | rung | parameter that wears | grows with | law | rate |
    | --- | --- | --- | --- | --- |
    | [`M3.wear`](#rung-m3-wear) | [`extrinsics`](#param-extrinsics) | vibration hours (h) | sqrt: `p(u) = p0 + k·√u` | [`extrinsic_drift`](#param-extrinsic_drift) |

    ### Vocabulary

    Every parameter the ladder holds, by the rung that first reads it. — as a unit: dimensionless (a ratio or a count).

    | parameter | SI unit | shape | definition | first read on |
    | --- | --- | --- | --- | --- |
    | <a id="param-fx_fy"></a>`fx_fy` | px | pair | Focal lengths in pixels, (fx, fy). | [`M0.pinhole`](#rung-m0-pinhole) |
    | <a id="param-cx_cy"></a>`cx_cy` | px | pair | Principal point in pixels, (cx, cy). | [`M0.pinhole`](#rung-m0-pinhole) |
    | <a id="param-extrinsics"></a>`extrinsics` | m, rad | pose | The camera's pose in the frame it is calibrated against. | [`M0.pinhole`](#rung-m0-pinhole) |
    | <a id="param-distortion"></a>`distortion` | — | list | Brown-Conrady lens distortion coefficients, radial and tangential. | [`M1.distortion`](#rung-m1-distortion) |
    | <a id="param-exposure_response"></a>`exposure_response` | DN/(lx·s) | scalar | Pixel value per unit of light exposure: the sensor's response. | [`M2.exposure_latency`](#rung-m2-exposure_latency) |
    | <a id="param-latency"></a>`latency` | s | scalar | Delay from exposure to the frame's arrival. | [`M2.exposure_latency`](#rung-m2-exposure_latency) |
    | <a id="param-line_delay"></a>`line_delay` | s | scalar | Rolling shutter: the time between the exposures of successive rows. | [`M3.rolling_shutter`](#rung-m3-rolling_shutter) |
    | <a id="param-extrinsic_drift"></a>`extrinsic_drift` | m/√h | scalar | How fast the extrinsics' translation drifts with the square root of vibration hours (a loosening mount); no source states a rotation rate. | [`M3.wear`](#rung-m3-wear) |

    ### Aliases

    Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

    | alias | canonical | unit | note |
    | --- | --- | --- | --- |
    | `camera_latency_ms` | [`latency`](#param-latency) | ms |   |
    | `camera_latency_s` | [`latency`](#param-latency) | s *(canonical)* |   |
    | `extrinsic_drift_mm_per_sqrt_h` | [`extrinsic_drift`](#param-extrinsic_drift) | mm/√h |   |
    | `latency_s` | [`latency`](#param-latency) | s *(canonical)* |   |
    | `line_delay_s` | [`line_delay`](#param-line_delay) | s *(canonical)* |   |

    ### Packed names

    Names for one array that carries several of these parameters; never read as one parameter.

    None.

    ### Deployment-only names

    Names some model reads that are not the type's own: a deployment sets them, or the mount gives them.

    None.

    ### References

    The works the rungs cite, by their names in [`robot_models.references`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/references.py).

    - <a id="ref-brown_1966"></a>**BROWN_1966**: Brown (1966). Decentering distortion of lenses. Photogrammetric Engineering. no stable URL or DOI. What the rung uses: the radial and tangential (Brown-Conrady) distortion model; no stable URL. Cited by [`M1.distortion`](#rung-m1-distortion).
    - <a id="ref-heikkila_1997"></a>**HEIKKILA_1997**: Heikkilä, Silvén (1997). A four-step camera calibration procedure with implicit image correction. IEEE Conference on Computer Vision and Pattern Recognition. [doi:10.1109/CVPR.1997.609468](https://doi.org/10.1109/CVPR.1997.609468). What the rung uses: pinhole + radial and tangential distortion fitted together. Cited by [`M1.distortion`](#rung-m1-distortion).
    - <a id="ref-junker_1969"></a>**JUNKER_1969**: Junker (1969). New criteria for self-loosening of fasteners under vibration. SAE Technical Paper. [doi:10.4271/690055](https://doi.org/10.4271/690055). What the rung uses: a mount loosening under transverse vibration. Cited by [`M3.wear`](#rung-m3-wear).
    - <a id="ref-meingast_2005"></a>**MEINGAST_2005**: Meingast, Geyer, Sastry (2005). Geometric models of rolling-shutter cameras. arXiv:cs/0503076. [https://arxiv.org/abs/cs/0503076](https://arxiv.org/abs/cs/0503076) (preprint). What the rung uses: each row exposed at its own time. Cited by [`M3.rolling_shutter`](#rung-m3-rolling_shutter).
    - <a id="ref-oth_2013"></a>**OTH_2013**: Oth, Furgale, Kneip, Siegwart (2013). Rolling shutter camera calibration. IEEE Conference on Computer Vision and Pattern Recognition. [doi:10.1109/CVPR.2013.179](https://doi.org/10.1109/CVPR.2013.179). What the rung uses: the line delay of a rolling shutter, calibrated. Cited by [`M3.rolling_shutter`](#rung-m3-rolling_shutter).
    - <a id="ref-schops_2020"></a>**SCHOPS_2020**: Schöps, Larsson, Pollefeys, Sattler (2020). Why having 10,000 parameters in your camera model is better than twelve. IEEE/CVF Conference on Computer Vision and Pattern Recognition. [doi:10.1109/CVPR42600.2020.00261](https://doi.org/10.1109/CVPR42600.2020.00261). What the rung uses: a dense B-spline generic camera model above the parametric one. Cited by [`M6.residual`](#rung-m6-residual).
    - <a id="ref-whitmore_1995"></a>**WHITMORE_1995**: Whitmore (1995). Estimating degradation by a Wiener diffusion process subject to measurement error. Lifetime Data Analysis. [doi:10.1007/BF00985762](https://doi.org/10.1007/BF00985762). What the rung uses: diffusive drift: its expected size grows as the square root of time. Cited by [`M3.wear`](#rung-m3-wear).
    - <a id="ref-zhang_2000"></a>**ZHANG_2000**: Zhang (2000). A flexible new technique for camera calibration. IEEE Transactions on Pattern Analysis and Machine Intelligence. [doi:10.1109/34.888718](https://doi.org/10.1109/34.888718). What the rung uses: pinhole intrinsics from a planar target in several poses. Cited by [`M0.pinhole`](#rung-m0-pinhole), [`M1.distortion`](#rung-m1-distortion), [`M2.exposure_latency`](#rung-m2-exposure_latency).

=== "Generic"

    The generic part: a `camera` with a default for every parameter, and a reasonable range for most, each with its basis. Read from `robot_models.generic.defaults('camera')` (source: [`generic/by_type/camera.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/camera.py)). Spec: [PEP 0006](../peps/0006-generic-parts.md).

    Bases:

    - **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
    - **typical**: a typical value or range a cited work reports
    - **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

    ### Example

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

    ### Defaults and ranges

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
