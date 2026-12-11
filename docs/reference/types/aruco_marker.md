---
title: aruco_marker
toc_all_h1: true
---

> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/markers/aruco_marker/ladder.py), its datasheet class, its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

**`aruco_marker`**: A printed sheet carrying one or more ArUco markers rigidly.

**4 models** on 4 rungs · 8 parameters across its models · 3 aliases · 0 packed names · 0 deployment-only names · folder `markers/aruco_marker/`.

In code: `ladders()["aruco_marker"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../../peps/0004-model-ladders-by-type.md).

# Parameters

`aruco_marker` has no datasheet class yet, so its stock parameters are its ladder's vocabulary. The Source tab shows its definitions in [`src/robot_models/markers/aruco_marker/ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/markers/aruco_marker/ladder.py) as written.

=== "Table"

    Every parameter the ladder holds, by the model that first reads it, with every model that reads it, and the line that defines it. — as a unit: dimensionless (a ratio or a count).

    | name | SI unit | shape | meaning | read by models | source |
    | --- | --- | --- | --- | --- | --- |
    | <a id="param-dictionary"></a>`dictionary` | — | text | The ArUco dictionary the sheet is printed in. | [`M0.nominal`](#rung-m0-nominal), [`M1.as_built`](#rung-m1-as_built), [`M2.print_scale`](#rung-m2-print_scale), [`M3.curl`](#rung-m3-curl) | [L17](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/markers/aruco_marker/ladder.py#L17) |
    | <a id="param-marker_ids"></a>`marker_ids` | — | list | The marker ids the sheet carries. | [`M0.nominal`](#rung-m0-nominal), [`M1.as_built`](#rung-m1-as_built), [`M2.print_scale`](#rung-m2-print_scale), [`M3.curl`](#rung-m3-curl) | [L23](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/markers/aruco_marker/ladder.py#L23) |
    | <a id="param-marker_length"></a>`marker_length` | m | scalar | Side of each marker's black square. | [`M0.nominal`](#rung-m0-nominal), [`M1.as_built`](#rung-m1-as_built), [`M2.print_scale`](#rung-m2-print_scale), [`M3.curl`](#rung-m3-curl) | [L29](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/markers/aruco_marker/ladder.py#L29) |
    | <a id="param-layout"></a>`layout` | m | map | Each marker's corners in the sheet's own frame. | [`M0.nominal`](#rung-m0-nominal), [`M1.as_built`](#rung-m1-as_built), [`M2.print_scale`](#rung-m2-print_scale), [`M3.curl`](#rung-m3-curl) | [L34](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/markers/aruco_marker/ladder.py#L34) |
    | <a id="param-pose_on_link"></a>`pose_on_link` | m, rad | pose | The sheet's frame on the link it is stuck to. | [`M0.nominal`](#rung-m0-nominal), [`M1.as_built`](#rung-m1-as_built), [`M2.print_scale`](#rung-m2-print_scale), [`M3.curl`](#rung-m3-curl) | [L40](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/markers/aruco_marker/ladder.py#L40) |
    | <a id="param-as_built_offset"></a>`as_built_offset` | m, rad | pose | How the sheet was actually stuck down: its offset from pose_on_link. | [`M1.as_built`](#rung-m1-as_built), [`M2.print_scale`](#rung-m2-print_scale), [`M3.curl`](#rung-m3-curl) | [L48](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/markers/aruco_marker/ladder.py#L48) |
    | <a id="param-print_scale"></a>`print_scale` | — | scalar | Printed size over designed size. | [`M2.print_scale`](#rung-m2-print_scale), [`M3.curl`](#rung-m3-curl) | [L56](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/markers/aruco_marker/ladder.py#L56) |
    | <a id="param-flatness"></a>`flatness` | m | scalar | The sheet's out-of-plane bow at its far end. | [`M3.curl`](#rung-m3-curl) | [L63](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/markers/aruco_marker/ladder.py#L63) |

=== "Source"

    ```python title="src/robot_models/markers/aruco_marker/ladder.py" linenums="17"
    --8<-- "src/robot_models/markers/aruco_marker/ladder.py:17:67"
    ```

## Aliases

Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

| alias | canonical | unit | note |
| --- | --- | --- | --- |
| `flatness_m` | [`flatness`](#param-flatness) | m *(canonical)* |   |
| `layout_m` | [`layout`](#param-layout) | m *(canonical)* |   |
| `marker_length_m` | [`marker_length`](#param-marker_length) | m *(canonical)* |   |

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
  M0_nominal["M0.nominal<br/>The sheet as designed,<br/>where CAD put it"]
  M1_as_built["M1.as_built<br/>How the sheet was<br/>actually stuck down"]
  M2_print_scale["M2.print_scale<br/>Print scale"]
  M3_curl["M3.curl<br/>A sheet that is not flat"]
  M0_nominal --> M1_as_built
  M1_as_built --> M2_print_scale
  M2_print_scale --> M3_curl
  classDef physics fill:#e8f1fb,stroke:#2f6aa3,color:#10243a
  class M0_nominal,M1_as_built,M2_print_scale,M3_curl physics
```

Read it bottom up: each solid arrow runs from a model's base to the model that extends it, and a model needs everything below it on its own chain (its fallback). Models on the same rung (the same M number) are variants of each other. Blue box: a physics model.

| rung | model | parameters | adds | runs code |
| --- | --- | ---: | --- | --- |
| M0 | [`M0.nominal`](#rung-m0-nominal) The sheet as designed, where CAD put it | 5 | `dictionary`, `marker_ids`, `marker_length`, `layout`, `pose_on_link` | no |
| M1 | [`M1.as_built`](#rung-m1-as_built) How the sheet was actually stuck down | 6 | `as_built_offset` | no |
| M2 | [`M2.print_scale`](#rung-m2-print_scale) Print scale | 7 | `print_scale` | no |
| M3 | [`M3.curl`](#rung-m3-curl) A sheet that is not flat | 8 | `flatness` | no |

**About this ladder**, from the docstring of its [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/markers/aruco_marker/ladder.py):

The ladder places the sheet's marker corners in the world. M0 reads the sheet as CAD designed it, M1 adds how it was
actually stuck down, M2 how far the print is from its designed size, and M3 that the sheet is not flat.

Spec: PEP 0004 §5.13 and §6.12.

## M0.nominal — The sheet as designed, where CAD put it { #rung-m0-nominal }

=== "Equation"

    ```text
    X_corner = FK(q) · pose_on_link · layout_corner
    ```

=== "Source"

    ```python title="src/robot_models/markers/aruco_marker/ladder.py" linenums="85"
    --8<-- "src/robot_models/markers/aruco_marker/ladder.py:85:93"
    ```

- **Parameters**: 5
- **Needs (new over its base)**: `dictionary`, `marker_ids`, `marker_length`, `layout`, `pose_on_link`
- **Reads when stated**: —
- **Base**: none: the root of the ladder
- **Fallback chain**: [`M0.nominal`](#rung-m0-nominal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **ZHANG_2000**: Zhang (2000). A flexible new technique for camera calibration. IEEE Transactions on Pattern Analysis and Machine Intelligence. [doi:10.1109/34.888718](https://doi.org/10.1109/34.888718). What the model uses: pinhole intrinsics from a planar target in several poses
    - **GARRIDO_2014**: Garrido-Jurado, Muñoz-Salinas, Madrid-Cuevas, Marín-Jiménez (2014). Automatic generation and detection of highly reliable fiducial markers under occlusion. Pattern Recognition 47(6):2280-2292. no stable URL or DOI. What the model uses: the ArUco dictionaries, their ids and the detector OpenCV ships

## M1.as_built — How the sheet was actually stuck down { #rung-m1-as_built }

=== "Equation"

    ```text
    X_corner = FK(q) · pose_on_link · as_built_offset · layout_corner
    ```

=== "Source"

    ```python title="src/robot_models/markers/aruco_marker/ladder.py" linenums="94"
    --8<-- "src/robot_models/markers/aruco_marker/ladder.py:94:102"
    ```

- **Parameters**: 6
- **Needs (new over its base)**: `as_built_offset`
- **Reads when stated**: —
- **Base**: [`M0.nominal`](#rung-m0-nominal)
- **Fallback chain**: [`M1.as_built`](#rung-m1-as_built) → [`M0.nominal`](#rung-m0-nominal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **TRIGGS_2000**: Triggs, McLauchlan, Hartley, Fitzgibbon (2000). Bundle adjustment: a modern synthesis. Vision Algorithms: Theory and Practice, LNCS 1883, Springer. no stable URL or DOI (chapter). What the model uses: robust bundle adjustment, priors and the gauge (one sticker held at CAD)

## M2.print_scale — Print scale { #rung-m2-print_scale }

=== "Equation"

    ```text
    X_corner = FK(q) · pose_on_link · as_built_offset · (print_scale ·
    layout_corner)
    ```

=== "Source"

    ```python title="src/robot_models/markers/aruco_marker/ladder.py" linenums="103"
    --8<-- "src/robot_models/markers/aruco_marker/ladder.py:103:111"
    ```

- **Parameters**: 7
- **Needs (new over its base)**: `print_scale`
- **Reads when stated**: —
- **Base**: [`M1.as_built`](#rung-m1-as_built)
- **Fallback chain**: [`M2.print_scale`](#rung-m2-print_scale) → [`M1.as_built`](#rung-m1-as_built) → [`M0.nominal`](#rung-m0-nominal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **STROBL_2011**: Strobl, Hirzinger (2011). More accurate pinhole camera calibration with imperfect planar target. IEEE International Conference on Computer Vision Workshops. no stable URL or DOI. What the model uses: a target's own geometry (scale, flatness) fitted with the camera

## M3.curl — A sheet that is not flat { #rung-m3-curl }

=== "Equation"

    ```text
    layout_corner z = flatness·(2x/L)² (a bow across the sheet's length L)
    ```

=== "Source"

    ```python title="src/robot_models/markers/aruco_marker/ladder.py" linenums="112"
    --8<-- "src/robot_models/markers/aruco_marker/ladder.py:112:120"
    ```

- **Parameters**: 8
- **Needs (new over its base)**: `flatness`
- **Reads when stated**: —
- **Base**: [`M2.print_scale`](#rung-m2-print_scale)
- **Fallback chain**: [`M3.curl`](#rung-m3-curl) → [`M2.print_scale`](#rung-m2-print_scale) → [`M1.as_built`](#rung-m1-as_built) → [`M0.nominal`](#rung-m0-nominal)
- **Runs code**: no: the model is data (its names, equation and references) that a twin or a fit implements elsewhere
- **References**:
    - **STROBL_2011**: Strobl, Hirzinger (2011). More accurate pinhole camera calibration with imperfect planar target. IEEE International Conference on Computer Vision Workshops. no stable URL or DOI. What the model uses: a target's own geometry (scale, flatness) fitted with the camera

# Outside

`aruco_marker` **has no outside**: a marker is seen through a camera's outside; no driver talks to the marker itself ([PEP 0009](../../peps/0009-which-types-have-an-outside.md)). So it has parameters, models and a generic part only. The part types with an outside: [`camera`](camera.md), [`conveyor`](conveyor.md), [`depth_camera`](depth_camera.md), [`encoder`](encoder.md), [`gripper`](gripper.md), [`hyperspectral_camera`](hyperspectral_camera.md), [`integrated_servo`](integrated_servo.md), `light`.

# Generic

The generic part: a `aruco_marker` with a default for every parameter, and a reasonable range for most, each with its basis (its parameters; the generic driver that runs a part is under [Outside](#outside)). Read from `robot_models.generic.defaults('aruco_marker')` (source: [`generic/by_type/aruco_marker.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/aruco_marker.py)). Spec: [PEP 0006](../../peps/0006-generic-parts.md).

Bases:

- **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
- **typical**: a typical value or range a cited work reports
- **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

## Example

```python
from robot_models.generic import generic

part = generic("aruco_marker", marker_length=0.1)
print(part)

print(part.marker_length)
print(part.source("marker_length"))

print(part.source("dictionary"))
```

Prints:

```text
GenericPart(aruco_marker: 8 values, set by you: marker_length=0.1)
0.1
generic aruco_marker: set by the caller
generic aruco_marker: default (chosen: the smallest common ArUco dictionary)
```

## Defaults and ranges

Values in the parameter's SI unit. A value outside its range raises `OutsideRange` unless `allow_outside=True`.

| parameter | SI unit | default | basis: why | range | range basis: why | reference |
| --- | --- | --- | --- | --- | --- | --- |
| [`dictionary`](#param-dictionary) | — | `'DICT_4X4_50'` | chosen: the smallest common ArUco dictionary | — | — | GARRIDO_2014 |
| [`marker_ids`](#param-marker_ids) | — | `(0,)` | chosen: one marker, id 0 | — | — | — |
| [`marker_length`](#param-marker_length) | m | `0.05` | chosen: a 50 mm marker | `[0.002, 2.0]` | chosen: a 50 mm marker | — |
| [`layout`](#param-layout) | m | `{0: ((-0.025, 0.025, 0.0), (0.025, 0.025, 0.0), (0.025, -0.025, 0.0), (-0.025, -0.025, 0.0))}` | chosen: marker 0 centred on the sheet's origin, corners clockwise from top left | — | — | — |
| [`pose_on_link`](#param-pose_on_link) | m, rad | `((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))` | chosen: at the link's frame; place it in the description | — | — | — |
| [`as_built_offset`](#param-as_built_offset) | m, rad | `((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))` | chosen: stuck down exactly where designed | — | — | — |
| [`print_scale`](#param-print_scale) | — | `1.0` | chosen: printed to scale | `[0.8, 1.2]` | chosen: printed to scale | — |
| [`flatness`](#param-flatness) | m | `0.0` | chosen: perfectly flat | `[0.0, 0.05]` | physical: a bow is never negative | — |
