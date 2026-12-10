> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from each type folder's `ladder.py`: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

# robot_models

**robot_models standardises each type of robot part: what it looks like from the outside (its contract) and how it behaves physically (its models), so any driver — the stock generic one, a vendor's, real or simulated — plugs in between, and every part of a type looks the same.**

## Where it sits

--8<-- "docs/explanation/system.md:burger"

## One type, three views

Generic physical models of robot part *types* (no maker, no SKU): 13 types, 88 models. Every type is described three ways: its **parameters** (the stock dataclass a datasheet fills), its **models** (equations that read those parameters, from the ideal model up, grouped into rungs M0 to M7), and its **outside** (the ports a driver of it offers, each carrying a robot_msgs type). A **generic** part gives every parameter a default and a range; the generic **driver** is what runs a part behind its outside when no maker's driver does.

<div class="hero" markdown>

```mermaid
flowchart LR
  generic(["Generic part<br/>a default and a range<br/>for every parameter"])
  parameters["Parameters<br/>the stock dataclass<br/>one SI field per datasheet value"]
  models["Models<br/>M0 ideal ... M7 learned<br/>grouped into rungs;<br/>variants share a rung"]
  outside["Outside<br/>input ports: command, configure<br/>output ports: read, settings,<br/>status, diagnostics"]
  generic -->|fills| parameters
  parameters -->|read by| models
  models -->|predict what a driver reads| outside
  classDef parameters fill:#e8f1fb,stroke:#2f6aa3,color:#10243a
  classDef models fill:#f1e6fb,stroke:#7a3db3,color:#2a1040
  classDef outside fill:#e6f4ea,stroke:#2e7d32,color:#0d2e12
  classDef generic fill:#fdf0dc,stroke:#b06a00,color:#3a2400
  class parameters parameters
  class models models
  class outside outside
  class generic generic
```

</div>

## Where to go

- **[Tutorial](tutorial/index.md)**: pick a generic servo, step two of its models and fit a hidden truth back.
- **[Reference: all types](reference/index.md)**: every type with its parameter count and every model key, by rung.
- **[Explanation: the domain model](explanation/domain-model.md)**: how parameters, models and the outside fit together, and what a variant is.
- **[Explanation: the system](explanation/system.md)**: the contracts, the drivers (generic and vendor) and the models, layer by layer.

## The types

- [`integrated_servo`](reference/types/integrated_servo.md): A joint in one housing: a motor, its drive, a reducer or none, and an encoder. 14 models.
- [`bldc_motor`](reference/types/bldc_motor.md): A brushless motor alone, at its shaft. 9 models.
- [`foc_controller`](reference/types/foc_controller.md): A field-oriented-control motor drive board. 6 models.
- [`gearbox`](reference/types/gearbox.md): A gear stage between a motor and its load. 8 models.
- [`conveyor`](reference/types/conveyor.md): A belt driven through a drum. 7 models.
- [`gripper`](reference/types/gripper.md): An end effector that grasps, on a chain's flange. 6 models.
- [`rigid_body_chain`](reference/types/rigid_body_chain.md): A chain of rigid links and joints, open or closed: a whole arm, a sub-assembly, a wrist, a five-bar. 10 models.
- [`camera`](reference/types/camera.md): A frame camera's colour image: projection, distortion, exposure. 6 models.
- [`depth_camera`](reference/types/depth_camera.md): A stereo depth camera: depth on top of a colour stream. 5 models.
- [`hyperspectral_camera`](reference/types/hyperspectral_camera.md): A line-scan spectral camera over a belt. 5 models.
- [`encoder`](reference/types/encoder.md): An angle sensor on a shaft, such as a drive's rotor encoder. 4 models.
- [`cable`](reference/types/cable.md): A cable: one or more insulated conductors carrying power, motor phases or a signal. 4 models.
- [`aruco_marker`](reference/types/aruco_marker.md): A printed sheet carrying one or more ArUco markers rigidly. 4 models.
