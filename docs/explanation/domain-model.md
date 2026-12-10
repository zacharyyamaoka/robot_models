# Domain model

Every part type is seen three ways: its parameters, its models and its outside. A **driver** connects the last two: it
answers the outside and pushes on a model (or on the real device). Each [type page](../reference/index.md) shows the
three views in this order; [System](system.md#the-burger) shows where the drivers sit.

```mermaid
flowchart LR
  subgraph inside["Inside"]
    direction TB
    parameters["Parameters<br/>the stock dataclass:<br/>names, SI units, meanings"]
    models["Models<br/>M0.ideal … M7.learned<br/>grouped into rungs"]
    parameters -->|"read by"| models
  end
  outside["Outside<br/>ports a driver implements:<br/>command, read, settings,<br/>status, diagnostics, utilities"]
  generic["Generic part<br/>a default and a range<br/>for every parameter"]
  driver["Driver<br/>generic (GenericServo, GenericCamera)<br/>or a vendor's"]
  generic -->|"fills"| parameters
  outside -->|"answered by"| driver
  driver -->|"pushes on, through the inner contract"| models
  classDef view fill:#e8f1fb,stroke:#2f6aa3,color:#10243a
  classDef aside fill:#f2f2f2,stroke:#8a8a8a,color:#222222
  class parameters,models,outside view
  class generic,driver aside
  %% WHY an explicit frame (dark mode, 2026-12-10): Material's slate default drew the subgraph title dark on dark.
  classDef frame fill:#f7fafd,stroke:#2f6aa3,color:#10243a
  class inside frame
```

## Parameters: the stock dataclass

A type's **parameters** are one vocabulary: each name has an SI unit and a one-line meaning, and every other name for
the same quantity is an alias. For the actuators the vocabulary is also a Python dataclass you can build and bind from
a datasheet: [`BldcMotor`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/actuators/servo/bldc/bldc_motor.py),
`Gearbox`, `FocController`, `IntegratedServo`. Values measured on one unit never live here: this package holds type
data only (names, units, equations); the values belong to a part in the catalogue, or to a generic part.

## Models, rungs and variants

A **model** is one approximation of the type's physics: the parameters it reads, its equation and its references. A
model key is `M{rung}.{name}`. The rung (level) says how much physics it carries: M0 ideal, M1 datasheet, M2 Coulomb
and viscous friction, M3 state-dependent friction, M4 drivetrain, M5 electrics and heat, M6 the grey-box residual,
M7 the learned net (the actuators' numbering; every other type climbs its own physics over the same levels, from its
simplest model at M0). Several models can share a rung: they are variants (e.g. `M2.ceiling_heat` and `M2.wear`;
`M5.dcmotor`, `M5.envelope`, `M5.wear`), and a variant named `wear` grows a parameter with use.

- Each model extends one **base** and needs everything its base needs, so a type's models form a tree.
- A model's **fallback** is the chain down its bases to M0: what runs when a value it needs is missing.
- Some models also **run**: a forward function and a fit in the type's `models.py`, each held by a test that hides a
  true parameter set, simulates it and fits it back ([tutorial](../tutorial/index.md)).

In code, a model is a `Rung` in the type's `ladder.py` and `Ladder.rung(key)` returns it
(`servo.rung("M3.stribeck")`); the docs call it a model.

## Outside: the contract

The **outside** is what a driver for that type implements and what a caller may rely on: the message it reads, the
command it takes, its settings, its status and diagnostics, and its utilities. Only types a driver talks to have one.
See [Contract](contract.md).

## Driver

A **driver** answers a type's outside and runs a firmware that pushes on a model through the inner contract
(`JOINT_MODEL`, `CAMERA_MODEL`). Every driven type has one stock **generic driver** here, so a part runs without a
manufacturer's driver ([PEP 0012](../peps/0012-every-part-type-has-one-stock-generic-driver.md)); a vendor driver
(driver_moteus, driver_realsense, driver_obsbot) is that driver with the vendor's firmware copied in, talking to the real
device or to its firmware twin. "A twin copies software, a model approximates physics"
([PEP 0008](../peps/0008-a-twin-copies-software-a-model-approximates-physics.md)).

## Generic part

A **generic part** sets every parameter of a type to a default, each with a range and the basis for it (`physical`,
`typical` with a citation, or `chosen`). It is the part a robot can always fall back to before a real one is chosen
([PEP 0006](../peps/0006-generic-parts.md)).

Not the same as the [generic driver](#driver): a generic part is parameter values, the generic driver is firmware.
Both let you work on a type before a real part, or its manufacturer's driver, is chosen.
