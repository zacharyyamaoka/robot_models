---
type: decision
id: "0006"
title: "Generic parts: a parametric part of every type, the one a robot can always fall back to"
package: robot_models
status: accepted
date: 2026-11-30
tags: [decision]
---

# PEP 0006: Generic parts: a parametric part of every type, the one a robot can always fall back to

- **Status:** accepted, 2026-11-30.
- **Ask:** Zach, Daily Note 2026-11-30, "very important, robot parts independent": "First you can solve it basically with
  generic robot parts. These are like paramteric robot parts, where you can set the values often your self ... the idea
  is to let you optimize over a smooth surface, and then you can pick the rea part later on that gets cloests to what you
  actually want ... This is like a UR that you set the limits ... For a conveyor belt right its like the thing you can
  customize the length etc. ... This allows us to really easily ask What if questions". In chat: "an abstract, generic or
  parametric, perhaps generic is the right word for each robot model, that we can always fall back to!"
- **Context:** his concept note "The 3 Machines You Design: Ideal, Desired, Practical", which today's note maps onto
  parts: the ideal machine first (generic parts), then the available parts that get closest to it, then the real robot
  calibrated to those parts. Prior sizing art he holds: "Actuator Selection Maps (Huber, Fleck & Ashby 1997)" and "Power
  Rate and Inertia Matching (Servo Sizing)", the basis for v2's nearest-part search below.
- **Ruler:** `tests/test_generic.py` (red before `robot_models.generic` existed; `test_the_gates_go_red` plants a bad
  default for each guard). Amends PEP 0004's ruler, `tests/test_ladders_acceptance.py`, by four optional parameters
  (decision 5).

## Decision

1. **A generic part is a part of a type with a value for every parameter of the type's vocabulary.** Each value is a
   `Default(value, basis, why, low, high, range_basis, range_why, reference)`: a value, an optional reasonable range,
   and the basis of each, one of `physical` (a bound physics sets: an efficiency is at most 1), `typical` (a cited work
   reports it; a reference is required) or `chosen` (a reasonable middle for a prototype). There is no `datasheet` or
   `measured` basis: a maker's or a measured value is a catalogue part's, never a generic one.
2. **Defaults are type data and live in robot_models, outside the type folders**, in
   `robot_models/generic/by_type/<type>.py` as `DEFAULTS = {name: Default(...)}`, found by file name (no registry). The
   type folders stay what PEP 0004 made them: names, units and equations, no number. All twelve types are covered; each
   module states the one sizing its values hang together around (the servo: 24 V, 10:1, 20 N·m peak).
3. **One call builds one, in the type's own words:** `generic("integrated_servo", peak_torque=40.0)`,
   `generic("conveyor", belt_length=3.0, belt_width=0.6, max_belt_speed=0.4)`,
   `generic("rigid_body_chain", joint_position_limits=...)`. A value outside its range raises `OutsideRange` unless
   `allow_outside=True` (the part lists it in `outside_range`); an unknown or alias name raises `UnknownParameter` with
   the canonical name. `part.with_values(...)` returns a new part, so a sweep is a loop.
4. **Fallback is the ladder's, not a second mechanism.** `fill(type, rung, stated, part=...)` returns every value the
   rung reads: the part's stated ones, the generic part's for the rest, and names which are which (`stated`, `generic`).
   `reached` is the highest rung on the rung's own `fallback()` chain the stated values alone would run, so the caller
   sees both answers: what runs with generic help, and where the real part alone stops.
5. **Two parameters a generic part is set by were missing from the vocabulary**, added as optional (no equation needs
   them): the conveyor's `belt_length`, `belt_width` and `max_belt_speed` on M0.ideal (aliases `belt_length_m`,
   `belt_width_m`: scene-db's names), and the rigid-body chain's `joint_position_limits` on M0.nominal.
6. **The label travels.** A generic part's id is `generic/<type>` and its `realness` is `generic`. `as_values()` gives
   robot_msgs Values with basis `CHOSEN` and a source starting "generic <type>", never `DATASHEET`. A description built
   on generic parts carries the id on each component (sim2real `GenericComponent.part`) and says `realness` itself; a
   HardwareInterface keeps the description. In robotparts (robotparts/2.14), `generic` is a source kind that never
   counts toward the `cited` check and is labelled `chosen` on a page.
7. **Two axes, kept apart.** How real the PARTS are: `REALNESS = generic` (the ideal machine) → `catalogue` (the
   practical machine) → `calibrated` (the real copy fitted on one unit); `Filled.realness` can be mixed
   ("catalogue + generic"). How real the SIMULATION is: the rung a model runs at (M0 ideal to M7 learned) and the
   backend it runs on. A generic part runs at any rung; a calibrated part can still run at M0.

## Rejected

- **Defaults in each type's `ladder.py`.** Rejected: PEP 0004's ruler holds type folders number-free, and a default is
  a choice someone may revise, not a definition.
- **A second vocabulary for "size" parameters** (length, width, limits) beside the ladder's. Rejected: one quantity, one
  name (PEP 0004 decision 1); they joined the vocabulary as optional parameters instead.
- **Generic as a robotparts category with catalogue records.** Rejected: a record would carry a brand and levels, and
  a generic value would then sit in the same tables as makers' values. It is a source kind and an id prefix only.
- **Accepting alias names on `generic()`.** Rejected for now: several aliases are not one-for-one (as-mounted inertia,
  per-phase resistance), so a silent mapping would set the wrong quantity. The error names the canonical one.
- **Cross-parameter consistency checks** (kv × voltage = speed, a 3-row DH table with 6 limits). Not done: ranges are
  per parameter; the module docstrings state the relations. A later amendment can add them per type.

## Later (v2): the real part closest to the one you want

Not built in v1. `nearest(part: GenericPart, candidates, weights) -> ranked catalogue ids`: for each candidate, resolve
its stated values in the type's canonical names (robot_models.datasheet), then score a weighted, normalised distance
over the parameters the caller set (`part.overridden`): log-ratio for scale quantities (torque, speed, inertia, mass),
absolute difference for bounded ones (efficiency). A hard filter first: a candidate below a set torque or speed, or
above a set mass, is out (the selection-map view: Huber, Fleck and Ashby). A ranked list keeps the generic part beside
it, so the gap is shown, and the chosen part's `fill()` says what stays generic. Needs the catalogue's specs in SI
canonical names, which robotparts' typed parts do not yet expose for every key.
