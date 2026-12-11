---
type: decision
id: "0014"
title: "The part outsides, the generic drivers and the driver rulers moved to robot_drivers; robot_models is the inside"
package: robot_models
status: accepted
date: 2026-12-10
decided_by: Zach
supersedes: "[[0012-every-part-type-has-one-stock-generic-driver]]"
superseded_by:
related: ["[[0005-part-outsides]]", "[[0008-a-twin-copies-software-a-model-approximates-physics]]", "[[0011-the-inner-seam-between-a-firmware-twin-and]]", "[[0012-every-part-type-has-one-stock-generic-driver]]", "[[0013-a-contract-is-a-typed-function-signature-contract]]", "[[Decisions/robot_drivers/0001-robot-drivers-owns-the-outside|robot_drivers 0001]]"]
tags: [decision]
---

# 0014 · The part outsides moved to robot_drivers; robot_models is the inside

- **Status:** accepted, 2026-12-10. A pointer: the decision and its options are robot_drivers' PEP 0001.
- **Supersedes:** the LOCATION half of [[0012-every-part-type-has-one-stock-generic-driver]] ("one stock driver per
  type in robot_models"). What the generic driver is, and that the Ideal* parts are it over the M0 models, still holds;
  it now lives in `robot_drivers.generic` / `robot_drivers.ideal`.
- **Ask:** Zach, 2026-12-10: "I am proposing a new robot_drivers package. we use the types from robot models... we just
  make different protocols for the drivers and the acceptance tests for each of them".

## Decision

- Moved to robot_drivers (same module names): `servo`, `camera`, `gripper`, `conveyor`, `encoder`, `can_bus`,
  `compute`, `computer_parts`, `triggered_camera`, `page`, `pages`, `by_type`, `conformance`, `driver_spec`,
  `driver_rulers`, `replay`, `generic`, `generic_spec`, `ideal`, `adapters`, and their tests.
- Stays here: every model, `interfaces.core`, `interfaces.base`, `interfaces.signatures`, the inner contracts
  (`joint_model`, `camera_model`: JOINT_MODEL, CAMERA_MODEL, `INNER_CONTRACTS`) and `backlash_transmission`.
- robot_models never imports robot_drivers at import time and never depends on it. The old names are deprecated
  aliases (`interfaces/_moved.py`): `robot_models.interfaces.<module>` IS `robot_drivers.<module>`, and
  `robot_models.interfaces.<Name>` is robot_drivers' object, both read on first use with a `DeprecationWarning`; without
  robot_drivers installed they raise ImportError naming it. Two lazy, use-only reaches remain: `parity`'s `mock`
  backend (it is robot_drivers' IdealServo) and `tools/make_type_docs.py` (a type page still shows its outside).

## Consequences

- `CONTRACTS` (the outsides) is robot_drivers'; `INNER_CONTRACTS` stays here.
- Tests that use robot_drivers as an oracle (the inner seams' conformance, the aliases, the type docs) skip where it is
  not installed (`tests/conftest.py`); locally: `uv run --extra test --with-editable /home/bam/robot_drivers pytest`.
- The docs workflow regenerates the type pages only where robot_drivers installs; elsewhere it builds the committed
  pages.
- Undo: revert this commit; robot_drivers keeps working against either version (it imports only what stays here).
