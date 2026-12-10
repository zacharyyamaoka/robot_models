---
type: decision
id: "0013"
title: "A contract is a typed function signature; Contract objects are derived from it"
package: robot_models
status: proposed
date: 2026-12-10
decided_by:
supersedes:
superseded_by:
related: ["[[0005-part-outsides]]", "[[0011-the-inner-seam-between-a-firmware-twin-and]]", "[[0012-every-part-type-has-one-stock-generic-driver]]"]
tags: [decision]
---

# 0013 · A contract is a typed function signature; Contract objects are derived from it

- **Status:** proposed, 2026-12-10. Not picked by Zach yet: step 1 is built on branch `lane/contract-signatures` so
  that picking it costs one merge and changes nothing for any consumer.
- **Report:** [Part contract styles (2026-12-10)](../../reports/contract-styles-2026-12-10.html), Proposal 4 (scored
  4.55 of 5, the highest of five).
- **Ruler:** `tests/test_contract_signatures.py`, committed before the module it tests.

## Context

Every part type's outside (SERVO, CAMERA_RGBD, ... — [[0005-part-outsides]]) and inner seam (JOINT_MODEL,
CAMERA_MODEL — [[0011-the-inner-seam-between-a-firmware-twin-and]]) is a hand-written `Contract` record beside a
`Protocol` that already states the same types, and like_keras generates a third object (the component) from it.
Zach, 2026-12-10, of that stack: "do we need yet another thing". He also asked for a block diagram drawn from the code
itself, and named the camera model's command: "the command type is CameraSettings" (with the pose as its own input).
Earlier, 2026-11-29: "a more pure functional robot part ... that later on you wrap inside a component".

## Options

Weighted criteria and scores are in the report (Pythonic 0.25, diagram from the code 0.20, no second declaration 0.15,
robot_msgs-only ports 0.15, hot path 0.10, migration cost 0.15).

1. **The outside IS a like_keras Component** (3.95). One declaration, but robot_models would import like_keras (its
   layering forbids it; like_keras.part already imports robot_models, so a cycle), and every driver becomes a
   component, against "components are super light weight". ~100 files in 9 repos.
2. **A Protocol of a callable class**, `state = part(command)` (3.30). Every part renames read/command to `__call__`
   (~70 files); settings go through `configure`, so the diagram can't show them as block parameters.
3. **Three frozen dataclasses per block** (Inputs, Outputs, Settings) (3.60). Explicit, but three declarations per
   block and a `step(Inputs)` adapter on every part (~60 files).
4. **A typed function signature** (4.55, chosen). Positional = ports, keyword-only = settings, return (or its
   NamedTuple fields) = outputs. `inspect.signature` draws the block; like_keras already reads this shape
   (`on_<input>` callbacks). Lands in steps; step 1 is ~2 files.
5. **Keep `Contract`, derived from the Protocol by a decorator** (3.35). Cheapest, but keeps the extra object Zach
   questioned and can't express a block with two inputs (camera_model's settings + pose).

## Decision

A contract is a `def` with no body: `servo`, `rgbd_camera`, `joint_model`, `camera_model` in
`src/robot_models/interfaces/signatures.py`. An implementation is a function with that signature, or a class whose
`__init__` takes the settings and whose `__call__` takes the ports (`conforms`). `block_of_signature` reads ports,
settings, outputs and utilities with `inspect.signature`, nothing run. `contract_from_signature` derives today's
`Contract` record: settings = the one dataclass setting, read = the return (or its `read` field), command = the one
port, none for a sensor, or a named bundle whose fields are exactly the ports (CameraCommand, until step 2).

**Step 1 (built, this branch):** the four signatures, `contract_from_signature`, and `DERIVED_CONTRACTS`, proved equal
to the hand-written SERVO, CAMERA_RGBD, JOINT_MODEL and CAMERA_MODEL field for field. No consumer changes; nothing
imports the new module except its test. The physics setting is still `JointModelSettings`.

**Step 2 (not done; each its own lane):**
- `robot_msgs.control.JointPhysics` (today's `JointModelSettings`, same fields and None rule); `joint_model`'s
  `physics` takes it.
- The hand-written SERVO, CAMERA_RGBD, JOINT_MODEL, CAMERA_MODEL become the derived records (`interfaces/__init__.py`
  re-exports `DERIVED_CONTRACTS`), then the other 11 outsides get signatures.
- camera_model's command becomes `CameraSettings` + `pose` as two ports; CameraCommand is deprecated (20 files).
- driver_obsbot's `GimbalJoints` goes: a PTZ camera is two ordinary joint models plus a kinematics function to the
  lens Pose (4 files).
- Each driver adds a `__call__` meeting its signature (about 3 files each); like_keras gains a wrapper that generates
  the component from a signature.

## Consequences

- One declaration per contract, readable at a glance and drawable without running anything; robot_models still never
  imports like_keras.
- Until step 2, two declarations coexist (the signature and the hand-written record); the test keeps them equal, so
  drift is a red test, not a silent mismatch.
- `protocol`, `part_type`, `kind` and `page` are passed in, not derived: they are names, not types. The Protocols
  retire only when the rulers (`conformance.py`, `driver_rulers.py`) read signatures.
- Undo: delete `interfaces/signatures.py` and its test; nothing else references them.
