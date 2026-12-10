---
type: decision
id: "0013"
title: "A contract is a typed function signature; Contract objects are derived from it"
package: robot_models
status: accepted
date: 2026-12-10
decided_by:
supersedes:
superseded_by:
related: ["[[0005-part-outsides]]", "[[0011-the-inner-seam-between-a-firmware-twin-and]]", "[[0012-every-part-type-has-one-stock-generic-driver]]"]
tags: [decision]
---

# 0013 · A contract is a typed function signature; Contract objects are derived from it

- **Status:** proposed, 2026-12-10. Built as step 1 on branch `lane/contract-signatures`, so that picking it costs one
  merge and changes nothing for any consumer.
- **Scope:** the INNER contracts only (a firmware twin -> its physics model, [[0011-the-inner-seam-between-a-firmware-twin-and]]):
  `joint_model` and `camera_model`. The outside contracts are not signatures (see Decision).
- **Report:** [Part contract styles (2026-12-10)](https://github.com/zacharyyamaoka/robot_models/blob/main/reports/contract-styles-2026-12-10.html), Proposal 4 (scored
  4.55 of 5, the highest of five), narrowed the same day by Zach.
- **Ruler:** `tests/test_contract_signatures.py`, written before the module it tests.

## Context

Every part type's outside (SERVO, CAMERA_RGBD, ... — [[0005-part-outsides]]) and inner seam (JOINT_MODEL,
CAMERA_MODEL) is a hand-written `Contract` record beside a `Protocol` that already states the same types. Zach,
2026-12-10, of that stack: "do we need yet another thing". The report compared five ways to write a contract and
recommended Proposal 4, a typed function signature. Zach then narrowed it, 2026-12-10:

- "for the inside contract ... basically just a function is fine. Just something going in and something coming out".
- "two different modes ... driving the simulation ... [or] the simulation's running anyways ... reading and writing from
  the simulation".
- The outside is a like_keras Component per part type (ServoComponent, CameraComponent, ...) that takes any conforming
  driver, forwards messages to and from it, holds state and computes diagnostics.
- On the camera model: "the command type is CameraSettings", with the pose its own input.

## Options

Weighted criteria and scores are in the report (Pythonic 0.25, diagram from the code 0.20, no second declaration 0.15,
robot_msgs-only ports 0.15, hot path 0.10, migration cost 0.15).

1. **The outside IS a like_keras Component; the inside a plain function** (3.95). Chosen for the OUTSIDE by Zach (a
   like_keras lane, not this record); its inside half is this record's choice.
2. **A Protocol of a callable class**, `state = part(command)` (3.30). Every part renames read/command to `__call__`
   (~70 files); settings go through `configure`, so the diagram can't show them as block parameters.
3. **Three frozen dataclasses per block** (Inputs, Outputs, Settings) (3.60). Three declarations per block and a
   `step(Inputs)` adapter on every part (~60 files).
4. **A typed function signature** (4.55). Chosen for the INSIDE: positional = ports, keyword-only = settings, return =
   output; `inspect.signature` draws the block. Lands in steps.
5. **Keep `Contract`, derived from the Protocol by a decorator** (3.35). Keeps the extra object Zach questioned and
   can't express a block with two inputs (camera_model's settings + pose).

## Decision

An inner contract is a `def` with no body, in `src/robot_models/interfaces/signatures.py`:

- `joint_model(command: JointCommand, /, *, dt_s: float, physics: JointModelSettings) -> JointState`
- `camera_model(settings: CameraSettings, pose: Pose | None, /, *, dt_s: float, optics: CameraInfo) -> RgbdFrame`

Positional parameters are input ports, the keyword-only `dt_s` is the clock, the other keyword-only parameters are
settings, the return is the output. It runs in two modes:

- **Stepped** (we drive the clock, as MuJoCo's `mj_step` or Pinocchio): `state = model(command, dt_s=...)`. A function
  with the signature, or a class whose `__init__` takes the settings and whose `__call__` takes the ports and `dt_s`
  (`conforms`). Example: `SteppedRigidJoint`, the rigid joint.
- **Free-running** (the sim or a remote like_keras component runs on its own clock): `write(command)`, then `read()`
  the latest state, no `dt_s`. `FreeRunning(stepped, dt_s=..., clock=...)` turns any stepped model into one: whole
  ticks on its own clock, the last command held between writes.

`block_of_signature` reads ports, clock, settings and utilities with `inspect.signature`, nothing run.
`contract_from_signature` derives today's `Contract` record: settings = the one dataclass setting, read = the return,
command = the one port, or a named bundle whose fields are exactly the ports (CameraCommand, until step 2).

**Step 1 (built, this branch):** the two signatures, `contract_from_signature`, `DERIVED_CONTRACTS` (proved equal to
the hand-written JOINT_MODEL and CAMERA_MODEL field for field), `SteppedRigidJoint` (proved to move exactly like today's
JOINT_MODEL part over `RigidJointModel`) and `FreeRunning` (proved to agree with stepped for the same command
sequence). No consumer changes; nothing imports the new module except its test.

**Step 2 (not done; each its own lane):**
- `robot_msgs.control.JointPhysics` (today's `JointModelSettings`, same fields and None rule); `joint_model`'s
  `physics` takes it.
- The hand-written JOINT_MODEL and CAMERA_MODEL become the derived records; the rulers (`conformance.py`) check
  `conforms` on stepped models and `write`/`read` on free-running ones.
- camera_model's command becomes `CameraSettings` + `pose` as two ports on the wire too; CameraCommand is deprecated
  (20 files).
- driver_obsbot's `GimbalJoints` goes: a PTZ camera is two ordinary joint models plus a kinematics function to the
  lens Pose (4 files).
- Each firmware twin pushes on its model through the signature (stepped) or `FreeRunning`'s `write`/`read`.
- Outside: like_keras's per-type components (ServoComponent, CameraComponent) — a separate like_keras lane.

## Consequences

- One declaration per inner contract, readable at a glance and drawable without running anything; robot_models never
  imports like_keras.
- The same model serves both modes: a sim we step for tests and sweeps, and one that runs on its own clock (a live
  MuJoCo loop, a remote component), with the free-running form built from the stepped one rather than written twice.
- Until step 2, two declarations coexist (the signature and the hand-written record); the test keeps them equal, so
  drift is a red test, not a silent mismatch.
- `FreeRunning` is lazy and in-process (it catches up when touched), so its tests are deterministic; a threaded or
  remote backend offers the same `write`/`read` but is not in this step.
- `protocol`, `part_type`, `kind` and `page` are passed in, not derived: they are names, not types.
- Undo: delete `interfaces/signatures.py` and its test; nothing else references them.
