---
type: decision
id: "0009"
title: "Which part types have an outside: a contract only where a driver talks to the part, and what 1.0 means"
package: robot_models
status: accepted
date: 2026-12-10
decided_by: Zach (plan), recorded by the dispatcher
supersedes:
superseded_by:
related: ["[[0004-model-ladders-by-type]]", "[[0005-part-outsides]]", "[[0006-generic-parts]]", "[[0008-a-twin-copies-software-a-model-approximates-physics]]"]
tags: [decision]
---

# PEP 0009: Which part types have an outside, and what 1.0 means

- **Status:** accepted, 2026-12-10 (the robot_models 1.0 push; current release 0.7.0).
- **Ask:** Zach's plan for finishing robot_models at 1.0, decided for him by the dispatcher of the 1.0 build-out
  ("Yes dispatch all the subagents to build this out"). Undo is one revert (below).
- **Context:** PEP 0004 gave every part type a ladder (13 types, 88 rungs); PEP 0005 gave some types an **outside**
  (a contract in `robot_models.interfaces`); PEP 0006 gave every type a generic part; PEP 0008 put the steppable
  physics under the outsides. Which types get an outside was implicit: the code had eight contracts and the docs
  generator a seven-entry map (`tools/make_type_docs.py` `CONTRACT_OF`), but no record said why `cable` has none and
  whether `rigid_body_chain` should. This PEP states the rule and the finish line.

## Decision

1. **The rule: a part type gets an outside only if a driver talks to it.** An outside is what a driver package
   implements (PEP 0008's burger: your code → outside → driver → device or firmware twin → physics). A part no driver
   opens, reads or commands has nothing to put behind a contract, so it has an **inside** (its ladder) and a **generic
   part** (PEP 0006) only.
2. **The types with an outside** (the contracts exist today; checked against `robot_models.interfaces.CONTRACTS`):

   | part type (ladder) | contract (`robot_models.interfaces`) | `Contract.key` | M0 part |
   |---|---|---|---|
   | `integrated_servo` | `SERVO` (`servo.py`) | `servo` | `IdealServo` |
   | `camera` | `CAMERA_RGB` (`camera.py`) | `camera/rgb` | `IdealCamera(..., "rgb")` |
   | `depth_camera` | `CAMERA_RGBD` (`camera.py`) | `camera/rgbd` | `IdealCamera(..., "rgbd")` |
   | `hyperspectral_camera` | `CAMERA_HYPERSPECTRAL` (`camera.py`) | `camera/hyperspectral` | `IdealCamera(..., "hyperspectral")` |
   | `encoder` | `ENCODER` (`encoder.py`) | `encoder` | `IdealEncoder` |
   | `gripper` | `GRIPPER` (`gripper.py`) | `gripper` | `IdealGripper` |
   | `conveyor` | `CONVEYOR` (`conveyor.py`) | `conveyor` | `IdealConveyor` |
   | — (host computer) | `COMPUTE` (`compute.py`) | `compute` | `IdealComputer` |

   `COMPUTE` is the one outside with **no ladder**: a host computer is talked to (CPU, GPU, temperatures, fans) but
   robot_models does not model its physics, so it has no rungs and no generic part.
3. **Inside + generic only** (passive or internal: no driver talks to them on their own): `aruco_marker` (printed,
   seen through a camera's outside), `cable` (carries a servo's or camera's signals, never opened itself),
   `bldc_motor`, `gearbox` and `foc_controller` (the parts *inside* an `integrated_servo`; a driver talks to the servo,
   and these are rungs of its ladder's composition, PEP 0004).
4. **`rigid_body_chain` gets no contract.** An arm is a **robot description** assembled from parts (servos, a gripper,
   links), owned by robot_descriptions and sim2real, not a part a driver talks to. The servo contract already says it:
   "A servo is one joint (an arm is a tree of servos ...)" (`interfaces/servo.py`, PEP 0005 "Decided along the way").
   Its ladder stays the physics an arm's twin is checked against (MuJoCo through `robot_models.mujoco_world`), and its
   generic part stays for what-if sizing.
5. **One source of the map.** The type → contract map lives once in code and the docs read it. Today it is
   `CONTRACT_OF` in `tools/make_type_docs.py`, which agrees with this table; moving it into `robot_models.interfaces`
   (beside `CONTRACTS`) is a 1.0 task, so a test can hold this PEP and the code together.

## Definition of done for 1.0

robot_models is 1.0 when all four hold, each with a test that can go red:

1. **Runnable M0-M2 with a hidden-truth recovery test for every type with an outside.** Every rung at levels 0-2 that
   the type's ladder declares (`.wear` variants excepted) has steppable or renderable code, and a test draws a hidden
   parameter set from `robot_models.generic.generic("<type>")`'s defaults and ranges (the oracle), simulates through
   the rung, and recovers the hidden values within a stated tolerance, with a mutation held red. The rungs in scope:
   - `integrated_servo`: `M0.ideal`, `M1.datasheet`, `M2.coulomb_viscous` (steppable today: `joint_models.STEPPABLE`).
   - `camera`: `M0.pinhole`, `M1.distortion`, `M2.exposure_latency` (`sensors/camera_model.py` covers projection,
     Brown-Conrady distortion and exposure; latency is not there yet, PEP 0008).
   - `depth_camera`: `M0.stereo`, `M1.disparity_noise`, `M2.depth_bias`.
   - `hyperspectral_camera`: `M0.bands`, `M1.band_widths`, `M2.smile_keystone`.
   - `encoder`: `M0.quantiser`, `M1.noise_latency`, `M2.eccentricity`.
   - `gripper`: `M0.tcp`, `M1.width_map`, `M2.contact`.
   - `conveyor`: `M0.ideal`, `M2.coulomb_viscous` (its ladder has no M1: no Datasheet class yet, PEP 0004 §5.12).
   - `compute`: no ladder, so only its `IdealComputer` passing conformance.
2. **A parity ruler for backends.** Where a rung has two backends (an analytical step and a joint of a `MujocoWorld`;
   `MujocoScene`'s ray cast and OpenGL), one shared ruler holds them to each other on the same inputs, the exact one as
   the oracle (as `tests/test_mujoco_scene_backends.py` already does for the scene).
3. **A docs site.** The MkDocs Material site (`mkdocs.yml`, GitHub Pages) shows every type's Outside / Inside / Generic
   tab, generated from the code, with the "No outside" text naming this PEP's rule.
4. **Frozen under semver at 1.0.** The contracts in `CONTRACTS` (protocols, `Contract` records, settings types, utility
   names) and `DriverSpec` / `DriverRulers` (PEP 0008) are the public API: after 1.0 a breaking change to any of them
   is a 2.0. Everything else (rung code, generators, adapters) stays free to grow additively.

## Options

1. **An outside for every type** (13 contracts). Lost: a cable or a gearbox has no `read()` a driver could serve; the
   contract would be empty or made up, and RobotDx would list parts nobody can reach.
2. **An outside for `rigid_body_chain`** (an `Arm` protocol: read all joints, command all joints). Lost: it duplicates
   robot_msgs' `HardwareInterface` and sim2real's twin, which already own the assembled robot, and it would make the
   part layer know about descriptions (the layering is `robot_msgs ← robot_models ← robot_parts ← robot_descriptions`).
3. **Leave it implicit** (the status quo: a map in a docs tool). Lost: no record, so each new type re-asks it.
4. **Chosen:** an outside only where a driver talks to the part; passive and internal types inside + generic only;
   `COMPUTE` the one outside without a ladder.

## Consequences

- A new part type answers one question first: does a driver talk to it? Yes → a contract in `robot_models.interfaces`
  plus a `CONTRACT_OF` entry; no → ladder + generic only.
- The 1.0 lanes build runnable M0-M2 code and recovery tests only for the seven laddered types above; `cable` keeps
  its existing runnable code but is not in the 1.0 gate.
- No code changes here: the eight contracts already exist; this PEP records why and what finishes them.

**Undo:** revert this file's commit. Nothing in the code depends on it; a later PEP can add a contract to a type by
superseding decision 3 or 4.
