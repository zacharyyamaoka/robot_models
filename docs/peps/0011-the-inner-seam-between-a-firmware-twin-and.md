---
type: decision
id: "0011"
title: "The inner seam between a firmware twin and its physics model is a robot_msgs Contract (JOINT_MODEL, CAMERA_MODEL), with the float JointModel kept as the same part's fast path"
package: robot_models
status: accepted
date: 2026-12-10
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0005-part-outsides]]", "[[0008-a-twin-copies-software-a-model-approximates-physics]]"]
tags: [decision]
---

# 0011 · The inner seam is a robot_msgs Contract, with the float model as the same part's fast path

- **Status:** accepted, 2026-12-10 (0.8.0).
- **Ask:** Zach, 2026-12-10: "can you please show be the interface between the firmware twin and the robot models? I
  feel that is basically should just be standard robot_msgs and like another control. just like there is the contract
  between the outside world and the model there is a contract between the driver and the physics model. That allows us
  to just switch in and out the model and the driver doesn't care".
- **Ruler:** `tests/test_inner_seam_contracts.py`, frozen before the build (673a572).

## Context

PEP 0008 made the burger: your code / like_keras / RobotDx → robot_models' OUTSIDE (one `Contract` per part type,
PEP 0005) → a driver → the real device, or its firmware twin → robot_models' physics. The top seam was a `Contract`:
robot_msgs on every wire, settings with PEP 0005's None rule, standard utilities, a shared conformance suite. The
bottom seam was not: a joint twin held a bare float `JointModel` (`position_rad`, `velocity_rad_s`,
`step(torque_nm, dt_s)`), a camera twin called `model.render(scene, settings, pose)`. Nothing checked that a model
behind a twin behaves like a model, a physical parameter had no standard way to be read or set, and a twin's push could
not be recorded or replayed by like_keras (it records robot_msgs only).

## Options

1. **Bare float protocol only** (status quo, PEP 0008). Fastest (0.6 µs a tick, below), but it is not robot_msgs, has no
   settings or reset of its own, no conformance suite, and nothing a recorder can carry. Lost: it is exactly what Zach
   said the seam should not be.
2. **Contract only**: every tick a `JointCommand` in and a `JointState` out. Uniform, but the measurement says a message
   tick costs ~9-14 µs of CPU against ~0.6-4.6 µs for the float step: fine for one joint at 1 kHz (1 %), ~60 % of a
   10 kHz tick for a six-joint arm. Lost as the ONLY path: the twin loop would pay for messages it does not record.
3. **Both, as two objects** (a Contract part and, beside it, the raw model the twin steps). Lost: two clocks and two
   effort records that drift apart, and a model swap that must be made twice.
4. **Chosen: both, as one object.** The part IS the contract (`JOINT_MODEL`, `CAMERA_MODEL`), and the joint part is also
   a float `JointModel` on the same clock (`part.step(torque_nm, period_s)`, `part.position_rad`,
   `part.velocity_rad_s`): the same tick as an effort command, 0.07-0.2 µs more than the bare model.

Criteria, weighted: swap the model and the driver doesn't care (Zach's ask, 0.4); the shared rulers can judge the model
(0.25); a 1-10 kHz twin loop stays affordable (0.2); legible at a glance (0.15). Option 4 is the only one that scores on
all four.

## Decision

1. **`JOINT_MODEL = Contract("joint_model", ...)`** (`robot_models.interfaces.joint_model`): `read()` robot_msgs
   `JointState` (position rad, velocity rad/s, effort = the torque applied, N.m; stamp = model time, ticks x period);
   `command()` robot_msgs `JointCommand` with **mode "effort" only**, `feedforward_effort` the torque, `max_effort` a cap
   (the message's own meaning). Any other mode, or a command for another joint, is refused (ValueError) with nothing
   changed: a position or velocity loop is firmware, and firmware lives in the twin. One command advances one
   `period_s`; a read never advances. Settings: `JointModelSettings` (inertia, damping, Coulomb, gravity amplitude and
   bottom, armature; SI; None = not supported). WHY not `RigidJoint` as the settings: its fields all have values, so a
   blank one cannot say "change nothing" or "not supported", and a servo rung or a MuJoCo joint supports only some
   fields; the names are `RigidJoint`'s. Utilities: `check_comms`, `reset` (back to the built snapshot and parameters
   through `JointSnapshot` / `restore_joint`, 0.7.0; the clock keeps running).
   `joint_model_part(model, name=, period_s=)` wraps any float `JointModel`: `RigidJointModel` (all five rigid
   fields), every steppable servo rung (inertia, gravity, and the rung's own Coulomb / viscous where it has them; a
   change rebuilds the rung, so LuGre reads it under its own symbols), a `MujocoJointModel` (its dof's damping,
   friction loss, armature; no inertia: that is the bodies'). A part on a shared `MujocoWorld` keeps the world's tick
   contract: the world steps once every part on it has been commanded (default `period_s` = the world's timestep), and
   reset restores only its own dof. `joint_model_of` also takes a rung key (`"M0.ideal"`, with `parameters=`;
   inertia 0.01 kg.m2 and ratio 1 by default, `RigidJointModel()`'s joint).
2. **`CAMERA_MODEL = Contract("camera_model", ...)`** (`robot_models.interfaces.camera_model`): settings robot_msgs
   `CameraInfo` (the optics; plumb_bob only, anything else refused); `command()` robot_msgs `CameraCommand` (new in
   robot_msgs 0.32: exposure `settings` + the optical frame's `pose`, None = the scene's own camera), which renders one
   frame; `read()` robot_msgs `RgbdFrame`, colour `32FC3` linear in [0, 1] and depth `32FC1` m (0 = no return). WHY
   always RGBD: the physics has depth; an rgb-only twin uses `color`. WHY float colour: quantising, gamma and the ISP
   are firmware. The scene is held by the part (`camera_model_part(model, scene)`), never seen by the twin.
3. **The shared conformance suite runs on both, unchanged in what it says about every existing case.** Three checks
   assumed an outside: the read and command rules are per contract key (two rules added for each), `check_dry_run`
   read a position from any actuator (now only one whose read has a position), and the settings checks needed a blank
   settings value. A settings type with required fields (CameraInfo) is now a **whole-value** settings type: a change is
   the current value with one field halved, and "configure of an empty change" is skipped for it (it cannot be empty).
   `same_value` compares arrays by value (CameraInfo's k, d, r, p). `_stray_command` sends a `JointCommand` for another
   joint to a `JointCommand` contract.
4. **A driver declares its inner seam** in its `DriverSpec`: `inner=lambda: joint_model_part(...)` (`inner_contract`
   follows the outside: servo → JOINT_MODEL, camera → CAMERA_MODEL; `inner_change` / `inner_refused`), and
   `DriverRulers` adds `test_inner_model_conformance[<check>]` and
   `test_an_inner_model_that_ignores_commands_fails_conformance`, skipped when `inner` is None, so every existing
   driver spec runs unchanged.
5. **The hot loop uses the fast path, the seam uses the messages.** A driver's twin builds `part = joint_model_part(model)`
   and drives it in its tick with `part.step(torque, part.period_s)`; it reads `part.read()` (a `JointState`) where it
   records, publishes or checks; a test or a recorder may push the same part with `JointCommand`s. Swapping the model
   is one line (`joint_model_part(other_model)`) and the twin does not change.

## Measurement

`tools/bench_inner_seam.py`, 10 000 ticks x 5 runs (median), period 1 ms, torque a square wave; CPU = `thread_time`,
wall = `perf_counter`; load average (1 min) 25.2 before, 24.9 after, on the Ryzen 9 7900X shared with other agents.

| model | way | CPU µs/tick | wall µs/tick | max rate (CPU) |
|---|---|---:|---:|---:|
| rigid | float model | 0.56 | 0.56 | 1.8 MHz |
| rigid | part.step (fast path) | 0.68 | 0.68 | 1.5 MHz |
| rigid | command + read | 8.98 | 9.01 | 111 kHz |
| rigid | command only | 2.42 | 2.42 | 414 kHz |
| servo M2.coulomb_viscous | float model | 1.02 | 1.02 | 980 kHz |
| servo M2.coulomb_viscous | part.step (fast path) | 1.05 | 1.05 | 954 kHz |
| servo M2.coulomb_viscous | command + read | 9.38 | 9.38 | 107 kHz |
| servo M2.coulomb_viscous | command only | 2.85 | 2.86 | 351 kHz |
| mujoco hinge | float model | 4.58 | 4.58 | 218 kHz |
| mujoco hinge | part.step (fast path) | 4.78 | 4.78 | 209 kHz |
| mujoco hinge | command + read | 14.04 | 14.05 | 71 kHz |
| mujoco hinge | command only | 7.54 | 7.55 | 133 kHz |

| camera 640 x 480, IdealScene | CPU ms/frame | wall ms/frame |
|---|---:|---:|
| `model.render` (float) | 1.415 | 1.416 |
| `command` + `read` (RgbdFrame of float32 Images) | 2.594 | 2.596 |

Reading it: the message tick is ~8.5 µs of CPU over the float step, almost all of it building the `JointState` (a
command alone adds ~1.9 µs). One joint at 1 kHz: 0.9 % of a core; six joints at 10 kHz: ~54 % of the tick budget,
before the twin's own firmware. The fast path costs 0.03-0.2 µs over the bare model. A camera frame pays ~1.2 ms for the
float32 Images, ~4 % of a 30 fps frame (and far less against a rendered MuJoCo scene, ~55 ms a ray-cast frame).

## Consequences

- The driver doesn't care: rigid, every servo rung and a MuJoCo joint answer the same `JointCommand` with the same
  `JointState` (tests/test_inner_seam_contracts.py), and the same twin code runs on any of them.
- The shared rulers can say no on the inner seam: a model made to ignore its commands fails `command`
  (tests/test_inner_seam_parts.py, tests/test_driver_rulers.py).
- A twin's push is a robot_msgs message, so like_keras can record it when it wants to; in the hot loop it is a float.
- Not here: a `JointCommand` with several joints at once (a MuJoCo arm's tick is one part per joint, one command each);
  a hyperspectral camera model (the outside has one, the physics does not yet); the drivers adopting `inner=` (their
  lanes).
- Evidence: tests/test_inner_seam_contracts.py (the frozen acceptance), tests/test_inner_seam_parts.py,
  tests/test_driver_rulers.py (the inner rulers green, red and skipped), tools/bench_inner_seam.py.

**Undo:** revert the 0.8.0 commit. Nothing existing was renamed or removed; `joint_model_of(model)` with a rung
instance is unchanged, and a driver that never sets `inner` sees two more skipped rulers.
