---
type: decision
id: "0005"
title: "One outside per part type: streams, standard channels, settings, utilities"
package: robot_models
status: accepted
date: 2026-11-29
tags: [decision]
---

# PEP 0005: One outside per part type: streams, standard channels, settings, utilities

- **Status:** accepted, 2026-11-29 (Hardware Interface track, P4).
- **Ask:** Zach, Daily Note 2026-11-29 (19:16), on the track's P4: "each robot_models part type (servo, camera, gripper,
  belt) defines one outside: its streams, settings and utilities. That is how all cameras look the same. — 100% agreed";
  and "before we make like a like_keras component ... we could almost just have a more pure functional robot part ... that
  later on you wrap inside a component". On sensors (Nov 28): a camera has no `command()`, "but it doesn't mean you don't
  write config information and other things to it".
- **Context:** `hardware_interface_agent/analysis/context.md` (the five surfaces of a part), the box prototype
  `solutions/S002-part-tree` (26/26) and idea I-011.
- **Ruler:** `tests/test_part_conformance.py` and `src/robot_models/interfaces/conformance.py`, committed red before the
  contracts (`11f92a6`); nine mutants are held red.

## Decision

1. **Where:** `robot_models.interfaces`, one module per part type (`servo.py`, `camera.py`, `gripper.py`, `conveyor.py`,
   `encoder.py`) beside a shared `core.py`. Not inside the type folders: the three cameras share one module, and the type
   folders stay what PEP 0004 made them (ladders, generated READMEs).
2. **The outside of every part** (a `typing.Protocol` per type, plus a `Contract` record a wrapper can read):
   - `read()` returns the type's robot_msgs message; an actuator also has `command(msg)`. A sensor has **no** `command()`.
   - `status()` (robot_msgs `MODES`) and `diagnostics()` (a `DiagnosticRecord`, `path` = the part's name).
   - `settings()` returns the type's frozen settings dataclass; `configure(changes)` applies the fields that are not None
     and returns what reads back. None means "not supported here" when read and "leave as is" when applied. Refusal:
     ValueError with nothing changed; a non-settings value: TypeError.
   - `utilities()` lists `Utility(name, title, summary, side_effect)`; `run(name, dry_run=False)` returns a
     `UtilityResult`. Names, titles and side-effect classes are RobotDx's (io-diagnostics
     `docs/actions-vocabulary-v0.1.md`): `check_comms`, `reset`, `identify`; `query` / `interrupts` / `changes` / `moves`.
     A dry run does nothing. `reset` brings the part back at its **stored** settings (live ones are lost, as a reboot).
   - `close()` is idempotent; afterwards `status()` is `offline`.
3. **Per type:**

   | type | read() | command() | settings | utilities |
   |---|---|---|---|---|
   | servo | `ServoState` (one joint) | `ServoCommand` | `ServoSettings` (max_effort, max_velocity, watchdog_timeout) | check_comms, reset, identify (wiggle) |
   | camera rgb / rgbd / hyperspectral | `Image` / `RgbdFrame` / `SpectralFrame`, + `camera_info()` → `CameraInfo` | none | robot_msgs `CameraSettings` | check_comms, reset, identify (snapshot) |
   | gripper | `JointState` (width m, force N) | `GripperCommand` | `GripperSettings` (max_effort, speed) | check_comms, reset, identify (twitch) |
   | conveyor | `JointState` (travel m, speed m/s) | `ServoCommand` (velocity, NaN position) | `ConveyorSettings` (max_speed, acceleration) | check_comms, reset, identify (jog) |
   | encoder | `JointState` (angle rad) | none | `EncoderSettings` (zero_offset, filter_bandwidth) | check_comms, reset |

4. **All cameras look the same:** one `Camera` protocol, one settings type (robot_msgs `CameraSettings`), one utility list;
   rgb, rgbd and hyperspectral differ only in `read()`'s frame type (`CAMERA_FRAMES`).
5. **Pure and synchronous:** no thread, asyncio, callback or buffer; every call returns when done. A simulated actuator
   advances one `period_s` per `command()`, a simulated sensor per `read()`. No like_keras import (it wraps this next).
6. **Messages are robot_msgs'.** Two frames robot_msgs lacks, `RgbdFrame` (two `Image`s) and `SpectralFrame` (a cube +
   wavelengths in m), live in `camera.py` until robot_msgs takes them (stock change below). A gripper's and a belt's state
   reuse `JointState`; a belt's command reuses `ServoCommand` ("rad or m", NaN position = no position target).
7. **Implementations shipped here:** `PartBase` / `ActuatorBase` (the bookkeeping, once), the M0 `Ideal*` parts, and
   adapters: `HardwareInterfaceServo` / `HardwareInterfaceCamera` (any robot_msgs `HardwareInterface`, so every sim2real
   backend), and parts built on a servo (`ServoGripper`, `ServoConveyor`, `ServoEncoder`).

## Decided along the way (each reversible)

- **No `identify` on an encoder:** RobotDx's rule, "a driver whose device has no harmless way to show itself does not
  register identify". The brief listed identify for every type; the stock vocabulary wins.
- **A servo is one joint.** An arm is a tree of servos: P1's composite, not this contract.
- **`run()` takes no options yet** (S002's identify took an amplitude). Kept out so the contract stays small.
- **Utilities are not gated here.** The descriptor carries the side effect; RobotDx / the Robot Activity lease gate it.
  The conformance suite itself never moves, interrupts or changes a part that is not `simulated`.

## Conformance

`robot_models.interfaces.conformance`: `Case(name, contract, make, change=None, refused=None)`, `checks(contract)`,
`run_case(case)`; 17 checks, a check that has nothing to act on reports `n/a`, never pass. The 2026-11-29 matrix over every
off-device implementation (28 of them, run E004 in `hardware_interface_agent`): `reports/part-contracts-2026-11-29.html`.

## Stock changes this needs (not made here)

- robot_msgs `src/robot_msgs/sensor/`: take `RgbdFrame` and `SpectralFrame`; then `camera.py` re-exports them.
- robot_msgs `src/robot_msgs/std/`: take `Utility` / `UtilityResult` (S9 in I-011's list), so RobotDx and like_keras read
  the descriptor without importing robot_models.
- sim2real `src/sim2real/hardware/simple.py` `KinematicConfig.settings()` and `claw_twin.py` `ClawTwinConfig` declare no
  servo setting (no `cap_nm`): they fail `settings`. `camera_twin.py` `_CameraTwin.capture()` returns a `FiducialArray`, not
  an `Image`: it is a detector camera, and fails `read` / `camera_info` as an rgb camera.
- hyper_rgb `calib/twin_adapter.py` `TwinCamera` has no lens model, so no `CameraInfo`; its setters clamp instead of refuse.
