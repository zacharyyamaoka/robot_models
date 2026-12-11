---
type: decision
id: "0012"
title: "Every part type has one stock generic driver (an ideal firmware, no vendor) between the outside and inner contracts, and the Ideal parts are that driver over the M0 models"
package: robot_models
status: superseded
date: 2026-12-10
decided_by: Zach
supersedes:
superseded_by: "[[0014-the-outside-moved-to-robot-drivers]]"
related: ["[[0005-part-outsides]]", "[[0008-a-twin-copies-software-a-model-approximates-physics]]", "[[0009-which-types-have-an-outside]]", "[[0011-the-inner-seam-between-a-firmware-twin-and]]"]
tags: [decision]
---

# 0012 · Every part type has one stock generic driver (an ideal firmware, no vendor) between the outside and inner contracts, and the Ideal parts are that driver over the M0 models

- **Status:** accepted, 2026-12-10; its location (robot_models) superseded the same day by
  [[0014-the-outside-moved-to-robot-drivers]]: the generic driver and the Ideal parts live in robot_drivers.
- **Ask:** Zach, 2026-12-10: "that's why I feel you need almost like this ideal driver or something, no? A generic
  driver is what you need so that you can use it even without like a specific manufacturer's driver. Yeah, very
  important."
- **Ruler:** `tests/test_generic_driver.py`, frozen before the build (91e538c).

## Context

The burger ([[0008-a-twin-copies-software-a-model-approximates-physics]], [[0011-the-inner-seam-between-a-firmware-twin-and]]):
your code → OUTSIDE contract (SERVO, CAMERA_RGBD, [[0005-part-outsides]]) → DRIVER → the real device | its FIRMWARE
TWIN → INNER contract (JOINT_MODEL: `JointCommand` effort in, `JointState` out; CAMERA_MODEL: `CameraCommand` in,
`RgbdFrame` out) → a robot_models MODEL. Every vendor driver (driver_moteus, driver_realsense, ...) fills the middle
with its own firmware twin. Without a vendor there was no middle: `interfaces/ideal.py`'s Ideal* parts went straight
from the outside to a model as "perfect tracking", so a part with no manufacturer's driver (or a new type) had nothing
to run behind its outside, and no stock firmware for a vendor driver to start from.

## Options

1. **Keep the Ideal* parts separate, add a generic driver beside them.** Lost: two stock implementations per type that
   can drift; the conformance rows, the docs generator and every replay read the Ideal* parts, so the generic driver
   would be the one nobody runs.
2. **Ideal* = the generic driver over the M0 model (chosen).** One stock driver per type in robot_models; the ideal
   part is that driver with its ideal loop over the M0 rung, so every existing row now exercises the generic driver.
3. **A generic driver in each driver package.** Lost: the textbook firmware (a PD loop, a settings table, a watchdog,
   an exposure table) is the same everywhere, which is exactly what got copied three times before the shared rulers
   (PEP 0008); and a part with no vendor package would have no driver at all.

## Decision

`robot_models.interfaces.generic`: `GenericServo(name, *, model, period_s, loop, max_effort, max_velocity,
watchdog_timeout, effort_limit, velocity_limit)` answers SERVO and pushes on any JOINT_MODEL part only through its
contract (`JointCommand(mode="effort")` in, `JointState` read; never the float fast path). Its firmware is a pure core
over a frozen `FirmwareState` (`latch`, `sense`, `configure`, `step(state, command | None, dt) -> (state, effort)`) and a
thin shell that runs it once per model tick; `tick()` advances the board without a new command. The loop is `PdLoop`
(kp, kd + feedforward; a ServoCommand's stiffness / damping replace the gains) or `IdealLoop(inertia)`. Settings:
max_effort clamps every push, max_velocity rate-limits the setpoint, watchdog_timeout trips to zero effort and says so in
`diagnostics()` (warn, `WatchdogTimeout`); a configure above the limits is refused (ValueError), never clamped.
`GenericCamera(name, *, model, kind)` answers CAMERA_RGB / CAMERA_RGBD over any CAMERA_MODEL part: its settings table is
exposure_time / gain (refused above their maxima; frame_rate fixed), each read commands one frame and develops it (rgb8
colour; depth passes through, so exposure never moves it). `IdealServo` = `GenericServo` with `IdealLoop` over the
servo ladder rung's joint (M0 by default) and no watchdog; `IdealCamera` = `GenericCamera` over the rung's pinhole lens
looking at `IdealScene`, adding only the test card's colour mapping and hyperspectral cube. Names, constructor
signatures and numbers are unchanged. `robot_models.interfaces.generic_spec` (`SERVO_SPEC`, `CAMERA_SPEC`) lets the
shared `DriverRulers` (outside and inner) run on both.

## Consequences

- A part with no manufacturer's driver runs behind its outside today: give `GenericServo` / `GenericCamera` its model.
- A vendor driver is this driver with the vendor's firmware copied in (its settings keys, clamps, mode machine,
  faults); its rulers are the same `DriverRulers`.
- `IdealServo` kept its exact numbers because its loop is the same inverse dynamics, now expressed as the generic
  firmware's `IdealLoop`; it never clamps effort (an ideal drive never needs it) and has no watchdog
  (`watchdog_timeout` reads as unsupported), so its settings and conformance rows are unchanged. `IdealCamera`'s frames
  are byte-identical through the CAMERA_MODEL part's float32 colour (tests/test_ideal_twins_step_models.py,
  tests/test_camera_model.py).
- `configure` on the generic parts also takes a plain mapping (`{"max_effort": 0.2}`); an unknown field is a TypeError,
  as for any non-settings value.
- Not done: snapping a setting to a device grid (a snapped value would not read back as set, which PEP 0005's configure
  refuses); the generic gripper, conveyor and encoder (the same pattern; the Ideal* ones still step their rungs directly).
- Evidence: tests/test_generic_driver.py (acceptance), tests/test_generic_driver_core.py (the pure core, the settings
  table, `DriverRulers` on both specs).
