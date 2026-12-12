---
type: decision
id: "0016"
title: "A part's standard utilities are PartBase methods, and the outside's reset is reboot"
package: robot-models-lib
status: proposed
date: 2026-12-11
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0014-the-outside-moved-to-robot-drivers]]", "[[Decisions/robot_drivers/0008-the-protocol-is-the-contract-servodriver-style-protocols|robot_drivers 0008]]"]
tags: [decision]
---

# 0016 · A part's standard utilities are `PartBase` methods, and the outside's `reset` is `reboot`

- **Status:** proposed, 2026-12-11, on branch `lane/partbase-utility-methods`, paired with robot_drivers'
  `lane/api-protocol-is-contract` (robot_drivers PEP 0008). Not merged until Zach picks proposal B.

## Context

robot_drivers PEP 0008 makes each standard utility a method on the driver type's protocol (Zach, 2026-12-11: utilities
are real methods on the protocol, not a `utilities=` argument). A runtime-checkable protocol then requires
`check_comms()` / `reset()` / `identify()` of every driver, and every driver in every `driver_*` repo subclasses
`PartBase` directly: driver_moteus' parts failed their own conformance surface check (18 tests) on that branch.

A public `reset()` would also collide: on the inner-model seam `reset()` already means "back to the built sim state"
(`signatures.InnerModel.reset`, the stepped models' `reset`). RobotDx's action vocabulary
(io-monitor docs/actions-vocabulary-v0.1.md) names the device restart `reboot` ("Reboot…", restart the device) and keeps
`reset` for its own recovery ladder.

## Options

- **A mixin in robot_drivers each driver adds** (`UtilityCalls`). Lost: every driver_* repo needs an edit before it
  conforms again; the base all of them share is the one place to say it once.
- **Drop the utility methods from the protocol** (runtime check by name only). Lost: Zach asked for them as methods.
- **Public `reset()` on PartBase.** Lost: the name means a sim-state reset on the inner seam.
- **`check_comms()`, `reboot()`, `identify()` on PartBase, each `run(name)`** (chosen).

## Decision

- `interfaces/base.py` `PartBase` gets `check_comms()`, `reboot()`, `identify()`, each `return self.run(name)`, so a
  method call takes the one path RobotDx and the components use (failure is the result, a closed part refuses, a reboot
  reopens it).
- The outside's standard utility `reset` is `reboot` (`STANDARD_TITLES["reboot"] = "Reboot…"`). `run("reset")` on a
  part offering `reboot` runs it with a DeprecationWarning; `run("reboot")` on a part still offering `reset` runs that.
  `_reboot()` defaults to `_reset()`, so every existing implementation keeps working unchanged.
- The inner models keep `reset` ("back to how it was built"); both names reopen a closed part.

## Consequences

- Every PartBase driver satisfies a protocol that declares the three methods, with no downstream edit.
- `reset` and `reboot` coexist as names for a while: outsides move to `reboot` (robot_drivers' contracts did), inner
  models keep `reset`. Drop the alias once no outside offers `reset`.
- Evidence: `tests/test_partbase_utility_methods.py`; driver_moteus' full suite on both branches.
