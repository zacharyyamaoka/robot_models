---
type: decision
id: "0007"
title: "Each contract describes its page as data beside it; viewers draw it. The host computer gets a read-only COMPUTE contract"
package: robot_models
status: accepted
date: 2026-12-10
superseded_by: "[[0010-a-computer-s-sub-parts-are-parts]]"
tags: [decision]
related: ["[[0005-part-outsides]]", "[[Decisions/robotparts/0010-part-as-component|robotparts 0010]]"]
---

# PEP 0007: Each contract describes its page as data; viewers draw it. COMPUTE for the host computer

- **Status:** accepted, 2026-12-10. Decision 6 and 7 (COMPUTE as a tree, `Children`) superseded the same day by
  [PEP 0010](0010-a-computer-s-sub-parts-are-parts.md): each sub-part is a part with its own contract and page.
- **Ask:** Zach, 2026-12-10 (architecture session, settled): "describe the page, don't draw it". robot_models stays
  numpy-only; each contract carries a small page description as data; each viewer (RobotDx's web page, a Rerun
  blueprint, a Foxglove layout) turns that one description into its own form. Custom panels (the OBSBOT gimbal pad) are
  added on top by a part, never replace the standard page. The RobotDx Command tab is generated from the contract's
  command type.
- **Ownership (Zach, same day):** what data exists = the driver, through the contract's message types; what the page
  looks like = the contract type, once per type (every servo gets the same page); how things nest (computer -> USB ->
  fdcanusb -> CAN -> board) = RobotDx's connection tree, from discovery. The connection tree and the kinematic tree stay
  apart; a page may *link* across them, never merge them.
- **COMPUTE gap:** robotparts PEP 0010 §5, "compute | none yet | as adapter (a load/temperature telemetry contract)".

## Options

1. **Each viewer hand-writes a page per type** (today: RobotDx's plugins, Rerun scripts). Lost: N viewers x M types,
   and they drift; a new servo field shows up in one viewer and not the next.
2. **robot_models draws the page** (ships a Rerun blueprint or HTML). Lost: breaks the numpy-only core
   (docs/peps/0005, "dependency-free runtime cores") and binds the contract to one viewer.
3. **The page as data beside the contract** (chosen): a small frozen-dataclass vocabulary, one page per type, field
   names checked against the contract's message types; each viewer renders it.

## Decision

1. `robot_models.interfaces.page`: `Page(title, sections)` -> `Section(title, panels)` -> panels:
   `Values`, `Plot` (every field has a unit), `Stream` (`show`: image | depth | spectral), `Children` (a tuple field of
   sub-devices, each with its own sub-page relative to the item type, told apart by `name_field`), `Link` (a field
   naming a kinematic-tree node, `to="joint"`), `SettingsForm`, `CommandForm` (all fields of the type when none are
   named: the Command tab is generated from the command type), `Custom` (a part's own viewer plugin). Each panel
   carries `source` (state | command | settings: the contract's `read_type`, `command_type`, `settings_type`) and its
   RobotDx `side_effect` (query for display panels, changes for settings, moves for commands).
2. Fields are dotted paths on the contract's **message types**, never on protocol calls (`read()`, `configure()`): a
   viewer binds a recording as easily as a live part.
3. `page_problems(contract, page=None)` lists every problem: a missing field, a path through a list, a plotted
   non-number, a stream of the wrong type, a command form on a sensor, a contract without a page. Never silent.
   `check_page` raises. Tests plant each failure (`tests/test_pages.py`).
4. `Contract.page` is a new field (default None). The standard pages live together in `interfaces.pages` and are
   attached by each contract module: `SERVO.page`, `CAMERA_RGB/RGBD/HYPERSPECTRAL.page` (they differ only in the stream
   section), `COMPUTE.page`. Gripper, conveyor and encoder have none yet (reported as such).
5. `Page.add(*sections)` returns a new page with a part's sections after the standard ones: never in their place.
6. **COMPUTE** (`interfaces.compute`): read-only (no command, no identify; utilities check_comms and reset, where reset
   restarts the reader, never the computer). Its state is a tree of robot_msgs `Msg` types:
   `ComputerState(name, uptime, cpu: CpuState, memory: MemoryState, gpus, fans, disks, networks, clock: ClockState,
   usb_buses, header)`, the tuples of `GpuState`, `FanState`, `DiskState`, `NetworkState`, `UsbBusState`. Fields follow
   io-diagnostics' computer plugin (psutil, hwmon, NVML -> nvidia-smi, chrony, disks, net, USB sysfs). Settings:
   `ComputerSettings(sample_period)`, the reader's own. `IdealComputer` is its M0 reference and passes the conformance
   suite (n/a: camera_info, command, identify, encoder_zero).
7. Only the computer's own insides are its children. What is plugged into it is RobotDx's connection tree.

## Consequences

- A viewer is one renderer per panel kind, not one page per type. Downstream lanes: a RobotDx renderer, a Rerun
  blueprint renderer, and `driver_computer` answering COMPUTE from psutil / hwmon / NVML.
- Units in the page are the stored unit; a viewer converts at its display edge (angles to degrees for Zach).
- COMPUTE's messages are `Msg` subclasses living in robot_models (type names `robot_models.interfaces.compute/...`), so
  like_keras' codec lays them out (`wire_gap` is None for state and settings). **Stock change proposed:** move them to
  robot_msgs (`robot_msgs.system` or `std`), as PEP 0005 proposes for `RgbdFrame` / `SpectralFrame`; the type names
  change then, so a recording made before the move needs a rename.
- Not here: board temperatures beyond CPU/disk (hwmon chipset, VRM), per-process tables (io-diagnostics' Processes tab),
  pages for gripper, conveyor, encoder.

**Undo:** revert this record's commits; `Contract.page` defaults to None, so nothing else reads it yet.
