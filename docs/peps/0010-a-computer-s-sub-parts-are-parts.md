---
type: decision
id: "0010"
title: "A computer's sub-parts are parts, each with its own contract and page; COMPUTE keeps only the machine itself"
package: robot_models
status: accepted
date: 2026-12-10
decided_by: Zach
supersedes: "[[0007-page-described-as-data]]"
superseded_by:
related: ["[[0005-part-outsides]]", "[[0007-page-described-as-data]]", "[[Decisions/robot_msgs/0004-device-addresses-are-a-sum-type-over-transports|robot_msgs 0004]]", "[[Decisions/io-diagnostics/0005-robotdx-draws-every-part-s-page-from-its|io-diagnostics 0005]]"]
tags: [decision]
---

# 0010 · A computer's sub-parts are parts, each with its own contract and page; COMPUTE keeps only the machine itself

Supersedes PEP 0007 §Decision 6 and 7 (COMPUTE's state as a tree of its insides, `Children` sub-pages). The rest of 0007
(the page as data, the vocabulary, `page_problems`) stands.

## Context
Zach, 2026-12-10, the same day PEP 0007 landed: *"the computer driver should basically just work like any of the other
drivers. the computer is a part just like any of the other parts. and really the computer also has its sub parts, RAM,
GPU, etc each of these are actually their own Part. with their own page and everything. please make sure we are building
this accordingly..."*

0007 had made the computer a special case: one `ComputerState` embedding a `CpuState`, a `MemoryState` and tuples of GPUs,
fans, disks, network interfaces and USB buses, drawn as `Children` sub-pages; the driver faked the host as
`Ethernet(host=...)`; RobotDx grew a second `usb1` row (the OS bus and a COMPUTE "USB bus" part).

## Options
1. **Keep the tree** (0007). Lost: a GPU is not a part, so it has no driver address, no conformance row, no page of its own
   outside the computer's; the computer is the only part type that nests.
2. **One contract per sub-part type, the computer keeps the machine's own readings** (chosen).
3. **One generic `HostComponent` contract with a `kind` field.** Lost: every viewer would switch on `kind`, which is a part
   type in disguise; a GPU page and a fan page share nothing.

## Decision
- `interfaces.computer_parts`: `CPU` (`CpuState`), `MEMORY` (`MemoryState`), `GPU` (`GpuState`), `FAN` (`FanState`),
  `DISK` (`DiskState`: a whole drive, never a partition) and `NETWORK_INTERFACE` (`NetworkInterfaceState`), keys `cpu`,
  `memory`, `gpu`, `fan`, `disk`, `network_interface`; `COMPUTER_PARTS` lists them. Each is read-only (no command, no
  identify; check_comms and reset of the reader), has a `header`, its own page (`interfaces.pages`) and an Ideal* reference
  (`IdealCpu`, `IdealMemory`, `IdealGpu`, `IdealFan`, `IdealDisk`, `IdealNetworkInterface`) that passes the conformance suite.
- `COMPUTE` keeps what no single part owns: `ComputerState(name, board, uptime, load_average, clock, filesystems,
  filesystem_total, filesystem_used, filesystem_free, header)`. The load average is the kernel's, over every processor; a
  filesystem is the operating system's and may span drives (the ZFS pool on /archive), so its usage is the computer's and
  a drive lists only the mount points on its partitions.
- The settings are the reader's own, the same one field everywhere (`ReaderSettings(sample_period)`), with a subclass per
  contract (`ComputerSettings`, `CpuSettings`, `MemorySettings`, `GpuSettings`, `FanSettings`, `DiskSettings`,
  `NetworkInterfaceSettings`). WHY not one shared type: a part's contract is told from its settings type (like_keras
  `contract_of`); seven contracts on one type would make that ambiguous.
- **No USB bus part.** A USB bus is not inside the computer the way a GPU is; it is the root of RobotDx's connection tree
  (`host/usb1`), which RobotDx already discovers. Its bandwidth is a status on that existing node (driver_computer), so
  there is one `usb1`, not two.
- **`Children` is deleted** from the page vocabulary, the checker and the docs: its one user was the computer. Nesting is
  RobotDx's connection tree, discovered (computer -> PCIe slot -> GPU, fan header -> fan, NVMe -> drive); contracts and
  pages never encode it. A page shows one part.
- Addresses (robot_msgs 0.30, PEP 0004 amendment): `Host`, `Pci`, `Block`, `NetworkInterface`, `Hwmon`, `Cpu`, `Memory`, so
  a driver's `discover()` returns the computer and one address per part, as driver_moteus returns an adapter and its bus.

## Consequences
- driver_computer answers seven contracts (one part object per discovered address) from one shared reader; RobotDx draws
  each part with its own page under the Computer and keeps the Computer's `Parts` roll-up of their health (RobotDx's, not a
  contract's); the data recorder gives each part its own tab.
- A recording made with 0007's `ComputerState` does not load as this one (fields moved): pre-stable, no migration.
- `interfaces.__init__` (peer-owned on 2026-12-10) does not yet export the new contracts or list them in `CONTRACTS`;
  import them from `robot_models.interfaces.computer_parts` until it does.
- Undo: revert the commit; the old tree and `Children` come back together.
