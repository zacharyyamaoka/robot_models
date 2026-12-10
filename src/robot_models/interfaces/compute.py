"""The host computer's outside: what it is doing (load, heat, memory, disks, network, clock, USB), read-only.

    from robot_models.interfaces import COMPUTE, ComputerSettings, IdealComputer
    computer = IdealComputer("bam-desktop")
    state = computer.read()                     # ComputerState: cpu, memory, gpus, fans, disks, networks, clock, usb_buses
    state.cpu.load                              # per logical core, %
    state.gpus[0].temperature                   # degC
    computer.configure(ComputerSettings(sample_period=0.5))

WHY a contract for the computer (robotparts PEP 0010 §5: "compute | none yet | as adapter (a load/temperature telemetry
contract)"): a robot's computer is one of its parts, its heat and load matter to a run, and RobotDx already reads it
(io-diagnostics plugins/computer). This is the same outside every part has, so a like_keras component wraps it unchanged.

Read-only: no `command()` and no physics. Its settings are the reader's own (how long load and rates are averaged over);
nothing here changes the computer. `reset` restarts the reader, never the computer. No `identify`: a computer has no
harmless way to show itself (RobotDx's rule, as an encoder).

The state is a tree, not a flat list: the computer holds its own insides (CPU, memory, each GPU, fan, disk, network
interface, clock, USB bus). WHY only its insides: what is plugged into it (the fdcanusb, the CAN boards) is RobotDx's
connection tree, from discovery, and never part of this state (Zach, 2026-12-10: the connection tree and the kinematic
tree stay apart; a page may link across, never merge them).

WHY robot_msgs `Msg` types: a like_keras component's ports need a wire layout (robotparts PEP 0010 §6,
`component.wire`), and like_keras' codec lays out any robot_msgs `Msg` made of numbers, strings, arrays, tuples and nested
messages. robot_msgs has no computer message yet; these are proposed for it (docs/peps/0007-page-described-as-data.md).

Units are SI with robot_msgs' conventions: bytes (B), bytes/s, bits/s for links and buses, Hz, W, s, degC (as ServoState),
% for load and duty (as psutil, NVML and hwmon report them), rpm for fan speed (as hwmon). A field a reader cannot read
on this host is None, never a made-up 0.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Protocol, runtime_checkable

import numpy as np
from robot_msgs import Msg
from robot_msgs.std import Header

from robot_models.interfaces.core import Contract, Part, Utility, finite_or_none
from robot_models.interfaces.pages import COMPUTE_PAGE

Array = np.ndarray


def _set(msg: object, name: str, value: object) -> None:
    object.__setattr__(msg, name, value)


def _array(owner: str, name: str, value: object, *, optional: bool = False) -> np.ndarray | None:
    if value is None:
        if optional:
            return None
        raise ValueError(f"{owner}.{name} is required")
    array = np.array(value, dtype=float, copy=True)
    if array.ndim != 1:
        raise ValueError(f"{owner}.{name} must be 1-D, got shape {array.shape}")
    array.setflags(write=False)
    return array


def _number(owner: str, name: str, value: object) -> float | None:
    if value is None:
        return None
    if isinstance(value, bool):
        raise TypeError(f"{owner}.{name} is a number, got a bool")
    number = float(value)  # type: ignore[arg-type]
    if math.isnan(number):
        raise ValueError(f"{owner}.{name} is NaN: write None when it is not measured")
    return number


def _numbers(msg: object, names: tuple[str, ...]) -> None:
    for name in names:
        _set(msg, name, _number(type(msg).__name__, name, getattr(msg, name)))


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class CpuState(Msg):
    """The processor.

    - `model`: as the OS names it (``"AMD Ryzen 9 7900X 12-Core Processor"``).
    - `load`: %, one per logical core, averaged over the settings' `sample_period`.
    - `frequency`: Hz, one per logical core (psutil `cpu_freq(percpu=True)`); None when not reported.
    - `temperature`: degC, the package (hwmon k10temp Tctl / coretemp Package); None when no sensor.
    - `load_average`: the 1, 5 and 15 min load averages (runnable tasks, a count).
    - `logical_cores`, `physical_cores`: counts; physical None when not reported.
    """

    model: str = ""
    load: Array
    frequency: Array | None = None
    temperature: float | None = None
    load_average: Array
    logical_cores: int
    physical_cores: int | None = None

    def __post_init__(self) -> None:
        _set(self, "load", _array("CpuState", "load", self.load))
        _set(self, "frequency", _array("CpuState", "frequency", self.frequency, optional=True))
        _set(self, "load_average", _array("CpuState", "load_average", self.load_average))
        _numbers(self, ("temperature",))
        if len(self.load_average) != 3:
            raise ValueError(f"CpuState.load_average is the 1, 5 and 15 min averages, got {len(self.load_average)} values")
        if self.logical_cores != len(self.load):
            raise ValueError(f"CpuState: {self.logical_cores} logical cores but {len(self.load)} loads")
        if self.frequency is not None and len(self.frequency) != len(self.load):
            raise ValueError(f"CpuState: {len(self.frequency)} frequencies for {len(self.load)} cores")


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class MemoryState(Msg):
    """RAM and swap, in bytes. `used` is total - available (what programs hold; the page cache is not counted)."""

    total: int
    available: int
    used: int
    swap_total: int = 0
    swap_used: int = 0


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class GpuState(Msg):
    """One graphics card (NVML, else nvidia-smi).

    - `name` (``"NVIDIA GeForce RTX 4080 SUPER"``), `index` as the driver numbers it, `uuid`, `bus_id` (PCI, lower case).
    - `load`: %, the share of time a kernel ran.
    - `memory_used`, `memory_total`: B.
    - `temperature`: degC. `power`, `power_limit`: W.
    - `fan_duty`: %, one per fan of the card (NVML reports a duty, not a speed).
    - `clock`, `memory_clock`: Hz (the SM clock and the memory clock).
    """

    name: str
    index: int = 0
    uuid: str = ""
    bus_id: str = ""
    load: float | None = None
    memory_used: int | None = None
    memory_total: int | None = None
    temperature: float | None = None
    power: float | None = None
    power_limit: float | None = None
    fan_duty: Array | None = None
    clock: float | None = None
    memory_clock: float | None = None

    def __post_init__(self) -> None:
        _numbers(self, ("load", "temperature", "power", "power_limit", "clock", "memory_clock"))
        _set(self, "fan_duty", _array("GpuState", "fan_duty", self.fan_duty, optional=True))


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class FanState(Msg):
    """One fan the board reports (hwmon `fanN_input` / `pwmN`).

    - `name`: the fan as a person reads it (``"CPU fan"``, or the chip and channel ``"it8689 fan2"``).
    - `rpm`: its speed; `duty`: %, the drive it is given (pwm / 255); each None when not reported.
    - `alarm`: the chip's own alarm flag, None when it has none.
    """

    name: str
    rpm: float | None = None
    duty: float | None = None
    alarm: bool | None = None

    def __post_init__(self) -> None:
        _numbers(self, ("rpm", "duty"))


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class DiskState(Msg):
    """One mounted filesystem (one row per device, as io-diagnostics' HD Usage).

    - `name`: the device (``"/dev/nvme0n1p2"``); `mountpoint`; `filesystem` (``"ext4"``).
    - `total`, `used`, `free`: B.
    - `read_rate`, `write_rate`: B/s over the last sample; None on the first read (a rate needs two).
    - `temperature`: degC (hwmon nvme), None when not reported.
    """

    name: str
    mountpoint: str
    filesystem: str = ""
    total: int
    used: int
    free: int
    read_rate: float | None = None
    write_rate: float | None = None
    temperature: float | None = None

    def __post_init__(self) -> None:
        _numbers(self, ("read_rate", "write_rate", "temperature"))


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class NetworkState(Msg):
    """One network interface.

    - `name` (``"enp5s0"``), `up`.
    - `link_speed`: bit/s the card linked at, None when it reports none.
    - `receive_rate`, `send_rate`: B/s over the last sample; None on the first read.
    """

    name: str
    up: bool
    link_speed: float | None = None
    receive_rate: float | None = None
    send_rate: float | None = None

    def __post_init__(self) -> None:
        _numbers(self, ("link_speed", "receive_rate", "send_rate"))


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class ClockState(Msg):
    """The system clock's sync. `source`: ``"chrony"``, ``"timedatectl"`` or ``""`` (none read); `synced`; `offset`: s,
    the clock minus the reference (chrony's "System time"); `server` it follows. Each None when the source does not say."""

    source: str = ""
    synced: bool | None = None
    offset: float | None = None
    server: str | None = None

    def __post_init__(self) -> None:
        _numbers(self, ("offset",))


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class UsbBusState(Msg):
    """One USB bus (a root hub): its `speed` (bit/s, None when unknown) and the periodic bandwidth its devices'
    interrupt and isochronous endpoints claim (`claimed`, bit/s, over `endpoints` endpoints). Bulk reserves nothing; a
    USB 3 figure is a lower bound (sysfs does not show SuperSpeed bursts)."""

    name: str
    speed: float | None = None
    claimed: float = 0.0
    endpoints: int = 0

    def __post_init__(self) -> None:
        _numbers(self, ("speed", "claimed"))


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class ComputerState(Msg):
    """One sample of the whole computer, taken at `header.stamp` (s). `name` is the host name, `uptime` s since boot."""

    name: str
    uptime: float
    cpu: CpuState
    memory: MemoryState
    gpus: tuple[GpuState, ...] = ()
    fans: tuple[FanState, ...] = ()
    disks: tuple[DiskState, ...] = ()
    networks: tuple[NetworkState, ...] = ()
    clock: ClockState = field(default_factory=ClockState)
    usb_buses: tuple[UsbBusState, ...] = ()
    header: Header = field(default_factory=Header)

    def __post_init__(self) -> None:
        _numbers(self, ("uptime",))
        for name, kind in (("cpu", CpuState), ("memory", MemoryState), ("clock", ClockState), ("header", Header)):
            if not isinstance(getattr(self, name), kind):
                raise TypeError(f"ComputerState.{name} must be a {kind.__name__}, got {type(getattr(self, name)).__name__}")
        for name, kind in (("gpus", GpuState), ("fans", FanState), ("disks", DiskState), ("networks", NetworkState),
                           ("usb_buses", UsbBusState)):
            items = tuple(getattr(self, name))
            wrong = [type(item).__name__ for item in items if not isinstance(item, kind)]
            if wrong:
                raise TypeError(f"ComputerState.{name} holds {kind.__name__}s only, got {wrong}")
            names = [item.name for item in items]
            repeated = sorted({n for n in names if names.count(n) > 1})
            if repeated:
                raise ValueError(f"ComputerState.{name}: names repeat: {repeated}")
            _set(self, name, items)


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class ComputerSettings(Msg):
    """The reader's settings; nothing here changes the computer. `None` is "not supported" (a read) or "leave as is" (a
    configure).

    - `sample_period`: s, the window CPU load and disk / network rates are averaged over (psutil's interval).
    """

    sample_period: float | None = None
    header: Header = field(default_factory=Header)

    def __post_init__(self) -> None:
        _set(self, "sample_period", finite_or_none("ComputerSettings", "sample_period", self.sample_period, positive=True))


@runtime_checkable
class Computer(Part, Protocol):
    def read(self) -> ComputerState: ...

    def settings(self) -> ComputerSettings: ...

    def configure(self, changes: ComputerSettings) -> ComputerSettings: ...


CHECK_COMMS = Utility("check_comms", "Check communication", "read the computer once and report how fast it answered",
                      "query")
RESET = Utility("reset", "Reset…", "restart the reader: its settings return to the stored ones (the computer is not "
                "restarted)", "interrupts")
UTILITIES = (CHECK_COMMS, RESET)

COMPUTE = Contract("compute", Computer, ComputerSettings, ComputerState, None, ("check_comms", "reset"), page=COMPUTE_PAGE)

__all__ = [
    "COMPUTE", "ClockState", "Computer", "ComputerSettings", "ComputerState", "CpuState", "DiskState", "FanState",
    "GpuState", "MemoryState", "NetworkState", "UTILITIES", "UsbBusState",
]
