"""The standard page of each part type, as data (the vocabulary is `interfaces.page`).

    from robot_models.interfaces import CAMERA_RGBD, COMPUTE, SERVO
    SERVO.page          # State, Command, Settings
    CAMERA_RGBD.page    # Stream, State, Settings
    COMPUTE.page        # Overview, CPU, Memory, GPUs, Fans, Disks, Network, Clock, USB

Each contract module attaches its page (`SERVO = Contract(..., page=SERVO_PAGE)`); this module holds them side by side so
a viewer author reads every page in one place. Field paths are the contract's message fields (tests check each exists).
WHY no imports of the contracts here: pages are plain data, and the contract modules import them.
"""

from __future__ import annotations

from robot_models.interfaces.page import (
    Children,
    CommandForm,
    Field,
    Link,
    Page,
    Plot,
    Section,
    SettingsForm,
    Stream,
    Values,
)

# ---------------------------------------------------------------------------------------------------- servo

SERVO_PAGE = Page("Servo", (
    Section("State", (
        Link(title="Joint", field="name", to="joint"),
        Plot(title="Motion", fields=(Field("position", "rad"), Field("velocity", "rad/s"))),
        Plot(title="Effort", fields=(Field("effort", "N.m"),)),
        Plot(title="Health", fields=(Field("temperature", "degC"), Field("voltage", "V"))),
        Values(title="Now", fields=(
            Field("position", "rad"), Field("velocity", "rad/s"), Field("effort", "N.m"), Field("temperature", "degC"),
            Field("voltage", "V"), Field("fault"), Field("seq"), Field("header.stamp", "s", "stamp"),
        )),
    )),
    # WHY generated from the command type (Zach, 2026-12-10: "the Command tab is generated from the contract's command
    # type"): no fields named, so every ServoCommand field gets a control; a part type may add a richer panel beside it.
    Section("Command", (CommandForm(title="Send a command"),)),
    Section("Settings", (SettingsForm(title="Settings"),)),
))

# ---------------------------------------------------------------------------------------------------- cameras

_CAMERA_STATE = Section("Frame", (
    Values(title="Frame", fields=(Field("header.stamp", "s", "stamp"), Field("header.frame_id", "", "frame"))),
))
_CAMERA_SETTINGS = Section("Settings", (SettingsForm(title="Settings"),))


def _camera_page(stream: Section) -> Page:
    # WHY one builder (Zach, 2026-11-29: "all cameras should look the same from the outside"): the three pages differ
    # only in the stream section, as the three contracts differ only in the frame `read()` returns.
    return Page("Camera", (stream, _CAMERA_STATE, _CAMERA_SETTINGS))


CAMERA_RGB_PAGE = _camera_page(Section("Stream", (
    Stream(title="Image", field="", show="image"),
    Values(title="Encoding", fields=(Field("encoding"),)),
)))

CAMERA_RGBD_PAGE = _camera_page(Section("Stream", (
    Stream(title="Colour", field="color", show="image"),
    Stream(title="Depth", field="depth", show="depth"),
    Values(title="Encoding", fields=(Field("color.encoding", "", "colour"), Field("depth.encoding", "", "depth"))),
)))

CAMERA_HYPERSPECTRAL_PAGE = _camera_page(Section("Stream", (
    Stream(title="Cube", field="", show="spectral"),
    Values(title="Bands", fields=(Field("wavelengths", "m"),)),
)))

# ---------------------------------------------------------------------------------------------------- computer

_GPU = Page("GPU", (Section("GPU", (
    Plot(title="Load", fields=(Field("load", "%"),)),
    Plot(title="Heat and power", fields=(Field("temperature", "degC"), Field("power", "W"))),
    Plot(title="Memory", fields=(Field("memory_used", "B", "used"),)),
    Plot(title="Fans", fields=(Field("fan_duty", "%", "fan duty"),)),
    Values(title="Now", fields=(
        Field("index"), Field("load", "%"), Field("memory_used", "B", "memory used"),
        Field("memory_total", "B", "memory total"), Field("temperature", "degC"), Field("power", "W"),
        Field("power_limit", "W", "power limit"), Field("clock", "Hz"), Field("memory_clock", "Hz", "memory clock"),
        Field("uuid"), Field("bus_id", "", "PCI bus"),
    )),
)),))

_FAN = Page("Fan", (Section("Fan", (
    Plot(title="Speed", fields=(Field("rpm", "rpm", "speed"),)),
    Plot(title="Drive", fields=(Field("duty", "%"),)),
    Values(title="Now", fields=(Field("rpm", "rpm", "speed"), Field("duty", "%"), Field("alarm"))),
)),))

_DISK = Page("Disk", (Section("Disk", (
    Plot(title="Space", fields=(Field("used", "B"), Field("free", "B"))),
    Plot(title="Traffic", fields=(Field("read_rate", "B/s", "read"), Field("write_rate", "B/s", "write"))),
    Values(title="Now", fields=(
        Field("mountpoint"), Field("filesystem"), Field("total", "B"), Field("used", "B"), Field("free", "B"),
        Field("temperature", "degC"),
    )),
)),))

_NETWORK = Page("Network interface", (Section("Network interface", (
    Plot(title="Traffic", fields=(Field("receive_rate", "B/s", "receive"), Field("send_rate", "B/s", "send"))),
    Values(title="Now", fields=(Field("up"), Field("link_speed", "bit/s", "link speed"))),
)),))

_USB_BUS = Page("USB bus", (Section("USB bus", (
    Plot(title="Claimed bandwidth", fields=(Field("claimed", "bit/s"),)),
    Values(title="Now", fields=(Field("speed", "bit/s"), Field("claimed", "bit/s"), Field("endpoints"))),
)),))

COMPUTE_PAGE = Page("Computer", (
    Section("Overview", (
        Values(title="Computer", fields=(
            Field("name", "", "host"), Field("uptime", "s"), Field("cpu.model", "", "CPU"),
            Field("cpu.logical_cores", "", "logical cores"), Field("cpu.physical_cores", "", "physical cores"),
            Field("memory.total", "B", "memory"),
        )),
    )),
    Section("CPU", (
        Plot(title="Load per core", fields=(Field("cpu.load", "%", "load"),)),
        Plot(title="Temperature", fields=(Field("cpu.temperature", "degC", "package"),)),
        Plot(title="Frequency per core", fields=(Field("cpu.frequency", "Hz", "frequency"),)),
        Plot(title="Load average", fields=(Field("cpu.load_average", "1", "1, 5, 15 min"),)),
    )),
    Section("Memory", (
        Plot(title="Memory", fields=(Field("memory.used", "B", "used"), Field("memory.swap_used", "B", "swap used"))),
        Values(title="Now", fields=(
            Field("memory.total", "B", "total"), Field("memory.used", "B", "used"),
            Field("memory.available", "B", "available"), Field("memory.swap_total", "B", "swap total"),
            Field("memory.swap_used", "B", "swap used"),
        )),
    )),
    Section("GPUs", (Children(title="GPUs", field="gpus", page=_GPU),)),
    Section("Fans", (Children(title="Fans", field="fans", page=_FAN),)),
    Section("Disks", (Children(title="Disks", field="disks", page=_DISK),)),
    Section("Network", (Children(title="Interfaces", field="networks", page=_NETWORK),)),
    Section("Clock", (
        Plot(title="Offset", fields=(Field("clock.offset", "s", "offset"),)),
        Values(title="Sync", fields=(
            Field("clock.source", "", "source"), Field("clock.synced", "", "synced"), Field("clock.offset", "s", "offset"),
            Field("clock.server", "", "server"),
        )),
    )),
    Section("USB", (Children(title="USB buses", field="usb_buses", page=_USB_BUS),)),
    # WHY no command section: the computer takes no command. The settings are the reader's own (sample period).
    Section("Settings", (SettingsForm(title="Reader settings"),)),
))

__all__ = ["CAMERA_HYPERSPECTRAL_PAGE", "CAMERA_RGBD_PAGE", "CAMERA_RGB_PAGE", "COMPUTE_PAGE", "SERVO_PAGE"]
