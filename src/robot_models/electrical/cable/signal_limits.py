"""The cited cable-length limit of each signal kind. Power, motor-phase and thermistor cables have none here: their
length is limited by voltage drop and heat (Cable.voltage_drop, robot_thermal_performance.wire_thermal)."""

from __future__ import annotations

from robot_models.electrical.cable.signal_limit import SignalLimit

# TI SLLA270 (Jan 2008) Table 1, "Suggested Cable Length vs Signaling Rate". For CAN FD this is the ARBITRATION
# (nominal) rate: the bus round trip must settle within an arbitration bit; the faster data phase is sampled with
# transmitter delay compensation and adds no bus-length row of its own in this source.
CAN_BUS_LENGTH = SignalLimit(
    standard="CAN / CAN FD (arbitration rate)",
    source="TI SLLA270 Table 1",
    length_by_bit_rate=((1.0e6, 40.0), (0.5e6, 100.0), (0.25e6, 200.0), (0.1e6, 500.0), (0.05e6, 1000.0)),
)
# USB 2.0 specification: the full- and high-speed cable's propagation-delay budget limits a cable to 5 m.
USB2_CABLE_LENGTH = SignalLimit(standard="USB 2.0", source="USB 2.0 specification, cable delay budget",
                                max_length=5.0)
# IEEE 802.3 Clause 25: 100BASE-TX over a twisted-pair link segment of up to 100 m.
ETHERNET_100BASE_TX_LENGTH = SignalLimit(standard="100BASE-TX", source="IEEE 802.3 Clause 25", max_length=100.0)

BY_KIND = {
    "can_fd_pair": CAN_BUS_LENGTH,
    "usb2": USB2_CABLE_LENGTH,
    "ethernet_100base_tx": ETHERNET_100BASE_TX_LENGTH,
}
