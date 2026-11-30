"""The generic FOC drive board: a 1 kHz current loop, 1 ms command latency, on a 24 V bus."""

from __future__ import annotations

from robot_models.generic.default import Default
from robot_models.generic.by_type import chosen, zero_wear

DEFAULTS = {
    "command_latency": chosen(0.001, "one 1 kHz control cycle", 0.0, 0.1, range_basis="physical",
                              range_why="a delay is never negative"),
    "current_loop_bandwidth": chosen(1000.0, "a common FOC current-loop bandwidth", 10.0, 50000.0),
    "torque_scale": Default(1.0, "chosen", "the drive delivers what it is told", 0.3, 1.5, "chosen",
                            "a drive more than 50 % off its command is broken, not miscalibrated"),
    "voltage_available": chosen(13.9, "24 V bus × 1/√3, space-vector modulation's phase limit", 0.5, 1000.0),
    "board_thermal_resistance": chosen(5.0, "a small board in still air", 0.01, 200.0),
    "board_thermal_time_constant": chosen(120.0, "two minutes to settle", 1.0, 1e5),
    "board_thermal_growth": zero_wear("K/W per hour"),
}
