"""The generic gripper: a parallel two-finger gripper, 85 mm stroke, 50 N per pad, TCP 150 mm off the flange."""

from __future__ import annotations

from robot_models.generic.by_type import chosen, zero_wear

DEFAULTS = {
    "tcp_offset": chosen(((0.0, 0.0, 0.15), (0.0, 0.0, 0.0)), "150 mm along the flange axis"),
    "finger_width_map": chosen({0.0: 0.085, 1.0: 0.0}, "command 0 open at 85 mm, 1 closed, linear between",
                               0.0, 1.0),
    "grip_force_map": chosen({0.0: 0.0, 1.0: 50.0}, "50 N per pad at full command, linear", 0.0, 2000.0),
    "contact_friction": chosen(0.8, "rubber pads on dry packaging", 0.05, 2.0),
    "contact_friction_change": zero_wear("per grasp cycle"),
}
