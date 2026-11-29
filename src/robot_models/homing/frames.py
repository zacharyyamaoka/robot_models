"""Compare recorded joint frames and return updated configuration values."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from robot_msgs.robot import ObservedState, RobotConfig
    from robot_msgs.sensor import JointState


# The framecheck donor measures encoder agreement to 1 mrad at rest. Without
# an encoder, or while moving, it uses 20 mrad for settling and encoder lag.
_ENCODER_TOLERANCE_RAD = 0.001
_POSITION_TOLERANCE_RAD = 0.020
_REST_SPEED_RAD_S = 0.05
_TURN_KEY = "rotor_turn_rad/"
_PHASE_KEY = "rotor_rev/"


@dataclass(frozen=True)
class FrameVerdict:
    """Whether the comparison found a joint-frame change, with its reason."""

    ok: bool
    detail: str


def frame_check(config: RobotConfig, last_verified: ObservedState | None) -> FrameVerdict:
    """Compare the config's ``frame`` reading with a previously verified joint state.

    A caller supplies the two readings for the same robot. Rotor metadata is
    keyed by joint name and the configured period is in output radians. With
    no reference, there is no comparison to refuse or evidence to certify.
    """
    from robot_msgs.sensor import JointState

    if last_verified is None:
        return FrameVerdict(True, "no recorded frame to compare")

    current = config.components.get("frame")
    reference = last_verified.joints
    if not isinstance(current, JointState):
        return FrameVerdict(False, "missing current JointState in the 'frame' component")

    for joint, servo in config.joints.joints.items():
        if not last_verified.homed.get(joint, False):
            return FrameVerdict(False, f"{joint}: no verified frame reference")
        if current.header.stamp < reference.header.stamp:
            return FrameVerdict(False, f"{joint}: current reading is older than its verified reference")
        current_frame = current.header.frame_id
        reference_frame = reference.header.frame_id
        if current_frame and reference_frame and current_frame != reference_frame:
            return FrameVerdict(False, f"{joint}: reading frame {current_frame!r} differs from {reference_frame!r}")
        try:
            displacement = current.position_of(joint) - reference.position_of(joint)
        except KeyError:
            return FrameVerdict(False, f"{joint}: missing position in the frame readings")
        try:
            period = _number(config.header.meta[f"{_TURN_KEY}{joint}"])
        except (KeyError, ValueError):
            return FrameVerdict(False, f"{joint}: missing or invalid output radians per rotor turn")
        if period <= 0.0:
            return FrameVerdict(False, f"{joint}: output radians per rotor turn must be positive")

        phase_key = f"{_PHASE_KEY}{joint}"
        using_rotor = phase_key in current.header.meta and phase_key in reference.header.meta
        tolerance = _POSITION_TOLERANCE_RAD
        if using_rotor:
            try:
                phase_now = _number(current.header.meta[phase_key]) % 1.0
                phase_then = _number(reference.header.meta[phase_key]) % 1.0
            except ValueError:
                return FrameVerdict(False, f"{joint}: invalid rotor phase")
            # WHY subtract signed, shortest rotor travel: a phase wrap during
            # ordinary small joint motion must not look like a whole-turn re-latch.
            phase_travel = (phase_now - phase_then + 0.5) % 1.0 - 0.5
            displacement -= servo.sign * phase_travel * period
            if _at_rest(current, joint) and _at_rest(reference, joint):
                tolerance = _ENCODER_TOLERANCE_RAD

        turns = displacement / period
        if not math.isfinite(turns):
            return FrameVerdict(False, f"{joint}: unreadable joint-frame displacement")
        nearest_turn = round(turns)
        if abs(displacement - nearest_turn * period) <= tolerance:
            if nearest_turn:
                return FrameVerdict(False, f"{joint}: reading shifted by {nearest_turn:+d} whole rotor turn(s)")
        elif using_rotor:
            return FrameVerdict(False, f"{joint}: rotor evidence indicates a {turns:+.3f}-turn frame shift")

    return FrameVerdict(True, "no joint-frame shift detected")


def carry_frame(config: RobotConfig, rest: JointState) -> RobotConfig:
    """Copy in the final rest reading from a session the caller verified as continuous."""
    return config.with_components(frame=rest)


def shift_zero(config: RobotConfig, joint: str, delta: float) -> RobotConfig:
    """At the same board position, make the named joint read ``delta`` higher."""
    offset = config.joints.joints[joint].offset_rad
    return config.with_zero({joint: offset + delta})


def _number(value: str) -> float:
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"expected a finite number, got {value!r}")
    return number


def _at_rest(state: JointState, joint: str) -> bool:
    return state.velocity is None or abs(state.velocity[state.index_of(joint)]) <= _REST_SPEED_RAD_S


__all__ = ["FrameVerdict", "frame_check", "carry_frame", "shift_zero"]
