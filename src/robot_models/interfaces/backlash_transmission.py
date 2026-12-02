"""BacklashTransmission: a robot_msgs HardwareInterface seen through its gear gaps, in both directions.

    from robot_models.homing.types import BacklashModel
    from robot_models.interfaces.backlash_transmission import BacklashTransmission

    arm = BacklashTransmission(hw, {"w1": BacklashModel("B1", gap_rad=0.0044)}, band_nm=0.05, max_twist_speed_rad_s=0.1)
    state = arm.read()              # positions are LINK angles (the estimate); hw.read() would give motor angles
    arm.write(command)              # positions are link targets; the motors are aimed past them by the twist

Everything above it (a joint trajectory controller, a behaviour tree, hand-eye and kinematic calibration, touch-off)
works in link angles without knowing backlash exists. This is proposal 3 of Backlash Compensation in the Trajectory
Stack (2026-12-02), the pick Zach agreed to on Dec 2.

WHY at the hardware boundary (the proposals note): one model serves both directions in one place. LinuxCNC does the same:
it adds the correction to the motor command and subtracts it from the feedback. ros2_control's transmissions are the
same seam, stateless; this one remembers one `MeshState` per joint.

WHY a wrapper and not a change to robot_msgs: the HardwareInterface contract stays as it is, and the wrapper runs over
any backend (MuJoCo twins, the analytical twin, the real boards). robot_models imports robot_msgs only; the hardware
interface is passed in, as with `interfaces.adapters`.

Rules:
- `read()`: for each modelled joint, ``position`` is `estimate_step`'s link estimate from the backend's position and
  effort (``estimate=False``: unchanged). Velocity, effort, truth and every other field pass through untouched.
- `write(command, defines)`: for each modelled joint with a finite position, ``position`` becomes `compensate_step`'s
  motor command, with ``dt_s`` the interface's ``period_s`` (``compensate=False``: unchanged). Every other field passes
  through untouched.
- The torque that picks the face, ``torque_from``:
  - ``"command_or_measured"`` (default): the command's ``feedforward_effort`` when it is finite and beyond the band,
    else the last measured effort;
  - ``"command"``: the feedforward only;
  - ``"measured"``: the measured effort only.
  When there is none, the torque is 0 (inside the band: hold the face).
- Joints not in ``models``, and B0 models, pass through both ways.
- Every other attribute (``joint_names``, ``period_s``, ``simulated``, ``status()``, ``close()``, …) is the wrapped
  interface's.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from typing import Any

import numpy as np
from robot_msgs.control import ServoCommand, ServoState

from robot_models.actuators.servo.gearbox.backlash import compensate_step, estimate_step
from robot_models.actuators.servo.gearbox.mesh_state import MeshState
from robot_models.homing.types import BacklashModel

TORQUE_SOURCES: tuple[str, ...] = ("command_or_measured", "command", "measured")


class BacklashTransmission:
    """A hardware interface whose positions are link angles: the motor encoders corrected on the way up, the motor
    commands aimed past the gear gap on the way down."""

    def __init__(
        self,
        hw: Any,
        models: Mapping[str, BacklashModel],
        *,
        band_nm: float | Mapping[str, float] = 0.05,
        max_twist_speed_rad_s: float | Mapping[str, float] = 0.1,
        estimate: bool = True,
        compensate: bool = True,
        torque_from: str = "command_or_measured",
    ) -> None:
        if torque_from not in TORQUE_SOURCES:
            raise ValueError(f"torque_from must be one of {TORQUE_SOURCES}, not {torque_from!r}")
        self._hw = hw
        self._models = dict(models)
        self._band_nm = band_nm
        self._max_twist_speed_rad_s = max_twist_speed_rad_s
        self._estimate = estimate
        self._compensate = compensate
        self._torque_from = torque_from
        self._mesh: dict[str, MeshState] = {name: MeshState() for name in self._models}
        self._motor_rad: dict[str, float] = {}
        self._measured_nm: dict[str, float] = {}

    def __getattr__(self, name: str) -> Any:
        # WHY guard "_": copy/pickle probe before __init__ ran, and self._hw would recurse.
        if name.startswith("_"):
            raise AttributeError(name)
        return getattr(self._hw, name)

    def _per_joint(self, setting: float | Mapping[str, float], name: str) -> float:
        return setting[name] if isinstance(setting, Mapping) else setting

    def _torque_nm(self, name: str, command_effort_nm: float | None) -> float:
        measured_nm = self._measured_nm.get(name, 0.0)
        has_command = command_effort_nm is not None and math.isfinite(command_effort_nm)
        if self._torque_from == "command":
            return command_effort_nm if has_command else 0.0
        if self._torque_from == "measured":
            return measured_nm
        if has_command and abs(command_effort_nm) > self._per_joint(self._band_nm, name):
            return command_effort_nm
        return measured_nm

    def read(self) -> ServoState:
        """The wrapped interface's state with each modelled joint's position replaced by its link estimate."""
        state = self._hw.read()
        positions = np.array(state.position, dtype=float)
        for column, name in enumerate(state.name):
            if name not in self._models:
                continue
            motor_rad = float(state.position[column])
            effort_nm = 0.0 if state.effort is None else float(state.effort[column])
            self._motor_rad[name] = motor_rad
            self._measured_nm[name] = effort_nm
            if not self._estimate:
                continue
            self._mesh[name], positions[column] = estimate_step(
                self._models[name],
                self._mesh[name],
                motor_rad=motor_rad,
                torque_nm=effort_nm,
                band_nm=self._per_joint(self._band_nm, name),
            )
        return state.replace(position=positions)

    def write(self, command: ServoCommand, defines: Mapping[str, float] | None = None) -> Any:
        """Write ``command`` with each modelled joint's position aimed past the gear gap; returns what the wrapped
        interface's ``write`` returns."""
        if not self._compensate:
            return self._hw.write(command, defines)
        positions = np.array(command.position, dtype=float)
        for column, name in enumerate(command.name):
            if name not in self._models or not math.isfinite(positions[column]):
                continue
            feedforward = command.feedforward_effort
            self._mesh[name], positions[column] = compensate_step(
                self._models[name],
                self._mesh[name],
                link_target_rad=float(positions[column]),
                torque_nm=self._torque_nm(name, None if feedforward is None else float(feedforward[column])),
                band_nm=self._per_joint(self._band_nm, name),
                max_twist_speed_rad_s=self._per_joint(self._max_twist_speed_rad_s, name),
                dt_s=self._hw.period_s,
            )
        return self._hw.write(command.replace(position=positions), defines)

    @property
    def mesh(self) -> dict[str, MeshState]:
        """Each modelled joint's `MeshState` after the last read or write (a copy)."""
        return dict(self._mesh)

    @property
    def motor_positions(self) -> dict[str, float]:
        """Each modelled joint's raw motor angle from the last read: what the encoder said before the estimate."""
        return dict(self._motor_rad)
