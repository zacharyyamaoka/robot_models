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

from collections.abc import Mapping
from typing import Any

from robot_msgs.control import ServoCommand, ServoState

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
        raise NotImplementedError

    def read(self) -> ServoState:
        """The wrapped interface's state with each modelled joint's position replaced by its link estimate."""
        raise NotImplementedError

    def write(self, command: ServoCommand, defines: Mapping[str, float] | None = None) -> Any:
        """Write ``command`` with each modelled joint's position aimed past the gear gap; returns what the wrapped
        interface's ``write`` returns."""
        raise NotImplementedError

    @property
    def mesh(self) -> dict[str, MeshState]:
        """Each modelled joint's `MeshState` after the last read or write (a copy)."""
        raise NotImplementedError

    @property
    def motor_positions(self) -> dict[str, float]:
        """Each modelled joint's raw motor angle from the last read: what the encoder said before the estimate."""
        raise NotImplementedError
