"""Time one twin tick across the inner seam: the float JointModel vs the JOINT_MODEL contract (docs/peps/0011).

    cd ~/bam_ws/src/core/robot_models && uv run --extra test python tools/bench_inner_seam.py

Per model (rigid, the M2 servo rung, a MuJoCo hinge) four ways to push one tick and see where the joint is:

- ``float model``: ``model.step(torque, dt)`` then ``model.position_rad`` / ``velocity_rad_s`` (the bare protocol);
- ``part.step (fast path)``: the same through the part, on its clock (``part.step(torque, dt)``, ``part.position_rad``);
- ``command + read``: a new robot_msgs ``JointCommand`` each tick, ``part.command(...)``, then ``part.read()``
  (a ``JointState``): the contract as a twin would use it, torque changing every tick;
- ``command only``: the same without the read (a twin that reads every N ticks).

And one camera frame at 640 x 480 of the IdealScene: ``model.render(scene, settings)`` (the float path) vs
``part.command(CameraCommand(...))`` + ``part.read()`` (an RgbdFrame of float32 Images).

Prints microseconds per tick as CPU time (``time.thread_time``) and wall time (``time.perf_counter``), each the median
of REPEATS runs of TICKS ticks, and the 1-minute load average before and after. WHY both (driver_obsbot, 2026-12-10): on
a machine at load 50-150 wall time measures the other agents as much as this code; CPU time is what a speed claim
stands on, wall time what a twin actually waits.
"""

from __future__ import annotations

import os
import statistics
import time

from robot_msgs.control import JointCommand

from robot_models.actuators.servo.joint_models import joint_model_of
from robot_models.interfaces.joint_model import joint_model_part
from robot_models.joint_model import RigidJointModel

TICKS = int(os.environ.get("BENCH_TICKS", "10000"))
REPEATS = int(os.environ.get("BENCH_REPEATS", "5"))
PERIOD_S = 0.001
HINGE = """<mujoco><option timestep="0.001"/><worldbody><body name="link"><joint name="hinge" type="hinge" axis="0 0 1"/>
           <geom type="box" size="0.1 0.02 0.02" pos="0.1 0 0" mass="1"/></body></worldbody></mujoco>"""


def models():
    yield "rigid", RigidJointModel
    yield "servo M2.coulomb_viscous", lambda: joint_model_of(
        "M2.coulomb_viscous", parameters={"coulomb_friction": 0.05, "viscous_friction": 0.01})
    try:
        from robot_models.mujoco_world import MujocoWorld
    except ImportError:
        return
    yield "mujoco hinge", lambda: MujocoWorld.from_xml(HINGE).joint("hinge")


def torque_at(tick: int) -> float:
    return 0.2 if tick % 200 < 100 else -0.2  # WHY a square wave: the joint stays near home and the effort changes


def float_model(model, ticks: int) -> None:
    for tick in range(ticks):
        model.step(torque_at(tick), PERIOD_S)
        model.position_rad, model.velocity_rad_s  # noqa: B018  what the twin's loop reads


def part_fast_path(part, ticks: int) -> None:
    for tick in range(ticks):
        part.step(torque_at(tick), PERIOD_S)
        part.position_rad, part.velocity_rad_s  # noqa: B018


def command_and_read(part, ticks: int) -> None:
    name = part.name
    for tick in range(ticks):
        part.command(JointCommand(joint=name, mode="effort", feedforward_effort=torque_at(tick)))
        part.read()


def command_only(part, ticks: int) -> None:
    name = part.name
    for tick in range(ticks):
        part.command(JointCommand(joint=name, mode="effort", feedforward_effort=torque_at(tick)))


WAYS = (("float model", float_model, False), ("part.step (fast path)", part_fast_path, True),
        ("command + read", command_and_read, True), ("command only", command_only, True))


def time_ticks(make_model, way, wrap: bool) -> tuple[float, float]:
    """(median CPU us/tick, median wall us/tick) over REPEATS fresh runs of TICKS ticks."""
    cpu, wall = [], []
    for _ in range(REPEATS):
        model = make_model()
        target = joint_model_part(model, period_s=PERIOD_S) if wrap else model
        way(target, 100)  # warm-up
        cpu_start, wall_start = time.thread_time(), time.perf_counter()
        way(target, TICKS)
        cpu.append((time.thread_time() - cpu_start) / TICKS * 1e6)
        wall.append((time.perf_counter() - wall_start) / TICKS * 1e6)
    return statistics.median(cpu), statistics.median(wall)


def main() -> None:
    load_before = os.getloadavg()[0]
    print(f"{TICKS} ticks x {REPEATS} runs, median; load average (1 min) before {load_before:.1f}")
    print(f"{'model':26} {'way':24} {'CPU us/tick':>12} {'wall us/tick':>13} {'max kHz (CPU)':>14}")
    for label, make_model in models():
        for way_name, way, wrap in WAYS:
            cpu_us, wall_us = time_ticks(make_model, way, wrap)
            print(f"{label:26} {way_name:24} {cpu_us:12.2f} {wall_us:13.2f} {1e3 / cpu_us:14.1f}")
    camera_frames()
    print(f"load average (1 min) after {os.getloadavg()[0]:.1f}")


def camera_frames(frames: int = 30) -> None:
    from robot_msgs.sensor import CameraCommand, CameraSettings

    from robot_models.interfaces.camera_model import camera_model_part
    from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel

    model, scene = PinholeCameraModel.ideal(640, 480), IdealScene()
    part = camera_model_part(model, scene)
    settings = CameraSettings(exposure_time=0.003)

    def by_model() -> None:
        model.render(scene, settings)

    def by_part() -> None:
        part.command(CameraCommand(settings=settings))
        part.read()

    print(f"{'camera 640x480':26} {'way':24} {'CPU ms/frame':>12} {'wall ms/frame':>13}")
    for way_name, work in (("model.render (float)", by_model), ("command + read", by_part)):
        work()
        cpu, wall = [], []
        for _ in range(frames):
            cpu_start, wall_start = time.thread_time(), time.perf_counter()
            work()
            cpu.append((time.thread_time() - cpu_start) * 1e3)
            wall.append((time.perf_counter() - wall_start) * 1e3)
        print(f"{'ideal scene':26} {way_name:24} {statistics.median(cpu):12.3f} {statistics.median(wall):13.3f}")


if __name__ == "__main__":
    main()
