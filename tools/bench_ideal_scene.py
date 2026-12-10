"""Time ``IdealScene.look`` and ``PinholeCameraModel.render`` of it, home vs turned, per frame size.

    cd ~/bam_ws/src/core/robot_models && uv run --extra test python tools/bench_ideal_scene.py

Prints ms/frame as both CPU time (``time.thread_time``: this thread's own work, steady on a loaded machine) and wall
time (``time.perf_counter``), each the median of N frames after one warm-up, plus the 1-minute load average before and
after. WHY both (driver_obsbot, 2026-12-10): on a machine at load 50-70 wall time measures the other agents as much as
this code; CPU time is the number a speed-up claim stands on, wall time is what a twin actually waits.

"turned" is an OBSBOT-like gimbal pose: panned 30 deg and tilted 15 deg about the home optical centre.
"""

from __future__ import annotations

import os
import statistics
import sys
import time

import numpy as np
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraSettings

from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel

SIZES = ((640, 360), (1280, 720), (1920, 1080))
FRAMES = int(os.environ.get("BENCH_FRAMES", "15"))


def turned_pose(pan_deg: float = 30.0, tilt_deg: float = 15.0) -> Pose:
    pan, tilt = np.radians(pan_deg), np.radians(tilt_deg)
    about_y = np.array([[np.cos(pan), 0, np.sin(pan)], [0, 1, 0], [-np.sin(pan), 0, np.cos(pan)]])
    about_x = np.array([[1, 0, 0], [0, np.cos(tilt), -np.sin(tilt)], [0, np.sin(tilt), np.cos(tilt)]])
    matrix = np.eye(4)
    matrix[:3, :3] = about_y @ about_x
    return Pose.from_matrix(matrix)


def time_frames(work) -> tuple[float, float]:
    """(median CPU ms, median wall ms) of ``work()`` over FRAMES calls after one warm-up call."""
    work()
    cpu_ms, wall_ms = [], []
    for _ in range(FRAMES):
        cpu_start, wall_start = time.thread_time(), time.perf_counter()
        work()
        cpu_ms.append((time.thread_time() - cpu_start) * 1e3)
        wall_ms.append((time.perf_counter() - wall_start) * 1e3)
    return statistics.median(cpu_ms), statistics.median(wall_ms)


def main() -> int:
    scene, settings, turned = IdealScene(depth_m=0.5), CameraSettings(exposure_time=0.004, gain=0.0), turned_pose()
    load_before = os.getloadavg()[0]
    print(f"numpy {np.__version__}, {FRAMES} frames each, load average (1 min) {load_before:.1f}")
    print(f"{'size':>11} {'call':>7} {'pose':>7} {'cpu ms':>8} {'wall ms':>8}")
    for width, height in SIZES:
        camera = PinholeCameraModel.ideal(width, height)
        for call, work_for in (("look", lambda pose: (lambda: scene.look(camera, pose))),
                               ("render", lambda pose: (lambda: camera.render(scene, settings, pose)))):
            for label, pose in (("home", None), ("turned", turned)):
                cpu_ms, wall_ms = time_frames(work_for(pose))
                print(f"{width:>5}x{height:<5} {call:>7} {label:>7} {cpu_ms:8.2f} {wall_ms:8.2f}", flush=True)
    print(f"load average (1 min) after: {os.getloadavg()[0]:.1f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
