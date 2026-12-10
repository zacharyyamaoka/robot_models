"""Time ``MujocoScene.look`` per backend and frame size: ms/frame (median of N looks after one warm-up look).

    cd ~/bam_ws/src/core/robot_models && uv run --extra test python tools/bench_mujoco_scene.py
    cd ~/bam_ws/src/core/robot_models && MUJOCO_GL=egl uv run --extra test python tools/bench_mujoco_scene.py /home/bam/driver_realsense/src/driver_realsense/scenes/sort_cell.xml rgbd

With no MJCF given it times a small built-in cell (a floor, a belt, 12 items, an overhead camera). The OpenGL rows need a
GL context (``MUJOCO_GL=egl`` headless); without one they print the reason and only the ray-cast rows run.
"""

from __future__ import annotations

import math
import statistics
import sys
import time

import numpy as np
from robot_msgs.geometry import Pose

from robot_models.mujoco_world import MujocoScene, MujocoWorld
from robot_models.sensors.camera_model import PinholeCameraModel

BUILT_IN_CELL = """
<mujoco>
  <worldbody>
    <light pos="0 0 2"/>
    <geom name="floor" type="plane" size="3 3 0.1" rgba="0.4 0.4 0.4 1"/>
    <geom name="belt" type="box" pos="0 0 0.4" size="1.5 0.3 0.02" rgba="0.1 0.1 0.1 1"/>
    {items}
    <camera name="overhead" pos="0 0 1.2" fovy="58"/>
  </worldbody>
</mujoco>
"""
SIZES = ((640, 480), (1280, 720))


def built_in_world() -> MujocoWorld:
    shapes = ("box", "sphere", "cylinder", "capsule", "ellipsoid")
    items = "\n    ".join(
        f'<geom type="{shapes[n % len(shapes)]}" pos="{-0.5 + 0.09 * n:.2f} {0.1 * ((n % 3) - 1):.2f} 0.47" '
        f'size="0.04 0.03 0.05" rgba="{0.2 + 0.06 * n:.2f} 0.5 0.3 1"/>' for n in range(12))
    return MujocoWorld.from_xml(BUILT_IN_CELL.format(items=items))


def turned(pose: Pose, degrees: float) -> Pose:
    """``pose`` turned about its optical y axis (a pan): a moving camera defeats the cached ray directions."""
    angle = math.radians(degrees)
    turn = np.eye(4)
    turn[:3, :3] = [[math.cos(angle), 0.0, math.sin(angle)], [0.0, 1.0, 0.0], [-math.sin(angle), 0.0, math.cos(angle)]]
    return Pose.from_matrix(pose.to_matrix() @ turn)


def milliseconds_per_look(scene: MujocoScene, camera: PinholeCameraModel, repeats: int, moving: bool) -> float:
    home = scene.camera_pose()
    poses = [turned(home, 0.5 * (n % 2)) if moving else None for n in range(repeats + 1)]
    scene.look(camera, poses[0])
    times = []
    for pose in poses[1:]:
        start = time.perf_counter()
        scene.look(camera, pose)
        times.append((time.perf_counter() - start) * 1e3)
    return statistics.median(times)


def main(arguments: list[str]) -> None:
    if arguments:
        world, camera_name = MujocoWorld.from_path(arguments[0]), arguments[1]
    else:
        world, camera_name = built_in_world(), "overhead"
    print(f"{'backend':<9} {'size':>10} {'still':>8} {'moving':>8}   (ms/frame; moving = the camera turns every frame)")
    for backend in ("raycast", "opengl"):
        try:
            scene = MujocoScene(world, camera_name, backend=backend)
        except RuntimeError as error:
            print(f"{backend:<9} unavailable: {error}")
            continue
        for width, height in SIZES:
            camera = PinholeCameraModel.ideal(width, height)
            repeats = 20 if backend == "raycast" else 100
            still = milliseconds_per_look(scene, camera, repeats, moving=False)
            moving = milliseconds_per_look(scene, camera, repeats, moving=True)
            print(f"{backend:<9} {f'{width}x{height}':>10} {still:8.2f} {moving:8.2f}   [{scene.last_backend}]")
        scene.close()


if __name__ == "__main__":
    main(sys.argv[1:])
