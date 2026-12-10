"""robot_models.mujoco_world.MujocoScene's two backends draw the same scene (docs/peps/0008, amended 2026-12-10).

The ray cast (``mj_multiRay``, exact, CPU) is the oracle; the OpenGL view (``mujoco.Renderer``'s machinery, GPU) must
agree with it: the same geom at each pixel and the same z-depth. The OpenGL tests skip where no GL context can be made
(the device-free sandbox hides /dev/dri); run them with ``MUJOCO_GL=egl``. The pure frustum maths and the fallback are
checked everywhere.
"""

from __future__ import annotations

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robot_msgs.geometry import Pose

from robot_models.mujoco_world import (
    MujocoScene,
    MujocoWorld,
    opengl_frustum,
    square_pixel_error_px,
)
from robot_models.sensors.camera_model import PinholeCameraModel

# Boxes and a plane only: OpenGL tessellates curved primitives, a box's faces are exact in both backends.
BOX_CELL = """
<mujoco>
  <worldbody>
    <geom name="floor" type="plane" size="3 3 0.1" rgba="0.3 0.3 0.3 1"/>
    <geom name="belt" type="box" pos="0 0 0.40" size="1.0 0.30 0.02" rgba="0.1 0.1 0.12 1"/>
    <geom name="crate" type="box" pos="0.15 0.05 0.50" size="0.06 0.04 0.08" euler="0 0 30" rgba="0.9 0.2 0.1 1"/>
    <geom name="tray" type="box" pos="-0.2 -0.1 0.44" size="0.10 0.07 0.02" euler="10 0 -15" rgba="0.1 0.7 0.3 1"/>
    <geom name="post" type="box" pos="0.45 0.25 0.6" size="0.02 0.02 0.6" rgba="0.8 0.8 0.1 1"/>
    <site name="marker" pos="0 0 0.6" size="0.05" rgba="1 0 1 1"/>
    <camera name="overhead" pos="0.05 0.02 1.3" euler="8 -6 3"/>
  </worldbody>
</mujoco>
"""


def tilted_pose() -> Pose:
    """An optical frame looking down at the cell from the side (x right, y down, z forward)."""
    forward = np.array([-0.35, 0.25, -1.0])
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    down = np.cross(forward, right)
    matrix = np.eye(4)
    matrix[:3, :3] = np.stack([right, down, forward], axis=1)
    matrix[:3, 3] = (0.5, -0.3, 1.4)
    return Pose.from_matrix(matrix)


def opengl_scene(world: MujocoWorld) -> MujocoScene:
    try:
        return MujocoScene(world, "overhead", backend="opengl")
    except RuntimeError as error:
        pytest.skip(f"no OpenGL context here: {error}")


def test_the_opengl_frustum_puts_each_pixel_centre_on_the_pinhole_grid():
    camera = PinholeCameraModel(width=64, height=48, fx=50.0, fy=50.0, cx=30.3, cy=25.7)
    near = 0.013
    center, bottom, top = opengl_frustum(camera, near)
    half_width = 0.5 * camera.width / camera.height * (top - bottom)   # MuJoCo: left/right follow the aspect
    left, right = center - half_width, center + half_width
    rays = camera.rays()
    # where glFrustum sends each pixel's ray, in pixel units (centre of column c = c + 0.5 from the left edge)
    columns = (rays[..., 0] * near - left) / (right - left) * camera.width - 0.5
    rows_from_top = (top - (-rays[..., 1]) * near) / (top - bottom) * camera.height - 0.5
    grid_rows, grid_columns = np.mgrid[0:camera.height, 0:camera.width]
    np.testing.assert_allclose(columns, grid_columns, atol=1e-9)
    np.testing.assert_allclose(rows_from_top, grid_rows, atol=1e-9)


def test_square_pixel_error_is_zero_for_square_pixels_and_grows_with_fx_minus_fy():
    assert square_pixel_error_px(PinholeCameraModel.ideal(640, 480)) == 0.0
    realsense_like = PinholeCameraModel(width=640, height=480, fx=615.3, fy=615.6, cx=321.2, cy=239.4)
    assert 0.1 < square_pixel_error_px(realsense_like) < 0.25
    stretched = PinholeCameraModel(width=640, height=480, fx=600.0, fy=630.0, cx=320.0, cy=240.0)
    assert square_pixel_error_px(stretched) > 10.0


def test_the_threaded_ray_cast_equals_one_thread_at_any_pose():
    world = MujocoWorld.from_xml(BOX_CELL)
    camera = PinholeCameraModel(width=160, height=120, fx=140.0, fy=141.0, cx=78.5, cy=61.0)
    one = MujocoScene(world, "overhead", backend="raycast", ray_threads=1)
    many = MujocoScene(world, "overhead", backend="raycast", ray_threads=6)
    for pose in (None, tilted_pose(), None):           # the cached directions follow the pose back and forth
        a, b = one.look(camera, pose), many.look(camera, pose)
        np.testing.assert_array_equal(a.depth_m, b.depth_m)
        np.testing.assert_array_equal(a.radiance, b.radiance)
    assert many.last_backend == "raycast"


def test_auto_falls_back_to_the_ray_cast_when_no_gl_context_can_be_made(monkeypatch):
    from robot_models import mujoco_world

    class NoGL:
        def __init__(self, *args, **kwargs):
            raise RuntimeError("no display, no /dev/dri")

    monkeypatch.setattr(mujoco_world, "_OpenGLView", NoGL)
    world = MujocoWorld.from_xml(BOX_CELL)
    camera = PinholeCameraModel.ideal(64, 48)
    auto = MujocoScene(world, "overhead")
    view = auto.look(camera)
    assert auto.last_backend == "raycast" and "no /dev/dri" in auto.opengl_error
    np.testing.assert_array_equal(view.depth_m, MujocoScene(world, "overhead", backend="raycast").look(camera).depth_m)
    with pytest.raises(RuntimeError, match="no OpenGL context"):
        MujocoScene(world, "overhead", backend="opengl")


@pytest.mark.parametrize("pose", [None, "tilted"])
@pytest.mark.parametrize("size", [(160, 120), (320, 180)])
def test_opengl_and_ray_cast_see_the_same_geom_and_depth_at_every_pixel(pose, size):
    world = MujocoWorld.from_xml(BOX_CELL)
    gl = opengl_scene(world)
    ray = MujocoScene(world, "overhead", backend="raycast")
    width, height = size
    focal = 0.9 * width
    camera = PinholeCameraModel(width=width, height=height, fx=focal, fy=focal, cx=0.47 * width, cy=0.53 * height)
    camera_pose = tilted_pose() if pose == "tilted" else None
    seen_by_gl, seen_by_ray = gl.look(camera, camera_pose), ray.look(camera, camera_pose)
    assert gl.last_backend == "opengl" and ray.last_backend == "raycast"

    same_surface = np.all(seen_by_gl.radiance == seen_by_ray.radiance, axis=-1)
    assert same_surface.mean() > 0.99                   # only silhouette edges may differ (rasterisation vs a ray)
    both_hit = same_surface & (seen_by_ray.depth_m > 0)
    assert both_hit.mean() > 0.9
    depth_error = np.abs(seen_by_gl.depth_m - seen_by_ray.depth_m)[both_hit]
    assert np.median(depth_error) < 2e-5               # float32 depth buffer, ~1.3 m away
    assert np.quantile(depth_error, 0.999) < 1e-3
    np.testing.assert_array_equal(seen_by_gl.depth_m == 0, seen_by_ray.depth_m == 0, err_msg="no-return pixels")


def test_opengl_falls_back_per_frame_for_a_lens_with_non_square_pixels():
    world = MujocoWorld.from_xml(BOX_CELL)
    gl = opengl_scene(world)
    auto = MujocoScene(world, "overhead")
    stretched = PinholeCameraModel(width=64, height=48, fx=50.0, fy=60.0, cx=32.0, cy=24.0)
    auto.look(stretched)
    assert auto.last_backend == "raycast"
    auto.look(PinholeCameraModel.ideal(64, 48))
    assert auto.last_backend == "opengl"
    with pytest.raises(ValueError, match="square pixels"):
        gl.look(stretched)
