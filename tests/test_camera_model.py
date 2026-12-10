"""robot_models.sensors.camera_model: a pinhole camera model renders a Scene into ideal pixels + depth (docs/peps/0008).

A camera's firmware twin (AE, ISP, depth pipeline) calls ``model.render(scene, settings)``. Oracles: the pixel response
is radiance x exposure x 10^(gain/20) x response (so exposure moves the pixel mean and never the depth), Brown-Conrady
distortion round-trips through its own inverse, IdealCamera's frames are what the model renders of IdealScene, and a
MuJoCo plane facing the lens reads its distance at every pixel (z-depth, not ray length).
"""

from __future__ import annotations

import numpy as np
import pytest
from robot_msgs.sensor import CameraSettings

from robot_models.interfaces import IdealCamera
from robot_models.sensors.camera_model import CameraRender, IdealScene, PinholeCameraModel, Scene, SceneView


def test_exposure_changes_the_pixel_mean_but_never_the_depth():
    model, scene = PinholeCameraModel.ideal(64, 48), IdealScene(depth_m=0.7)
    short = model.render(scene, CameraSettings(exposure_time=0.002, gain=0.0))
    long = model.render(scene, CameraSettings(exposure_time=0.004, gain=0.0))
    assert isinstance(short, CameraRender)
    assert long.pixels.mean() > short.pixels.mean() * 1.5
    np.testing.assert_array_equal(short.depth_m, long.depth_m)
    assert np.all(short.depth_m == pytest.approx(0.7))


def test_the_pixel_response_is_radiance_times_exposure_times_gain_then_clipped():
    model, scene = PinholeCameraModel.ideal(8, 6, exposure_response=250.0), IdealScene()
    view = scene.look(model)
    rendered = model.render(scene, CameraSettings(exposure_time=0.001, gain=6.0))
    expected = np.clip(view.radiance * 0.001 * 250.0 * 10.0 ** (6.0 / 20.0), 0.0, 1.0)
    np.testing.assert_allclose(rendered.pixels, expected, rtol=1e-12)
    assert model.render(scene, CameraSettings(exposure_time=1.0, gain=24.0)).pixels.max() == 1.0


def test_ideal_camera_frames_are_the_model_rendering_the_ideal_scene():
    camera = IdealCamera("front", "rgbd", width=32, height=24, depth_m=0.9)
    camera.configure(CameraSettings(exposure_time=0.003, gain=2.0))
    frame = camera.read()
    rendered = PinholeCameraModel.ideal(32, 24).render(IdealScene(depth_m=0.9), CameraSettings(exposure_time=0.003, gain=2.0))
    level = rendered.pixels[..., 0]
    np.testing.assert_array_equal(frame.color.data[..., 0], np.round(level * 255).astype(np.uint8))
    # and both are IdealCamera's documented card, independently: the 0..1 diagonal ramp x exposure/4 ms x 10^(gain/20)
    rows, cols = np.mgrid[0:24, 0:32]
    card = np.clip((rows + cols) / 56.0 * (0.003 / 0.004) * 10.0 ** (2.0 / 20.0), 0.0, 1.0)
    np.testing.assert_allclose(level, card, rtol=1e-12)
    assert frame.color.data[..., 0].max() > 200  # a lit card, not a black frame
    np.testing.assert_array_equal(frame.depth.data, rendered.depth_m.astype(np.float32))


def test_distortion_round_trips_and_moves_the_corners_not_the_centre():
    model = PinholeCameraModel(width=64, height=48, fx=60.0, fy=60.0, cx=32.0, cy=24.0,
                               distortion=(0.2, -0.05, 0.001, -0.002, 0.01))
    normalized = np.array([[0.0, 0.0], [0.3, -0.2], [-0.5, 0.35]])
    np.testing.assert_allclose(model.undistort(model.distort(normalized)), normalized, atol=1e-9)
    pixels = model.project(np.array([[0.0, 0.0, 1.0], [0.5, 0.35, 1.0]]))
    assert pixels[0] == pytest.approx([32.0, 24.0])
    ideal = PinholeCameraModel(width=64, height=48, fx=60.0, fy=60.0, cx=32.0, cy=24.0)
    assert np.linalg.norm(pixels[1] - ideal.project(np.array([[0.5, 0.35, 1.0]]))[0]) > 1.0


def test_camera_info_round_trips_and_the_scenes_meet_the_protocol():
    model = PinholeCameraModel(width=64, height=48, fx=60.0, fy=61.0, cx=31.5, cy=23.5, distortion=(0.1, 0, 0, 0, 0))
    assert PinholeCameraModel.from_camera_info(model.camera_info("front_optical")) == model
    assert isinstance(IdealScene(), Scene)
    assert isinstance(IdealScene().look(model), SceneView)


MUJOCO_ROOM = """
<mujoco>
  <worldbody>
    <geom name="wall" type="box" pos="0 0 -1.0" size="5 5 0.01" rgba="0.2 0.6 0.8 1"/>
    <geom name="block" type="box" pos="0.1 0 -0.5" size="0.05 0.05 0.05" rgba="1 0 0 1"/>
    <camera name="overhead" pos="0 0 0"/>
  </worldbody>
</mujoco>
"""


def test_a_mujoco_scene_renders_the_shared_world_from_the_named_camera():
    pytest.importorskip("mujoco")
    from robot_models.mujoco_world import MujocoScene, MujocoWorld

    world = MujocoWorld.from_xml(MUJOCO_ROOM)
    scene = MujocoScene(world, "overhead")
    assert isinstance(scene, Scene)
    model = PinholeCameraModel.ideal(40, 30)
    view = scene.look(model)
    # the wall's near face is 0.99 m in front of the lens (MuJoCo cameras look down their -z): flat z-depth everywhere
    wall = view.depth_m[0, 0], view.depth_m[29, 0], view.depth_m[15, 2]
    assert wall == pytest.approx((0.99, 0.99, 0.99), abs=1e-9)
    np.testing.assert_allclose(view.radiance[0, 0], (0.2, 0.6, 0.8))
    block = model.project(np.array([[0.1, 0.0, 0.45]]))[0]  # the block's near face, in the optical frame (x right)
    row, col = int(round(block[1])), int(round(block[0]))
    assert view.depth_m[row, col] == pytest.approx(0.45, abs=1e-9)
    np.testing.assert_allclose(view.radiance[row, col], (1.0, 0.0, 0.0))
    short = model.render(scene, CameraSettings(exposure_time=0.002, gain=0.0))
    long = model.render(scene, CameraSettings(exposure_time=0.004, gain=0.0))
    assert long.pixels.mean() > short.pixels.mean()
    np.testing.assert_array_equal(long.depth_m, short.depth_m)
