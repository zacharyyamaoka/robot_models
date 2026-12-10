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


# WHY per backend: the ray cast is exact (1e-9 m); the OpenGL view reads a float32 depth buffer (~1e-7 m at 1 m).
# The OpenGL cases skip where no GL context can be made (the device-free sandbox; run them with MUJOCO_GL=egl).
DEPTH_TOLERANCE_M = {"raycast": 1e-9, "opengl": 1e-6}
BACKENDS = pytest.mark.parametrize("backend", ["raycast", "opengl"])


def mujoco_scene(world, camera_name: str, backend: str):
    from robot_models.mujoco_world import MujocoScene

    try:
        return MujocoScene(world, camera_name, backend=backend)
    except RuntimeError as error:
        pytest.skip(f"no OpenGL context here: {error}")


@BACKENDS
def test_a_mujoco_scene_renders_the_shared_world_from_the_named_camera(backend):
    pytest.importorskip("mujoco")
    from robot_models.mujoco_world import MujocoWorld

    world = MujocoWorld.from_xml(MUJOCO_ROOM)
    scene = mujoco_scene(world, "overhead", backend)
    tolerance = DEPTH_TOLERANCE_M[backend]
    assert isinstance(scene, Scene)
    model = PinholeCameraModel.ideal(40, 30)
    view = scene.look(model)
    assert scene.last_backend == backend
    # the wall's near face is 0.99 m in front of the lens (MuJoCo cameras look down their -z): flat z-depth everywhere
    wall = view.depth_m[0, 0], view.depth_m[29, 0], view.depth_m[15, 2]
    assert wall == pytest.approx((0.99, 0.99, 0.99), abs=tolerance)
    np.testing.assert_allclose(view.radiance[0, 0], (0.2, 0.6, 0.8))
    block = model.project(np.array([[0.1, 0.0, 0.45]]))[0]  # the block's near face, in the optical frame (x right)
    row, col = int(round(block[1])), int(round(block[0]))
    assert view.depth_m[row, col] == pytest.approx(0.45, abs=tolerance)
    np.testing.assert_allclose(view.radiance[row, col], (1.0, 0.0, 0.0))
    short = model.render(scene, CameraSettings(exposure_time=0.002, gain=0.0))
    long = model.render(scene, CameraSettings(exposure_time=0.004, gain=0.0))
    assert long.pixels.mean() > short.pixels.mean()
    np.testing.assert_array_equal(long.depth_m, short.depth_m)


SLIDING_BLOCK = """
<mujoco>
  <option timestep="0.001" gravity="0 0 0" integrator="Euler"/>
  <worldbody>
    <camera name="overhead" pos="0 0 0"/>
    <body name="block" pos="0 0 -0.5">
      <joint name="lift" type="slide" axis="0 0 1"/>
      <geom type="box" size="0.2 0.2 0.05" rgba="1 0 0 1" mass="1"/>
    </body>
  </worldbody>
</mujoco>
"""


@BACKENDS
def test_a_look_right_after_a_world_step_sees_the_world_as_it_now_stands(backend):
    # WHY: mj_step leaves body and camera poses (xpos, cam_xpos) at the START of the step; a look that trusted them
    # was one physics step stale (driver_realsense had to call mj_kinematics + mj_camlight itself).
    pytest.importorskip("mujoco")
    from robot_models.mujoco_world import MujocoWorld

    world = MujocoWorld.from_xml(SLIDING_BLOCK)
    lift = world.joint("lift")
    lift.velocity_rad_s = 1.0                       # 1 m/s up, towards the lens
    lift.step(0.0, 0.010)                           # 10 steps: the block is now 10 mm nearer
    assert lift.position_rad == pytest.approx(0.010, abs=1e-9)
    view = mujoco_scene(world, "overhead", backend).look(PinholeCameraModel.ideal(16, 12))
    # the block's top face: 0.5 - 0.05 - 0.010 = 0.44 m below the lens
    assert view.depth_m[6, 8] == pytest.approx(0.44, abs=DEPTH_TOLERANCE_M[backend])


@BACKENDS
def test_a_look_after_moving_the_camera_body_sees_from_the_new_pose(backend):
    pytest.importorskip("mujoco")
    from robot_models.mujoco_world import MujocoWorld

    world = MujocoWorld.from_xml("""
<mujoco>
  <option timestep="0.001" gravity="0 0 0"/>
  <worldbody>
    <geom name="floor" type="plane" size="5 5 0.1" pos="0 0 -1" rgba="0 1 0 1"/>
    <body name="head" pos="0 0 0">
      <joint name="drop" type="slide" axis="0 0 1"/>
      <geom type="sphere" size="0.01" contype="0" conaffinity="0" rgba="0 0 0 0" mass="1"/>
      <camera name="eye" pos="0 0 0"/>
    </body>
  </worldbody>
</mujoco>
""")
    drop = world.joint("drop")
    drop.velocity_rad_s = -2.0
    drop.step(0.0, 0.050)                           # the camera falls 100 mm towards the floor
    scene = mujoco_scene(world, "eye", backend)
    assert scene.camera_pose().to_matrix()[2, 3] == pytest.approx(-0.1, abs=1e-9)
    depth = scene.look(PinholeCameraModel.ideal(8, 6)).depth_m[3, 4]
    assert depth == pytest.approx(0.9, abs=DEPTH_TOLERANCE_M[backend])


# ---- a scaled readout (PinholeCameraModel.scaled_to) ------------------------------------------------------------


def test_a_scaled_readout_scales_the_intrinsics_about_pixel_edges_and_keeps_the_lens():
    full = PinholeCameraModel(width=1280, height=720, fx=910.0, fy=908.0, cx=641.3, cy=362.9,
                              distortion=(0.11, -0.2, 0.001, -0.002, 0.05), exposure_response=123.0)
    half = full.scaled_to(640, 360)
    assert (half.width, half.height) == (640, 360)
    assert (half.fx, half.fy) == pytest.approx((455.0, 454.0))
    # WHY about pixel edges: pixel centres sit on integers, so the frame's outer edge (-0.5) must stay the outer edge
    assert (half.cx, half.cy) == pytest.approx(((641.3 + 0.5) / 2 - 0.5, (362.9 + 0.5) / 2 - 0.5))
    assert half.distortion == full.distortion and half.exposure_response == full.exposure_response
    # the same point lands where the resampled image puts it: u' = (u + 0.5) s - 0.5
    points = np.array([[0.1, -0.05, 1.0], [-0.4, 0.2, 1.3], [0.0, 0.0, 2.0]])
    np.testing.assert_allclose(half.project(points), (full.project(points) + 0.5) * 0.5 - 0.5, atol=1e-9)
    assert full.scaled_to(1280, 720) == full


def test_a_scaled_readout_may_change_aspect_and_refuses_an_empty_frame():
    model = PinholeCameraModel.ideal(64, 48)
    wide = model.scaled_to(128, 48)
    assert (wide.fx, wide.fy) == (128.0, 64.0)
    with pytest.raises(ValueError):
        model.scaled_to(0, 48)


# ---- the test card is world-fixed (IdealScene) -------------------------------------------------------------------


def old_test_card(width: int, height: int) -> np.ndarray:
    """IdealScene's card as it was before it turned with the camera (0.6.0): a ramp fixed to the pixel grid."""
    rows, cols = np.mgrid[0:height, 0:width]
    return np.repeat(((rows + cols) / float(height + width))[..., None], 3, axis=-1)


def pose_from(rotation: np.ndarray, position=(0.0, 0.0, 0.0)):
    from robot_msgs.geometry import Pose

    matrix = np.eye(4)
    matrix[:3, :3], matrix[:3, 3] = rotation, position
    return Pose.from_matrix(matrix)


def pan(degrees: float) -> np.ndarray:
    angle = np.radians(degrees)
    return np.array([[np.cos(angle), 0, np.sin(angle)], [0, 1, 0], [-np.sin(angle), 0, np.cos(angle)]])


def test_the_test_card_at_its_home_pose_is_byte_identical_to_the_fixed_card():
    camera, scene = PinholeCameraModel(width=40, height=30, fx=33.0, fy=35.0, cx=19.2, cy=15.7), IdealScene(0.8)
    for pose in (None, scene.camera_pose(), pose_from(np.eye(3))):
        view = scene.look(camera, pose)
        np.testing.assert_array_equal(view.radiance, old_test_card(40, 30))
        np.testing.assert_array_equal(view.depth_m, np.full((30, 40), 0.8))
    assert np.allclose(scene.camera_pose().to_matrix(), np.eye(4))


def test_moving_the_camera_sideways_shifts_the_test_card_by_whole_pixels():
    camera, scene = PinholeCameraModel.ideal(64, 48), IdealScene(depth_m=0.5)
    home = scene.look(camera).radiance
    step = 3 * 0.5 / camera.fx                         # 3 px at the card's distance
    moved = scene.look(camera, pose_from(np.eye(3), (step, 0.0, 0.0)))
    np.testing.assert_allclose(moved.radiance[:, :-3], home[:, 3:], atol=1e-9)
    np.testing.assert_allclose(moved.depth_m, 0.5, atol=1e-12)


def test_panning_turns_the_view_across_the_world_fixed_card():
    camera, scene = PinholeCameraModel.ideal(64, 48), IdealScene(depth_m=0.5)
    home = scene.look(camera)
    angle = np.degrees(np.arctan(5 / camera.fx))       # the ray that was 5 px right of centre
    panned = scene.look(camera, pose_from(pan(angle)))
    assert not np.array_equal(panned.radiance, home.radiance)
    row, col = int(camera.cy), int(camera.cx)
    assert panned.radiance[row, col, 0] == pytest.approx(home.radiance[row, col + 5, 0], abs=1e-9)
    # and the plane is farther along the turned axis: z-depth = 0.5 / cos(angle) at the centre
    assert panned.depth_m[row, col] == pytest.approx(0.5 / np.cos(np.radians(angle)), rel=1e-9)
    # looking away from the card (pan 120 deg): nothing in front, no return
    away = scene.look(camera, pose_from(pan(120.0)))
    assert np.all(away.depth_m == 0.0) and np.all(away.radiance == 0.0)


def test_the_card_repeats_so_a_wide_pan_still_shows_a_pattern():
    camera, scene = PinholeCameraModel.ideal(64, 48), IdealScene(depth_m=0.5)
    panned = scene.look(camera, pose_from(pan(60.0))).radiance[..., 0]
    assert panned.min() >= 0.0 and panned.max() < 1.0
    assert panned.std() > 0.1                          # a pattern, not a flat grey or a black frame


def test_no_opengl_is_tried_where_glfw_would_abort_the_process():
    # WHY (2026-12-10, CI): MUJOCO_GL unset + no DISPLAY made mujoco.GLContext abort the whole process at C level, so
    # backend="auto" never reached its ray-cast fallback. EGL / OSMesa raise a Python error instead, so they are tried.
    from robot_models.mujoco_world import opengl_unavailable_reason

    assert opengl_unavailable_reason({}) is not None
    assert opengl_unavailable_reason({"MUJOCO_GL": "glfw"}) is not None
    assert opengl_unavailable_reason({"MUJOCO_GL": "disable"}) is not None
    assert opengl_unavailable_reason({"MUJOCO_GL": "egl"}) is None
    assert opengl_unavailable_reason({"MUJOCO_GL": "osmesa"}) is None
    assert opengl_unavailable_reason({"DISPLAY": ":0"}) is None
    assert opengl_unavailable_reason({"WAYLAND_DISPLAY": "wayland-0"}) is None


def test_auto_falls_back_to_the_ray_cast_without_touching_glfw_on_a_headless_box(monkeypatch):
    mujoco = pytest.importorskip("mujoco")
    from robot_models.mujoco_world import MujocoScene, MujocoWorld

    for name in ("MUJOCO_GL", "DISPLAY", "WAYLAND_DISPLAY"):
        monkeypatch.delenv(name, raising=False)

    def would_abort(*_args, **_kwargs):
        raise AssertionError("GLContext was created on a headless box: GLFW aborts the process there")

    monkeypatch.setattr(mujoco, "GLContext", would_abort)
    scene = MujocoScene(MujocoWorld.from_xml(SLIDING_BLOCK), "overhead", backend="auto")
    view = scene.look(PinholeCameraModel.ideal(16, 12))
    assert scene.last_backend == "raycast"
    assert "DISPLAY" in (scene.opengl_error or "")
    assert view.depth_m[6, 8] == pytest.approx(0.45, abs=1e-9)
    with pytest.raises(RuntimeError):
        MujocoScene(MujocoWorld.from_xml(SLIDING_BLOCK), "overhead", backend="opengl")
