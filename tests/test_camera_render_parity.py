"""The camera model renders faster without moving a byte (0.9.1): new render / SteppedCamera vs the 0.9.0 code.

driver_realsense's firmware twin missed 30 fps at machine load 60+; part of each frame was this model making three
frame-sized float64 passes (the albedo lookup, the response, the float32 cast) that only a handful of distinct values
needed. 0.9.1 renders a MuJoCo scene's palette (``IndexedSceneView``) and looks up once, and ``render(dtype=float32)``
rounds the float64 response once instead of storing a float64 frame. The oracles below are the 0.9.0 code, copied
verbatim, and every comparison is on the bytes (dtype, shape and ``tobytes``), never a tolerance.

The OpenGL cases skip where no GL context can be made (the device-free sandbox); run them with ``MUJOCO_GL=egl``.
"""

from __future__ import annotations

import itertools

import numpy as np
import pytest
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraSettings

from robot_models.interfaces.camera_model import camera_model_part
from robot_models.interfaces.signatures import SteppedCamera
from robot_models.sensors.camera_model import IdealScene, IndexedSceneView, PinholeCameraModel, SceneView

# ---- the 0.9.0 code, verbatim: the oracles ------------------------------------------------------------------------


def response_0_9_0(model: PinholeCameraModel, radiance: np.ndarray, settings: CameraSettings) -> np.ndarray:
    exposure_s = 0.004 if settings.exposure_time is None else float(settings.exposure_time)
    gain_db = 0.0 if settings.gain is None else float(settings.gain)
    scale = exposure_s * model.exposure_response * 10.0 ** (gain_db / 20.0)
    pixels = np.multiply(radiance, scale, dtype=float)       # one new float64 frame, clipped in place
    return np.clip(pixels, 0.0, 1.0, out=pixels)


def render_0_9_0(model: PinholeCameraModel, view: SceneView, settings: CameraSettings) -> tuple[np.ndarray, np.ndarray]:
    return (model._through_lens(response_0_9_0(model, view.radiance, settings)),
            model._through_lens(np.asarray(view.depth_m, dtype=float)))


def stepped_0_9_0(model: PinholeCameraModel, view: SceneView, settings: CameraSettings) -> tuple[np.ndarray, np.ndarray]:
    pixels, depth_m = render_0_9_0(model, view, settings)
    return pixels.astype(np.float32), np.asarray(depth_m, dtype=np.float32)


def mujoco_look_0_9_0(scene, camera: PinholeCameraModel, camera_pose: Pose | None = None) -> SceneView:
    """MujocoScene.look of 0.9.0 over the (unchanged) backends: the frame-sized lookup and masks."""
    scene.world.place()
    pose = (camera_pose or scene.camera_pose()).to_matrix()
    geom_ids, depth = None, None
    if scene._wants_opengl(camera):
        view = scene._opengl_view(camera)
        with scene._cache()["lock"]:
            geom_ids, depth = view.draw(scene.world.data, camera, pose)
    if geom_ids is None:                                  # 0.9.0's ray cast: every ray, one mj_multiRay over every geom
        rays = camera.rays().reshape(-1, 3)
        lengths = np.linalg.norm(rays, axis=1)
        directions = np.einsum("ij,kj->ik", rays / lengths[:, None], np.ascontiguousarray(pose[:3, :3]))
        count = len(rays)
        geom_ids, distances = np.empty(count, dtype=np.int32), np.empty(count)
        mujoco.mj_multiRay(scene.world.model, scene.world.data, np.ascontiguousarray(pose[:3, 3]), directions.reshape(-1),
                           None, True, -1, geom_ids, distances, None, count, scene.max_depth_m)
        depth = distances * (1.0 / lengths)
        depth[distances < 0.0] = 0.0
        geom_ids, depth = geom_ids.reshape(camera.height, camera.width), depth.reshape(camera.height, camera.width)
    hit = (geom_ids >= 0) & (depth > 0.0) & (depth <= scene.max_depth_m)
    geom_ids = np.where(hit, geom_ids, -1)
    radiance = np.take(scene._albedo(), geom_ids, axis=0)   # row -1 of the table is black: no return
    return SceneView(radiance=radiance, depth_m=np.where(hit, depth, 0.0))


# ---- helpers ------------------------------------------------------------------------------------------------------


def same(after: np.ndarray, before: np.ndarray) -> None:
    after, before = np.asarray(after), np.asarray(before)
    assert after.dtype == before.dtype and after.shape == before.shape
    assert after.tobytes() == before.tobytes()


class Fixed:
    """A scene that returns one recorded view: the new render and the oracle see the same look."""

    def __init__(self, view: SceneView):
        self.view = view

    def look(self, camera, camera_pose=None):
        return self.view


def turned(rx_deg: float = 0.0, ry_deg: float = 0.0, rz_deg: float = 0.0, origin=(0.0, 0.0, 0.0)) -> Pose:
    matrix = np.eye(4)
    for axis, degrees in enumerate((rx_deg, ry_deg, rz_deg)):
        angle = np.radians(degrees)
        cos, sin = np.cos(angle), np.sin(angle)
        i, j = [(1, 2), (0, 2), (0, 1)][axis]
        rotation = np.eye(4)
        rotation[i, i] = rotation[j, j] = cos
        rotation[i, j], rotation[j, i] = -sin, sin
        matrix = matrix @ rotation
    matrix[:3, 3] = origin
    return Pose.from_matrix(matrix)


SETTINGS = [
    CameraSettings(),                                         # the defaults: 4 ms, 0 dB
    CameraSettings(exposure_time=0.0123, gain=6.5),
    CameraSettings(exposure_time=0.1, gain=24.0),             # saturates most pixels: the clip's upper edge
    CameraSettings(exposure_time=1e-5, gain=-3.0),            # tiny values: rounding to float32 near zero
    CameraSettings(gain=12.0),
]
LENSES = [
    PinholeCameraModel.ideal(64, 48),
    PinholeCameraModel.ideal(160, 120, exposure_response=37.5),
    PinholeCameraModel(width=96, height=72, fx=80.0, fy=83.0, cx=47.2, cy=36.9,
                       distortion=(-0.21, 0.05, 0.001, -0.002, 0.01)),
]
POSES = [None, turned(7.0, -12.0), turned(rz_deg=30.0), turned(ry_deg=5.0, origin=(0.03, -0.02, 0.1))]


# ---- the test card ------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("lens", LENSES, ids=["ideal", "ideal-response", "distorted"])
def test_test_card_frames_are_byte_identical(lens):
    for depth_m, pose, settings in itertools.product((0.5, 1.7), POSES, SETTINGS):
        view = IdealScene(depth_m=depth_m).look(lens, pose)
        pixels, depth = render_0_9_0(lens, view, settings)
        render = lens.render(IdealScene(depth_m=depth_m), settings, pose)
        same(render.pixels, pixels)
        same(render.depth_m, depth)

        pixels32, depth32 = stepped_0_9_0(lens, view, settings)
        render32 = lens.render(IdealScene(depth_m=depth_m), settings, pose, dtype=np.float32)
        same(render32.pixels, pixels32)
        same(render32.depth_m, depth32)

        camera = SteppedCamera(optics=lens.camera_info(), scene=IdealScene(depth_m=depth_m))
        camera.model = lens                                   # the whole lens, exposure response included
        frame = camera(settings, pose, dt_s=0.1)
        same(frame.color.data, pixels32)
        same(frame.depth.data, depth32)


def test_response_rounds_once_at_every_edge():
    """float32 storage of the float64 response == the float64 response cast down, at the clip edges, near zero, for
    inf and NaN and negative radiance: the cast commutes with the clip."""
    model = PinholeCameraModel.ideal(8, 4)
    edges = np.array([0.0, -0.0, -1.0, 1e-300, 5e-324, 1e-45, 3.9999999, 4.0, 4.0000001, 1e300, np.inf, -np.inf,
                      np.nan, 0.123456789123, 0.25, 1.0 / 3.0])
    generator = np.random.default_rng(3)
    radiance = np.concatenate([edges, generator.random(1000) * 8.0, generator.standard_normal(1000)])
    for settings in SETTINGS + [CameraSettings(exposure_time=0.004, gain=0.0)]:
        with np.errstate(invalid="ignore", over="ignore"):
            old = response_0_9_0(model, radiance, settings)
            same(model.response(radiance, settings), old)
            same(model.response(radiance, settings, np.float32), old.astype(np.float32))
            same(model.response(radiance.astype(np.float32), settings, np.float32),
                 response_0_9_0(model, radiance.astype(np.float32), settings).astype(np.float32))


def test_an_indexed_view_renders_as_its_frame_would():
    """A palette + index view renders byte for byte as the frame it stands for (a plain SceneView of its radiance),
    through a distorted lens, in both storage types; ``scaled`` is the frame times the light."""
    generator = np.random.default_rng(5)
    palette = np.vstack([generator.random((6, 3)) * 1.5, np.zeros((1, 3))])     # last row black: -1 wraps to it
    for lens in LENSES:
        index = generator.integers(-1, 6, size=(lens.height, lens.width))
        depth = generator.uniform(0.0, 3.0, size=(lens.height, lens.width))
        indexed = IndexedSceneView(palette=palette, index=index, depth_m=depth)
        plain = SceneView(radiance=np.take(palette, index, axis=0), depth_m=depth)
        same(indexed.radiance, plain.radiance)
        same(indexed.scaled(0.2).radiance, plain.radiance * 0.2)
        for settings, dtype in itertools.product(SETTINGS, (float, np.float32)):
            after = lens.render(Fixed(indexed.scaled(0.2)), settings, dtype=dtype)
            before = lens.render(Fixed(SceneView(radiance=plain.radiance * 0.2, depth_m=depth)), settings, dtype=dtype)
            same(after.pixels, before.pixels)
            same(after.depth_m, before.depth_m)


def test_the_ruler_can_fail():
    """The oracle tells a float32 response (another rounding) from the float64 one: the sweep is not blind to it."""
    lens = LENSES[1]
    view = IdealScene(depth_m=0.5).look(lens, POSES[1])
    settings = SETTINGS[1]
    exposure_s, gain_db = float(settings.exposure_time), float(settings.gain)
    scale = np.float32(exposure_s * lens.exposure_response * 10.0 ** (gain_db / 20.0))
    rounded_first = np.clip(view.radiance.astype(np.float32) * scale, 0.0, 1.0)
    pixels32, _ = stepped_0_9_0(lens, view, settings)
    assert rounded_first.tobytes() != pixels32.tobytes()


# ---- a MuJoCo scene, both backends --------------------------------------------------------------------------------

try:
    import mujoco
except ImportError:  # the mujoco extra is not installed: only the MuJoCo cases skip
    mujoco = None

CELL = """
<mujoco>
  <worldbody>
    <geom name="floor" type="plane" size="3 3 0.1" rgba="0.3 0.3 0.3 1"/>
    <geom name="belt" type="box" pos="0 0 0.40" size="1.0 0.30 0.02" rgba="0.1 0.1 0.12 1"/>
    <geom name="ball" type="sphere" pos="0.15 0.05 0.55" size="0.06" rgba="0.9 0.2 0.1 1"/>
    <body name="crate" pos="-0.2 -0.1 0.6">
      <freejoint/>
      <geom type="box" size="0.10 0.07 0.04" euler="10 0 -15" rgba="0.1 0.7 0.3 1"/>
    </body>
    <camera name="overhead" pos="0.05 0.02 1.3" euler="8 -6 3"/>
  </worldbody>
</mujoco>
"""


def mujoco_cases(backend: str):
    if mujoco is None:
        pytest.skip("needs the mujoco extra")
    from robot_models.mujoco_world import MujocoScene, MujocoWorld

    world = MujocoWorld(mujoco.MjModel.from_xml_string(CELL))
    try:
        scene = MujocoScene(world, "overhead", backend=backend, max_depth_m=1.0)  # max_depth: the floor drops out
    except RuntimeError as error:
        pytest.skip(f"no OpenGL context here: {error}")
    lenses = [PinholeCameraModel(width=120, height=90, fx=110.0, fy=110.0, cx=60.3, cy=44.8),
              PinholeCameraModel(width=96, height=72, fx=90.0, fy=90.0, cx=47.2, cy=36.9,
                                 distortion=(-0.21, 0.05, 0.001, -0.002, 0.01), exposure_response=30.0)]
    for step in range(3):
        for _ in range(20):
            world.step()                                         # the crate falls: the picture changes
        for lens, pose in itertools.product(lenses, (None, turned(rx_deg=4.0, origin=(0.0, 0.0, 0.0)))):
            if pose is not None:
                pose = Pose.from_matrix(scene.camera_pose().to_matrix() @ pose.to_matrix())
            yield scene, lens, pose


@pytest.mark.parametrize("backend", ["raycast", "opengl"])
def test_mujoco_frames_are_byte_identical(backend):
    for scene, lens, pose in mujoco_cases(backend):
        old_view = mujoco_look_0_9_0(scene, lens, pose)
        new_view = scene.look(lens, pose)
        assert isinstance(new_view, IndexedSceneView)
        same(new_view.radiance, old_view.radiance)
        same(new_view.depth_m, old_view.depth_m)
        assert (new_view.index == -1).any() and (new_view.index >= 0).any()  # both hits and misses are in the sweep
        for settings in SETTINGS:
            pixels, depth = render_0_9_0(lens, old_view, settings)
            render = lens.render(scene, settings, pose)
            same(render.pixels, pixels)
            same(render.depth_m, depth)

            camera = SteppedCamera(optics=lens.camera_info(), scene=scene)
            camera.model = lens
            frame = camera(settings, pose, dt_s=0.1)
            pixels32, depth32 = stepped_0_9_0(lens, old_view, settings)
            same(frame.color.data, pixels32)
            same(frame.depth.data, depth32)

            part = camera_model_part(lens, scene, name="overhead")    # the CAMERA_MODEL part renders the same frame
            part.command(settings, pose)
            same(part.read().color.data, pixels32)
            same(part.read().depth.data, depth32)
