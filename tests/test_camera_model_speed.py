"""robot_models.sensors.camera_model, made fast without moving a pixel (0.7.1).

driver_obsbot measured IdealScene at 1920 x 1080 ~3x slower with the gimbal turned than at home (a twin frame ~40 ms
there). The fix computes the turned card from per-row and per-column terms (a turned pinhole's ray is linear in the
pixel's row and column) and caches what only the lens decides: its rays and its distortion's resampling map. The
oracles below are the 0.7.0 code, copied verbatim, so the outputs are held to today's, and the speed ruler uses CPU
time (``time.thread_time``), because this machine runs at load 50-70 and wall time measures the other agents.
"""

from __future__ import annotations

import time

import numpy as np
import pytest
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraSettings

from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel

# ---- the 0.7.0 code, verbatim: the oracles ------------------------------------------------------------------------


def rays_0_7_0(camera: PinholeCameraModel) -> np.ndarray:
    rows, cols = np.mgrid[0:camera.height, 0:camera.width].astype(float)
    return np.stack([(cols - camera.cx) / camera.fx, (rows - camera.cy) / camera.fy, np.ones_like(rows)], axis=-1)


def turned_look_0_7_0(depth_m: float, camera: PinholeCameraModel, pose: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    directions = rays_0_7_0(camera) @ pose[:3, :3].T
    origin = pose[:3, 3]
    with np.errstate(divide="ignore", invalid="ignore"):
        along = (depth_m - origin[2]) / directions[..., 2]
    hit = (directions[..., 2] > 0.0) & np.isfinite(along) & (along > 0.0)
    along = np.where(hit, along, 0.0)
    points = origin + along[..., None] * directions
    home_cols = camera.fx * points[..., 0] / depth_m + camera.cx
    home_rows = camera.fy * points[..., 1] / depth_m + camera.cy
    ramp = np.mod((home_rows + home_cols) / float(camera.height + camera.width), 1.0)
    radiance = np.repeat(np.where(hit, ramp, 0.0)[..., None], 3, axis=-1)
    return radiance, along


def through_lens_0_7_0(camera: PinholeCameraModel, image: np.ndarray) -> np.ndarray:
    rows, cols = np.mgrid[0:camera.height, 0:camera.width].astype(float)
    distorted = np.stack([((cols - camera.cx) / camera.fx).ravel(), ((rows - camera.cy) / camera.fy).ravel()], axis=-1)
    ideal = camera.undistort(distorted)
    source_cols = np.rint(ideal[:, 0] * camera.fx + camera.cx).astype(int)
    source_rows = np.rint(ideal[:, 1] * camera.fy + camera.cy).astype(int)
    inside = (source_cols >= 0) & (source_cols < camera.width) & (source_rows >= 0) & (source_rows < camera.height)
    out = np.zeros_like(image).reshape(camera.height * camera.width, *image.shape[2:])
    out[inside] = image[source_rows[inside], source_cols[inside]]
    return out.reshape(image.shape)


def old_test_card(width: int, height: int) -> np.ndarray:
    rows, cols = np.mgrid[0:height, 0:width]
    return np.repeat(((rows + cols) / float(height + width))[..., None], 3, axis=-1)


# ---- poses --------------------------------------------------------------------------------------------------------


def gimbal(pan_deg: float, tilt_deg: float, roll_deg: float = 0.0, position=(0.0, 0.0, 0.0)) -> np.ndarray:
    pan, tilt, roll = np.radians([pan_deg, tilt_deg, roll_deg])
    about_y = np.array([[np.cos(pan), 0, np.sin(pan)], [0, 1, 0], [-np.sin(pan), 0, np.cos(pan)]])
    about_x = np.array([[1, 0, 0], [0, np.cos(tilt), -np.sin(tilt)], [0, np.sin(tilt), np.cos(tilt)]])
    about_z = np.array([[np.cos(roll), -np.sin(roll), 0], [np.sin(roll), np.cos(roll), 0], [0, 0, 1]])
    matrix = np.eye(4)
    matrix[:3, :3], matrix[:3, 3] = about_y @ about_x @ about_z, position
    return matrix


TURNED_POSES = {
    "pan 30 tilt 15": gimbal(30.0, 15.0),
    "pan -50 tilt -20 roll 7": gimbal(-50.0, -20.0, 7.0),
    "pan 80 (grazing)": gimbal(80.0, 0.0),
    "pan 120 (away)": gimbal(120.0, 0.0),
    "moved and turned": gimbal(12.0, -8.0, 3.0, position=(0.03, -0.02, 0.1)),
    "moved only": gimbal(0.0, 0.0, position=(0.004, 0.0, 0.0)),
}
LENSES = {
    "ideal 160x90": PinholeCameraModel.ideal(160, 90),
    "off-centre, fx != fy": PinholeCameraModel(width=96, height=72, fx=83.0, fy=88.5, cx=45.2, cy=37.9),
}


def circular_difference(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """|a - b| on the card's repeating ramp (period 1): 0.9999999 and 0.0 are neighbours, not 1 apart."""
    difference = np.abs(a - b)
    return np.minimum(difference, 1.0 - difference)


# ---- outputs held to 0.7.0 ----------------------------------------------------------------------------------------


@pytest.mark.parametrize("lens", LENSES)
@pytest.mark.parametrize("pose", TURNED_POSES)
def test_a_turned_card_is_the_0_7_0_card(lens, pose):
    camera, matrix, depth_m = LENSES[lens], TURNED_POSES[pose], 0.5
    view = IdealScene(depth_m).look(camera, Pose.from_matrix(matrix))
    radiance, depth = turned_look_0_7_0(depth_m, camera, matrix)
    assert view.radiance.shape == radiance.shape and view.depth_m.shape == depth.shape
    np.testing.assert_array_equal(view.depth_m > 0.0, depth > 0.0)                 # the same pixels see the card
    np.testing.assert_allclose(view.depth_m, depth, rtol=1e-12, atol=0.0)
    assert circular_difference(view.radiance, radiance).max() <= 1e-9
    np.testing.assert_array_equal(view.radiance[..., 0], view.radiance[..., 1])    # grey: three equal channels
    np.testing.assert_array_equal(view.radiance[..., 0], view.radiance[..., 2])


def test_the_default_card_at_home_is_byte_identical_and_float64():
    camera, scene = PinholeCameraModel.ideal(), IdealScene()
    settings = CameraSettings(exposure_time=0.004, gain=0.0)
    for pose in (None, scene.camera_pose(), Pose.from_matrix(np.eye(4))):
        view = scene.look(camera, pose)
        assert view.radiance.dtype == np.float64 and view.depth_m.dtype == np.float64
        assert view.radiance.tobytes() == old_test_card(64, 48).tobytes()
        assert view.depth_m.tobytes() == np.full((48, 64), 0.5).tobytes()
        render = camera.render(scene, settings, pose)
        assert render.pixels.tobytes() == np.clip(old_test_card(64, 48) * (0.004 * 250.0), 0.0, 1.0).tobytes()
        assert render.depth_m.tobytes() == np.full((48, 64), 0.5).tobytes()


def test_each_look_hands_out_its_own_arrays():
    """A cache must never leak: a caller that writes into a frame cannot change the next one."""
    camera, scene = PinholeCameraModel.ideal(32, 24), IdealScene()
    for pose in (None, Pose.from_matrix(gimbal(20.0, 10.0))):
        first = scene.look(camera, pose)
        expected = scene.look(camera, pose)
        first.radiance[...] = 7.0
        first.depth_m[...] = 7.0
        again = scene.look(camera, pose)
        np.testing.assert_array_equal(again.radiance, expected.radiance)
        np.testing.assert_array_equal(again.depth_m, expected.depth_m)


def test_rays_are_computed_once_per_lens_and_resolution_and_cannot_be_written():
    camera = PinholeCameraModel(width=48, height=36, fx=40.0, fy=41.0, cx=23.1, cy=17.6)
    rays = camera.rays()
    assert rays.tobytes() == rays_0_7_0(camera).tobytes()
    same_lens = PinholeCameraModel(width=48, height=36, fx=40.0, fy=41.0, cx=23.1, cy=17.6, exposure_response=99.0)
    assert same_lens.rays() is rays                          # the response is the sensor's, not the lens's
    assert camera.scaled_to(96, 72).rays() is not rays
    assert camera.scaled_to(96, 72).rays().shape == (72, 96, 3)
    with pytest.raises(ValueError):
        rays[0, 0, 0] = 1.0                                  # shared between looks, so read-only


def test_a_distorted_lens_resamples_exactly_as_0_7_0():
    camera = PinholeCameraModel(width=80, height=60, fx=70.0, fy=71.0, cx=39.4, cy=30.2,
                                distortion=(0.18, -0.04, 0.002, -0.001, 0.01))
    image = np.random.default_rng(3).random((60, 80, 3))
    depth = np.random.default_rng(4).random((60, 80))
    for _ in range(2):                                       # computed, then from the cache
        assert camera._through_lens(image).tobytes() == through_lens_0_7_0(camera, image).tobytes()
        assert camera._through_lens(depth).tobytes() == through_lens_0_7_0(camera, depth).tobytes()


# ---- speed --------------------------------------------------------------------------------------------------------


def fastest_cpu_ms(*works, repeats: int = 9) -> list[float]:
    """Each work's fastest call in CPU time (this thread's own work), the calls interleaved so a burst of load on
    this machine lands on all of them alike, after one warm-up call each."""
    for work in works:
        work()
    best = [float("inf")] * len(works)
    for _ in range(repeats):
        for index, work in enumerate(works):
            start = time.thread_time()
            work()
            best[index] = min(best[index], time.thread_time() - start)
    return [seconds * 1e3 for seconds in best]


def test_a_turned_look_costs_a_fraction_of_0_7_0_and_about_what_home_does():
    """0.7.0's turned card cost 2.8x home at 640 x 360 and 5x at 1920 x 1080 (CPU time). Now it is a few passes over
    one (height, width) grid: well under half of 0.7.0's turned cost (measured ~1/8), within 2.5x of home."""
    camera, scene = PinholeCameraModel.ideal(640, 360), IdealScene()
    matrix = gimbal(30.0, 15.0)
    turned = Pose.from_matrix(matrix)
    home_ms, turned_ms, old_turned_ms = fastest_cpu_ms(lambda: scene.look(camera),
                                                       lambda: scene.look(camera, turned),
                                                       lambda: turned_look_0_7_0(0.5, camera, matrix))
    measured = f"turned {turned_ms:.2f} ms, home {home_ms:.2f} ms, 0.7.0 turned {old_turned_ms:.2f} ms (CPU)"
    assert turned_ms <= 0.5 * old_turned_ms, measured
    assert turned_ms <= 2.5 * home_ms, measured
