"""MujocoScene's ray cast keeps the static geoms' cast and re-casts only the rays near moving geoms (0.9.2), and gives
exactly what one whole ``mj_multiRay`` gives: the oracle here is that one call, written out, compared on the bytes.

WHY (driver_realsense at load 60+): a whole 640 x 480 cast of its sort cell is 35-70 ms CPU a frame over the ray threads,
and a fixed camera's static geoms show the same thing every frame. Every way the kept cast could go stale is driven
here: moving geoms of every primitive and a mesh, a mocap body moved by hand, a static geom resized or moved at run
time, a mesh edited at run time, a camera that moves, exact ties between a moving and a static geom, a geom next to
the camera, and a plane on a mocap body or a moving geom too large to move aside (worlds that are always cast whole).
"""

from __future__ import annotations

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robot_msgs.geometry import Pose  # noqa: E402

from robot_models.mujoco_world import MujocoScene, MujocoWorld  # noqa: E402
from robot_models.sensors.camera_model import PinholeCameraModel  # noqa: E402

CELL = """
<mujoco>
  <option timestep="0.002" gravity="0 0 0"/>
  <asset>
    <mesh name="wedge" vertex="0 0 0  0.08 0 0  0 0.06 0  0 0 0.05  0.08 0.06 0.05"/>
  </asset>
  <worldbody>
    <geom name="floor" type="plane" size="4 4 0.1" rgba="0.2 0.2 0.2 1"/>
    <geom name="wall" type="box" pos="0 1.1 0.9" size="2.4 0.05 0.9" rgba="0.4 0.4 0.4 1"/>
    <geom name="bed" type="box" pos="0 0 0.1" size="0.85 0.45 0.1" rgba="0.1 0.1 0.12 1"/>
    <geom name="static_mesh" type="mesh" mesh="wedge" pos="-0.5 -0.1 0.2" rgba="0.9 0.9 0.9 1"/>
    <body name="carousel" pos="0 0.1 0.3">
      <joint name="spin" type="hinge" axis="0 0 1" damping="0"/>
      <geom name="hub" type="cylinder" size="0.05 0.014"/>
      <geom name="arm" type="capsule" fromto="0 0 0.02 0.38 0 0.02" size="0.018"/>
      <geom name="cargo" type="box" pos="0.34 0 0.065" size="0.05 0.04 0.035" rgba="0.8 0.4 0.1 1"/>
      <geom name="ball" type="sphere" pos="-0.3 0 0.05" size="0.04"/>
      <geom name="egg" type="ellipsoid" pos="0 0.3 0.05" size="0.05 0.03 0.04"/>
      <geom name="moving_mesh" type="mesh" mesh="wedge" pos="0 -0.3 0.03"/>
    </body>
    <body name="slider" mocap="true" pos="0.4 -0.2 0.3">
      <geom name="mocap_box" type="box" size="0.04 0.04 0.04" rgba="0.2 0.3 0.8 1"/>
    </body>
    <!-- a moving and a static geom in exactly the same place: the lower geom id must win, as in one whole cast -->
    <body name="twin_moving" pos="0.6 0.25 0.3"><joint type="slide" axis="0 0 1"/>
      <geom name="tie_moving" type="box" size="0.05 0.05 0.05"/></body>
    <body name="twin_static" pos="0.6 0.25 0.3"><geom name="tie_static" type="box" size="0.05 0.05 0.05"/></body>
    <camera name="fixed" pos="0 -1.5 0.95" xyaxes="1 0 0 0 0.53 0.85"/>
  </worldbody>
</mujoco>
"""


def whole_cast(scene: MujocoScene, camera: PinholeCameraModel, pose: Pose | None = None):
    """The oracle: every ray in one ``mj_multiRay`` over every geom, then z-depth = distance x z per metre."""
    scene.world.place()
    matrix = (pose or scene.camera_pose()).to_matrix()
    rays = camera.rays().reshape(-1, 3)
    lengths = np.linalg.norm(rays, axis=1)
    directions = np.einsum("ij,kj->ik", rays / lengths[:, None], np.ascontiguousarray(matrix[:3, :3]))
    count = len(rays)
    geom_ids, distances = np.empty(count, dtype=np.int32), np.empty(count)
    mujoco.mj_multiRay(scene.world.model, scene.world.data, np.ascontiguousarray(matrix[:3, 3]),
                       directions.reshape(-1), None, True, -1, geom_ids, distances, None, count, scene.max_depth_m)
    depth = distances * (1.0 / lengths)
    depth[distances < 0.0] = 0.0
    return geom_ids.reshape(camera.height, camera.width), depth.reshape(camera.height, camera.width)


def split_cast(scene: MujocoScene, camera: PinholeCameraModel, pose: Pose | None = None):
    scene.world.place()
    with scene._cache()["ray_lock"]:
        return scene._ray_cast(camera, (pose or scene.camera_pose()).to_matrix())


def same(after, before) -> None:
    for a, b in zip(after, before):
        assert a.dtype == b.dtype and a.shape == b.shape
        assert a.tobytes() == b.tobytes()


def build(xml: str = CELL, threads: int = 3) -> tuple[MujocoScene, MujocoWorld]:
    world = MujocoWorld(mujoco.MjModel.from_xml_string(xml))
    return MujocoScene(world, "fixed", backend="raycast", ray_threads=threads, max_depth_m=6.0), world


LENS = PinholeCameraModel(width=160, height=120, fx=150.0, fy=151.0, cx=79.6, cy=60.2)


def spin(world: MujocoWorld, radians: float) -> None:
    world.data.qpos[world.model.joint("spin").qposadr[0]] += radians
    mujoco.mj_forward(world.model, world.data)


def kept_cast_in_use(scene: MujocoScene) -> bool:
    return any(grid.static is not None for grid in scene._cache()["rays"].values())


@pytest.mark.parametrize("threads", [1, 4])
def test_a_fixed_camera_over_moving_geoms_matches_one_whole_cast(threads):
    scene, world = build(threads=threads)
    rise = world.model.jnt_qposadr[world.model.body("twin_moving").jntadr[0]]
    used = 0
    for frame in range(24):
        spin(world, 0.29)
        world.data.qpos[rise] = 0.0 if frame % 3 else 0.02    # the moving twin leaves the tie and comes back
        mujoco.mj_forward(world.model, world.data)
        same(split_cast(scene, LENS), whole_cast(scene, LENS))
        used += kept_cast_in_use(scene)
    assert used >= 20, "the kept static cast was not used: this test would not see it go wrong"


def test_ties_between_a_moving_and_a_static_geom_keep_the_lower_id():
    scene, world = build()
    tie_moving = world.model.geom("tie_moving").id
    tie_static = world.model.geom("tie_static").id
    assert tie_moving < tie_static
    for _ in range(3):
        ids, _ = split_cast(scene, LENS)
        oracle_ids, _ = whole_cast(scene, LENS)
        same((ids,), (oracle_ids,))
    assert (oracle_ids == tie_moving).any() and not (oracle_ids == tie_static).any()


def test_a_moving_mocap_body_and_a_static_geom_resized_or_moved_are_seen():
    scene, world = build()
    for frame in range(14):
        if frame >= 4:
            world.data.mocap_pos[0] += (0.03, 0.01, 0.0)     # a mocap body: moved by hand, not by physics
        if frame == 8:
            world.model.geom_size[world.model.geom("bed").id] = (0.7, 0.5, 0.12)   # a static geom resized at run time
        if frame == 10:
            world.model.body_pos[world.model.body("twin_static").id] += (0.05, 0.0, 0.0)  # a static body moved by hand
        mujoco.mj_forward(world.model, world.data)
        same(split_cast(scene, LENS), whole_cast(scene, LENS))
    assert kept_cast_in_use(scene)


def test_a_mesh_edited_at_run_time_is_seen():
    scene, world = build()
    for frame in range(6):
        if frame == 3:
            world.model.mesh_vert[:] *= 1.5                  # both wedges grow (the static one too)
        same(split_cast(scene, LENS), whole_cast(scene, LENS))


def test_a_camera_that_moves_every_frame_matches():
    scene, world = build()
    base = scene.camera_pose().to_matrix()
    for frame in range(6):
        angle = np.radians(2.0 * frame)
        turn = np.array([[np.cos(angle), 0.0, np.sin(angle)], [0.0, 1.0, 0.0], [-np.sin(angle), 0.0, np.cos(angle)]])
        matrix = base.copy()
        matrix[:3, :3] = base[:3, :3] @ turn
        pose = Pose.from_matrix(matrix)
        spin(world, 0.1)
        same(split_cast(scene, LENS, pose), whole_cast(scene, LENS, pose))


def test_geoms_at_the_lens_and_off_frame_match():
    """A moving geom right in front of the lens, one beside it, one behind it: the pixel boxes stay conservative."""
    scene, world = build()
    camera = scene.camera_pose().to_matrix()
    carousel = world.model.body("carousel").id
    for place in ((0.0, 0.0, 0.05), (0.3, 0.0, 0.02), (0.0, 0.0, -0.3), (0.0, 0.2, 0.4), (-2.0, 0.0, 1.0)):
        world.model.body_pos[carousel] = camera[:3, 3] + camera[:3, :3] @ np.array(place)
        mujoco.mj_forward(world.model, world.data)
        for _ in range(3):
            spin(world, 0.4)
            same(split_cast(scene, LENS), whole_cast(scene, LENS))


def test_a_huge_moving_geom_is_always_cast_whole():
    """A moving geom too large to move out of every ray's reach (MuJoCo allows planes on static bodies only): the
    world is cast whole every frame."""
    xml = CELL.replace('<geom name="hub" type="cylinder" size="0.05 0.014"/>',
                       '<geom name="hub" type="cylinder" size="0.05 0.014"/>'
                       '<geom name="slab" type="box" pos="0 0 -3e5" size="2e5 2e5 1e3"/>')
    scene, world = build(xml)
    for _ in range(4):
        spin(world, 0.2)
        same(split_cast(scene, LENS), whole_cast(scene, LENS))
    assert not kept_cast_in_use(scene)


def test_a_plane_on_a_mocap_body_is_always_cast_whole():
    """A plane on a mocap body (the one way a plane moves; a mocap body is not welded to the world): a plane has no
    bounding sphere to box its rays in, so the world is cast whole every frame."""
    xml = CELL.replace('<geom name="mocap_box" type="box" size="0.04 0.04 0.04" rgba="0.2 0.3 0.8 1"/>',
                       '<geom name="mocap_box" type="box" size="0.04 0.04 0.04" rgba="0.2 0.3 0.8 1"/>'
                       '<geom name="mocap_plane" type="plane" pos="0 0 -0.05" size="0.2 0.2 0.01"/>')
    scene, world = build(xml)
    for frame in range(10):
        if 3 <= frame < 6:                                    # it moves, then holds still: kept again after that
            world.data.mocap_pos[0] += (0.0, 0.0, 0.03)
            mujoco.mj_forward(world.model, world.data)
        same(split_cast(scene, LENS), whole_cast(scene, LENS))
    assert not kept_cast_in_use(scene)


def test_the_oracle_can_fail():
    """Stale on purpose: the kept cast from one pose, the moving geoms turned past it without re-casting them, differs
    from the whole cast. The comparison is not blind to a stale static part."""
    scene, world = build()
    split_cast(scene, LENS)
    split_cast(scene, LENS)
    assert kept_cast_in_use(scene)
    grid = next(iter(scene._cache()["rays"].values()))
    spin(world, 0.9)
    stale = (grid.static.geom_ids.reshape(LENS.height, LENS.width), grid.static.depth.reshape(LENS.height, LENS.width))
    oracle = whole_cast(scene, LENS)
    assert stale[0].tobytes() != oracle[0].tobytes()
