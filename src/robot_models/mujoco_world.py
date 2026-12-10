"""One arm = one MuJoCo world; each joint's firmware twin drives ITS joint in it (docs/peps/0008). The ``mujoco`` extra.

    from robot_models.mujoco_world import MujocoWorld

    world = MujocoWorld.from_path("arm.xml")          # or .from_xml(text), or MujocoWorld(mujoco.MjModel)
    shoulder = world.joint("shoulder")                # a MujocoJointModel: satisfies robot_models.joint_model.JointModel
    elbow = world.joint("elbow")
    shoulder.step(0.5, 0.001)                         # stages the shoulder's torque; the world waits for the elbow
    elbow.step(0.0, 0.001)                            # the last joint of the tick: the world steps once
    print(elbow.position_rad)                         # moved: the links are coupled

The tick contract. A tick is one ``dt_s``. In it, every joint handed out by ``world.joint(name)`` calls
``step(torque_nm, dt_s)`` once, in any order; that only stages the torque (``qfrc_applied`` on the joint's dof). When
the last of them has staged, the world steps once: ``dt_s / timestep`` MuJoCo steps with every staged torque held, then
the staged torques clear. A driver whose tick leaves some joint without a twin closes it itself with
``world.step(dt_s)`` (the joints that staged nothing get no torque). A joint staging twice in one tick, or with another
``dt_s`` than the tick's, raises ``TickError``: two clocks on one world would be a bug, never a slower world.

WHY one world, not one model per joint (Zach, 2026-12-10, the burger): the physics under a firmware twin is
robot_models', and an arm's joints push on each other; a ``RigidJointModel`` per joint cannot show the elbow swinging
when the shoulder is driven. A twin stays the same code against either: both are a ``JointModel``.

A camera in the same world: ``MujocoScene(world, "overhead")`` is a ``robot_models.sensors.camera_model.Scene``, so a
camera's firmware twin calls ``model.render(scene, settings)`` and sees the arm its servo twins are moving.

What loads: an MJCF file or string, or a compiled ``mujoco.MjModel`` (a robot description lowered to MJCF loads as its
XML). mujoco is imported here only; ``import robot_models`` never needs it (tests/test_import_direction.py).
"""

from __future__ import annotations

import math
from pathlib import Path

import mujoco
import numpy as np
from robot_msgs.geometry import Pose

from robot_models.sensors.camera_model import PinholeCameraModel, SceneView


class TickError(RuntimeError):
    """A joint broke the tick contract (stepped twice in one tick, or with another dt than the tick's)."""


class MujocoWorld:
    """A compiled MuJoCo model and its data, stepped once per tick. ``model`` and ``data`` are MuJoCo's own."""

    def __init__(self, model: mujoco.MjModel):
        self.model = model
        self.data = mujoco.MjData(model)
        self._joints: dict[str, MujocoJointModel] = {}
        self._staged: set[str] = set()
        self._tick_dt_s: float | None = None
        mujoco.mj_forward(self.model, self.data)

    @classmethod
    def from_xml(cls, xml: str) -> MujocoWorld:
        return cls(mujoco.MjModel.from_xml_string(xml))

    @classmethod
    def from_path(cls, path: str | Path) -> MujocoWorld:
        return cls(mujoco.MjModel.from_xml_path(str(path)))

    @property
    def timestep_s(self) -> float:
        return float(self.model.opt.timestep)

    @property
    def time_s(self) -> float:
        return float(self.data.time)

    def joint(self, name: str) -> MujocoJointModel:
        """The joint called ``name`` as a ``JointModel`` (one object per name), registered in this world's tick."""
        if name not in self._joints:
            joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint_id < 0:
                raise KeyError(f"no joint {name!r} in this world")
            kind = self.model.jnt_type[joint_id]
            if kind not in (mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE):
                raise KeyError(f"joint {name!r} is not a hinge or a slide (one dof): a servo drives one dof")
            self._joints[name] = MujocoJointModel(self, name, int(self.model.jnt_qposadr[joint_id]),
                                                  int(self.model.jnt_dofadr[joint_id]))
        return self._joints[name]

    def _substeps(self, dt_s: float) -> int:
        count = round(dt_s / self.timestep_s)
        if count < 1 or not math.isclose(count * self.timestep_s, dt_s, rel_tol=1e-9, abs_tol=1e-12):
            raise ValueError(f"dt {dt_s} s must be a whole multiple of the world's timestep {self.timestep_s} s")
        return count

    def _stage(self, joint: MujocoJointModel, torque_nm: float, dt_s: float) -> None:
        if joint.name in self._staged:
            raise TickError(f"joint {joint.name!r} stepped twice in one tick; the world steps once every joint has")
        if self._tick_dt_s is not None and not math.isclose(dt_s, self._tick_dt_s, rel_tol=1e-12):
            raise TickError(f"joint {joint.name!r} stepped with dt {dt_s} s in a tick of dt {self._tick_dt_s} s")
        self._substeps(dt_s)
        self._tick_dt_s = dt_s
        self.data.qfrc_applied[joint.dof_address] = float(torque_nm)
        self._staged.add(joint.name)
        if self._staged >= self._joints.keys():
            self.step(dt_s)

    def step(self, dt_s: float | None = None) -> None:
        """Close the tick: advance ``dt_s`` (default: the staged tick's, else one timestep) with the staged torques."""
        dt_s = dt_s if dt_s is not None else (self._tick_dt_s or self.timestep_s)
        if self._tick_dt_s is not None and not math.isclose(dt_s, self._tick_dt_s, rel_tol=1e-12):
            raise TickError(f"world stepped with dt {dt_s} s in a tick of dt {self._tick_dt_s} s")
        for _ in range(self._substeps(dt_s)):
            mujoco.mj_step(self.model, self.data)
        self.data.qfrc_applied[:] = 0.0
        self._staged.clear()
        self._tick_dt_s = None


class MujocoJointModel:
    """One joint of a ``MujocoWorld`` behind the ``JointModel`` protocol: ``step`` stages its torque for the tick."""

    def __init__(self, world: MujocoWorld, name: str, position_address: int, dof_address: int):
        self.world, self.name = world, name
        self.position_address, self.dof_address = position_address, dof_address

    @property
    def position_rad(self) -> float:
        return float(self.world.data.qpos[self.position_address])

    @position_rad.setter
    def position_rad(self, value: float) -> None:
        self.world.data.qpos[self.position_address] = float(value)
        mujoco.mj_forward(self.world.model, self.world.data)

    @property
    def velocity_rad_s(self) -> float:
        return float(self.world.data.qvel[self.dof_address])

    @velocity_rad_s.setter
    def velocity_rad_s(self, value: float) -> None:
        self.world.data.qvel[self.dof_address] = float(value)
        mujoco.mj_forward(self.world.model, self.world.data)

    def step(self, torque_nm: float, dt_s: float) -> None:
        self.world._stage(self, torque_nm, dt_s)

    def __repr__(self) -> str:
        return f"MujocoJointModel({self.name!r}, q={self.position_rad:.6g}, v={self.velocity_rad_s:.6g})"


# WHY a fixed flip: MuJoCo's camera frame looks down its -z with y up; the optical frame looks down +z with y down.
MUJOCO_CAMERA_TO_OPTICAL = np.diag([1.0, -1.0, -1.0])


class MujocoScene:
    """A ``MujocoWorld`` seen from its camera ``camera_name``: ray-cast on the CPU (``mj_multiRay``), so it needs no GPU
    or display and runs in the device-free sandbox. Radiance is each hit geom's colour (its material's when it has
    one), unlit: the ideal albedo a sensor model scales; depth is z-depth along the optical axis, 0 where nothing is hit.

    WHY ray casting and not MuJoCo's OpenGL renderer: a twin's tests run headless, where no GL context exists; a
    shaded OpenGL view is a later, optional backend behind the same ``Scene`` protocol."""

    def __init__(self, world: MujocoWorld, camera_name: str, max_depth_m: float = 100.0):
        self.world, self.camera_name, self.max_depth_m = world, camera_name, float(max_depth_m)
        self.camera_id = mujoco.mj_name2id(world.model, mujoco.mjtObj.mjOBJ_CAMERA, camera_name)
        if self.camera_id < 0:
            raise KeyError(f"no camera {camera_name!r} in this world")

    def camera_pose(self) -> Pose:
        """The named camera's optical frame (x right, y down, z forward) in the world, as the world now stands."""
        matrix = np.eye(4)
        matrix[:3, :3] = self.world.data.cam_xmat[self.camera_id].reshape(3, 3) @ MUJOCO_CAMERA_TO_OPTICAL
        matrix[:3, 3] = self.world.data.cam_xpos[self.camera_id]
        return Pose.from_matrix(matrix)

    def look(self, camera: PinholeCameraModel, camera_pose: Pose | None = None) -> SceneView:
        model, data = self.world.model, self.world.data
        pose = (camera_pose or self.camera_pose()).to_matrix()
        rays_optical = camera.rays().reshape(-1, 3)                   # z = 1: a ray's length is its z-depth per metre
        lengths = np.linalg.norm(rays_optical, axis=1)
        directions = (rays_optical / lengths[:, None]) @ pose[:3, :3].T
        count = directions.shape[0]
        geom_ids = np.full(count, -1, dtype=np.int32)
        distances = np.full(count, -1.0)
        origin = np.ascontiguousarray(pose[:3, 3], dtype=float)
        mujoco.mj_multiRay(model, data, origin, np.ascontiguousarray(directions.ravel()), None, True, -1, geom_ids,
                           distances, None, count, self.max_depth_m)
        hit = (geom_ids >= 0) & (distances >= 0.0)
        depth = np.where(hit, distances / lengths, 0.0)
        colours = np.zeros((count, 3))
        colours[hit] = model.geom_rgba[geom_ids[hit], :3]
        materials = np.full(count, -1)
        materials[hit] = model.geom_matid[geom_ids[hit]]
        colours[materials >= 0] = model.mat_rgba[materials[materials >= 0], :3]
        return SceneView(radiance=colours.reshape(camera.height, camera.width, 3),
                         depth_m=depth.reshape(camera.height, camera.width))


__all__ = ["MUJOCO_CAMERA_TO_OPTICAL", "MujocoJointModel", "MujocoScene", "MujocoWorld", "TickError"]
