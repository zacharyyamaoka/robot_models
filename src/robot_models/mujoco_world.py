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
camera's firmware twin calls ``model.render(scene, settings)`` and sees the arm its servo twins are moving. It draws with
OpenGL when a context can be made (``MUJOCO_GL=egl`` headless) and ray casts on the CPU otherwise; both give the same
geom and depth at every pixel (tests/test_mujoco_scene_backends.py).

Resetting without copying: every joint model snapshots and restores itself in place (``joint.snapshot()``,
``joint.restore(snapshot)``); a ``MujocoJointModel`` restores only its own dof, and ``copy.deepcopy`` of one returns the
same handle, never a second world.

What loads: an MJCF file or string, or a compiled ``mujoco.MjModel`` (a robot description lowered to MJCF loads as its
XML). mujoco is imported here only; ``import robot_models`` never needs it (tests/test_import_direction.py).
"""

from __future__ import annotations

import math
import os
import threading
import warnings
from collections import OrderedDict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import mujoco
import numpy as np
from robot_msgs.geometry import Pose

from robot_models.joint_model import JointSnapshot
from robot_models.sensors.camera_model import IndexedSceneView, PinholeCameraModel, SceneView

# The joint types a servo can drive, as plain ints (see ``MujocoWorld.joint``).
ONE_DOF_JOINT_TYPES = (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE))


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
            # WHY int(): jnt_type holds numpy.int32; on mujoco >= 3.17 ``numpy.int32(3) in (mjJNT_HINGE, ...)`` is False
            # although ``==`` is True (the enum's __hash__/__eq__ disagree), so every hinge was refused.
            kind = int(self.model.jnt_type[joint_id])
            if kind not in ONE_DOF_JOINT_TYPES:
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
        self.place()

    def place(self) -> None:
        """Put every body, geom and camera where ``qpos`` now says (``mj_kinematics`` + ``mj_camlight``).

        WHY: ``mj_step`` computes positions at the START of a step and then integrates, so right after a step
        ``data.xpos`` / ``cam_xpos`` are one step behind ``qpos``. ``step`` ends with this, and a ``MujocoScene`` calls it
        before every look, so a frame always shows the world as it now stands (also after a driver writes ``qpos``)."""
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_camlight(self.model, self.data)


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

    def snapshot(self) -> JointSnapshot:
        """This joint's own position and velocity in the shared world (the other joints are their parts' to keep)."""
        return JointSnapshot(self.position_rad, self.velocity_rad_s)

    def restore(self, snapshot: JointSnapshot) -> None:
        """Put THIS joint back (its qpos and qvel), leaving every other joint of the world where it is."""
        self.world.data.qpos[self.position_address] = snapshot.position_rad
        self.world.data.qvel[self.dof_address] = snapshot.velocity_rad_s
        mujoco.mj_forward(self.world.model, self.world.data)

    def __deepcopy__(self, memo: dict) -> MujocoJointModel:
        # WHY shared by reference (docs/peps/0008, 2026-12-10): a joint is a handle on one dof of a world the whole arm
        # shares; a deep copy would copy the world and every joint in it, a second arm whose tick waits forever for
        # joints nobody steps. To reset, a part keeps ``snapshot()`` and calls ``restore``; it never copies.
        return self

    def __repr__(self) -> str:
        return f"MujocoJointModel({self.name!r}, q={self.position_rad:.6g}, v={self.velocity_rad_s:.6g})"


# WHY a fixed flip: MuJoCo's camera frame looks down its -z with y up; the optical frame looks down +z with y down.
MUJOCO_CAMERA_TO_OPTICAL = np.diag([1.0, -1.0, -1.0])

SCENE_BACKENDS = ("auto", "opengl", "raycast")
# WHY a quarter pixel: MuJoCo's OpenGL frustum has square pixels (left/right follow the viewport's aspect), so the
# OpenGL backend draws with fx = fy; a lens whose fx and fy differ by less than this at the frame's edge (a RealSense:
# ~0.15 px) is drawn by OpenGL, any other by the ray cast.
SQUARE_PIXEL_TOLERANCE_PX = 0.25
_CAMERA_CACHE_SIZE = 8


def _default_ray_threads() -> int:
    try:
        cores = len(os.sched_getaffinity(0))
    except AttributeError:  # not Linux
        cores = os.cpu_count() or 1
    return max(1, min(8, cores))


def _pixel_bound(coordinate: float, size: int) -> int:
    """A pixel-grid coordinate (pixel centres on integers) clamped into ``[-1, size]`` as an integer (floor)."""
    if not coordinate > -1.0:                         # -inf, NaN-free by construction
        return -1
    if not coordinate < size:
        return size
    return int(math.floor(coordinate))


def opengl_frustum(camera: PinholeCameraModel, near_m: float) -> tuple[float, float, float]:
    """``(frustum_center, frustum_bottom, frustum_top)`` at ``near_m`` that put OpenGL's pixel centres on the pinhole's
    grid (pixel ``(row, col)`` looks along ``((col - cx) / f, (row - cy) / f, 1)``, ``f = fy``). Pure."""
    focal = camera.fy
    center = ((camera.width - 1) / 2.0 - camera.cx) / focal * near_m
    top = (camera.cy + 0.5) / focal * near_m
    bottom = (camera.cy + 0.5 - camera.height) / focal * near_m
    return center, bottom, top


def square_pixel_error_px(camera: PinholeCameraModel) -> float:
    """How far (pixels, at the frame's farthest column) drawing ``camera`` with fx = fy moves a pixel's ray. Pure."""
    farthest_column = max(camera.cx + 0.5, camera.width - 0.5 - camera.cx)
    return farthest_column * abs(camera.fx - camera.fy) / camera.fx


class _RayGrid:
    """One lens's rays, computed once: unit optical directions (N, 3) and each ray's z per metre (z-depth = d · z)."""

    def __init__(self, camera: PinholeCameraModel):
        rays = camera.rays().reshape(-1, 3)
        lengths = np.linalg.norm(rays, axis=1)
        self.unit_directions = rays / lengths[:, None]
        self.z_per_metre = 1.0 / lengths
        self.world_directions = np.empty_like(self.unit_directions)   # for ``rotation``, filled by the ray cast
        self.rotation: np.ndarray | None = None
        self.static: _StaticRays | None = None        # what the static geoms alone show, while it holds
        self.seen: tuple | None = None                # the last cast's cheap static key (origin, rotation, poses, ...)


# Everything mj_multiRay reads from the model about a geom (its shape, where its mesh / height field lives, whether
# it is skipped): a static cast is reused only while all of it is unchanged. Names missing in a MuJoCo version are
# skipped. The small ones are compared every frame through the cheap key; the large ones (mesh, BVH, height field
# data) against a copy taken when the static cast was made.
_RAY_MODEL_SMALL = ("geom_type", "geom_size", "geom_rgba", "geom_dataid", "geom_bodyid", "geom_aabb", "geom_rbound",
                    "geom_group", "body_weldid", "mesh_vertadr", "mesh_vertnum", "mesh_faceadr", "mesh_facenum",
                    "mesh_bvhadr", "mesh_bvhnum", "mesh_scale", "hfield_size", "hfield_nrow", "hfield_ncol",
                    "hfield_adr")
_RAY_MODEL_LARGE = ("mesh_vert", "mesh_face", "mesh_normal", "bvh_aabb", "bvh_child", "bvh_nodeid", "bvh_depth",
                    "hfield_data")
# WHY 1e5 m: a dynamic geom is moved 1e6 m behind the camera for the static cast; one this large could still reach
# the rays from there (and a plane, rbound 0, always can), so such a world is always cast whole.
_MOVABLE_RBOUND_LIMIT_M = 1e5


class _StaticRays:
    """One static cast: per ray the nearest STATIC geom (body welded to the world) and its distance and z-depth, for
    the cheap key it was made under and a copy of the large model arrays it read."""

    def __init__(self, key: tuple, large: dict, geom_ids: np.ndarray, distances: np.ndarray, depth: np.ndarray):
        self.key, self.large = key, large
        self.geom_ids, self.distances, self.depth = geom_ids, distances, depth

    def holds(self, key: tuple, model: mujoco.MjModel) -> bool:
        return key == self.key and all(np.array_equal(getattr(model, name), copy)
                                       for name, copy in self.large.items())


def _angular_span(offset: float, ahead: float, radius: float) -> tuple[float, float] | None:
    """The tangents ``a`` (x / z of a ray) for which the ray (a, 1) from the origin, t >= 0, can come within ``radius``
    of the point (offset, ahead) in one plane: ``(lo, hi)``, +-inf for unbounded, None for none.

    Conservative for a sphere in 3D: projecting onto the plane shortens every distance, so a ray that meets the sphere
    passes within ``radius`` of its projected centre."""
    reach = math.hypot(offset, ahead)
    if reach <= radius:
        return -math.inf, math.inf
    centre, half = math.atan2(offset, ahead), math.asin(radius / reach)
    low, high = max(centre - half, -math.pi / 2), min(centre + half, math.pi / 2)
    if low >= high:
        return None
    return (-math.inf if low <= -math.pi / 2 else math.tan(low)), (math.inf if high >= math.pi / 2 else math.tan(high))


def opengl_unavailable_reason(environment: dict[str, str] | None = None) -> str | None:
    """Why no OpenGL context should even be tried here, or None when trying is safe.

    WHY (2026-12-10, robot_models CI): with MUJOCO_GL unset (GLFW) and no display, ``mujoco.GLContext`` aborts the whole
    process at C level (``Fatal Python error: Aborted``), which no ``except`` can catch, so ``backend="auto"`` never got
    to fall back to the ray cast. EGL and OSMesa are headless and fail with a Python exception, so they are tried.
    """
    environment = os.environ if environment is None else environment
    choice = environment.get("MUJOCO_GL", "").strip().lower()
    if choice in ("egl", "osmesa"):
        return None
    if choice in ("disable", "disabled", "off", "false", "0"):
        return f"MUJOCO_GL={choice} turns OpenGL off"
    if environment.get("DISPLAY") or environment.get("WAYLAND_DISPLAY"):
        return None
    shown = choice or "unset (GLFW)"
    return f"MUJOCO_GL is {shown} and there is no DISPLAY: GLFW would abort the process; set MUJOCO_GL=egl"


class _OpenGLView:
    """One offscreen OpenGL frame of a world: each pixel's geom id and z-depth in ONE draw (MuJoCo's segmentation
    colours + its depth buffer), through MuJoCo's public render API (``mujoco.GLContext``, ``MjrContext``,
    ``mjv_updateScene``, ``mjr_render``, ``mjr_readPixels``). WHY not ``mujoco.Renderer``: it draws twice for ids and
    depth and decodes in Python, ~3x slower at 640 x 480."""

    def __init__(self, model: mujoco.MjModel, width: int, height: int):
        self.model, self.width, self.height = model, width, height
        self.context = None
        unavailable = opengl_unavailable_reason()
        if unavailable is not None:
            raise RuntimeError(unavailable)
        if getattr(mujoco, "GLContext", None) is None:
            raise RuntimeError("this mujoco has no GLContext (MUJOCO_GL disabled?)")
        visual = model.vis
        kept = (visual.global_.offwidth, visual.global_.offheight, visual.quality.offsamples)
        # WHY these three, only while the context is made (then put back: the world's model is shared):
        # - the offscreen framebuffer is <visual><global offwidth/offheight> (640 x 480 by default): grow it to fit;
        # - no multisampling: an MSAA buffer resolves depth from ONE sample, offset from the pixel centre (measured
        #   (+0.125, -0.375) px, ~0.4 mm on a tilted floor at 160 x 120), and averages the id colours at edges.
        visual.global_.offwidth, visual.global_.offheight = max(kept[0], width), max(kept[1], height)
        visual.quality.offsamples = 0
        try:
            with warnings.catch_warnings():           # a failed GLFW/GLX context warns, then raises: the raise is enough
                warnings.simplefilter("ignore")
                self.context = mujoco.GLContext(width, height)
                self.context.make_current()
                self.render_context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_150.value)
        finally:
            visual.global_.offwidth, visual.global_.offheight, visual.quality.offsamples = kept
        mujoco.mjr_setBuffer(mujoco.mjtFramebuffer.mjFB_OFFSCREEN.value, self.render_context)
        # WHY ZEROFAR: MuJoCo's reverse-Z depth buffer, which the linearisation in ``draw`` undoes (as mujoco.Renderer).
        self.render_context.readDepthMap = mujoco.mjtDepthMap.mjDEPTH_ZEROFAR
        self.scene = mujoco.MjvScene(model, maxgeom=max(1000, 2 * model.ngeom + 100))
        self.scene.flags[mujoco.mjtRndFlag.mjRND_SEGMENT] = True
        self.scene.flags[mujoco.mjtRndFlag.mjRND_IDCOLOR] = True
        self.rect = mujoco.MjrRect(0, 0, width, height)
        self.option = mujoco.MjvOption()
        self.option.geomgroup[:] = 1                  # every geom, as mj_multiRay sees them
        for decor in ("sitegroup", "jointgroup", "tendongroup", "actuatorgroup", "flexgroup", "skingroup"):
            if hasattr(self.option, decor):
                getattr(self.option, decor)[:] = 0    # nothing a ray cast cannot hit
        self.camera = mujoco.MjvCamera()
        self.camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        mujoco.mjv_defaultFreeCamera(model, self.camera)
        self.colour = np.empty((height, width, 3), dtype=np.uint8)
        self.depth_buffer = np.empty((height, width), dtype=np.float32)

    def draw(self, data: mujoco.MjData, camera: PinholeCameraModel,
             pose: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Geom id per pixel (-1: none) and z-depth [m] per pixel, rows top first."""
        model, scene = self.model, self.scene
        self.context.make_current()
        mujoco.mjv_updateScene(model, data, self.option, None, self.camera, mujoco.mjtCatBit.mjCAT_ALL.value, scene)
        near = model.vis.map.znear * model.stat.extent
        far = model.vis.map.zfar * model.stat.extent
        center, bottom, top = opengl_frustum(camera, near)
        for gl_camera in scene.camera:                # both eyes: a mono render draws their average
            gl_camera.pos[:] = pose[:3, 3]
            gl_camera.forward[:] = pose[:3, 2]        # optical z
            gl_camera.up[:] = -pose[:3, 1]            # optical y points down
            gl_camera.frustum_center, gl_camera.frustum_bottom, gl_camera.frustum_top = center, bottom, top
            gl_camera.frustum_near, gl_camera.frustum_far = near, far
            gl_camera.orthographic = 0
            if hasattr(gl_camera, "projection"):      # mujoco >= 4: no lens model here; render() applies ours
                gl_camera.projection = 0
                gl_camera.distortion[:] = 0.0
        mujoco.mjr_render(self.rect, scene, self.render_context)
        mujoco.mjr_readPixels(self.colour, self.depth_buffer, self.rect, self.render_context)

        # segmentation colour = segid + 1 (0: background); segid -> geom id, decor (no geom) -> -1
        segment_to_geom = np.full(scene.ngeom + 1, -1, dtype=np.int32)
        geom_type = int(mujoco.mjtObj.mjOBJ_GEOM)
        for drawn in scene.geoms[:scene.ngeom]:
            if drawn.segid >= 0 and drawn.objtype == geom_type:
                segment_to_geom[drawn.segid + 1] = drawn.objid
        colour = self.colour[::-1]                     # OpenGL rows run bottom first
        if scene.ngeom < 255:                          # WHY: one byte holds every id, skip the 24-bit decode
            segment = colour[..., 0]
        else:
            segment = (colour[..., 0].astype(np.int32) | (colour[..., 1].astype(np.int32) << 8)
                       | (colour[..., 2].astype(np.int32) << 16))
        geom_ids = segment_to_geom[np.minimum(segment, scene.ngeom)]
        # reverse-Z, as mujoco.Renderer undoes it (float32 coefficients like glFrustum's, float64 arithmetic)
        z_far, z_near = np.float32(far), np.float32(near)
        c_coef = np.float32(-0.5) * (-(z_far + z_near) / (z_far - z_near)) - np.float32(0.5)
        d_coef = np.float32(-0.5) * (-(np.float32(2) * z_far * z_near) / (z_far - z_near))
        depth = self.depth_buffer[::-1].astype(np.float64)
        depth += float(c_coef)                          # WHY in place (0.9.1): the same two operations, one array
        np.divide(float(d_coef), depth, out=depth)
        return geom_ids, depth

    def close(self) -> None:
        if self.context is not None:
            self.context.make_current()
            self.render_context.free()
            self.context.free()
            self.context = None


class MujocoScene:
    """A ``MujocoWorld`` seen from its camera ``camera_name``. Radiance is each hit geom's colour (its material's when it
    has one), unlit: the ideal albedo a sensor model scales; depth is z-depth along the optical axis, 0 where nothing
    is hit (or farther than ``max_depth_m``). Every look first places the world (``MujocoWorld.place``), so a look
    right after a step is current.

    Two backends draw the same thing:

    - ``"opengl"``: MuJoCo's offscreen renderer (``mujoco.GLContext``; headless: ``MUJOCO_GL=egl``) draws each pixel's
      geom id and its depth in one pass, ~2.6 ms a 640 x 480 frame on the GPU (~4 ms on Mesa's llvmpipe in the
      device-free sandbox). Depth is float32 (~1e-7 m at 1 m). Pixels are square here, so a lens whose fx and fy
      differ by more than ``SQUARE_PIXEL_TOLERANCE_PX`` at the edge is ray cast instead (per look, under ``auto``).
      Curved primitives are tessellated (mm-level depth on spheres and cylinders); anything nearer than the model's
      ``znear * extent`` is clipped.
    - ``"raycast"``: ``mj_multiRay`` on the CPU over cached ray directions, split across ``ray_threads`` threads
      (each with its own ``MjData``, since a ray cast uses its data's scratch stack), ~11 ms a 640 x 480 frame. Exact,
      and needs no GL at all: what ``auto`` falls back to when ``MUJOCO_GL`` is unset and there is no display.

    ``backend="auto"`` (the default) uses OpenGL when a context can be made and falls back to the ray cast, for good,
    when it cannot. ``"opengl"`` raises ``RuntimeError`` at construction when no context can be made. ``last_backend``
    names the backend the latest look used.

    WHY both (2026-12-10, the driver migration): the ray cast alone cost ~55 ms a 640 x 480 frame and halved the
    RealSense twin's frame rate; OpenGL is fast but absent in the sandbox, so the ray cast stays as the fallback and,
    being exact, as the oracle the OpenGL view is checked against (tests/test_mujoco_scene_backends.py)."""

    def __init__(self, world: MujocoWorld, camera_name: str, max_depth_m: float = 100.0, *, backend: str = "auto",
                 ray_threads: int | None = None):
        if backend not in SCENE_BACKENDS:
            raise ValueError(f"backend must be one of {SCENE_BACKENDS}, got {backend!r}")
        self.world, self.camera_name, self.max_depth_m = world, camera_name, float(max_depth_m)
        self.backend = backend
        self.ray_threads = int(ray_threads) if ray_threads is not None else _default_ray_threads()
        self.camera_id = mujoco.mj_name2id(world.model, mujoco.mjtObj.mjOBJ_CAMERA, camera_name)
        if self.camera_id < 0:
            raise KeyError(f"no camera {camera_name!r} in this world")
        if backend == "opengl":
            probe = PinholeCameraModel.ideal(8, 6)
            try:
                self._opengl_view(probe)
            except Exception as error:  # any failure to make a GL context means "no OpenGL here"
                raise RuntimeError(f"no OpenGL context for MuJoCo (MUJOCO_GL={os.environ.get('MUJOCO_GL')!r}): "
                                   f"{error}") from error

    # WHY lazily, through __dict__: a subclass may set world / camera_id itself and skip __init__ (driver_realsense's
    # mounted scene does), so every cache is made on first use.
    def _cache(self) -> dict:
        cache = self.__dict__.get("_backend_cache")
        if cache is None:
            cache = {"rays": OrderedDict(), "opengl": {}, "opengl_failed": None, "lock": threading.Lock(),
                     "ray_lock": threading.Lock(), "worker_data": [], "albedo": None}
            self.__dict__["_backend_cache"] = cache
        return cache

    @property
    def last_backend(self) -> str | None:
        return self._cache().get("last")

    @property
    def opengl_error(self) -> str | None:
        """Why OpenGL could not be used (``auto`` then ray casts), else ``None``."""
        return self._cache()["opengl_failed"]

    def camera_pose(self) -> Pose:
        """The named camera's optical frame (x right, y down, z forward) in the world, as the world now stands."""
        self.world.place()
        matrix = np.eye(4)
        matrix[:3, :3] = self.world.data.cam_xmat[self.camera_id].reshape(3, 3) @ MUJOCO_CAMERA_TO_OPTICAL
        matrix[:3, 3] = self.world.data.cam_xpos[self.camera_id]
        return Pose.from_matrix(matrix)

    def look(self, camera: PinholeCameraModel, camera_pose: Pose | None = None) -> SceneView:
        self.world.place()
        pose = (camera_pose or self.camera_pose()).to_matrix()
        geom_ids, depth = None, None
        if self._wants_opengl(camera):
            try:
                view = self._opengl_view(camera)
            except Exception as error:  # no GL context here: ray cast from now on
                if getattr(self, "backend", "auto") == "opengl":
                    raise
                self._cache()["opengl_failed"] = f"{type(error).__name__}: {error}"
            else:
                with self._cache()["lock"]:
                    geom_ids, depth = view.draw(self.world.data, camera, pose)
                self._cache()["last"] = "opengl"
        if geom_ids is None:
            with self._cache()["ray_lock"]:
                geom_ids, depth = self._ray_cast(camera, pose)
            self._cache()["last"] = "raycast"
        hit = geom_ids >= 0
        hit &= depth > 0.0
        hit &= depth <= self.max_depth_m
        miss = np.logical_not(hit, out=hit)
        # WHY in place: both backends hand back fresh arrays this look owns
        np.copyto(geom_ids, -1, where=miss)
        np.copyto(depth, 0.0, where=miss)
        # WHY indexed (0.9.1): radiance is albedo[geom], row -1 of the table black (no return); render applies the
        # response to the table and looks up once, the same bytes as on the frame (camera_model.IndexedSceneView)
        return IndexedSceneView(palette=self._albedo(), index=geom_ids, depth_m=depth)

    def close(self) -> None:
        """Free the OpenGL renderers (the ray cast holds nothing to free)."""
        for view in self._cache()["opengl"].values():
            view.close()
        self._cache()["opengl"].clear()

    # ---- the two backends -------------------------------------------------------------------------------------

    def _wants_opengl(self, camera: PinholeCameraModel) -> bool:
        backend = getattr(self, "backend", "auto")
        if backend == "raycast" or self._cache()["opengl_failed"] is not None:
            return backend == "opengl"
        if square_pixel_error_px(camera) > SQUARE_PIXEL_TOLERANCE_PX:
            if backend == "opengl":
                raise ValueError(f"OpenGL draws square pixels; fx={camera.fx} and fy={camera.fy} differ by "
                                 f"{square_pixel_error_px(camera):.3f} px at the edge (use backend='auto' or 'raycast')")
            return False
        return True

    def _opengl_view(self, camera: PinholeCameraModel) -> _OpenGLView:
        views = self._cache()["opengl"]
        size = (camera.width, camera.height)
        if size not in views:
            views[size] = _OpenGLView(self.world.model, *size)
        return views[size]

    def _albedo(self) -> np.ndarray:
        """Each geom's unlit colour (its material's when it has one), plus a black last row for "no geom"."""
        model = self.world.model
        cache = self._cache()
        if cache["albedo"] is None or cache["albedo"].shape[0] != model.ngeom + 1:
            table = np.zeros((model.ngeom + 1, 3))
            table[:model.ngeom] = model.geom_rgba[:, :3]
            with_material = model.geom_matid >= 0
            table[:model.ngeom][with_material] = model.mat_rgba[model.geom_matid[with_material], :3]
            table.flags.writeable = False             # shared by every view's palette
            cache["albedo"] = table
        return cache["albedo"]

    def _rays(self, camera: PinholeCameraModel) -> _RayGrid:
        grids = self._cache()["rays"]
        key = (camera.width, camera.height, camera.fx, camera.fy, camera.cx, camera.cy)
        if key in grids:
            grids.move_to_end(key)
        else:
            grids[key] = _RayGrid(camera)
            if len(grids) > _CAMERA_CACHE_SIZE:
                grids.popitem(last=False)
        return grids[key]

    def _ray_cast(self, camera: PinholeCameraModel, pose: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Each pixel's nearest geom (-1: none) and z-depth (0: none), exactly what one ``mj_multiRay`` over every geom
        gives.

        WHY two casts when the static part holds (0.9.2, driver_realsense at load 60+: a whole 640 x 480 cast is 35-70 ms
        CPU over the ray threads): the static geoms (bodies welded to the world) of a fixed camera show the same thing
        every frame, so that cast is kept, and each frame casts only the rays that can reach a moving geom's bounding
        sphere (``flg_static=0``), keeping the nearer hit, the lower geom id on a tie, which is how ``mj_multiRay``
        picks among geoms. Each ray's distance to each geom is computed the same way in both, so the result is the
        same bytes (tests/test_camera_render_parity.py holds it to one whole cast). The static cast is reused only
        while the camera pose, the static geoms' poses, ``max_depth_m`` and every model array the ray cast reads are
        unchanged; a camera that moves every frame casts whole every frame, as before."""
        model, data = self.world.model, self.world.data
        grid = self._rays(camera)
        rotation = np.ascontiguousarray(pose[:3, :3])
        origin = np.ascontiguousarray(pose[:3, 3], dtype=float)
        count = grid.unit_directions.shape[0]
        key = self._static_key(origin, rotation)
        static = grid.static
        if key is not None and (static is None or not static.holds(key, model)) and grid.seen == key:
            # the second frame in a row with this static part: cast it once and keep it
            static = grid.static = self._static_cast(grid, origin, rotation, key)
        elif static is not None and (key is None or not static.holds(key, model)):
            static = grid.static = None
        grid.seen = key
        if static is None:
            geom_ids, depth = np.empty(count, dtype=np.int32), np.empty(count)
            self._cast(data, origin, grid, rotation, True, geom_ids, np.empty(count), depth)
            return geom_ids.reshape(camera.height, camera.width), depth.reshape(camera.height, camera.width)

        geom_ids, depth = static.geom_ids.copy(), static.depth.copy()
        rays = self._dynamic_rays(camera, origin, rotation)
        if rays.size:
            moving_ids, moving_distances = np.empty(rays.size, dtype=np.int32), np.empty(rays.size)
            directions = np.ascontiguousarray(grid.world_directions[rays])
            self._cast_directions(data, origin, directions, False, moving_ids, moving_distances)
            still_ids, still_distances = static.geom_ids[rays], static.distances[rays]
            nearer = moving_distances >= 0.0
            nearer &= (still_distances < 0.0) | (moving_distances < still_distances) | (
                (moving_distances == still_distances) & (moving_ids < still_ids))
            chosen = rays[nearer]
            geom_ids[chosen] = moving_ids[nearer]
            depth[chosen] = moving_distances[nearer] * grid.z_per_metre[chosen]   # the whole cast's product
        return geom_ids.reshape(camera.height, camera.width), depth.reshape(camera.height, camera.width)

    def _static_key(self, origin: np.ndarray, rotation: np.ndarray) -> tuple | None:
        """What the static cast depends on, cheaply compared (None: this world is always cast whole)."""
        model, data = self.world.model, self.world.data
        if getattr(model, "nflex", 0):                # flexes move with the physics and are not geoms
            return None
        static = model.body_weldid[model.geom_bodyid] == 0
        moving_bounds = model.geom_rbound[~static]
        if moving_bounds.size and not ((moving_bounds > 0.0) & (moving_bounds < _MOVABLE_RBOUND_LIMIT_M)).all():
            return None
        small = tuple(getattr(model, name).tobytes() for name in _RAY_MODEL_SMALL if hasattr(model, name))
        return (id(model), self.max_depth_m, origin.tobytes(), rotation.tobytes(), data.geom_xpos[static].tobytes(),
                data.geom_xmat[static].tobytes(), small)

    def _static_cast(self, grid: _RayGrid, origin: np.ndarray, rotation: np.ndarray, key: tuple) -> _StaticRays:
        """The whole frame against the static geoms only: a private copy of the data with every moving geom put 1e6 m
        behind the camera (out of every ray's reach; mj_multiRay has no "static only" switch)."""
        model, data = self.world.model, self.world.data
        cache = self._cache()
        private = cache.get("static_data")
        if private is None or cache.get("static_data_model") is not model:
            private = cache["static_data"] = mujoco.MjData(model)
            cache["static_data_model"] = model
        mujoco.mj_copyData(private, model, data)
        moving = model.body_weldid[model.geom_bodyid] != 0
        private.geom_xpos[moving] = origin - 1e6 * rotation[:, 2]          # the optical axis points away from them
        count = grid.unit_directions.shape[0]
        geom_ids, distances, depth = np.empty(count, dtype=np.int32), np.empty(count), np.empty(count)
        self._cast(private, origin, grid, rotation, True, geom_ids, distances, depth)
        large = {name: np.array(getattr(model, name), copy=True) for name in _RAY_MODEL_LARGE if hasattr(model, name)}
        return _StaticRays(key, large, geom_ids, distances, depth)

    def _dynamic_rays(self, camera: PinholeCameraModel, origin: np.ndarray, rotation: np.ndarray) -> np.ndarray:
        """Flat indices of the rays that can reach a moving geom: the pixel boxes around each one's bounding sphere,
        one pixel wider each side (sorted)."""
        model, data = self.world.model, self.world.data
        moving = np.flatnonzero(model.body_weldid[model.geom_bodyid] != 0)
        reach = np.zeros((camera.height, camera.width), dtype=bool)
        centres = (data.geom_xpos[moving] - origin) @ rotation            # optical frame: R^T (p - o), row-wise
        radii = model.geom_rbound[moving] * (1.0 + 1e-9) + 1e-12
        for (across, down, ahead), radius in zip(centres, radii):
            columns = _angular_span(across, ahead, radius)
            rows = _angular_span(down, ahead, radius)
            if columns is None or rows is None:
                continue
            left, right = (_pixel_bound(camera.cx + camera.fx * a, camera.width) for a in columns)
            top, bottom = (_pixel_bound(camera.cy + camera.fy * b, camera.height) for b in rows)
            reach[max(top - 1, 0):bottom + 2, max(left - 1, 0):right + 2] = True
        return np.flatnonzero(reach)

    def _cast(self, source: mujoco.MjData, origin: np.ndarray, grid: _RayGrid, rotation: np.ndarray, flg_static: bool,
              geom_ids: np.ndarray, distances: np.ndarray, depth: np.ndarray) -> None:
        """Every ray of ``grid`` from ``origin`` against ``source``'s geom poses, across the ray threads; rotates the
        grid's world directions first when ``rotation`` is new (in the same threads)."""
        # WHY cache the world directions per rotation: a fixed or slowly moving camera re-casts the same rays, and
        # rotating ~1 M directions costs more than casting them.
        rotate = grid.rotation is None or not np.array_equal(grid.rotation, rotation)

        def finish(start: int, stop: int) -> None:
            hit = distances[start:stop] >= 0.0
            np.multiply(distances[start:stop], grid.z_per_metre[start:stop], out=depth[start:stop])
            depth[start:stop][~hit] = 0.0

        if rotate:
            grid.rotation = None                       # half-rotated until every chunk is done
        self._cast_directions(source, origin, grid.world_directions, flg_static, geom_ids, distances,
                              rotate_from=grid.unit_directions if rotate else None, rotation=rotation, finish=finish)
        grid.rotation = rotation

    def _cast_directions(self, source: mujoco.MjData, origin: np.ndarray, directions: np.ndarray, flg_static: bool,
                         geom_ids: np.ndarray, distances: np.ndarray, *, rotate_from: np.ndarray | None = None,
                         rotation: np.ndarray | None = None, finish=None) -> None:
        """``mj_multiRay`` of ``directions`` (N, 3), split across the ray threads (each chunk on its own data copy)."""
        model = self.world.model
        count = len(geom_ids)
        threads = max(1, min(getattr(self, "ray_threads", 1), count // 4096 or 1))
        bounds = np.linspace(0, count, threads + 1).astype(int)

        def cast(part: int) -> None:
            start, stop = bounds[part], bounds[part + 1]
            if rotate_from is not None:
                np.einsum("ij,kj->ik", rotate_from[start:stop], rotation, out=directions[start:stop])
            part_data = source if part == 0 else self._worker_data(part - 1)
            mujoco.mj_multiRay(model, part_data, origin, directions[start:stop].reshape(-1), None, flg_static, -1,
                               geom_ids[start:stop], distances[start:stop], None, stop - start, self.max_depth_m)
            if finish is not None:
                finish(start, stop)

        if threads == 1:
            cast(0)
        else:
            for index in range(threads - 1):           # WHY a copy per worker: mj_multiRay borrows its data's stack
                mujoco.mj_copyData(self._worker_data(index), model, source)
            list(_ray_pool().map(cast, range(threads)))

    def _worker_data(self, index: int) -> mujoco.MjData:
        workers = self._cache()["worker_data"]
        while len(workers) <= index:
            workers.append(mujoco.MjData(self.world.model))
        return workers[index]


_POOL: ThreadPoolExecutor | None = None
_POOL_LOCK = threading.Lock()


def _ray_pool() -> ThreadPoolExecutor:
    """One process-wide pool for ray-cast chunks (mj_multiRay releases the GIL)."""
    global _POOL
    with _POOL_LOCK:
        if _POOL is None:
            _POOL = ThreadPoolExecutor(max_workers=_default_ray_threads(), thread_name_prefix="mujoco-scene-ray")
        return _POOL


__all__ = ["MUJOCO_CAMERA_TO_OPTICAL", "ONE_DOF_JOINT_TYPES", "SCENE_BACKENDS", "SQUARE_PIXEL_TOLERANCE_PX",
           "MujocoJointModel", "MujocoScene", "MujocoWorld", "TickError", "opengl_frustum", "opengl_unavailable_reason", "square_pixel_error_px"]
