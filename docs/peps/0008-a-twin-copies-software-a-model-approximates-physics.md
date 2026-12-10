---
type: decision
id: "0008"
title: "A twin copies software, a model approximates physics: the burger, steppable joint models, one shared MuJoCo world, camera model + scene, and DriverSpec rulers"
package: robot_models
status: accepted
date: 2026-12-10
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0004-model-ladders-by-type]]", "[[0005-part-outsides]]", "[[0007-page-described-as-data]]"]
tags: [decision]
---

# PEP 0008: A twin copies software, a model approximates physics

- **Status:** accepted, 2026-12-10.
- **Ask:** Zach, 2026-12-10 (architecture session, converged): the "burger". From the top: your code / like_keras /
  RobotDx → robot_models' OUTSIDE (one contract per part type, PEP 0005) → a driver package (driver_moteus,
  driver_realsense: one API) → the real device, or its **firmware twin** (a copy of the code running ON the device:
  conf table, position loop, faults; option table, AE, ISP, depth) → robot_models' **physics** (models + backends):
  torque in, motion out for a joint; ideal pixels + depth for a camera.
- **The rule (Zach):** "a twin copies software, a model approximates physics." Firmware twins live in driver
  packages; models live in robot_models. This PEP is the bottom bun, plus the rulers every driver repeats.

## Context

robot_models held the top bun (the outsides, PEP 0005) and one bottom piece: `joint_plant.RigidJointPlant`, moved
from driver_moteus the same morning ("it belongs to robot models not sim2real"). The servo ladder's rungs (PEP 0004)
were parameters + an equation for a resisting torque: data, not something a twin can push on. A twin had no way to
drive one joint of a multi-joint world, and a camera twin had nothing below it but the `IdealCamera` test pattern.
Each driver (moteus, obsbot, realsense) carried its own copy of the same three rulers: conformance on the twin, replay
of a recorded real session, a doctored recording held red.

## Options

1. **Physics per driver** (status quo before 2026-12-10: driver_moteus' `plant.py`). Lost: every driver re-derives
   friction and optics, and they disagree; the rule puts physics in robot_models.
2. **One model per joint** only (`RigidJointModel`). Kept as a rung, but alone it lost: an arm's joints push on each
   other, and the elbow swinging when the shoulder is driven cannot be shown (tests/test_mujoco_world.py).
3. **A MuJoCo world per joint.** Lost: the same coupling is lost, and N worlds drift apart in time.
4. **Rulers as a copied test template per driver.** Lost: the three copies already differ; a fix lands in one.
5. **Chosen:** steppable models in robot_models behind one `JointModel` protocol (analytical rungs and a joint of
   one shared MuJoCo world), a camera model + scene, and one `DriverSpec` record + inherited rulers.

## Decision

1. **Plant → Model.** `robot_models.joint_model`: `RigidJointModel`, protocol `JointModel` (`position_rad`,
   `velocity_rad_s`, `step(torque_nm, dt_s)`), the pure `step_rigid_joint` unchanged. `robot_models.joint_plant`
   stays as a deprecated alias module (`RigidJointPlant`, `JointPlant`, DeprecationWarning) for driver_moteus.
2. **Steppable servo rungs.** `robot_models.actuators.servo.joint_models`: `model.joint_model(gravity_nm=...)` on a
   rung instance (`IntegratedServo.m3.stribeck(...)`) returns a `ServoJointModel`; the pure core is
   `step_servo_joint(joint, motion, torque_nm, dt_s, friction_state) -> (JointMotion, friction_state)`. The rung's own
   `model.py` (`torque`, `static_level`) is run on the rung's inertia, semi-implicit as the rigid joint; sticking uses
   the rung's static level (Coulomb, breakaway, Fc + mu |tau|); LuGre integrates its bristle state. Steppable:
   M0.ideal, M1.datasheet, M2.coulomb_viscous, M3.stribeck, M3.load, M3.lugre, M4.ripple (`STEPPABLE`). M5.dcmotor is
   MuJoCo's own electrics (no reference physics): it runs as a MuJoCo joint. The rungs with no `model.py` raise
   `NotSteppable` (said in the servo ladder's README: the rung folders are byte-pinned to robotparts and stay as they are).
3. **A joint of a shared world.** `robot_models.mujoco_world` (the `mujoco` extra): `MujocoWorld` (MJCF file, string
   or `MjModel`) and `MujocoJointModel` via `world.joint(name)`. **The tick contract:** in one tick every joint handed
   out calls `step(torque, dt)` once, in any order; that stages its torque. When the last registered joint has staged,
   the world steps once (`dt / timestep` MuJoCo steps), then clears the torques. A driver whose tick leaves a joint
   without a twin closes it with `world.step(dt)`. Stepping twice in a tick or with another `dt` raises `TickError`.
4. **Camera model + scene.** `robot_models.sensors.camera_model`: `PinholeCameraModel` (fx, fy, cx, cy, Brown-Conrady
   distortion, `exposure_response`), `Scene` protocol (`look(camera, camera_pose=None) -> SceneView`: linear radiance +
   z-depth on the undistorted grid), `IdealScene` (IdealCamera's test card; `IdealCamera` now renders through the
   model), and `mujoco_world.MujocoScene(world, camera_name)` (CPU ray casting, `mj_multiRay`: no GL, runs in the
   device-free sandbox). A camera twin calls `model.render(scene, settings) -> CameraRender(pixels, depth_m)`;
   `pixel = clip(radiance · exposure_time · exposure_response · 10^(gain/20))`, so exposure moves pixels, never depth.
5. **DriverSpec + rulers.** `robot_models.interfaces.driver_spec.DriverSpec(name, contract, parts={"twin": ..., "real":
   ...}, replay_bundle, session_glob, replay, doctored_replay, mutate_twin, change, refused)`;
   `robot_models.interfaces.driver_rulers.DriverRulers` is a base class a driver's test file inherits (`spec = SPEC`):
   twin conformance per check; every recorded session replays identically; a doctored recording fails; a twin made to
   ignore its commands (`mutate_twin`, e.g. `ignore_step("firmware.step")`, default: the outside's command/configure
   swallowed) fails at least one acting check. `robot_models.interfaces.replay` is the outside-level session format
   (`configure` / `settings` / `reset` with the reply: read-back or refusal), used when a driver names no replay of its own.

## Consequences

- A firmware twin is the same code against an analytical rung, a fitted rung or a joint of the arm's MuJoCo world: all
  are a `JointModel`. A camera twin is the same code against the test card or the rendered world.
- `import robot_models` still needs only numpy + robot_msgs: mujoco lives in `mujoco_world.py` only and pytest in
  `driver_rulers.py` only (tests/test_import_direction.py holds both).
- Not here: an OpenGL `MujocoScene` backend (shaded); rolling shutter, latency, gamma (the twin's or a higher rung);
  the rungs above M4 as steppable physics; drivers adopting `DriverSpec` (their lanes: driver_moteus moves to
  `robot_models.joint_model.RigidJointModel`, then each driver replaces its three copied rulers with one class).
- Evidence: tests/test_joint_model.py, tests/test_servo_joint_models.py (M2 steps identically to the rigid joint; a
  broken stick rule goes red), tests/test_mujoco_world.py (shoulder torque swings the elbow), tests/test_camera_model.py,
  tests/test_driver_rulers.py (green on an ideal servo and an RGBD camera; held red on a twin that does not move, a twin
  that answers differently from its recording, a mutation that breaks nothing, a doctored replay that passes).

**Undo:** revert this record's commits; `robot_models.joint_plant` keeps the old names working throughout.

## Amendment, 2026-12-10 (0.7.0): what the three drivers' migration surfaced

driver_moteus, driver_realsense and driver_obsbot moved onto 0.6.0 the same day and hit six robot_models defects. The
decision above stands; these settle how its pieces behave.

1. **Reset without copying: `snapshot()` / `restore(snapshot)`.** A part used to reset by deep-copying its model at
   build (driver_moteus' `MoteusServoPart`); a joint of a shared `MujocoWorld` deep-copies the whole world, a second
   arm whose tick waits for joints nobody steps. Options: (a) keep copying and make the world copyable per joint, lost:
   one arm would become N worlds, the thing decision 3 rejected; (b) a `reset()` back to construction, lost: a part
   may start elsewhere than construction; (c) **chosen:** `robot_models.joint_model.JointSnapshot` (position,
   velocity, `internal` state such as LuGre's bristle) and the protocol `ResettableJointModel(JointModel)`:
   `snapshot()` and `restore(snapshot)` in place. `RigidJointModel`, `ServoJointModel` and `MujocoJointModel` all
   satisfy it; `snapshot_joint(model)` / `restore_joint(model, snapshot)` also take a bare `JointModel` (position and
   velocity). A `MujocoJointModel` is **shared by reference**: `restore` moves only its own dof (qpos, qvel, then
   `mj_forward`), and `copy.deepcopy` returns the same handle. `JointModel` itself is unchanged, so every existing
   model still satisfies it. A part keeps `start = snapshot_joint(model)` at build and calls
   `restore_joint(model, start)` on reset (tests/test_joint_snapshot.py).
2. **A look is current.** `mj_step` computes positions before it integrates, so right after a step `xpos` / `cam_xpos`
   were one step behind `qpos`. `MujocoWorld.place()` (`mj_kinematics` + `mj_camlight`) now ends every
   `MujocoWorld.step` and starts every `MujocoScene.look` and `camera_pose()`.
3. **`MujocoScene` has two backends, one contract.** The "not here" above (an OpenGL backend) is now here, for speed,
   not shading: the CPU ray cast cost ~55-66 ms a 640 x 480 frame and halved the RealSense twin's frame rate.
   `backend="auto"` (default) draws with OpenGL when a context can be made (MuJoCo's own offscreen renderer, one pass:
   segmentation ids + depth buffer, no multisampling) and falls back to the ray cast for good when it cannot;
   `"opengl"` / `"raycast"` force one. Both return the same thing: each geom's unlit albedo and z-depth, so the ray
   cast (exact) is the oracle the OpenGL view is held to (tests/test_mujoco_scene_backends.py: same geom at >99% of
   pixels, median depth error < 2e-5 m). OpenGL draws square pixels, so a lens whose fx, fy differ by more than
   0.25 px at the frame edge is ray cast. The ray cast itself is now threaded (one `MjData` per worker: `mj_multiRay`
   borrows its data's stack) over cached ray directions. Still not here: shading, lighting, textures.
4. **`IdealScene` is fixed in the world.** It was fixed to the lens, so a panning gimbal's picture never changed. Its
   card is now the plane z = `depth_m` of its home frame (`IdealScene.camera_pose()`, the identity), the ramp
   continuing and repeating (`mod 1`) across it. At the home pose the frame is byte-identical to 0.6.0's (the old
   formula runs), so recorded replays do not move.
5. **`PinholeCameraModel.scaled_to(width, height)`**: the same lens at another readout size; focal lengths scale,
   the principal point scales about the outer pixel edges (`(c + 0.5) s - 0.5`), distortion and response are kept.
6. **mujoco versions.** `MujocoWorld.joint` compared `numpy.int32` joint types with `in` on `mjtJoint` members, which
   is False on mujoco >= 3.17 (every hinge refused; the drivers pinned 3.11.0). It compares ints now. The test extra
   takes the newest mujoco (lock: 4.1.0) instead of pinning 3.11.0, which hid the bug; the 3.11 floor is run with
   `--with mujoco==3.11.0`.

Evidence: tests/test_mujoco_world.py, tests/test_camera_model.py, tests/test_mujoco_scene_backends.py,
tests/test_joint_snapshot.py; `tools/bench_mujoco_scene.py` for frame times. Undo: revert the 0.7.0 commit; nothing
was removed, so a driver on 0.6.0 names keeps working (a driver test asserting a lens-fixed card at a panned pose
must change: that was the defect).

## Amendment, 2026-12-10 (0.8.0): the bottom seam is a Contract too

The float `JointModel` protocol and `model.render(scene, settings, pose)` above are now held behind robot_msgs contracts,
`JOINT_MODEL` and `CAMERA_MODEL` (`robot_models.interfaces.joint_model` / `camera_model`), which the shared conformance
suite and `DriverSpec(inner=...)` judge; the joint part keeps the float protocol on the same clock as its fast path.
Zach: "just like there is the contract between the outside world and the model there is a contract between the driver
and the physics model". See [[0011-the-inner-seam-between-a-firmware-twin-and]]; nothing above is reversed.
