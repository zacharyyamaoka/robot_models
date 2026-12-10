# Use the generic driver without a vendor driver

A part with no manufacturer's driver (or no manufacturer yet) still runs behind its outside contract: give the stock
generic driver a model. `GenericServo` answers `SERVO`, `GenericCamera` answers `CAMERA_RGB` / `CAMERA_RGBD`, and each
pushes on the model only through the inner contract (`JOINT_MODEL`, `CAMERA_MODEL`), so your code does not change when a
vendor driver replaces it later ([PEP 0012](../peps/0012-every-part-type-has-one-stock-generic-driver.md)).

## A servo

```python
import numpy as np
from robot_msgs.control import ServoCommand

from robot_models.interfaces.generic import GenericServo
from robot_models.interfaces.joint_model import joint_model_part
from robot_models.joint_model import RigidJointModel

physics = RigidJointModel(inertia_kg_m2=0.01)
model = joint_model_part(physics, name="hinge", period_s=0.001)
servo = GenericServo("hinge", model=model)

go_to = ServoCommand(name=("hinge",), position=np.array([0.5]))
for _ in range(1000):
    servo.command(go_to)

print(round(float(servo.read().position[0]), 3))
# 0.5

print(servo.settings())
# ServoSettings(max_effort=4.0, max_velocity=2.0, watchdog_timeout=0.1)
```

- Each `command()` is one board period (`period_s`, the model's tick by default). `servo.tick()` runs a period on the
  last command; with no fresh command for longer than `watchdog_timeout` the board pushes zero effort and
  `diagnostics()` says `WatchdogTimeout`.
- The loop is `PdLoop()` (kp 25 N·m/rad, kd 1 N·m·s/rad) unless you pass `loop=PdLoop(...)` or `loop=IdealLoop(inertia)`;
  a `ServoCommand`'s `stiffness` / `damping` replace the gains for that command.
- `servo.configure({"max_effort": 2.0})` changes the settings table; a value above `effort_limit` / `velocity_limit` is
  refused (`ValueError`), never clamped.

## The same servo over richer physics

Swap the model; the driver and your code stay. Here the servo ladder's `M3.stribeck` model, with friction that sticks:

```python
import numpy as np
from robot_msgs.control import ServoCommand

from robot_models import IntegratedServo
from robot_models.interfaces.generic import GenericServo
from robot_models.interfaces.joint_model import joint_model_part

stribeck = IntegratedServo.m3.stribeck(output_inertia=0.02, gear_ratio=10.0, coulomb_friction=0.1,
                                       viscous_friction=0.03, breakaway_torque=0.25, stribeck_velocity=0.05)
model = joint_model_part(stribeck.joint_model(gravity_nm=0.0), name="hinge", period_s=0.001)
servo = GenericServo("hinge", model=model)

go_to = ServoCommand(name=("hinge",), position=np.array([0.5]))
for _ in range(1000):
    servo.command(go_to)

print(round(float(servo.read().position[0]), 3))
# 0.504
```

One joint of a MuJoCo arm works the same way: `joint_model_part(world.joint("elbow"))` (the `mujoco` extra).

## A camera

```python
from robot_models.interfaces.camera_model import camera_model_part
from robot_models.interfaces.generic import GenericCamera
from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel

model = camera_model_part(PinholeCameraModel.ideal(), IdealScene(), name="overhead")
camera = GenericCamera("overhead", model=model, kind="rgbd")

frame = camera.read()
print(frame.color.encoding, frame.color.data.shape, frame.depth.encoding)
# rgb8 (48, 64, 3) 32FC1

camera.configure({"exposure_time": 0.002})
darker = camera.read()
print(int(frame.color.data.mean()), int(darker.color.data.mean()))
# 125 62
```

- The firmware's settings table is `exposure_time` and `gain` (refused above their maxima); `frame_rate` is fixed.
- Each `read()` commands one frame from the model at the live exposure and develops it: linear float colour becomes
  rgb8, depth passes through in metres, so exposure never moves the depth.
- `kind="rgb"` answers `CAMERA_RGB` (colour only).

## When a vendor driver arrives

A vendor driver (driver_moteus, driver_realsense, driver_obsbot) is this driver with the vendor's firmware copied in.
It answers the same outside contract, so code written against `GenericServo` or `GenericCamera` runs on it unchanged,
and it is held by the same `DriverRulers`.
