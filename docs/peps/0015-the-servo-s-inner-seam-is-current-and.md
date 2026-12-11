---
type: decision
id: "0015"
title: "The servo's inner seam is current, and the inside is a callable model built from its parts"
package: robot_models
status: accepted
date: 2026-12-11
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0011-the-inner-seam-between-a-firmware-twin-and]]", "[[0013-a-contract-is-a-typed-function-signature-contract]]", "[[0012-every-part-type-has-one-stock-generic-driver]]", "[[0004-model-ladders-by-type]]"]
tags: [decision]
---

# 0015 · The servo's inner seam is current, and the inside is a callable model built from its parts

- **Ask:** Zach, Daily Note 2026-12-11 ("GOAL: Finish robot parts in Pendulum arm"): "help me sharpen and get more
  exact with the outside and inside protocol for the drivers".
- **Narrows:** [[0013-a-contract-is-a-typed-function-signature-contract]] (the inside is a typed signature) and
  [[0011-the-inner-seam-between-a-firmware-twin-and]] (the joint seam is an effort command). For a **servo** the seam
  moves from torque to current; everything else in 0013 stands.
- **Not built yet.** This record fixes the shapes; the steps at the end are the lanes.

## Context

Zach, 2026-12-11, in order:

1. "both can just be like protocols ... for the outside its like a class, the inside seems like a single function
   could be sufficient? ... mabye the model though you may want to like reset it ... so maby it should be like a
   callabale class as well. I guess thats actually it. doesn't matter if class or function if it supprot certain
   things!"
2. "I think that the contract should actually be set at the current level. as that is what the driver really
   controls. the physics starts where that stops."
3. "the driver cannot directly control torque right? in the simplest then model you find torque by just multiple by
   its torque constant but I think you can do much more complex things possibily."
4. "you are gonna need information for more than one part! ... the motor and the gearbox! ... an integrated servo is
   like a very small robotdescription where we have put 3 parts together."
5. "the issue ... you begin to absure what is actually like real hardware you connect to, like I am about to add
   another wrapper ontop now ... with funcitonal programming goal is to stop using so many wrapper and just compose at
   run time."

What the code says today (checked 2026-12-11):

- driver_moteus' firmware twin already has a **hidden physics stage between the board and the joint model**:
  `firmware_twin.py` `advance_to` runs `torque_model(tick.torque_nm, sample, dt)` (Kt, the rotation-current cutoff)
  inside the twin, then pushes torque through JOINT_MODEL. So the firmware's belief about Kt and the motor's real Kt
  are the same number by construction: a wrong `motor.Kv` in the board config can never show up as a sim-to-real gap
  in the twin. Moving the seam to current splits them: the firmware keeps its `torque_to_current` (its belief), the
  model owns `current -> torque` (the physics).
- `robot_msgs.control.JointCommand` already carries `d_axis_current` (mode `heat`). A `q_axis_current` beside it is
  the smallest wire change.

## Options

Criteria (weighted): the seam sits where firmware stops and physics starts (0.35); a function and a class both
satisfy it, with reset (0.20); built from the parts' datasheets with no new wrapper class (0.20); one message type
per port, recordable (0.15); migration cost (0.10).

**Where the servo seam sits**

1. **Torque (today).** Lost on the first criterion: Kt, torque saturation, cogging and back-EMF are physics, but they
   live in the twin (or nowhere). 2.6 / 5.
2. **q-axis current (chosen).** The setpoint of moteus' current loop, the last number the firmware decides. The
   current loop itself (~kHz bandwidth) is taken as ideal at the twin's 1 kHz model tick. 4.4 / 5.
3. **Phase voltage (PWM duty).** Strictly the firmware/physics boundary (the current loop *is* firmware), but the
   twin would have to run the 30-40 kHz current loop and the model the winding's R-L electrical dynamics, for a
   difference the mechanical joint cannot see except at voltage saturation. Kept as a higher rung (see Consequences),
   not the seam. 3.3 / 5.

**What shape an inside takes**

1. **A bare `Callable[[JointCommand], JointState]`.** Cannot name the keyword-only `dt_s`, cannot ask for `reset`.
2. **A callback `Protocol` with `__call__` (+ `reset`) (chosen).** PEP 544's way to type "anything callable with this
   signature": a plain function satisfies the call part, a class with state adds `reset`. Exactly Zach's "doesn't
   matter if class or function if it supports certain things".
3. **A base class to subclass.** Lost: the strategy is passed in as a value, never inherited.

**How several parts become one model**

1. **An `IntegratedServo` wrapper class around the driver.** Lost on criterion 3 and Zach's point 5: it is one more
   layer between the code and the board.
2. **Pure per-part functions composed by a `from_parts` function (chosen).** Each passive part (motor, gearbox) gets a
   pure model function on its type ladder; `servo_model_from_parts(...)` returns one callable. The assembly is data (a
   three-part description), not a runtime layer.

## Decision

### The two seams, exactly

```
            OUTSIDE (SERVO)                         INSIDE (SERVO_MODEL)
  ServoCommand ─▶ ┌───────────────────────┐  JointCommand(mode="current") ─▶ ┌──────────────────────────┐
                  │ driver: real board OR │                                   │ model: motor ▸ gearbox ▸ │
  ServoState  ◀── │ firmware twin         │  ◀── JointState (output shaft)   │ joint (from the parts)   │
                  └───────────────────────┘                                   └──────────────────────────┘
       a class: owns a connection,          a callable: a function or a class; stepped (we pass dt_s)
       open/close, settings, utilities;     or free-running (FreeRunning wraps it); reset if it has state
       robot_drivers' like_keras component
       gives async, diagnostics, RobotDx
```

**Outside** (unchanged, robot_drivers `servo.py`): a class, because it owns a live connection and settings.

```python
@runtime_checkable
class Servo(Part, Protocol):
    def read(self) -> ServoState: ...
    def command(self, command: ServoCommand) -> None: ...
    def settings(self) -> ServoSettings: ...
    def configure(self, changes: ServoSettings) -> ServoSettings: ...
    # + run("check_comms" | "reset" | "identify"), open/close from Part
```

Configured from its part: `driver.configure(part.to_driver_config())` (a `ServoSettings` read off the datasheet).

**Inside** (new, `robot_models/interfaces/signatures.py`, beside `joint_model`): a callback protocol. Target API, not
built: step 2 makes this block run as shown.

```python
# the signature (0013 style): positional = ports, keyword-only dt_s = clock, return = output
def servo_model(current: JointCommand, /, *, dt_s: float) -> JointState:
    """q-axis current in (mode "current", `q_axis_current` A, optional `d_axis_current` A), the output shaft
    `dt_s` later out: position rad, velocity rad/s, effort = output torque N.m (the model's truth)."""

@runtime_checkable
class ServoModel(Protocol):
    def __call__(self, current: JointCommand, /, *, dt_s: float) -> JointState: ...

@runtime_checkable
class ResettableServoModel(ServoModel, Protocol):
    def reset(self) -> None: ...          # back to where it was built
```

- Settings are **not** a per-call parameter any more for this seam: they are bound when the model is built
  (`from_parts`, or a class's `__init__`). A pure function partially applied with `functools.partial` satisfies
  `ServoModel` too. WHY: Zach's "inject in the robot part info into the joint model ... that should be enough".
- **Reset is free for the pure core:** every model's core is `step(params, state, current, dt_s) -> state`; the
  callable is a thin shell holding `state`, and `reset` puts the built state back. A model that cannot be pure (a
  MuJoCo joint in a shared world) implements `reset` itself (`ResettableJointModel`'s snapshot/restore already does).
- The firmware twin keeps its **belief** (`torque_to_current` from the board config) and pushes current; the model
  owns the **physics** (`current -> torque` from the motor datasheet). The two Kt's can now differ, as on a real rig.

### What the model is made of

Every part gets pure functions on its type ladder ([[0004-model-ladders-by-type]]); passive parts are only ever driven
by an active one (Zach: "all passive robot models are basically gonna be driven by an active robot model"), but each
is testable alone:

| part (robotparts) | pure function | M0 (ideal) | higher rungs |
|---|---|---|---|
| motor (e.g. a BLDC behind moteus c1) | `motor_torque(params, current, rotor_velocity) -> rotor torque` | `Kt * Iq` | cogging, saturation (the rotation-current cutoff), back-EMF voltage limit |
| gearbox (e.g. a planetary) | `gearbox_torque(params, rotor_torque, output_velocity) -> output torque` | `N * eta * tau` | Coulomb + viscous, backlash (two-mass, `BacklashModel`), compliance |
| joint / load | `step_rigid_joint(joint, motion, torque, dt_s)` (exists) | rigid inertia | gravity, a MuJoCo joint |

`servo_model_from_parts(motor=..., gearbox=None, load=JointPhysics(...), rung="M0") -> ServoModel` composes them. At
M0 the composition is closed-form: output torque `N * eta * Kt * Iq`, reflected inertia `J_load + N^2 * J_rotor`, so
a direct-drive joint is the same function with no gearbox. A higher rung that needs two masses (backlash) is still
one `ServoModel`; the driver never knows.

### The assembly and its driver

An integrated servo is a three-part description (Zach: "a very small robotdescription"): data, not a class that wraps
the driver. Target API, not built (step 4); the motor id is left open until the Pendulum arm's motor is picked.

```python
joint = ServoAssembly(controller=parts["mjbots-moteus-c1"], motor=parts["<motor>"], gearbox=None)
driver = joint.controller.driver(backend="real")                       # the controller part names its driver
twin   = joint.controller.driver(backend="twin", model=servo_model_from_parts(joint.motor, joint.gearbox, load))
```

The driver comes from the one active part (the controller); motor and gearbox only feed the model. Both lines return
the same `Servo` outside, so nothing above them changes.

### Switching backends

A backend switch is choosing which value you pass, in one place (the deployment config), never a flag inside a
driver: `models = {"analytic": servo_model_from_parts(...), "mujoco": world.servo_model("j1")}` and the twin takes
`model=models[name]`. `HardwareInterface`'s real / MuJoCo / analytical switch is this, once per joint.

## Consequences

- Kt, torque saturation, cogging and (later) back-EMF move out of the moteus twin into the motor's model, where the
  datasheet and a measured datasheet can set them. A firmware-config mistake becomes visible in the twin.
- The contract is still a typed signature (0013): `block_of_signature(servo_model)` draws it; `conforms` checks a
  function or a class against it.
- **Accepted approximation:** the current loop is ideal (achieved current = commanded) at the model tick. Valid while
  the current loop's bandwidth is well above the joint's and the drive is not at its voltage limit. A fast swing on a
  24 V bus can hit back-EMF saturation; that rung needs the **achieved** current out, so it adds one output field
  (`q_axis_current` on the state) when it lands, not before.
- The joint seam (`joint_model`, effort in) stays for parts with no current loop and as the load stage the servo
  model composes.

### Steps (each its own lane, in this order; 1 is a barrier for the rest)

1. **robot_msgs:** `JointCommand` mode `"current"` with `q_axis_current` (A), beside `d_axis_current`.
2. **robot_models:** `servo_model` signature + `ServoModel` protocol; `motor_torque` / `gearbox_torque` M0 rungs;
   `servo_model_from_parts`; a ruler that an M0 servo model at `N=1, eta=1` moves exactly like today's
   `SteppedRigidJoint` driven with `Kt * Iq`.
3. **driver_moteus:** the twin pushes `q_axis_current` (`board.tick`'s current) instead of applying `torque_model`
   itself; its torque-model stage moves into the motor model. Ruler: the twin's existing acceptance numbers unchanged
   at matching Kt.
4. **robotparts:** `ServoAssembly` for the Pendulum arm's joint and `controller.driver(backend=..., model=...)`.

## Steps 1-2 done (2026-12-11; robot_msgs 0.36.0, robot_models 0.12.0)

- **Step 1** (robot_msgs 7d4cbed): `JointCommand` mode `"current"`, `q_axis_current` (A, signed) beside an optional
  `d_axis_current`; `JointCommand.current(joint, q, d)`. Both `JointCommandController`s reject it at submit (a servo
  model's input, not a drive).
- **Step 2**: the M0 core is `drivetrain.py` (`Drivetrain`, `step_current`) over `bldc/models.py` and
  `gearbox/models.py` (f7b9a69, b8da502). On top of it: the `servo_model` signature, `ServoModel` /
  `ResettableServoModel` in `interfaces/signatures.py` (`block_of_signature` / `conforms` read a `functools.partial`:
  its bound keywords are not settings); `servo_model_from_parts` and its shell `ServoModelFromParts` in
  `actuators/servo/servo_model.py` (`__call__`, `reset`, the float fast path `step_current(q, dt_s)` for a twin's hot
  loop). Ruler: `tests/test_pep0015_servo_model.py`, frozen before the build.
- Calls made while building: the reflected inertia counts the gearbox's input inertia too
  (`J_load + N²·(J_rotor + J_gearbox_input)`, `gearbox.models.reflected_inertia`); no gearbox = an ideal 1:1 stage; a
  load given WITH `armature_kg_m2` is refused (the parts give it; taking it too would count the rotor twice); rungs are
  picked by ladder key (`motor_model`, `gearbox_model`, `Drivetrain.from_parts`' defaults) rather than one `rung="M0"`;
  `d_axis_current` is accepted and makes no torque.
