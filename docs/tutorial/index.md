# Tutorial

Learn robot_models by doing one thing end to end: take a generic servo, run it as two different models, then hide a
"true" servo from yourself and get its parameters back from a recording of its motion. About ten minutes.

Every code block on this page runs as shown, top to bottom, in a fresh `python -I` with only `robot-models-lib`
installed: each block imports what it uses. The comments under each `print` are what it printed.

```bash
pip install robot-models-lib
```

## 1. Look at a type's models

A part **type** (here `integrated_servo`: a joint in one housing) has one vocabulary of parameters and a ladder of
**models** that read them. A model key is `M{rung}.{name}`: the rung says how much physics the model carries, and
models on the same rung are variants of each other (`M3.stribeck`, `M3.load`, `M3.lugre` are three friction variants).

```python
from robot_models.ladder import ladders

servo_ladder = ladders()["integrated_servo"]
print(servo_ladder.keys)
# ('M0.ideal', 'M1.datasheet', 'M2.coulomb_viscous', 'M3.stribeck', 'M3.load', 'M3.lugre',
#  'M3.weakening_capture', 'M4.ripple', 'M4.drivetrain', 'M5.dcmotor', 'M5.envelope', 'M5.wear',
#  'M6.residual', 'M7.learned')

print(servo_ladder.parameters("M2.coulomb_viscous"))
# ('output_inertia', 'gear_ratio', 'coulomb_friction', 'viscous_friction')

print(servo_ladder.fallback("M2.coulomb_viscous"))
# ('M2.coulomb_viscous', 'M1.datasheet', 'M0.ideal')
```

`parameters()` is what the model needs (its base's names included); `fallback()` is the chain it drops down when a
value is missing.

## 2. Pick a generic servo

Before a real part is chosen, a **generic** part stands in: every parameter of the type has a default and a range.
Set the values you care about; the rest keep their defaults.

```python
from robot_models.generic import generic

servo = generic("integrated_servo", gear_ratio=10.0, output_inertia=0.02)
print(servo)
# GenericPart(integrated_servo: 52 values, set by you: gear_ratio=10.0, output_inertia=0.02)

print(servo.coulomb_friction, servo.viscous_friction)
# 0.15 0.02
```

## 3. Step the M0 and M2 models

Build two models of that servo, `M0.ideal` (inertia only) and `M2.coulomb_viscous` (inertia plus friction), and push
each with the same torque for one second.

```python
from robot_models import IntegratedServo
from robot_models.generic import generic

servo = generic("integrated_servo", gear_ratio=10.0, output_inertia=0.02)

ideal = IntegratedServo.m0.ideal(output_inertia=servo.output_inertia, gear_ratio=servo.gear_ratio)
with_friction = IntegratedServo.m2.coulomb_viscous(
    output_inertia=servo.output_inertia,
    gear_ratio=servo.gear_ratio,
    coulomb_friction=servo.coulomb_friction,
    viscous_friction=servo.viscous_friction,
)

for model in (ideal, with_friction):
    joint = model.joint_model()
    for _ in range(1000):
        joint.step(0.5, 0.001)  # 0.5 N.m held for one second, 1 ms steps
    print(model.key, round(joint.velocity_rad_s, 2), "rad/s after 1 s")
# M0.ideal 25.0 rad/s after 1 s
# M2.coulomb_viscous 11.07 rad/s after 1 s
```

The ideal joint just accelerates (0.5 N.m / 0.02 kg·m² for 1 s); friction eats 0.15 N.m outright and more as the
joint speeds up, so the M2 joint ends at less than half the speed.

## 4. Fit back a hidden truth

The same physics runs backwards: record a servo's torque and motion, and fit the model's parameters. Here the
"real" servo is one we wrote down and then pretend not to know. `simulate` records it under a two-tone torque, and
`fit_coulomb_viscous` sees only that recording (and the gear ratio, which no output-side log can see).

```python
import math

import numpy as np

from robot_models import IntegratedServo
from robot_models.actuators.servo.fit import fit_coulomb_viscous, simulate

hidden_truth = IntegratedServo.m2.coulomb_viscous(
    output_inertia=0.013, gear_ratio=10.0, coulomb_friction=0.21, viscous_friction=0.042,
)

dt_s = 0.0005
times = np.arange(20_000) * dt_s
torque_nm = 0.8 * (np.sin(2 * math.pi * 0.37 * times) + np.sin(2 * math.pi * 1.1 * times + 1.3)) / 2
log = simulate(hidden_truth, torque_nm, dt_s)

fitted = fit_coulomb_viscous(log, gear_ratio=10.0)
for name in ("output_inertia", "coulomb_friction", "viscous_friction"):
    print(name, round(fitted.values()[name], 4))
# output_inertia 0.013
# coulomb_friction 0.21
# viscous_friction 0.042
```

Every value comes back. This is the shape of every type's test in the package: draw a hidden truth from the generic
part, simulate it, fit it, compare (`tests/test_models_<type>.py`).

## Where next

- The [Reference](../reference/index.md): every type, its stock parameters, all its models, and its outside.
- [How-to guides](../how-to/index.md): compose a servo from datasheets, bind a real part, compare backends, add a model.
- [Domain model](../explanation/domain-model.md): how parameters, models and the outside fit together.
