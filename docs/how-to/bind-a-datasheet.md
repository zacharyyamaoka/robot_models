# Bind a real part's datasheet

A part's datasheet (robotparts' free-form `Datasheet`, or any plain mapping) becomes a type's parameters with
`<Type>.from_part`. Each value is checked against the field's own unit, kind and sign here, never in the catalogue.

```python
from robot_models.actuators.servo import BldcMotor

datasheet = {"peak_torque": 1.28, "rated_torque": 0.64, "rotor_inertia": 0.32e-4}

motor = BldcMotor.from_part(datasheet)
print(motor.peak_torque, motor.rotor_inertia)
# 1.28 3.2e-05

print(BldcMotor.missing(datasheet)[:4])
# ['max_output_speed', 'rated_speed', 'rated_power', 'nominal_voltage']
```

When the datasheet names a quantity differently, map the model field to the part's key:

```python
from robot_models.actuators.servo import BldcMotor

datasheet = {"stall_torque": 1.28}

motor = BldcMotor.from_part(datasheet, mapping={"peak_torque": "stall_torque"})
print(motor.peak_torque)
# 1.28
```

- A plain number is taken as SI already; a value with `.value` and `.unit` (a robotparts `Spec`) is converted.
- `missing()` lists the fields the datasheet says nothing about; `near_misses()` catches typos (`nominal_votlage`).
- Decision: [PEP 0003](../peps/0003-typed-datasheets-from-sources.md).
