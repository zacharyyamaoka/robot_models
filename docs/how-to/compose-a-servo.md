# Compose a servo from its parts' datasheets

A joint built from a bare motor, a reducer bought on its own and (optionally) a drive board has no servo datasheet.
`compose_servo` makes one, in the `IntegratedServo` parameters, so the servo's models read it like a servo sold as one
part.

```python
from robot_models.actuators.servo import BldcMotor, Gearbox
from robot_models.actuators.servo.compose import compose_servo

motor = BldcMotor(peak_torque=1.28, rated_torque=0.64, max_output_speed=335.1, rotor_inertia=0.32e-4)
gearbox = Gearbox(gear_ratio=10, efficiency=0.97, peak_torque=18.0, gearbox_input_inertia=0.13e-4)

servo = compose_servo(motor, gearbox)
print(round(servo.output_inertia, 6), round(servo.peak_torque, 3), round(servo.max_output_speed, 2))
# 0.0045 12.416 33.51
```

- Pass a `FocController` as the third argument to bring in the drive's supply range and current limits.
- It never invents: a derived field whose input is unstated stays `None`; a limit is the tightest of the limits that
  are stated.
- Reference: [integrated servo](../reference/types/integrated_servo.md), [BLDC motor](../reference/types/bldc_motor.md),
  [gearbox](../reference/types/gearbox.md), [FOC controller](../reference/types/foc_controller.md).
