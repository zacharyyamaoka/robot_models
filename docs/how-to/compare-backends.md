# Compare two backends

The same servo can run as the analytical model or as a MuJoCo joint. `robot_models.parity` feeds one command tape to
both, on the highest model they share, and calls it green when the largest position gap stays within the tolerance.

```python
from robot_models.parity import CommandTape, compare

tape = CommandTape(mode="torque", dt_s=0.001, commands=(0.5,) * 300 + (-0.5,) * 300 + (0.0,) * 400)

(result,) = compare(tape, ["analytical", "mujoco"], "M2.coulomb_viscous", tolerance=0.02)
print(result.verdict, round(result.max_error, 4))
# green 0.0113
```

- Needs the `mujoco` extra: `pip install "robot-models-lib[mujoco]"`.
- Backends: `analytical`, `mujoco`, `kinematic` (position = command), `mock` (the contract's ideal servo).
- Which model is compared: the requested model's fallback chain, read top first; the first model both backends run
  wins. None shared is `not_shared`, never green.
- `result.to_json()` writes the verdict for a ledger.
