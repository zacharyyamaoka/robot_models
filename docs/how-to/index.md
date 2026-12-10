# How-to guides

Recipes that reach one goal each. Every code block runs as shown in a fresh `python -I`.

- [Use the generic driver without a vendor driver](use-the-generic-driver.md): a servo or a camera behind its outside
  contract with no manufacturer's driver, over any model.
- [Compose a servo from its parts' datasheets](compose-a-servo.md): a motor, a gearbox and a drive bought apart, as
  one `IntegratedServo`.
- [Bind a real part's datasheet](bind-a-datasheet.md): a free-form datasheet into a type's parameters, in SI, with
  `from_part`.
- [Compare two backends](compare-backends.md): one command tape through the analytical model and MuJoCo, green or red.
- [Add a model to a ladder](add-a-model.md): a new model (or a new variant on an existing rung) in a type's
  `ladder.py`.
