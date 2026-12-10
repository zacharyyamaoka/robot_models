# Add a model to a ladder

Every type's models live in one file, its folder's `ladder.py` (`src/robot_models/<folder>/ladder.py`): a
`VOCABULARY` of `Parameter`s and a tuple `RUNGS` of models, each extending one base. To add a model:

1. **Pick its rung and name.** The model key is `M{rung}.{name}`. Pick the rung by how much physics it carries (see
   [Domain model](../explanation/domain-model.md)); if a model already sits on that rung, yours is a variant of it.
2. **Name any new parameters** in `VOCABULARY`, under a comment naming the model that first reads them.
3. **Add the model** to `RUNGS`: its base, the parameters it adds, its equation and its references.

What a new encoder model would look like (a variant beside `M2.eccentricity`, building on `M1.noise_latency`):

```python
from robot_models import references
from robot_models.ladder import Parameter, Rung

backlash = Parameter(
    name="encoder_backlash",
    unit="rad",
    shape="scalar",
    definition="Play between the shaft and the encoder disc: the reading lags on each reversal.",
)

with_backlash = Rung(
    level=2,
    name="backlash",
    title="Play between shaft and disc",
    base="M1.noise_latency",
    adds=("encoder_backlash",),
    equation="q_reported follows q inside a dead band of width encoder_backlash",
    references=(references.MERRY_2010,),
)
print(with_backlash.key, with_backlash.base)
# M2.backlash M1.noise_latency
```

(`Rung` is the Python class for a model; the class name predates the docs' vocabulary.)

4. **Check it** with the ladder API, then regenerate the docs:

```python
from robot_models.ladder import ladders

encoder = ladders()["encoder"]
print(encoder.keys)
# ('M0.quantiser', 'M1.noise_latency', 'M2.eccentricity', 'M2.wear')

print(encoder.fallback("M2.wear"))
# ('M2.wear', 'M2.eccentricity', 'M1.noise_latency', 'M0.quantiser')
```

```bash
cd ~/bam_ws/src/core/robot_models && uv run python tools/make_type_docs.py --site
```

- A model that grows a parameter with use is named `wear` and carries a `Wear(...)` (see the encoder's `M2.wear`).
- Runnable code for a model (a forward function and a fit) goes in the type's `models.py`, held by a hidden-truth test
  in `tests/test_models_<type>.py`.
- Spec: [PEP 0004](../peps/0004-model-ladders-by-type.md).
