# Explanation

The why behind the package. robot_models standardises each type of robot part: what it looks like from the outside
(its contract) and how it behaves physically (its models), so any driver — the stock generic one, a vendor's, real or
simulated — plugs in between.

- [System](system.md): the burger, your code → outside contract → a driver (the generic one or a vendor's) → the real
  device or its firmware twin → inner contract → a model, with one runnable example through all six layers.
- [Domain model](domain-model.md): the three views of every part type (parameters, models, outside) and where a
  driver connects them.
- [Contract](contract.md): what the outside and the inner contracts promise, and which drivers answer them.
- [Decisions](../peps/index.md): the forks the package took and why, including the generic driver
  ([PEP 0012](../peps/0012-every-part-type-has-one-stock-generic-driver.md)).
- [Built on · used by](graph.md): where it sits among the other packages.
