# Decisions

One record per real decision: a call with an alternative that lost, not a bug fix. Each is `docs/peps/NNNN-slug.md`
with front matter (the vault's decisions Base reads the same files). A reversed call is a new record that supersedes
the old one; an old record is never rewritten. New record:
`python3 ~/zach_brain/Settings/Scripts/decisions.py new robot_models "<the decision as a sentence>"`.

| # | decision | status | date |
| --- | --- | --- | --- |
| [0001](0001-homing-stop-core.md) | The homing stop core lives in robot_models | accepted | 2026-11-12 |
| [0002](0002-homing-bench.md) | The homing bench's pure parts — the five metrics and the two seams | accepted | 2026-11-12 |
| [0003](0003-typed-datasheets-from-sources.md) | Typed datasheets, resolved from one Python file per raw source | accepted | 2026-11-16 |
| [0004](0004-model-ladders-by-type.md) | Model ladders by type — one vocabulary per type, rungs as a tree of bases | accepted | 2026-11-16 |
| [0005](0005-part-outsides.md) | One outside per part type: streams, standard channels, settings, utilities | accepted | 2026-11-29 |
| [0006](0006-generic-parts.md) | Generic parts: a parametric part of every type, the one a robot can always fall back to | accepted | 2026-11-30 |
| [0007](0007-page-described-as-data.md) | Each contract describes its page as data beside it; viewers draw it. The host computer gets a read-only COMPUTE contract | accepted | 2026-12-10 |
| [0008](0008-a-twin-copies-software-a-model-approximates-physics.md) | A twin copies software, a model approximates physics: the burger, steppable joint models, one shared MuJoCo world, camera model + scene, and DriverSpec rulers | accepted | 2026-12-10 |
| [0009](0009-which-types-have-an-outside.md) | Which part types have an outside: a contract only where a driver talks to the part, and what 1.0 means | accepted | 2026-12-10 |
| [0010](0010-a-computer-s-sub-parts-are-parts.md) | A computer's sub-parts are parts, each with its own contract and page; COMPUTE keeps only the machine itself | accepted | 2026-12-10 |
| [0011](0011-the-inner-seam-between-a-firmware-twin-and.md) | The inner seam between a firmware twin and its physics model is a robot_msgs Contract (JOINT_MODEL, CAMERA_MODEL), with the float JointModel kept as the same part's fast path | accepted | 2026-12-10 |
| [0012](0012-every-part-type-has-one-stock-generic-driver.md) | Every part type has one stock generic driver (an ideal firmware, no vendor) between the outside and inner contracts, and the Ideal parts are that driver over the M0 models | superseded (location) by 0014 | 2026-12-10 |
| [0013](0013-a-contract-is-a-typed-function-signature-contract.md) | A contract is a typed function signature; Contract objects are derived from it | accepted | 2026-12-10 |
| [0014](0014-the-outside-moved-to-robot-drivers.md) | The part outsides, the generic drivers and the driver rulers moved to robot_drivers; robot_models is the inside | accepted | 2026-12-10 |
| [0015](0015-the-servo-s-inner-seam-is-current-and.md) | A servo's inner seam is q-axis current (the firmware's last decision), and the inside is a callable model (function or class, + reset) composed from its parts' pure functions | accepted (not built) | 2026-12-11 |
| [0016](0016-a-part-s-standard-utilities-are-partbase-methods.md) | A part's standard utilities are PartBase methods (check_comms, reboot, identify), and the outside's reset is reboot | proposed | 2026-12-11 |
