# Built on · Used by

Where robot_models sits in the dependency graph.

## Built on

| package | why |
| --- | --- |
| [robot_msgs](https://github.com/zacharyyamaoka/robot_msgs) | the message types every outside reads and writes (`ServoState`, `DiagnosticRecord`, ...) |
| [numpy](https://numpy.org) | the runnable models and their fits |
| [MuJoCo](https://mujoco.org) (extra `mujoco`) | the shared simulation world a model can run in |
| coal, trimesh (extra `contact`) | exact-mesh first contact for homing |

## Used by

| package | what it takes |
| --- | --- |
| robot_parts ([robotparts.dev](https://robotparts.dev)) | the part catalogue: each part points at a type here and the models its data reaches |
| robot_descriptions | whole robots, assembled from parts of these types |
| [sim2real](https://github.com/zacharyyamaoka/sim2real) | the outer API: twins and calibration, on these models and outsides |
