# Collision experiment branch

This directory is an independent copy of the validated 21D three-target WBC
baseline. The baseline directory must not be modified by collision experiments.

This branch also owns the independent model assets documented in
`LOCAL_MODEL_ASSET_BOUNDARY.md`. Later experiments load models from this branch,
not from the original fixed-base/18D baseline.

Initial objective: inspect and validate collision volumes before enabling any
self-collision cost in OCS2.

Baseline behavior retained:

- one 21D OCS2 controller;
- planar base (3D), torso (4D), and two arms (14D);
- left-hand, right-hand, and `torso_link4` Cartesian pose tasks;
- `selfCollision.activate = false` until a lightweight planning collision model
  has been inspected and accepted.

The first collision experiment must distinguish Isaac physics collision geometry
from the lightweight planning collision geometry used by OCS2.
