# Local model asset boundary

This directory is the canonical model root for the collision experiment and
for later experiment directories derived from it:

```text
/home/lixiang/PROJECT/R1PROVRTeleop/
fiveages_r1pro_legubiao_humble_21d_three_target_wbc_collision
```

The complete model resources are owned locally:

```text
vendor/robot_usds/
vendor/robot_descriptions/
vendor/environment/fiveages_env/
docs/USD_RUNTIME_CLOSURE.txt
```

`config/experiment.env` fixes `R1PRO_MODEL_ROOT` to this directory. Future
experiment copies therefore continue to load this model branch unless they
explicitly establish a newer model root.

`R1PRO_BASELINE_ROOT` remains solely for the validated ROS 2 Humble algorithm
underlay. It is not an allowed source of USD, URDF, Xacro, mesh, or robot
description resources.

The description packages are built into this experiment's ROS overlay from
local links under `ros_ws/src`:

```text
robot_common_launch
sensor_models
galaxea_a1_description
galaxea_r1_description
galaxea_r1pro_description
```

After sourcing `ros_ws/install/setup.bash`, every package prefix above must
resolve inside this collision experiment directory.

Run the asset audit with:

```bash
./scripts/check_shared_assets.sh
```

The full environment snapshot comes from `fiveages-sim/fiveages-env-usds`
commit `7c730aa800fc418d4feb6547b5980a13e562bbf5`. The runtime audit checks the 35
files needed by the current R1 Pro entry stage; the remaining environment
assets are retained locally for subsequent scenes and collision experiments.
