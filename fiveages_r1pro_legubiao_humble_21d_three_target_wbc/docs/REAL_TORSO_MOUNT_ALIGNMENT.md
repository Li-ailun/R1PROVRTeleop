# Real robot torso mount alignment

The validated FiveAges three-target WBC is retained. Only the fixed
`base_link -> torso_joint1` mounting translation is aligned with the real/E1
robot.

| Model | Mount xyz (m) |
| --- | --- |
| Original FiveAges | `(-0.032845, 0, 0.301)` |
| Real robot / E1 | `(-0.079032, 0, 0.34865)` |

The applied rigid translation is `(-0.046187, 0, +0.047650)` m.

The verified transform is authored directly in this experiment's complete
model assets; no runtime model patch or USD override is used.

OCS2 and ROS generate their planning URDF from the updated Xacro source:
`vendor/robot_descriptions/humanoid/Galaxea/galaxea_r1_description/xacro/components/torso.xacro`.

Isaac loads the complete USD directly:
`vendor/robot_usds/humanoid/Galaxea_R1/env_r1pro/empty.usd`. The FiveAges USD
has a flat articulation layout, so `torso_link1` through `torso_link4`, the
complete `A2_Arm` assembly, and the base-side
`torso_joint1.physics:localPos0` anchor are all permanently aligned. All
internal joint frames remain unchanged and closed.

No WBC task, cost, guard, workspace, controller interface, or target streaming
behavior is changed.

`scripts/start_ocs2_mobile.sh` uses an experiment-local planning-URDF cache and
regenerates it from the complete Xacro source on every launch. The generated
file is only a cache artifact, not a model modification.
