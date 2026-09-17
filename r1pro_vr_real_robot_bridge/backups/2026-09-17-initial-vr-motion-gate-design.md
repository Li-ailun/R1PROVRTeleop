# Initial VR motion gate backup

This records the mode-0 initial-motion design removed for rapid real-robot
testing on 2026-09-17. It was not committed to Git.

## Purpose

Entering mode 0 initialized OCS2 in the background while official real-robot
commands remained blocked. Commands opened only after a controller or HMD moved
more than either configured deadband:

- `R1PRO_INITIAL_MOTION_TRANSLATION_M=0.005`
- `R1PRO_INITIAL_MOTION_ROTATION_DEG=2.0`

## Interfaces and state

- `RealVrTargetBridge` published transient-local
  `/r1pro/real/vr_motion_started` (`std_msgs/msg/Bool`).
- `InitialVrMotionGate` stored the settled mode-0 VR poses and latched after any
  left/right/body translation or quaternion angular distance exceeded its
  threshold.
- Before the latch, all three targets were continuously kept on the latest
  measured robot poses while `/r1pro/real/vr_targets_ready=true` allowed OCS2
  to initialize in the background.
- At the first intentional motion, VR and robot anchors were refreshed so the
  deadband motion was consumed rather than emitted as a target jump.
- `RealCommandAdapter` required mode 0, `targets_ready=true`, and
  `motion_started=true` before forwarding OCS2 commands. The HOLD reason was
  `vr_motion_not_started`.

## Observed limitation

In the real test, the blocked robot remained at `right_joint4=-2.015957 rad`
while the background OCS2 policy moved to `-1.721215 rad`. Opening on first VR
motion therefore presented a 16.888-degree stale joint step and correctly
triggered the 8-degree guard. A future restoration must compare the background
policy against measured state and automatically rearm OCS2 when it is unsafe;
it must not simply refresh the guard reference and open the gate.

## Unrelated features

The base near-zero velocity hysteresis, gripper toggle, reset behavior, Wuji
elbow reference, joint-step guard, and real orientation mapping are independent
and must remain enabled when this design is removed or restored.
