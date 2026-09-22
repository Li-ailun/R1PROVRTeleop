# Dynamic Base Reference Cost Design

## Scope

Add a Pink-inspired dynamic base-frame reference cost only to the real-robot
OCS2 overlay. The baseline WBC, Isaac bridge, 21D model, three-target tracking,
Wuji elbow preference, waist constraints, and robot command adapter remain
unchanged.

## Objective

Prevent unnecessary base lateral motion and yaw motion while retaining the
base as an available whole-body degree of freedom. A reference is captured
when the base is stationary, selected axes are released during intentional
BodyTarget translation, and a new reference is captured after the base has
settled at its new pose.

## State and reference

The mobile state prefix remains `[world_x, world_y, yaw]`. A shared,
thread-safe `BaseReference` stores:

- reference pose `[x_ref, y_ref, yaw_ref]`;
- state `STATIONARY`, `FORWARD_BACK`, or `LEFT_RIGHT`;
- active diagonal weights `[w_x, w_y, w_yaw]`;
- initialization and transition timestamps.

Yaw error is always wrapped to `[-pi, pi]`.

## Intent and settling detector

Movement intent comes from horizontal BodyTarget increments before the OCS2
optimization, never from OCS2 base output. A time-windowed hysteresis detector
classifies the already single-axis-gated target stream:

- dominant X motion enters `FORWARD_BACK`;
- dominant Y motion enters `LEFT_RIGHT`;
- low accumulated motion enters a pending-stop state.

The pending stop becomes `STATIONARY` only after measured odometry twist stays
below configurable linear and angular thresholds for a configurable settle
duration. Mode transitions may initialize or freeze the mechanism for safety,
but they never serve as normal hold-point updates.

## Reference and weight updates

- `STATIONARY`: capture measured `[x,y,yaw]` once on entry and hold all axes.
- `FORWARD_BACK`: follow measured X in the stored reference, release X cost,
  and preserve the last stationary Y and yaw references.
- `LEFT_RIGHT`: follow measured Y in the stored reference, release Y cost,
  and preserve the last stationary X and yaw references.
- On confirmed stop: capture the complete current measured pose as the new
  stationary reference.

The first real OCS2 session initializes the reference from the latest measured
base pose. It does not require returning to the mode-entry pose later.

## OCS2 cost

Add a state cost:

`w_x (x-x_ref)^2 + w_y (y-y_ref)^2 + w_yaw wrap(yaw-yaw_ref)^2`.

The cost reads a snapshot of the shared reference on every evaluation. The
base dynamics, input costs, task constraints, and command output remain
unchanged.

## Configuration

All values live in the real runtime task file under `baseReference`:

- `activate`;
- `stationaryWeights`;
- `forwardBackWeights`;
- `leftRightWeights`;
- `intentWindowSec`;
- `intentEnterThreshold`;
- `intentReleaseThreshold`;
- `intentEnterRatio`;
- `intentHoldRatio`;
- `stopLinearVelocity`;
- `stopAngularVelocity`;
- `stopSettleTime`.

The released-axis weight defaults to zero. Initial absolute weights are kept
conservative and are tuned in dry-run/real low-speed trials without changing
the architecture.

## Isolation

The real overlay owns a copied `ocs2_mobile_manipulator` package containing
the new cost and shared reference types. `start_ocs2.sh` refuses to start if
either the controller or mobile-manipulator package resolves outside the real
overlay. Runtime task configuration is generated in this module's cache.

## Monitoring and safety

Publish or log state transitions, reference pose, active weights, intent
window values, measured twist, and settle progress. The feature never bypasses
the existing command gate, 8-degree guard, hardware-error latch, reset logic,
or base zeroing behavior.

## Verification

Unit tests cover classification hysteresis, reference updates, stop settling,
yaw wrapping, and cost evaluation. Wiring tests verify real-overlay ownership,
runtime configuration, and that no baseline WBC or Isaac files are modified.
Build and dry-run verification precede any motion-enabled test.
