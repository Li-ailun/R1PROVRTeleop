#!/usr/bin/env python3
"""
Pure-math core for R1 Pro Quest VR teleoperation.

No ROS publishers and no robot commands live here.

Quest raw pose convention locked from calibration:
    position = [forward, up, left]
    quaternion = [x, y, z, w]

Internal ROS-like convention:
    +x = forward
    +y = left
    +z = up

The raw Quest basis is left-handed relative to the ROS-like basis, so
orientation conversion is NOT a simple quaternion component swap. The
equivalent proper rotation conversion is:

    p_ros = S p_quest
    R_ros = S R_quest S^T

with:
    S = [[1,0,0],
         [0,0,1],
         [0,1,0]]

For [x,y,z,w] quaternions this is equivalent to:
    q_ros = [-qx, -qz, -qy, qw]
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Optional, Tuple

import numpy as np


EPS = 1e-12


@dataclass
class Pose:
    position: np.ndarray
    quaternion_xyzw: np.ndarray

    @staticmethod
    def identity() -> "Pose":
        return Pose(
            position=np.zeros(3, dtype=np.float64),
            quaternion_xyzw=np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64),
        )

    def copy(self) -> "Pose":
        return Pose(self.position.copy(), self.quaternion_xyzw.copy())


class MapperState(str, Enum):
    HOLD = "HOLD"
    ACTIVE = "ACTIVE"


def _as_vec3(x) -> np.ndarray:
    a = np.asarray(x, dtype=np.float64).reshape(3)
    return a


def _as_quat(x) -> np.ndarray:
    a = np.asarray(x, dtype=np.float64).reshape(4)
    return a


def normalize_quaternion_xyzw(q) -> np.ndarray:
    q = _as_quat(q)
    n = np.linalg.norm(q)
    if not np.isfinite(n) or n < EPS:
        raise ValueError("Invalid quaternion norm")
    return q / n


def quaternion_conjugate_xyzw(q) -> np.ndarray:
    q = normalize_quaternion_xyzw(q)
    return np.array([-q[0], -q[1], -q[2], q[3]], dtype=np.float64)


def quaternion_multiply_xyzw(q1, q2) -> np.ndarray:
    """
    Hamilton product q = q1 ⊗ q2 for [x, y, z, w].
    """
    x1, y1, z1, w1 = normalize_quaternion_xyzw(q1)
    x2, y2, z2, w2 = normalize_quaternion_xyzw(q2)

    q = np.array(
        [
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ],
        dtype=np.float64,
    )
    return normalize_quaternion_xyzw(q)


def quaternion_to_rotation_matrix(q) -> np.ndarray:
    x, y, z, w = normalize_quaternion_xyzw(q)

    return np.array(
        [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - z * w),
                2.0 * (x * z + y * w),
            ],
            [
                2.0 * (x * y + z * w),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - x * w),
            ],
            [
                2.0 * (x * z - y * w),
                2.0 * (y * z + x * w),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ],
        dtype=np.float64,
    )


def rotation_matrix_to_quaternion_xyzw(R) -> np.ndarray:
    """
    Robust rotation-matrix -> [x,y,z,w] conversion.
    """
    R = np.asarray(R, dtype=np.float64).reshape(3, 3)
    tr = float(np.trace(R))

    if tr > 0.0:
        s = np.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s

    return normalize_quaternion_xyzw([x, y, z, w])


def pose_to_matrix(pose: Pose) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = quaternion_to_rotation_matrix(pose.quaternion_xyzw)
    T[:3, 3] = _as_vec3(pose.position)
    return T


def matrix_to_pose(T) -> Pose:
    T = np.asarray(T, dtype=np.float64).reshape(4, 4)
    return Pose(
        position=T[:3, 3].copy(),
        quaternion_xyzw=rotation_matrix_to_quaternion_xyzw(T[:3, :3]),
    )


def compose_pose(a: Pose, b: Pose) -> Pose:
    return matrix_to_pose(pose_to_matrix(a) @ pose_to_matrix(b))


def inverse_pose(pose: Pose) -> Pose:
    T = pose_to_matrix(pose)
    R = T[:3, :3]
    p = T[:3, 3]

    Ti = np.eye(4, dtype=np.float64)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ p
    return matrix_to_pose(Ti)


def relative_pose(anchor: Pose, current: Pose) -> Pose:
    """
    Body-local relative pose:
        DeltaT_body = inv(T_anchor) * T_current

    Kept for diagnostics/tests only. This is NOT the controller-motion
    convention used by R1ProVRMapperCore because its translation is expressed
    in the controller's activation body frame.
    """
    return compose_pose(inverse_pose(anchor), current)


def spatial_relative_pose(anchor: Pose, current: Pose) -> Pose:
    """
    Relative controller motion expressed in the fixed tracking/control frame.

    Translation:
        dp = p_current - p_anchor

    Rotation (spatial/world relative rotation):
        dR = R_current * R_anchor^T

    This is the correct convention for VR teleoperation when a physical hand
    translation such as "forward" must remain forward regardless of the
    controller's arbitrary orientation at activation.
    """
    p_a = _as_vec3(anchor.position)
    p_c = _as_vec3(current.position)
    R_a = quaternion_to_rotation_matrix(anchor.quaternion_xyzw)
    R_c = quaternion_to_rotation_matrix(current.quaternion_xyzw)

    dp = p_c - p_a
    dR = R_c @ R_a.T
    return Pose(dp, rotation_matrix_to_quaternion_xyzw(dR))


def apply_spatial_delta(anchor: Pose, delta: Pose) -> Pose:
    """Apply a fixed-frame/spatial SE(3) delta to an anchor pose.

    p_des = p_anchor + dp
    R_des = dR * R_anchor

    This is deliberately different from compose_pose(anchor, delta), which
    would interpret delta in the anchor's local/body frame.
    """
    p = _as_vec3(anchor.position) + _as_vec3(delta.position)
    R_anchor = quaternion_to_rotation_matrix(anchor.quaternion_xyzw)
    R_delta = quaternion_to_rotation_matrix(delta.quaternion_xyzw)
    R = R_delta @ R_anchor
    return Pose(p, rotation_matrix_to_quaternion_xyzw(R))


QUEST_TO_ROS_S = np.array(
    [
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, 1.0, 0.0],
    ],
    dtype=np.float64,
)


# HMD local-axis convention verified on Quest 3 after raw->ROS-like conversion.
# These are axes of the HMD pose, expressed in the HMD-local coordinate system:
#   +Y = viewing/body-forward
#   -X = left
#   +Z = up
HMD_FORWARD_LOCAL = np.array([0.0, 1.0, 0.0], dtype=np.float64)
WORLD_UP = np.array([0.0, 0.0, 1.0], dtype=np.float64)


def quest_raw_pose_to_ros_like(position_ful, quaternion_xyzw) -> Pose:
    """
    Convert raw Quest pose:
        p = [forward, up, left]
        q = [x,y,z,w]
    to internal ROS-like:
        +x forward, +y left, +z up.

    Position:
        [f,u,l] -> [f,l,u]

    Orientation:
        R_ros = S R_quest S^T
    """
    p_q = _as_vec3(position_ful)
    q_q = normalize_quaternion_xyzw(quaternion_xyzw)

    p_r = QUEST_TO_ROS_S @ p_q

    # Matrix form is authoritative.
    R_q = quaternion_to_rotation_matrix(q_q)
    R_r = QUEST_TO_ROS_S @ R_q @ QUEST_TO_ROS_S.T
    q_r = rotation_matrix_to_quaternion_xyzw(R_r)

    return Pose(p_r, q_r)


def quest_raw_quaternion_to_ros_like_fast(quaternion_xyzw) -> np.ndarray:
    """
    Closed-form equivalent of S R S^T for this specific reflection.
    Canonical sign choice:
        [qx,qy,qz,qw] -> [-qx,-qz,-qy,qw]
    """
    qx, qy, qz, qw = normalize_quaternion_xyzw(quaternion_xyzw)
    return normalize_quaternion_xyzw([-qx, -qz, -qy, qw])


def quaternion_is_valid(
    quaternion_xyzw,
    *,
    min_quaternion_norm: float = 0.5,
    max_quaternion_norm: float = 1.5,
) -> bool:
    """Validate a finite, non-degenerate raw quaternion without using position."""
    try:
        q = _as_quat(quaternion_xyzw)
    except Exception:
        return False

    if not np.all(np.isfinite(q)):
        return False

    qn = np.linalg.norm(q)
    return min_quaternion_norm <= qn <= max_quaternion_norm


def control_frame_rotation_from_hmd_pose(
    hmd_pose_world: Pose,
    *,
    min_horizontal_forward_norm: float = 0.2,
) -> np.ndarray:
    """Build the frozen activation-time control frame from HMD yaw.

    Returns ``R_WF`` whose columns are the control-frame axes expressed in the
    fixed Quest tracking world ``W``:

        F +x = HMD forward projected onto the horizontal plane
        F +y = left = world_up x forward
        F +z = world up

    The HMD local forward axis was experimentally verified as +Y after the
    Quest raw->ROS-like conversion. Pitch/roll are intentionally discarded;
    only activation-time yaw defines the control frame.

    ``R_WF`` maps vectors from frozen control frame F to tracking world W.
    During ACTIVE it must remain constant even if the operator turns the head.
    """
    R_WH = quaternion_to_rotation_matrix(hmd_pose_world.quaternion_xyzw)
    forward_W = R_WH @ HMD_FORWARD_LOCAL
    forward_horizontal = np.array(
        [forward_W[0], forward_W[1], 0.0], dtype=np.float64
    )
    horizontal_norm = float(np.linalg.norm(forward_horizontal))
    if (
        not np.isfinite(horizontal_norm)
        or horizontal_norm < min_horizontal_forward_norm
    ):
        raise ValueError(
            "HMD forward is too close to vertical to define activation yaw "
            f"(horizontal norm={horizontal_norm:.6f})"
        )

    x_forward_W = forward_horizontal / horizontal_norm
    z_up_W = WORLD_UP.copy()
    y_left_W = np.cross(z_up_W, x_forward_W)
    y_left_W /= np.linalg.norm(y_left_W)

    R_WF = np.column_stack((x_forward_W, y_left_W, z_up_W))

    # Numerical guard: a proper right-handed rotation must have det +1.
    if not np.allclose(R_WF.T @ R_WF, np.eye(3), atol=1e-9):
        raise ValueError("Constructed control frame is not orthonormal")
    if np.linalg.det(R_WF) < 0.999999:
        raise ValueError("Constructed control frame is not right-handed")

    return R_WF


def spatial_relative_pose_in_frame(
    anchor: Pose,
    current: Pose,
    R_WF,
) -> Pose:
    """Spatial controller delta expressed in frozen control frame F.

    ``R_WF`` maps F -> tracking world W. Therefore:

        dp_F = R_WF^T (p_current^W - p_anchor^W)
        dR_F = R_WF^T (R_current^W R_anchor^{W,T}) R_WF

    This is the final controller-motion convention for the debug mapper: hand
    motion follows activation-time forward/left/up, independent of controller
    grip orientation and independent of later HMD head turns.
    """
    R_WF = np.asarray(R_WF, dtype=np.float64).reshape(3, 3)
    R_FW = R_WF.T

    p_a = _as_vec3(anchor.position)
    p_c = _as_vec3(current.position)
    R_a = quaternion_to_rotation_matrix(anchor.quaternion_xyzw)
    R_c = quaternion_to_rotation_matrix(current.quaternion_xyzw)

    dp_F = R_FW @ (p_c - p_a)
    dR_W = R_c @ R_a.T
    dR_F = R_FW @ dR_W @ R_WF

    return Pose(dp_F, rotation_matrix_to_quaternion_xyzw(dR_F))


def pose_is_valid(
    position,
    quaternion_xyzw,
    *,
    zero_position_norm_threshold_m: float = 1e-4,
    min_quaternion_norm: float = 0.5,
    max_quaternion_norm: float = 1.5,
) -> bool:
    """
    Reject Quest controller sleep / tracking-loss sentinel and malformed poses.
    """
    try:
        p = _as_vec3(position)
        q = _as_quat(quaternion_xyzw)
    except Exception:
        return False

    if not np.all(np.isfinite(p)) or not np.all(np.isfinite(q)):
        return False

    if np.linalg.norm(p) < zero_position_norm_threshold_m:
        return False

    qn = np.linalg.norm(q)
    if qn < min_quaternion_norm or qn > max_quaternion_norm:
        return False

    return True


class R1ProVRMapperCore:
    """
    Pure-math HOLD/ACTIVE/reanchor core.

    No robot commands.
    No ROS dependency.

    The ROS wrapper may supply real EE anchor poses later. For debug-only mode,
    identity EE anchors are valid and make target == controller relative delta.
    """

    def __init__(self) -> None:
        self.state = MapperState.HOLD

        self.left_controller_anchor: Optional[Pose] = None
        self.right_controller_anchor: Optional[Pose] = None

        self.left_ee_anchor: Pose = Pose.identity()
        self.right_ee_anchor: Pose = Pose.identity()

        # Frozen activation-time frame orientation R_WF (control F -> world W).
        # It is created from HMD yaw by the ROS wrapper and remains fixed while
        # ACTIVE. Identity preserves backwards-compatible pure-math use.
        self.control_frame_R_world: Optional[np.ndarray] = None

        self.last_hold_reason: str = "startup"

    def hold(self, reason: str = "operator_hold") -> None:
        self.state = MapperState.HOLD
        self.last_hold_reason = reason

        # Deliberately drop controller anchors.
        # Tracking recovery must never resume using a stale anchor.
        self.left_controller_anchor = None
        self.right_controller_anchor = None
        self.control_frame_R_world = None

    def activate(
        self,
        left_controller_pose: Pose,
        right_controller_pose: Pose,
        *,
        left_ee_anchor: Optional[Pose] = None,
        right_ee_anchor: Optional[Pose] = None,
        control_frame_R_world: Optional[np.ndarray] = None,
    ) -> None:
        self.left_controller_anchor = left_controller_pose.copy()
        self.right_controller_anchor = right_controller_pose.copy()

        if control_frame_R_world is None:
            self.control_frame_R_world = np.eye(3, dtype=np.float64)
        else:
            R_WF = np.asarray(control_frame_R_world, dtype=np.float64).reshape(3, 3)
            if not np.allclose(R_WF.T @ R_WF, np.eye(3), atol=1e-8):
                raise ValueError("control_frame_R_world must be orthonormal")
            if np.linalg.det(R_WF) < 0.999999:
                raise ValueError("control_frame_R_world must be right-handed")
            self.control_frame_R_world = R_WF.copy()

        if left_ee_anchor is not None:
            self.left_ee_anchor = left_ee_anchor.copy()
        if right_ee_anchor is not None:
            self.right_ee_anchor = right_ee_anchor.copy()

        self.state = MapperState.ACTIVE
        self.last_hold_reason = ""

    def update(
        self,
        left_controller_pose: Pose,
        right_controller_pose: Pose,
    ) -> Tuple[Pose, Pose, Pose, Pose]:
        if self.state != MapperState.ACTIVE:
            raise RuntimeError("Mapper is not ACTIVE")

        if self.left_controller_anchor is None or self.right_controller_anchor is None:
            raise RuntimeError("ACTIVE without controller anchors")
        if self.control_frame_R_world is None:
            raise RuntimeError("ACTIVE without frozen control frame")

        # Controller motion is expressed in the frozen activation-time HMD-yaw
        # control frame, not controller-local axes and not the arbitrary Quest
        # tracking-world yaw.
        left_delta = spatial_relative_pose_in_frame(
            self.left_controller_anchor,
            left_controller_pose,
            self.control_frame_R_world,
        )
        right_delta = spatial_relative_pose_in_frame(
            self.right_controller_anchor,
            right_controller_pose,
            self.control_frame_R_world,
        )

        left_target = apply_spatial_delta(self.left_ee_anchor, left_delta)
        right_target = apply_spatial_delta(self.right_ee_anchor, right_delta)

        return left_delta, right_delta, left_target, right_target
