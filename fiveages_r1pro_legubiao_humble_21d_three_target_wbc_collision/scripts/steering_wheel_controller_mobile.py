"""Session-only replacement for the embedded R1 Pro OmniGraph script node."""

import numpy as np


def setup(db):
    pass


def cleanup(db):
    pass


def compute(db):
    # Isaac's wheel velocity command is rad/s.  The R1/R1 Pro chassis URDF
    # collision wheel radius is 0.07 m, hence omega_wheel = v_ground / 0.07.
    # The upstream value 50 corresponds to a 0.02 m wheel and makes this Isaac
    # chassis run several times faster than the OCS2 kinematic model.
    velocity_scale = 1.0 / 0.07
    deadzone = 0.0
    steer = np.zeros(3)
    wheel = np.zeros(3)

    vx = float(db.inputs.Desired_Linear_Velocity_X)
    vy = float(db.inputs.Desired_Linear_Velocity_Y)
    omega = float(db.inputs.Desired_Angular_Velocity)
    if not np.all(np.isfinite([vx, vy, omega])):
        vx = vy = omega = 0.0

    wheel_positions = np.array(
        [[0.21516, 0.28], [0.21516, -0.28], [-0.28084, 0.0]],
        dtype=float,
    )
    for index, (x_i, y_i) in enumerate(wheel_positions):
        wheel_vx = vx - omega * y_i
        wheel_vy = vy + omega * x_i
        angle = np.arctan2(wheel_vy, wheel_vx)
        speed = np.hypot(wheel_vx, wheel_vy)
        if angle > np.pi / 2.0:
            steer[index] = angle - np.pi
            wheel[index] = -speed
        elif angle < -np.pi / 2.0:
            steer[index] = angle + np.pi
            wheel[index] = -speed
        else:
            steer[index] = angle
            wheel[index] = speed

    wheel *= velocity_scale
    if np.hypot(vx, vy) <= deadzone and abs(omega) <= deadzone:
        steer[:] = 0.0
        wheel[:] = 0.0

    db.outputs.Steer_Position_Command = steer
    db.outputs.Steer_Joints = ["steer_joint1", "steer_joint2", "steer_joint3"]
    db.outputs.Wheel_Velocity_Command = wheel
    db.outputs.Wheel_Joints = ["wheel_joint1", "wheel_joint2", "wheel_joint3"]
    return True
