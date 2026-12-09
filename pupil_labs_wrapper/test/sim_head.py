# Synthetic head and chair motion shared by the gaze tracker tests.

import numpy as np

from pupil_labs_wrapper.rotations import rpy_to_rot, so3_exp, so3_log

# Scene camera looking straight ahead: optical z along base x, optical x along base -y
R_FORWARD = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
PIVOT = np.array([0.05, 0.0, 1.05])  # neck pivot in base_link
OFFSET = np.array([0.0, -0.08, 0.10])  # pivot to camera, camera frame (up and forward)
R_CI = rpy_to_rot(0.3, -0.2, 1.4)  # an arbitrary IMU mounting
BIAS_IMU = np.array([0.01, -0.02, 0.015])


def head_rotation(t, amplitude=1.0):
    """Return R_bc at time t: the user looks around in pitch and yaw."""
    yaw = amplitude * 0.5 * np.sin(0.7 * t) + 0.1 * np.sin(2.3 * t)
    pitch = amplitude * 0.3 * np.sin(0.45 * t + 1.0)
    roll = amplitude * 0.08 * np.sin(1.1 * t)
    # Optical frame axes: y down, so yaw is about -y, pitch about x, roll about z
    return R_FORWARD @ so3_exp([pitch, -yaw, roll])


def chair_yaw(t, rate=0.0):
    return rate * t + (0.4 * np.sin(0.3 * t) if rate else 0.0)


def chair_rate(t, rate=0.0, h=1e-4):
    return np.array([0.0, 0.0, (chair_yaw(t + h, rate) - chair_yaw(t - h, rate)) / (2 * h)])


def camera_rate(t, h=1e-4):
    """Return the head's angular velocity relative to the chair, in the camera frame."""
    return so3_log(head_rotation(t - h).T @ head_rotation(t + h)) / (2 * h)


def glasses_gyro(t, chair=0.0, rng=None, noise=0.0):
    R = head_rotation(t)
    omega_world_cam = camera_rate(t) + R.T @ chair_rate(t, chair)
    gyro = R_CI.T @ omega_world_cam + BIAS_IMU
    if rng is not None:
        gyro = gyro + rng.normal(0.0, noise, 3)
    return gyro


def camera_position(t):
    return PIVOT + head_rotation(t) @ OFFSET
