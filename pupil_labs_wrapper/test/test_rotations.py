import numpy as np

from pupil_labs_wrapper.rotations import (
    mean_rotation,
    quat_to_rot,
    rot_to_quat,
    rpy_to_rot,
    so3_exp,
    so3_log,
)


def test_exp_log_round_trip():
    for phi in [[0, 0, 0], [0.1, -0.2, 0.3], [0, 3.1, 0], [2.0, -1.0, 0.5]]:
        assert np.allclose(so3_log(so3_exp(phi)), phi, atol=1e-6)


def test_quaternion_round_trip():
    for rpy in np.random.default_rng(0).uniform(-3, 3, (20, 3)):
        R = rpy_to_rot(*rpy)
        assert np.allclose(quat_to_rot(rot_to_quat(R)), R)


def test_rpy_matches_ros_convention():
    # yaw 90 deg takes x to y
    assert np.allclose(rpy_to_rot(0, 0, np.pi / 2) @ [1, 0, 0], [0, 1, 0])


def test_mean_rotation():
    R = so3_exp([0.2, 0.1, -0.3])
    jitter = [R @ so3_exp(d) for d in [[0.01, 0, 0], [-0.01, 0, 0], [0, 0.01, 0], [0, -0.01, 0]]]
    assert np.allclose(mean_rotation(jitter), R, atol=1e-4)
